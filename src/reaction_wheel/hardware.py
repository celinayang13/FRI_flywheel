from __future__ import annotations

from dataclasses import dataclass
import logging
import threading
import time

from reaction_wheel.config import PinConfig
from reaction_wheel.control import clamp

LOGGER = logging.getLogger(__name__)

_QUADRATURE_TRANSITIONS = {
    (0, 1): 1,
    (1, 3): 1,
    (3, 2): 1,
    (2, 0): 1,
    (0, 2): -1,
    (2, 3): -1,
    (3, 1): -1,
    (1, 0): -1,
}


class HardwareError(RuntimeError):
    """Raised for GPIO hardware failures."""


def _load_lgpio():
    try:
        import lgpio
    except ModuleNotFoundError as exc:
        raise HardwareError(
            "The lgpio module is not available. Use the project .venv with "
            "--system-site-packages on the Raspberry Pi."
        ) from exc
    return lgpio


def _format_gpio_error(gpio_module, code: int, action: str) -> str:
    if hasattr(gpio_module, "error_text"):
        return f"{action}: {gpio_module.error_text(code)}"
    return f"{action}: lgpio error {code}"


@dataclass
class GpioChip:
    chip_index: int = 0
    gpio_module: object | None = None

    def __post_init__(self) -> None:
        self.gpio = self.gpio_module or _load_lgpio()
        try:
            handle = self.gpio.gpiochip_open(self.chip_index)
        except Exception as exc:
            raise HardwareError(
                f"Failed to open gpiochip {self.chip_index}: {exc}"
            ) from exc
        self.handle = self._check(handle, f"Failed to open gpiochip {self.chip_index}")
        self.closed = False

    def _check(self, result: int, action: str) -> int:
        if result < 0:
            raise HardwareError(_format_gpio_error(self.gpio, result, action))
        return result

    def call(self, action: str, func, *args):
        try:
            result = func(*args)
        except Exception as exc:
            raise HardwareError(f"{action}: {exc}") from exc
        return self._check(result, action)

    def close(self) -> None:
        if self.closed:
            return
        self.gpio.gpiochip_close(self.handle)
        self.closed = True


class Bts7960Driver:
    """GPIO driver for a BTS7960 H-bridge wired to a Raspberry Pi."""

    MAX_SOFTWARE_PWM_HZ = 10_000

    def __init__(
        self,
        chip: GpioChip,
        pins: PinConfig,
        pwm_hz: int,
        max_duty: float,
        invert_motor: bool = False,
    ) -> None:
        self.chip = chip
        self.pins = pins
        self.max_duty = max_duty
        self.invert_motor = invert_motor
        self.requested_pwm_hz = pwm_hz
        self.effective_pwm_hz = min(pwm_hz, self.MAX_SOFTWARE_PWM_HZ)
        if self.effective_pwm_hz != self.requested_pwm_hz:
            LOGGER.warning(
                "Requested PWM %s Hz exceeds lgpio software PWM limit; using %s Hz.",
                self.requested_pwm_hz,
                self.effective_pwm_hz,
            )

        self._claimed_pins = [
            self.pins.rpwm,
            self.pins.lpwm,
            self.pins.r_en,
            self.pins.l_en,
        ]
        self._last_pwm_command: dict[int, tuple[int, float]] = {}
        self._closed = False

        for pin in self._claimed_pins:
            self.chip.call(
                f"Failed to claim GPIO {pin} as output",
                self.chip.gpio.gpio_claim_output,
                self.chip.handle,
                pin,
                0,
            )
        self.disarm()

    def _set_digital(self, pin: int, level: int) -> None:
        self.chip.call(
            f"Failed to write GPIO {pin}",
            self.chip.gpio.gpio_write,
            self.chip.handle,
            pin,
            level,
        )

    def _set_pwm(self, pin: int, duty: float) -> None:
        bounded = clamp(abs(duty), 0.0, self.max_duty)
        if bounded <= 0:
            command = (self.effective_pwm_hz, 0.0)
        else:
            command = (self.effective_pwm_hz, round(bounded * 100.0, 4))

        if self._last_pwm_command.get(pin) == command:
            return

        self.chip.call(
            f"Failed to update PWM on GPIO {pin}",
            self.chip.gpio.tx_pwm,
            self.chip.handle,
            pin,
            command[0],
            command[1],
        )
        self._last_pwm_command[pin] = command

    def disarm(self) -> None:
        self._set_pwm(self.pins.rpwm, 0.0)
        self._set_pwm(self.pins.lpwm, 0.0)
        self._set_digital(self.pins.r_en, 0)
        self._set_digital(self.pins.l_en, 0)

    def brake(self) -> None:
        self._set_digital(self.pins.r_en, 1)
        self._set_digital(self.pins.l_en, 1)
        self._set_pwm(self.pins.rpwm, 0.0)
        self._set_pwm(self.pins.lpwm, 0.0)

    def apply_signed_duty(self, signed_duty: float) -> None:
        duty = clamp(signed_duty, -self.max_duty, self.max_duty)
        if self.invert_motor:
            duty *= -1

        if duty == 0:
            self.brake()
            return

        self._set_digital(self.pins.r_en, 1)
        self._set_digital(self.pins.l_en, 1)

        if duty > 0:
            self._set_pwm(self.pins.lpwm, 0.0)
            self._set_pwm(self.pins.rpwm, duty)
            return

        self._set_pwm(self.pins.rpwm, 0.0)
        self._set_pwm(self.pins.lpwm, abs(duty))

    def close(self) -> None:
        if self._closed:
            return
        try:
            self.disarm()
        finally:
            for pin in self._claimed_pins:
                self.chip.gpio.gpio_free(self.chip.handle, pin)
            self._closed = True


class QuadratureEncoder:
    """Counts quadrature edges and exposes a signed tick total."""

    def __init__(
        self,
        chip: GpioChip,
        pin_a: int,
        pin_b: int,
        invert: bool = False,
        poll_interval_s: float = 0.001,
    ) -> None:
        self.chip = chip
        self.pin_a = pin_a
        self.pin_b = pin_b
        self.invert = invert
        self.poll_interval_s = poll_interval_s
        self._count = 0
        self._lock = threading.Lock()
        self._closed = False
        self._stop_event = threading.Event()

        for pin in (self.pin_a, self.pin_b):
            try:
                self.chip.call(
                    f"Failed to claim GPIO {pin} as encoder input",
                    self.chip.gpio.gpio_claim_input,
                    self.chip.handle,
                    pin,
                    self.chip.gpio.SET_PULL_NONE,
                )
            except HardwareError as exc:
                if pin == 4 and "GPIO busy" in str(exc):
                    raise HardwareError(
                        f"{exc}. BCM4 is commonly reserved by dtoverlay=w1-gpio; "
                        "disable that overlay or move encoder B to a different pin."
                    ) from exc
                raise

        self._state_a = self.chip.call(
            f"Failed to read encoder GPIO {self.pin_a}",
            self.chip.gpio.gpio_read,
            self.chip.handle,
            self.pin_a,
        )
        self._state_b = self.chip.call(
            f"Failed to read encoder GPIO {self.pin_b}",
            self.chip.gpio.gpio_read,
            self.chip.handle,
            self.pin_b,
        )
        self._last_state = (self._state_a << 1) | self._state_b

        self._poll_thread = threading.Thread(
            target=self._poll_worker,
            name=f"quadrature-{self.pin_a}-{self.pin_b}",
            daemon=True,
        )
        self._poll_thread.start()

    def _poll_worker(self) -> None:
        while not self._stop_event.is_set():
            state_a = self.chip.call(
                f"Failed to read encoder GPIO {self.pin_a}",
                self.chip.gpio.gpio_read,
                self.chip.handle,
                self.pin_a,
            )
            state_b = self.chip.call(
                f"Failed to read encoder GPIO {self.pin_b}",
                self.chip.gpio.gpio_read,
                self.chip.handle,
                self.pin_b,
            )
            current_state = (state_a << 1) | state_b

            with self._lock:
                delta = _QUADRATURE_TRANSITIONS.get((self._last_state, current_state), 0)
                self._state_a = state_a
                self._state_b = state_b
                self._last_state = current_state
                if self.invert:
                    delta *= -1
                self._count += delta

            time.sleep(self.poll_interval_s)

    def count(self) -> int:
        with self._lock:
            return self._count

    def close(self) -> None:
        if self._closed:
            return
        self._stop_event.set()
        self._poll_thread.join(timeout=1.0)
        self.chip.gpio.gpio_free(self.chip.handle, self.pin_a)
        self.chip.gpio.gpio_free(self.chip.handle, self.pin_b)
        self._closed = True
