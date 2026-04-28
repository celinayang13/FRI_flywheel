from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from pathlib import Path
import tomllib


class ConfigError(ValueError):
    """Raised when the runtime configuration is invalid."""


@dataclass(frozen=True)
class PinConfig:
    rpwm: int
    lpwm: int
    r_en: int
    l_en: int
    encoder_a: int
    encoder_b: int

    def validate(self) -> None:
        values = [
            self.rpwm,
            self.lpwm,
            self.r_en,
            self.l_en,
            self.encoder_a,
            self.encoder_b,
        ]
        if len(set(values)) != len(values):
            raise ConfigError("All motor and encoder GPIO pins must be unique.")
        for pin in values:
            if pin < 0:
                raise ConfigError(f"GPIO pins must be non-negative, got {pin}.")


@dataclass(frozen=True)
class ControlConfig:
    encoder_counts_per_wheel_rev: int
    kp: float
    ki: float
    kd: float
    pwm_hz: int
    control_hz: int
    max_duty: float
    max_target_rpm: float
    setpoint_slew_rpm_per_s: float

    def validate(self) -> None:
        if self.encoder_counts_per_wheel_rev < 0:
            raise ConfigError("encoder_counts_per_wheel_rev must be >= 0.")
        if self.kp < 0 or self.ki < 0 or self.kd < 0:
            raise ConfigError("PI(D) gains must be non-negative.")
        if self.pwm_hz <= 0:
            raise ConfigError("pwm_hz must be positive.")
        if self.control_hz <= 0:
            raise ConfigError("control_hz must be positive.")
        if not 0 < self.max_duty <= 1:
            raise ConfigError("max_duty must be in the range (0, 1].")
        if self.max_target_rpm <= 0:
            raise ConfigError("max_target_rpm must be positive.")
        if self.setpoint_slew_rpm_per_s <= 0:
            raise ConfigError("setpoint_slew_rpm_per_s must be positive.")

    def validate_for_spin(self, requested_rpm: float) -> None:
        self.validate()
        if self.encoder_counts_per_wheel_rev <= 0:
            raise ConfigError(
                "Closed-loop spin is disabled until encoder_counts_per_wheel_rev "
                "is set to a value greater than zero."
            )
        if abs(requested_rpm) > self.max_target_rpm:
            raise ConfigError(
                f"Requested RPM {requested_rpm} exceeds max_target_rpm "
                f"{self.max_target_rpm}."
            )


@dataclass(frozen=True)
class HardwareConfig:
    invert_motor: bool
    invert_encoder: bool


@dataclass(frozen=True)
class ImuConfig:
    bus: int
    address: int
    mount_y_degrees: float

    def validate(self) -> None:
        if self.bus < 0:
            raise ConfigError("IMU bus must be non-negative.")
        if self.address <= 0:
            raise ConfigError("IMU address must be positive.")
        if not isfinite(self.mount_y_degrees):
            raise ConfigError("imu.mount_y_degrees must be finite.")


@dataclass(frozen=True)
class PathConfig:
    log_dir: Path


@dataclass(frozen=True)
class SafetyConfig:
    brake_hold_seconds: float

    def validate(self) -> None:
        if self.brake_hold_seconds < 0:
            raise ConfigError("brake_hold_seconds must be >= 0.")


@dataclass(frozen=True)
class MonitorConfig:
    print_interval_s: float

    def validate(self) -> None:
        if self.print_interval_s <= 0:
            raise ConfigError("monitor.print_interval_s must be positive.")


@dataclass(frozen=True)
class StabilizeConfig:
    kp: float
    ki: float
    kd: float
    control_hz: int
    max_duty: float

    def validate(self) -> None:
        if self.kp < 0 or self.ki < 0 or self.kd < 0:
            raise ConfigError("stabilize PI(D) gains must be non-negative.")
        if self.control_hz <= 0:
            raise ConfigError("stabilize.control_hz must be positive.")
        if not 0 < self.max_duty <= 1:
            raise ConfigError("stabilize.max_duty must be in the range (0, 1].")


@dataclass(frozen=True)
class AppConfig:
    pins: PinConfig
    control: ControlConfig
    hardware: HardwareConfig
    imu: ImuConfig
    paths: PathConfig
    safety: SafetyConfig
    monitor: MonitorConfig
    stabilize: StabilizeConfig

    def validate(self) -> None:
        self.pins.validate()
        self.control.validate()
        self.imu.validate()
        self.safety.validate()
        self.monitor.validate()
        self.stabilize.validate()


def _section(data: dict[str, object], name: str) -> dict[str, object]:
    value = data.get(name, {})
    if not isinstance(value, dict):
        raise ConfigError(f"Section [{name}] must be a table.")
    return value


def load_config(path: Path) -> AppConfig:
    with path.open("rb") as handle:
        raw = tomllib.load(handle)

    pins_raw = _section(raw, "pins")
    control_raw = _section(raw, "control")
    hardware_raw = _section(raw, "hardware")
    imu_raw = _section(raw, "imu")
    paths_raw = _section(raw, "paths")
    safety_raw = _section(raw, "safety")
    monitor_raw = _section(raw, "monitor")
    stabilize_raw = _section(raw, "stabilize")

    config = AppConfig(
        pins=PinConfig(
            rpwm=int(pins_raw.get("rpwm", 12)),
            lpwm=int(pins_raw.get("lpwm", 13)),
            r_en=int(pins_raw.get("r_en", 23)),
            l_en=int(pins_raw.get("l_en", 24)),
            encoder_a=int(pins_raw.get("encoder_a", 5)),
            encoder_b=int(pins_raw.get("encoder_b", 4)),
        ),
        control=ControlConfig(
            encoder_counts_per_wheel_rev=int(
                control_raw.get("encoder_counts_per_wheel_rev", 0)
            ),
            kp=float(control_raw.get("kp", 0.0012)),
            ki=float(control_raw.get("ki", 0.0008)),
            kd=float(control_raw.get("kd", 0.0)),
            pwm_hz=int(control_raw.get("pwm_hz", 20000)),
            control_hz=int(control_raw.get("control_hz", 100)),
            max_duty=float(control_raw.get("max_duty", 0.35)),
            max_target_rpm=float(control_raw.get("max_target_rpm", 300.0)),
            setpoint_slew_rpm_per_s=float(
                control_raw.get("setpoint_slew_rpm_per_s", 150.0)
            ),
        ),
        hardware=HardwareConfig(
            invert_motor=bool(hardware_raw.get("invert_motor", False)),
            invert_encoder=bool(hardware_raw.get("invert_encoder", False)),
        ),
        imu=ImuConfig(
            bus=int(imu_raw.get("bus", 1)),
            address=int(imu_raw.get("address", 0x4A)),
            mount_y_degrees=float(imu_raw.get("mount_y_degrees", 0.0)),
        ),
        paths=PathConfig(
            log_dir=(path.parent / str(paths_raw.get("log_dir", "logs"))).resolve()
        ),
        safety=SafetyConfig(
            brake_hold_seconds=float(safety_raw.get("brake_hold_seconds", 0.25))
        ),
        monitor=MonitorConfig(
            print_interval_s=float(monitor_raw.get("print_interval_s", 0.25))
        ),
        stabilize=StabilizeConfig(
            kp=float(stabilize_raw.get("kp", 0.010)),
            ki=float(stabilize_raw.get("ki", 0.001)),
            kd=float(stabilize_raw.get("kd", 0.0005)),
            control_hz=int(stabilize_raw.get("control_hz", 100)),
            max_duty=float(stabilize_raw.get("max_duty", 0.20)),
        ),
    )
    config.validate()
    return config
