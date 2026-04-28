from __future__ import annotations

import argparse
from contextlib import ExitStack
from datetime import datetime, timezone
import logging
from pathlib import Path
import time

from reaction_wheel.config import AppConfig, ConfigError, load_config
from reaction_wheel.control import PIController, SetpointSlewLimiter
from reaction_wheel.hardware import Bts7960Driver, GpioChip, HardwareError, QuadratureEncoder
from reaction_wheel.imu import create_imu
from reaction_wheel.logging_utils import CsvRunLogger
from reaction_wheel.speed import (
    radians_per_second_to_degrees_per_second,
    radians_per_second_to_rpm,
    rpm_from_counts,
)

LOGGER = logging.getLogger(__name__)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Reaction wheel controller")
    parser.add_argument(
        "--config",
        type=Path,
        default=Path("config.toml"),
        help="Path to the config TOML file.",
    )

    subparsers = parser.add_subparsers(dest="command", required=True)

    spin_parser = subparsers.add_parser("spin", help="Run closed-loop wheel speed control.")
    spin_parser.add_argument("--rpm", type=float, required=True, help="Signed target RPM.")
    spin_parser.add_argument(
        "--seconds",
        type=float,
        required=True,
        help="How long to regulate the target speed.",
    )

    subparsers.add_parser("stop", help="Brake and disarm the motor driver.")

    monitor_parser = subparsers.add_parser(
        "monitor",
        help="Print encoder and IMU telemetry without commanding motion.",
    )
    monitor_parser.add_argument(
        "--seconds",
        type=float,
        default=None,
        help="Optional duration; otherwise runs until Ctrl-C.",
    )

    stabilize_parser = subparsers.add_parser(
        "stabilize",
        help="Use IMU platform RPM feedback to reject disturbances and hold near zero RPM.",
    )
    stabilize_parser.add_argument(
        "--seconds",
        type=float,
        default=None,
        help="Optional duration; otherwise runs until Ctrl-C.",
    )
    stabilize_parser.add_argument(
        "--gyro-axis",
        choices=("x", "y", "z"),
        default="z",
        help="IMU gyro axis to treat as the platform rotation axis.",
    )

    plot_parser = subparsers.add_parser("plot", help="Plot a CSV run log.")
    plot_parser.add_argument(
        "csv",
        type=Path,
        nargs="?",
        default=None,
        help="CSV log file to plot. Defaults to the most recent log in log_dir.",
    )
    plot_parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Output PNG path. Defaults to <csv>.png next to the CSV.",
    )
    plot_parser.add_argument(
        "--response",
        action="store_true",
        help="Generate a time/response graph instead of the full diagnostic plot.",
    )

    return parser


def _setup_logging() -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")


def _safe_brake_and_disarm(driver: Bts7960Driver, hold_seconds: float) -> None:
    try:
        driver.brake()
        if hold_seconds > 0:
            time.sleep(hold_seconds)
    finally:
        driver.disarm()


def _platform_rpm_from_sample(imu_sample, gyro_axis: str) -> float | None:
    angular_rate = getattr(imu_sample, f"gyro_{gyro_axis}")
    if angular_rate is None:
        return None
    return radians_per_second_to_rpm(angular_rate)


def _log_row(
    command: str,
    monotonic_s: float,
    target_rpm: float,
    commanded_rpm: float,
    measured_rpm: float,
    duty: float,
    encoder_count: int,
    controller_error: float,
    imu_sample,
) -> dict[str, object]:
    row = {
        "wall_time_iso": datetime.now(timezone.utc).isoformat(),
        "monotonic_s": f"{monotonic_s:.6f}",
        "command": command,
        "target_rpm": f"{target_rpm:.4f}",
        "commanded_rpm": f"{commanded_rpm:.4f}",
        "measured_rpm": f"{measured_rpm:.4f}",
        "duty": f"{duty:.6f}",
        "encoder_count": encoder_count,
        "controller_error": f"{controller_error:.4f}",
        "imu_healthy": imu_sample.healthy,
        "imu_status": imu_sample.status,
        "quaternion_i": imu_sample.quaternion_i,
        "quaternion_j": imu_sample.quaternion_j,
        "quaternion_k": imu_sample.quaternion_k,
        "quaternion_real": imu_sample.quaternion_real,
        "gyro_x": imu_sample.gyro_x,
        "gyro_y": imu_sample.gyro_y,
        "gyro_z": imu_sample.gyro_z,
    }
    return row


def run_spin(config: AppConfig, rpm: float, seconds: float) -> int:
    config.control.validate_for_spin(rpm)
    if seconds <= 0:
        raise ConfigError("--seconds must be positive.")

    with ExitStack() as stack:
        chip = GpioChip()
        stack.callback(chip.close)

        driver = Bts7960Driver(
            chip=chip,
            pins=config.pins,
            pwm_hz=config.control.pwm_hz,
            max_duty=config.control.max_duty,
            invert_motor=config.hardware.invert_motor,
        )
        stack.callback(driver.close)

        encoder = QuadratureEncoder(
            chip=chip,
            pin_a=config.pins.encoder_a,
            pin_b=config.pins.encoder_b,
            invert=config.hardware.invert_encoder,
        )
        stack.callback(encoder.close)

        imu = create_imu(config.imu)
        stack.callback(imu.close)

        run_logger = CsvRunLogger(config.paths.log_dir, prefix="spin")
        stack.callback(run_logger.close)

        controller = PIController(
            kp=config.control.kp,
            ki=config.control.ki,
            kd=config.control.kd,
            max_output=config.control.max_duty,
        )
        slew_limiter = SetpointSlewLimiter(config.control.setpoint_slew_rpm_per_s)

        LOGGER.info(
            "Starting closed-loop spin: target=%s RPM duration=%s s log=%s",
            rpm,
            seconds,
            run_logger.path,
        )

        period = 1.0 / config.control.control_hz
        start_monotonic = time.monotonic()
        next_tick = start_monotonic
        previous_count = encoder.count()
        previous_time = start_monotonic
        next_print = start_monotonic

        try:
            while True:
                now = time.monotonic()
                elapsed = now - start_monotonic
                if elapsed >= seconds:
                    break

                count = encoder.count()
                dt = max(now - previous_time, 1e-6)
                measured_rpm = rpm_from_counts(
                    previous_count,
                    count,
                    dt,
                    config.control.encoder_counts_per_wheel_rev,
                )
                previous_count = count
                previous_time = now

                commanded_rpm = slew_limiter.step(rpm, dt)
                duty, error = controller.update(commanded_rpm, measured_rpm, dt)
                driver.apply_signed_duty(duty)

                imu_sample = imu.sample()
                run_logger.write(
                    _log_row(
                        command="spin",
                        monotonic_s=elapsed,
                        target_rpm=rpm,
                        commanded_rpm=commanded_rpm,
                        measured_rpm=measured_rpm,
                        duty=duty,
                        encoder_count=count,
                        controller_error=error,
                        imu_sample=imu_sample,
                    )
                )

                if now >= next_print:
                    LOGGER.info(
                        "rpm target=%7.2f commanded=%7.2f measured=%7.2f duty=%0.4f count=%d imu=%s",
                        rpm,
                        commanded_rpm,
                        measured_rpm,
                        duty,
                        count,
                        imu_sample.status,
                    )
                    next_print = now + config.monitor.print_interval_s

                next_tick += period
                sleep_time = next_tick - time.monotonic()
                if sleep_time > 0:
                    time.sleep(sleep_time)
                else:
                    next_tick = time.monotonic()
        finally:
            _safe_brake_and_disarm(driver, config.safety.brake_hold_seconds)

    return 0


def run_stop(config: AppConfig) -> int:
    with ExitStack() as stack:
        chip = GpioChip()
        stack.callback(chip.close)

        driver = Bts7960Driver(
            chip=chip,
            pins=config.pins,
            pwm_hz=config.control.pwm_hz,
            max_duty=config.control.max_duty,
            invert_motor=config.hardware.invert_motor,
        )
        stack.callback(driver.close)

        LOGGER.info("Braking motor driver for %s s, then disarming.", config.safety.brake_hold_seconds)
        _safe_brake_and_disarm(driver, config.safety.brake_hold_seconds)
    return 0


def run_monitor(config: AppConfig, seconds: float | None) -> int:
    if seconds is not None and seconds <= 0:
        raise ConfigError("--seconds must be positive when provided.")

    with ExitStack() as stack:
        chip = GpioChip()
        stack.callback(chip.close)

        driver = Bts7960Driver(
            chip=chip,
            pins=config.pins,
            pwm_hz=config.control.pwm_hz,
            max_duty=config.control.max_duty,
            invert_motor=config.hardware.invert_motor,
        )
        stack.callback(driver.close)
        driver.disarm()

        encoder = QuadratureEncoder(
            chip=chip,
            pin_a=config.pins.encoder_a,
            pin_b=config.pins.encoder_b,
            invert=config.hardware.invert_encoder,
        )
        stack.callback(encoder.close)

        imu = create_imu(config.imu)
        stack.callback(imu.close)

        start_monotonic = time.monotonic()
        previous_time = start_monotonic
        previous_count = encoder.count()

        LOGGER.info("Monitoring encoder and IMU telemetry. Press Ctrl-C to exit.")
        counts_configured = config.control.encoder_counts_per_wheel_rev > 0

        while True:
            now = time.monotonic()
            if seconds is not None and (now - start_monotonic) >= seconds:
                break

            count = encoder.count()
            dt = max(now - previous_time, 1e-6)
            rpm = 0.0
            if counts_configured:
                rpm = rpm_from_counts(
                    previous_count,
                    count,
                    dt,
                    config.control.encoder_counts_per_wheel_rev,
                )
            previous_time = now
            previous_count = count

            imu_sample = imu.sample()
            message = f"elapsed={now - start_monotonic:.2f}s count={count}"
            if counts_configured:
                message += f" rpm={rpm:.2f}"
            else:
                message += " rpm=n/a"
            if imu_sample.gyro_z is not None:
                message += (
                    f" platform_z_deg_s="
                    f"{radians_per_second_to_degrees_per_second(imu_sample.gyro_z):+.2f}"
                )
                message += f" platform_z_rpm={radians_per_second_to_rpm(imu_sample.gyro_z):+.2f}"
            else:
                message += " platform_z_deg_s=n/a platform_z_rpm=n/a"
            message += f" imu={imu_sample.status}"
            print(message)
            time.sleep(config.monitor.print_interval_s)
    return 0


def run_stabilize(config: AppConfig, seconds: float | None, gyro_axis: str) -> int:
    if seconds is not None and seconds <= 0:
        raise ConfigError("--seconds must be positive when provided.")

    with ExitStack() as stack:
        chip = GpioChip()
        stack.callback(chip.close)

        driver = Bts7960Driver(
            chip=chip,
            pins=config.pins,
            pwm_hz=config.control.pwm_hz,
            max_duty=config.stabilize.max_duty,
            invert_motor=config.hardware.invert_motor,
        )
        stack.callback(driver.close)

        encoder = QuadratureEncoder(
            chip=chip,
            pin_a=config.pins.encoder_a,
            pin_b=config.pins.encoder_b,
            invert=config.hardware.invert_encoder,
        )
        stack.callback(encoder.close)

        imu = create_imu(config.imu)
        stack.callback(imu.close)

        run_logger = CsvRunLogger(config.paths.log_dir, prefix="stabilize")
        stack.callback(run_logger.close)

        controller = PIController(
            kp=config.stabilize.kp,
            ki=config.stabilize.ki,
            kd=config.stabilize.kd,
            max_output=config.stabilize.max_duty,
        )

        counts_configured = config.control.encoder_counts_per_wheel_rev > 0
        period = 1.0 / config.stabilize.control_hz
        start_monotonic = time.monotonic()
        next_tick = start_monotonic
        previous_time = start_monotonic
        previous_count = encoder.count()
        next_print = start_monotonic
        target_platform_rpm = 0.0

        LOGGER.info(
            (
                "Starting platform stabilization: target_platform_rpm=%s axis=%s "
                "duration=%s s max_duty=%s log=%s"
            ),
            target_platform_rpm,
            gyro_axis,
            f"{seconds:.2f}" if seconds is not None else "until Ctrl-C",
            config.stabilize.max_duty,
            run_logger.path,
        )

        try:
            while True:
                now = time.monotonic()
                elapsed = now - start_monotonic
                if seconds is not None and elapsed >= seconds:
                    break

                count = encoder.count()
                dt = max(now - previous_time, 1e-6)
                wheel_rpm = rpm_from_counts(
                    previous_count,
                    count,
                    dt,
                    config.control.encoder_counts_per_wheel_rev,
                )
                previous_count = count
                previous_time = now

                imu_sample = imu.sample()
                platform_rpm = _platform_rpm_from_sample(imu_sample, gyro_axis)
                if not imu_sample.healthy or platform_rpm is None:
                    raise HardwareError(
                        f"IMU did not provide a healthy gyro_{gyro_axis} sample: "
                        f"{imu_sample.status}"
                    )

                duty, error = controller.update(target_platform_rpm, platform_rpm, dt)
                driver.apply_signed_duty(duty)

                run_logger.write(
                    _log_row(
                        command="stabilize",
                        monotonic_s=elapsed,
                        target_rpm=target_platform_rpm,
                        commanded_rpm=0.0,
                        measured_rpm=platform_rpm,
                        duty=duty,
                        encoder_count=count,
                        controller_error=error,
                        imu_sample=imu_sample,
                    )
                )

                if now >= next_print:
                    wheel_rpm_text = f"{wheel_rpm:+7.2f}" if counts_configured else "n/a"
                    LOGGER.info(
                        (
                            "platform_target=%+7.2f platform_rpm=%+7.2f wheel_rpm=%s "
                            "duty=%+0.4f axis=%s imu=%s"
                        ),
                        target_platform_rpm,
                        platform_rpm,
                        wheel_rpm_text,
                        duty,
                        gyro_axis,
                        imu_sample.status,
                    )
                    next_print = now + config.monitor.print_interval_s

                next_tick += period
                sleep_time = next_tick - time.monotonic()
                if sleep_time > 0:
                    time.sleep(sleep_time)
                else:
                    next_tick = time.monotonic()
        finally:
            _safe_brake_and_disarm(driver, config.safety.brake_hold_seconds)

    return 0


def run_plot(config: AppConfig, csv_path: Path | None, output_path: Path | None, response: bool = False) -> int:
    from reaction_wheel.plot import plot_response, plot_run

    if csv_path is None:
        logs = sorted(config.paths.log_dir.glob("*.csv"))
        if not logs:
            LOGGER.error("No CSV logs found in %s", config.paths.log_dir)
            return 1
        csv_path = logs[-1]
        LOGGER.info("Using most recent log: %s", csv_path)

    out = plot_response(csv_path, output_path) if response else plot_run(csv_path, output_path)
    LOGGER.info("Plot saved to %s", out)
    return 0


def main(argv: list[str] | None = None) -> int:
    _setup_logging()
    parser = build_parser()
    args = parser.parse_args(argv)

    try:
        config = load_config(args.config.resolve())
        if args.command == "spin":
            return run_spin(config, args.rpm, args.seconds)
        if args.command == "stop":
            return run_stop(config)
        if args.command == "monitor":
            return run_monitor(config, args.seconds)
        if args.command == "stabilize":
            return run_stabilize(config, args.seconds, args.gyro_axis)
        if args.command == "plot":
            return run_plot(config, args.csv, args.output, args.response)
    except KeyboardInterrupt:
        LOGGER.warning("Interrupted by user.")
        return 130
    except ConfigError as exc:
        LOGGER.error("Configuration error: %s", exc)
        return 2
    except HardwareError as exc:
        LOGGER.error("Hardware error: %s", exc)
        return 1
    except Exception as exc:
        LOGGER.exception("Runtime failure: %s", exc)
        return 1

    parser.error(f"Unknown command {args.command}")
    return 2
