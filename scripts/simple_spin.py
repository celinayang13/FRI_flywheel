#!/usr/bin/env python3
from __future__ import annotations

import argparse
from contextlib import ExitStack
import logging
from pathlib import Path
import time

from reaction_wheel.config import ConfigError, load_config
from reaction_wheel.hardware import Bts7960Driver, GpioChip, HardwareError, QuadratureEncoder
from reaction_wheel.imu import create_imu
from reaction_wheel.speed import radians_per_second_to_rpm, rpm_from_counts


LOGGER = logging.getLogger(__name__)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Simple open-loop BTS7960 spin test.",
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=Path("config.toml"),
        help="Path to config.toml",
    )
    parser.add_argument(
        "--duty",
        type=float,
        default=0.25,
        help="Signed duty command in the range [-1.0, 1.0].",
    )
    parser.add_argument(
        "--seconds",
        type=float,
        default=3.0,
        help="How long to hold the duty command.",
    )
    parser.add_argument(
        "--brake-seconds",
        type=float,
        default=0.25,
        help="How long to hold brake before disarming.",
    )
    parser.add_argument(
        "--interval",
        type=float,
        default=0.1,
        help="Seconds between encoder status prints while spinning.",
    )
    parser.add_argument(
        "--no-encoder",
        action="store_true",
        help="Disable encoder readout and only drive the motor.",
    )
    parser.add_argument(
        "--no-imu",
        action="store_true",
        help="Disable IMU telemetry and only show encoder data.",
    )
    return parser


def safe_brake_and_disarm(driver: Bts7960Driver, brake_seconds: float) -> None:
    try:
        driver.brake()
        if brake_seconds > 0:
            time.sleep(brake_seconds)
    finally:
        driver.disarm()


def main(argv: list[str] | None = None) -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    args = build_parser().parse_args(argv)

    if args.seconds <= 0:
        raise SystemExit("--seconds must be positive.")
    if args.brake_seconds < 0:
        raise SystemExit("--brake-seconds must be >= 0.")
    if args.interval <= 0:
        raise SystemExit("--interval must be positive.")
    if abs(args.duty) > 1.0:
        raise SystemExit("--duty must be between -1.0 and 1.0.")

    try:
        config = load_config(args.config.resolve())
        with ExitStack() as stack:
            chip = GpioChip()
            stack.callback(chip.close)

            driver = Bts7960Driver(
                chip=chip,
                pins=config.pins,
                pwm_hz=config.control.pwm_hz,
                max_duty=1.0,
                invert_motor=config.hardware.invert_motor,
            )
            stack.callback(driver.close)

            encoder = None
            if not args.no_encoder:
                encoder = QuadratureEncoder(
                    chip=chip,
                    pin_a=config.pins.encoder_a,
                    pin_b=config.pins.encoder_b,
                    invert=config.hardware.invert_encoder,
                )
                stack.callback(encoder.close)

            imu = None
            if not args.no_imu:
                imu = create_imu(config.imu)
                stack.callback(imu.close)

            LOGGER.info(
                "Open-loop spin test starting: duty=%0.3f seconds=%0.2f pins=(RPWM=%d LPWM=%d R_EN=%d L_EN=%d)",
                args.duty,
                args.seconds,
                config.pins.rpwm,
                config.pins.lpwm,
                config.pins.r_en,
                config.pins.l_en,
            )
            driver.apply_signed_duty(args.duty)
            start = time.monotonic()
            previous_time = start
            previous_count = encoder.count() if encoder is not None else 0
            counts_configured = config.control.encoder_counts_per_wheel_rev > 0
            while True:
                now = time.monotonic()
                elapsed = now - start
                if elapsed >= args.seconds:
                    break

                if encoder is not None:
                    count = encoder.count()
                    dt = max(now - previous_time, 1e-6)
                    previous_time = now
                    rpm = rpm_from_counts(
                        previous_count,
                        count,
                        dt,
                        config.control.encoder_counts_per_wheel_rev,
                    )

                    imu_rpm = None
                    if imu is not None:
                        imu_sample = imu.sample()
                        if imu_sample.healthy and imu_sample.gyro_z is not None:
                            imu_rpm = radians_per_second_to_rpm(imu_sample.gyro_z)

                    print(
                        f"elapsed={elapsed:5.2f}s duty={args.duty:0.3f} "
                        f"count={count:6d} "
                        f"{f'enc_rpm={rpm:8.2f}' if counts_configured else 'enc_rpm=n/a':>13} "
                        f"{f'imu_rpm={imu_rpm:8.2f}' if imu_rpm is not None else 'imu_rpm=n/a':>13}"
                    )
                    previous_count = count

                remaining = args.seconds - elapsed
                time.sleep(min(args.interval, max(remaining, 0.0)))
            LOGGER.info("Spin interval complete. Braking, then disarming.")
            safe_brake_and_disarm(driver, args.brake_seconds)
        return 0
    except (ConfigError, HardwareError) as exc:
        LOGGER.error("%s", exc)
        return 1
    except KeyboardInterrupt:
        LOGGER.warning("Interrupted by user.")
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
