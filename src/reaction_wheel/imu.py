from __future__ import annotations

from dataclasses import asdict, dataclass
from math import cos, radians, sin

from reaction_wheel.config import ImuConfig


@dataclass(frozen=True)
class ImuSample:
    healthy: bool
    status: str
    quaternion_i: float | None = None
    quaternion_j: float | None = None
    quaternion_k: float | None = None
    quaternion_real: float | None = None
    gyro_x: float | None = None
    gyro_y: float | None = None
    gyro_z: float | None = None

    def as_dict(self) -> dict[str, object]:
        return asdict(self)


class BaseImu:
    def sample(self) -> ImuSample:
        raise NotImplementedError

    def close(self) -> None:
        return None


class NullImu(BaseImu):
    def __init__(self, status: str) -> None:
        self._status = status

    def sample(self) -> ImuSample:
        return ImuSample(healthy=False, status=self._status)


def _rotate_about_y(
    x: float,
    y: float,
    z: float,
    degrees: float,
) -> tuple[float, float, float]:
    angle = radians(degrees)
    cosine = cos(angle)
    sine = sin(angle)
    return (
        (cosine * x) + (sine * z),
        y,
        (-sine * x) + (cosine * z),
    )


class Bno08xImu(BaseImu):
    def __init__(
        self,
        sensor: object,
        i2c: object,
        status: str = "ok",
        mount_y_degrees: float = 0.0,
    ) -> None:
        self._sensor = sensor
        self._i2c = i2c
        self._status = status
        self._mount_y_degrees = mount_y_degrees

    def sample(self) -> ImuSample:
        try:
            quaternion = getattr(self._sensor, "quaternion")
            gyro = getattr(self._sensor, "gyro")
            gyro_x = gyro[0]
            gyro_y = gyro[1]
            gyro_z = gyro[2]
            if self._mount_y_degrees != 0.0:
                gyro_x, gyro_y, gyro_z = _rotate_about_y(
                    gyro_x,
                    gyro_y,
                    gyro_z,
                    degrees=-self._mount_y_degrees,
                )
            return ImuSample(
                healthy=True,
                status=self._status,
                quaternion_i=quaternion[0],
                quaternion_j=quaternion[1],
                quaternion_k=quaternion[2],
                quaternion_real=quaternion[3],
                gyro_x=gyro_x,
                gyro_y=gyro_y,
                gyro_z=gyro_z,
            )
        except Exception as exc:
            return ImuSample(healthy=False, status=f"sample failed: {exc}")

    def close(self) -> None:
        if hasattr(self._i2c, "deinit"):
            self._i2c.deinit()


def create_imu(config: ImuConfig) -> BaseImu:
    try:
        import board
        import busio
        from adafruit_bno08x import BNO_REPORT_GYROSCOPE, BNO_REPORT_ROTATION_VECTOR
        from adafruit_bno08x.i2c import BNO08X_I2C
    except Exception as exc:
        return NullImu(f"BNO08x dependencies unavailable: {exc}")

    try:
        i2c = busio.I2C(board.SCL, board.SDA)
        sensor = BNO08X_I2C(i2c, address=config.address)
        sensor.enable_feature(BNO_REPORT_ROTATION_VECTOR)
        sensor.enable_feature(BNO_REPORT_GYROSCOPE)
        return Bno08xImu(
            sensor=sensor,
            i2c=i2c,
            status=f"ok on I2C bus {config.bus} address 0x{config.address:02x}",
            mount_y_degrees=config.mount_y_degrees,
        )
    except Exception as exc:
        return NullImu(f"BNO08x init failed: {exc}")
