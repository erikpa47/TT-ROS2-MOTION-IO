"""Linux spidev driver for the TT-ROS2-MOTION-IO register interface."""

from typing import Optional

from . import register_map as reg

try:
    import spidev
except ImportError:  # Allows documentation and unit-test imports off target.
    spidev = None


class MotionIoSpi:
    """Small synchronous SPI master driver (Mode 0, MSB first)."""

    def __init__(
        self,
        bus: int = 0,
        device: int = 0,
        speed_hz: int = 500_000,
        spi: Optional[object] = None,
    ) -> None:
        self.bus = bus
        self.device = device
        self.speed_hz = speed_hz
        self._spi = spi
        self._owns_spi = spi is None

    @property
    def is_open(self) -> bool:
        return self._spi is not None

    def open(self) -> None:
        if self._spi is not None:
            return
        if spidev is None:
            raise RuntimeError(
                "python3-spidev is not installed. Install it with "
                "'sudo apt install python3-spidev'."
            )
        spi = spidev.SpiDev()
        spi.open(self.bus, self.device)
        spi.mode = 0
        spi.bits_per_word = 8
        spi.max_speed_hz = self.speed_hz
        self._spi = spi

    def close(self) -> None:
        if self._spi is not None and self._owns_spi:
            self._spi.close()
        self._spi = None

    def _transfer(self, command: int, data: int = 0) -> int:
        if self._spi is None:
            raise RuntimeError("SPI device is not open")
        rx = self._spi.xfer2([command & 0xFF, data & 0xFF])
        if len(rx) != 2:
            raise IOError("SPI transfer did not return two bytes")
        return int(rx[1]) & 0xFF

    def write_reg(self, address: int, value: int) -> None:
        if not 0 <= address < 0x80:
            raise ValueError("register address must fit in 7 bits")
        self._transfer(address & 0x7F, value)

    def read_reg(self, address: int) -> int:
        if not 0 <= address < 0x80:
            raise ValueError("register address must fit in 7 bits")
        return self._transfer(0x80 | address, 0)

    def identify(self) -> tuple[int, int]:
        return self.read_reg(reg.DEVICE_ID), self.read_reg(reg.VERSION)

    def set_motor_command(
        self, left_duty: int, right_duty: int, direction: int, enabled: bool
    ) -> None:
        for duty in (left_duty, right_duty):
            if not 0 <= int(duty) <= 255:
                raise ValueError("PWM duty must be in range 0..255")
        self.write_reg(reg.PWM_LEFT, int(left_duty))
        self.write_reg(reg.PWM_RIGHT, int(right_duty))
        self.write_reg(reg.MOTOR_DIRECTION, direction & 0x0F)
        # The software watchdog may have disabled both keys. Re-arm both
        # keys for every valid velocity command after updating safe values.
        if enabled:
            self.enable_driver(True)
        else:
            self.stop()

    def enable_driver(self, enabled: bool) -> None:
        self.write_reg(reg.CONTROL, 0x01 if enabled else 0x00)
        self.write_reg(reg.MOTOR_ENABLE, 0x01 if enabled else 0x00)

    def stop(self) -> None:
        self.write_reg(reg.PWM_LEFT, 0)
        self.write_reg(reg.PWM_RIGHT, 0)
        self.write_reg(reg.MOTOR_ENABLE, 0)
        self.write_reg(reg.CONTROL, 0)

    def read_encoder_left(self) -> int:
        low = self.read_reg(reg.ENC_L_LOW)
        high = self.read_reg(reg.ENC_L_HIGH)
        return reg.signed_16((high << 8) | low)

    def read_encoder_right(self) -> int:
        low = self.read_reg(reg.ENC_R_LOW)
        high = self.read_reg(reg.ENC_R_HIGH)
        return reg.signed_16((high << 8) | low)

    def configure_gpio(self, direction: int, output_value: int = 0) -> None:
        self.write_reg(reg.GPIO_DATA, output_value & 0xFF)
        self.write_reg(reg.GPIO_DIR, direction & 0xFF)

    def read_gpio(self) -> int:
        return self.read_reg(reg.GPIO_INPUT)
