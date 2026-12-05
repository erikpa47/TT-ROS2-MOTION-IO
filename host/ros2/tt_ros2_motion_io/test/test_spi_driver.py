"""Unit tests for the ROS 2 host-side SPI register driver."""

from tt_ros2_motion_io import register_map as reg
from tt_ros2_motion_io.spi_driver import MotionIoSpi


class FakeSpi:
    def __init__(self, responses=None):
        self.responses = responses or {}
        self.transactions = []

    def xfer2(self, payload):
        self.transactions.append(list(payload))
        return [0x00, self.responses.get(payload[0], 0x00)]


def make_driver(responses=None):
    fake = FakeSpi(responses)
    return MotionIoSpi(spi=fake), fake


def test_read_and_write_register_frames():
    driver, fake = make_driver({0x80 | reg.DEVICE_ID: 0xA7})
    assert driver.read_reg(reg.DEVICE_ID) == 0xA7
    driver.write_reg(reg.PWM_LEFT, 0x5A)
    assert fake.transactions == [[0x80, 0x00], [reg.PWM_LEFT, 0x5A]]


def test_left_encoder_is_signed_little_endian_snapshot():
    driver, fake = make_driver({
        0x80 | reg.ENC_L_LOW: 0xFE,
        0x80 | reg.ENC_L_HIGH: 0xFF,
    })
    assert driver.read_encoder_left() == -2
    assert fake.transactions == [[0xA0, 0x00], [0xA1, 0x00]]


def test_motor_command_rearms_both_enable_keys_after_watchdog_stop():
    driver, fake = make_driver()
    driver.set_motor_command(100, 120, 0b0101, enabled=True)
    assert fake.transactions == [
        [reg.PWM_LEFT, 100],
        [reg.PWM_RIGHT, 120],
        [reg.MOTOR_DIRECTION, 0b0101],
        [reg.CONTROL, 0x01],
        [reg.MOTOR_ENABLE, 0x01],
    ]


def test_stop_disables_pwm_and_both_motor_enable_keys():
    driver, fake = make_driver()
    driver.stop()
    assert fake.transactions == [
        [reg.PWM_LEFT, 0],
        [reg.PWM_RIGHT, 0],
        [reg.MOTOR_ENABLE, 0],
        [reg.CONTROL, 0],
    ]


def test_counter_helpers_cover_signed_values_and_wraparound():
    assert reg.signed_16(0x7FFF) == 32767
    assert reg.signed_16(0x8000) == -32768
    assert reg.signed_16(0xFFFF) == -1
    assert reg.wrapped_delta(2, 0xFFFE) == 4
    assert reg.wrapped_delta(0xFFFE, 2) == -4
