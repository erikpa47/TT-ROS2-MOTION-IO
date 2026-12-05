"""Register definitions and bit-field helpers for the ASIC V1 interface."""

DEVICE_ID = 0x00
VERSION = 0x01
CONTROL = 0x02
STATUS = 0x03
INTERRUPT_ENABLE = 0x04
INTERRUPT_STATUS = 0x05

PWM_LEFT = 0x10
PWM_RIGHT = 0x11
MOTOR_DIRECTION = 0x12
MOTOR_ENABLE = 0x13

ENC_L_LOW = 0x20
ENC_L_HIGH = 0x21
ENC_R_LOW = 0x22
ENC_R_HIGH = 0x23
ENC_CONTROL = 0x24
ENC_STATUS = 0x25

GPIO_DATA = 0x30
GPIO_DIR = 0x31
GPIO_INPUT = 0x32

EXPECTED_DEVICE_ID = 0xA7
EXPECTED_VERSION = 0x01

STATUS_ESTOP_ACTIVE = 1 << 0
STATUS_MOTOR_ENABLE = 1 << 1
STATUS_SPI_FRAME_ERROR = 1 << 2


def signed_16(value: int) -> int:
    """Convert an unsigned 16-bit counter value to signed two's complement."""
    value &= 0xFFFF
    return value - 0x10000 if value & 0x8000 else value


def wrapped_delta(current: int, previous: int) -> int:
    """Return the shortest signed delta between successive 16-bit samples."""
    return ((current - previous + 0x8000) & 0xFFFF) - 0x8000
