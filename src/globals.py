"""Global configuration for the Controls_IS VESC pipeline."""

PORT = "/dev/ttyACM0"
BAUDRATE = 115200
WRITE_DELAY_S = 0.01
DRY_RUN_VESC = True

MIN_ANGLE_DEG = -30.0
CENTER_ANGLE_DEG = 0.0
MAX_ANGLE_DEG = 30.0

MIN_SERVO_POS = 0.15
CENTER_SERVO_POS = 0.50
MAX_SERVO_POS = 0.85

WHEEL_DIAMETER_M = 0.10
GEAR_RATIO = 1.0
MOTOR_POLE_PAIRS = 7
MAX_ERPM = 20000

START_ANGLE_DEG = 0.0
START_VELOCITY_MPS = 0.0
ANGLE_STEP_DEG = 1.0
VELOCITY_STEP_MPS = 0.1

# Raspberry Pi BCM GPIO pins connected to Traxxas receiver channel 1
# (steering) and channel 2 (throttle) PWM outputs.
RECEIVER_STEERING_PIN = 17
RECEIVER_THROTTLE_PIN = 27

# Standard RC PWM calibration, in microseconds. This assumes the TQ throttle
# neutral adjustment is in its default 50/50 position.
RECEIVER_MIN_PULSE_US = 1000
RECEIVER_CENTER_PULSE_US = 1500
RECEIVER_MAX_PULSE_US = 2000
RECEIVER_DEADBAND_US = 25
RECEIVER_SIGNAL_TIMEOUT_S = 0.25
RECEIVER_PUBLISH_HZ = 30

# Throttle stick full-scale target speed.
RECEIVER_MAX_FORWARD_VELOCITY_MPS = 1.0
RECEIVER_MAX_REVERSE_VELOCITY_MPS = 0.5

# Optical mouse sensors (USB HID / evdev).
# Leave empty to auto-detect the first two mice found on the system.
MOUSE_0_DEVICE = ""
MOUSE_1_DEVICE = ""
MOUSE_PUBLISH_HZ = 100

# VESC IMU polling.
VESC_IMU_POLL_HZ = 50
# Bitmask for COMM_GET_IMU_DATA: bit0=roll/pitch/yaw, bit1=accel, bit2=gyro
VESC_IMU_MASK = 0x07


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(value, upper))
