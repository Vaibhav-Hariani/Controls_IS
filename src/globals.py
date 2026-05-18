"""Global configuration for the Controls_IS VESC pipeline.

To change battery packs, update the BATTERY_* block only.
MOTOR_TORQUE_CONSTANT_NM_PER_A and MAX_CURRENT_A are derived automatically.
"""

import math

# ---------------------------------------------------------------------------
# Serial / VESC connection
# ---------------------------------------------------------------------------
PORT = "/dev/ttyACM0"
BAUDRATE = 115200
WRITE_DELAY_S = 0.01
DRY_RUN_VESC = True

# ---------------------------------------------------------------------------
# Steering geometry
# ---------------------------------------------------------------------------
MIN_ANGLE_DEG = -30.0
CENTER_ANGLE_DEG = 0.0
MAX_ANGLE_DEG = 30.0

MIN_SERVO_POS = 0.15
CENTER_SERVO_POS = 0.50
MAX_SERVO_POS = 0.85

# ---------------------------------------------------------------------------
# Motor — Traxxas Velineon 3500KV
# ---------------------------------------------------------------------------
MOTOR_KV = 3500            # no-load speed constant, RPM / V
MOTOR_POLE_PAIRS = 7       # electrical pole pairs (verify against VESC config)
MAX_ERPM = 60_000          # VESC software ERPM cap (safety ceiling)

WHEEL_DIAMETER_M = 0.10
GEAR_RATIO = 1.0

# Torque constant derived from KV:  Kt [N·m/A] = 60 / (2π × KV)
MOTOR_TORQUE_CONSTANT_NM_PER_A = 60.0 / (2.0 * math.pi * MOTOR_KV)

# ---------------------------------------------------------------------------
# Battery — update this block when swapping packs
# ---------------------------------------------------------------------------
BATTERY_VOLTAGE_V = 7.4    # nominal: 7.4 V for 2S LiPo, 11.1 V for 3S
BATTERY_CAPACITY_AH = 5.0  # pack capacity in amp-hours (e.g. 5000 mAh → 5.0)
BATTERY_MAX_DISCHARGE_C = 25  # C-rating (continuous discharge multiplier)

# Peak continuous current the battery can supply — used to clamp SetCurrent
MAX_CURRENT_A = BATTERY_CAPACITY_AH * BATTERY_MAX_DISCHARGE_C

# ---------------------------------------------------------------------------
# Open-loop pass-through gain  (replace with real controller)
# ---------------------------------------------------------------------------
# F = v_setpoint × gain — proportional thrust until closed-loop is wired in.
OPEN_LOOP_FORCE_GAIN_N_PER_MPS = 10.0

# ---------------------------------------------------------------------------
# Keyboard / debug node
# ---------------------------------------------------------------------------
START_ANGLE_DEG = 0.0
START_VELOCITY_MPS = 0.0
ANGLE_STEP_DEG = 1.0
VELOCITY_STEP_MPS = 0.1

# ---------------------------------------------------------------------------
# Traxxas RC receiver (pigpio / PWM)
# ---------------------------------------------------------------------------
RECEIVER_STEERING_PIN = 17
RECEIVER_THROTTLE_PIN = 27

RECEIVER_MIN_PULSE_US = 1000
RECEIVER_CENTER_PULSE_US = 1500
RECEIVER_MAX_PULSE_US = 2000
RECEIVER_DEADBAND_US = 25
RECEIVER_SIGNAL_TIMEOUT_S = 0.25
RECEIVER_PUBLISH_HZ = 30

RECEIVER_MAX_FORWARD_VELOCITY_MPS = 1.0
RECEIVER_MAX_REVERSE_VELOCITY_MPS = 0.5

# ---------------------------------------------------------------------------
# Optical mouse sensors (USB HID / evdev)
# ---------------------------------------------------------------------------
MOUSE_0_DEVICE = ""   # auto-detect if empty
MOUSE_1_DEVICE = ""
MOUSE_PUBLISH_HZ = 100

# ---------------------------------------------------------------------------
# VESC IMU
# ---------------------------------------------------------------------------
VESC_IMU_POLL_HZ = 50
# Bitmask for COMM_GET_IMU_DATA: bit0=roll/pitch/yaw, bit1=accel, bit2=gyro
VESC_IMU_MASK = 0x07


# ---------------------------------------------------------------------------
# Utility
# ---------------------------------------------------------------------------
def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(value, upper))
