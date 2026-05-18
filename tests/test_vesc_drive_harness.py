from pytest import approx

from src.traxxas_input_node import steering_pulse_to_angle, throttle_pulse_to_velocity
from src.vesc_drive_harness import SteeringCalibration, VelocityCalibration, ForceCalibration


def test_angle_to_servo_position_center_and_limits():
    calibration = SteeringCalibration()

    assert calibration.angle_to_servo_pos(0.0) == 0.50
    assert calibration.angle_to_servo_pos(-90.0) == 0.15
    assert calibration.angle_to_servo_pos(90.0) == 0.85


def test_angle_to_servo_position_interpolates_each_side():
    calibration = SteeringCalibration()

    assert calibration.angle_to_servo_pos(-15.0) == approx(0.325)
    assert calibration.angle_to_servo_pos(15.0) == approx(0.675)


def test_velocity_to_erpm_uses_wheel_and_motor_calibration():
    calibration = VelocityCalibration(
        wheel_diameter_m=0.10,
        gear_ratio=2.0,
        motor_pole_pairs=7,
        max_erpm=20000,
    )

    assert calibration.velocity_to_erpm(1.0) == 2674
    assert calibration.velocity_to_erpm(-1.0) == -2674


def test_velocity_to_erpm_clamps_to_limit():
    calibration = VelocityCalibration(max_erpm=100)

    assert calibration.velocity_to_erpm(100.0) == 100
    assert calibration.velocity_to_erpm(-100.0) == -100


def test_receiver_steering_pulse_mapping():
    assert steering_pulse_to_angle(1000) == approx(-30.0)
    assert steering_pulse_to_angle(1500) == approx(0.0)
    assert steering_pulse_to_angle(2000) == approx(30.0)


def test_receiver_throttle_pulse_mapping_and_deadband():
    assert throttle_pulse_to_velocity(1000) == approx(-0.5)
    assert throttle_pulse_to_velocity(1500) == approx(0.0)
    assert throttle_pulse_to_velocity(1510) == approx(0.0)
    assert throttle_pulse_to_velocity(2000) == approx(1.0)


def test_force_to_current_basic():
    cal = ForceCalibration(
        wheel_radius_m=0.05,
        gear_ratio=2.0,
        torque_constant_nm_per_a=0.1,
        max_current_a=50.0,
    )
    # 10 N at wheel → 0.5 N·m wheel torque → 0.25 N·m motor torque → 2.5 A
    assert cal.force_to_current(10.0) == approx(2.5)


def test_force_to_current_sign():
    cal = ForceCalibration(
        wheel_radius_m=0.05,
        gear_ratio=1.0,
        torque_constant_nm_per_a=0.1,
        max_current_a=50.0,
    )
    assert cal.force_to_current(-10.0) == approx(-5.0)


def test_force_to_current_clamps_to_limit():
    cal = ForceCalibration(
        wheel_radius_m=0.05,
        gear_ratio=1.0,
        torque_constant_nm_per_a=0.1,
        max_current_a=1.0,
    )
    assert cal.force_to_current(1000.0) == approx(1.0)
    assert cal.force_to_current(-1000.0) == approx(-1.0)
