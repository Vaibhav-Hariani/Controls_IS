from pytest import approx

from src.traxxas_input_node import steering_pulse_to_angle, throttle_pulse_to_velocity
from src.vesc_drive_harness import SteeringCalibration, VelocityCalibration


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
