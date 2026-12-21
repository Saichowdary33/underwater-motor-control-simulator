import math

from underwater_motor_sim.motor_controller import velocity_to_rpm, clamp


def test_zero_velocity():
    left, right = velocity_to_rpm(0.0, 0.0, 0.4, 0.1)
    assert left == 0.0
    assert right == 0.0


def test_forward_motion():
    left, right = velocity_to_rpm(0.5, 0.0, 0.4, 0.1)

    expected = 0.5 * 60.0 / (2.0 * math.pi * 0.1)

    assert math.isclose(left, expected)
    assert math.isclose(right, expected)


def test_turning_motion():
    left, right = velocity_to_rpm(0.5, 0.2, 0.4, 0.1)

    assert math.isclose(left, 43.9268, rel_tol=1e-4)
    assert math.isclose(right, 51.5662, rel_tol=1e-4)


def test_reverse_motion():
    left, right = velocity_to_rpm(-0.3, 0.0, 0.4, 0.1)

    assert left < 0
    assert right < 0


def test_rpm_clamping():
    assert clamp(500.0, -300.0, 300.0) == 300.0
    assert clamp(-500.0, -300.0, 300.0) == -300.0
