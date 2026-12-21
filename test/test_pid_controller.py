from underwater_motor_sim.motor_controller import PIDController


def create_pid():
    return PIDController(
        kp=2.0,
        ki=0.5,
        kd=0.05,
        integral_limit=100.0,
        output_limit=300.0,
        derivative_filter=0.1
    )


def test_pid_zero_error():
    pid = create_pid()

    output = pid.update(50.0, 50.0, 0.02)

    assert output == 0.0


def test_pid_positive_error():
    pid = create_pid()

    output = pid.update(50.0, 40.0, 0.02)

    assert output > 0.0


def test_pid_negative_error():
    pid = create_pid()

    output = pid.update(40.0, 50.0, 0.02)

    assert output < 0.0


def test_pid_output_limit():
    pid = PIDController(
        kp=10.0,
        ki=0.0,
        kd=0.0,
        integral_limit=100.0,
        output_limit=100.0,
        derivative_filter=0.1
    )

    output = pid.update(100.0, 0.0, 0.02)

    assert output == 100.0


def test_pid_integral_limit():
    pid = PIDController(
        kp=0.0,
        ki=1.0,
        kd=0.0,
        integral_limit=5.0,
        output_limit=300.0,
        derivative_filter=0.1
    )

    for _ in range(100):
        pid.update(10.0, 0.0, 0.1)

    assert pid.integral <= 5.0
    assert pid.integral >= -5.0


def test_pid_reset():
    pid = create_pid()

    pid.update(50.0, 40.0, 0.02)
    pid.reset()

    assert pid.integral == 0.0
    assert pid.previous_error == 0.0
    assert pid.filtered_derivative == 0.0
    assert pid.initialized is False
