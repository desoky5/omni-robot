import math

from omni_base.kinematics import limit, Mecanum, move, tick_difference
import pytest

ROBOT = Mecanum(wheel_radius=0.04, wheelbase=0.2167, track=0.2455)
OFFSET = Mecanum(wheel_radius=0.04, wheelbase=0.2167, track=0.2455, center_x=-0.033)


def signs(wheels):
    return [round(math.copysign(1, w)) for w in wheels]


def test_directions():
    assert signs(ROBOT.inverse(0.1, 0, 0)) == [1, 1, 1, 1]        # forward
    assert signs(ROBOT.inverse(0, 0.1, 0)) == [-1, 1, 1, -1]      # left
    assert signs(ROBOT.inverse(0, 0, 1.0)) == [-1, 1, -1, 1]      # turn left


def test_forward_speed():
    assert ROBOT.inverse(0.2, 0, 0) == pytest.approx([5.0] * 4)


@pytest.mark.parametrize('robot', [ROBOT, OFFSET])
def test_forward_undoes_inverse(robot):
    twist = (0.12, -0.07, 0.9)
    assert robot.forward(robot.inverse(*twist)) == pytest.approx(twist)


def test_turning_about_the_wheel_centre_moves_base_link_sideways():
    wheels = ROBOT.inverse(0, 0, 1.0)
    assert OFFSET.forward(wheels) == pytest.approx((0, 0.033, 1.0))


def test_limit_keeps_direction():
    assert limit((16, -8, 4, 0), 8.0) == pytest.approx((8, -4, 2, 0))
    assert limit((1, 2, 3, 4), 8.0) == (1, 2, 3, 4)


def test_tick_wraparound():
    assert tick_difference(105, 100) == 5
    assert tick_difference(-2**31 + 2, 2**31 - 3) == 5
    assert tick_difference(2**31 - 3, -2**31 + 2) == -5


def test_move_in_a_circle_returns_to_start():
    pose = (1.0, 2.0, 0.0)
    for _ in range(360):
        pose = move(pose, 0.01, 0.0, math.tau / 360)
    assert pose == pytest.approx((1.0, 2.0, 0.0), abs=1e-6)


def test_move_sideways_uses_heading():
    assert move((0, 0, math.pi / 2), 0, 1.0, 0) == pytest.approx((-1, 0, math.pi / 2))
