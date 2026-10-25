"""Unit tests for the ROS-independent physics module."""

import math

from brickbot.physics import Brick, Robot
import pytest


GRAVITY = 9.8
DT = 0.001
# number of steps that make up one second of simulated time
ONE_SECOND = int(1.0 / DT)


def test_brick_position_setter() -> None:
    brick = Brick((0.0, 0.0, 0.0), GRAVITY, 0.6, DT)
    brick.position = (1.0, 2.0, 3.0)
    assert brick.position == (1.0, 2.0, 3.0)


def test_drop_gravity_one_step() -> None:
    brick = Brick((1.0, 2.0, 10.0), GRAVITY, 0.6, DT)
    brick.drop_gravity()
    # after one step the velocity is -g*dt, so the brick moves -g*dt^2
    assert brick.position == pytest.approx((1.0, 2.0, 10.0 - GRAVITY * DT**2))


# BEGIN CITATION [3]
def test_drop_gravity_one_second() -> None:
    brick = Brick((1.0, 2.0, 10.0), GRAVITY, 0.6, DT)
    for _ in range(ONE_SECOND):
        brick.drop_gravity()
    # free fall: z = z0 - g*t^2/2, only z changes
    x, y, z = brick.position
    assert x == 1.0
    assert y == 2.0
    assert z == pytest.approx(10.0 - 0.5 * GRAVITY, abs=1e-2)


def test_slide_ramp_flat() -> None:
    brick = Brick((1.0, 2.0, 3.0), GRAVITY, 0.6, DT)
    for _ in range(ONE_SECOND):
        brick.slide_ramp(0.0)
    assert brick.position == pytest.approx((1.0, 2.0, 3.0))


def test_slide_ramp_one_second() -> None:
    angle = math.radians(30)
    brick = Brick((0.0, 0.0, 1.0), GRAVITY, 0.6, DT)
    for _ in range(ONE_SECOND):
        brick.slide_ramp(angle)
    # distance along the ramp: s = g*sin(a)*t^2/2
    s = 0.5 * GRAVITY * math.sin(angle)
    x, y, z = brick.position
    assert x == pytest.approx(s * math.cos(angle), abs=1e-2)
    assert y == 0.0
    assert z == pytest.approx(1.0 - s * math.sin(angle), abs=1e-2)


def test_slide_ramp_stays_on_ramp() -> None:
    angle = math.radians(20)
    brick = Brick((0.0, 0.0, 1.0), GRAVITY, 0.6, DT)
    for _ in range(100):
        brick.slide_ramp(angle)
    # the brick moves along the ramp's surface, so dz/dx = -tan(a)
    x, _, z = brick.position
    assert (z - 1.0) / x == pytest.approx(-math.tan(angle))


def test_slide_ramp_negative_angle() -> None:
    angle = math.radians(30)
    positive = Brick((0.0, 0.0, 1.0), GRAVITY, 0.6, DT)
    negative = Brick((0.0, 0.0, 1.0), GRAVITY, 0.6, DT)
    for _ in range(100):
        positive.slide_ramp(angle)
        negative.slide_ramp(-angle)
    # tilting the other way mirrors the motion in x
    px, py, pz = positive.position
    assert negative.position == pytest.approx((-px, py, pz))


def test_drive_one_step() -> None:
    robot = Robot((1.0, 2.0, 0.5), DT)
    robot.drive((3.0, -2.0))
    assert robot.configuration == pytest.approx((1.0 + 3.0 * DT, 2.0 - 2.0 * DT, 0.5))


def test_drive_one_second() -> None:
    robot = Robot((0.0, 0.0, 0.0), DT)
    for _ in range(ONE_SECOND):
        robot.drive((1.0, 2.0))
    assert robot.configuration == pytest.approx((1.0, 2.0, 0.0))


def test_drive_zero_velocity() -> None:
    robot = Robot((1.0, 2.0, 0.0), DT)
    robot.drive((0.0, 0.0))
    assert robot.configuration == (1.0, 2.0, 0.0)


def test_tilt() -> None:
    robot = Robot((1.0, 2.0, 0.0), DT)
    robot.tilt(0.7)
    assert robot.configuration == (1.0, 2.0, 0.7)
# END CITATION [3]
