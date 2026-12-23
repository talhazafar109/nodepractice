"""python3 -m pytest test"""
import math
import os
import sys
from dataclasses import replace

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from aim_motion.controller import (AIM, INTERCEPT, MOVE, MOVE_NONE, TURN, Params,  # noqa: E402
                                   RobotController, Skill, State, wrap_angle)
from aim_motion.sim import SimRobot  # noqa: E402

DT = 0.01


def drive(robot, skill, seconds, p=Params(), controller=None, delay=0.03):
    controller = controller or RobotController()
    states = []
    for _ in range(round(seconds / DT)):
        robot.command(*controller.update(robot.state(), skill, p, DT, delay))
        robot.advance(DT)
        states.append(robot.state())
    return states


def distance(s, x, y):
    return math.hypot(s.x - x, s.y - y)


@pytest.mark.parametrize("x,y,theta", [(2, 0, 0), (0, 1.5, 0), (-1, -1, 2.5), (0.2, 0, 0), (1, 1, -3.1)])
def test_move_arrives_without_overshoot(x, y, theta):
    states = drive(SimRobot(theta=0.7), Skill(MOVE, 1, x, y, theta, 1.0), 5)
    assert distance(states[-1], x, y) < 0.005
    assert abs(wrap_angle(states[-1].theta - theta)) < 0.02
    d = math.hypot(x, y)
    assert max((s.x * x + s.y * y) / d - d for s in states) < 0.01


def test_speed_and_acceleration_limits():
    p = Params()
    states = drive(SimRobot(), Skill(MOVE, 1, 3, 0, 0, 5.0), 5, p)     # over max_speed
    speeds = [math.hypot(s.vx, s.vy) for s in states]
    assert max(speeds) <= p.max_speed + 1e-6
    assert max(b - a for a, b in zip(speeds, speeds[1:])) <= 2 * p.max_accel * DT + 1e-6


def test_skill_speed_is_a_ceiling():
    states = drive(SimRobot(), Skill(MOVE, 1, 2, 0, 0, 0.4), 3)
    assert 0.35 < max(math.hypot(s.vx, s.vy) for s in states) < 0.45


def test_output_is_in_the_robot_frame():
    # facing +y, target at +x is on the right so vy < 0
    c, state = RobotController(), State(0, 0, math.pi / 2)
    for _ in range(20):
        vx, vy, _ = c.update(state, Skill(MOVE, 1, 1, 0, math.pi / 2, 1.0), Params(replan_error=9), DT)
    assert vy < -0.1 and abs(vx) < 1e-6


def test_turns_the_short_way():
    states = drive(SimRobot(theta=3.0), Skill(TURN, 1, theta=-3.0), 2)
    assert abs(wrap_angle(states[-1].theta + 3.0)) < 0.02
    assert all(abs(s.theta) > 2.9 for s in states)


@pytest.mark.parametrize("skill", [TURN, AIM])
def test_turning_skills_stay_put(skill):
    states = drive(SimRobot(1, 1), Skill(skill, 1, x=9, y=9, theta=2.0), 4)
    assert distance(states[-1], 1, 1) < 0.01
    assert abs(states[-1].theta - 2.0) < 0.02


def test_aim_turns_slower_than_turn():
    peak = {k: max(s.omega for s in drive(SimRobot(), Skill(k, 1, theta=2.5), 3)) for k in (TURN, AIM)}
    assert peak[AIM] <= Params().aim_max_omega + 1e-6 < peak[TURN]


def test_intercept_keeps_heading():
    states = drive(SimRobot(theta=1.0), Skill(INTERCEPT, 1, 1, 1, theta=-2.0, speed=1.0), 4)
    assert distance(states[-1], 1, 1) < 0.005
    assert abs(states[-1].theta - 1.0) < 0.02


def test_move_none_is_zero():
    assert RobotController().update(State(0, 0, 0, 1, 1, 1), Skill(MOVE_NONE), Params(), DT) == (0, 0, 0)


@pytest.mark.parametrize("new_id", [1, 2])
def test_target_change_keeps_momentum(new_id):
    robot, c = SimRobot(), RobotController()
    drive(robot, Skill(MOVE, 1, 2, 0, 0, 1.0), 1.0, controller=c)
    states = drive(robot, Skill(MOVE, new_id, 3, 0.5, 0, 1.0), 5, controller=c)
    assert min(math.hypot(s.vx, s.vy) for s in states[:50]) > 0.85
    assert distance(states[-1], 3, 0.5) < 0.005


def test_hold_integral_fixes_a_biased_robot():
    def error(p):
        states = drive(SimRobot(scale=0.85, drift=0.05), Skill(MOVE, 1, 1.5, 0, 0, 1.0), 8, p)
        return distance(states[-1], 1.5, 0)
    without, with_i = error(Params()), error(Params(ki_pos=2.0))
    assert 0.012 < without < 0.025      # drift / kp is about 17 mm
    assert with_i < 0.003


def test_blocked_robot_does_not_lurch_when_released():
    c, p = RobotController(), Params(ki_pos=2.0)
    skill = Skill(MOVE, 1, 3, 0, 0, 1.0)
    for _ in range(500):                        # stuck for 5 s
        vx, vy, _ = c.update(State(0, 0, 0), skill, p, DT, 0.03)
        assert math.hypot(vx, vy) <= p.max_speed
    states = drive(SimRobot(), skill, 6, p, controller=c)
    assert max(s.x for s in states) < 3.01


def test_survives_extra_delay():
    # 80 ms more delay than the controller knows about
    states = drive(SimRobot(delay=0.11), Skill(MOVE, 1, 1, 0, 1.0, 1.0), 6, delay=0.03)
    assert distance(states[-1], 1, 0) < 0.01
    assert max(s.x for s in states) < 1.05


def test_invalid_skills_are_rejected():
    assert not Skill(9).is_valid()
    assert not Skill(MOVE, 1, math.nan, 0, 0, 1).is_valid()
    assert Skill(TURN, 1, math.nan, math.nan, 1.0).is_valid()


def test_zero_speed_does_not_translate():
    states = drive(SimRobot(), replace(Skill(MOVE, 1, 1, 0, 1.0), speed=0.0), 2)
    assert distance(states[-1], 0, 0) < 0.005
