"""Position controller. No ROS in here.

cmd = ref_vel + kp*(ref - pos) + kd*(ref_vel - vel) + integral

ref is a point that moves from the robot to the target within the speed and
accel limits. kd and ki are 0 by default. Units are m, rad, s.
"""

import math
from dataclasses import dataclass

import numpy as np

# SkillCommand.movement_skill values
MOVE_NONE, MOVE, TURN, AIM, INTERCEPT = range(5)


@dataclass(frozen=True)
class Params:
    # Gains
    kp_pos: float = 3.0            # 1/s
    ki_pos: float = 0.0            # only used at the target
    kd_pos: float = 0.0            # on EKF velocity
    kp_theta: float = 4.0
    ki_theta: float = 0.0
    kd_theta: float = 0.0
    # Limits
    max_speed: float = 1.0         # m/s
    max_accel: float = 1.5         # m/s^2
    max_omega: float = 3.0         # rad/s
    max_alpha: float = 10.0        # rad/s^2
    aim_max_omega: float = 1.5     # slower, has the ball
    aim_max_alpha: float = 4.0     # rad/s^2
    max_correction: float = 0.5    # m/s
    max_correction_theta: float = 2.0  # rad/s
    # Integral
    hold_radius: float = 0.06      # m
    hold_angle: float = 0.15       # rad
    max_integral: float = 0.15     # m/s
    max_integral_theta: float = 0.4    # rad/s
    # Reset ref to the robot if the error gets bigger than this
    replan_error: float = 0.20     # m
    replan_angle: float = 0.6      # rad
    # Delay and safety
    actuation_delay: float = 0.03  # s, guess, needs measuring
    max_prediction: float = 0.15   # s
    state_timeout: float = 0.10    # s
    vision_timeout: float = 0.25   # s, max RobotState.age
    skill_timeout: float = 0.30    # s


@dataclass(frozen=True)
class State:
    # field frame
    x: float
    y: float
    theta: float
    vx: float = 0.0
    vy: float = 0.0
    omega: float = 0.0

    def is_finite(self):
        return all(map(math.isfinite, (self.x, self.y, self.theta, self.vx, self.vy, self.omega)))

    def predict(self, dt):
        return State(self.x + self.vx * dt, self.y + self.vy * dt, self.theta + self.omega * dt,
                     self.vx, self.vy, self.omega)


@dataclass(frozen=True)
class Skill:
    movement: int
    request_id: int = 0
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    speed: float = 0.0

    def is_valid(self):
        # only check the fields this skill uses
        used = {MOVE_NONE: (), MOVE: (self.x, self.y, self.theta, self.speed),
                TURN: (self.theta,), AIM: (self.theta,),
                INTERCEPT: (self.x, self.y, self.speed)}.get(self.movement)
        return used is not None and all(map(math.isfinite, used))


def wrap_angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def clip_length(v, limit):
    n = float(np.linalg.norm(v))
    return v * (limit / n) if n > limit else v


@dataclass(frozen=True)
class LoopSettings:
    kp: float
    ki: float
    kd: float
    max_vel: float
    max_acc: float
    max_correction: float
    hold_zone: float
    max_integral: float
    replan_error: float


class TrackingLoop:
    """Used once for (x, y) and once for heading (angle=True)."""

    BRAKE_MARGIN = 0.8       # brake at 80% of max accel
    NEW_GOAL = 0.01          # m or rad, reset integral if goal moves more

    def __init__(self, angle=False):
        self._diff = (lambda a, b: wrap_angle(a - b)) if angle else (lambda a, b: a - b)
        self.reset()

    def reset(self):
        self.ref = None
        self.ref_vel = None
        self.goal = None
        self.integral = 0.0
        self.at_goal = False     # ref has reached the goal

    def step(self, goal, pos, vel, s, dt):
        if self.ref is None or np.linalg.norm(self._diff(self.ref, pos)) > s.replan_error:
            self.ref, self.ref_vel = pos.copy(), vel.copy()
            self.integral = np.zeros_like(pos)
        if self.goal is None or np.linalg.norm(self._diff(goal, self.goal)) > self.NEW_GOAL:
            self.goal = goal.copy()
            self.integral = np.zeros_like(pos)

        self._advance_reference(goal, s, dt)

        error = self._diff(self.ref, pos)
        if s.ki == 0.0:
            self.integral = np.zeros_like(pos)
        elif self.at_goal and np.linalg.norm(error) < s.hold_zone:
            self.integral = clip_length(self.integral + s.ki * error * dt, s.max_integral)

        feedback = s.kp * error + s.kd * (self.ref_vel - vel)
        return self.ref_vel + clip_length(feedback, s.max_correction) + self.integral

    def _advance_reference(self, goal, s, dt):
        to_goal = self._diff(goal, self.ref)
        dist = float(np.linalg.norm(to_goal))
        if dist < 1e-3 and np.linalg.norm(self.ref_vel) <= 2 * s.max_acc * dt:
            self.ref, self.ref_vel, self.at_goal = goal.copy(), np.zeros_like(goal), True
            return
        self.at_goal = False
        # v^2 = 2ad, fastest speed we can still stop from
        speed = min(s.max_vel, math.sqrt(2 * self.BRAKE_MARGIN * s.max_acc * dist), dist / dt)
        wanted = to_goal * (speed / dist) if dist > 0 else np.zeros_like(goal)
        self.ref_vel = self.ref_vel + clip_length(wanted - self.ref_vel, s.max_acc * dt)
        self.ref = self.ref + self.ref_vel * dt


class RobotController:
    def __init__(self):
        self.position = TrackingLoop()
        self.heading = TrackingLoop(angle=True)
        self.reset()

    def reset(self):
        self.position.reset()
        self.heading.reset()
        self._active = None       # (movement, request_id)
        self._hold = None         # (pos, theta) for skills with no target
        self._last_cmd = None     # field frame

    def update(self, state, skill, p, dt, delay=0.0):
        """Returns (vx, vy, omega) in the body frame. delay = time until the command takes effect."""
        if skill.movement == MOVE_NONE:
            self.reset()
            return 0.0, 0.0, 0.0
        s = state.predict(min(max(delay, 0.0), p.max_prediction))
        pos, vel = np.array([s.x, s.y]), np.array([s.vx, s.vy])
        theta, omega = np.array([s.theta]), np.array([s.omega])

        if self._active != (skill.movement, skill.request_id):
            self._active = (skill.movement, skill.request_id)
            # hold where it can stop, not where it is now
            brake = 2 * TrackingLoop.BRAKE_MARGIN * p.max_accel
            self._hold = (pos + vel * np.linalg.norm(vel) / brake, theta.copy())
        if self._last_cmd is None:
            self._last_cmd = vel.copy()

        goal, goal_theta, speed = self._goals(skill, p)
        aiming = skill.movement == AIM
        v = self.position.step(goal, pos, vel, LoopSettings(
            p.kp_pos, p.ki_pos, p.kd_pos, speed, p.max_accel, p.max_correction,
            p.hold_radius, p.max_integral, p.replan_error), dt)
        max_omega = min(p.aim_max_omega, p.max_omega) if aiming else p.max_omega
        w = self.heading.step(goal_theta, theta, omega, LoopSettings(
            p.kp_theta, p.ki_theta, p.kd_theta, max_omega,
            min(p.aim_max_alpha, p.max_alpha) if aiming else p.max_alpha,
            p.max_correction_theta, p.hold_angle, p.max_integral_theta, p.replan_angle), dt)

        # 2x accel here so the feedback still has room while ref is accelerating
        v = clip_length(v, p.max_speed)
        v = self._last_cmd + clip_length(v - self._last_cmd, 2 * p.max_accel * dt)
        self._last_cmd = v
        w = float(np.clip(w[0], -max_omega, max_omega))

        # field -> body
        c, sn = math.cos(s.theta), math.sin(s.theta)
        return float(c * v[0] + sn * v[1]), float(-sn * v[0] + c * v[1]), w

    def _goals(self, skill, p):
        # target pos, target theta, max speed
        hold_pos, hold_theta = self._hold
        target, heading = np.array([skill.x, skill.y]), np.array([wrap_angle(skill.theta)])
        speed = min(max(skill.speed, 0.0), p.max_speed)
        if skill.movement == MOVE:
            return target, heading, speed
        if skill.movement == INTERCEPT:      # no heading given
            return target, hold_theta, speed
        return hold_pos, heading, p.max_speed        # TURN, AIM
