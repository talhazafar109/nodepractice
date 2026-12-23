"""Motion node: /robot_cmd/skill + /state/robots -> /robot_cmd/velocity

Runs the controller on every /state/robots message. The timer only stops
robots whose state messages stopped coming.
"""

import csv
import math
from dataclasses import fields

import rclpy
from aim_interfaces.msg import RobotState, RobotStatus, SkillCommand, VelocityCommand
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .controller import Params, RobotController, Skill, State

QOS_DEPTH = 10
LOG_COLUMNS = ["t", "robot_id", "request_id", "movement", "goal_x", "goal_y", "goal_theta",
               "x", "y", "theta", "speed", "ref_x", "ref_y", "ref_theta", "cmd_vx", "cmd_vy",
               "cmd_omega", "delay"]


class Robot:
    def __init__(self):
        self.controller = RobotController()
        self.skill = None
        self.skill_time = -math.inf
        self.state_time = -math.inf
        self.last_step = None
        self.radio_delay = 0.0           # s, one way
        self.stop_reason = None


class MotionNode(Node):
    def __init__(self):
        super().__init__("motion")
        # so `ros2 param set` takes 4 as well as 4.0
        any_number = ParameterDescriptor(dynamic_typing=True)
        self.params = Params(**{
            f.name: float(self.declare_parameter(f.name, f.default, any_number).value)
            for f in fields(Params)})
        problem = self._problem_with(self.params)
        if problem:
            raise ValueError(problem)

        path = self.declare_parameter("log_csv", "").value
        self._log_file = open(path, "w", newline="", buffering=1) if path else None
        self._log = csv.writer(self._log_file) if path else None
        if self._log:
            self._log.writerow(LOG_COLUMNS)
        self.add_on_set_parameters_callback(self._on_params)

        self.robots = {}
        self.velocity_pub = self.create_publisher(VelocityCommand, "/robot_cmd/velocity", QOS_DEPTH)
        self.create_subscription(SkillCommand, "/robot_cmd/skill", self._on_skill, QOS_DEPTH)
        self.create_subscription(RobotState, "/state/robots", self._on_state, QOS_DEPTH)
        self.create_subscription(RobotStatus, "/robot/status", self._on_status, QOS_DEPTH)
        self.create_timer(0.02, self._watchdog)
        self.get_logger().info("Motion ready, waiting for /state/robots and /robot_cmd/skill")

    def _on_skill(self, msg):
        robot = self._robot(msg.robot_id)
        robot.skill = Skill(msg.movement_skill, msg.request_id, msg.target_x, msg.target_y,
                            msg.target_theta, msg.speed)
        robot.skill_time = self._now()

    def _on_status(self, msg):
        if math.isfinite(msg.latency_ms) and msg.latency_ms >= 0:
            self._robot(msg.robot_id).radio_delay = msg.latency_ms / 2000.0   # round trip / 2

    def _on_state(self, msg):
        if not msg.our_team:        # ids repeat across teams
            return
        now = self._now()
        robot = self._robot(msg.robot_id)
        robot.state_time = now
        state = State(msg.x, msg.y, msg.theta, msg.vx, msg.vy, msg.omega)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        state_lag = now - stamp

        reason = self._why_stop(robot, state, msg.age, state_lag, now)
        if reason:
            self._stop(msg.robot_id, robot, reason)
            return
        self._set_reason(msg.robot_id, robot, None)

        dt = 0.01 if robot.last_step is None else min(max(now - robot.last_step, 0.001), 0.05)
        robot.last_step = now
        # EKF already predicts up to stamp, so don't add msg.age here
        delay = max(state_lag, 0.0) + robot.radio_delay + self.params.actuation_delay
        velocity = robot.controller.update(state, robot.skill, self.params, dt, delay)
        self._publish(msg.robot_id, robot, velocity)
        if self._log:
            self._write_log(now, msg.robot_id, robot, state, velocity, delay)

    def _watchdog(self):
        now = self._now()
        for robot_id, robot in self.robots.items():
            if now - robot.state_time > self.params.state_timeout:
                self._stop(robot_id, robot, "no recent /state/robots message")

    def _why_stop(self, robot, state, age, state_lag, now):
        p = self.params
        if not state.is_finite():
            return "state has NaN (no heading yet?)"
        if not age <= p.vision_timeout:
            return f"vision has not seen the robot for over {p.vision_timeout} s"
        if state_lag > p.state_timeout:
            return "state timestamp is too old"
        if state_lag < -p.state_timeout:
            return "state timestamp is in the future (computer clocks differ?)"
        if robot.skill is None or now - robot.skill_time > p.skill_timeout:
            return "no recent skill from Strategy"
        if not robot.skill.is_valid():
            return "skill is unknown or has NaN in its target"
        return None

    def _stop(self, robot_id, robot, reason):
        robot.controller.reset()
        robot.last_step = None
        self._set_reason(robot_id, robot, reason)
        self._publish(robot_id, robot, (0.0, 0.0, 0.0))

    def _set_reason(self, robot_id, robot, reason):
        if reason != robot.stop_reason:
            robot.stop_reason = reason
            self.get_logger().info(
                f"robot {robot_id}: " + (f"stopped, {reason}" if reason else "running"))

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _robot(self, robot_id):
        return self.robots.setdefault(robot_id, Robot())

    def _publish(self, robot_id, robot, velocity):
        msg = VelocityCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.robot_id = robot_id
        msg.request_id = robot.skill.request_id if robot.skill else 0
        msg.vx, msg.vy, msg.omega = velocity
        self.velocity_pub.publish(msg)

    def _write_log(self, now, robot_id, robot, state, velocity, delay):
        pos, heading = robot.controller.position, robot.controller.heading
        if pos.ref is None:          # MOVE_NONE
            return
        self._log.writerow([f"{now:.4f}", robot_id, robot.skill.request_id, robot.skill.movement] + [
            f"{v:.5f}" for v in (*pos.goal, *heading.goal, state.x, state.y, state.theta,
                                 math.hypot(state.vx, state.vy), *pos.ref, *heading.ref,
                                 *velocity, delay)])

    @staticmethod
    def _problem_with(params):
        for f in fields(Params):
            value = getattr(params, f.name)
            if not (math.isfinite(value) and value >= 0):
                return f"{f.name} must be a number that is zero or more"
        for name in ("max_accel", "max_alpha", "aim_max_alpha"):
            if getattr(params, name) == 0:
                return f"{name} must be more than zero"
        return None

    def _on_params(self, changes):
        names = {f.name for f in fields(Params)}
        values = {n: getattr(self.params, n) for n in names}
        for change in changes:
            if change.name == "log_csv":
                return SetParametersResult(successful=False, reason="set log_csv at launch")
            if change.name in names:
                try:
                    values[change.name] = float(change.value)
                except (TypeError, ValueError):
                    return SetParametersResult(successful=False, reason=f"{change.name} needs a number")
        params = Params(**values)
        problem = self._problem_with(params)
        if problem:
            return SetParametersResult(successful=False, reason=problem)
        self.params = params
        return SetParametersResult(successful=True)

    def close(self):
        if self._log_file:
            self._log_file.close()


def main():
    rclpy.init()
    node = MotionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
