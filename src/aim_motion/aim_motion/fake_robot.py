"""Fake robot for testing. Takes /robot_cmd/velocity and publishes /state/robots.

Don't run this with the real EKF.
"""

import random

import rclpy
from aim_interfaces.msg import RobotState, VelocityCommand
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .sim import SimRobot


class FakeRobot(Node):
    def __init__(self):
        super().__init__("fake_robot")
        get = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.id = get("robot_id", 0)
        self.robot = SimRobot(get("x", 0.0), get("y", 0.0), get("theta", 0.0),
                              delay=get("delay", 0.03), scale=get("scale", 1.0),
                              drift=get("drift", 0.0))
        self.noise = get("noise", 0.001)       # m
        self.pub = self.create_publisher(RobotState, "/state/robots", 10)
        self.create_subscription(VelocityCommand, "/robot_cmd/velocity", self._on_velocity, 10)
        self._last = self.get_clock().now()
        self.create_timer(0.01, self._tick)

    def _on_velocity(self, msg):
        if msg.robot_id == self.id:
            self.robot.command(msg.vx, msg.vy, msg.omega)

    def _tick(self):
        now = self.get_clock().now()
        self.robot.advance(min((now - self._last).nanoseconds * 1e-9, 0.1))
        self._last = now
        s = self.robot.state()
        msg = RobotState(robot_id=self.id, our_team=True, theta=float(s.theta),
                         x=float(s.x + random.gauss(0, self.noise)),
                         y=float(s.y + random.gauss(0, self.noise)),
                         vx=float(s.vx), vy=float(s.vy), omega=float(s.omega), age=0.01)
        msg.header.stamp = now.to_msg()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = FakeRobot()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
