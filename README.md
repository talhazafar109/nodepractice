# Motion node

ROS2 Humble node that drives a robot to a target. It reads `/robot_cmd/skill` and
`/state/robots` and publishes `/robot_cmd/velocity`.

The controller is P + velocity feedforward. I and D are there but set to 0.

- `controller.py`: the controller
- `motion_node.py`: the ROS2 node
- `fake_robot.py`, `sim.py`: fake robot for testing
- `analyze.py`: overshoot, final error and settling time from a log
- `config/motion.yaml`: gains and limits

`aim_interfaces` is a temporary copy of the messages. Use the one in robot-interface
once it has `VelocityCommand`.

## Run

    colcon build
    source install/setup.bash
    ros2 launch aim_motion demo.launch.py

Send a target from another terminal:

    ros2 topic pub -r 20 /robot_cmd/skill aim_interfaces/msg/SkillCommand \
      "{robot_id: 0, request_id: 1, movement_skill: 1, target_x: 1.5, target_y: 0.5, target_theta: 1.57, speed: 1.0}"

Check how it did:

    ros2 run aim_motion analyze /tmp/motion.csv

With the real EKF and robot_link, use `motion.launch.py` instead of `demo.launch.py`.
Check the heading in `/state/robots` is right before driving.

## Tuning

    ros2 param set /motion kp_pos 4.0

Do heading first, then position. Save the final values in `motion.yaml`.
