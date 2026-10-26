# ME450 Embedded Systems Homework 2
Author: Haocheng Li

A ROS 2 simulation of a unicycle robot that catches bricks dropped from the sky.
The robot balances on a single wheel, drives in any direction by pointing its stem, and carries
a tilting platform on top. When a brick is dropped, the robot decides whether it can get under
the brick before it lands; if so, it drives there, catches the brick, and tilts the platform
until the brick slides off. Otherwise it reports that the brick is unreachable.

The repository contains two packages:
- `brickbot_interfaces`: the `Tilt` message and the `Place` service.
- `brickbot`: the robot model, the physics module, and three nodes:
  - `simulation`: fake hardware that tracks the robot and brick physics, draws the arena,
    and offers the `place` and `drop` services.
  - `control`: computes wheel odometry and drives the robot to a `goal_pose`.
  - `catcher`: watches the brick and catches it when it falls.

## Quickstart
1. Use `ros2 launch brickbot catcher.launch.xml` to start the arena and robot simulation
   (add `use_rviz:=false` to run without rviz, or `robot_config:=big_robot.yaml` for the big robot)
2. Use `ros2 service call /place brickbot_interfaces/srv/Place "{position: {x: 2.0, y: 1.0, z: 15.0}}"` to place a brick
3. Use `ros2 service call /drop std_srvs/srv/Empty` to drop a brick
4. Here is a video of the robot when the brick is within catching range

   https://github.com/user-attachments/assets/a539dead-e4fb-4f10-8d6d-b03b069b7962

5. Here is a screenshot of the robot when the brick cannot be caught

   <img width="441" height="478" alt="Image" src="https://github.com/user-attachments/assets/3843139a-381b-4b2a-b8f5-05dd5e71aa2c" />

6. Here is a screenshot when `big_robot.yaml` is loaded by the show_robot.launch.xml launchfile

   <img width="518" height="588" alt="Image" src="https://github.com/user-attachments/assets/046e0191-27da-40ca-bee9-ebd678be48b2" />
