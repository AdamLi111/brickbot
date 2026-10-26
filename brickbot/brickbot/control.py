"""Drive the robot toward goal poses and compute its wheel odometry."""

import math

from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener


# frequency of the control loop (Hz)
CONTROL_RATE = 100.0
# proportional gain: commanded speed (m/s) per meter of distance to the goal
# BEGIN CITATION [9]
GAIN = 20.0
# END CITATION [9]
# distance (m) at which the robot counts as having reached the goal
GOAL_TOLERANCE = 0.01
# stay under max_velocity
SPEED_MARGIN = 0.99


class Control(Node):
    """Compute odometry from the joint states and send velocity commands toward a goal."""

    def __init__(self):
        super().__init__('control')

        # robot parameters
        # BEGIN CITATION [8]
        self.wheel_radius = self.declare_float('wheel_radius', 'Radius of the wheel (m)')
        self.max_velocity = self.declare_float(
            'max_velocity', 'Maximum translational velocity of the robot (m/s)')
        # END CITATION [8]

        # base_link stays aligned with odom
        self.odom_position = (0.0, 0.0)
        self.odom_velocity = (0.0, 0.0)
        # previous wheel angle and its time, or None before the first joint_states message
        self.last_phi = None
        self.last_stamp = None

        # (x, y) of the goal in the world frame, or None when the robot should stay still
        self.goal = None

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.broadcaster = TransformBroadcaster(self)

        # used to look up world -> odom, which the simulation broadcasts
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(JointState, 'joint_states', self.joint_states_callback, 10)
        self.create_subscription(PoseStamped, 'goal_pose', self.goal_pose_callback, 10)

        self.create_timer(1.0 / CONTROL_RATE, self.timer_callback)

    def timer_callback(self):
        """Publish odometry and the velocity command for this control step."""
        self.publish_odometry()
        self.publish_cmd_vel()

    # BEGIN CITATION [10]
    def goal_pose_callback(self, msg):
        """
        Start driving toward a new goal, if it is in the world frame.

        Args:
        ----
        msg : geometry_msgs.msg.PoseStamped
            The goal. Only its x and y position are used.

        """
        if msg.header.frame_id != 'world':
            self.get_logger().warning(
                f'Ignoring goal_pose in frame "{msg.header.frame_id}": '
                'only goals in the world frame are accepted')
            return
        self.goal = (msg.pose.position.x, msg.pose.position.y)
    # END CITATION [10]

    def publish_cmd_vel(self):
        """Publish a velocity toward the goal, or zero when there is no goal."""
        cmd = Twist()
        velocity = self.velocity_toward_goal()
        if velocity is not None:
            cmd.linear.x, cmd.linear.y = velocity
        self.cmd_vel_pub.publish(cmd)

    def velocity_toward_goal(self):
        """
        Compute the velocity that drives the robot toward the goal.

        Returns
        -------
        tuple or None
            (vx, vy) in m/s, or None if the robot should not move.

        """
        if self.goal is None:
            return None

        # BEGIN CITATION [11]
        # the robot's position in world = odom's position in world + odometry.
        # world -> odom is a pure translation (the robot's starting point)
        try:
            world_odom = self.tf_buffer.lookup_transform('world', 'odom', Time())
        except TransformException:
            # the simulation has not broadcast world -> odom yet: wait
            return None
        x, y = self.odom_position
        x += world_odom.transform.translation.x
        y += world_odom.transform.translation.y

        ex = self.goal[0] - x
        ey = self.goal[1] - y
        distance = math.hypot(ex, ey)
        if distance < GOAL_TOLERANCE:
            self.goal = None
            return None
        # END CITATION [11]

        # proportional control, capped below the maximum speed
        # BEGIN CITATION [9]
        speed = min(GAIN * distance, SPEED_MARGIN * self.max_velocity)
        # END CITATION [9]
        return (speed * ex / distance, speed * ey / distance)

    def joint_states_callback(self, msg):
        """
        Update the wheel odometry from the stem and wheel angles.

        Args:
        ----
        msg : sensor_msgs.msg.JointState
            Joint states of the robot, which must include theta and phi.

        """
        if 'theta' not in msg.name or 'phi' not in msg.name:
            return
        theta = msg.position[msg.name.index('theta')]
        phi = msg.position[msg.name.index('phi')]
        stamp = Time.from_msg(msg.header.stamp)

        if self.last_phi is not None:
            # the wheel rolls without slipping in the direction the stem points
            distance = self.wheel_radius * (phi - self.last_phi)
            dx = distance * math.cos(theta)
            dy = distance * math.sin(theta)
            x, y = self.odom_position
            self.odom_position = (x + dx, y + dy)

            dt = (stamp - self.last_stamp).nanoseconds * 1e-9
            if dt > 0.0:
                self.odom_velocity = (dx / dt, dy / dt)

        self.last_phi = phi
        self.last_stamp = stamp

    def publish_odometry(self):
        """Publish the odometry and broadcast the odom -> base_link transform."""
        stamp = self.get_clock().now().to_msg()
        x, y = self.odom_position

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.w = 1.0
        # the twist is in base_link, which has the same orientation as odom
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = self.odom_velocity
        self.odom_pub.publish(odom)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.rotation.w = 1.0
        self.broadcaster.sendTransform(t)

    # BEGIN CITATION [8]
    def declare_float(self, name, description):
        """
        Declare a required floating point parameter and return its value.

        Args:
        ----
        name : str
            Name of the parameter.
        description : str
            Description of the parameter.

        Returns
        -------
        float
            The value of the parameter.

        """
        self.declare_parameter(
            name, rclpy.Parameter.Type.DOUBLE, ParameterDescriptor(description=description))
        return self.get_parameter(name).get_parameter_value().double_value
    # END CITATION [8]


def main(args=None):
    """Run the control node."""
    try:
        with rclpy.init(args=args):
            node = Control()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
