"""Drive the robot toward goal poses and compute its wheel odometry."""

import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster


# frequency of the control loop (Hz)
CONTROL_RATE = 100.0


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

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.broadcaster = TransformBroadcaster(self)

        self.create_subscription(JointState, 'joint_states', self.joint_states_callback, 10)

        self.create_timer(1.0 / CONTROL_RATE, self.timer_callback)

    def timer_callback(self):
        """Publish odometry and the velocity command for this control step."""
        self.publish_odometry()
        # TODO: publish cmd_vel toward the goal, or zero when not moving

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
