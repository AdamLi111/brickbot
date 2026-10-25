"""Simulate the robot and the brick: the fake hardware for brickbot."""

from enum import auto, Enum
import math

from brickbot.physics import Brick, Robot
from brickbot_interfaces.msg import Tilt
from brickbot_interfaces.srv import Place
from geometry_msgs.msg import TransformStamped, Twist
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_srvs.srv import Empty
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


# the brick's default starting position
BRICK_START = (0.0, 0.0, 3.0)


class BrickState(Enum):
    """What the brick is currently doing."""

    IDLE = auto()         # floating where it was placed
    FALLING = auto()      # falling in gravity after a drop
    ON_PLATFORM = auto()  # sliding on the platform
    STOPPED = auto()      # landed on the ground or slided off the platform


class Simulation(Node):
    """Track the robot and the brick and publish their state."""

    def __init__(self):
        super().__init__('simulation')

        # arena and simulation parameters (config/simulation.yaml)
        self.width = self.declare_float('width', 'Width of the arena along x (m)')
        self.length = self.declare_float('length', 'Length of the arena along y (m)')
        self.x0 = self.declare_float('x0', 'Initial x position of the robot in world (m)')
        self.y0 = self.declare_float('y0', 'Initial y position of the robot in world (m)')
        self.gravity = self.declare_float('gravity', 'Gravitational acceleration (m/s^2)')
        self.timestep = self.declare_float('timestep', 'Simulation timestep (s)')

        # robot parameters (config/robot.yaml)
        self.platform_height = self.declare_float(
            'platform_height', 'Height of the platform above the ground (m)')
        self.platform_length = self.declare_float(
            'platform_length', 'Side length of the square platform (m)')
        self.wheel_radius = self.declare_float('wheel_radius', 'Radius of the wheel (m)')
        self.max_velocity = self.declare_float(
            'max_velocity', 'Maximum translational velocity of the robot (m/s)')

        # physics state as in world coordinates
        self.robot = Robot((self.x0, self.y0, 0.0), self.timestep)
        self.brick = Brick(BRICK_START, self.gravity, self.platform_length, self.timestep)
        self.brick_state = BrickState.IDLE  # set state to be idle upon init

        # latest commands that are applied on the next simulation step
        self.cmd_velocity = (0.0, 0.0)
        self.cmd_tilt = 0.0

        # BEGIN CITATION [4]
        self.theta = 0.0
        self.phi = 0.0
        # END CITATION [4]

        # whether the timer has run yet
        self.first_tick = True

        # BEGIN CITATION [6]
        # markers are latched so rviz receives them even if it starts later
        marker_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.marker_pub = self.create_publisher(Marker, 'visualization_marker', marker_qos)
        self.wall_pub = self.create_publisher(
            MarkerArray, 'visualization_marker_array', marker_qos)

        self.broadcaster = TransformBroadcaster(self)
        self.static_broadcaster = StaticTransformBroadcaster(self)

        self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)
        self.create_subscription(Tilt, 'tilt', self.tilt_callback, 10)

        self.create_service(Place, 'place', self.place_callback)
        self.create_service(Empty, 'drop', self.drop_callback)

        self.create_timer(self.timestep, self.timer_callback)
        # END CITATION [6]

    # BEGIN CITATION [5]
    def timer_callback(self):
        """Advance the simulation by one timestep and publish the results."""
        if self.first_tick:
            self.broadcast_odom()
            self.first_tick = False

        self.update_robot()
        # TODO: update the brick (part 4)
        # TODO: publish the brick frame and markers (parts 4-5)

        self.publish_joint_states()
    # END CITATION [5]

    def update_robot(self):
        """Drive and tilt the robot for one timestep and update its joint angles."""
        vx, vy = self.cmd_velocity
        self.robot.drive((vx, vy))
        self.robot.tilt(self.cmd_tilt)

        speed = math.hypot(vx, vy)
        if speed > 0.0:
            # the stem immediately points in the direction of motion
            self.theta = math.atan2(vy, vx)
            # the wheel rolls without slipping: arc length = radius * angle
            self.phi += speed * self.timestep / self.wheel_radius

    def publish_joint_states(self):
        """Publish the current angles of the robot's joints."""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['theta', 'phi', 'alpha']
        msg.position = [self.theta, self.phi, self.robot.configuration[2]]
        self.joint_pub.publish(msg)

    def broadcast_odom(self):
        """Broadcast the static world -> odom transform at the robot's start."""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'world'
        t.child_frame_id = 'odom'
        t.transform.translation.x = self.x0
        t.transform.translation.y = self.y0
        self.static_broadcaster.sendTransform(t)

    def cmd_vel_callback(self, msg):
        """
        Store the commanded velocity for the next simulation step.

        Commands faster than max_velocity are ignored, and the robot keeps
        executing the previous command.

        Args:
        ----
        msg : geometry_msgs.msg.Twist
            The commanded velocity. Only linear.x and linear.y are used.

        """
        if math.hypot(msg.linear.x, msg.linear.y) > self.max_velocity:
            self.get_logger().warning(
                f'Ignoring cmd_vel ({msg.linear.x:.2f}, {msg.linear.y:.2f}): '
                f'faster than max_velocity {self.max_velocity:.2f}')
            return
        self.cmd_velocity = (msg.linear.x, msg.linear.y)

    def tilt_callback(self, msg):
        """
        Store the commanded platform angle for the next simulation step.

        Args:
        ----
        msg : brickbot_interfaces.msg.Tilt
            The commanded platform angle.

        """
        self.cmd_tilt = msg.angle

    def place_callback(self, request, response):
        """
        Move the brick to the requested position, where it floats.

        Args:
        ----
        request : brickbot_interfaces.srv.Place.Request
            The position to move the brick to.
        response : brickbot_interfaces.srv.Place.Response
            Empty response.

        Returns
        -------
        brickbot_interfaces.srv.Place.Response
            Empty response.

        """
        p = request.position
        self.brick = Brick((p.x, p.y, p.z), self.gravity, self.platform_length, self.timestep)
        self.brick_state = BrickState.IDLE
        return response

    def drop_callback(self, request, response):
        """
        Start dropping the brick.

        Args:
        ----
        request : std_srvs.srv.Empty.Request
            Empty request.
        response : std_srvs.srv.Empty.Response
            Empty response.

        Returns
        -------
        std_srvs.srv.Empty.Response
            Empty response.

        """
        self.brick_state = BrickState.FALLING
        return response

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


def main(args=None):
    """Run the simulation node."""
    try:
        with rclpy.init(args=args):  # Spin in the with block
            node = Simulation()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
