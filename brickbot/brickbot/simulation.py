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
# dimensions of the brick (m): square footprint, axis aligned with the platform
BRICK_SIDE = 0.3
BRICK_HEIGHT = 0.15
# dimensions of the arena's walls (m)
WALL_THICKNESS = 0.1
WALL_HEIGHT = 0.5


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
        # while on the platform: the brick's (u, v) offset along the platform's surface,
        # measured from the platform's center in the platform's x and y directions
        self.brick_offset = (0.0, 0.0)
        # angle of the brick's bottom about y, matching the platform while it rides on it
        self.brick_angle = 0.0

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
            # these never change, and their publishers are latched
            self.broadcast_odom()
            self.publish_walls()
            self.first_tick = False

        self.update_robot()
        self.update_brick()

        self.publish_joint_states()
        self.broadcast_brick()
        self.publish_brick_marker()
    # END CITATION [5]

    # BEGIN CITATION [7]
    def publish_brick_marker(self):
        """Publish a cube marker that follows the brick frame."""
        marker = Marker()
        # a zero stamp and frame_locked make rviz draw it at the latest brick transform
        marker.header.frame_id = 'brick'
        marker.frame_locked = True
        marker.ns = 'arena'
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        # the brick frame is at the center of the bottom face
        marker.pose.position.z = BRICK_HEIGHT / 2
        marker.pose.orientation.w = 1.0
        marker.scale.x = BRICK_SIDE
        marker.scale.y = BRICK_SIDE
        marker.scale.z = BRICK_HEIGHT
        marker.color.r = 0.8
        marker.color.g = 0.4
        marker.color.b = 0.1
        marker.color.a = 1.0
        self.marker_pub.publish(marker)

    def publish_walls(self):
        """Publish the four walls around the arena, which is centered on the world origin."""
        # the walls sit just outside the width x length area and overlap at the corners
        half_x = (self.width + WALL_THICKNESS) / 2
        half_y = (self.length + WALL_THICKNESS) / 2
        outer_x = self.width + 2 * WALL_THICKNESS
        outer_y = self.length + 2 * WALL_THICKNESS
        # (x, y, size along x, size along y) of each wall
        walls = [
            (half_x, 0.0, WALL_THICKNESS, outer_y),
            (-half_x, 0.0, WALL_THICKNESS, outer_y),
            (0.0, half_y, outer_x, WALL_THICKNESS),
            (0.0, -half_y, outer_x, WALL_THICKNESS),
        ]

        markers = MarkerArray()
        for i, (x, y, size_x, size_y) in enumerate(walls):
            marker = Marker()
            marker.header.frame_id = 'world'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'arena'
            # id 0 in this namespace is the brick
            marker.id = i + 1
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = WALL_HEIGHT / 2
            marker.pose.orientation.w = 1.0
            marker.scale.x = size_x
            marker.scale.y = size_y
            marker.scale.z = WALL_HEIGHT
            marker.color.r = 0.9
            marker.color.g = 0.8
            marker.color.b = 0.6
            marker.color.a = 1.0
            markers.markers.append(marker)
        self.wall_pub.publish(markers)
    # END CITATION [7]

    def update_brick(self):
        """Move the brick for one timestep according to its state."""
        if self.brick_state == BrickState.FALLING:
            self.fall_brick()
        elif self.brick_state == BrickState.ON_PLATFORM:
            self.slide_brick()
        # IDLE and STOPPED bricks stay where they are so no action

    def fall_brick(self):
        """Drop the brick for one timestep and stop it on the platform or the ground."""
        z_before = self.brick.position[2]
        self.brick.drop_gravity()
        x, y, z = self.brick.position
        rx, ry, _ = self.robot.configuration

        reach = (self.platform_length + BRICK_SIDE) / 2  # edge of the platform
        over_platform = abs(x - rx) < reach and abs(y - ry) < reach  # if it's over the platform
        # over platform and fell at the platform height
        if over_platform and z_before >= self.platform_height >= z:
            self.brick_offset = (x - rx, y - ry)
            self.brick.position = (x, y, self.platform_height)
            self.brick_state = BrickState.ON_PLATFORM  # get things set
        elif z <= 0.0:
            self.brick.position = (x, y, 0.0)
            self.brick_state = BrickState.STOPPED  # fell out of platform

    def slide_brick(self):
        """Slide the brick along the tilted platform and carry it with the robot."""
        rx, ry, alpha = self.robot.configuration

        # let the physics module slide the brick, and measure how far it went along the ramp
        before = self.brick.position
        self.brick.slide_ramp(alpha)
        after = self.brick.position
        ds = math.copysign(math.dist(before, after), after[0] - before[0])
        u, v = self.brick_offset
        u += ds
        self.brick_offset = (u, v)

        # the platform rotates about its center, which is platform_height above base_link
        self.brick.position = (
            rx + u * math.cos(alpha), ry + v, self.platform_height - u * math.sin(alpha))
        self.brick_angle = alpha

        # completely off the platform: freeze in space, keeping the last angle
        if abs(u) >= (self.platform_length + BRICK_SIDE) / 2:
            self.brick_state = BrickState.STOPPED

    def broadcast_brick(self):
        """Broadcast the world -> brick transform at the center of the brick's bottom."""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'world'
        t.child_frame_id = 'brick'
        x, y, z = self.brick.position
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = z
        # rotation of brick_angle about the y axis
        t.transform.rotation.y = math.sin(self.brick_angle / 2)
        t.transform.rotation.w = math.cos(self.brick_angle / 2)
        self.broadcaster.sendTransform(t)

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
        self.brick_angle = 0.0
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
        # Spin in the with block
        with rclpy.init(args=args):
            node = Simulation()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
