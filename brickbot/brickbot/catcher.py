"""Catch a falling brick with the robot and dump it off the platform."""

from enum import auto, Enum
import math

# the catcher predicts how long the control node takes to drive somewhere
from brickbot.control import GAIN, SPEED_MARGIN
from brickbot_interfaces.msg import Tilt
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

# BEGIN CITATION [12]
# frequency of the catcher's loop (Hz)
CATCHER_RATE = 100.0
# angle (rad) the platform tilts to dump the brick
TILT_ANGLE = 0.6
# movement (m) below which the brick counts as not moving between two samples
STILL = 1e-6
# number of consecutive samples moving down before the brick counts as falling
FALL_SAMPLES = 2
# how long (s) the "Unreachable" marker is shown
UNREACHABLE_LIFETIME = 3


class CatcherState(Enum):
    """What the catcher is currently doing."""

    WAITING = auto()  # waiting for action
    UNREACHABLE = auto()  # the brick cannot be caught
    CATCHING = auto()  # driving under the brick and waiting for it to land
    DUMPING = auto()  # tilting the platform until the brick slides off


class Catcher(Node):
    """Watch the brick, catch it when it falls, and tilt it off the platform."""

    def __init__(self):
        super().__init__('catcher')

        # robot parameters (config/robot.yaml)
        self.platform_height = self.declare_float(
            'platform_height', 'Height of the platform above the ground (m)')
        self.platform_length = self.declare_float(
            'platform_length', 'Side length of the square platform (m)')
        self.max_velocity = self.declare_float(
            'max_velocity', 'Maximum translational velocity of the robot (m/s)')
        # simulation parameters (config/simulation.yaml)
        self.gravity = self.declare_float('gravity', 'Gravitational acceleration (m/s^2)')

        self.state = CatcherState.WAITING

        # latest sample of the brick frame
        self.brick = None
        # track the timestamp of the brick to tell if there's no new reading or it didn't move
        self.brick_stamp = None
        self.brick_dz = 0.0
        self.brick_vz = 0.0
        self.brick_moved = False
        # number of consecutive samples in which the brick moved down, to tell if it fell
        self.falling_count = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.goal_pub = self.create_publisher(PoseStamped, 'goal_pose', 10)
        self.tilt_pub = self.create_publisher(Tilt, 'tilt', 10)
        # same durability as the simulation's markers, which rviz subscribes to as latched
        marker_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(Marker, 'visualization_marker', marker_qos)

        self.create_timer(1.0 / CATCHER_RATE, self.timer_callback)

    def timer_callback(self):
        """Track the brick and act on it according to the catcher's state."""
        # only act on new information about the brick
        if not self.sample_brick():
            return

        if self.state == CatcherState.WAITING:
            self.watch_for_fall()
        elif self.state == CatcherState.UNREACHABLE:
            if not self.brick_moved:
                self.state = CatcherState.WAITING
        elif self.state == CatcherState.CATCHING:
            self.wait_for_landing()
        elif self.state == CatcherState.DUMPING:
            self.wait_for_dump()
        else:
            pass

    def sample_brick(self):
        """
        Read the latest brick transform and record how the brick moved since the last one.

        Returns
        -------
        bool
            True if there is a new sample of the brick, False otherwise.

        """
        try:
            t = self.tf_buffer.lookup_transform('world', 'brick', Time())
        except TransformException:
            return False
        stamp = Time.from_msg(t.header.stamp)
        if stamp == self.brick_stamp:  # if the timestamp didn't change at all
            return False

        p = t.transform.translation
        brick = (p.x, p.y, p.z)
        if self.brick is not None:
            dt = (stamp - self.brick_stamp).nanoseconds * 1e-9
            self.brick_dz = brick[2] - self.brick[2]
            self.brick_vz = self.brick_dz / dt if dt > 0.0 else 0.0
            self.brick_moved = math.dist(brick, self.brick) > STILL
        # update brick object and the timestamp
        self.brick = brick
        self.brick_stamp = stamp
        return True

    def watch_for_fall(self):
        """Decide whether to catch the brick once it is falling."""
        # one downward step can also be a place service call, so require several
        self.falling_count = self.falling_count + 1 if self.brick_dz < -STILL else 0
        if self.falling_count < FALL_SAMPLES:
            return
        self.falling_count = 0

        # the brick only falls after a drop, by which point the robot's frames exist
        t = self.tf_buffer.lookup_transform('world', 'base_link', Time())
        robot = (t.transform.translation.x, t.transform.translation.y)
        x, y, _ = self.brick

        if self.drive_time(math.dist(robot, (x, y))) < self.fall_time():
            self.publish_goal(x, y)
            self.state = CatcherState.CATCHING
        else:
            self.publish_unreachable()
            self.state = CatcherState.UNREACHABLE

    def wait_for_landing(self):
        """Start dumping once the brick rests on the platform."""
        if self.brick_moved:
            return
        if abs(self.brick[2] - self.platform_height) < 1e-3:
            self.tilt_pub.publish(Tilt(angle=TILT_ANGLE))
            self.state = CatcherState.DUMPING
        else:
            # it stopped somewhere else (missed the platform): go back to watching
            self.state = CatcherState.WAITING

    def wait_for_dump(self):
        """Level the platform once the brick has slid off and frozen."""
        # the brick is past the platform's edge once it is this far below the platform
        off_height = self.platform_height - self.platform_length / 2 * math.sin(TILT_ANGLE)
        if not self.brick_moved and self.brick[2] < off_height:
            self.tilt_pub.publish(Tilt(angle=0.0))
            self.state = CatcherState.WAITING

    def fall_time(self):
        """
        Compute how long the brick takes to fall to the platform's height.

        Returns
        -------
        float
            Time in seconds, or 0 if the brick is already below the platform.

        """
        height = self.brick[2] - self.platform_height
        if height <= 0.0:
            return 0.0
        # solve height + vz*t - g*t^2/2 = 0 for the positive t
        vz = self.brick_vz
        return (vz + math.sqrt(vz**2 + 2 * self.gravity * height)) / self.gravity

    def drive_time(self, distance):
        """
        Predict how long the control node takes to get the robot under the brick.

        The control node drives at full speed, then slows down in proportion to the
        remaining distance. The brick is caught once the robot is close enough that the
        brick's center lands well inside the platform.

        Args:
        ----
        distance : float
            Distance (m) from the robot to the point below the brick.

        Returns
        -------
        float
            Time in seconds.

        """
        close_enough = self.platform_length / 4
        if distance <= close_enough:
            return 0.0
        speed = SPEED_MARGIN * self.max_velocity
        # the control node slows down once it is within speed / GAIN of the goal
        slow_distance = speed / GAIN
        time = 0.0
        if distance > slow_distance:
            time += (distance - slow_distance) / speed
            distance = slow_distance
        if distance > close_enough:
            # proportional control: the distance shrinks as exp(-GAIN * t)
            time += math.log(distance / close_enough) / GAIN
        return time
    # END CITATION [12]

    def publish_goal(self, x, y):
        """
        Send the robot to a point in the world.

        Args:
        ----
        x : float
            x coordinate (m) of the goal in world.
        y : float
            y coordinate (m) of the goal in world.

        """
        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = 'world'
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.orientation.w = 1.0
        self.goal_pub.publish(goal)

    def publish_unreachable(self):
        """Show an "Unreachable" text above the brick for a few seconds."""
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = 'world'
        marker.ns = 'catcher'
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.text = 'Unreachable'
        x, y, z = self.brick
        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = z + 0.5
        marker.pose.orientation.w = 1.0
        # for text, only scale.z is used: the height of a capital letter
        marker.scale.z = 0.4
        marker.color.r = 1.0
        marker.color.g = 0.2
        marker.color.b = 0.2
        marker.color.a = 1.0
        marker.lifetime = Duration(sec=UNREACHABLE_LIFETIME)
        self.marker_pub.publish(marker)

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
    """Run the catcher node."""
    try:
        with rclpy.init(args=args):
            node = Catcher()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
