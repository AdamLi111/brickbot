"""Drive the robot toward goal poses and compute its wheel odometry."""

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


# frequency of the control loop (Hz)
CONTROL_RATE = 100.0


class Control(Node):
    """Compute odometry from the joint states and send velocity commands toward a goal."""

    def __init__(self):
        super().__init__('control')

        # robot parameters
        self.wheel_radius = self.declare_float('wheel_radius', 'Radius of the wheel (m)')
        self.max_velocity = self.declare_float(
            'max_velocity', 'Maximum translational velocity of the robot (m/s)')

        self.create_timer(1.0 / CONTROL_RATE, self.timer_callback)

    def timer_callback(self):
        """Publish odometry and the velocity command for this control step."""
        # TODO: publish odometry and broadcast odom -> base_link
        # TODO: publish cmd_vel toward the goal, or zero when not moving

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
