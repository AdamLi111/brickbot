"""Simulate the robot and the brick: the fake hardware for brickbot."""

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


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
        with rclpy.init(args=args):  # Spin in with block
            node = Simulation()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.shutdown()
