"""ROS-independent physics for the brick and the robot."""

import math


class Brick:
    """Keep track of the physics of the Brick."""

    def __init__(self, location, gravity, side_length, dt):
        """
        Initialize the brick.

        Args:
        ----
        location : tuple
            The (x,y,z) location of the brick. It is axis aligned.
        gravity : float
            The acceleration due to gravity in m/s^2.
        side_length : float
            The side_length of the platform.
        dt : float
            Timestep in seconds of the physics simulation.

        """
        self.location = tuple(location)
        self.gravity = gravity
        self.side_length = side_length
        self.dt = dt
        # vertical velocity while falling
        self.fall_speed = 0.0
        # velocity along the ramp's surface while sliding
        self.slide_speed = 0.0

    @property
    def position(self):
        """
        Get the brick's position.

        Returns
        -------
        tuple
            (x,y,z) location of the brick.

        """
        return self.location

    @position.setter
    def position(self, pos):
        """
        Set the brick's position.

        Args:
        ----
        pos : tuple
            The (x,y,z) location of the brick.

        """
        self.location = tuple(pos)

    def drop_gravity(self):
        """Update the brick's location by having it fall in gravity for one timestep."""
        x, y, z = self.position
        # v = v0 + a*dt, then move by the new velocity
        self.fall_speed -= self.gravity * self.dt
        self.position = (x, y, z + self.fall_speed * self.dt)

    def slide_ramp(self, radians):
        """
        Update the brick's location as it slides on a frictionless ramp for one timestep.

        Args:
        ----
        radians : float
            The angle of the ramp.

        """
        x, y, z = self.position
        # the platform tilts about +y, so its surface points along (cos a, 0, -sin a)
        # and gravity's component along that direction is g*sin(a)
        self.slide_speed += self.gravity * math.sin(radians) * self.dt
        ds = self.slide_speed * self.dt
        self.position = (x + ds * math.cos(radians), y, z - ds * math.sin(radians))


class Robot:
    """Keep track of the kinematics of the Robot."""

    def __init__(self, config, dt):
        """
        Initialize the Robot.

        Args:
        ----
        config : tuple
            The (x,y,alpha) position of the robot + tilt of the platform.
        dt : float
            Timestep in seconds of the physics simulation.

        """
        self.config = tuple(config)
        self.dt = dt

    @property
    def configuration(self):
        """
        Get the robot's configuration.

        Returns
        -------
        tuple
            (x,y,alpha) configuration of the robot.

        """
        return self.config

    def drive(self, velocity):
        """
        Update the robot's position after driving for one timestep.

        Args:
        ----
        velocity : tuple
            (dx/dt, dy/dt) relative to the robot's body.

        """
        px, py, alpha = self.config
        dx = velocity[0] * self.dt
        dy = velocity[1] * self.dt
        self.config = (px + dx, py + dy, alpha)

    def tilt(self, alpha):
        """
        Tilt the platform to the specified angle.

        Args:
        ----
        alpha : float
            The angle of the platform relative to the horizontal.

        """
        self.config = (self.config[0], self.config[1], alpha)
