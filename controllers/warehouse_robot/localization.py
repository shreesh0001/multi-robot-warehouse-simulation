"""
localization.py
----------------
Indoor localization WITHOUT GPS.

Pose (x, y) is estimated by integrating wheel odometry (from the four
Pioneer wheel PositionSensors, confirmed to exist in the real
Pioneer3at.proto as "front/back left/right wheel sensor") combined with
heading from the IMU. This is standard dead-reckoning: distance comes
from how far the wheels actually turned, direction comes from the IMU
(much more reliable than integrating wheel-derived turn rate, since
wheel slip corrupts rotation estimates fastest).

Dead-reckoning drifts slowly over time. That is exactly why
correct_with_marker() exists: once the camera (vision.py) confidently
identifies a shelf, we know the robot's true (x, y) almost exactly,
because it is sitting at that shelf's known approach point - so we
snap the estimate back to ground truth. This is the "landmark-based
correction" the project spec describes, deliberately kept simple
because the warehouse is structured and landmark positions are known.

GPS is intentionally never read in this file. warehouse_robot.py reads
the GPS device separately, only to print a ground-truth comparison
for debugging - that value never feeds back into this class.
"""

import math

from warehouse_map import shelf_approach_point, PACKING_POSITION

WHEEL_RADIUS = 0.11    # meters (Pioneer3at.proto wheel Cylinder radius)
AXLE_TRACK = 0.394     # meters, distance between left/right wheel centers
                        # (not used for translation, kept here for reference
                        # / for anyone extending this to also estimate yaw
                        # from wheel odometry alone as a cross-check)


class Localization:
    def __init__(self, robot, timestep, start_x=0.0, start_y=0.0):
        self.imu = robot.getDevice("imu")
        self.imu.enable(timestep)

        self.wheel_sensors = {}
        for name in (
            "front left wheel sensor", "back left wheel sensor",
            "front right wheel sensor", "back right wheel sensor",
        ):
            s = robot.getDevice(name)
            s.enable(timestep)
            self.wheel_sensors[name] = s

        self.x = start_x
        self.y = start_y
        self._prev_left = None
        self._prev_right = None

    def _wheel_angles(self):
        left = (self.wheel_sensors["front left wheel sensor"].getValue()
                + self.wheel_sensors["back left wheel sensor"].getValue()) / 2.0
        right = (self.wheel_sensors["front right wheel sensor"].getValue()
                 + self.wheel_sensors["back right wheel sensor"].getValue()) / 2.0
        return left, right

    def heading(self):
        _, _, yaw = self.imu.getRollPitchYaw()
        return yaw

    def update(self):
        """Call exactly once per simulation step to integrate motion.
        Returns the updated (x, y) estimate."""
        left, right = self._wheel_angles()
        if self._prev_left is None:
            self._prev_left, self._prev_right = left, right
            return self.x, self.y

        d_left = (left - self._prev_left) * WHEEL_RADIUS
        d_right = (right - self._prev_right) * WHEEL_RADIUS
        self._prev_left, self._prev_right = left, right

        distance = (d_left + d_right) / 2.0
        yaw = self.heading()

        self.x += distance * math.cos(yaw)
        self.y += distance * math.sin(yaw)
        return self.x, self.y

    def position(self):
        return self.x, self.y

    def correct_with_marker(self, shelf_letter):
        """Landmark correction. Call this ONLY once the robot has
        stopped and the camera has confidently confirmed it is looking
        at `shelf_letter`'s marker - at that instant we know the robot
        is at that shelf's approach point, so we snap the drifted
        odometry estimate back to the known truth."""
        known_x, known_y = shelf_approach_point(shelf_letter)
        self.x, self.y = known_x, known_y

    def correct_with_packing(self):
        """Same idea as correct_with_marker(), for the second landmark
        at the packing station. Call this ONLY once the camera has
        confidently confirmed the packing-station marker. Having a
        second correction point roughly halves how much uncorrected
        drift the robot carries into its NEXT shelf approach, compared
        to only ever correcting at shelves."""
        self.x, self.y = PACKING_POSITION
