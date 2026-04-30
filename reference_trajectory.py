"""
Reference Trajectory Generator

Provides classes for generating reference position/velocity trajectories
used for comparing against recorded drive data in dual-loop tests.

Ported from test/pytest/reference_trajectory.py for use in HTTPS Curl tests.
"""

import numpy as np
import math
import logging

logger = logging.getLogger(__name__)


class TrajectoryReferencePosition:
    """Generate a reference position ramp trajectory.

    The reference profiler generates the reference position trajectory (ramp).
    The generated velocity and position profiles are on the frame where the
    position encoder is mounted.

    Parameters
    ----------
    acceleration_rpmps : int
        Acceleration in motor shaft frame [rpm/s].
    deceleration_rpmps : int
        Deceleration in motor shaft frame [rpm/s].
    profile_velocity_rpm : int
        Profile velocity in motor shaft frame [rpm].
    resolution_tcks : int
        Resolution of the position encoder [ticks/rev].
    scale_from_tcks_to_user_unit : float
        Feed_constant / resolution (if feed enabled, otherwise 1).
    gear_ratio_factor : float
        Gearbox ratio if position sensor is on drive shaft, else 1.
    ts : float
        Sampling time [s].
    """

    def __init__(self, acceleration_rpmps, deceleration_rpmps, profile_velocity_rpm,
                 resolution_tcks, scale_from_tcks_to_user_unit, gear_ratio_factor, ts=1):

        self.t = 0
        self.ts = ts
        self.position_k_1_user = 0
        self.position_k_2_user = 0
        self.target_position_user = 0
        self.velocity_k_1_userps = 0

        acceleration_tcksps2 = acceleration_rpmps / gear_ratio_factor * (resolution_tcks / 60)
        self.acceleration_userps2 = int(acceleration_tcksps2 * scale_from_tcks_to_user_unit)

        deceleration_tcksps2 = deceleration_rpmps / gear_ratio_factor * (resolution_tcks / 60)
        self.deceleration_userps2 = int(deceleration_tcksps2 * scale_from_tcks_to_user_unit)

        profile_velocity_tcksps = profile_velocity_rpm / gear_ratio_factor * (resolution_tcks / 60)
        self.profile_velocity_userps = int(profile_velocity_tcksps * scale_from_tcks_to_user_unit)

        self.resolution_tcks = resolution_tcks
        self.resolution_user = int(resolution_tcks * scale_from_tcks_to_user_unit)

        self.scale_from_tcks_to_user_unit = scale_from_tcks_to_user_unit

        self.time_array = []
        self.position_array_user = []
        self.velocity_array_userps = []
        self.velocity_array_rpm = []
        self.delayValue = 0
        self.halt_active_time = 0
        self.halt_clear_time = 0
        self.start_time = 0
        self.start_point = 0

    def set_traj_parameters(self, start_time, start_position_user, position_k_1_user,
                            position_k_2_user, target_position_user,
                            halt_active_time=float('inf'), halt_clear_time=float('inf')):
        """Set parameters to generate the reference position profile trajectory.

        Parameters
        ----------
        start_time : float
            Time [s] at which trajectory starts.
        start_position_user : int
            Position [user units] where trajectory starts.
        position_k_1_user : int
            Position one step before the start point.
        position_k_2_user : int
            Position two steps before the start point.
        target_position_user : int
            Position [user units] where trajectory ends.
        halt_active_time : float
            Time [s] at which halt bit is set.
        halt_clear_time : float
            Time [s] at which halt bit is cleared.
        """
        self.start_time = start_time
        self.start_point_user = start_position_user
        self.position_k_2_user = position_k_2_user
        self.position_k_1_user = position_k_1_user
        self.target_position_user = target_position_user
        self.halt_active_time = halt_active_time
        self.halt_clear_time = halt_clear_time

    def clear_values(self):
        """Clear generated trajectory values."""
        self.position_array_user = []
        self.time_array = []
        self.velocity_array_userps = []
        self.velocity_array_rpm = []
        self.target_position_user = 0
        self.position_k_1_user = 0
        self.velocity_k_1_userps = 0
        self.position_k_2_user = 0
        self.t = 0

    def run(self):
        """Generate trajectory values for position, velocity and time.

        Populates ``time_array``, ``position_array_user``, ``velocity_array_userps``
        and ``velocity_array_rpm``.

        Returns
        -------
        bool
            True when trajectory generation is complete.
        """
        self.t = self.start_time
        halt_bit_active = False
        sign = np.sign(self.target_position_user - self.position_k_1_user)

        while True:
            if abs(self.position_k_1_user) >= abs(self.target_position_user):
                break

            self.velocity_k_1_userps = (self.position_k_1_user - self.position_k_2_user) / self.ts

            if abs(self.velocity_k_1_userps) >= self.profile_velocity_userps:
                self.velocity_k_1_userps = sign * self.profile_velocity_userps

            if not math.isinf(self.halt_active_time) \
                    and np.isclose(self.t, self.halt_active_time, atol=0.5 * self.ts) \
                    and halt_bit_active is False:
                halt_bit_active = True

            if halt_bit_active is True:
                if np.isclose(self.velocity_k_1_userps, 0, atol=self.ts * self.deceleration_userps2):
                    if math.isinf(self.halt_clear_time):
                        break
                    else:
                        self.velocity_k_1_userps = 0
                else:
                    new_position_user = (sign * self.ts * self.ts * -1 * self.deceleration_userps2
                                         + (2 * self.position_k_1_user - self.position_k_2_user))

            if not math.isinf(self.halt_clear_time) \
                    and np.isclose(self.t, self.halt_clear_time, atol=0.5 * self.ts) \
                    and halt_bit_active is True:
                halt_bit_active = False

            if halt_bit_active is False:
                distance_covered_during_dec_user = (
                    self.velocity_k_1_userps * self.velocity_k_1_userps
                    / (2 * self.deceleration_userps2)
                )
                deceleration_point_user = (
                    self.target_position_user - sign * distance_covered_during_dec_user
                )

                if abs(self.position_k_1_user) <= abs(deceleration_point_user):
                    if abs(self.velocity_k_1_userps) < self.profile_velocity_userps:
                        # Acceleration part
                        new_position_user = (
                            sign * self.ts * self.ts * self.acceleration_userps2
                            + (2 * self.position_k_1_user - self.position_k_2_user)
                        )
                    else:
                        new_position_user = (
                            self.position_k_1_user
                            + sign * self.profile_velocity_userps * self.ts
                        )
                else:
                    new_position_user = (
                        sign * self.ts * self.ts * -1 * self.deceleration_userps2
                        + (2 * self.position_k_1_user - self.position_k_2_user)
                    )

            # Don't append values until reference trajectory gets close to start point
            if abs(self.position_k_1_user) > (
                abs(self.start_point_user) - self.acceleration_userps2 * self.ts * self.ts
            ):
                self.time_array.append(self.t)
                self.position_array_user.append(new_position_user)
                self.velocity_array_userps.append(self.velocity_k_1_userps)
                self.t = self.t + self.ts
            else:
                self.t = self.start_time

            self.position_k_2_user = self.position_k_1_user
            self.position_k_1_user = new_position_user

        # Rescale velocity to RPM
        velocity_array_tcksps = [
            x / self.scale_from_tcks_to_user_unit for x in self.velocity_array_userps
        ]
        self.velocity_array_rpm = [
            x * 60 * sign / self.resolution_tcks for x in velocity_array_tcksps
        ]

        # Convert time to milliseconds
        self.time_array = [x * 1000 for x in self.time_array]

        return True
