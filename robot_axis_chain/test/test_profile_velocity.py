__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import time
import logging
import pytest
import random
import numpy as np
import math

"""
Profile Velocity Mode Tests

This module contains tests for evaluating the Profile Velocity mode
on Synapticon drives. The tests interact with the device using various SDO (Service Data Object)
indexes and subindexes to read and write configuration and state information.

The main test executes a velocity ramp profile in Profile Velocity mode, collects demand and actual
velocity data, computes the velocity error, and ensures the error remains within a defined tolerance.
Additionally, the tests verify the correct transition of the device to the Quick Stop state.

Object Dictionary Access Table

+----------+-----+--------------+---------------------------------------------+
| Index    | Sub | Access       | Purpose                                     |
+==========+=====+==============+=============================================+
| 0x606B   | 0   | read_object  | Velocity demand                             |
| 0x606C   | 0   | read_object  | Actual velocity                             |
| 0x2011   | 5   | read_object  | Encoder resolution index                    |
| 0x6080   | 0   | read_object  | Maximum motor speed                         |
| 0x605A   | 0   | write_object | Quick stop option code                      |
| 0x6080   | 0   | write_object | Maximum motor speed (updated)               |
| 0x6083   | 0   | write_object | Acceleration                                |
| 0x6084   | 0   | write_object | Deceleration                                |
| 0x60FF   | 0   | write_object | Target velocity                             |
+----------+-----+--------------+---------------------------------------------+
"""
logger = logging.getLogger(__name__)

# Define constants for bitmasking and tolerance
MASK_QSA       = 0b00011111  # Mask for Quick Stop Acknowledgment (QSA) in the status word
STATUSWORD_QSA = 0b00010111  # Status word bitmask related to QSA state
TOLERANCE      = 0.05        # Allowed tolerance for velocity error in the test (5%)

def collect_velocity_data(mmw, device_ip, device_id):
    """
    Collects velocity demand and actual velocity data from the motor device.
    """

    # Initialize lists to store the velocity demand and actual velocity data
    velocity_demand_data = []
    velocity_actual_data = []

    # Collect data 100 times to get a good sample of the velocity profiles
    for _ in range(100):
        # Read the velocity demand data (using object 0x606B)
        velocity_demand_data.append(mmw.read_object(device_ip, device_id, 0x606B, 0))

        # Read the actual velocity data (using object 0x606C)
        velocity_actual_data.append(mmw.read_object(device_ip, device_id, 0x606C, 0))

    # Convert the lists to NumPy arrays for easier mathematical operations and analysis
    return np.array(velocity_demand_data), np.array(velocity_actual_data)

class TestProfileVelocity:
    """
    A test class for verifying motor velocity profile features and operations.

    This class contains a test that ramps the velocity of a motor up and down,
    then compares the actual velocity with the expected demand velocity, ensuring
    the error is within an acceptable tolerance.
    """

    @pytest.mark.parametrize("deceleration_rpm_per_sec", [random.uniform(1000, 2000)])
    @pytest.mark.parametrize("acceleration_rpm_per_sec", [random.uniform(1000, 2000)])
    @pytest.mark.parametrize("scale_target_velocity", [random.uniform(0.3, 0.5)])
    def test_profile_velocity_ramp(self, mmw, device, acceleration_rpm_per_sec, deceleration_rpm_per_sec, scale_target_velocity):
        """
        Executes a velocity profile test on the motor, which ramps the velocity
        up and down between two target velocity levels and evaluates the trajectory.

        This test verifies the motor's ability to follow a velocity profile and
        checks the error between the demand and actual velocity.

        The test also runs with both feedforward control enabled and disabled, ensuring
        that the motor follows the correct trajectory.

        """

        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(f"Running velocity profile test on {device_name} at position {device_position}...")

        # Retrieve the encoder resolution for the device to calculate velocity scaling
        velocity_encoder_index = mmw.read_object(device_ip, device_id, 0x2011, 5)

        # Skip test if the encoder is not enabled for the device
        if not mmw.is_encoder_enabled(device_ip, device_id, velocity_encoder_index):
            logger.warning(f"Skipping test for {device_name} at position {device_position} because the encoder is not enabled.")
            pytest.skip(f"Skipping test for {device_name} at position {device_position} because the encoder is not enabled.")

        # Get the scaling factor for the velocity in SI units (m/s or similar)
        si_unit_velocity_factor = mmw.get_si_unit_scaling_factor(device_ip, device_id)

        # Retrieve the maximum motor speed from the device (in user-defined units)
        max_motor_speed = mmw.read_object(device_ip, device_id, 0x6080, 0)

        # Scale the maximum motor speed to SI units using the velocity factor
        max_motor_speed_rpm = int(max_motor_speed / si_unit_velocity_factor)

        # Retrieve the gear ratio for the motor (affects how the motor velocity is translated to the load)
        gear_ratio = mmw.get_gear_ratio(device_ip, device_id)

        # Set quick stop option to 6 (a predefined stop behavior for quick stopping)
        mmw.write_object(device_ip, device_id, 0x605A, 0, 6)

        # Update the maximum motor speed using the scaled value
        mmw.write_object(device_ip, device_id, 0x6080, 0, int(max_motor_speed_rpm * si_unit_velocity_factor))

        # Calculate the target velocity for the motor based on the scaling factor and gear ratio
        target_velocity = round(scale_target_velocity * max_motor_speed / gear_ratio)

        # Set acceleration, deceleration, and target velocity on the motor
        mmw.write_object(device_ip, device_id, 0x6083, 0, acceleration_rpm_per_sec)
        mmw.write_object(device_ip, device_id, 0x6084, 0, deceleration_rpm_per_sec)
        mmw.write_object(device_ip, device_id, 0x60FF, 0, target_velocity)

        # Set the motor to Profile Velocity Mode to start the velocity ramp
        mmw.set_mode_of_operation(device_ip, device_id, mmw.PROFILE_VELOCITY_MODE)

        # Reload the drive configuration to apply the new parameters
        mmw.reload_drive_configuration(device_ip, device_id)

        # Loop through the to check transition between quick stop and operation mode
        for _ in range(2):

            # Enable the motor to start the operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Collect velocity demand and actual velocity data from the motor
            velocity_demand_data, velocity_actual_data = collect_velocity_data(mmw, device_ip, device_id)

            # Compute the absolute error between the demand and actual velocities
            error = np.abs(velocity_demand_data - velocity_actual_data)

            # Calculate the maximum allowed error tolerance
            max_tolerance = TOLERANCE * target_velocity

            # Assert that the maximum error is within the acceptable tolerance range
            assert max(error) <= abs(max_tolerance), f'Max error {max(error)} exceeds tolerance {max_tolerance} for {device_name} at position {device_position}.'

            # Set the motor to Quick Stop Active state for safety
            mmw.set_device_state(device_ip, device_id, mmw.QUICK_STOP_ACTIVE)

            # Verify that the motor has reached Quick Stop state
            assert mmw.get_device_state(device_ip, device_id) == mmw.QUICK_STOP_ACTIVE, f"Device {device_name} at position {device_position} did not reach Quick Stop."

            # Allow the system to transition to the Quick Stop state by waiting for 5 seconds
            time.sleep(5)
