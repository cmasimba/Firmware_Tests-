__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""
Velocity Offset Tests

This module contains tests for evaluating the velocity offset functionality
on Synapticon drives. The tests interact with the device using various SDO (Service Data Object)
indexes and subindexes to read and write configuration and state information.

The main test verifies that the motor reaches the expected target velocity with and without
an offset, ensuring the actual velocity remains within a defined tolerance.

Object Dictionary Access Table

+----------+-----+--------------+---------------------------------------------+
| Index    | Sub | Access       | Purpose                                     |
+==========+=====+==============+=============================================+
| 0x2011   | 5   | read_object  | Velocity encoder index                      |
| 0x6080   | 0   | read_object  | Maximum motor speed                         |
| 0x606C   | 0   | read_object  | Actual velocity                             |
| 0x6083   | 0   | write_object | Profile acceleration                        |
| 0x6084   | 0   | write_object | Profile deceleration                        |
| 0x60FF   | 0   | write_object | Target velocity                             |
| 0x60B1   | 0   | write_object | Velocity offset                             |
+----------+-----+--------------+---------------------------------------------+
"""

import logging
import pytest
import time
import random

# Logger configuration
logger = logging.getLogger(__name__)

# Timeout and tolerance values for the test
TIMEOUT = 30
TOLERANCE = 0.01

class TestVelocityOffset:
    """
    Test class for verifying velocity offset on the motor controller.
    Check the velocity in both offset and without offset mode.
    """

    @pytest.mark.parametrize("offset_value", [0,random.uniform(10, 50)])
    @pytest.mark.parametrize("vel_factor", [random.uniform(0.09, 0.1),random.uniform(0.09, 0.1)])
    def test_velocity_offset(self, mmw, device, offset_value, vel_factor):
        """Runs the velocity offset test for each device in the device list."""

        # Extract device details
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info(f"Running Velocity Offset test on {device_name} at position {device_position}...")

        # Retrieve the velocity encoder resolution
        velocity_encoder_index = mmw.read_object(device_ip, device_id, 0x2011, 5)

        # Check if the encoder is enabled
        if not mmw.is_encoder_enabled(device_ip, device_id, velocity_encoder_index):
            logger.warning(f"Velocity controller encoder is not enabled for {device_name}. Skipping this device.")
            pytest.skip(f"Velocity controller encoder is not enabled for {device_name}. Skipping this device.")

        # Retrieve the gear ratio of the motor
        gear_ratio = mmw.get_gear_ratio(device_ip, device_id)

        # Set the profile acceleration and deceleration
        mmw.write_object(device_ip, device_id, 0x6083, 0, 1000)
        mmw.write_object(device_ip, device_id, 0x6084, 0, 1000)

        # Read the maximum motor speed and calculate target velocity
        max_motor_speed = mmw.read_object(device_ip, device_id, 0x6080, 0)
        target_velocity = int(vel_factor * max_motor_speed / gear_ratio)

        # Calculate the expected velocity by adding offset to the target velocity
        expected_value = target_velocity + offset_value

        # Set the target velocity and offset value to the motor
        mmw.write_object(device_ip, device_id, 0x60FF, 0, target_velocity)
        mmw.write_object(device_ip, device_id, 0x60B1, 0, offset_value)

        # Modes to test
        modes = [mmw.PROFILE_VELOCITY_MODE, mmw.CYCLIC_SYNC_VELOCITY_MODE]

        for mode in modes:
            # Set the device's operating mode to the current mode
            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # Enable the device operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Start a timer to track the operation timeout
            start_time = time.time()

            while True:
                # Read the actual velocity from the motor
                actual_velocity = mmw.read_object(device_ip, device_id, 0x606C, 0)

                # Check if the actual velocity is within the defined tolerance of the expected velocity
                if abs(actual_velocity - expected_value) <= TOLERANCE * expected_value:
                    break  # Exit the loop if velocity is within tolerance

                # Check if the timeout has been exceeded
                elapsed_time = time.time() - start_time
                if elapsed_time > TIMEOUT:
                    # Timeout reached without the motor reaching the target value
                    pytest.fail(f"Timeout reached! Actual velocity {actual_velocity} didn't reach expected velocity {expected_value}")

            # Disable the device operation after the test
            mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)

            # Sleep for 2 seconds
            time.sleep(2)