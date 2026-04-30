__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import logging
import pytest
import random
import numpy as np
import math
import time

"""
Profile Position Mode Tests

This module contains tests for evaluating the position profile behavior
on Synapticon drives. The tests interact with the device using various SDO (Service Data Object)
indexes and subindexes to read and write configuration and state information.

The main test executes a position profile with randomized velocity, acceleration,
and direction, verifying that the actual position closely follows the demand position
within a defined tolerance.

Object Dictionary Access Table

| Index    | Sub | Access       | Purpose                                         |
|----------|-----|--------------|-------------------------------------------------|
| 0x60FC   | 0   | read_object  | Position demand                                 |
| 0x6064   | 0   | read_object  | Actual position                                 |
| 0x2012   | 9   | read_object  | Position controller encoder resolution           |
| 0x605A   | 0   | write_object | Quick stop option code                          |
| 0x6083   | 0   | write_object | Profile acceleration                            |
| 0x6084   | 0   | write_object | Profile deceleration                            |
| 0x6081   | 0   | write_object | Profile velocity                                |
| 0x607A   | 0   | write_object | Target position                                 |
| 0x6041   | 0   | read_object  | Status word                                     |
"""
logger = logging.getLogger(__name__)

# Define constants for tolerance and bit mask for status word validation
TOLERANCE = 0.05
MASK = 0b0001000000000000  # Bit mask for 12th bit (set-point acknowledge) of the status word

def collect_position_data(mmw, device_ip, device_id):
    """
    Collects position demand and actual position data from the device.

    This function repeatedly reads the position demand (object 0x60FC) and the actual position
    (object 0x6064) from the device 200 times. It then returns only the last 50 data points
    for both demand and actual positions as numpy arrays for easier analysis.
    """

    # Initialize lists to store the position data
    position_demand_data = []
    position_actual_data = []

    # Collect data 200 times from the device
    for _ in range(200):
        # Read and append the demand position (object 0x60FC)
        position_demand_data.append(mmw.read_object(device_ip, device_id, 0x60fc, 0))

        # Read and append the actual position (object 0x6064)
        position_actual_data.append(mmw.read_object(device_ip, device_id, 0x6064, 0))

    # Return only the last 50 data points from both lists as numpy arrays
    return np.array(position_demand_data[-50:]), np.array(position_actual_data[-50:])

class TestProfilePosition:
    """
    A test class to evaluate the position profile behavior of devices.

    This class defines a set of tests to move a motor along a position profile,
    varying parameters such as velocity, acceleration, and direction.
    """

    @pytest.mark.parametrize("profile_velocity",     [random.uniform(1000, 2000)])
    @pytest.mark.parametrize("profile_deceleration", [random.uniform(1000, 2000)])
    @pytest.mark.parametrize("profile_acceleration", [random.uniform(1000, 2000)])
    @pytest.mark.parametrize("direction", [1, -1])
    def test_profile_position_ramp(self, mmw, device, profile_velocity, profile_deceleration, profile_acceleration, direction):
        """
        Executes a position profile on the slave and evaluates the trajectory.

        This test moves the motor in a random direction with random velocity,
        acceleration, and deceleration to ensure the motor operates within the
        defined parameters and tolerances.
        """

        # Loop through each device in the device list to perform the test
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(f"Running Position Profile Mode on {device_name} at position {device_position}...")

        # Retrieve the position controller encoder resolution for the device
        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)

        # Ensure the encoder is enabled for position control
        if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
            pytest.fail(f"Position controller encoder is not enabled for device {device_name} at position {device_position}.")

        # Get the encoder configuration object and resolution
        position_encoder_object = mmw.get_encoder_config_object(position_encoder_index)

        # Configure the quick stop procedure to quick stop active
        mmw.write_object(device_ip, device_id, 0x605A, 0, 6)

        resolution = mmw.read_object(device_ip, device_id, position_encoder_object, 3)

        # Get the gear ratio and scaling factor for the device
        gear_ratio = mmw.get_gear_ratio(device_ip, device_id)

        # Set acceleration, deceleration, and profile velocity for torque control testing
        mmw.write_object(device_ip, device_id, 0x6083, 0, profile_acceleration)
        mmw.write_object(device_ip, device_id, 0x6084, 0, profile_deceleration)
        mmw.write_object(device_ip, device_id, 0x6081, 0, profile_velocity)

        # Set the operation mode to position profile mode
        mmw.set_mode_of_operation(device_ip, device_id, mmw.PROFILE_POSITION_MODE)

        # Loop through the to check transition between quick stop and operation mode
        for i in range(2):
            # Set the current position to zero to start the movement
            mmw.set_current_position(device_ip, device_id, 0)

            # Read the actual position of the device
            actual_position = mmw.read_object(device_ip, device_id, 0x6064, 0)

            # Calculate the target position based on revolutions and resolution
            target_position = actual_position + round(resolution / gear_ratio)

            # Set the target position for the device
            mmw.write_object(device_ip, device_id, 0x607A, 0, direction * target_position)

            # Reload the configuration after the mode change
            mmw.reload_drive_configuration(device_ip, device_id)

            # Enable the operation of the device
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Set the bit 4 and 5 to 1 to allow setting the new target position
            mmw.pp_start_next_position_now(device_ip, device_id)

            # Check if bit 12 in the status word is set, indicating acknowledgment of the set-point
            status_word = mmw.read_object(device_ip, device_id, 0x6041, 0)
            assert (status_word & MASK) <= MASK, f"Status word bit 12 is not high. Current status word: {bin(status_word)}"

            # Collect the demand and actual position data
            position_demand_data, position_actual_data = collect_position_data(mmw, device_ip, device_id)

            # Compute the error between the demand and actual position data
            error = np.abs(position_demand_data - position_actual_data)

            # Calculate the maximum allowed tolerance based on the target position
            max_tolerance = TOLERANCE * abs(target_position)

            # Assert that the maximum error is within the allowed tolerance
            assert max(error) <= abs(max_tolerance), f'Max error {max(error)} exceeds the threshold value {max_tolerance} for {device_name} at position {device_position}.'

            # Set the device to Quick Stop Active state
            mmw.set_device_state(device_ip, device_id, mmw.QUICK_STOP_ACTIVE)

            # Check if the device has reached the Quick Stop state
            assert mmw.get_device_state(device_ip, device_id) == mmw.QUICK_STOP_ACTIVE, f"Device {device_name} at position {device_position} didn't reach Quick Stop state."

            # Wait for 5 seconds to allow the device to transition to Quick Stop
            time.sleep(5)
