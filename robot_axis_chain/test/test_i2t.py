__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

"""
Motor I2T Protection Tests

This module contains tests for evaluating the I2T (current-time protection) feature
on Synapticon drives. The tests interact with the device using various SDO (Service Data Object)
indexes and subindexes to read and write configuration and state information.

The main test verifies I2T protection across different modes: Disable, Current Limit, and Error.
It monitors the motor's heat index by adjusting the torque and ensures proper fault responses.
Brakes are required to execute these tests.

Object Dictionary Access Table

+----------+-----+--------------+---------------------------------------------------------------+
| Index    | Sub | Access       | Purpose                                                       |
+==========+=====+==============+===============================================================+
| 0x606C   | 0   | read_object  | Actual velocity (used in brake_verification)                  |
| 0x200A   | 3   | read_object  | Motor heat index (used in multiple methods)                   |
| 0x203F   | 1   | read_object  | Error description (used in check_i2t_method_verification)     |
| 0x200A   | 1   | write_object | I2T protection mode (set_i2t_mode)                            |
| 0x200A   | 2   | write_object | I2T peak time (test_i2t)                                      |
| 0x6071   | 0   | write_object | Torque value (increase_torque_until_heat_index_rises, test_i2t)|
| 0x2004   | 7   | write_object | Engage brake (test_i2t)                                       |
| 0x6040   | 0   | write_object | Motor shutdown (test_i2t)                                     |
+----------+-----+--------------+---------------------------------------------------------------+
"""

import logging
import pytest
import random
import numpy as np
import time

# Initialize logger
logger = logging.getLogger(__name__)

# Constant for target heat index value
TARGET_VALUE = 100

class TestI2T:
    """
    Class to verify the functionality of the I2T protection feature for motors.

    It tests the motor's response to I2T under different modes:
    - Disabled Mode: No fault should be raised when heat index exceeds the threshold.
    - Current Limit Mode: A warning fault should be triggered when the heat index exceeds the threshold.
    - Error Mode: An error fault should be triggered when the heat index exceeds the threshold.
    """

    def set_i2t_mode(self, mmw, device_ip, device_id, mode: int):
        """
        Set the I2T protection mode for the motor device.

        mode: I2T protection mode.
              - 0: Disabled mode
              - 1: Current Limit mode
              - 2: Error mode
        """
        mmw.write_object(device_ip, device_id, 0x200A, 1, mode)

    def brake_verification(self, mmw, device_ip, device_id):
        """
        Verifies if the brake can be configured based on the actual velocity of the device.
        Returns:
            bool: Returns `True` if the actual velocity is greater than 5, indicating that
                it's safe to configure the brake. Otherwise, returns `False`.
        """
        # Get the actual velocity from the device's parameter (0x606C) and index (0)
        actual_velocity = mmw.read_object(device_ip, device_id, 0x606C, 0)

        # Check if the actual velocity exceeds the threshold of 5 RPM
        if actual_velocity > 5:
            return True  # No Brakes Founded
        else:
            return False  # Brakes Founded

    def check_i2t_method_verification(self, mmw, device_ip, device_id, mode, timeout=120, check_interval=1):
        """
        Wait for the motor heat index to reach or exceed the target value
        and check for the expected fault state."""


        # Start the timer to track timeout
        start_time = time.time()

        # Loop indefinitely to keep checking the motor's heat index
        while True:
            # Retrieve the current motor heat index from the device
            motor_heat_index = mmw.read_object(device_ip, device_id, 0x200A, 3)
            # Get the error description (if any) from the object dictionary
            error_description = mmw.read_object(device_ip, device_id, 0x203F, 1)

            # Check the fault/warning state based on the mode
            if   mode == 0 and motor_heat_index >= TARGET_VALUE and error_description != 'MotorI2t':
                break
            elif mode == 1 and mmw.has_warning(device_ip, device_id) and error_description == 'MotorI2t':
                break
            elif mode == 2 and mmw.has_fault(device_ip, device_id) and error_description == 'MotorI2t':
                break

           # Check if the timeout has been exceeded
            elapsed_time = time.time() - start_time
            if elapsed_time > timeout:
                # Timeout reached without the motor reaching the target value
                pytest.fail(f"Brakes are not engaging properly or there is no actual hardware brake")

            # Wait for the specified interval before checking again
            time.sleep(check_interval)

    def wait_for_heat_index_to_zero(self, mmw, device_ip, device_id):
        """
        Wait for the motor's heat index to decrease to zero.
        """
        while True:
            motor_heat_index = mmw.read_object(device_ip, device_id, 0x200A, 3)
            if motor_heat_index == 0:
                break

    def increase_torque_until_heat_index_rises(self, mmw, device_ip, device_id, timeout=60, check_interval=1):
        """
        Gradually increase the torque until the motor's heat index rises above zero.

        Parameters:
        - timeout: Maximum time to wait for the heat index to rise above zero (in seconds).
        - check_interval: Time between each check of the motor's heat index (in seconds).
        """
        start_time = time.time()  # Start the timer for timeout

        # Retrieve the initial torque value and increase it by 1% for the first step
        torque_value = 0

        while True:
            # Retrieve the current motor heat index
            motor_heat_index = mmw.read_object(device_ip, device_id, 0x200A, 3)

            # Set the motor's torque value
            mmw.write_object(device_ip, device_id, 0x6071, 0, torque_value)

            # Check if the heat index has risen above zero
            if motor_heat_index > 0 or mmw.has_warning(device_ip, device_id) or mmw.has_fault(device_ip, device_id):
                break

            # Check if the timeout has been reached
            elapsed_time = time.time() - start_time

            # Check if the timeout has been exceeded or if the brake verification fails
            if elapsed_time > timeout:
                pytest.fail(f"Timeout exceeded without the heat index increasing.")
            elif self.brake_verification(mmw, device_ip, device_id):
                pytest.fail(f"Physical brake system is unavailable.")

            # Increment the torque by 1% for the next iteration
            torque_value += 50
            time.sleep(check_interval)  # Wait before checking again

    def test_i2t(self, mmw, device):
        """
        Automated test for motor protection mechanisms, specifically the I2T feature.

        This test applies torque under different I2T protection modes:
        1. I2T Disabled: No fault is triggered when the heat index exceeds the threshold.
        2. I2T Current Limit: A warning fault is triggered when the heat index exceeds threshold.
        3. I2T Error: An error fault is triggered when the heat index exceeds the threshold.
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(f"Running I2T test on {device_name} at position {device_position}...")

        # Generate a random peak time for the I2T feature (to simulate variable test conditions)
        i2t_peak_time = random.randint(0, 3000)

        # Set the I2T mode to 1 (Initial test mode)
        self.set_i2t_mode(mmw, device_ip, device_id, 1)

        # Set the I2T peak time parameter (0x200A is the register address for this setting)
        mmw.write_object(device_ip, device_id, 0x200A, 2, i2t_peak_time)

        # ShutDown state
        mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)

        # Reload the drive configuration after setting the new I2T parameters
        mmw.reload_drive_configuration(device_ip, device_id)

        logger.info(f"Running I2T test with a peak time of {i2t_peak_time}ms")

        # Check if brakes are available on the device, skip test if no brakes
        if not mmw.has_brake(device_ip, device_id):
            logger.warning(f"Skipping test for {device_name} at position {device_position} as no brakes are available.")
            pytest.skip(f"Skipping test for {device_name} at position {device_position} as no brakes are available.")

        # Modes for I2T feature testing: Disable Mode, Current Limit Mode, Error Mode
        modes = ["Disable Mode", "Current Limit Mode", "Error Mode"]

        # Iterate through all 3 I2T modes
        for mode in range(3):

            # Set operating mode to CST (constant speed torque)
            mmw.set_mode_of_operation(device_ip, device_id, mmw.CYCLIC_SYNC_TORQUE_MODE)

            # Reset the torque setting to default
            mmw.write_object(device_ip, device_id, 0x6071, 0, 0)

            # --- TEST PHASE ---
            # Set the I2T mode (Disable, Current Limit, or Error) for the device
            self.set_i2t_mode(mmw, device_ip, device_id, mode)

            # Reload configuration to apply changes made to I2T mode
            mmw.reload_drive_configuration(device_ip, device_id)

            # wait to load configuration properly
            time.sleep(5)

            # Enable the motor operation after configuration
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Ensure the heat index has reset to zero before every
            self.wait_for_heat_index_to_zero(mmw, device_ip, device_id)

            # Wait after enabling the operation
            time.sleep(5)

            # Engage the brakes to stop the motor (simulate motor protection scenario)
            mmw.write_object(device_ip, device_id, 0x2004, 7, 1)

            logger.info(f"Engaging brake to block the motor")

            # Gradually increase torque until the motor's heat index rises
            self.increase_torque_until_heat_index_rises(mmw, device_ip, device_id)

            # Wait for the heat index to rise and check the motor's reaction
            self.check_i2t_method_verification(mmw, device_ip, device_id, mode)

            logger.info(f"I2t passed in {modes[mode]}")

            # If the mode is not the error state, shut down the motor (for testing safety)
            if mode < 2:
                mmw.write_object(device_ip, device_id, 0x6040, 0, 0b00000000)


        # After testing all modes, ensure the heat index has reset to zero
        self.wait_for_heat_index_to_zero(mmw, device_ip, device_id)

        logger.info(f"Completed I2T test for {device_name} at position {device_position}")