"""
Overspeed protection limit feature
"""

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2024, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import time
import logging
import pytest
import random

"""
Overspeed Protection Limit Tests

This module contains tests for evaluating the overspeed protection limit feature
on Synapticon drives. The tests interact with the device using various SDO (Service Data Object)
indexes and subindexes to read and write configuration and state information.

The main test configures the overspeed protection limit, enables the drive in CST mode
with field weakening, and verifies that exceeding the configured velocity triggers
the overspeed protection error.

Object Dictionary Access Table

+----------+-----+--------------+---------------------------------------------+
| Index    | Sub | Access       | Purpose                                     |
+==========+=====+==============+=============================================+
| 0x6080   | 0   | read_object  | Maximum motor speed                         |
| 0x200C   | 0   | write_object | Overspeed protection limit                  |
| 0x2010   | 4   | write_object | Field Weakening enable                      |
| 0x2010   | 5   | write_object | Field Weakening percentage                  |
| 0x6071   | 0   | write_object | Target torque                               |
+----------+-----+--------------+---------------------------------------------+
"""
# Set up logger for test logging
logger = logging.getLogger(__name__)


# Timeout in seconds for waiting for the overspeed protection to trigger
TEST_TIME_OUT_SEC = 20

class TestOverspeedProtectionUnit:

    @pytest.mark.parametrize("overspeed_protection_limit_percentage", [int(random.uniform(0, 10))])
    def test_overspeed_protection_limit(self, mmw, device, overspeed_protection_limit_percentage):
        """
        This test verifies the functionality of the overspeed protection feature.

        - Configures the overspeed protection limit (0x200C) on the device.
        - Enables the drive in CST mode and field weakening mode to allow the motor to exceed the configured overspeed protection limit.
        - Verifies that when the actual motor velocity exceeds the limit, the drive raises an overspeed error ('OvrSpLmt').
        """

        # Iterate through each device in the device list to perform the test
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info(f"Running test on {device_name} at position {device_position}...")

        # Retrieve scaling factor for converting the motor speed from user units to RPM
        si_unit_velocity_factor = mmw.get_si_unit_scaling_factor(device_ip, device_id)

        # Retrieve the maximum motor speed (in user-defined units)
        max_motor_speed = mmw.read_object(device_ip, device_id, 0x6080, 0)

        # Convert the maximum motor speed to RPM by applying the scaling factor
        max_motor_speed_rpm = int(max_motor_speed / si_unit_velocity_factor)

        # Set the overspeed protection limit percentage on the device
        mmw.write_object(device_ip, device_id, 0x200C, 0, overspeed_protection_limit_percentage)

        # Calculate the overspeed protection limit in motor RPM, based on the configured percentage
        overspeed_protection_limit_motor_frame_rpm = \
            int(max_motor_speed_rpm + (overspeed_protection_limit_percentage / 100) * max_motor_speed_rpm)

        # Enable Field Weakening mode to allow higher speeds beyond the normal operating range
        mmw.write_object(device_ip, device_id, 0x2010, 4, 1)  # Enable Field Weakening
        mmw.write_object(device_ip, device_id, 0x2010, 5, 50)  # Set Field Weakening to 50%

        # Reload the drive configuration after setting the parameters
        mmw.reload_drive_configuration(device_ip, device_id)

        # Enable the drive and set it to Cyclic Synchronized Torque Mode (CST)
        mmw.set_mode_of_operation(device_ip, device_id, mmw.CYCLIC_SYNC_TORQUE_MODE)
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

        # Initialize target torque to zero
        target_torque = 0

        # Set a timeout value to break the loop if the test takes too long
        timeout = time.time() + TEST_TIME_OUT_SEC

        # Start increasing target torque in small steps until overspeed protection is triggered
        while True:

            # Increment the target torque by a fixed amount on each iteration
            target_torque += 10

            # Set the target torque on the device
            mmw.write_object(device_ip, device_id, 0x6071, 0, target_torque)

            # Read the device's error report to check if the overspeed protection limit has been triggered
            error_report = mmw.error_report(device_ip, device_id)

            # If the overspeed limit error is detected, log success and break the loop
            if error_report == 'OvrSpLmt':
                logger.info(f"Test Overspeed Protection Passed on device {device_name}")
                break

            # If the timeout is exceeded without triggering the error, log an error and break the loop
            if time.time() > timeout:
                pytest.fail(f"Device {device_id} could not exceed Overspeed protection limit \
                    {overspeed_protection_limit_motor_frame_rpm} RPM within {TEST_TIME_OUT_SEC} seconds.")
                break

            # Sleep for a short duration before the next iteration to avoid overloading the system
            time.sleep(0.001)
