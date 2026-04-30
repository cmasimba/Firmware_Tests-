__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2022, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""
Home Offset Tests

This module contains tests for evaluating the home offset functionality on Synapticon drives.
The tests interact with the device using various SDO (Service Data Object) indexes and subindexes
to read and write configuration and state information.

The main test verifies the correct conversion of position values between user and encoder reference frames
by configuring home offset and target position values, performing conversions, and checking the results.

Object Dictionary Access Table

+----------+-----+--------------+---------------------------------------------+
| Index    | Sub | Access       | Purpose                                     |
+==========+=====+==============+=============================================+
| 0x607D   | 1   | write_object | Software position limit (lower)             |
| 0x607D   | 2   | write/read   | Software position limit (upper)             |
| 0x6080   | 0   | read/write   | Max motor speed (RPM)                       |
| 0x6092   | 1   | write_object | Feed (disable)                              |
| 0x607C   | 0   | write_object | Home offset                                 |
| 0x607A   | 0   | write_object | Target position                             |
| 0x60FC   | 0   | read_object  | Position demand internal value              |
+----------+-----+--------------+---------------------------------------------+
"""

import random
import logging

# Logger setup
logger = logging.getLogger(__name__)

class TestHomeOffset:
    """
    Class for testing home offset functionality on devices.
    It tests the conversion of position values between user and encoder reference frames.
    """

    def test_conversion_between_user_and_encoder_frame(self, mmw, device):
        """
        Test checks the functionality of position conversion between user and encoder reference frames.

        This test:
        1. Configures Home offset and Target position as large values.
        2. Converts these values between user and encoder frames using the firmware.
        3. Checks if the conversion worked correctly by comparing the internal position demand
           value (after conversion) with the target position.

        Expected behavior:
        If the conversion works correctly and no overflow occurs, the position demand internal
        value will match the target position value. If this is not the case, the test will fail.
        """

        # Constants for min and max values in 32-bit and unsigned 32-bit range
        min_position_limit  = -2147483648
        max_position_limit  = 2147483647
        Feed_Disable        = 4294967295

        # Iterate over each device in the device list
        # Extract device parameters
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']
        logger.info(f"Running test on {device_name} at position {device_position}...")

        # Disable software position limits during the test by setting them to extreme values
        mmw.write_object(device_ip, device_id, 0x607D, 1, min_position_limit)  # Set lower limit
        mmw.write_object(device_ip, device_id, 0x607D, 2, max_position_limit)  # Set upper limit

        # Set max motor speed to 5% of its initial value to reduce movement speed during the test
        max_motor_speed_rpm = mmw.read_object(device_ip, device_id, 0x6080, 0)
        mmw.write_object(device_ip, device_id, 0x6080, 0, int(0.05 * max_motor_speed_rpm))

        # Disable the Feed (could be a safety or operational parameter)
        mmw.write_object(device_ip, device_id, 0x6092, 1, Feed_Disable)

        # Read the max position software limit to compute the home offset
        max_position_range_limit = mmw.read_object(device_ip, device_id, 0x607D, 2)
        home_offset = int(max_position_range_limit / 2)  # Home offset is set to half of the max range limit
        mmw.write_object(device_ip, device_id, 0x607C, 0, home_offset)

        # Reload the drive configuration after making changes
        mmw.reload_drive_configuration(device_ip, device_id)

        # Set the target position to a value that wraps around the range limit for a random number of ticks
        nr_wrapped_ticks = random.randint(2, 100)  # Random number of ticks to wrap around
        target_position = min_position_limit + nr_wrapped_ticks  # Set target position beyond min limit
        mmw.write_object(device_ip, device_id, 0x607A, 0, target_position)

        # Enable the drive and set the operation mode
        mmw.set_mode_of_operation(device_ip, device_id, mmw.CYCLIC_SYNC_POSITION_MODE)
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

        # Read the internal position demand value after conversion
        position_demand_internal_value = mmw.read_object(device_ip, device_id, 0x60FC, 0)

        # Assert that the internal position demand value matches the target position
        assert position_demand_internal_value == target_position, \
            "Value in user frame is {} while expected value was {} for {} at position {}.".\
            format(position_demand_internal_value, target_position, device_name, device_position)
