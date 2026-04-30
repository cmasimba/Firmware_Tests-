__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""
The Basic Motor Control Tests verify the motor's ability to follow position commands, respect software position limits,
and achieve target positions within tolerance. These tests focus on position profiling and ensuring the motor handles limits correctly.
"""

import logging
import pytest
import time
from random import randint

"""
Basic Motor Control and Software Position Limit Tests

This module contains tests for verifying the motor's ability to follow position commands,
respect software position limits, and achieve target positions within tolerance on Synapticon drives.
The tests interact with the device using various SDO (Service Data Object) indexes and subindexes
to read and write configuration and state information.

The main test executes position profiling with different combinations of software position limits,
collects demand and actual position data, and ensures the motor handles limits correctly.

Object Dictionary Access Table

+----------+-----+--------------+--------------------------------------------------+
| Index    | Sub | Access       | Purpose                                          |
+==========+=====+==============+==================================================+
| 0x607A   | 0   | write_object | Target position (set by start_trajectory)        |
| 0x60FC   | 0   | read_object  | Position demand value (checked in is_target_reached) |
| 0x6064   | 0   | read_object  | Actual position (used to set software limits)    |
| 0x607D   | 1   | write_object | Software position limit - lower (set in check_position_limit) |
| 0x607D   | 2   | write_object | Software position limit - upper (set in check_position_limit) |
| 0x2012   | 9   | read_object  | Position controller encoder index (used in test) |
| <dynamic>| 3   | read_object  | Encoder resolution (object index from config)    |
| 0x607D   | 1   | read_object  | Min position range limit (used in test)          |
| 0x607D   | 2   | read_object  | Max position range limit (used in test)          |
+----------+-----+--------------+--------------------------------------------------+
"""

logger = logging.getLogger(__name__)

# Constants or configuration values
TARGET_TOLERENCE       = 0.05
PROFILER_TIMEOUT       = 30
STABILIZATION_DURATION = 2

def start_trajectory(mmw, device_ip, device_id, target_position_tcks):
    """
    Start a position profiler trajectory.
    """

    # Tell the profiler to execute the latest target.
    mmw.write_object(device_ip, device_id, 0x607A, 0, target_position_tcks)
    mmw.pp_start_next_position_now(device_ip, device_id)

def is_target_reached(mmw, device_ip, device_id, expected_position_internal=None):
    """
    Check if the target position is achieved.
    """

    # Check if the profiler is done
    position_demand_internal_value = mmw.read_object(device_ip, device_id, 0x60FC, 0)

    # Calculate the absolute difference between the current position and the expected position
    difference = abs(position_demand_internal_value - expected_position_internal)

    # Check if the difference is within the tolerance range
    if difference <= abs(TARGET_TOLERENCE* expected_position_internal):
        return True
    else:
        return False

def go_to_position(mmw, device_ip, device_id, target_position, expected_position=None):
    """
    Go to target position and wait until it is achieved.
    """

    start_trajectory(mmw, device_ip, device_id, target_position)

    # Check if the profiler is done
    timeout = time.time() + PROFILER_TIMEOUT
    while True:
        if is_target_reached(mmw, device_ip, device_id, expected_position):
            break
        if time.time() > timeout:
            pytest.fail(f"Expected position ({expected_position}) wasn't achieved when setting target position ({target_position}).")
        time.sleep(0.5)

def check_position_limit(mmw, device_ip, device_id, min_position_limit_offset, max_position_limit_offset, target_position, expected_position, reference_position=None):
    """Remove the limits to go to an initial position, then apply the selected limits, set the
    target position and check if it is achieved."""

    # Use the reference position (starting_position) if provided, otherwise fall back to reading
    # the actual position. Using a consistent reference avoids drift between set and read positions
    # that can push the target right onto the software limit boundary.
    if reference_position is not None:
        base_position = reference_position
    else:
        base_position = mmw.read_object(device_ip, device_id, 0x6064, 0)

    min_software_position_limit = base_position + min_position_limit_offset
    max_software_position_limit = base_position + max_position_limit_offset

    # Set lower and upper software limit
    mmw.write_object(device_ip, device_id, 0x607D, 1, min_software_position_limit)  # Set lower limit
    mmw.write_object(device_ip, device_id, 0x607D, 2, max_software_position_limit)  # Set upper limit

    # Reload the drive configuration after making changes
    mmw.reload_drive_configuration(device_ip, device_id)

    # Enable the motor operation after setting the mode
    mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

    go_to_position(mmw, device_ip, device_id,target_position, expected_position)

def set_position_and_check_limits(mmw, device_ip, device_id, min_position_range_limit, max_position_range_limit, distance_between_setpoints, offset):
    """
    Generalized function to set position, calculate the setpoint, and check limits.
    """
    # Calculate the allowed range for the starting position
    min_start_position_allowed = min_position_range_limit + offset * distance_between_setpoints
    max_start_position_allowed = max_position_range_limit - offset * distance_between_setpoints

    # Skip this offset if the device's position range is too narrow
    if min_start_position_allowed > max_start_position_allowed:
        logger.info(f"Skipping LIMIT {offset}: position range too narrow "
                     f"(need {2 * offset * distance_between_setpoints} ticks, "
                     f"have {max_position_range_limit - min_position_range_limit} ticks)")
        return

    starting_position = randint(min_start_position_allowed, max_start_position_allowed)

    # Set current position
    mmw.set_current_position(device_ip, device_id, starting_position)

    # Calculate target position based on offset and direction
    if offset % 2 == 0:  # Even offsets: Move forward
        target_position = starting_position + offset * distance_between_setpoints
        expected_position = target_position
        min_position_limit_offset = -offset * distance_between_setpoints
        max_position_limit_offset = offset * distance_between_setpoints
    else:  # Odd offsets: Move backward
        target_position   = starting_position - offset * distance_between_setpoints
        expected_position = target_position
        min_position_limit_offset = -offset * distance_between_setpoints
        max_position_limit_offset = offset * distance_between_setpoints

    # Perform position limit check — pass starting_position so limits are calculated
    # from the same reference as the target position
    check_position_limit(mmw, device_ip, device_id, min_position_limit_offset, max_position_limit_offset, target_position, expected_position, starting_position)

    # Disable motor and wait for it to fully settle before the next iteration
    mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)
    time.sleep(STABILIZATION_DURATION)

    logger.info(f"Passed for LIMIT {offset}")

class TestProfilePositionLimits:
    """Execute the position profiler with different combinations of software position limits and target position.
    """

    def test_profile_position_software_limit(self, mmw, device):
        """Evaluate the position profiler across Software position limit setpoints.

        This test sets the position limits around the current position, and executes position profiled motion to a
        target position higher than the max limit.

        """

        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info(f"Running profile position software limit test on {device_name} at position {device_position}...")

        # Get the position controller encoder resolution
        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)

        # Check if the encoder is enabled
        if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
            pytest.fail("Position controller encoder is not enabled")

        position_encoder_object = mmw.get_encoder_config_object(position_encoder_index)

        # Get the encoder resolution
        resolution = mmw.read_object(device_ip, device_id, position_encoder_object, 3)

        # Get the gear ratio
        gear_ratio = mmw.get_gear_ratio(device_ip, device_id)

        # Get the min range limit
        min_position_range_limit = mmw.read_object(device_ip, device_id, 0x607D, 1)

        # Get the max range limit
        max_position_range_limit = mmw.read_object(device_ip, device_id, 0x607D, 2)

        # Define how many motor revolutions should occur between setpoints
        motor_revolutions_between_setpoints = 3

        # Calculate the distance between setpoints based on the encoder resolution and gear ratio
        distance_between_setpoints = round(resolution * motor_revolutions_between_setpoints / gear_ratio)

        # Define a list of modes to test the device's position profiling under different operating modes
        modes = [mmw.PROFILE_POSITION_MODE, mmw.CYCLIC_SYNC_POSITION_MODE]

        # Iterate through each mode to run tests for position limits in both profiling modes
        for mode in modes:
            # Set the device's operating mode (either profile position or cyclic sync position mode)
            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # Loop through the different offset values (from 0 to 12) to check various position limits
            for offset in range(0, 13):

                # This checks whether the motor stays within the configured software limits
                set_position_and_check_limits(mmw, device_ip, device_id, min_position_range_limit, max_position_range_limit, distance_between_setpoints, offset)



