"""
Test skipped cycles
"""

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import logging
import time
import pytest

"""
Test skipped cycles

This module contains tests for evaluating skipped cycles in various operation modes
on Synapticon drives. The tests interact with the device using SDO (Service Data Object)
indexes and subindexes to read and write configuration and state information.

The main test iterates through different operation modes, sets targets to prevent motor movement,
switches modes, reloads configuration, enables operation, and checks for skipped cycles in both
MCS and DCS modes before and after a wait period. It asserts that skipped cycles remain zero
(except for Cogging Compensation Recording Mode, where warnings are logged if cycles are skipped).

Object Dictionary Access Table

+----------+-----+--------------+-----------------------+
| Index    | Sub | Access       | Purpose               |
+==========+=====+==============+=======================+
| 0x6071   | 0   | write_object | Target Torque         |
| 0x60B2   | 0   | write_object | Torque Offset         |
| 0x60FF   | 0   | write_object | Target Velocity       |
| 0x6064   | 0   | read_object  | Actual Position Value |
| 0x607A   | 0   | write_object | Target Position       |
+----------+-----+--------------+-----------------------+
"""

# Set up the logger
logger = logging.getLogger(__name__)


def get_skipped_cycles(mmw, device_ip, device_id, command):
    """
    return the number of skipped cycles for a given device in a specific mode.
    """
    # Send command to the device and get the response
    response = mmw.run_os_command(device_ip, device_id, command)

    # Check if 'skippedCycles' is in the response and return it
    if 'skippedCycles' in response:
        return response['skippedCycles']
    else:
        pytest.fail(f"Could not get skipped cycles for command '{command}'. Full response: {response}")
        return 0  # Unreachable code, but good practice

class TestSkippedCycles:
    """Test if the firmware skips cycles when entering different operation modes."""

    def test_skipped_cycles(self, mmw, device):
        """
        Test that the firmware skips cycles when entering any operational mode.
        """
        modes = [
        mmw.OPEN_LOOP_FIELD_MODE,
        mmw.DIAGNOSTICS_MODE,
        mmw.COGGING_COMPENSATION_RECORDING_MODE,
        mmw.PROFILE_TORQUE_MODE,
        mmw.PROFILE_VELOCITY_MODE,
        mmw.PROFILE_POSITION_MODE,
        mmw.DIAGNOSTICS_MODE,
        mmw.HOMING_MODE,
        mmw.CYCLIC_SYNC_POSITION_MODE,
        mmw.CYCLIC_SYNC_TORQUE_MODE,
        mmw.CYCLIC_SYNC_VELOCITY_MODE,
        ]
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(f"Running Skipped Cycle test on {device_name} at position {device_position}...")

        for mode in modes:

            # Set targets to prevent motor movement
            mmw.write_object(device_ip, device_id, 0x6071, 0, 0)  # Target Torque
            mmw.write_object(device_ip, device_id, 0x60B2, 0, 0)  # Torque Offset
            mmw.write_object(device_ip, device_id, 0x60FF, 0, 0)  # Target Velocity
            position_actual_value = mmw.read_object(device_ip, device_id, 0x6064, 0)  # Read actual position value
            mmw.write_object(device_ip, device_id, 0x607A, 0, position_actual_value)  # Target position

            # Set the operation mode
            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # Reload the drive configuration
            mmw.reload_drive_configuration(device_ip, device_id)

            # Enable the operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Add a small delay to allow the device to settle before sending OS commands
            time.sleep(0.5)

            # Retrieve the skipped cycles in both MCS and DCS modes
            mcs_skipped_cycles = get_skipped_cycles(mmw, device_ip, device_id, "13,1,0,0,0,0,0,0")
            dcs_skipped_cycles = get_skipped_cycles(mmw, device_ip, device_id, "13,0,0,0,0,0,0,0")

            # Wait for 10 seconds to allow cycles to accumulate
            time.sleep(10)

            # Check the difference in skipped cycles after the wait
            mcs_cycles_diff = get_skipped_cycles(mmw, device_ip, device_id, "13,1,0,0,0,0,0,0") - mcs_skipped_cycles
            dcs_cycles_diff = get_skipped_cycles(mmw, device_ip, device_id, "13,0,0,0,0,0,0,0") - dcs_skipped_cycles

            logger.debug(f"DCS skipped cycles: {dcs_cycles_diff} ({dcs_cycles_diff * 100 / 40000}%)")
            logger.debug(f"MCS skipped cycles: {mcs_cycles_diff} ({mcs_cycles_diff * 100 / 40000}%)")

            # Switch the device off (disabled mode)
            mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)

            # Raise a warning or error based on the operational mode
            if mode == mmw.COGGING_COMPENSATION_RECORDING_MODE:
                if mcs_cycles_diff != 0:
                    logger.warning(f"MCS skipped {mcs_cycles_diff} cycles in {mode} mode for {device_name} at position {device_position}.")
                if dcs_cycles_diff != 0:
                    logger.warning(f"DCS skipped {dcs_cycles_diff} cycles in {mode} mode for {device_name} at position {device_position}.")
            else:
                assert mcs_cycles_diff == 0, f"MCS skipped {mcs_cycles_diff} cycles in {mode} mode for {device_name} at position {device_position}."
                assert dcs_cycles_diff == 0, f"DCS skipped {dcs_cycles_diff} cycles in {mode} mode for {device_name} at position {device_position}."
