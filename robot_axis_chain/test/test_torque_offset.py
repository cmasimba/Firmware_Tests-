__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""
Torque Offset Tests

This module contains tests for evaluating the torque offset functionality
on Synapticon drives. The tests interact with the device using various SDO (Service Data Object)
indexes and subindexes to read and write configuration and state information.

The test verifies that when a target torque and torque offset are commanded, the drive's
torque demand (0x6074) correctly equals target + offset. This is checked via the demand
value rather than the actual torque (0x6077) because on a low-load test bench the motor
accelerates to max speed and the actual torque drops to friction level, making it
impossible to validate the setpoint from the actual torque alone.

Object Dictionary Access Table

+---------+----------+--------------+------------------------------------------+
| Index   | Sub      | Access       | Purpose                                  |
+=========+==========+==============+==========================================+
| 0x2010  | 12       | read_object  | Torque encoder resolution/index          |
| 0x6072  | 0        | read_object  | Max torque (per-mille of rated)          |
| 0x6071  | 0        | write_object | Target torque setpoint                   |
| 0x60B2  | 0        | write_object | Torque offset value                      |
| 0x6074  | 0        | read_object  | Torque demand value                      |
+---------+----------+--------------+------------------------------------------+
"""

import logging
import pytest
import time
import random

# Logger configuration
logger = logging.getLogger(__name__)

# Timeout for the torque demand to settle (seconds)
TIMEOUT = 10

# Settle time after enabling the drive before reading the demand (seconds)
SETTLE_TIME = 2

# All torque OD values are in per-mille of rated torque (1000 = 100% rated)
# The drive can physically achieve up to ~105% (1050 per-mille)
MAX_ACHIEVABLE_TORQUE_PERMILLE = 1050

class TestTorqueOffset:
    """
    Test class for verifying the torque offset feature on the motor controller.

    Validates that the torque demand (0x6074) equals target_torque + offset_value
    in both Profile Torque and Cyclic Sync Torque modes.
    """

    @pytest.mark.parametrize("offset_value", [0, int(random.uniform(10, 50))])
    @pytest.mark.parametrize("target_torque", [int(random.uniform(20, 50)), int(random.uniform(20, 50))])
    def test_torque_offset(self, mmw, device, offset_value, target_torque):
        """Verifies the torque demand equals target + offset for each device."""

        # Extract device details
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info(f"Running Torque Offset test on {device_name} at position {device_position}...")

        # Retrieve the torque encoder index
        torque_encoder_index = mmw.read_object(device_ip, device_id, 0x2010, 12)

        # Check if the encoder is enabled
        if not mmw.is_encoder_enabled(device_ip, device_id, torque_encoder_index):
            logger.warning(f"Torque controller encoder is not enabled for {device_name}. Skipping this device.")
            pytest.skip(f"Torque controller encoder is not enabled for {device_name}. Skipping this device.")

        # Read the max torque limit and validate that our target is within safe bounds
        max_torque = mmw.read_object(device_ip, device_id, 0x6072, 0)
        expected_demand = target_torque + offset_value

        assert expected_demand <= min(max_torque, MAX_ACHIEVABLE_TORQUE_PERMILLE), \
            f"Combined torque {expected_demand} per-mille exceeds safe limit " \
            f"(max_torque={max_torque}, achievable={MAX_ACHIEVABLE_TORQUE_PERMILLE})"

        logger.info(f"Target torque: {target_torque}, Offset: {offset_value}, Expected demand: {expected_demand}")

        # Set the target torque and offset value on the drive
        mmw.write_object(device_ip, device_id, 0x6071, 0, target_torque)
        mmw.write_object(device_ip, device_id, 0x60B2, 0, offset_value)

        # Modes to test
        modes = [mmw.PROFILE_TORQUE_MODE, mmw.CYCLIC_SYNC_TORQUE_MODE]

        for mode in modes:
            # Set the device's operating mode
            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # Enable the device operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Allow the drive to settle before checking the demand
            time.sleep(SETTLE_TIME)

            # Poll torque demand (0x6074) until it matches the expected value
            start_time = time.time()

            while True:
                # Read the torque demand — what the controller is commanding
                torque_demand = mmw.read_object(device_ip, device_id, 0x6074, 0)

                if torque_demand == expected_demand:
                    logger.info(f"Mode {mode}: Torque demand {torque_demand} matches expected {expected_demand}")
                    break

                # Check if the timeout has been exceeded
                elapsed_time = time.time() - start_time
                if elapsed_time > TIMEOUT:
                    pytest.fail(
                        f"Timeout reached! Torque demand {torque_demand} didn't reach "
                        f"expected demand {expected_demand} (target={target_torque}, offset={offset_value}, mode={mode})"
                    )

            # Disable the device operation after the test
            mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)

            # Sleep before the next mode iteration
            time.sleep(2)
