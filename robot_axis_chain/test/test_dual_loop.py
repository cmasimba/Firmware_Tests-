"""
Dual Loop Control Test - Profile Position and Cyclic Sync Position Modes

This test executes position profiles in both Profile Position (PP) mode and 
Cyclic Sync Position (CSP) mode, comparing actual motion with reference trajectory.

Object Dictionary Access Table

+----------+-----+--------------+-------------------------------------------+
| Index    | Sub | Access       | Purpose                                   |
+==========+=====+==============+===========================================+
| 0x2012   | 9   | read_object  | Position controller encoder index         |
| 0x605A   | 0   | write_object | Quick stop option code                    |
| 0x6081   | 0   | read_object  | Profile velocity                          |
| 0x6083   | 0   | read_object  | Profile acceleration                      |
| 0x6084   | 0   | read_object  | Profile deceleration                      |
| 0x607A   | 0   | write_object | Target position                           |
| 0x6064   | 0   | read_object  | Actual position                           |
| 0x6060   | 0   | write_object | Modes of operation                        |
| 0x6040   | 0   | write_object | Control word                              |
| 0x60FC   | 0   | read_object  | Position demand internal value            |
+----------+-----+--------------+-------------------------------------------+
"""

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

logger = logging.getLogger(__name__)

# Tolerance for position error (as fraction of resolution)
POSITION_TOLERANCE = 0.05



def collect_position_data(mmw, device_ip, device_id):
    """
    Collects position demand and actual position data from the device.
    
    Returns the last 50 data points as numpy arrays.
    """
    position_demand_data = []
    position_actual_data = []

    for _ in range(200):
        position_demand_data.append(mmw.read_object(device_ip, device_id, 0x60fc, 0))
        position_actual_data.append(mmw.read_object(device_ip, device_id, 0x6064, 0))

    return np.array(position_demand_data[-50:]), np.array(position_actual_data[-50:])


class TestDualLoop:
    """Moves a motor in Profile Position and Cyclic Sync Position modes."""

    @pytest.mark.parametrize("revolutions", [2])
    @pytest.mark.parametrize("direction", [1, -1])
    def test_dual_loop(self, mmw, device, revolutions, direction):
        """Test dual loop control in PP and CSP modes.
        
        This test executes position profiles in both Profile Position (PP) mode 
        and Cyclic Sync Position (CSP) mode, verifying that the motor follows 
        the commanded trajectory.
        """
        
        TIMEOUT_SEC = 40

        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']

        logger.info(f"Running Dual Loop Test on {device_name} at position {device_position}...")

        # Retrieve the position controller encoder index for the device
        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)

        # Ensure the encoder is enabled for position control
        if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
            pytest.fail(f"Position controller encoder is not enabled for {device_name}")

        # Get the encoder configuration object and resolution
        position_encoder_object = mmw.get_encoder_config_object(position_encoder_index)
        resolution = mmw.read_object(device_ip, device_id, position_encoder_object, 3)

        # Get gear ratio and scaling factors
        gear_ratio = mmw.get_gear_ratio(device_ip, device_id)

        # Configure the quick stop procedure
        mmw.write_object(device_ip, device_id, 0x605A, 0, 6)

        # Read profile parameters
        profile_velocity = mmw.read_object(device_ip, device_id, 0x6081, 0)
        profile_acceleration = mmw.read_object(device_ip, device_id, 0x6083, 0)
        profile_deceleration = mmw.read_object(device_ip, device_id, 0x6084, 0)

        # Skip if any profile parameter is 0
        if profile_velocity == 0 or profile_acceleration == 0 or profile_deceleration == 0:
            logger.warning(f"Skipping test for {device_name} - profile parameters are 0")
            pytest.skip(f"Profile parameters not configured for {device_name}")

        # Position tolerance in ticks
        target_tolerance_tcks = int(0.025 * resolution)

        # Set operation mode to Profile Position (mode 1)
        mmw.set_mode_of_operation(device_ip, device_id, mmw.PROFILE_POSITION_MODE)

        # Set current position to zero
        mmw.set_current_position(device_ip, device_id, 0)
        time.sleep(0.5)

        # Read actual position
        actual_position = mmw.read_object(device_ip, device_id, 0x6064, 0)

        # Calculate target position based on revolutions
        target_position_tcks = actual_position + round(resolution * revolutions / gear_ratio) * direction

        logger.info(f"Target position: {target_position_tcks} ticks, direction: {direction}")

        time.sleep(0.5)

        # ===== PROFILE POSITION MODE =====
        logger.info("Starting Profile Position Mode...")
        
        # Set target position
        mmw.write_object(device_ip, device_id, 0x607A, 0, target_position_tcks)
        mmw.reload_drive_configuration(device_ip, device_id)
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)
        mmw.pp_start_next_position_now(device_ip, device_id)

        # Poll for position reached in PP mode
        timeout = time.time() + TIMEOUT_SEC
        while True:
            actual_position = mmw.read_object(device_ip, device_id, 0x6064, 0)
            if abs(actual_position - target_position_tcks) < target_tolerance_tcks:
                logger.info(f"Profile Position mode completed at position {actual_position}")
                break

            if time.time() > timeout:
                mmw.write_object(device_ip, device_id, 0x6040, 0, 0x0000)
                pytest.fail(f"PP mode timeout - target {target_position_tcks}, actual {actual_position}")

            time.sleep(0.01)

        time.sleep(1.0)

        # ===== CYCLIC SYNC POSITION MODE =====
        logger.info("Starting Cyclic Sync Position Mode...")

        # Set current position near zero for CSP mode
        current_value = mmw.read_object(device_ip, device_id, 0x6064, 0)
        mmw.write_object(device_ip, device_id, 0x607A, 0, current_value + 2)
        mmw.write_object(device_ip, device_id, 0x607A, 0, 0)
        time.sleep(0.5)

        # Switch to CSP mode (mode 8)
        mmw.write_object(device_ip, device_id, 0x6060, 0, 8)
        mmw.reload_drive_configuration(device_ip, device_id)

        # Enable operation in CSP mode
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)
        time.sleep(0.5)

        # Poll for position reached in CSP mode by writing target position incrementally
        timeout = time.time() + TIMEOUT_SEC
        steps = 10
        step_size = target_position_tcks // steps
        for step in range(steps + 1):
            current_target = step * step_size
            mmw.write_object(device_ip, device_id, 0x607A, 0, current_target)
            
            step_timeout = time.time() + 5  # 5 seconds per step
            while True:
                actual_position = mmw.read_object(device_ip, device_id, 0x6064, 0)
                if abs(actual_position - current_target) < target_tolerance_tcks:
                    logger.info(f"CSP step {step}/{steps} completed at position {actual_position}")
                    break
                
                if time.time() > step_timeout or time.time() > timeout:
                    logger.warning(f"CSP step {step} timeout - target {current_target}, actual {actual_position}")
                    break
                
                time.sleep(0.01)
        
        logger.info(f"Cyclic Sync Position mode completed")

        time.sleep(0.5)

        # Collect and verify final position data
        position_demand, position_actual = collect_position_data(mmw, device_ip, device_id)
        
        # Calculate position error
        position_error = np.abs(position_demand - position_actual)
        max_position_error = np.max(position_error)
        mean_position_error = np.mean(position_error)

        logger.info(f"Position error - Max: {max_position_error}, Mean: {mean_position_error}")

        # Assert that position error is within tolerance
        max_allowed_error = target_tolerance_tcks
        assert max_position_error < max_allowed_error, \
            f"Position error {max_position_error} exceeds tolerance {max_allowed_error} for {device_name} at position {device_position}"

        logger.info(f"Test PASSED for {device_name} at position {device_position}")

