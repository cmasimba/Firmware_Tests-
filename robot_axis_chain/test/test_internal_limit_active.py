"""
Internal limit active bit tests
"""

__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2021, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

import time
import logging
import pytest

"""
Internal limit active bit tests

This module contains tests for evaluating the internal limit active bit
on Synapticon drives. The tests interact with the device using various SDO (Service Data Object)
indexes and subindexes to read and write configuration and state information.

The main test enables the drive in different modes at multiple velocity factors,
checks for the activation of the internal limit, and verifies the correct error/warning
reporting behavior.

Object Dictionary Access Table

+----------+-----+--------------+---------------------------------------------+
| Index    | Sub | Access       | Purpose                                     |
+==========+=====+==============+=============================================+
| 0x6081   | 0   | write_object | Profile velocity (PROFILE_POSITION_MODE)     |
| 0x6080   | 0   | write_object | Max. motor speed (CYCLIC_SYNC_VELOCITY_MODE)|
| 0x60FF   | 0   | write_object | Target velocity (CYCLIC_SYNC_VELOCITY_MODE) |
| 0x2012   | 9   | read_object  | Position controller encoder index            |
| <dynamic>| 3   | read_object  | Encoder resolution (object index is dynamic) |
| 0x6064   | 0   | read_object  | Actual position                              |
| 0x607A   | 0   | write_object | Target position (CYCLIC_SYNC_POSITION_MODE)  |
| 0x6080   | 0   | read_object  | Max. motor speed                             |
+----------+-----+--------------+---------------------------------------------+
"""
logger = logging.getLogger(__name__)

ERROR_CODE_CONTROL = 0x5200

# Timeout in seconds for waiting
TEST_TIME_OUT_SEC = 10

class TestInternalLimitActive:
    """Test Internal limit active behavior.
    """
    def set_motor_parameters(self,mmw, mode, device_ip, device_id, velocity_factor, max_motor_speed, gear_ratio_factor):
        """
        Set motor parameters based on the mode. Handles different motor control modes like
        PROFILE_POSITION_MODE, CYCLIC_SYNC_VELOCITY_MODE, CYCLIC_SYNC_POSITION_MODE,
        and CYCLIC_SYNC_TORQUE_MODE.
        """

        if mode == mmw.PROFILE_POSITION_MODE:
            # Set the Profile velocity to 2x or 0.5x Max. motor speed
            profile_velocity = int(velocity_factor * max_motor_speed / gear_ratio_factor)
            mmw.write_object(device_ip, device_id, 0x6081, 0, profile_velocity)

        elif mode == mmw.CYCLIC_SYNC_VELOCITY_MODE:
            # Set the Max. motor speed to 10% of default value
            max_motor_speed = int(0.1 * max_motor_speed)
            mmw.write_object(device_ip, device_id, 0x6080, 0, max_motor_speed)

            # Set target velocity to 2x or 0.5x Max. motor speed
            target_velocity = int(velocity_factor * max_motor_speed / gear_ratio_factor)
            mmw.write_object(device_ip, device_id, 0x60FF, 0, target_velocity)

        elif mode == mmw.CYCLIC_SYNC_POSITION_MODE:
            # Set the Profile velocity to 2x or 0.5x Max. motor speed
            profile_velocity = int(velocity_factor * max_motor_speed / gear_ratio_factor)
            mmw.write_object(device_ip, device_id, 0x6081, 0, profile_velocity)

            # Get the position controller encoder resolution
            position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)

            # Check if the encoder is enabled
            if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
                pytest.fail("Position controller encoder is not enabled")

            position_encoder_object = mmw.get_encoder_config_object(position_encoder_index)

            # Get the encoder resolution
            resolution = mmw.read_object(device_ip, device_id, position_encoder_object, 3)

            # read the Target position = (actual position + 2x resolution)
            actual_position = mmw.read_object(device_ip, device_id, 0x6064, 0)

            # Direction = 1 for positive, -1 for negative direction
            direction = 1 if actual_position > 0 else -1
            # Use a large multiplier (100x resolution) to keep motor moving long enough to detect internal limit
            target_position = actual_position + direction * round(100 * velocity_factor * resolution / gear_ratio_factor)
            if velocity_factor == 2:
                mmw.write_object(device_ip, device_id, 0x607A, 0, target_position)  # Set Target Position
            else:
                mmw.write_object(device_ip, device_id, 0x607A, 0, actual_position)  # Set Target Position

    @pytest.mark.parametrize("velocity_factor", [0.5, 2])
    def test_internal_limit_active(self, mmw, device, velocity_factor):
        """
        Test enables drive in differen modes to 2x
        max. motor speed in first and 0.5x in second test. When it gets limited,
        internal limit active warning should be set.
        Otherwise, internal limit active warning should be cleared.
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info(f"Running Internal limit active test on {device_name} at position {device_position}...")

        original_max_motor_speed = mmw.read_object(device_ip, device_id, 0x6080, 0)

        modes = [mmw.PROFILE_POSITION_MODE, mmw.CYCLIC_SYNC_VELOCITY_MODE, mmw.CYCLIC_SYNC_POSITION_MODE]

        for mode in modes:

            # Set operating mode to PROFILE_POSITION_MODE
            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # Reload the drive configuration after setting the parameters
            mmw.reload_drive_configuration(device_ip, device_id)

            # Read gear ratio
            gear_ratio_factor = mmw.get_gear_ratio(device_ip, device_id)

            #Read Max motor Speed
            max_motor_speed  = mmw.read_object(device_ip, device_id, 0x6080, 0)

            # set motor parameter
            self.set_motor_parameters(mmw, mode, device_ip, device_id, velocity_factor, max_motor_speed, gear_ratio_factor)

            # Enable the operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Check for errors/warnings
            limit_condition_met = False
            timeout = time.time() + TEST_TIME_OUT_SEC

            # Start a while loop that runs until the timeout is reached
            while time.time() < timeout:
                # Retrieve the current error report from the device
                error_report = mmw.error_report(device_ip, device_id)
                internal_limit_active = mmw.has_internal_limit_active(device_ip, device_id)
                
                # Debug logging to help investigate behavior in different modes
                logger.debug(f"Mode {mode}: internal_limit_active={internal_limit_active}, error_report='{error_report}', velocity_factor={velocity_factor}")
                
                # Check if the internal limit is active and if the error report matches the expected 'MxMSLmt'
                if internal_limit_active == 1 and error_report == 'MxMSLmt' and velocity_factor == 2:
                    logger.info(f"Internal limit reached with 'MxMSLmt' error for {device_name} at position {device_position}.")
                    limit_condition_met = True
                    break

                # Check if the internal limit is not active and the error report does not match 'MxMSLmt'
                elif not internal_limit_active == 1 and error_report != 'MxMSLmt' and velocity_factor == 0.5:
                    logger.info(f"Internal limit doesnt reached with 'MxMSLmt' error for {device_name} at position {device_position}.")
                    limit_condition_met = True
                    break

            if not limit_condition_met:
                pytest.fail(f"Timeout exceeded without reaching expected internal limit at in {mode} for{device_name} at position {device_position}.")

            # Reset Fault
            if mmw.has_fault(device_ip, device_id):
                mmw.reset_fault(device_ip, device_id)

            # Disable the operation
            mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)

            # Restore original max motor speed to make tests independent
            mmw.write_object(device_ip, device_id, 0x6080, 0, original_max_motor_speed)
            mmw.reload_drive_configuration(device_ip, device_id)
