__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2023, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

import time
import logging
import pytest
"""
Supervision Feature Tests

This module contains tests for evaluating the supervision features of Synapticon drives,
specifically focusing on the "Following Error" and "Target Reached" conditions for the motor.
The tests interact with the device using various SDO (Service Data Object) indexes and subindexes
to read and write configuration and state information.

The main tests verify the correct detection and handling of following errors in both position and
velocity control modes. The tests ensure that the system responds according to the configured
option codes, either by reporting the error or transitioning the device to a fault state.

Object Dictionary Access Table

+----------+-----+--------------+-----------------------------------------------+
| Index    | Sub | Access       | Purpose                                       |
+==========+=====+==============+===============================================+
| 0x2012   | 9   | read_object  | Encoder resolution index                      |
| 0x2012   | 1   | write_object | Position controller Kp                        |
| 0x2012   | 2   | write_object | Position controller Ki                        |
| 0x2012   | 3   | write_object | Position controller Kd                        |
| 0x6064   | 0   | read_object  | Actual position                               |
| 0x607A   | 0   | write_object | Target position                               |
| 0x6065   | 0   | write_object | Following error window size (position)        |
| 0x6066   | 0   | write_object | Following error timeout (position)            |
| 0x2017   | 1   | write_object | Following error option code (position)        |
| 0x6041   | 0   | read_object  | Statusword                                    |
| 0x2011   | 1   | write_object | Velocity controller Kp                        |
| 0x2011   | 2   | write_object | Velocity controller Ki                        |
| 0x2011   | 3   | write_object | Velocity controller Kd                        |
| 0x6080   | 0   | read_object  | Max motor speed                               |
| 0x2018   | 1   | write_object | Following error window size (velocity)        |
| 0x2018   | 2   | write_object | Following error timeout (velocity)            |
| 0x60FF   | 0   | write_object | Target velocity                               |
| 0x2017   | 2   | write_object | Following error option code (velocity)        |
+----------+-----+--------------+-----------------------------------------------+
"""

# Create a logger instance to track test progress and errors
logger = logging.getLogger(__name__)

# Constants for following error detection and timing
FOLLOWING_ERROR_BIT_MASK    = 0x2000  # Mask to isolate bit 13 in the statusword
FOLLOWING_ERROR_WINDOW      = 0.1     # 10% window size for detecting following error
FOLLOWING_ERROR_TIME_OUT_MS = 100     # Timeout for following error detection (100 ms)

class TestSupervisionFeature:
    """
    This test class checks the supervision features of the system, focusing on the monitoring of following errors and target reach conditions.
    It runs tests for both position and velocity controllers using different operation modes and error handling options.
    """

    @pytest.mark.parametrize("following_err_opt_code", [0, 1, 2])
    def test_position_following_error_monitor(self, mmw, device, following_err_opt_code):
        """
        This test checks the behavior of the position controller in the presence of a following error.
        It ensures that the system behaves according to the option code configured (0, 1, or 2).

        Steps:
        1. Set up the device in Cyclic Synchronous Position (CSP) mode.
        2. Generate a following error by manipulating the position controller.
        3. Check if the following error bit (bit 13) is set in the statusword.
        4. Verify the behavior based on the following error option code:
           - Option code 0: Drive should report a following error without transitioning to fault.
           - Option code 1 or 2: Drive should transition to a fault state.
        """

        # Loop through each device in the provided device list for testing
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(f"Running Supervision test on {device_name} at position {device_position}...")

        # Read the encoder resolution index for the position controller
        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)

        # Ensure the encoder is enabled; if not, fail the test
        if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
            pytest.fail("Position controller encoder is not enabled")

        # Retrieve the encoder configuration and resolution
        position_encoder_object = mmw.get_encoder_config_object(position_encoder_index)
        resolution = mmw.read_object(device_ip, device_id, position_encoder_object, 3)

        # Set PID gains of the position controller to zero (disabling feedback control)
        mmw.write_object(device_ip, device_id, 0x2012, 1, 0)   # Kp
        mmw.write_object(device_ip, device_id, 0x2012, 2, 0)   # Ki
        mmw.write_object(device_ip, device_id, 0x2012, 3, 0)   # Kd

        # Set the target position to double the current position value to generate a following error
        actual_position = mmw.read_object(device_ip, device_id, 0x6064, 0)
        mmw.write_object(device_ip, device_id, 0x607A, 0, 2 * actual_position)

        # Set the following error window size as 10% of the encoder resolution
        following_error_window_size = int(FOLLOWING_ERROR_WINDOW * resolution)
        mmw.write_object(device_ip, device_id, 0x6065, 0, following_error_window_size)

        # Set the following error time to 100 ms
        mmw.write_object(device_ip, device_id, 0x6066, 0, FOLLOWING_ERROR_TIME_OUT_MS)

        # Set the device mode of operation to Cyclic Sync Position Mode
        mmw.set_mode_of_operation(device_ip, device_id, mmw.CYCLIC_SYNC_POSITION_MODE)

        # Enable the device for operation
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

        # Set the following error option code (0, 1, or 2)
        mmw.write_object(device_ip, device_id, 0x2017, 1, following_err_opt_code)

        # Wait for the following error bit to be set (within the timeout period)
        timeout = time.time() + 0.1 + FOLLOWING_ERROR_TIME_OUT_MS / 1000
        while time.time() < timeout:
            statusword = mmw.read_object(device_ip, device_id, 0x6041, 0)

        # Extract the following error bit (bit 13) from the statusword
        following_error_bit = (statusword & FOLLOWING_ERROR_BIT_MASK) >> 13

        # Assert that the following error bit is set
        assert following_error_bit == 1, f"Following error bit was {following_error_bit} instead of 1, when following error event happened for {device_name} at position {device_position}."

        # Check fault error report based on the option code
        fault_error_report = mmw.error_report(device_ip, device_id)
        if following_err_opt_code == 0:
            # For option code 0, the system should not enter fault state
            assert fault_error_report != 'FollwErr', f"Error raised ({fault_error_report}) while Option code is set to 0 for {device_name} at position {device_position}."
        else:
            # For option codes 1 or 2, the system should enter fault state
            assert fault_error_report == 'FollwErr', f"Expected 'FollwErr' in error report, but got {fault_error_report} for {device_name} at position {device_position}"

        # Reset the fault state if any fault is present
        if mmw.has_fault(device_ip, device_id):
            mmw.write_object(device_ip, device_id, 0x2017, 1, 0)  # Reset fault code
            mmw.reset_fault(device_ip, device_id)

    @pytest.mark.parametrize("following_err_opt_code", [0, 1, 2])
    def test_velocity_following_error_monitor(self, mmw, device, following_err_opt_code):
        """
        This test checks the behavior of the velocity controller in the presence of a following error.
        It ensures that the system behaves according to the option code configured (0, 1, or 2).

        Steps:
        1. Set up the device in Cyclic Synchronous Velocity (CSV) mode.
        2. Generate a following error by manipulating the velocity controller.
        3. Check if the following error bit (bit 13) is set in the statusword.
        4. Verify the behavior based on the following error option code:
           - Option code 0: Drive should report a following error without transitioning to fault.
           - Option code 1 or 2: Drive should transition to a fault state.
        """

        # Loop through each device in the provided device list for testing
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(f"Running Supervision test on {device_name} at position {device_position}...")

        # Get the gear ratio and max motor speed
        gear_ratio_factor = mmw.get_gear_ratio(device_ip, device_id)
        max_motor_speed = mmw.read_object(device_ip, device_id, 0x6080 ,0)

        # Set PID gains of the velocity controller to zero (disabling feedback control)
        mmw.write_object(device_ip, device_id, 0x2011, 1, 0)   # Kp
        mmw.write_object(device_ip, device_id, 0x2011, 2, 0)   # Ki
        mmw.write_object(device_ip, device_id, 0x2011, 3, 0)   # Kd

        # Configure the following error monitor and option code (set window size to 10% of max motor speed)
        max_motor_speed_user_unit = int(max_motor_speed / gear_ratio_factor)
        following_error_window_size = int(FOLLOWING_ERROR_WINDOW * max_motor_speed_user_unit)

        # Set the following error window and timeout
        mmw.write_object(device_ip, device_id, 0x2018, 1, following_error_window_size)
        mmw.write_object(device_ip, device_id, 0x2018, 2, FOLLOWING_ERROR_TIME_OUT_MS)

        # Set the target velocity
        target_velocity = int(0.2 * max_motor_speed_user_unit)
        mmw.write_object(device_ip, device_id, 0x60FF, 0, target_velocity)

        # Set the mode of operation for the device
        mmw.set_mode_of_operation(device_ip, device_id, mmw.CYCLIC_SYNC_VELOCITY_MODE)

        # Enable the device for operation
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

        # Set the following error option code (0, 1, or 2)
        mmw.write_object(device_ip, device_id, 0x2017, 2, following_err_opt_code)

        # Wait for the following error bit to be set (within the timeout period)
        timeout = time.time() + 0.1 + FOLLOWING_ERROR_TIME_OUT_MS / 1000
        while time.time() < timeout:
            statusword = mmw.read_object(device_ip, device_id, 0x6041, 0)
            following_error_bit = (statusword & FOLLOWING_ERROR_BIT_MASK) >> 13
            if following_error_bit == 1:
                break
            time.sleep(0.01)

        # Extract the following error bit (bit 13) from the statusword
        following_error_bit = (statusword & FOLLOWING_ERROR_BIT_MASK) >> 13

        # Assert that the following error bit is set
        assert following_error_bit == 1, f"Following error bit was {following_error_bit} instead of 1, when following error event happened for {device_name} at position {device_position}."

        # Check fault error report based on the option code
        fault_error_report = mmw.error_report(device_ip, device_id)
        if following_err_opt_code == 0:
            # For option code 0, the system should not enter fault state
            assert fault_error_report != 'FollwErr', f"Error raised ({fault_error_report}) while Option code is set to 0 for {device_name} at position {device_position}."
        else:
            # For option codes 1 or 2, the system should enter fault state
            mmw.reset_fault(device_ip, device_id)
            assert fault_error_report == 'FollwErr', f"Expected 'FollwErr' in error report, but got {fault_error_report} for {device_name} at position {device_position}"

        # Reset the fault state if any fault is present
        if mmw.has_fault(device_ip, device_id):
            mmw.write_object(device_ip, device_id, 0x2017, 2, 0)  # Reset fault code
            mmw.reset_fault(device_ip, device_id)
