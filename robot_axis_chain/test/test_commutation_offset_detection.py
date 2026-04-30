__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""
Commutation Offset Detection Tests

This module contains tests for verifying the commutation offset detection procedure
on Synapticon drives. The tests interact with the device using various SDO (Service Data Object)
indexes and subindexes to read and write configuration and state information.

SDO Index Reference Table:
+----------+-----+-------------------+---------------------------------------------------------------+
| Index    | Sub | Access Type       | Description                                                   |
+==========+=====+===================+===============================================================+
| 0x2003   | 1   | read_object       | Reads the number of pole pairs configured on the device.      |
| 0x2004   | 4   | write_object      | Sets the brake mode (e.g., manual or automatic).              |
| 0x2009   | 1   | read_object       | Reads the commutation offset detection state.                 |
| 0x2009   | 3   | write_object      | Selects the commutation angle offset detection method.        |
| 0x2009   | 4   | write_object      | Sets the commutation offset Ki parameter.                     |
| 0x2009   | 5   | write_object      | Sets the commutation offset Kp parameter.                     |
| 0x2009   | 6   | write_object      | Sets the commutation offset Kd parameter.                     |
| 0x2012   | 9   | read_object       | Reads the encoder resolution index for the position controller.|
| 0x1023   | 2   | read_object       | Reads the OS command result or abort code.                    |
+----------+-----+-------------------+---------------------------------------------------------------+

These SDOs are used throughout the tests to configure the device, initiate commutation
offset detection, and verify the results and error handling.
"""

import time
import logging
import pytest
import numpy as np

logger = logging.getLogger(__name__)


OFFSET_VALID   = 2
COMMUTATION_OFFSET_MEASUREMENT = 5


def start_commutation_offset_detection(mmw, device_ip, device_id):
    """Send command to start procedure.
    byte 0 is set to 5. I guess byte 0 shows what is the OsCmd
    """
    b0 = COMMUTATION_OFFSET_MEASUREMENT
    command = f"{b0}, 0, 0, 0, 0, 0, 0, 0"
    # Send the command and get the response
    response = mmw.run_os_command(device_ip, device_id, command)
    # Check if the key exists in the response
    if "commutationAngleOffset" in response:
        return response.get('commutationAngleOffset')
    else:
        pytest.fail(f"failed for device {device_id}. Response: {response}")

class TestCommutationOffsetDetection:
    """Verifies the offset detection procedure.
    """

    def test_commutation_offset_detection(self, mmw, device):

        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info(f"Running Commutation offset test on {device_name} at position {device_position}...")

        # Get the position controller encoder resolution
        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)

        # Check if the encoder is enabled
        if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
            pytest.fail("Position controller encoder is not enabled")

        electrical_angle_resolution = 4096

        # Get number of pole pairs
        pole_pairs = mmw.read_object(device_ip, device_id, 0x2003, 1)

        # Get commutation offset detection state
        state = mmw.read_object(device_ip, device_id, 0x2009, 1)

        # Check that the state is not In progress
        assert state == OFFSET_VALID, \
            f"Commutation offset state is {state}. That's not a valid initial state for {device_name} at position {device_position}."

        has_brake = mmw.has_brake(device_ip, device_id)

        for offset_detection_method in range(0, 3):

            offset_detection_error_degrees = []
            offset_error_degrees           = []
            measured_offset_degree         = []

            # Configure commutation offset Ki and Kp to 1 and Kd to zero
            mmw.write_object(device_ip, device_id, 0x2009, 4, 1)
            mmw.write_object(device_ip, device_id, 0x2009, 5, 1)
            mmw.write_object(device_ip, device_id, 0x2009, 6, 0)

            # Set commutation angle offset detection method
            mmw.write_object(device_ip, device_id, 0x2009, 3, offset_detection_method)

            # Set diagnostics mode
            mmw.set_mode_of_operation(device_ip, device_id, mmw.DIAGNOSTICS_MODE)

            # Brake handling: Method 2 (HFI) requires the rotor to be mechanically
            # constrained. Engage the brake for method 2, release it for methods 0/1.
            if has_brake:
                if offset_detection_method == 2:
                    # Engage brake — HFI needs rotor locked for accurate measurements
                    mmw.write_object(device_ip, device_id, 0x2004, 4, 2)
                else:
                    # Release brake — methods 0/1 require rotor movement
                    mmw.write_object(device_ip, device_id, 0x2004, 4, 0)

            # Reload the drive configuration after setting the new parameters
            mmw.reload_drive_configuration(device_ip, device_id)

            # Enable the operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            for _ in range(pole_pairs):

                # Start offset commutation detection
                angle_offset = start_commutation_offset_detection(mmw, device_ip, device_id)

                measured_offset_degree.append(angle_offset * 360 / electrical_angle_resolution)

                # Read the device's error report to check if the overspeed protection limit has been triggered
                error_report = mmw.error_report(device_ip, device_id)

                # Check for error
                if mmw.has_fault(device_ip, device_id):
                    pytest.fail(f"Error {error_report} was raised after the commutation offset procedure.")

                # Check for warning
                if mmw.has_warning(device_ip, device_id):
                    logger.warning("A warning is active: %s.", error_report)

            # Disable the device before switching to the next method
            mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)

            for _, degree in enumerate(measured_offset_degree):
                offset_error_degrees = degree - np.mean(measured_offset_degree)
                offset_detection_error_degrees.append(offset_error_degrees)

            max_abs_error = max(abs(e) for e in offset_detection_error_degrees)

            if offset_detection_method == 2 and not has_brake:
                # Method 2 (HFI) without brake: rotor is unconstrained, so measurements
                # are unreliable. Log results for informational purposes only — do not assert.
                logger.info(
                    f"Method 2 (HFI) on device WITHOUT brake — results logged only (no assertion). "
                    f"Max spread: {max_abs_error:.2f} degrees, "
                    f"Measurements: {measured_offset_degree} "
                    f"for {device_name} at position {device_position}."
                )
            else:
                assert max_abs_error < 7, f'method {offset_detection_method} offset detection error is {max_abs_error} \
                        degrees (Maximum acceptable value is 7 for {device_name} at position {device_position}.'

            logging.info(f"Passed COMMUTATION ANGLE OFFSET DETECTION - Method: {offset_detection_method}")

    def test_commutation_offset_detection_abort(self, mmw, device):
        """
        Start offset commutation procedure and abort it before it's finished.

        Start commutation angle offset, abort it after 0.1 seconds and check if
        OS command returns any error. If no error is generated, the test passes.
            """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info(f"Running Commutation offset detection abort test on {device_name} at position {device_position}...")

        # Get the position controller encoder resolution
        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)

        # Check if the encoder is enabled
        if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
            pytest.fail("Position controller encoder is not enabled")

        # Get commutation offset detection state
        state = mmw.read_object(device_ip, device_id, 0x2009, 1)

        # Check that the state is not In progress
        assert state == OFFSET_VALID, \
            f"Commutation offset state is {state}. That's not a valid initial state for {device_name} at position {device_position}."

        for offset_detection_method in range(0, 3):

            # Configure commutatoin offset Ki and Kp to 1 and Kd to zero
            mmw.write_object(device_ip, device_id, 0x2009, 4,0)
            mmw.write_object(device_ip, device_id, 0x2009, 5,0)
            mmw.write_object(device_ip, device_id, 0x2009, 6,0)

            # set commutation angle offset to its original value because
            mmw.write_object(device_ip, device_id, 0x2009, 3, offset_detection_method)

            # Set diagnostics
            mmw.set_mode_of_operation(device_ip, device_id, mmw.DIAGNOSTICS_MODE)

            # Reload the drive configuration after setting the new I2T parameters
            mmw.reload_drive_configuration(device_ip, device_id)

            # Check if brakes are available on the device,
            if mmw.has_brake(device_ip, device_id):
                mmw.write_object(device_ip, device_id, 0x2004, 4, 2)

            # Start offset commutation detection with write_objcet as with motion master api you have to wait for command to complete
            mmw.run_os_command(device_ip, device_id, "5, 0, 0, 0, 0, 0, 0, 0", False)
            # enable the operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            time.sleep(5)

            # Abort the procedure
            mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)

            while True:

                response = mmw.read_object(device_ip, device_id, 0x1023, 2)

                # it checks whether the os command is unsuccessfull
                if response == 1:
                    pytest.fail(f"OS command was successfull for method {offset_detection_method}")

                # It check whether the os command return abort code 3 or not, which states that procedure was aborted
                elif response == 3:
                    break

            logging.info(f"Passed Commutation offset detection abort test - Method: {offset_detection_method}")
