__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""
Test Current Protection Unit

This script is designed to test the current protection functionality of motor devices, specifically
the Overcurrent Protection Fault. The test sets user-defined overcurrent setpoint values and verifies
that the protection mechanism triggers the correct fault condition.

Object Dictionary Access Table
+------------+------+-------------------------------+-------------------------------+
| Index      | Sub  | Access Type                   | Purpose                       |
+============+======+===============================+===============================+
| 0x2006     | 3    | read_object, write_object     | Overcurrent setpoint          |
+------------+------+-------------------------------+-------------------------------+
"""

import logging
import time
import random
import pytest

# Set up the logger for this module
logger = logging.getLogger(__name__)

# Constants for Overcurrent Disable State
OVER_CURRENT_DISABLE_STATE  = 2147483647

class TestCurrentProtectionFaults:
    """
    This class contains tests for Current Protection Faults, specifically:
    - Overcurrent Protection Fault

    The overcurrent fault test checks the protection mechanism by setting
    a user-defined overcurrent setpoint value and ensuring that the fault
    condition triggers correctly.
    """

    @pytest.mark.parametrize("overcurrent_setpoint_value", (OVER_CURRENT_DISABLE_STATE, int(random.uniform(1, 10))))
    def test_overcurrent_fault(self, mmw, device, overcurrent_setpoint_value):
        """
        Test for Overcurrent Protection Fault:
        This test checks the DC link current and sets user-defined parameters
        to generate an Overcurrent Protection fault.
        """
        # Extract device details
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        # Log the start of the test
        logger.info(f"Running Overcurrent Protection test on {device_name} at position {device_position}...")

        # Retrieve the Overcurrent Protection setpoint value from the device
        overcurrent_setpoint = mmw.read_object(device_ip, device_id, 0x2006, 3)

        # Set the current to generate an overcurrent fault
        # If DC_LINK_CURRENT > PROTECTION_OVERCURRENT_SETPOINT
        mmw.write_object(device_ip, device_id, 0x2006, 3, overcurrent_setpoint_value)

        # Reload the drive configuration after setting the parameters
        mmw.reload_drive_configuration(device_ip, device_id)

        # Check for the fault condition with a timeout of 1 second
        timeout = time.time() + 4
        while True:
            if mmw.has_fault(device_ip, device_id) and (
                mmw.error_report(device_ip, device_id) == 'PuOcA   ' or
                mmw.error_report(device_ip, device_id) == 'PuOcB   ' or
                mmw.error_report(device_ip, device_id) == 'PuOcC   '
                ):
                logger.info(f"Overcurrent Protection test passed on {device_name} at position {device_position}.")
                break

            # If a PROTECTION_OVERCURRENT_SETPOINT is disabled
            elif not mmw.has_fault(device_ip, device_id) and (
                mmw.error_report(device_ip, device_id) != 'PuOcA   ' or
                mmw.error_report(device_ip, device_id) != 'PuOcB   ' or
                mmw.error_report(device_ip, device_id) != 'PuOcC   ' ) and overcurrent_setpoint_value == OVER_CURRENT_DISABLE_STATE:
                logger.info(f"Overcurrent Protection test passed on {device_name} at position {device_position}.")
                break

            # If timeout is reached, stop the test
            elif time.time() > timeout:
                pytest.fail(f"Overcurrent fault did not trigger within {timeout - time.time():.2f} seconds on {device_name}. Test failed.")

            # Sleep for a short duration before re-checking
            time.sleep(0.010)

        # Reset the Overcurrent setpoint to its original value
        mmw.write_object(device_ip, device_id, 0x2006, 3, overcurrent_setpoint)

        # Reload the drive configuration after setting the parameters
        mmw.reload_drive_configuration(device_ip, device_id)
