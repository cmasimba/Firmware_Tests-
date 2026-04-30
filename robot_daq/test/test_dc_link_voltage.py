# Motion Master Voltage Test Script

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2020, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

"""
Tests for Voltage Accuracy on Drives
This script tests the voltage accuracy on Synapticon drives by comparing the applied voltage to the voltage measured by the drive.
The test checks that the DC link voltage reported by the drive is within an acceptable error range from the applied voltage.
The test procedure involves setting the power supply (PSU) to 48V and reading the DC link voltage from the drive’s object dictionary.
The error between the applied voltage and the measured voltage is calculated as a percentage, and the test passes if this error is
"""

import logging

# Logger for the current module
logger = logging.getLogger(__name__)

# Maximum allowable error in percentage between the voltage read on the drive and the voltage supplied by the PSU
MAX_ERROR_ALLOWED = 5

class TestVoltage:
    """A class to test voltage accuracy between the applied and detected DC link voltage on the drive."""

    def test_voltage(self,mmw, device):
        """
        Test Plan:
        - The applied voltage is 48V.
        - The DC link voltage is read from the object dictionary of the device.
        - The percentage error between the applied voltage and the detected voltage is calculated.
        - If the error exceeds a threshold, the test fails. Otherwise, it passes.
        """

        device_id   = device['id']
        device_name = device['name']
        device_ip   = device['ip']
        device_position = device['position']

        # Log the current test context
        logger.info("Running voltage test on {} at position {}".format(device_name, device_position))

        # Read the voltage detected by the drive (Convert mV to volts)
        voltage_read_from_drive = mmw.read_object(device_ip, device_id, 0x6079, 0) / 1000

        # Define the applied voltage (PSU set voltage in volts)
        voltage_supplied_by_psu = 48

        # Calculate the absolute error between the applied and detected voltages in percentage
        calculated_error = (abs(voltage_supplied_by_psu - voltage_read_from_drive)) / voltage_read_from_drive * 100

        # Check if the calculated error is within the acceptable threshold
        assert calculated_error <= MAX_ERROR_ALLOWED, \
            "Test failed: The applied DC link voltage is {} V, but the measured voltage from the drive is {} V. " \
            "The error ({}%) exceeds the maximum threshold ({}%) for device {} at position {}.".format(
                voltage_supplied_by_psu, voltage_read_from_drive, calculated_error, MAX_ERROR_ALLOWED, device_name, device_position)
