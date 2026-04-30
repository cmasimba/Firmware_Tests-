__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import logging
import time
import random
import pytest

"""
Voltage Protection Unit Tests

This module contains tests for evaluating the Overvoltage and Undervoltage Protection
features on Synapticon drives. The tests interact with the device using various SDO
(Service Data Object) indexes and subindexes to read and write configuration and state
information.

The main tests set user-defined overvoltage and undervoltage setpoints, trigger the
corresponding protection faults, and verify the correct fault response from the device.
The tests also ensure that the setpoints can be restored to their original values after
fault injection.

Object Dictionary Access Table

+----------+-----+----------------+---------------------------------------------+
| Index    | Sub | Access         | Purpose                                     |
+==========+=====+================+=============================================+
| 0x2006   | 2   | read, write    | Overvoltage Protection Setpoint             |
| 0x6079   | 0   | read           | DC Link Voltage                             |
| 0x2006   | 1   | read, write    | Undervoltage Protection Setpoint            |
+----------+-----+----------------+---------------------------------------------+
"""

# Set up the logger for this module
logger = logging.getLogger(__name__)

OVER_VOLTAGE_DISABLE_STATE  = 2147483647
UNDER_VOLTAGE_DISABLE_STATE = 0

class TestVoltageProtectionFaults:
    """
    This class contains tests for Protection Faults, including:
    - Overvoltage Protection Fault
    - Undervoltage Protection Fault
    """

    @pytest.mark.parametrize("overvoltage_setpoint_value", (OVER_VOLTAGE_DISABLE_STATE, int(random.uniform(0, 50))))
    def test_overvoltage_fault(self, mmw, device, overvoltage_setpoint_value):
        """
        Test for Overvoltage Protection Fault:
        This test checks the DC link voltage and sets user-defined parameters
        to generate an Overvoltage Protection fault.
        """
        # Extract device details
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']

        # Log the start of the test
        logger.info(f"Running Overvoltage Protection test on {device_name} at position {device_position}...")

        # Retrieve the Overvoltage Protection setpoint value from the device
        overvoltage_setpoint = mmw.read_object(device_ip, device_id, 0x2006, 2)

        # Read the DC link voltage (in mV) and convert to volts
        dc_link_voltage = mmw.read_object(device_ip, device_id, 0x6079, 0)
        dc_link_voltage = int(dc_link_voltage / 1000)

        # Set the voltage to generate an overvoltage fault
        # If DC_LINK_VOLTAGE > PROTECTION_OVERVOLTAGE_SETPOINT, fault type "PuOv" is generated
        if overvoltage_setpoint_value == OVER_VOLTAGE_DISABLE_STATE:
            mmw.write_object(device_ip, device_id, 0x2006, 2, OVER_VOLTAGE_DISABLE_STATE)
        else:
            mmw.write_object(device_ip, device_id, 0x2006, 2, dc_link_voltage - overvoltage_setpoint_value)


        # Reload the drive configuration after setting the new I2T parameters
        mmw.reload_drive_configuration(device_ip, device_id)

        # Check for the fault condition with a timeout of 1 second
        timeout = time.time() + 1
        while True:
            # If the expected fault is triggered, pass the test
            if mmw.has_fault(device_ip, device_id) and mmw.error_report(device_ip, device_id) == 'PuOv    ':
                logger.info(f"Overvoltage Protection test passed on {device_name} at position {device_position}.")
                break
            # If a different fault is raised, log an error
            elif mmw.has_fault(device_ip, device_id) and mmw.error_report(device_ip, device_id) != 'PuOv    ':
                logger.error(f"Unexpected fault: {mmw.error_report(device_ip, device_id)}. Test failed on {device_name} at position {device_position}.")
                assert 0, "Unexpected fault occurred."
            # If a OVER_VOLTAGE_DISABLE_STATE is disabled
            elif mmw.error_report(device_ip, device_id) != 'PuOv    ' and overvoltage_setpoint_value == OVER_VOLTAGE_DISABLE_STATE:
                logger.info(f"Over voltage Protection test passed on {device_name} at position {device_position}.")
                break
            # If timeout is reached, stop the test
            elif time.time() > timeout:
                logger.error(f"Overvoltage fault did not trigger within {timeout - time.time():.2f} seconds on {device_name}. Test failed.")
                break
            # Sleep for a short duration before re-checking
            time.sleep(0.010)

        # Reset the Overvoltage setpoint to its original value
        mmw.write_object(device_ip, device_id, 0x2006, 2, overvoltage_setpoint)
        
        # Reload the drive configuration after setting the new I2T parameters
        mmw.reload_drive_configuration(device_ip, device_id)

    @pytest.mark.parametrize("undervoltage_setpoint_value", (UNDER_VOLTAGE_DISABLE_STATE,  int(random.uniform(1, 50))))
    def test_undervoltage_fault(self, mmw, device, undervoltage_setpoint_value):
        """
        Test for Undervoltage Protection Fault:
        This test checks the DC link voltage and sets user-defined parameters
        to generate an Undervoltage Protection fault.
        """
        # Extract device details
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']

        # Log the start of the test
        logger.info(f"Running Undervoltage Protection test on {device_name} at position {device_position}...")

        # Retrieve the Undervoltage Protection setpoint value from the device
        undervoltage_setpoint = mmw.read_object(device_ip, device_id, 0x2006, 1)

        # Read the DC link voltage (in mV) and convert to volts
        dc_link_voltage = mmw.read_object(device_ip, device_id, 0x6079, 0)
        dc_link_voltage = int(dc_link_voltage / 1000)

        # Set the voltage to generate an undervoltage fault
        # If DC_LINK_VOLTAGE < PROTECTION_UNDERVOLTAGE_SETPOINT, fault type "PuOv" is generated
        if undervoltage_setpoint_value == UNDER_VOLTAGE_DISABLE_STATE:
            mmw.write_object(device_ip, device_id, 0x2006, 1, UNDER_VOLTAGE_DISABLE_STATE)
        else:
            mmw.write_object(device_ip, device_id, 0x2006, 1, dc_link_voltage + undervoltage_setpoint_value)

        # Reload the drive configuration after setting
        mmw.reload_drive_configuration(device_ip, device_id)

        # Check for the fault condition with a timeout of 1 second
        timeout = time.time() + 1
        while True:
            # If the expected fault is triggered, pass the test
            if mmw.has_fault(device_ip, device_id) and mmw.error_report(device_ip, device_id) == 'PuUv    ':
                logger.info(f"Undervoltage Protection test passed on {device_name} at position {device_position}.")
                break
            # If a different fault is raised, log an error
            elif mmw.has_fault(device_ip, device_id) and mmw.error_report(device_ip, device_id) != 'PuUv    ':
                assert 0,f"Unexpected fault: {mmw.error_report(device_ip, device_id)}. Test failed on {device_name} at position {device_position}."

            # If a UNDER_VOLTAGE_DISABLE_STATE is disabled
            elif mmw.error_report(device_ip, device_id) != 'PuUv    ' and undervoltage_setpoint_value == UNDER_VOLTAGE_DISABLE_STATE:
                logger.info(f"Undervoltage Protection test passed on {device_name} at position {device_position}.")
                break
            # If timeout is reached, stop the test
            elif time.time() > timeout:
                assert 0, f"Undervoltage fault did not trigger within {timeout - time.time():.2f} seconds on {device_name}. Test failed."
                break
            # Sleep for a short duration before re-checking
            time.sleep(0.010)

        # Reset the Undervoltage setpoint to its original value
        mmw.write_object(device_ip, device_id, 0x2006, 1, undervoltage_setpoint)

        # Reload the drive configuration after setting the parameters
        mmw.reload_drive_configuration(device_ip, device_id)