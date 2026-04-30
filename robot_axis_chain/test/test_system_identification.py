__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2022, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""
Test system identification
"""

import logging
import pytest

    # Object Access Table (read_object / write_object)
    # No objects accessed using read_object or write_object in this file.
logger = logging.getLogger(__name__)

def set_system_identification_parameter(mmw, device_ip, device_id, index, value, parameter):
    """
    Generic function to set various parameters for the System Identification profiler.
    This function is responsible for ensuring the parameter value is valid,
    converting it to the appropriate byte format, and sending it to the device.
    """

    # Ensure the value is within the acceptable range for a 32-bit unsigned integer (0 to 0xFFFFFFFF)
    if not (0 <= value <= 0xFFFFFFFF):
        raise ValueError(f"Value {value} is out of range for a 32-bit unsigned integer")

    # The value is split from least significant byte (b5) to the most significant byte (b2)
    b5 =  value & 0x000000FF
    b4 = (value & 0x0000FF00) >> 8
    b3 = (value & 0x00FF0000) >> 16
    b2 = (value & 0xFF000000) >> 24

    # Construct the command to set the parameter (as a string of comma-separated values)
    command = f"15, {index}, {b2}, {b3}, {b4}, {b5}, 0, 0"

    # Send the command to the device and capture the response
    response = mmw.run_os_command(device_ip, device_id, command)

    # Check if the response indicates that the system identification process completed successfully
    if "systemIdentificationCompleted" in response:
        logger.info(f"{parameter} with index {index} set to {value} successfully.")
    else:
        pytest.fail(f"Failed to set {parameter} with index {index} for device {device_id}. Response: {response}")

class TestSystemIdentification:
    """
    Test class for running system identification on multiple devices.
    This class is responsible for configuring devices, setting parameters, and enabling motor operation.
    """

    def test_system_identification(self, device, mmw):
        """
        This test function configures the system identification signal, enables the drive
        in System Identification operation mode, and runs the procedure on all devices in the list.
        """

        # Loop through each device in the provided device list
        # Extract device information (name, position, IP, ID) from the device dictionary
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        # Log that the test is being run on the current device
        logger.info(f"Running system identification test on {device_name} at position {device_position}...")

        # Set the device's operating mode to open-loop-field mode
        mmw.set_mode_of_operation(device_ip, device_id, mmw.SYSTEM_IDENTIFICATION_MODE)

        # List of parameters and their corresponding indices to be set on the device
        parameters = [
            ("Start frequency mHz",    500,   0),
            ("Target frequency mHz",   10000, 1),
            ("Target torque permils",  50,    2),
            ("Transition time ms",     3000,  3),
        ]

        # Iterate over each parameter and call the function to set it on the device
        for parameter, value, index in parameters:
            set_system_identification_parameter(mmw, device_ip, device_id, index, value, parameter)

        # First, set the device to operational mode
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

        # Optionally, disable the switch after enabling the operation to configure further states
        mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)
