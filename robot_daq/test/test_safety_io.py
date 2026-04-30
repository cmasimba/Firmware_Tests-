__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2020, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""
Test Safety Functions of STO and SBC Modules

This script tests the safety functions of the Safe Torque Off (STO) and Safe Brake Control (SBC) modules in a hardware
setup using Labjack DAQ devices. The core function, `sto_sbc_expected_values`, calculates the expected status of the
STO and SBC based on input values for safety signals and internal fault conditions.

The test checks:
- Whether the system throws the expected error for each combination of inputs.
- Whether the safety status of the devices matches the expected behavior.
- The safety states of the devices are asserted and validated during the test.

+---------------------+----------------------------+--------------------------------------+
|   			        Saftey Pins Configuration                                         |
+---------------------+----------------------------+--------------------------------------+
|  Integro GPIO Port  |     LabJack Port           |               Notes                  |
+---------------------+----------------------------+--------------------------------------+
| STO1                | FIO 6                      | Connected to relay control, Work as  |
|                     |                            | an input to the Integro port STO 1   |
+---------------------+----------------------------+--------------------------------------+
| STO1                | FIO 5                      | Connected to relay control, Work as  |
|                     |                            | an input to the Integro port STO 1   |
+---------------------+----------------------------+--------------------------------------+
| SBC                 | FIO 4                      | Connected to relay control, Work as  |
|                     |                            | an input to the Integro port SBC     |
+---------------------+----------------------------+--------------------------------------+

"""

import logging
import pytest
import re
import time

logger = logging.getLogger(__name__)

# Safety pin connections (see link given above for connection diagram)
SAFETY_STO_INPUT_1 = "EIO5"
SAFETY_STO_INPUT_2 = "EIO4"
SAFETY_INT_FAULT   = "EIO6"

def sto_sbc_expected_values(internal_fault, sto_input_1, sto_input_2):
    if sto_input_1 == 0 and sto_input_2 == 0:
        if internal_fault == 1:
            expected_sto_status = 1
            expected_sbc_status = 1
            expected_error = 'SfeFault'
        else:
            expected_sto_status = 1
            expected_sbc_status = 1
            expected_error = 'NoFault '

    elif sto_input_1 == 1 and sto_input_2 == 1:
        expected_sto_status = 0
        expected_sbc_status = 0
        expected_error = 'NoFault '

    # sto_input_1 and sto_input_2 should always be the same.
    # otherwise, it's an invalid input.
    else:
        expected_sto_status = 1
        expected_sbc_status = 1
        expected_error = 'SfeDiIvd'

    return expected_sto_status, expected_sbc_status, expected_error


class TestSafetyPins:
    """Test Safety functions."""

    @pytest.fixture(autouse=True)
    def check_safety_device(self, device):
        """
        This fixture automatically runs for each test in the class.
        It skips the test if the device is not a safety device.
        """
        device_name = device['name']
        device_position = device['position']
        if not re.search(r'(Safety)', device_name):
            pytest.skip(f"Test requires a safety device, but {device_name} at position {device_position} is not. Skipping.")

    @pytest.mark.parametrize(("internal_fault", "sto_input_1", "sto_input_2"),
                             [(0, 0, 0), (0, 0, 1), (0, 1, 0), (0, 1, 1), (1, 0, 1), (1, 1, 0), (1, 1, 1)])
    # (1, 0, 0) doesn't make sense as we cannot determine a faulty HW that way
    def test_sto_sbc(self, mmw, device, daq, internal_fault, sto_input_1, sto_input_2):
        """
        Test safety functions of STO/SBC module

        - Set the parameters of internal_fault value, sto_input_1, and sto_input_2 to Labjack.
        - Check if the system throws the expected error.
        - Check if the sto/ sbc has expected status
        - Test passes if the error and sto/sbc have expected behavior.

        :requirements: 100
        """
        device_id       = device['id']
        device_name     = device['name']
        device_ip       = device['ip']
        device_position = device['position']
        logger.info("Running voltage test on {} at position {}".format(device_name, device_position))

        # Reset Fault
        if mmw.has_fault(device_ip, device_id):
            mmw.reset_fault(device_ip, device_id)

        # Write values to the port
        daq.write(SAFETY_STO_INPUT_1, sto_input_1)
        daq.write(SAFETY_STO_INPUT_2, sto_input_2)
        daq.write(SAFETY_INT_FAULT, internal_fault)

        # Determined the expected status of error, sbc and sto
        expected_sto_status, expected_sbc_status, expected_error = sto_sbc_expected_values(internal_fault, sto_input_1, sto_input_2)

        time.sleep(5)

        # Read Safety byte status
        sto_status = (int(mmw.read_object(device_ip, device_id, 0x6621, 1))) & 1
        sbc_status = (int(mmw.read_object(device_ip, device_id, 0x6621, 2))) & 1

        # Read Safety byte status
        expected_sto_input_1 = (int(mmw.read_object(device_ip, device_id, 0x2611, 1)))
        expected_sto_input_2 = (int(mmw.read_object(device_ip, device_id, 0x2611, 2)))

        # Read Fault description
        error_status = mmw.read_object(device_ip, device_id, 0x203F, 1)

        # Reset values to the port
        daq.write(SAFETY_STO_INPUT_1, 0)
        daq.write(SAFETY_STO_INPUT_2, 0)
        daq.write(SAFETY_INT_FAULT  , 0)

        #Assert whether the expected result is same or not
        assert sto_status == expected_sto_status, f"STO status is {sto_status} instead of {expected_sto_status} for {device_name} at {device_position}."
        assert sbc_status == expected_sbc_status, f"SBC status is {sbc_status} instead of {expected_sbc_status} for {device_name} at {device_position}."
        assert error_status == expected_error, f"Error status is {error_status}, but expected {expected_error} for {device_name} at position {device_position}."
        assert expected_sto_input_1 == sto_input_1, f"Error status is {expected_sto_input_1}, but expected {sto_input_1} for {device_name} at position {device_position}."
        assert expected_sto_input_2 == sto_input_2, f"Error status is {expected_sto_input_2}, but expected {sto_input_2} for {device_name} at position {device_position}."
