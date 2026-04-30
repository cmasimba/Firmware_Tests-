"""
User, Assembly and Factory restore tests
"""

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2024, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import time
import datetime
import random
import pytest
import logging
import numpy as np
from typing import List
from enum import Enum, unique

"""
Restore Configuration Tests

This module contains tests for evaluating the restore configuration feature on Synapticon drives.
The tests interact with the device using various SDO (Service Data Object) indexes and subindexes
to read and write configuration and state information.

The main test manipulates configuration files (user, assembly, factory), modifies parameters,
triggers a restore operation, and verifies that parameter values are restored according to the
configuration file priority (assembly > user > factory). The tests also ensure the device's
configuration files are returned to their original state after execution.

Object Dictionary Access Table

+----------+----------+--------------+--------------------------------------------------+
| Index    | Sub      | Access       | Purpose                                          |
+==========+==========+==============+==================================================+
| 0x6040   | 0        | write_object | Control word (drive disable before test)         |
| 0x2003   | 5        | read/write   | Motor specific settings, Motor phases inverted   |
| 0x2213   | 3        | read/write   | GPIO position trigger, Pulse width               |
| 0x2009   | 2        | read/write   | Applied percent of rated torque                  |
| 0x2014   | 1        | read/write   | Torque window, Value                             |
| 0x2003   | 2        | read/write   | Motor specific settings, Torque constant         |
| 0x2004   | 2        | read/write   | Brake options, Hold voltage                      |
| 0x20F2   | 0        | read/write   | Assigned name (STRING [50])                      |
| 0x2009   | 4        | read/write   | Commutation offset - Phasing controller Kp       |
+----------+----------+--------------+--------------------------------------------------+
"""

logger = logging.getLogger(__name__)

# Constants for the configuration files, these must be the same as in the firmware
CONFIG_FILE_FORMAT   = 2                  # Current version of the configuration files format
CONFIG_NUM_DIGITS_FRACTIONAL = 10         # number of digits after the decimal point for the REAL datatype in the config files
FACTORY_CONFIG_FILE  = '.factory_config'  # the name of the factory configuration file on the device
USER_CONFIG_FILE     = 'config.csv'       # the name of the user configuration file on the device
ASSEMBLY_CONFIG_FILE = '.assembly_config' # the name of the assembly configuration file on the device
LOAD_CONFIGURATION   = 0x64616f6c         # the password for triggering a factory/user configuration restore
SAVE_CONFIGURATION   = 0x65766173         # the password for saving the configuration to the permanent storage of the device


class EthercatBasicDataType(Enum):
    BOOLEAN = 1
    INTEGER8 = 2
    INTEGER16 = 3
    INTEGER32 = 4
    UNSIGNED8 = 5
    UNSIGNED16 = 6
    UNSIGNED32 = 7
    REAL32 = 8
    VISIBLE_STRING = 9
    OCTET_STRING = 10
    UNICODE_STRING = 11
    TIME_OF_DAY = 12

def generate_config_file(comments: List[str] = [], parameters: List[tuple] = []) -> bytes:
    """
    Generate the content of a configuration file (e.g., config.csv) with the provided parameters and comments.

    Returns
    -------
    bytes
        The generated configuration file content as a byte string.
    """
    # Write the format header
    config_file_string = 'META,FORMAT,{}\n'.format(CONFIG_FILE_FORMAT)

    # Write the comments if any
    for comment in comments:
        config_file_string += '# {}\n'.format(comment)

    if not parameters:
        raise ValueError("The parameters list cannot be empty.")

    # Write the parameter(s)
    for param in parameters:
        if isinstance(param[2], np.float32) or isinstance(param[2], float): # Index, Subindex, Value
            config_file_string += '0x{:04x}, {:2d},  {:.0{}f}\n'.format(param[0], param[1], param[2], CONFIG_NUM_DIGITS_FRACTIONAL)
        elif isinstance(param[2], bool):
            config_file_string += '0x{:04x}, {:2d},  {}\n'.format(param[0], param[1], '1' if param[2] else '0')
        else:
            config_file_string += '0x{:04x}, {:2d},  {}\n'.format(param[0], param[1], param[2])

    return config_file_string.encode('utf-8')

def read_parameter_value_from_config_file(mmw, device_ip, device_id, file_content: bytes, index: int, subindex: int):
    '''
    Parse the content of the configuration file and return the value of the object at the given index and subindex.
    '''
    value_string_from_config_file = None
    line_start_pattern = '0x{:04x}, {:2d}, '.format(index, subindex)
    for line in file_content.splitlines():
        if line.startswith(line_start_pattern):
            value_string_from_config_file = line.split(', ')[2].strip()
            break

    datatype, _, _ = mmw.get_parameter_info_by_index(device_ip, device_id, index, subindex)

    if EthercatBasicDataType.BOOLEAN.value == datatype:
        parameter_value = bool(int(value_string_from_config_file))
    elif EthercatBasicDataType.INTEGER8.value <= datatype <= EthercatBasicDataType.UNSIGNED32.value:
        parameter_value = int(value_string_from_config_file)
    elif datatype == EthercatBasicDataType.REAL32.value:
        parameter_value = float(value_string_from_config_file)
    elif datatype == EthercatBasicDataType.VISIBLE_STRING.value:
        parameter_value = value_string_from_config_file
    elif EthercatBasicDataType.OCTET_STRING.value <= datatype <= EthercatBasicDataType.UNICODE_STRING.value:
        parameter_value = value_string_from_config_file

    else:
        parameter_value = None
        raise TypeError("Type for object 0x{:04x}:{} isn't understood.".format(index, subindex))
    return parameter_value

# The test class
class TestRestoreConfiguration:
    """
    Test the restore configuration feature of the device.
    """
    # The test variables to keep track of the original configuration files
    was_user_config_present     = False
    was_assembly_config_present = False
    was_factory_config_present  = False
    original_user_config_file   = None
    original_assembly_config    = None
    original_factory_config     = None

    parameters_under_test = [
        (0x2003,  5),  # (BOOLEAN)       Motor specific settings, Motor phases inverted
        (0x2213,  3),  # (UNSIGNED8)     GPIO position trigger, Pulse width
        (0x2009,  2),  # (INTEGER16)     Applied percent of rated torque
        (0x2014,  1),  # (UNSIGNED16)    Torque window, Value
        (0x2003,  2),  # (INTEGER32)     Motor specific settings, Torque constant
        (0x2004,  2),  # (UNSIGNED32)    Brake options, Hold voltage
        (0x20F2,  0),  # (STRING [50])   Assigned name
        (0x2009,  4),  # (REAL32)        Commutation offset - Phasing controller Kp
    ]

    int8_range  =  (-2**7,  2**7 - 1)
    int16_range =  (-2**15, 2**15 - 1)
    int32_range =  (-2**31, 2**31 - 1)
    uint8_range =  (0, 2**8 - 1)
    uint16_range = (0, 2**16 - 1)
    uint32_range = (0, 2**32 - 1)
    real32_range = (-2**10, 2**10 - 1)

    # The range of acceptable characters for the VISIBLE_STRING data type
    # TODO check if there must be any other characters in the string_chars
    string_chars = 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789 -_().'

    def reset_configuration(self, mmw, device_ip, device_id, device_position, is_assembly_config_file_exist, is_factory_config_file_exist, is_user_config_file_exist):
        """
        Restore all configuration files of the device.

        :param mmw: The master motor wrapper object.
        :param device_address: The address of the device to restore the configuration files for.
        :param is_assembly_config_file_exist: A flag to indicate if the assembly configuration file is present on the device.
        :param is_factory_config_file_exist: A flag to indicate if the factory configuration file is present on the device.
        :param is_user_config_file_exist: A flag to indicate if the user configuration file is present on the device.

        :return: None

        :raises: AssertionError: If the configuration files are not restored successfully.

        """

        # Get the list of available files on the device
        files_on_device = mmw.get_device_files(device_ip, device_id)

        # Restore the initial value of the parameter in user configuration file
        if ASSEMBLY_CONFIG_FILE in files_on_device and not is_assembly_config_file_exist:
            logger.debug(f'Deleting dummy assembly configuration file for device at position {device_position}')
            mmw.delete_file(device_ip, device_id, ASSEMBLY_CONFIG_FILE, unlock=True)

        if FACTORY_CONFIG_FILE in files_on_device and not is_factory_config_file_exist:
            logger.debug(f'Deleting dummy factory configuration file for device at position {device_position}')
            mmw.delete_file(device_ip, device_id, FACTORY_CONFIG_FILE, unlock=True)

        if is_assembly_config_file_exist:
            # Write the assembly configuration file to the device if it is intended to be present
            logger.debug(f'Restoring assembly configuration file for device at position {device_position}')
            mmw.set_device_file(device_ip, device_id, ASSEMBLY_CONFIG_FILE, self.original_assembly_config, unlock=True)

        if is_factory_config_file_exist:
            # Write the factory configuration file to the device if it is intended to be present
            logger.debug(f'Restoring factory configuration file for device at position {device_position}')
            mmw.set_device_file(device_ip, device_id, FACTORY_CONFIG_FILE, self.original_factory_config, unlock=True)

        if is_user_config_file_exist:
            # Delete the user configuration file from the device if it is not intended to be present
            logger.debug(f'Restoring user configuration file for device at position {device_position}')
            mmw.set_device_file(device_ip, device_id, USER_CONFIG_FILE, self.original_user_config_file, unlock=True)

    # The assert functions for the different data types
    def _assert_parameter_value_integer(self, current_value, expected_value):
        """
        Assert function for the integer parameter value on the device to be equal to the expected value.
        """
        return current_value == expected_value

    def _assert_parameter_value_real32(self, current_value, expected_value):
        """
        Assert function for the float-32 parameter value on the device to be equal to the expected value.
        """
        return np.isclose(current_value, expected_value, atol=1e-10)  # 10 decimal places of precision for the float-32

    def _assert_parameter_value_string(self, current_value, expected_value):
        """
        Assert function for the string parameter value on the device to be equal to the expected value.
        """
        return current_value == expected_value or current_value.strip() == expected_value.strip()  # Strip the trailing spaces from the string #TODO check if it is correct

    @pytest.mark.parametrize("is_assembly_config_file_exist",   [True, False])
    @pytest.mark.parametrize("is_factory_config_file_exist",    [True, False])
    @pytest.mark.parametrize("is_user_config_file_exist",       [True, False])
    def test_restore_parameter_config(self, mmw, device, is_assembly_config_file_exist, is_factory_config_file_exist,is_user_config_file_exist):
        """
        Test the restore all configuration files of the device.
        """

        # For every device on the master, initialize the parameters and set the operation mode
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info(f"Running Restore Configuration test on {device_name} at position {device_position}...")

        # Set Control word to zero to ensure the drive is disabled before running the test
        mmw.write_object(device_ip, device_id, 0x6040, 0, 0)

        # ================================================================================
        # Backup the existing configuration files and prepare flash for the test

        # Get the list of available files on the device
        files_on_device = mmw.get_device_files(device_ip, device_id)

        # Save the existing user configuration file to be restored later
        try:
            self.original_user_config_file = mmw.get_device_file(device_ip, device_id, USER_CONFIG_FILE)
            self.was_user_config_present = True
        except:
            self.was_user_config_present = False
        # Parse the content of the existing user config file to find the parameter value
        original_user_config_content = self.original_user_config_file.decode('utf-8')

        # If Assembly configuration file is present on the drive, save it for later restoration
        if ASSEMBLY_CONFIG_FILE in files_on_device:
            self.original_assembly_config = mmw.get_device_file(device_ip, device_id, ASSEMBLY_CONFIG_FILE)
            self.was_assembly_config_present = True
            time.sleep(0.05)
            mmw.delete_file(device_ip, device_id, ASSEMBLY_CONFIG_FILE, unlock=True)
        else:
            self.was_assembly_config_present = False

        # If Factory configuration file is present on the drive, save it for later restoration
        if FACTORY_CONFIG_FILE in files_on_device:
            self.original_factory_config = mmw.get_device_file(device_ip, device_id, FACTORY_CONFIG_FILE)
            self.was_factory_config_present = True
            time.sleep(0.05)
            mmw.delete_file(device_ip, device_id, FACTORY_CONFIG_FILE, unlock=True)
        else:
            self.was_factory_config_present = False
        # ================================================================================
        # Create test materials

        # Initialize the test parameters lists
        parameters_value_on_assembly_config = []
        parameters_value_on_factory_config  = []
        parameters_value_on_od              = []
        parameter_value_in_user_config      = []

        for parameter in self.parameters_under_test:
            # Parse the user configuration file to get the parameter value under test from it
            try:
                value_user_config = read_parameter_value_from_config_file(mmw, device_ip, device_id,
                                                                              original_user_config_content,
                                                                              # index
                                                                              index=parameter[0],
                                                                              subindex=parameter[1])

            except:
                value_user_config = None

            # Assert that the parameter under test is not present in the user configuration file
            if value_user_config == None:
                self.reset_configuration(mmw, device_ip, device_id, device_position, self.was_assembly_config_present,
                                           self.was_assembly_config_present, self.was_user_config_present)
                pytest.fail(
                    'The parameter under test (0x{:04x}:{:02x}) '.format(*parameter) +
                    'was not found in the user configuration file for {} at position {}'.format(
                        device_name, device_position)
                )

            parameter_value_in_user_config.append((*parameter, value_user_config))

            time.sleep(0.02)
            param_info = mmw.get_parameter_info_by_index(device_ip, device_id, index=parameter[0],subindex=parameter[1])

            # Assert that the parameter info was retrieved successfully
            if param_info is None:
                self.reset_configuration(mmw, device_ip, device_id, device_position, self.was_assembly_config_present,
                                           self.was_assembly_config_present, self.was_user_config_present)
                pytest.fail(
                    f"Failed to retrieve parameter info for 0x{parameter[0]:04X}:{parameter[1]:02d} "
                    f"on {device_name} at position {device_position} (timeout or communication error)"
                )

            datatype, _, write_access = param_info

            # Assert that the parameter under test is writable
            if not write_access:
                self.reset_configuration(mmw, device_ip, device_id, device_position, self.was_assembly_config_present,
                                           self.was_assembly_config_present, self.was_user_config_present)
                pytest.fail(f"Parameter 0x{parameter[0]:04X}:{parameter[1]:02d} is read-only")

            # Generate random values for the parameters under test for the assembly, factory and OD configurations based on the datatype
            if datatype == 1:  # BOOLEAN
                # Note that the BOOLEAN data type is represented as an integer on the drive
                parameters_value_on_assembly_config.append(
                    (*parameter, random.choice([1, 0]), self._assert_parameter_value_integer))
                parameters_value_on_factory_config.append(
                    (*parameter,  random.choice([1, 0]), self._assert_parameter_value_integer))
                parameters_value_on_od.append(
                    (*parameter,              random.choice([1, 0]), self._assert_parameter_value_integer))

            elif datatype == 2:  # INTEGER8
                parameters_value_on_assembly_config.append(
                    (*parameter, random.randrange(*self.int8_range), self._assert_parameter_value_integer))
                parameters_value_on_factory_config.append(
                    (*parameter,  random.randrange(*self.int8_range), self._assert_parameter_value_integer))
                parameters_value_on_od.append((*parameter,              random.randrange(
                    *self.int8_range), self._assert_parameter_value_integer))

            elif datatype == 3:  # INTEGER16
                parameters_value_on_assembly_config.append(
                    (*parameter, random.randrange(*self.int16_range), self._assert_parameter_value_integer))
                parameters_value_on_factory_config.append(
                    (*parameter,  random.randrange(*self.int16_range), self._assert_parameter_value_integer))
                parameters_value_on_od.append((*parameter,              random.randrange(
                    *self.int16_range), self._assert_parameter_value_integer))

            elif datatype == 4:  # INTEGER32
                parameters_value_on_assembly_config.append(
                    (*parameter, random.randrange(*self.int32_range), self._assert_parameter_value_integer))
                parameters_value_on_factory_config.append(
                    (*parameter,  random.randrange(*self.int32_range), self._assert_parameter_value_integer))
                parameters_value_on_od.append((*parameter,              random.randrange(
                    *self.int32_range), self._assert_parameter_value_integer))

            elif datatype == 5:  # UNSIGNED8
                parameters_value_on_assembly_config.append(
                    (*parameter, random.randrange(*self.uint8_range), self._assert_parameter_value_integer))
                parameters_value_on_factory_config.append(
                    (*parameter,  random.randrange(*self.uint8_range), self._assert_parameter_value_integer))
                parameters_value_on_od.append((*parameter,              random.randrange(
                    *self.uint8_range), self._assert_parameter_value_integer))

            elif datatype == 6:  # UNSIGNED16
                parameters_value_on_assembly_config.append(
                    (*parameter, random.randrange(*self.uint16_range), self._assert_parameter_value_integer))
                parameters_value_on_factory_config.append(
                    (*parameter,  random.randrange(*self.uint16_range), self._assert_parameter_value_integer))
                parameters_value_on_od.append((*parameter,              random.randrange(
                    *self.uint16_range), self._assert_parameter_value_integer))

            elif datatype == 7:  # UNSIGNED32
                parameters_value_on_assembly_config.append(
                    (*parameter, random.randrange(*self.uint32_range), self._assert_parameter_value_integer))
                parameters_value_on_factory_config.append(
                    (*parameter,  random.randrange(*self.uint32_range), self._assert_parameter_value_integer))
                parameters_value_on_od.append((*parameter,              random.randrange(
                    *self.uint32_range), self._assert_parameter_value_integer))

            elif datatype == 8:  # REAL32
                # Generate a random float value for the REAL32 data type up to 10 decimal places
                parameters_value_on_assembly_config.append(
                    (*parameter, np.float32(random.uniform(*self.real32_range)), self._assert_parameter_value_real32))
                parameters_value_on_factory_config.append(
                    (*parameter,  np.float32(random.uniform(*self.real32_range)), self._assert_parameter_value_real32))
                parameters_value_on_od.append((*parameter,              np.float32(
                    random.uniform(*self.real32_range)), self._assert_parameter_value_real32))

            elif datatype == 9:  # VISIBLE_STRING
                # Generate a random string of random length for the VISIBLE_STRING data type up to 50 characters long
                # TODO: MM(W) cannot handle the string with trailing spaces, so we need to strip them out until the issue is fixed
                parameters_value_on_assembly_config.append((*parameter,
                                                            ''.join(random.choices(self.string_chars, k=random.randint(1, 49))).strip(), self._assert_parameter_value_string))
                parameters_value_on_factory_config.append((*parameter,
                                                           ''.join(random.choices(self.string_chars, k=random.randint(1, 49))).strip(), self._assert_parameter_value_string))
                parameters_value_on_od.append((*parameter,
                                               ''.join(random.choices(self.string_chars, k=random.randint(1, 49))).strip(), self._assert_parameter_value_string))

            else:
                # If the data type is not supported, raise an error
                self.reset_configuration(mmw, device_ip, device_id, device_position, self.was_assembly_config_present,
                                           self.was_assembly_config_present, self.was_user_config_present)
                raise TypeError("Type for object 0x{:04x}:{} isn't is not supported/understood.".format(*parameter))

        # Create a test assembly config file that contains the a parameter value as a test case
        test_assembly_config = generate_config_file(
            comments=[
                f'Pytest generated "{ASSEMBLY_CONFIG_FILE}" file ', datetime.datetime.now()],
            parameters=parameters_value_on_assembly_config)

        # Create a test factory config file that contains the a parameter value as a test case
        test_factory_config = generate_config_file(
            comments=[
                f'Pytest generated "{FACTORY_CONFIG_FILE}" file', datetime.datetime.now()],
            parameters=parameters_value_on_factory_config)

        # ================================================================================
        # Write/Remove the test configuration files to/from the device

        if is_assembly_config_file_exist:
            # Write the assembly configuration file to the device if it is intended to be present
            mmw.set_device_file(device_ip, device_id, ASSEMBLY_CONFIG_FILE, test_assembly_config, unlock=True)

        if is_factory_config_file_exist:
            # Write the factory configuration file to the device if it is intended to be present
            mmw.set_device_file(device_ip, device_id, FACTORY_CONFIG_FILE, test_factory_config, unlock=True)

        if is_user_config_file_exist == False:
            # Delete the user configuration file from the device if it is not intended to be present
            time.sleep(0.05)
            mmw.delete_file(device_ip, device_id, USER_CONFIG_FILE, unlock=True)

        time.sleep(0.05)
        # Get the list of available files on the device and verify the files are written/removed
        files_on_device = mmw.get_device_files(device_ip, device_id)

        # Assert that the Assembly configuration file is written to/removed from the device
        if (ASSEMBLY_CONFIG_FILE in files_on_device) != is_assembly_config_file_exist:
            self.reset_configuration(mmw, device_ip, device_id, device_position, self.was_assembly_config_present,
                                       self.was_assembly_config_present, self.was_user_config_present)
            pytest.fail(f'Assembly configuration file was not {"written to" if is_assembly_config_file_exist else "deleted from"} the device for {device_name} at position {device_position}')

        # Assert that the Factory configuration file is written to/removed from the device
        if (FACTORY_CONFIG_FILE in files_on_device) != is_factory_config_file_exist:
            self.reset_configuration(mmw, device_ip, device_id, device_position, self.was_assembly_config_present,
                                       self.was_assembly_config_present, self.was_user_config_present)
            pytest.fail(f'Factory configuration file was not {"written to" if is_factory_config_file_exist else "deleted from"} the device for {device_name} at position {device_position}')

        # Assert that the User configuration file is written to/removed from the device
        if (USER_CONFIG_FILE in files_on_device) != is_user_config_file_exist:
            self.reset_configuration(mmw, device_ip, device_id, device_position, self.was_assembly_config_present,
                                       self.was_assembly_config_present, self.was_user_config_present)
            pytest.fail(
                f'User configuration file was not {"written to" if is_user_config_file_exist else "deleted from"} the device for {device_name} at position {device_position}')

        # ================================================================================
        # Test the restore configuration feature

        # Set the OD values to the parameters under test before triggering
        # the read user configuration to ensure the restore works
        for parameter in parameters_value_on_od:
            mmw.write_object(device_ip, device_id, index=parameter[0], subindex=parameter[1], value=parameter[2])  # value
            time.sleep(0.02)

        # Trigger the configuration restore, which should restore the
        # parameter value to the value in the configuration file with the highest priority
        mmw.restore_all_default_parameters(device_ip, device_id)

        # verify all parameters values after the configuration restore
        for parameter in parameters_value_on_od:
            parameter_index = parameters_value_on_od.index(parameter)
            time.sleep(0.25)

            # Get the parameter value after the configuration restore
            value_after_config_restore = mmw.read_object(device_ip, device_id, index=parameter[0], subindex=parameter[1])

            time.sleep(0.25)

            # The assembly configuration file has the highest priority,
            # followed by the user configuration file and then the factory configuration file
            if is_assembly_config_file_exist:
                value_on_assembly_config = parameters_value_on_assembly_config[
                    parameter_index][2]
                if not parameter[3](value_after_config_restore, value_on_assembly_config):
                    self.reset_configuration(mmw, device_ip, device_id, device_position, self.was_assembly_config_present,
                                               self.was_assembly_config_present, self.was_user_config_present)
                    pytest.fail(
                        'Assembly configuration restore failed for {} at position {} '.format(device_name, device_position) +
                        'on the parameter 0x{:04x}:{:02x} '.format(*parameter) +
                        'with the value "{}" instead of "{}"'.format(value_after_config_restore,
                                                                     value_on_assembly_config))

            elif is_user_config_file_exist:
                value_in_user_config = parameter_value_in_user_config[parameter_index][2]
                if not parameter[3](value_after_config_restore, value_in_user_config):
                    self.reset_configuration(mmw, device_ip, device_id, device_position, self.was_assembly_config_present,
                                               self.was_assembly_config_present, self.was_user_config_present)
                    pytest.fail(
                        'User configuration restore failed for {} at position {} '.format(device_name, device_position) +
                        'on the parameter 0x{:04x}:{:02x} '.format(*parameter) +
                        'with the value "{}" instead of "{}"'.format(value_after_config_restore,
                                                                     value_in_user_config))

            elif is_factory_config_file_exist:
                value_on_factory_config = parameters_value_on_factory_config[parameter_index][2]
                if not parameter[3](value_after_config_restore, value_on_factory_config):
                    self.reset_configuration(mmw, device_ip, device_id, device_position, self.was_assembly_config_present,
                                               self.was_assembly_config_present, self.was_user_config_present)
                    pytest.fail(
                        'Factory configuration restore failed for {} at position {} '.format(device_name, device_position) +
                        'on the parameter 0x{:04x}:{:02x} '.format(*parameter) +
                        'with the value "{}" instead of "{}"'.format(value_after_config_restore,
                                                                     value_on_factory_config))

            else:
                # If none of the configuration files are present, the parameter value should be kept the value on the OD
                if value_after_config_restore != parameter[2]:
                    self.reset_configuration(mmw, device_ip, device_id, device_position, self.was_assembly_config_present,
                                               self.was_assembly_config_present, self.was_user_config_present)
                    pytest.fail(
                        'The parameter value was not kept before for {} at position {} '.format(device_name, device_position) +
                        'on the parameter 0x{:04x}:{:02x} '.format(*parameter) +
                        'with the value "{}" instead of "{}"'.format(value_after_config_restore, parameter[2]))

        # ================================================================================
        # For now, we will just return the filesystem to its initial state

        # Get the list of available files on the device
        files_on_device = mmw.get_device_files(device_ip, device_id)

        # Restore the initial value of the parameter in user configuration file
        mmw.set_device_file(device_ip, device_id, USER_CONFIG_FILE,  self.original_user_config_file, unlock=True)

        # Restore or delete assembly configuration depending on was it or not
        if self.was_assembly_config_present:
            mmw.set_device_file(device_ip, device_id, ASSEMBLY_CONFIG_FILE, self.original_assembly_config, unlock=True)
        else:
            if ASSEMBLY_CONFIG_FILE in files_on_device:
                time.sleep(0.05)
                mmw.delete_file(device_ip, device_id, ASSEMBLY_CONFIG_FILE, unlock=True)

        # Restore or delete factory configuration depending on was it or not
        if self.was_factory_config_present:
            mmw.set_device_file(device_ip, device_id, FACTORY_CONFIG_FILE, self.original_factory_config, unlock=True)
        else:
            if FACTORY_CONFIG_FILE in files_on_device:
                time.sleep(0.05)
                mmw.delete_file(device_ip, device_id, FACTORY_CONFIG_FILE, unlock=True)

        time.sleep(0.5)

        self.reset_configuration(mmw, device_ip, device_id, device_position, self.was_assembly_config_present,
                                   self.was_assembly_config_present, self.was_user_config_present)
        time.sleep(0.5)
