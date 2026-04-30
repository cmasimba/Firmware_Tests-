"""
SRA Safety Parameter Read Test (HTTP/Curl based)

This module reads the SRA (Safety Related Application) parameters from the SMM
(Safety Motion Module) via the HTTP API. Parameters are read using OS commands
and then retrieved from the Object Dictionary.

The test reads all SRA parameters defined in dataDictionary_v2 and displays
their current values in a formatted table.

Object Dictionary Access Table

+----------+-----+--------------+-----------------------------------------------+
| Index    | Sub | Access       | Purpose                                       |
+==========+=====+==============+===============================================+
| 0x100A   | 0   | read_object  | Manufacturer firmware version string          |
| 0x2620+  | var | read_object  | SRA parameters (variable index/subindex)      |
+----------+-----+--------------+-----------------------------------------------+

OS Commands Used (via mmw.run_smm_os_command):
- SMM Read Parameter:    "11, 13, index_lo, index_hi, subindex, 0, 0, 0"
"""

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2021, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import sys
import logging
import pytest

from useful_files.dataDictionary_v2 import sra_parameter_list_v2_named as sra_parameter_list

logger = logging.getLogger(__name__)

# SMM OS command sub-action for reading a parameter
SMM_ACT_READ_PARAM = 13


def _read_sra_parameter(mmw, device_ip, device_id, param_index, param_subindex):
    """Read a single SRA parameter from the SMM via OS command, then read from OD.

    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    param_index : int
        OD index of the SRA parameter
    param_subindex : int
        OD subindex of the SRA parameter

    Returns
    -------
    value
        The parameter value read from the Object Dictionary
    """
    mmw.run_smm_os_command(device_ip, device_id,
                           action=SMM_ACT_READ_PARAM,
                           b2=param_index & 0xFF,
                           b3=(param_index >> 8) & 0xFF,
                           b4=param_subindex)

    value = mmw.read_object(device_ip, device_id, param_index, param_subindex)
    return value


def _get_param_group(param, smm_lw):
    """Get the group for a parameter based on the SMM launch wave version."""
    if smm_lw == 1:
        return param.lw1_group
    return param.lw2_group


def _get_param_no(param, smm_lw):
    """Get the parameter number based on the SMM launch wave version."""
    if smm_lw == 1:
        return param.lw1_no
    return param.lw2_no


class TestSafetyParameterRead:
    """
    Read SRA safety parameters via HTTP API and OS commands.
    """
    def test_safety_parameter_read(self, mmw, device):
        """
        Read all SRA parameters from the SMM and display them in a formatted table.

        Procedure:
        1. Read device firmware version and SMM firmware version
        2. Read SMM serial number
        3. Iterate through all SRA parameters and read each one
        4. Display results in a formatted table
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        device_serial   = device['serial_number']

        device_fw_version = mmw.read_object(device_ip, device_id, 0x100A, 0)

        # Read SMM firmware version and serial number using wrapper methods
        try:
            smm_fw_version = mmw.read_smm_firmware_version(device_ip, device_id)
            smm_lw = int(smm_fw_version.split(".")[0])
        except Exception as e:
            logger.warning(f"Could not read SMM firmware version: {e}")
            smm_fw_version = "?.?"
            smm_lw = 2  # Default to LW2

        try:
            smm_serial_number = mmw.read_smm_serial_number(device_ip, device_id)
        except Exception as e:
            logger.warning(f"Could not read SMM serial number: {e}")
            smm_serial_number = "Unknown"

        sys.stdout.write('\n\nSRA parameter read via HTTP has been started...\n')
        sys.stdout.write('\n\033[1m=== General Info. =================================\033[0m')
        sys.stdout.write(f'\nSOMANET HW Serial No.: \033[1m{device_serial}\033[0m')
        sys.stdout.write(f'\nSOMANET FW version: \033[1m{device_fw_version}\033[0m')
        sys.stdout.write(f'\nSOMANET SMM Serial No.:\033[1m{smm_serial_number}\033[0m')
        sys.stdout.write(f'\nSOMANET SMM FW version: \033[1mv{smm_fw_version}\033[0m')
        sys.stdout.write('\n\033[1m===================================================\033[0m\n')

        sys.stdout.write("+==+==========+======================================+===========================+\n")
        sys.stdout.write('|{:^2s}|{:^5s}:{:^3s} |{:^38s}| {:<26s}|\n'.format("#", "Index", "Sub", "Parameter Name", " Value"))

        prev_group = None
        for param in sra_parameter_list:
            if param.index is None:
                # skip paddings (version, checksum)
                continue

            param_no = _get_param_no(param, smm_lw)
            if param_no is None:
                # skip parameters not available for this launch wave
                continue

            current_group = _get_param_group(param, smm_lw)
            if prev_group is not None and current_group != prev_group:
                sys.stdout.write("+--+----------+--------------------------------------+---------------------------+\n")
            prev_group = current_group

            # Read SRA parameter from SMM
            param_to_verify = _read_sra_parameter(mmw, device_ip, device_id, param.index, param.subindex)

            sys.stdout.write('|{:<2d}|{:^6s}:{:<2d} |{:<38s}| {:<26s}|\n'.format(
                param_no, hex(param.index), param.subindex,
                param.name, str(param_to_verify)))

        sys.stdout.write("+==+==========+======================================+===========================+\n")
