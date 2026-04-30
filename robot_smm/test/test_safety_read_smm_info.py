#!/usr/bin/env python3
"""
Test SMM information read via HTTP API (HTTP/Curl based).

Reads SMM device information and all SMM parameters defined in dataDictionary
using the Motion Master HTTP wrapper.  No legacy gRPC / somanet_od /
somanet_oscmd_helpers dependencies.

Object Dictionary Access Table

+----------+-----+--------------+-----------------------------------------------+
| Index    | Sub | Access       | Purpose                                       |
+==========+=====+==============+===============================================+
| 0x100A   | 0   | read_object  | Manufacturer firmware version string          |
+----------+-----+--------------+-----------------------------------------------+

OS Commands Used (via mmw.run_smm_os_command):
- SMM Read Parameter: "11, 13, param_lo, param_hi, 0, 0, 0, 0"
"""
__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2026, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import sys
import logging
import time
import pytest

from useful_files.dataDictionary import smm_parameter_list

logger = logging.getLogger(__name__)

# SMM OS command sub-action for reading a parameter
SMM_ACT_READ_PARAM = 13
FOE_BUFFER = "fs-buffer"

# Retry settings (mirrors motion_master_wrapper constants)
_MAX_RETRIES = 3
_RETRY_DELAY_SEC = 0.5


def _read_smm_parameter(mmw, ip, did, param_no):
    """Read a single SMM parameter by number via OS command + FoE buffer.

    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance.
    ip : str
        Device IP address.
    did : str
        Device ID.
    param_no : int
        SMM parameter number (e.g. 0x0001).

    Returns
    -------
    bytes
        Raw parameter bytes from the FoE buffer.

    Raises
    ------
    RuntimeError
        If the OS command or file retrieval fails after retries.
    """
    last_error: Exception | None = None

    for attempt in range(1, _MAX_RETRIES + 1):
        try:
            mmw.run_smm_os_command(ip, did,
                                   action=SMM_ACT_READ_PARAM,
                                   b2=param_no & 0xFF,
                                   b3=(param_no >> 8) & 0xFF,
                                   b4=0)
            data = mmw.get_device_file(ip, did, FOE_BUFFER)
            if data is not None and len(data) >= 1:
                return data
            logger.debug("Attempt %d/%d: FoE buffer empty for param 0x%04X",
                         attempt, _MAX_RETRIES, param_no)
        except Exception as exc:  # noqa: BLE001
            last_error = exc
            logger.debug("Attempt %d/%d: param 0x%04X failed: %s",
                         attempt, _MAX_RETRIES, param_no, exc)

        if attempt < _MAX_RETRIES:
            time.sleep(_RETRY_DELAY_SEC)

    msg = f"Failed to read SMM parameter 0x{param_no:04X} from FoE buffer after {_MAX_RETRIES} attempts"
    raise RuntimeError(msg) from last_error


def _format_param_value(param, raw_bytes):
    """Format raw parameter bytes according to the datatype in the data dictionary.

    Returns
    -------
    str
        Human-readable, left-aligned string (max 30 chars).
    """
    dtype = param['datatype']
    bsize = param['bytesize']

    if dtype in ('uint8_t', 'uint16_t', 'uint32_t'):
        val = int.from_bytes(raw_bytes, byteorder='little', signed=False)
        return str(val).zfill(bsize * 2)

    if dtype in ('int8_t', 'int16_t', 'int32_t'):
        val = int.from_bytes(raw_bytes, byteorder='little', signed=True)
        return str(val).zfill(bsize * 2)

    if dtype.startswith('char'):
        return raw_bytes.decode(encoding='UTF-8', errors='replace').rstrip('\x00')

    if dtype == 'uint8_t[6]':
        val = int.from_bytes(raw_bytes, byteorder='little', signed=False)
        return '0x' + hex(val).upper()[2:].zfill(8)

    if dtype == 'uint16_t + uint32_t':
        lo = int.from_bytes(raw_bytes[:2], byteorder='little', signed=False)
        hi = int.from_bytes(raw_bytes[2:], byteorder='little', signed=False)
        return '0x{} | 0x{}'.format(hex(lo).upper()[2:].zfill(4),
                                    hex(hi).upper()[2:].zfill(8))

    if dtype == 'struct':
        lo = int.from_bytes(raw_bytes[:1], byteorder='little', signed=False)
        hi = int.from_bytes(raw_bytes[1:], byteorder='little', signed=False)
        return '0x{} | 0x{}'.format(hex(lo).upper()[2:].zfill(2),
                                    hex(hi).upper()[2:].zfill(8))

    # Fallback: display raw bytes
    return str(raw_bytes)


class TestSmmInfoRead:
    """
    Read SMM information via HTTP API.
    """
    def test_smm_information_read(self, mmw, device):
        """Read SMM firmware/serial info and all SMM parameters, displaying a
        formatted table.

        Uses mmw.read_smm_firmware_version / read_smm_serial_number (wrapper
        built-ins with retry logic) and _read_smm_parameter for the full
        parameter list.
        """
        device_ip       = device['ip']
        device_id       = device['id']
        device_name     = device['name']
        device_serial   = device['serial_number']
        device_position = device['position']

        device_fw_version = mmw.read_object(device_ip, device_id, 0x100A, 0)
        smm_fw_version    = mmw.read_smm_firmware_version(device_ip, device_id)
        smm_serial_number = mmw.read_smm_serial_number(device_ip, device_id)

        sys.stdout.write('\n\nSMM information read via HTTP has been started...\n')
        sys.stdout.write('\n\033[1m╔=== General Info. ========================================╗\033[0m')
        sys.stdout.write('\n║ SOMANET HW Serial No.: \033[1m{:<34s}\033[0m║'.format(device_serial))
        sys.stdout.write('\n║ SOMANET FW version: \033[1m{:<37s}\033[0m║'.format(device_fw_version))
        sys.stdout.write('\n║ SMM Serial No.: \033[1m{:<41s}\033[0m║'.format(smm_serial_number))
        sys.stdout.write('\n║ SOMANET SMM FW version: \033[1mv{:<33s}\033[0m║'.format(smm_fw_version))
        sys.stdout.write('\n\033[1m╚==========================================================╝\033[0m\n')

        sys.stdout.write("+======+============================+======================+====+==============================+=====================================================================================+\n")
        sys.stdout.write('|{:^6s}|{:<28s}|{:<22s}|{:^4s}|{:<30s}|{:<85s}|\n'.format("Pr No.", "Parameter Name", "DataType", "size", "Value", "Parameter Description"))
        sys.stdout.write("+======+============================+======================+====+==============================+=====================================================================================+\n")

        for param in smm_parameter_list:
            time.sleep(0.1)  # brief settle between consecutive FoE reads
            parameter_value = _read_smm_parameter(mmw, device_ip, device_id, param['no'])

            formatted_value = _format_param_value(param, parameter_value)

            sys.stdout.write('|0x00{:02X}|{:<28s}|{:<22s}|{:^4d}|{:<30s}|{:<85s}|\n'.format(
                param['no'], param['name'], param['datatype'], param['bytesize'],
                formatted_value, param['description']))

        sys.stdout.write("+======+============================+======================+====+==============================+=====================================================================================+\n")
