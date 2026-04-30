#!/usr/bin/python3
"""
The function that is needed to handle verifying SMM parameters
"""
__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2025, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import sys
import os
import struct
import numpy as np
import datetime as dt

# Add the directory containing useful_files to the Python path
sys.path.append(os.path.join(os.path.dirname(__file__), '..'))

from useful_files.dataDictionary_v2 import sra_parameter_list_v2_named as parameterListNamed
from useful_files.dataDictionary_v2 import LW1_Groups_Type, LW2_Groups_Type
from useful_files.crcCalculator import calcCRC32

def convertCTypesToStructFormat(CdataType, data_size):
    if CdataType == None:
        return ""
    elif CdataType == 'uint8_t':
        return "B"
    elif CdataType == 'Boolean_Type':
        return "B"
    elif CdataType == 'uint16_t':
        return "H"
    elif CdataType == 'uint32_t':
        return "I"
    elif CdataType == 'int8_t':
        return "b"
    elif CdataType == 'int16_t':
        return "h"
    elif CdataType == 'int32_t':
        return "i"
    elif CdataType == 'char[24]':
        return "24s"
    else:
        if data_size == 1:
            return "B"
        elif data_size == 2:
            return "H"
        elif data_size == 4:
            return "I"
        else:
            raise ValueError(f'Unknown data type: {CdataType}')

def calcBitmask(param_file_content, request_file_content, target_group, smm_lw_version, debug_print):
    inverted_request_file_content = b""
    for byte in request_file_content:
        inverted_request_file_content += ~(np.uint8(byte))

    endianness="<"

    if smm_lw_version == 1:
        group_count = len(set(x.lw1_group for x in parameterListNamed if (x.lw1_group is not None and x.user is True)))
        parameterCount = len(set(x.lw1_no for x in parameterListNamed if x.lw1_no is not None)) - 1
    elif smm_lw_version == 2:
        group_count = len(set(x.lw2_group for x in parameterListNamed if (x.lw2_group is not None and x.user is True)))
        parameterCount = len(set(x.lw2_no for x in parameterListNamed if x.lw2_no is not None)) - 1
    else:
        raise ValueError(f'Unknown SMM Launch Wave: {smm_lw_version}')

    packFormat = endianness + convertCTypesToStructFormat(parameterListNamed[0].c_type, parameterListNamed[0].size)
    for parameter in parameterListNamed:
        if smm_lw_version == 1 and parameter.lw1_group is None:
            continue
        if smm_lw_version == 2 and parameter.lw2_group is None:
            continue

        packFormat += convertCTypesToStructFormat(parameter.c_type, parameter.size)

    parameterBitmaskCount =  int(((parameterCount + 1) / 8) + (1 - ((parameterCount + 1) % 8) / 8))
    transmitted_parameters = struct.unpack_from(packFormat, param_file_content)
    requested_parameters = struct.unpack_from(packFormat, inverted_request_file_content)

    bitmaskBytes = b""
    bitmaskFormat = "<"
    verifingParams_Bytes = bytearray(0)

    bitmask = 0b0
    index = 0
    for parameter in parameterListNamed:
        if (smm_lw_version == 1 and parameter.lw1_no is None) or \
           (smm_lw_version == 2 and parameter.lw2_no is None):
            # parameter is does not exist in the current SMM version, skip it
            continue

        bitmask <<= 1

        if ((smm_lw_version == 1 and parameter.lw1_group == target_group) or \
            (smm_lw_version == 2 and parameter.lw2_group == target_group)):
            # parameter is in the target group, select it for verification

            bitmask |= 0b1 # Select current parameter
            itemFormat = endianness + convertCTypesToStructFormat(parameter.c_type, parameter.size)
            verifingParams_Bytes += struct.pack(itemFormat, transmitted_parameters[index])
        index += 1

    bitmask = bitmask << ((8 * parameterBitmaskCount) - parameterCount) - 2 # Fill zero to the right of bitmask

    masker = 0xff
    for i in range (1, parameterBitmaskCount):
        masker <<= 8
        masker |= 0xff

    bitmask &= masker
    bitmaskBytes = bitmask.to_bytes(parameterBitmaskCount, byteorder='big')

    crc_data_bytes  = verifingParams_Bytes + bitmaskBytes
    crc_data_length = len(crc_data_bytes)

    crc = calcCRC32(crc_data_bytes, crc_data_length, 0xFFFFFFFF)
    crc_bytes = struct.pack(endianness + "I", crc)
    if debug_print:
        print('-' * 50)
        print(f"{'Group':<5} | {'Bitmask':<28} | {'CRC':<20}")
        print(f"{target_group:^5} | 0x{bitmaskBytes.hex():<20} | 0x{crc_bytes.hex().capitalize():<20}")
        print('-' * 50)

    binary = bitmaskBytes + crc_bytes
    return binary

def getTime(debug_print):

    now = dt.datetime.now()

    year     = np.uint16(now.year)
    month    = np.uint8(now.month)
    day      = np.uint8(now.day)

    hour     = np.uint8(now.hour)
    minutes  = np.uint8(now.minute)
    seconds  = np.uint8(now.second)

    padding = np.uint8(0) #padding byte

    datetime_bytes = struct.pack("<"+"HBBBBBB", year, month, day, hour, minutes, seconds, padding)

    if (debug_print):
        print("\r\n ===== Validation date and time =====")
        print('{:>4d}/{:>2d}/{:<2d}'.format(year, month, day))
        print('{:>2d}:{:>2d}:{:>2d}'.format(hour, minutes, seconds))
        print(" ====================================")

    return datetime_bytes
