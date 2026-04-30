#!/usr/bin/env python3
"""
Test assistant to aid SMM pytest
"""
__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2025, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import sys
import struct
import pytest
import time
import zipfile
import re
import logging

import somanet_od as sod
import somanet_oscmd_helpers as soh
from useful_files.crcCalculator import calcCRC32
from useful_files.parameterValidationFunctions import getTime, calcBitmask
from useful_files.dataDictionary import smm_parameter_list as smm_pl
from useful_files.dataDictionary_v2 import sra_parameter_list_v2_named as parameterListNamed
from useful_files.dataDictionary_v2 import LW1_Groups_Type, LW2_Groups_Type
from smm_parameters_file import *

logger = logging.getLogger(__name__)

# Default Safety User Login and Password
USERNAME = "Pytest"
PASSWORD = "SomanetSMM"

FOE_BUFFER_FILE_NAME = "fs-buffer"
FOE_BUFFER_SIZE = 1000 # Keep it multiple of 100 and less then 1000
SMM_REPORT_FILE_NAME = ".safety_parameters_report"
USER_PASS_CODING = "UTF8"
USER_PASS_PATTERN = "24s24s"
CRC_PATTERN = "I"
SMM_REBOOT_DELAY_SEC = 3
endianness="<"

firmware_types = ['DEBUG', 'COMMISSIONING', 'RELEASE']

class SmmTestAssistant:
    """
    SMM Test Assistant to aid pytest to handle SMM functions.
    """

    def __init__(self, device_address, mmw, od):
        """
        Initial safety test assistant.
        """
        self.device_address = device_address
        self.mmw = mmw
        self.od = od
        self.och = soh.SmmOscHandler(od)

    def search_parameter_by_name(self, param_list, param_to_find):
        """
        Find the parameter number by name on the data dictionary.
        """
        for param in param_list:
            if param['name'] == param_to_find:
                return param['no']
        return None

    def search_parameter_by_number(self, param_list, param_to_find):
        """
        Find the parameter name, index, and subindex on the data dictionary by the number.
        """
        smm_lw_version = self.get_smm_launch_wave_version()
        print(f"Searching for parameter {param_to_find} in SMM LW version {smm_lw_version}")
        for param in param_list:
            if smm_lw_version == 1:
                if param.lw1_no == param_to_find:
                    return param.name, param.index, param.subindex
            if smm_lw_version == 2:
                if param.lw2_no == param_to_find:
                    return param.name, param.index, param.subindex
        return None

    def read_smm_parameter(self, parameter_no):
        """
        Read SMM parameters.
        """
        self.och.read_parameter(parameter_no, 0)
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'Read SMM parameter 0x{hex(parameter_no)} failed due to {code}')

        parameter_value = self.mmw.get_device_file(self.device_address, FOE_BUFFER_FILE_NAME)
        return parameter_value

    def read_sra_parameter(self, parameter_index, parameter_subindex):
        """
        Read SRA parameters.
        """
        self.och.read_parameter(parameter_index, parameter_subindex)
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'Read SRA parameter 0x{hex(parameter_index)}:{parameter_subindex} failed due {code}')

        parameter_value = self.mmw.get_device_parameter_value(self.device_address, parameter_index, parameter_subindex)
        return parameter_value

    def read_smm_firmware_version(self):
        """
        Read MCU Software version of the SMM.
        """
        self.och.read_parameter(self.search_parameter_by_name(smm_pl, "MCU Software version"), 0)
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'Read MCU FW version failed due to {code}')

        smm_fw_version_bytes = self.mmw.get_device_file(self.device_address, FOE_BUFFER_FILE_NAME)
        smm_fw_version_str = f'{smm_fw_version_bytes[1]}.{smm_fw_version_bytes[0]}'
        return smm_fw_version_str # return firmware version in xx.yy format as string

    def get_smm_launch_wave_version(self):
        """
        Get the SMM launch-wave version.
        """
        smm_fw_version = self.read_smm_firmware_version()
        return int(smm_fw_version.split(".")[0])

    def read_smm_error_code(self):
        """
        Error code of the SMM.
        The error codes can be found in "WI-336 - Failure classification and behavior".
        """
        self.och.read_parameter(self.search_parameter_by_name(smm_pl, "Error code"), 0)
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'Reading the error code of the SMM failed due to {code}')

        smm_error_code_bytes = self.mmw.get_device_file(self.device_address, FOE_BUFFER_FILE_NAME)
        smm_error_code_int = int.from_bytes(smm_error_code_bytes, byteorder='little', signed=False)
        return smm_error_code_int

    def read_smm_parameter_check(self):
        """
        Read SMM parameter check
        """
        self.och.read_parameter(self.search_parameter_by_name(smm_pl, "Parameter Check"), 0)
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'Read SMM object Parameter Check failed due to {code}')

        smm_parameter_check_bytes = self.mmw.get_device_file(self.device_address, FOE_BUFFER_FILE_NAME)
        smm_parameter_check_uint = int.from_bytes(smm_parameter_check_bytes, byteorder='little', signed=False)
        return smm_parameter_check_uint

    def read_smm_serial_number(self):
        """
        Read the SMM serial number.
        """
        smm_serial_number = self.read_smm_parameter(self.search_parameter_by_name(smm_pl, "Serial number"))
        return str(smm_serial_number.decode(encoding='UTF-8')) # return serial number in string

    def logoff(self):
        """
        Perform the user logoff.
        """
        self.och.logout()
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'Safe user logins-out failed due to {code}')

    def file_download_login(self, username=USERNAME, password=PASSWORD):
        """
        Transmit the log-in data to the SMM for parameter file download.
        """
        userName = bytes(username, USER_PASS_CODING)
        passWord = bytes(password, USER_PASS_CODING)
        packFormat = endianness + USER_PASS_PATTERN
        login_file_content = struct.pack(packFormat, userName, passWord)
        self.mmw.set_device_file(self.device_address, FOE_BUFFER_FILE_NAME, True, login_file_content)
        self.och.safe_user_login()
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'SMM user "{userName}" login failed due to {code}')

    def change_password(self, old_password, new_password):
        """
        Change existing password to a new password
        """
        oldPassWord = bytes(old_password, USER_PASS_CODING)
        newPassWord = bytes(new_password, USER_PASS_CODING)
        packFormat = endianness + USER_PASS_PATTERN
        change_pass_file_content = struct.pack(packFormat, newPassWord, oldPassWord)
        self.mmw.set_device_file(self.device_address, FOE_BUFFER_FILE_NAME, True, change_pass_file_content)
        self.och.change_password()
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'SMM password change failed due to {code}')

    def software_update_login(self, username=USERNAME, password=PASSWORD):
        """
        Transmit the log-in data to the SMM for software update.
        """
        userName = bytes(username, USER_PASS_CODING)
        passWord = bytes(password, USER_PASS_CODING)
        packFormat = endianness + USER_PASS_PATTERN
        login_file_content = struct.pack(packFormat, userName, passWord)
        self.mmw.set_device_file(self.device_address, FOE_BUFFER_FILE_NAME, True, login_file_content)
        self.och.software_update_login()
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'SMM FW update user "{userName}" login failed due to {code}')

    def parameter_file_transfer(self, param_file_content):
        """
        Transmit new safety parameter data to the SMM.
        """
        self.mmw.set_device_file(self.device_address, FOE_BUFFER_FILE_NAME, True, param_file_content)
        self.och.safety_param_transmit(len(param_file_content))
        passed, code = self.och.check_response()
        if not passed:
            bad_parameter_no = self.read_smm_parameter_check()
            bad_param_name, bad_param_index, bad_param_subindex = self.search_parameter_by_number(parameterListNamed, bad_parameter_no)
            pytest.fail(f'SMM rejected the downloaded file due to unexpected value of the parameter '
                        f'0x{hex(bad_param_index)}:{bad_param_subindex} -> {bad_param_name}.')

    def request_parameters_inverted(self):
        """
        Request parameters for verification (read parameters).
        This command can be used for reading the safety parameters from the drive.
        The safety parameters data will be sent using a changed format (inverted).
        Returns the safety parameters including their current checksum.
        """
        self.och.request_for_verification()
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'Request of parameter file rejected by SMM due to {code}')

        request_file_content = self.mmw.get_device_file(self.device_address, FOE_BUFFER_FILE_NAME)
        return request_file_content

    def verify_parameters(self, verification_bitmask : int):
        """
        Marks the associated bits for parameters to be verified in the transmitted bitmask
        (only bits which belong to a single group and at a maximum all parameters of that group) as verified.
        All bits set mark parameters as verified.
        The length of the bitmask is equal to the number parameters and then extended to the next complete byte.
        The checksum is computed over all parameters verified and the bit-set.
        """
        self.mmw.set_device_file(self.device_address, FOE_BUFFER_FILE_NAME, True, verification_bitmask)
        self.och.verify_parameters()
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'SMM parameter verification via bitmask: 0x{hex(verification_bitmask)} failed due to {code}')

    def get_validation_report(self):
        """
        Request the parameters to be passed back as an ASCII report.
        The received report will save to the flash storage on the drive as a protected file.
        """
        self.och.request_for_validation()
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'Uploading SMM parameter report file failed due to {code}')

        parameter_validation_report = self.mmw.get_device_file(self.device_address, SMM_REPORT_FILE_NAME)
        return parameter_validation_report

    def validate_parameters(self, report_file, username=USERNAME, password=PASSWORD):
        """
        Mark all the parameters as validated by sending the report CRC, date and time, user name and password.
        """
        userName = bytes(username, USER_PASS_CODING)
        passWord = bytes(password, USER_PASS_CODING)
        report_crc = calcCRC32(report_file, len(report_file), 0xFFFFFFFF)
        packFormat = endianness + CRC_PATTERN
        report_crc_bytes = struct.pack(packFormat, report_crc)
        validation_datetime = getTime(False)
        packFormat = endianness + USER_PASS_PATTERN
        user_pass_bytes = struct.pack(packFormat, userName, passWord)
        self.mmw.set_device_file(self.device_address, FOE_BUFFER_FILE_NAME, True, report_crc_bytes +
                                                                                  validation_datetime +
                                                                                  user_pass_bytes)
        self.och.validate_parameters()
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'SMM parameter validation failed due to {code}')

    def start_software_update(self, firmware_file_size):
        """
        Initiate the SMM software update.
        This triggers the erase of the SMM internal flash.
        During this time (~2.5 seconds), the SMM may not respond to messages.
        """
        self.och.configure_software_update(firmware_file_size)
        time.sleep(SMM_REBOOT_DELAY_SEC)
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'Configuring SMM firmware update failed due to {code}')

    def transmit_software_file(self, firmware_file_chunk):
        """
        Transfer a chunk of the firmware file to SMM.
        The maximum file size is 1KB.
        """
        self.mmw.set_device_file(self.device_address, FOE_BUFFER_FILE_NAME, True, firmware_file_chunk)
        self.och.transmit_software_file()
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'Downloading SMM firmware binary failed due to {code}')

    def finalize_software_update(self, firmware_update_crc):
        """
        This finishes the programming of the MCUs. A restart is not performed automatically.
        """
        packFormat = endianness + CRC_PATTERN
        crc_file_content = struct.pack(packFormat, firmware_update_crc)
        self.mmw.set_device_file(self.device_address, FOE_BUFFER_FILE_NAME, True, crc_file_content)
        self.och.finalize_software_update()
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'Finalizing the SMM firmware update via CRC: 0x{hex(crc_file_content)} failed due to {code}')

    def io_failure_acknowledge(self):
        """
        Command SMM to leave the "I/O Failure" state.
        """
        self.och.io_failure_acknowledge()
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'SMM IO failure acknowledge failed due {code}')

    def restart(self):
        """
        Command SMM to restart
        """
        time.sleep(0.02)
        self.och.trigger_restart()
        time.sleep(0.02)
        passed, code = self.och.check_response()
        if not passed:
            pytest.fail(f'The request to restart was rejected by SMM due to {code}')
        time.sleep(SMM_REBOOT_DELAY_SEC)

    def download_parameter_file(self,
                                parameter_file,
                                username=USERNAME,
                                password=PASSWORD,
                                must_validate:bool = False,
                                show_progressbar:bool = False):
        """
        download the parameter file to the SMM.
        """

        smm_lw_version = self.get_smm_launch_wave_version()
        self.logoff()
        self.file_download_login(username, password)

        tx_file_size = len(parameter_file)

        self.parameter_file_transfer(parameter_file)

        request_file_content = self.request_parameters_inverted()

        assert tx_file_size == len(request_file_content), \
                "The length of received parameter file doesn't match to the transferred file. " \
                "{} Bytes received from SMM via a request But {} bytes are expected." \
                .format(len(request_file_content), tx_file_size)

        if smm_lw_version == 1:
            group_list = LW1_Groups_Type.__dict__.items()
        elif smm_lw_version == 2:
            group_list = LW2_Groups_Type.__dict__.items()

        for group_name, group_value in group_list:
            if group_name.startswith("_"):
                continue
            verification_file_content = calcBitmask(parameter_file,
                                                    request_file_content,
                                                    group_value,
                                                    smm_lw_version,
                                                    False)
            self.verify_parameters(verification_file_content)

            if show_progressbar:
                sys.stdout.write('▒')
                sys.stdout.flush()

        if (must_validate):
            parameter_validation_report = self.get_validation_report()
            self.validate_parameters(parameter_validation_report,
                                      username, password)

    def recover_password(self):
        """
        Reset safety password to the default password.
        """
        pass_prefix = "Desepticon"
        serial_number = self.read_smm_serial_number()
        recovered_password = pass_prefix + serial_number[11:15]

        # login with the recovery password
        self.file_download_login(username=USERNAME,
                                 password=recovered_password)

        # change the password to the default password
        self.change_password(old_password=recovered_password,
                            new_password=PASSWORD)

        self.logoff()

    def get_smm_sto_state(self):
        """
        Get the STO status of the SMM.
        """
        statusword_byte_1 = self.od.safety_statusword_byte_1()
        return ((statusword_byte_1 >> 0) & 0x01)

    def get_smm_sos_state(self):
        """
        Get the SOS status of the SMM.
        """
        statusword_byte_1 = self.od.safety_statusword_byte_1()
        return (statusword_byte_1 >> 3) & 0x01

    def get_smm_ss1_state(self):
        """
        Get the SS1 status of the SMM.
        """
        statusword_byte_2 = self.od.safety_statusword_byte_2()
        return (statusword_byte_2 >> 0) & 0x01

    def get_smm_ss2_state(self):
        """
        Get the SS2 status of the SMM.
        """
        statusword_byte_2 = self.od.safety_statusword_byte_2()
        return (statusword_byte_2 >> 1) & 0x01

    def get_smm_sls_1_state(self):
        """
        Get the SLS1 status of the SMM.
        """
        statusword_byte_2 = self.od.safety_statusword_byte_2()
        return (statusword_byte_2 >> 4) & 0x01

    def get_smm_sls_2_state(self):
        """
        Get the SLS2 status of the SMM.
        """
        statusword_byte_2 = self.od.safety_statusword_byte_2()
        return (statusword_byte_2 >> 5) & 0x01

    def get_smm_sls_3_state(self):
        """
        Get the SLS3 status of the SMM.
        """
        statusword_byte_2 = self.od.safety_statusword_byte_2()
        return (statusword_byte_2 >> 6) & 0x01

    def get_smm_sls_4_state(self):
        """
        Get the SLS4 status of the SMM.
        """
        statusword_byte_2 = self.od.safety_statusword_byte_2()
        return (statusword_byte_2 >> 7) & 0x01

    def get_smm_sbc_state(self):
        """
        Get the SBC status of the SMM.
        """
        statusword_byte_3 = self.od.safety_statusword_byte_3()
        return (statusword_byte_3 >> 1) & 0x01

    def get_smm_safe_input_1_state(self):
        """
        Get the Safe Digital 1 status of the SMM.
        """
        statusword_byte_4 = self.od.safety_statusword_byte_4()
        return (statusword_byte_4 >> 0) & 0x01

    def get_smm_safe_input_2_state(self):
        """
        Get the Safe Digital 2 status of the SMM.
        """
        statusword_byte_4 = self.od.safety_statusword_byte_4()
        return (statusword_byte_4 >> 1) & 0x01

    def get_smm_safe_input_3_state(self):
        """
        Get the Safe Digital 3 status of the SMM.
        """
        statusword_byte_4 = self.od.safety_statusword_byte_4()
        return (statusword_byte_4 >> 2) & 0x01

    def get_smm_safe_input_4_state(self):
        """
        Get the Safe Digital 4 status of the SMM.
        """
        statusword_byte_4 = self.od.safety_statusword_byte_4()
        return (statusword_byte_4 >> 3) & 0x01

    def unzip_smm_firmware_package(self, path_to_zip_file :str, fw_type :str='RELEASE'):
        """
        Function to unzip standard SMM firmware deliveries.
        """
        fw_file_size = 0
        fw_file_name = ''
        fw_file_content = []
        csv_file_content = []

        with zipfile.ZipFile(path_to_zip_file, "r", zipfile.ZIP_DEFLATED) as fw_zip:
            list_of_files = fw_zip.infolist()

            for elem in list_of_files:
                if (fw_type == 'DEBUG'):
                    if (re.search(r'DEBUG_Update.*\.bin$', elem.filename)):
                        fw_file_size = elem.file_size
                        fw_file_name = elem.filename
                    if (re.search(r'DEBUG_Update.*\.csv$', elem.filename)):
                        crc_file_name = elem.filename
                elif (fw_type == 'COMMISSIONING'):
                    if (re.search(r'COMMISSIONING_Update.*\.bin$', elem.filename)):
                        fw_file_size = elem.file_size
                        fw_file_name = elem.filename
                    if (re.search(r'COMMISSIONING_Update.*\.csv$', elem.filename)):
                        crc_file_name = elem.filename
                elif (fw_type == 'RELEASE'):
                    if (re.search(r'RELEASE_Update.*\.bin$', elem.filename)):
                        fw_file_size = elem.file_size
                        fw_file_name = elem.filename
                    if (re.search(r'RELEASE_Update.*\.csv$', elem.filename)):
                        crc_file_name = elem.filename
                else:
                    assert False, "The `{}` firmware type not defined.".format(fw_type)

            assert fw_file_name != '', "SMM binary file not found in the `{}` file.".format(path_to_zip_file)
            with fw_zip.open(fw_file_name, 'r') as firmware_file:
                fw_file_content = firmware_file.read()
            firmware_file.close()

            with fw_zip.open(crc_file_name, 'r') as csv_file:
                for line in csv_file.readlines():
                    line_string = line.decode("utf-8")
                    csv_file_content.append(line_string.split(';'))
            csv_file.close()
        fw_zip.close()

        fw_version = csv_file_content[1][0]
        fw_crc = int(csv_file_content[1][3], 16)

        return(fw_file_name,
            fw_file_content,
            fw_file_size,
            fw_crc,
            fw_version)

    def install_smm_firmware(self,
                            path_to_zip_file :str,
                            firmware_type :str = 'RELEASE'):
        """
        Install the SMM firmware.
        """
        smm_fw_version_before_str = self.read_smm_firmware_version()

        (firmware_file_name,
        firmware_file_content,
        firmware_file_size,
        firmware_update_crc,
        binary_fw_version_str) = self.unzip_smm_firmware_package(path_to_zip_file, firmware_type)

        packet_count = int((firmware_file_size + FOE_BUFFER_SIZE -1) / FOE_BUFFER_SIZE)
        last_packet_size = firmware_file_size - ((packet_count-1) * FOE_BUFFER_SIZE)

        self.logoff()
        self.software_update_login()

        self.start_software_update(firmware_file_size)

        packet_size = FOE_BUFFER_SIZE
        for index in range(packet_count):
                if (((index+1) * FOE_BUFFER_SIZE) == firmware_file_size):
                    # Last packet is smaller than the other packets
                    packet_size = last_packet_size
                self.transmit_software_file(firmware_file_content[index * packet_size:(index * packet_size) + packet_size])
        time.sleep(0.7)

        self.finalize_software_update(firmware_update_crc)

        time.sleep(1.7)

        self.restart()

        # check if the firmware version matches
        current_fw_version = self.read_smm_firmware_version()
        if current_fw_version != binary_fw_version_str:
            pytest.fail(f'SMM Firmware version (v{current_fw_version})'
                        f'the version of the binary file (v{binary_fw_version_str})')

    def init_smm_parameter(self):
        """
        Initialize the SMM parameters file and set the default values by the SMM FW version.
        The default values are set in the data dictionary.
        """
        smm_lw = self.get_smm_launch_wave_version()

        # parametrize SMM with default values for the test
        if smm_lw == 1:
            # SMM Launch Wave 1
            parameter_file = SmmLW1ParametersFilePack()
        elif smm_lw == 2:
            # SMM Launch Wave 2
            parameter_file = SmmLW2ParametersFilePack()
        else:
            raise ValueError(f'Unknown SMM Launch Wave: {smm_lw}')

        parameter_file.set_to_default()
        parameter_file.calc_crc()

        return parameter_file

    def convert_biss_freq_to_smm_format(self, drive_biss_freq:int) -> int:
        """
        Convert the drive BISS encoder frequency to SMM format.
        The BISS frequency in drive is in kHz.
        """
        if drive_biss_freq == 1000:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_1000KHZ
        elif drive_biss_freq == 1042:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_1042KHZ
        elif drive_biss_freq == 1087:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_1087KHZ
        elif drive_biss_freq == 1136:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_1136KHZ
        elif drive_biss_freq == 1190:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_1190KHZ
        elif drive_biss_freq == 1250:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_1250KHZ
        elif drive_biss_freq == 1316:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_1316KHZ
        elif drive_biss_freq == 1389:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_1389KHZ
        elif drive_biss_freq == 1471:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_1471KHZ
        elif drive_biss_freq == 1563:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_1563KHZ
        elif drive_biss_freq == 1667:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_1667KHZ
        elif drive_biss_freq == 1786:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_1786KHZ
        elif drive_biss_freq == 1923:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_1923KHZ
        elif drive_biss_freq == 2083:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_2083KHZ
        elif drive_biss_freq == 2273:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_2273KHZ
        elif drive_biss_freq == 2500:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_2500KHZ
        elif drive_biss_freq == 2778:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_2778KHZ
        elif drive_biss_freq == 3125:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_3125KHZ
        elif drive_biss_freq == 3571:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_3571KHZ
        elif drive_biss_freq == 4167:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_4167KHZ
        elif drive_biss_freq == 5000:
            smm_biss_clock_frequency = EncoderClock.ENCODER_CLOCK_5000KHZ
        else:
            pytest.fail(f"Invalid BISS clock frequency {drive_biss_freq} kHz")

        return smm_biss_clock_frequency
