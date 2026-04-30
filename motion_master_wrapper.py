"""Motion Master Curl Wrapper"""

__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

import logging
import requests
import json
from typing import Any
from enum import Enum, unique
import pytest
import time
import math
from urllib.parse import quote

logger = logging.getLogger(__name__)

REQUEST_TIMEOUT_SEC             = 20
PARAMETER_INFO_TIMEOUT_SEC      = 90  # Some devices need >20 s for a full OD scan
OS_COMMAND_REQUEST_TIMEOUT_SEC  = 30
FLASH_FIRMWARE_TIMEOUT_SEC      = 120

# SMM (Safe Motion Module) OS command constants
SMM_OS_COMMAND_ID               = 11
SMM_OS_COMMAND_TIMEOUT_MS       = 100_000
SMM_OS_COMMAND_POLL_INTERVAL_MS = 500
SMM_OS_COMMAND_HTTP_TIMEOUT_SEC = 120
SMM_FOE_BUFFER_FILE_NAME        = "fs-buffer"
SMM_ACT_READ_SMM_PARAMETER      = 13
SMM_PARAM_MCU_SW_VERSION        = 0x0001
SMM_FW_READ_MAX_RETRIES         = 3
SMM_FW_READ_RETRY_DELAY_SEC     = 0.5

class ExceptionSensorConfig(Exception):
    pass

@unique
class EncoderType(Enum):
    HALL_SENSOR = 1
    INCREMENTAL = 2
    A_FORMAT    = 3
    BISS        = 4
    REM_16MT    = 5
    SSI         = 7
    SINCOS      = 9

    @classmethod
    def has_value(cls, value):
        return value in cls._value2member_map_

@unique
class SensorPort(Enum):
    SENSOR_PORT_1 = 1
    SENSOR_PORT_2 = 2
    SENSOR_PORT_3 = 3
    SENSOR_PORT_4 = 4
    SENSOR_PORT_5 = 5

    @classmethod
    def has_value(cls, value):
        return value in cls._value2member_map_

@unique
class EncoderIndex(Enum):
    ENCODER_1 = 1
    ENCODER_2 = 2

    @classmethod
    def has_value(cls, value):
        return value in cls._value2member_map_

class MotionMasterWrapper:
    """Wrapper to simplify interactions with Motion Master API."""

    COGGING_COMPENSATION_RECORDING_MODE = -1
    CYCLIC_SYNC_POSITION_MODE           =  8
    CYCLIC_SYNC_TORQUE_MODE             = 10
    CYCLIC_SYNC_VELOCITY_MODE           =  9
    DIAGNOSTICS_MODE                    = -2
    HOMING_MODE                         =  6
    NO_MODE_ASSIGNED                    =  0
    OPEN_LOOP_FIELD_MODE                = -3
    PROFILE_VELOCITY_MODE               =  3
    PROFILE_POSITION_MODE               =  1
    PROFILE_TORQUE_MODE                 =  4
    SYSTEM_IDENTIFICATION_MODE          = -4


    FAULT                  = "FAULT"
    FAULT_REACTION_ACTIVE  = "FAULT_REACTION_ACTIVE"
    NOT_READY_TO_SWITCH_ON = "NOT_READY_TO_SWITCH_ON"
    OPERATION_ENABLED      = "OPERATION_ENABLED"
    QUICK_STOP_ACTIVE      = "QUICK_STOP_ACTIVE"
    READY_TO_SWITCH_ON     = "READY_TO_SWITCH_ON"
    SWITCHED_ON            = "SWITCHED_ON"
    SWITCH_ON_DISABLED     = "SWITCH_ON_DISABLED"

    def __init__(self):
        """Initialize the MotionMasterWrapper with an empty parameter info cache."""
        self._parameter_info_cache = {}


    def connect_to_device(self, ip: str, master: str):
        """Establish connection to the device."""
        url = f"http://{ip}:63526/api/connect/{master}/"
        logger.info(f"Connecting to device at {url}")
        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)
            response.raise_for_status()  # Raise an exception for bad status codes (4xx or 5xx)
            logger.info("Device connected successfully.")
        except requests.exceptions.HTTPError as e:
            # If a client is already connected, the API returns a 409 Conflict.
            # We can treat this as a successful connection for our purposes.
            if e.response.status_code == 409:
                logger.info("A client is already connected. Continuing with the existing session.")
                return  # Continue as if connection was successful

            try:
                message = e.response.json().get('message', e.response.text)
            except json.JSONDecodeError:
                message = e.response.text
            logger.error(f"Connection failed with status {e.response.status_code}: {message}")
            raise  # Re-raise the exception for other HTTP errors
        except requests.exceptions.RequestException as e:
            logger.error("Connection error: %s", e)
            raise # Re-raise

    def disconnect_from_device(self, ip: str):
        """Disconnect from the device."""
        url = f"http://{ip}:63526/api/disconnect/"
        logger.info(f"Attempting to disconnect client from {url}")
        try:
            response = requests.get(url, timeout=5) # Use a shorter timeout for disconnect
            if response.status_code == 200:
                logger.info("Client disconnected successfully.")
            else:
                try:
                    message = response.json().get('message', 'No message in response.')
                    # This is not a critical error, could be that no client was connected.
                    logger.warning(f"Disconnect request returned status {response.status_code}: {message}")
                except json.JSONDecodeError:
                    logger.warning(f"Disconnect request returned status {response.status_code} with non-JSON response: {response.text}")
        except requests.exceptions.RequestException as e:
            # This is expected if the server is down or no client was connected.
            logger.info(f"Could not disconnect (this is normal if no client was connected): {e}")

    def get_ethercat_state(self, ip: str, device_id: str):
        """
        Retrieves the current EtherCAT network state

        Args:
            ip: Device IP address
            device_id: Device identifier

        Returns:
            The EtherCAT state or None if failed
        """
        url = f"http://{ip}:63526/api/devices/{device_id}/get-ethercat-network-state"
        logger.info(f"Retrieving EtherCAT state from {url}")

        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug("Successfully retrieved EtherCAT state")
                return response.json().get('state')
            else:
                logger.error(f"Failed with error: {response.json().get('message')}")
        except requests.exceptions.RequestException as e:
            logger.error(f"Connection error: {e}")

    def set_ethercat_state(self, ip: str, device_id: str, ethercatstate):
        """
        """
        url = f"http://{ip}:63526/api/devices/{device_id}/set-ethercat-network-state/{ethercatstate}"
        logger.info(f"Setting EtherCAT state to {ethercatstate} from {url}")
        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug("EtherCAT network state was set successfully.")
                return True
            else:
                logger.error(f"Failed with error: {response.json().get('message')}")
                return False
        except requests.exceptions.RequestException as e:
            logger.error(f"Connection error: {e}")
            return False



    def set_mode_of_operation(self, ip: str, device_id: str, mode: int):
        """Set the mode of operation for the device.
            COGGING_COMPENSATION_RECORDING_MODE: -1, CYCLIC_SYNC_OUTPUT_POSITION_MODE: -108
            CYCLIC_SYNC_OUTPUT_TORQUE_MODE: -110, CYCLIC_SYNC_OUTPUT_VELOCITY_MODE: -109
            CYCLIC_SYNC_POSITION_MODE: 8, CYCLIC_SYNC_TORQUE_MODE: 10, PROFILE_TORQUE_MODE: 4
            CYCLIC_SYNC_VELOCITY_MODE: 9, DIAGNOSTICS_MODE: -2, HOMING_MODE: 6, NO_MODE_ASSIGNED: 0
            OPEN_LOOP_FIELD_MODE: -3, PROFILE_OUTPUT_POSITION_MODE: -101, PROFILE_VELOCITY_MODE: 3
            PROFILE_OUTPUT_VELOCITY_MODE: -103, PROFILE_POSITION_MODE: 1, SYSTEM_IDENTIFICATION_MODE: -4
        """
        url = f"http://{ip}:63526/api/devices/{device_id}/set-modes-of-operation/{mode}"

        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug(f"Device {device_id} mode set to {mode}.")
            else:
                logger.error(f"Failed with error: {response.json().get('message')}")
        except requests.exceptions.RequestException as e:
            logger.error(f"Error setting mode for device {device_id}: {e}")


    def get_device_version(self, ip: str):
        """Retrieve the device's version."""
        url = f"http://{ip}:63526/api/version"

        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug("Device version retrieved.")
                return response.json()
            else:
                logger.error(f"Failed with error: {response.json().get('message')}")
            return None
        except requests.exceptions.RequestException as e:
            logger.error("Version retrieval error: %s", e)
            return None

    def get_system_version(self, ip: str):
        """Retrieve the system's version."""
        url = f"http://{ip}:63526/api/system-version"

        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug("System version retrieved.")
                return response.json()
            else:
                logger.error("Failed to retrieve system version. Status Code: %s", response.status_code)
            return None
        except requests.exceptions.RequestException as e:
            logger.error("System version retrieval error: %s", e)
            return None

    def get_devices(self, ip: str):
        """Retrieve a list of devices connected."""
        url = f"http://{ip}:63526/api/devices"

        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)
            response.raise_for_status()  # Raise an HTTPError for bad responses (4xx or 5xx)

            devices_data = response.json()
            logger.debug("Devices retrieved successfully.")

            return [
                {"id": device.get("id"),"address":device.get("deviceAddress"), "position":device.get("position"),
                 "name": device.get("hardwareDescription", {}).get("device", {}).get("name"),
                 "key_id": device.get("hardwareDescription", {}).get("device", {}).get("keyId"),
                 "hardware_id": device.get("hardwareDescription", {}).get("device", {}).get("id"),
                 "serial_number": device.get("hardwareDescription", {}).get("device", {}).get("serialNumber"),
                 "hardware_version": device.get("hardwareDescription", {}).get("device", {}).get("version")}
                for device in devices_data
            ]
        except requests.exceptions.HTTPError as e:
            # Handle HTTP errors (e.g., 404, 500) specifically
            try:
                error_message = e.response.json().get('message', e.response.text)
            except json.JSONDecodeError:
                error_message = e.response.text
            logger.error(f"Failed to retrieve devices. HTTP Status: {e.response.status_code}. Error: {error_message}")
            return None
        except json.JSONDecodeError:
            logger.error(f"Failed to parse JSON response from devices API. Response: {response.text}")
            return None
        except requests.exceptions.RequestException as e:
            logger.error("Devices retrieval error (network issue): %s", e)
            return None

    def get_device_files(self, ip: str, device_id: str):
        """Retrieve the files for a specific device."""
        url = f"http://{ip}:63526/api/devices/{device_id}/files"

        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug("Files retrieved successfully.")
                return response.json()
            else:
                logger.error(f"Failed with error: {response.json().get('message')}")
            return None
        except requests.exceptions.RequestException as e:
            logger.error("Files retrieval error: %s", e)
            return None

    def get_device_file(self, ip: str, device_id: str, file_name: str):
        """Retrieve content of a specific file."""
        url = f"http://{ip}:63526/api/devices/{device_id}/files/{quote(file_name)}"

        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug(f"File {file_name} retrieved successfully.")
                return response.content
            else:
                logger.error(f"Failed with error: {response.json().get('message')}")
            return None
        except requests.exceptions.RequestException as e:
            logger.error("File retrieval error: %s", e)
            return None

    def set_device_file(self, ip: str, device_id: str, file_name: str, data: bytes, unlock=True):
        """Write a file to a device."""
        url = f"http://{ip}:63526/api/devices/{device_id}/files/{quote(file_name)}"
        headers = {'accept': '*/*', 'Content-Type': 'application/octet-stream'}

        if unlock:
            self.unlock_device_files(ip, device_id)

        try:
            response = requests.put(url, headers=headers, data=data, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug(f"File {file_name} written successfully.")
            else:
                logger.error(f"Writing to file {file_name} failed with error: {response.json().get('message')}")
        except requests.exceptions.RequestException as e:
            logger.error(f"File write error: {e}")


    def unlock_device_files(self, ip: str, device_id: str):
        """Unlock the files of a device."""
        url = f"http://{ip}:63526/api/devices/{device_id}/files/unlock"

        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug(f"Files unlocked for device {device_id}.")
            else:
                logger.error(f"Unlocking files failed with error: {response.json().get('message')}")
        except requests.exceptions.RequestException as e:
            logger.error(f"Files unlock error: {e}")

    def delete_file(self, ip: str, device_id: str, file_name: str, unlock=True):
        """Delete a specific file from the device."""
        url = f"http://{ip}:63526/api/devices/{device_id}/files/{quote(file_name)}"
        headers = {'accept': '*/*'}

        if unlock:
            self.unlock_device_files(ip, device_id)

        try:
            response = requests.delete(url, headers=headers, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug(f"File {file_name} deleted successfully.")
            else:
                logger.error(f"Deleting file {file_name} failed with error: {response.json().get('message')}")
        except requests.exceptions.RequestException as e:
            logger.error(f"File delete error: {e}")



    def reset_fault(self, ip: str, device_id: str):
        """Reset a fault on the device."""
        url = f"http://{ip}:63526/api/devices/{device_id}/reset-fault"

        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug(f"Fault reset for device {device_id}.")
            else:
                logger.error(f"Fault reset for device {device_id} failed with error: {response.json().get('message')}")
        except requests.exceptions.RequestException as e:
            logger.error("Fault reset error: %s", e)

    def read_object(self, ip: str, device_id: str, index: int, subindex: int):
        """Read object data from the device."""
        index    = "0x{:04x}".format(index)
        subindex = "0x{:02x}".format(subindex)
        url = f"http://{ip}:63526/api/devices/{device_id}/upload/{index}/{subindex}?load-from-cache=false"

        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug(f"Data retrieved for device {device_id}, index {index}, subindex {subindex}.")

                # Decode the byte string and parse the JSON
                response_data = response.content.decode('utf-8')  # Decode from bytes to string
                parsed_data = json.loads(response_data)  # Parse the string to JSON

                # Now you can access the value like this
                value = parsed_data.get("value")

                if value is not None:
                    return value
                else:
                    logger.error("Value not found in the response.")
                    return None
            else:
                logger.error(f"Data read for device {device_id} failed with error: {response.json().get('message')}")
            return None
        except requests.exceptions.RequestException as e:
            logger.error("Data read error: %s", e)
            return None

    def get_parameter_info(self, ip: str, device_id: str, use_cache: bool = True):
        """Retrieve parameter info from the device.
        
        Args:
            ip: The IP address of the device.
            device_id: The device identifier.
            use_cache: If True, return cached data if available. Set to False to force refresh.
        
        Returns:
            The parameter info data or None if retrieval failed.
        """
        cache_key = f"{ip}:{device_id}"
        
        # Return cached data if available and caching is enabled
        if use_cache and cache_key in self._parameter_info_cache:
            logger.debug(f"Using cached parameter info for device {device_id}.")
            return self._parameter_info_cache[cache_key]
        
        url = f"http://{ip}:63526/api/devices/{device_id}/parameter-info?request-timeout={PARAMETER_INFO_TIMEOUT_SEC}"

        try:
            # Send GET request to the API
            response = requests.get(url, timeout=PARAMETER_INFO_TIMEOUT_SEC)

            # Check if the request was successful
            if response.status_code == 200:
                logger.debug(f"Parameter info retrieved for device {device_id}.")

                # Decode the response content
                response_data = response.content.decode('utf-8')  # Decode from bytes to string
                parsed_data = json.loads(response_data)  # Parse the string to JSON

                # Cache the result
                self._parameter_info_cache[cache_key] = parsed_data

                # Return the parsed data (or you can return any specific part of it, like the 'value' field)
                return parsed_data
            else:
                logger.error(f"Parameter info retrieval for device {device_id} failed with error: {response.json().get('message')}")
            return None
        except requests.exceptions.RequestException as e:
            logger.error(f"Error while retrieving parameter info: {e}")
            return None
    
    def clear_parameter_info_cache(self, ip: str = None, device_id: str = None):
        """Clear the parameter info cache.
        
        Args:
            ip: If provided with device_id, clear only that device's cache.
            device_id: If provided with ip, clear only that device's cache.
            If neither provided, clear entire cache. 
        """
        if ip and device_id:
            cache_key = f"{ip}:{device_id}"
            if cache_key in self._parameter_info_cache:
                del self._parameter_info_cache[cache_key]
                logger.debug(f"Cleared parameter info cache for device {device_id}.")
        else:
            self._parameter_info_cache.clear()
            logger.debug("Cleared all parameter info cache.")

    def get_parameter_info_by_index(self,ip, device_id, index, subindex):
        """
        Filters and returns the parameter data matching the given index and subindex from the response.
        :return: The parameter data matching the index and subindex, or None if not found.
        """
        response_data = self.get_parameter_info(ip, device_id)
        if response_data is None:
            return None
        for param in response_data:
            if param['index'] == index and param['subindex'] == subindex:
                # Return only the specific values
                return (param['valueType'], param['readAccess'], param['writeAccess'])
        return None  # Return None if no match is found

    def write_object(self, ip: str, device_id: str, index: int, subindex: int, value: Any):
        """Write object data to the device."""
        index = "0x{:04x}".format(index)
        subindex = "0x{:02x}".format(subindex)
        url = f"http://{ip}:63526/api/devices/{device_id}/download/{index}/{subindex}/{value}"

        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)

            if response.status_code == 200:
                logger.debug(f"Writing data for device {device_id}, index {index}, subindex {subindex}.")
            else:
                logger.error(f"Writing data for device {device_id} failed with error: {response.json().get('message')}")
        except requests.exceptions.RequestException as e:
            logger.error("Write object error: %s", e)

    def get_multi_device_parameter_values(self, ip, request_list):
        """
        Return the values of multiple parameters for multiple devices.
        This is a helper to mimic the behavior of the bindings-based wrapper,
        but it works by calling read_object in a loop.
        """
        response_list = []
        for device_id, parameter_list in request_list:
            parameter_values = []
            for index, subindex in parameter_list:
                value = self.read_object(ip, device_id, index, subindex)
                # The other wrapper returns a tuple (index, subindex, value).
                # Let's mimic that.
                parameter_values.append((index, subindex, value))
            response_list.append((device_id, parameter_values))
        return response_list

    def run_os_command(self, ip: str, device_id: str, command,  allow_redirects = True):
        # Define the URL with the provided device_id
        # command-timeout is in milliseconds (as expected by the Motion Master API)
        command_timeout_ms = OS_COMMAND_REQUEST_TIMEOUT_SEC * 1000
        url = f"http://{ip}:63526/api/devices/{device_id}/run-os-command?command={command}&command-timeout={command_timeout_ms}&response-polling-interval=1000"

        try:
            # HTTP timeout must be longer than the command timeout to allow the server to respond
            http_timeout = OS_COMMAND_REQUEST_TIMEOUT_SEC + 10
            response = requests.post(url, timeout=http_timeout, allow_redirects=allow_redirects)

            # Check if the request was successful
            if response.status_code == 200:
                logger.debug(f"Device {device_id} run_os_command {command}. run successfully")
                return response.json()
            else:
                try:
                    body = response.json()
                    msg = body.get('message') or body
                except Exception:
                    msg = response.text
                logger.error(
                    f"Device {device_id} run_os_command '{command}' failed "
                    f"(HTTP {response.status_code}): {msg}"
                )
                return {f"Running Os command on device {device_id} failed with error: {msg}"}
        except Exception as e:
            return {"error": f"An error occurred: {str(e)}"}

    def set_device_state(self, ip: str, device_id: str, state: str):
        """
        Transition device to a specific state. Possible CIA402 states are:
        FAULT, FAULT_REACTION_ACTIVE, NOT_READY_TO_SWITCH_ON, OPERATION_ENABLED,
        QUICK_STOP_ACTIVE, READY_TO_SWITCH_ON, SWITCHED_ON, SWITCH_ON_DISABLED.
        """
        url = f"http://{ip}:63526/api/devices/{device_id}/transition-to-cia402-state/{state}"

        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug(f"Device {device_id} transitioned to state {state}.")
            else:
                logger.error(f"Setting device {device_id} state to {state} failed with error: {response.json().get('message')}")
        except requests.exceptions.RequestException as e:
            logger.error("Transition device state error: %s", e)

    def get_device_state(self, ip: str, device_id: str):
        """
        Retrieve the current CIA402 state of the device.
        FAULT, FAULT_REACTION_ACTIVE, NOT_READY_TO_SWITCH_ON, OPERATION_ENABLED,
        QUICK_STOP_ACTIVE, READY_TO_SWITCH_ON, SWITCHED_ON, SWITCH_ON_DISABLED.
        """

        url = f"http://{ip}:63526/api/devices/{device_id}/cia402-state"

        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug(f"Device {device_id} CIA402 state retrieved successfully.")
                return response.json().get('state')  # Default to None if 'state' is not in the response
            else:
                logger.error(f"Getting device {device_id} state failed with error: {response.json().get('message')}")
            return None
        except requests.exceptions.RequestException as e:
            logger.error(f"Error retrieving CIA402 state for device {device_id}: {e}")
            raise

    def set_mode_of_operation(self, ip: str, device_id: str, mode: int):
        """Set the mode of operation for the device.
            COGGING_COMPENSATION_RECORDING_MODE: -1, CYCLIC_SYNC_OUTPUT_POSITION_MODE: -108
            CYCLIC_SYNC_OUTPUT_TORQUE_MODE: -110, CYCLIC_SYNC_OUTPUT_VELOCITY_MODE: -109
            CYCLIC_SYNC_POSITION_MODE: 8, CYCLIC_SYNC_TORQUE_MODE: 10, PROFILE_TORQUE_MODE: 4
            CYCLIC_SYNC_VELOCITY_MODE: 9, DIAGNOSTICS_MODE: -2, HOMING_MODE: 6, NO_MODE_ASSIGNED: 0
            OPEN_LOOP_FIELD_MODE: -3, PROFILE_OUTPUT_POSITION_MODE: -101, PROFILE_VELOCITY_MODE: 3
            PROFILE_OUTPUT_VELOCITY_MODE: -103, PROFILE_POSITION_MODE: 1, SYSTEM_IDENTIFICATION_MODE: -4
        """
        url = f"http://{ip}:63526/api/devices/{device_id}/set-modes-of-operation/{mode}"

        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug(f"Device {device_id} mode set to {mode}.")
            else:
                logger.error(f"Setting device {device_id} mode of operation to {mode} failed with error: {response.json().get('message')}")
        except requests.exceptions.RequestException as e:
            logger.error(f"Error setting mode for device {device_id}: {e}")

    def reload_drive_configuration(self, device_ip, device_id):
        """Do transition 2 to reload drive configuration.

        This will trigger the drive to read the Object dictionary to see if some value changed.
        Some objects don't need this because they are updated continuously.
        """

        # Transition to ready to switch on
        self.write_object(device_ip, device_id, 0x6040, 0, 6)
        self.write_object(device_ip, device_id, 0x6040, 0, 0)
        # Reset Fault
        if self.has_fault(device_ip, device_id):
            self.reset_fault(device_ip, device_id)

    def load_configuration(self, device_ip: str, device_id:str , data: bytes):
        """
        Load the configuration on the device with the given address.
        """

        url = f"http://{device_ip}:63526/api/devices/{device_id}/load-config?refresh=true"
        headers = {'accept': '*/*', 'Content-Type': 'application/octet-stream'}

        try:
            response = requests.put(url, headers=headers, data=data, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug("Loaded configuration on Device %s successfully.", device_id)
            elif response.status_code == 400:
                logger.error("Loading configuration failed. Device %s not connected.", device_id)
            else:
                logger.error("Loading configuration failed. Status Code: %s", response.status_code)
        except requests.exceptions.RequestException as e:
            logger.error("Configuration loading error for device %s: %s", device_id, e)

    def restore_all_default_parameters(self, device_ip, device_id):
        '''
        Trigger drive to restore all default parameters for the device with the given address to the factory settings.
        The drive try to load the `.factory_config`, `config.csv`, and `.assembly_config` files from the flash memory
        in the order of `.factory_config`, `config.csv`, and `.assembly_config`.
        '''
        self.write_object(device_ip, device_id, 0x1011, 1, 0x64616f6c)

        time.sleep(2)
        for i in range(10):
            # Wait for the drive to load parameters files from the flash memory
            if self.read_object(device_ip, device_id, 0x1011, 1) == 1:
                return 1
            time.sleep(0.5)

        pytest.fail(f"Unable to restore parameter values")

    def has_fault(self, device_ip, device_id):
        """
        Check if the device has a fault, including 'IvldPara' even if the fault bit is not set.
        """
        error_status = self.read_object(device_ip, device_id, 0x203F, 1)
        fault_bit = (self.read_object(device_ip, device_id, 0x6041, 0) >> 3) & 1

        # Detect 'IvldPara' fault explicitly
        if error_status == 'IvldPara':
            return 1
        # Otherwise, require both error and fault bit
        if error_status != 'NoFault ' and fault_bit:
            return 1
        return 0

    def has_warning(self, device_ip, device_id):
        """
        Check if the device has a warning.
        """

        # Read the warning status of the device from object 0x203F (index 0x203F, subindex 1)
        warning_status = self.read_object(device_ip, device_id, 0x203F, 1)

        # If the warning status is not 'NoFault ', it means there's a warning
        if warning_status != 'NoFault ':
            return 1
        else:
            return 0
    def has_internal_limit_active(self, device_ip, device_id):
        """
        Check if the device has a Internal limit Active.
        """
        # Read the error status of the device from object 0x203F (index 0x203F, subindex 1)
        error_status = self.read_object(device_ip, device_id, 0x203F, 1)

        # Read the fault bit (bit 3 of the object 0x6041, subindex 0) and check if it is set
        fault_bit = (self.read_object(device_ip, device_id, 0x6041, 0) >> 11) & 1

        # If there's an error and the fault bit is set, return 1 (indicating fault)
        if error_status != 'NoFault ' and fault_bit:
            return 1
        else:
            return 0

    def has_brake(self, device_ip, device_id):
        """
        Check if the device has an automated brake configured.

        Reads the brake release strategy from OD 0x2004:4:
          0 = Manual / no automated brake (indistinguishable without hardware)
          1 = Clutch Style Brake
          2 = Pin Brake

        Returns True only when a non-zero brake mode is stored in the device
        configuration (i.e. mode 1 or 2).  A device with no brake hardware
        and a device left in Manual mode (0) both return False.
        """
        brake_mode = self.read_object(device_ip, device_id, 0x2004, 4)
        return brake_mode != 0

    def is_target_bit_high(self, device_ip, device_id):

        # Read the status word from the device (this word indicates various status flags)
        status_word = self.read_object(device_ip, device_id, 0x6041, 0)

        # Extract the "target reached" bit (bit 10 in the status word)
        target_reached = (status_word >> 10) & 0x01  # Mask to get the 10th bit

        return target_reached

    def error_report(self, device_ip, device_id):
        """
        Check if the device has a fault.
        """

        # Read the error status of the device from object 0x203F (index 0x203F, subindex 1)
        return  self.read_object(device_ip, device_id, 0x203F, 1)


    def get_si_unit_scaling_factor(self, device_ip, device_id) -> float:
        """Calculates SI_unit_velocity factor based on the SI unit velocity prefix"""

        si_unit_velocity =  self.read_object(device_ip, device_id, 0x60A9, 0)

        if si_unit_velocity   == 11814656:    # RPM
            return 1
        elif si_unit_velocity == 4290004736:  # 0.1 RPM
            return 10
        elif si_unit_velocity == 4273227520:  # 0.01 RPM
            return 100
        elif si_unit_velocity == 4256450304:  # 0.001 RPM
            return 1000
        elif si_unit_velocity == 11797248:    # RPS
            return (1 / 60)
        elif si_unit_velocity == 4289987328:  # 0.1 RPS
            return (10 / 60)
        elif si_unit_velocity == 4273210112:  # 0.01 RPS
            return (100 / 60)
        elif si_unit_velocity == 4256432896:  # 0.001 RPS
            return (1000 / 60)

    def get_gear_ratio_factor(self, device_ip, device_id):
        """ Calculate the gear ratio factor"""

        gear_ratio   = self.read_object(device_ip, device_id, 0x6091, 1)  # Gear ratio: motor rev
        gear_ratio //= self.read_object(device_ip, device_id, 0x6091, 2)  # Gear ratio: shaft rev
        return gear_ratio

    def get_encoder_config_object(self, encoder_index) -> int:
        """Get the encoder configuration object corresponding to a particular encoder index."""

        if not EncoderIndex.has_value(encoder_index):
            raise ExceptionSensorConfig(f"{encoder_index} is not a valid encoder index.")
        if encoder_index == EncoderIndex.ENCODER_1.value:
            return 0x2110
        else:
            return 0x2112

    def is_encoder_enabled(self, device_ip, device_id, encoder_index) -> bool:
        """Check whether a particular encoder is enabled."""

        encoder_config_object = self.get_encoder_config_object(encoder_index)
        sensor_port  = self.read_object(device_ip, device_id, encoder_config_object, 1)
        encoder_type = self.read_object(device_ip, device_id, encoder_config_object, 2)

        if SensorPort.has_value(sensor_port) and EncoderType.has_value(encoder_type):
            return True
        else:
            return False

    def get_encoder_indexes_by_frame(self, device_ip, device_id):
        """ Gets the indexes of the configured encoders"""

        # Get encoder config object of the commutation encoder
        motor_shaft_encoder_index = self.read_object(device_ip, device_id, 0x2010, 12)

        if not self.is_encoder_enabled(device_ip, device_id, motor_shaft_encoder_index):
            pytest.fail("Torque controller encoder is not enabled")

        # Check if another encoder is enabled, and get its config object
        if motor_shaft_encoder_index == EncoderIndex.ENCODER_1.value:
            drive_shaft_encoder_index = EncoderIndex.ENCODER_2.value
        else:
            drive_shaft_encoder_index = EncoderIndex.ENCODER_1.value

        if not self.is_encoder_enabled(device_ip, device_id, drive_shaft_encoder_index):
            drive_shaft_encoder_index = None

        return motor_shaft_encoder_index, drive_shaft_encoder_index

    def get_gear_ratio(self, device_ip, device_id):

        """
        Calculates the scale factor between motor and output shaft.
        Differnent encoder configurations and gear ratio values can be checked in
        """

        position_control_encoder_index = self.read_object(device_ip, device_id, 0x2012, 9)
        velocity_control_encoder_index = self.read_object(device_ip, device_id, 0x2011, 5)
        commutation_encoder_index      = self.read_object(device_ip, device_id, 0x2010, 12)

        gear_ratio       = 1
        tachometer_ratio = 1
        scale_between_motor_and_output_shaft = 1

        # Check the relation between position and commutation encoder
        # Note that position encoder defines the output shaft
        if not self.is_encoder_enabled(device_ip, device_id, position_control_encoder_index) or \
            position_control_encoder_index == commutation_encoder_index:
            gear_ratio = 1
        else:
            gear_ratio = self.get_gear_ratio_factor(device_ip, device_id)

        # Check the relation between velocity and commutation encoder
        if self.is_encoder_enabled(device_ip, device_id, velocity_control_encoder_index) and \
            velocity_control_encoder_index != commutation_encoder_index:
            tachometer_ratio = self.get_gear_ratio_factor(device_ip, device_id)
        else:
            tachometer_ratio = 1

        # Set tachometer ratio to 1 for encoder configuration 4 (check the following document)
        if self.is_encoder_enabled(device_ip, device_id, position_control_encoder_index) and \
            position_control_encoder_index == commutation_encoder_index and tachometer_ratio != 1:
            tachometer_ratio = 1

        if gear_ratio == 1 and tachometer_ratio != gear_ratio:
            scale_between_motor_and_output_shaft = tachometer_ratio
        else:
            scale_between_motor_and_output_shaft = gear_ratio

        return scale_between_motor_and_output_shaft

    def set_current_position(self,device_ip, device_id, desired_position):
        """Set the current position to desired_position (with home offset)"""

        # Get encoder resolution
        position_encoder_config_object = self.get_encoder_config_object(1)
        resolution = self.read_object(device_ip, device_id, position_encoder_config_object, 3)

        # Make sure motor is not turning
        # Allow 30s to stop the motor to account for slow stopping speed
        timeout_seconds = time.time() + 30
        old_position = self.read_object(device_ip, device_id, 0x6064, 0)

        while True:
            time.sleep(0.5000)
            current_position = self.read_object(device_ip, device_id, 0x6064, 0)
            if math.isclose(old_position, current_position, abs_tol=max(20, 0.01*resolution)):
                break
            else:
                if time.time() > timeout_seconds:
                    pytest.fail("Motor is still turning ({} -> {} in the last 0.5 seconds).".format(
                        current_position, self.read_object(device_ip, device_id, 0x6064, 0)))

        # Read home offset
        home_offset = self.read_object(device_ip, device_id, 0x607C, 0)

        new_home_offset = home_offset - old_position + desired_position

        # Set Home offset using current position and home offset
        self.write_object(device_ip, device_id, 0x607C, 0,new_home_offset)

        # Reload the drive configuration after setting the new I2T parameters
        self.reload_drive_configuration(device_ip, device_id)

    def pp_start_next_position_now(self, device_ip, device_id):
        """
        Start next position in the profile.
        """
        control_word = self.read_object(device_ip, device_id, 0x6040, 0)

        # This mask will set bits 5 and 4 to 1 we need that for profiler
        control_word = control_word | (1 << 5 | 1 << 4)

        self.write_object(device_ip, device_id, 0x6040, 0, control_word)

    def start_device_firmware_installation(self, device_ip, device_id, firmware_file: bytes, skip_Sii_installation: bool, last_device_to_flash: bool):
        """Install device firmware."""

        url = f"http://{device_ip}:63526/api/devices/{device_id}/start-firmware-installation?skip-sii-installation={skip_Sii_installation}"

        try:
            # Read and send the firmware file as binary data
            response = requests.post(url,
                                    headers={"Content-Type": "application/octet-stream"},
                                    data=firmware_file,
                                    timeout=FLASH_FIRMWARE_TIMEOUT_SEC) # Pass the file object directly for streaming

            response.raise_for_status()  # Raise HTTPError for bad responses (4xx or 5xx)

            # This code now only executes on a successful (2xx) response.
            logger.debug("Device %s firmware installation started.", device_id)
            # Print the API response
            print("\nFirmware installation initiated successfully!")
            print("Response Status Code:", response.status_code)
            try:
                print("Response Body:", response.json()) # Assuming the API returns JSON
            except json.JSONDecodeError:
                print("Response Body: (No JSON, device may have restarted after successful installation)")

        except requests.exceptions.HTTPError as e:
            if e.response.status_code == 400:
                logger.error("Firmware installation failed for device %s (Bad Request - not connected?): %s", device_id, e.response.text)
            else:
                logger.error("Firmware installation failed for device %s with HTTP error: %s", device_id, e)
        except requests.exceptions.RequestException as e:
            logger.error("Firmware installation error: %s", e)

    def get_ethercat_network_state(self, device_ip: str, device_id: str):
        """Retrieve the EtherCAT network state."""
        url = f"http://{device_ip}:63526/api/devices/{device_id}/get-ethercat-network-state"

        try:
            response = requests.get(url, timeout=REQUEST_TIMEOUT_SEC)

            if response.status_code == 200:
                logger.debug("EtherCAT network state retrieved successfully.")

                # Decode the byte string and parse the JSON
                response_data = response.content.decode('utf-8')  # Decode from bytes to string
                parsed_data = json.loads(response_data)  # Parse the string to JSON

                # Now you can access the value like this
                value = parsed_data.get("state")
                drive_state = None

                if value is not None:
                    if value == 1:
                        drive_state = 'INIT'

                    elif value == 2:
                        drive_state = 'PREOP'

                    elif value == 3:
                        drive_state = 'BOOT'

                    elif value == 4:
                        drive_state = 'SAFEOP'

                    elif value == 5:
                        drive_state = 'OP'

                    else:
                        drive_state = 'UNSPECIFIED'

                return drive_state

            elif response.status_code == 400:
                logger.error("EtherCAT network state unavailable. Device not connected.")
            else:
                logger.error(f"Failed to retrieve EtherCAT network state. Status Code: {response.status_code}")
            return None
        except requests.exceptions.RequestException as e:
            logger.error(f"EtherCAT network state retrieval error: {e}")
            return None

    def set_ethercat_network_state(self, device_ip: str, device_id: str, state: str):
        """Set the EtherCAT network state."""
        url = f"http://{device_ip}:63526/api/devices/{device_id}/set-ethercat-network-state/{state}"

        try:
            response = requests.get(url, json={"state": state}, timeout=REQUEST_TIMEOUT_SEC)
            if response.status_code == 200:
                logger.debug("EtherCAT network state set successfully.")
            elif response.status_code == 400:
                logger.error("Failed to set EtherCAT network state. Device not connected.")
            else:
                logger.error(f"Failed to set EtherCAT network state. Status Code: {response.status_code}")
        except requests.exceptions.RequestException as e:
            logger.error(f"Error setting EtherCAT network state: {e}")

    def start_collection(self, topic_name: str, device_ip: str, device_id: str, parameter_list: list, sampling_rate_us: int):
        """Start polling-based data collection via HTTP API.

        Spawns a background thread that periodically reads the requested
        parameters using the existing ``read_object`` endpoint.

        Parameters
        ----------
        topic_name : str
            Unique identifier for this collection.
        device_ip : str
            Device IP address.
        device_id : str
            Device ID.
        parameter_list : list
            List of (index, subindex) tuples to sample.
        sampling_rate_us : int
            Desired sampling interval in microseconds.
        """
        import threading

        if not hasattr(self, '_collections'):
            self._collections = {}
        if not hasattr(self, '_collection_threads'):
            self._collection_threads = {}

        # Initialise collection storage
        collection_data = {}
        for param in parameter_list:
            hex_key = f"{param[0]:x}:{param[1]}"
            collection_data[hex_key] = []
        collection_data['time'] = []
        self._collections[topic_name] = collection_data

        stop_event = threading.Event()
        sampling_period_s = max(sampling_rate_us / 1e6, 0.005)  # floor at 5 ms

        def _poll():
            import time as _time
            t0 = _time.monotonic()
            while not stop_event.is_set():
                try:
                    for param in parameter_list:
                        value = self.read_object(device_ip, device_id, param[0], param[1])
                        hex_key = f"{param[0]:x}:{param[1]}"
                        collection_data[hex_key].append(value)
                    collection_data['time'].append(_time.monotonic() - t0)
                except Exception:
                    pass  # skip failed reads
                stop_event.wait(sampling_period_s)

        thread = threading.Thread(target=_poll, daemon=True)
        thread.start()
        self._collection_threads[topic_name] = (thread, stop_event)
        logger.debug(f"Started polling collection '{topic_name}' every {sampling_period_s:.3f}s")

    def stop_collection(self, topic_name: str):
        """Stop a running polling collection."""
        if not hasattr(self, '_collection_threads'):
            return
        entry = self._collection_threads.pop(topic_name, None)
        if entry:
            thread, stop_event = entry
            stop_event.set()
            thread.join(timeout=3.0)
        logger.debug(f"Stopped collection '{topic_name}'")

    def retrieve_collection(self, topic_name: str) -> dict:
        """Return the data gathered by a polling collection."""
        if not hasattr(self, '_collections'):
            self._collections = {}
        return self._collections.get(topic_name, {})

    def clear_collection(self, topic_name: str):
        """Remove stored collection data."""
        if hasattr(self, '_collections') and topic_name in self._collections:
            del self._collections[topic_name]

    # ------------------------------------------------------------------ #
    #  SMM (Safe Motion Module) helpers                                   #
    # ------------------------------------------------------------------ #
    def run_smm_os_command(self, ip: str, device_id: str, action: int,
                           b2: int = 0, b3: int = 0, b4: int = 0,
                           b5: int = 0, b6: int = 0, b7: int = 0) -> dict:
        """Execute an SMM OS command with an extended timeout.

        Sends OS command 11 (SMM commands) with the given sub-action and
        data bytes.  Uses a 100 s command-timeout suitable for SMM
        operations that involve SPI communication with the safety MCU.

        Parameters
        ----------
        ip : str
            Motion Master IP address.
        device_id : str
            Device identifier.
        action : int
            SMM sub-action code.
        b2 .. b7 : int
            Additional data bytes (default 0).

        Returns
        -------
        dict
            JSON response from the Motion Master API.

        Raises
        ------
        RuntimeError
            If the HTTP request fails or returns a non-200 status.
        """
        command = f"{SMM_OS_COMMAND_ID}, {action}, {b2}, {b3}, {b4}, {b5}, {b6}, {b7}"
        url = (
            f"http://{ip}:63526/api/devices/{device_id}/run-os-command"
            f"?command={command}"
            f"&command-timeout={SMM_OS_COMMAND_TIMEOUT_MS}"
            f"&response-polling-interval={SMM_OS_COMMAND_POLL_INTERVAL_MS}"
        )
        try:
            response = requests.post(url, timeout=SMM_OS_COMMAND_HTTP_TIMEOUT_SEC)
        except requests.exceptions.RequestException as e:
            raise RuntimeError(f"SMM OS command (action={action}) HTTP error: {e}")

        if response.status_code != 200:
            msg = (
                response.json().get('message', response.text)
                if response.text else str(response.status_code)
            )
            raise RuntimeError(f"SMM OS command (action={action}) failed: {msg}")

        result = response.json()
        logger.debug(f"SMM OS command (action={action}): response={result}")
        return result

    def read_smm_firmware_version(self, ip: str, device_id: str) -> str:
        """Read the SMM MCU firmware version with retry logic.

        Issues OS command 11 / sub-action 13 to read parameter 0x0001,
        then retrieves the two-byte result from the FoE buffer.

        Returns
        -------
        str
            Firmware version in ``"<major>.<minor>"`` format.

        Raises
        ------
        RuntimeError
            If the version cannot be read after several attempts.
        """
        last_error: Exception | None = None

        for attempt in range(1, SMM_FW_READ_MAX_RETRIES + 1):
            try:
                self.run_smm_os_command(
                    ip, device_id,
                    action=SMM_ACT_READ_SMM_PARAMETER,
                    b2=SMM_PARAM_MCU_SW_VERSION & 0xFF,
                    b3=(SMM_PARAM_MCU_SW_VERSION >> 8) & 0xFF,
                    b4=0,
                )
                fw_bytes = self.get_device_file(ip, device_id, SMM_FOE_BUFFER_FILE_NAME)
                if fw_bytes is not None and len(fw_bytes) >= 2:
                    version = f"{fw_bytes[1]}.{fw_bytes[0]}"
                    logger.debug("SMM firmware version read on attempt %d: v%s", attempt, version)
                    return version
                logger.debug("Attempt %d/%d: FoE buffer empty or too short",
                             attempt, SMM_FW_READ_MAX_RETRIES)
            except Exception as exc:  # noqa: BLE001
                last_error = exc
                logger.debug("Attempt %d/%d failed: %s",
                             attempt, SMM_FW_READ_MAX_RETRIES, exc)

            if attempt < SMM_FW_READ_MAX_RETRIES:
                time.sleep(SMM_FW_READ_RETRY_DELAY_SEC)

        msg = "Failed to read SMM firmware version after %d attempts" % SMM_FW_READ_MAX_RETRIES
        raise RuntimeError(msg) from last_error

    def read_smm_serial_number(self, ip: str, device_id: str) -> str:
        """Read the SMM serial number with retry logic.

        Issues OS command 11 / sub-action 13 to read parameter 0x0003
        (Serial number), then retrieves the 20-byte result from the
        FoE buffer.

        Returns
        -------
        str
            SMM serial number string.

        Raises
        ------
        RuntimeError
            If the serial number cannot be read after several attempts.
        """
        SMM_PARAM_SERIAL_NUMBER = 0x0003
        last_error: Exception | None = None

        for attempt in range(1, SMM_FW_READ_MAX_RETRIES + 1):
            try:
                self.run_smm_os_command(
                    ip, device_id,
                    action=SMM_ACT_READ_SMM_PARAMETER,
                    b2=SMM_PARAM_SERIAL_NUMBER & 0xFF,
                    b3=(SMM_PARAM_SERIAL_NUMBER >> 8) & 0xFF,
                    b4=0,
                )
                serial_bytes = self.get_device_file(ip, device_id, SMM_FOE_BUFFER_FILE_NAME)
                if serial_bytes is not None and len(serial_bytes) >= 1:
                    serial = serial_bytes.decode(encoding='UTF-8', errors='replace').rstrip('\x00')
                    logger.debug("SMM serial number read on attempt %d: %s", attempt, serial)
                    return serial
                logger.debug("Attempt %d/%d: FoE buffer empty or too short",
                             attempt, SMM_FW_READ_MAX_RETRIES)
            except Exception as exc:  # noqa: BLE001
                last_error = exc
                logger.debug("Attempt %d/%d failed: %s",
                             attempt, SMM_FW_READ_MAX_RETRIES, exc)

            if attempt < SMM_FW_READ_MAX_RETRIES:
                time.sleep(SMM_FW_READ_RETRY_DELAY_SEC)

        msg = "Failed to read SMM serial number after %d attempts" % SMM_FW_READ_MAX_RETRIES
        raise RuntimeError(msg) from last_error

    def get_smm_launch_wave(self, ip: str, device_id: str) -> int:
        """Return the SMM Launch Wave (1 or 2) for the connected device.

        Reads the firmware version and derives the Launch Wave from the
        major version number (1.x → LW1, 2.x → LW2).

        Raises
        ------
        ValueError
            If the major version is not a recognised Launch Wave.
        """
        fw_version = self.read_smm_firmware_version(ip, device_id)
        major = int(fw_version.split(".")[0])
        if major not in (1, 2):
            raise ValueError(f"Unsupported SMM Launch Wave for firmware v{fw_version}")
        return major
