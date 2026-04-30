
import logging
from typing import Any
import time
import pytest
import os

# Logger setup
logger = logging.getLogger(__name__)

@pytest.mark.no_initialize_and_finalize_session
class TestEthercatNetworkStates:
    """
    Test suite for checking EtherCAT network states of devices.
    """
    #@pytest.mark.no_initialize_and_finalize_session
    def return_ethercat_state(self, mmw: Any, device: Any):
        """
        Helper function to return EtherCAT states for devices in the network.
        This function retrieves the EtherCAT state for each device in the provided device list.
        """
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']

        ethercat_state = mmw.get_ethercat_network_state(device_ip, device_id)
        logger.info("Ethercat state for %s at position %s is %s", device_name, device_position, ethercat_state)

    def unbrick_device(self, mmw: Any, device: Any) -> None:
        """
        Unbrick devices in the network by setting their EtherCAT state to 'BOOT'.
        This function iterates through the device list and sets each device's EtherCAT state to 'INIT'.
        """
        device_ip = device['ip']
        device_id = device['id']
        logger.info("Unbricking device at IP %s with ID %s", device_ip, device_id)
        mmw.set_ethercat_network_state(device_ip, device_id, 'INIT')

        while True:
            mmw.set_ethercat_network_state(device_ip, device_id, 'BOOT')
            if mmw.get_ethercat_network_state(device_ip, device_id) == 'BOOT':
                break

        # Create an empty binary file
        with open("app_firmware.bin", "wb") as f:
            pass

        logger.info("Sending the corrupted firmware...")
        mmw.set_device_file(device_ip, device_id, "app_firmware.bin")

        # Remove the empty binary file
        os.remove("app_firmware.bin")

    def brick_device(self, mmw: Any, device: Any) -> None:
        """
        Brick devices in the network by setting their EtherCAT state to 'BOOT'.
        This function iterates through the device list and sets each device's EtherCAT state to 'INIT'.
        """
        device_ip = device['ip']
        device_id = device['id']
        logger.info("Bricking device at IP %s with ID %s", device_ip, device_id)

        mmw.set_ethercat_network_state(device_ip, device_id, 'BOOT')

        # Create an empty binary file
        with open("app_firmware.bin", "wb") as f:
            pass

        logger.info("Sending the corrupted firmware...")
        with open("app_firmware.bin", "rb") as f:
            data = f.read()
        mmw.set_device_file(device_ip, device_id, "app_firmware.bin", data)

        # Remove the empty binary file
        os.remove("app_firmware.bin")

    @pytest.mark.parametrize("ethercat_states", [
                                            ('INIT', 'BOOT', 'INIT'),
                                            ('INIT', 'PREOP', 'SAFEOP', 'OP','SAFEOP', 'PREOP','INIT'),
                                            ('INIT', 'PREOP', 'SAFEOP', 'OP', 'INIT'),
                                            ('INIT', 'PREOP', 'SAFEOP', 'INIT'),
                                            ('INIT', 'PREOP', 'INIT'),
                                            ('INIT', 'PREOP', 'SAFEOP', 'OP')
            ])
    def test_ethercat_states(self, mmw: Any, device: Any, ethercat_states: Any)-> None:
        """
        Test the EtherCAT states of devices in the network.
        This test retrieves the EtherCAT state for each device in the provided device list.
        """
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']
        current_state = mmw.get_ethercat_network_state(device_ip, device_id)
        logger.info("Ethercat state for %s at position %s is %s", device_name, device_position, current_state)
        # Define the sequence of EtherCAT states to test, based on the typical operation sequence
        for state in ethercat_states:
            time.sleep(1)  # Wait for the state change to take effect
            if current_state == state:
                logger.info("EtherCAT state is already set to %s", state)
                continue  # Skip if the current state is already the desired state
            else :
                mmw.set_ethercat_network_state(device_ip, device_id, state)
                time.sleep(1)  # Wait for the state change to take effect
                current_state = mmw.get_ethercat_network_state(device_ip, device_id)
                if current_state == state:
                    logger.info("Successfully set EtherCAT state at position %s to %s", device_position, state)
                else:
                    pytest.fail(f"Failed to set EtherCAT state at position {device_position} to {state}. Current state is {current_state}")
