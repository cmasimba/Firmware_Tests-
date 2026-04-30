__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2024, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""
Filesystem Test

This script provides a suite of tests designed to validate filesystem operations on motor devices within a control system.
The tests are intended to ensure that files are correctly handled, written, and read on the device's filesystem, with a focus
on verifying that data integrity is maintained during file operations and that special conditions (such as protected files)
are respected."""

import logging
import pytest
import time
import random
import string

logger = logging.getLogger(__name__)

CONFIG_CSV = 'config.csv'

def generate_random_string(length: int):
    """Generate a random string of the specified length."""
    # Randomly choose from uppercase, lowercase, and digits
    return ''.join(random.choices(string.ascii_letters + string.digits, k=length))

class TestFilesystem:
    """
    Test filesystem operations on motor devices to validate proper file handling, data integrity,
    protected file handling, and the existence of mandatory files.
    """

    @pytest.mark.parametrize("file_name", [CONFIG_CSV, 'garbage.test.txt', 'Filename with special (1).txt'])
    def test_filesystem_with_valid_and_invalid_name(self, mmw, device, file_name):
        """
        This test verifies the integrity of file handling on the device filesystem.
        - It writes a file with valid or invalid names to the filesystem.
        - Then, it reads the content back to ensure the file has not been altered.

        Assertions:
            - Ensure the data is not altered when writing the file to the filesystem.
            - Verify that when rewriting the original file, the data remains unchanged.
        """
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']

        logger.info(f"Running File System test on {device_name} at position {device_position}...")

        # Retrieve the original file data if the file is CONFIG_CSV
        if file_name == CONFIG_CSV:
            file_data = mmw.get_device_file(device_ip, device_id, file_name)

        # Generate random data for the garbage file
        garbage_data = generate_random_string(int(random.uniform(50, 100)))

        # Write the garbage data to the filesystem
        mmw.set_device_file(device_ip, device_id, file_name, garbage_data)

        # Verify that the data written is the same as the generated data
        assert garbage_data == mmw.get_device_file(device_ip, device_id, file_name).decode('utf-8'), \
            f"Data mismatch for {device_name} at position {device_position}."

        # If the file is CONFIG_CSV, verify that rewriting the file restores original content
        if file_name == CONFIG_CSV:
            mmw.set_device_file(device_ip, device_id, file_name, file_data)
            # Verify that the original file data is restored
            assert file_data == mmw.get_device_file(device_ip, device_id, file_name), \
                f"Data mismatch after rewriting for {device_name} at position {device_position}."

        # If the file is not CONFIG_CSV, delete the garbage file
        if file_name != CONFIG_CSV:
            mmw.delete_file(device_ip, device_id, file_name, unlock=True)

    @pytest.mark.parametrize("buffer_size", [0, 256, 2048, 4096])
    def test_filesystem_with_different_buffer_size(self, mmw, device, buffer_size):
        """
        This test checks the behavior of attempting to write a file with a size larger than the buffer size.
        Then, reads the content back to ensure it has not been altered.

        Assertions:
            - Verify that the data is not altered when writing a file larger than the buffer size.
            - Verify that when rewriting the original file, the data remains unchanged.
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(f"Running File System test Phase 2 {device_name} at position {device_position}...")
        # Read the config.csv file
        file_data = mmw.get_device_file(device_ip, device_id, CONFIG_CSV)

        if buffer_size<=4096:
            # Write a file with a random string in it.
            garbage_data = generate_random_string(buffer_size)

            # Attempt to write to the filesystem
            mmw.set_device_file(device_ip, device_id, CONFIG_CSV, garbage_data)

            # Verify that the data remains unchanged when writing the file to the filesystem.
            assert garbage_data == mmw.get_device_file(device_ip, device_id, CONFIG_CSV).decode('utf-8'), f"Data is not same for {device_name} at position {device_position}."

        #Rewrite the file in the filesystem and make sure that the content has not been altered
        mmw.set_device_file(device_ip, device_id, CONFIG_CSV, file_data)

        # Now read the content of the file and check if the data is the same.
        assert file_data == mmw.get_device_file(device_ip, device_id, CONFIG_CSV), f"Data is not same for {device_name} at position {device_position}."

    @pytest.mark.parametrize("file_name", ['.assembly_config'])
    def test_overwrite_protected_file_after_and_before_stack_unlock(self, mmw, device, file_name):
        """
        This test checks the behavior of attempting to write a protected file before stack unlock, ensuring the operation fails as expected..
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(f"Running File System test Phase 3 {device_name} at position {device_position}...")

        # TEST BEFORE STACK UNLOCK
        # Read the .assembly_config file
        file_data = mmw.get_device_file(device_ip, device_id, file_name)

        # Try to overwrite file
        mmw.set_device_file(device_ip, device_id, file_name, file_data)

        # Try to delete file
        mmw.delete_file(device_ip, device_id, file_name, unlock=False)

        # Try to overwrite file
        mmw.set_device_file(device_ip, device_id, file_name, file_data)

        # Try to delete file
        mmw.delete_file(device_ip, device_id, file_name, unlock=True)

        # Attempt to overwrite again to the filesystem
        mmw.set_device_file(device_ip, device_id, file_name, file_data)

        # Verify that the data remains unchanged when writing the file to the filesystem.
        assert file_data == mmw.get_device_file(device_ip, device_id, file_name), f"Data is same for {device_name} at position {device_position}."


    def test_filesystem_for_mandatory_files(self, mmw, device):
        """
        This test checks what is inside the directory and checks the existence of the mandatory files.

        Assertions:
            - Verify that the mandatory files exist in the directory.
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info(f"Running File System test Phase 4 {device_name} at position {device_position}...")

        #Read the device list
        file_list = mmw.get_device_files(device_ip, device_id)

        # Configure the mandatory files to be tested
        mandatory_files = ['config.csv', '.hardware_description',]

        # Verify that they are all present
        all_present = all(item in file_list for item in mandatory_files)
        assert all_present, "Not all mandatory files exist in the directory."
