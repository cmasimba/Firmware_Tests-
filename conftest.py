"""
Pytest Config File

Contains the fixtures used for individual tests.
"""
import pytest
import os
import logging
import sys
import re
import utilities as ut
import threading
import requests
from motion_master_wrapper import MotionMasterWrapper
import time
import subprocess
import math

logger = logging.getLogger(__name__)
currentdir = os.path.dirname(os.path.realpath(__file__))

# Global variable to hold cleanup-related objects
_global_cleanup_data = {}

def pytest_addoption(parser):
    parser.addoption("--address",                          action="store",        help="Address of the OBLAC box running MM",  default='localhost')
    parser.addoption("--master",                           action="store",        help="Address of the OBLAC box running MM",  default='')
    parser.addoption("--include",                          action="store",        help="Run test on specific device")
    parser.addoption("--exclude",                          action="store",        help="Skip test on specific device")
    parser.addoption("--flash_fw",                         action="store_true",   help="Flash firmware")
    parser.addoption("--REBOOT_PSU_RACK_AXIS_CHAIN_1",     action="store_true",   help="Reboot PSU for robot_axis_chain_1")
    parser.addoption("--REBOOT_PSU_RACK_AXIS_CHAIN_2",     action="store_true",   help="Reboot PSU for axis_chain_2")
    parser.addoption("--REBOOT_PSU_RACK_SMM_1",            action="store_true",   help="Reboot PSU for SMM_1")
    parser.addoption("--REBOOT_PSU_RACK_SPECIAL_SETUP_1",  action="store_true",   help="Reboot PSU for Special_Setup_1")
    parser.addoption("--REBOOT_PSU_RACK_DAQ_1",            action="store_true",   help="Reboot PSU for DAQ_1")
    parser.addoption("--run_on_faulty_device",             action="store_true",   help="Run pytest on device in a fault state")
    parser.addoption("--compare_od_changes",               action="store_true",   help="Give more information on the tests")

def pytest_generate_tests(metafunc):
    """
    Dynamically parametrize tests. This hook is called for every test function.
    """
    # This part dynamically parametrizes any test that asks for a 'device' argument.
    # It creates a separate, independent test run for each compatible device discovered
    # during the pytest_sessionstart hook.
    if 'device' in metafunc.fixturenames:
        # Retrieve the cached device list from the session config.
        devices = getattr(metafunc.config, '_device_list_cache', [])
        if not devices:
            # If no devices were found/cached, we must skip any test that requires one.
            # We parametrize with a single 'None' value and mark it to be skipped.
            metafunc.parametrize('device', [pytest.param(None, marks=pytest.mark.skip(reason="No compatible devices found to test against"))])
        else:
            # Create a list of nice, readable IDs for the test report.
            # e.g., "pos1-CIRCULO-9-E-24V-T-EC-S"
            device_ids = [f"pos{d.get('position', 'N/A')}-{d.get('name', 'Unknown')}" for d in devices]
            metafunc.parametrize('device', devices, ids=device_ids, scope="session")


def pytest_sessionstart(session):
    """
    Called at the start of the session, before test collection.
    This hook performs the initial, one-time setup:
    0. Power-cycles hardware racks if requested.
    1. Connects to the Motion Master.
    2. Discovers all connected and compatible devices.
    3. Caches the mmw instance and the device list for other fixtures and hooks.
    """
    global _global_cleanup_data

    # --- Power-cycle racks if requested ---
    is_reboot_wanted = any(re.search(r'--REBOOT_PSU_\w+', arg) for arg in session.config.invocation_params.args)
    if is_reboot_wanted:
        logger.info("--- POWER-CYCLING REQUESTED ---")
        racks_to_reboot = []
        if session.config.getoption("--REBOOT_PSU_RACK_AXIS_CHAIN_1"):
            racks_to_reboot.append(["ci-robot-axis-chain-1", ut.LJM_PORT_PSU_AXIS_CHAIN_1, 0, 1])
        if session.config.getoption("--REBOOT_PSU_RACK_AXIS_CHAIN_2"):
            racks_to_reboot.append(["ci-robot-axis-chain-2", ut.LJM_PORT_PSU_AXIS_CHAIN_2, 0, 1])
        if session.config.getoption("--REBOOT_PSU_RACK_SMM_1"):
            racks_to_reboot.append(["ci-robot-smm-1", ut.LJM_PORT_PSU_SMM_1, 0, 1])
        if session.config.getoption("--REBOOT_PSU_RACK_SPECIAL_SETUP_1"):
            racks_to_reboot.append(["ci-robot-special-setup-1", ut.LJM_PORT_PSU_SPECIAL_SETUP_1, 0, 1])
        if session.config.getoption("--REBOOT_PSU_RACK_DAQ_1"):
            racks_to_reboot.append(["ci-robot-daq-1", ut.LJM_PORT_PSU_DAQ_1, 0, 1])

        if racks_to_reboot:
            # Turn off the racks
            logger.info("Turning off power to racks...")
            daq = ut.get_daq_handle(ut.LJM_TYPE_PSU_ALL, connection_type=ut.LJM_CONNECTION_PSU_ALL, id=ut.LJM_ID_PSU_ALL)
            if not daq:
                pytest.exit("Fatal: Could not get handle on PSU DAQ to power-cycle racks.", returncode=1)
            for rack_to_reboot in racks_to_reboot:
                robot_name, rack_port, value_off, value_on = rack_to_reboot
                logger.info(f"  - Turning off {robot_name}")
                daq.write(rack_port, value_off)
            daq.close()

            # Sleep 5s to be sure the racks are powered off
            logger.info("Waiting 5 seconds for power-off...")
            time.sleep(5)

            # Restart the racks
            logger.info("Turning on power to racks...")
            daq = ut.get_daq_handle(ut.LJM_TYPE_PSU_ALL, connection_type=ut.LJM_CONNECTION_PSU_ALL, id=ut.LJM_ID_PSU_ALL)
            if not daq:
                pytest.exit("Fatal: Could not get handle on PSU DAQ to power-on racks.", returncode=1)
            for rack_to_reboot in racks_to_reboot:
                robot_name, rack_port, value_off, value_on = rack_to_reboot
                logger.info(f"  - Turning on {robot_name}")
                daq.write(rack_port, value_on)
            daq.close()

            # Wait till Ethercat shows up and robots are ready
            logger.info("Waiting 30 seconds for devices to boot...")
            time.sleep(30)
        logger.info("--- POWER-CYCLE COMPLETE ---")

    logger.info("=== PYTEST SESSION START: INITIALIZING MOTION MASTER AND DEVICES ===")

    # --- Setup MotionMasterWrapper ---
    address = session.config.getoption("--address")
    master = session.config.getoption("--master")
    if not master:
        master = address

    mmw = MotionMasterWrapper()

    # Attempt to connect to the Motion Master directly.
    # Per your request, the logic to handle pre-existing connections has been removed.
    try:
        mmw.connect_to_device(ip=address, master=master)
    except Exception as e:
        # This will now fail if a client is already connected.
        pytest.exit(f"Fatal: Failed to connect to Motion Master at {address}: {e}", returncode=1)

    # Cache the mmw instance so fixtures can access it and we can disconnect later
    session.config._mmw_cache = mmw
    _global_cleanup_data['mmw'] = mmw
    _global_cleanup_data['config'] = session.config

    # --- Discover and Filter Devices (logic from original device_list fixture) ---
    action = 0
    argument_value = ''
    if session.config.getoption("--include") is not None:
        action = 1
        argument_value = session.config.getoption("--include")
    elif session.config.getoption("--exclude") is not None:
        action = 2
        argument_value = session.config.getoption("--exclude")

    _raw_devices = mmw.get_devices(address)
    if not _raw_devices:
        pytest.exit("Fatal: Failed to retrieve any devices from Motion Master. Check connection and that devices are online.", returncode=1)

    logger.debug(f"--- Found {len(_raw_devices)} raw devices from Motion Master ---")
    for dev in _raw_devices:
        logger.debug(f"  - Raw Device: pos={dev.get('position')}, name='{dev.get('name')}', hw='{dev.get('hardware_id')}-{dev.get('hardware_version')}'")
    logger.debug("-------------------------------------------------")

    _device_list = list(_raw_devices)

    if action != 0:
        node_list = []
        try:
            for elem in argument_value.split(','):
                if '-' in elem:
                    splitted = elem.split('-')
                    if splitted[0] > splitted[1]:
                        splitted[0], splitted[1] = splitted[1], splitted[0]
                    for i in range(int(splitted[0]), int(splitted[1]) + 1):
                        if int(i) not in node_list:
                            node_list.append(int(i))
                else:
                    if int(elem) not in node_list:
                        node_list.append(int(elem))
        except Exception:
            pytest.exit(f"Fatal: Error parsing --include/--exclude argument: {argument_value}", returncode=1)

        _modified_list = []
        for device in _device_list:
            if (action == 1 and device["position"] in node_list) or \
               (action == 2 and device["position"] not in node_list):
                _modified_list.append(device)
    else:
        _modified_list = _device_list

    logger.debug(f"--- {len(_modified_list)} devices remain after --include/--exclude filter ---")
    for dev in _modified_list:
        logger.debug(f"  - Filtered Device: pos={dev.get('position')}, name='{dev.get('name')}'")
    logger.debug("-------------------------------------------------")

    if not _modified_list:
        pytest.exit("Fatal: Device list is empty after applying --include/--exclude filters.", returncode=1)

    # Add IP to all devices and perform compatibility check
    git_top_dir = subprocess.check_output(["git", "rev-parse", "--show-toplevel"], stderr=subprocess.STDOUT)
    compat_path = os.path.join(git_top_dir.decode().strip(), 'sc_configuration', 'build_descriptors')
    identifier_compatible_device_list = os.listdir(compat_path)

    final_device_list = []
    for device in _modified_list:
        device["ip"] = address
        node_id = f"{device['hardware_id']}-{device['hardware_version']}"
        if node_id not in identifier_compatible_device_list:
            logger.warning(f"Device {device['name']} at pos {device['position']} (ID: {node_id}) is not compatible. Skipping.")
            continue
        logger.debug(f"Device {device['name']} at pos {device['position']} (ID: {node_id}) is compatible. Adding to list.")
        final_device_list.append(device)

    if not final_device_list:
        pytest.exit("Fatal: No compatible devices found after filtering. Check device hardware IDs against 'sc_configuration/build_descriptors/'.", returncode=1)

    # Read and cache the initial firmware version for each compatible device.
    for device in final_device_list:
        try:
            initial_firmware = mmw.read_object(device['ip'], device['id'], 0x100a, 0)
            device['initial_firmware'] = initial_firmware
        except Exception as e:
            logger.warning(f"Could not read firmware version for device at pos {device.get('position')}: {e}")
            device['initial_firmware'] = "N/A"

    session.config._device_list_cache = final_device_list # This is the final list used for parametrization
    logger.info("Discovered and cached %s compatible devices for the test session.", len(final_device_list))
    logger.info("--- Devices that will be tested ---")
    for i, device in enumerate(final_device_list):
        logger.info(f"  Device {i+1}: {device.get('name')} at pos {device.get('position')} on fw {device.get('initial_firmware')} (SN: {device.get('serial_number')})")
    logger.info("-----------------------------------")


def _graceful_disconnect(is_interrupt=False):
    """Shared cleanup logic for disconnecting from Motion Master."""
    global _global_cleanup_data
    mmw = _global_cleanup_data.get('mmw')
    config = _global_cleanup_data.get('config')
    if mmw and config:
        ip = config.getoption("--address")
        if is_interrupt:
            logger.warning("=== PYTEST KEYBOARD INTERRUPT: CLEANING UP ===")
            mmw.disconnect_from_device(ip)
            logger.info("Disconnected from Motion Master due to user interrupt.")
        else:
            logger.info("=== PYTEST SESSION FINISH: CLEANING UP ===")
            mmw.disconnect_from_device(ip)
            logger.info("Disconnected from Motion Master.")
        _global_cleanup_data.clear() # Prevent reuse


def pytest_sessionfinish(session, exitstatus):
    """
    Called at the end of the test session.
    Disconnects from the Motion Master.
    """
    _graceful_disconnect(is_interrupt=False)

def pytest_keyboard_interrupt(excinfo):
    """
    Called on Ctrl+C. Tries to clean up gracefully, but forces exit to
    prevent hanging terminals from non-daemon threads in dependencies.
    """
    print("\nKeyboard interrupt received. Attempting graceful cleanup...", file=sys.stderr, flush=True)

    # Run cleanup in a separate thread with a timeout.
    # If the cleanup itself hangs, we don't want to block the exit.
    cleanup_thread = threading.Thread(target=_graceful_disconnect, args=(True,))
    cleanup_thread.daemon = True # It's a daemon so it won't block exit
    cleanup_thread.start()
    cleanup_thread.join(timeout=2.0) # Wait for a max of 2 seconds

    if cleanup_thread.is_alive():
        print("Cleanup is taking too long. Forcing exit.", file=sys.stderr, flush=True)
    else:
        print("Cleanup complete. Forcing exit to release terminal.", file=sys.stderr, flush=True)
    os._exit(1)

@pytest.fixture(scope="session")
def skip_flash_firmware(request):
    if not request.config.getoption("--flash_fw"):
        pytest.skip("Skip flashing firmware")

@pytest.fixture(scope='session')
def mmw(request):
    """Provide the cached Motion Master Wrapper instance, created during session startup."""
    mmw_instance = getattr(request.config, '_mmw_cache', None)
    if not mmw_instance:
        pytest.fail("mmw instance not found in cache. pytest_sessionstart hook likely failed or was skipped.")
    return mmw_instance

@pytest.fixture(scope='session')
def device_list(request):
    """Provide the cached list of compatible devices, discovered during session startup."""
    devices = getattr(request.config, '_device_list_cache', None)
    if devices is None:
        pytest.fail("Device list not found in cache. pytest_sessionstart hook likely failed or was skipped.")
    return devices

@pytest.fixture(scope='session', autouse=True)
def OD_complete_backup(mmw, device_list,request):
    """
    Invoked once per session.
    Backup the config.csv file for each of the drives
    present in the chain in order to be restored later.

    The execution order of the fixtures is as follows:
    control_psu --> mmw --> device_list
    This is important since the rebooting must happen
    before the device list is created by the motion master.

    """
    if request.node.get_closest_marker("no_OD_complete_backup") is not None:
        logger.debug("Skipping OD_complete_backup")
        return

    global original_csv_file
    original_csv_file = {}

    for device in device_list:
        csv_file = mmw.get_device_file(request.config.getoption("--address"), device['id'], "config.csv")
        original_csv_file[device['address']] = csv_file

@pytest.fixture(scope='session', autouse=True)
def report_config_changes(mmw, device_list, request) :

    if request.config.getoption("--compare_od_changes"):

        global registers_changed
        global registers_request_list
        global registers_config_values
        registers_changed = {}
        registers_request_list = {}
        registers_config_values = {}

        for device in device_list :
            device_id = device['id']
            device_address = device['address']
            device_ip = device['ip']
            registers_changed[device_address] = []
            registers_request_list[device_address] = []
            registers_config_values[device_address] = []

            # Parse local config file and get the register to track
            raw_data = original_csv_file[device_address]
            file_content = str(raw_data).split('\\n')

            # If file is empty or not complete do not compare values for this device
            if len(file_content) < 3:
                continue

            # Collect all parameters to check from the config file
            registers_to_check = []
            for line in file_content[3:]:
                split_line = line.strip().split(',')
                if len(split_line) < 3:
                    continue
                try:
                    # Check if value is a float, if not, it's not a parameter we can check
                    float(split_line[2].strip())
                    index = int(split_line[0], 16)
                    subindex = int(split_line[1].strip())
                    value = float(split_line[2].strip())
                    registers_to_check.append((index, subindex, value))
                except (ValueError, IndexError):
                    continue

            if not registers_to_check:
                continue

            # Batch-read all parameters to verify they exist
            params_to_request = [(index, subindex) for index, subindex, _ in registers_to_check]
            try:
                results = mmw.get_multi_device_parameter_values(device_ip, [(device_id, params_to_request)])
                valid_params = [p for p in results[0][1] if p[2] is not None]
                valid_param_keys = {(p[0], p[1]) for p in valid_params}

                registers_request_list[device_address] = [p for p in params_to_request if (p[0], p[1]) in valid_param_keys]
                registers_config_values[device_address] = [p for p in registers_to_check if (p[0], p[1]) in valid_param_keys]
            except Exception as e:
                logger.warning(f"Could not verify parameters for device {device_address} due to: {e}")
                # If the batch request fails, we can't proceed for this device.
                registers_request_list[device_address] = []
                registers_config_values[device_address] = []

    # Wait for the end of the test session
    yield

    if request.config.getoption("--compare_od_changes"):
        for device in device_list :
            device_address = device['address']
            device_position = device['position']
            if device_address in registers_changed and registers_changed[device_address]:
                logging.warning(f"Registers changed by device at position {device_position} are : {','.join(registers_changed[device_address])}")

@pytest.fixture(scope='function', autouse=True)
def compare_config(mmw, device, request) :
    """
    USE FOR DEBUG ONLY
    Compares changes made in the object dictionary by comparing object_dictionnary and config_file
    """

    # Wait for the end of the test
    yield

    # Only do the comparison when specified (to save time)
    if not request.config.getoption("--compare_od_changes"):
        return

    device_address = device['address']
    device_id = device['id']

    config_values = registers_config_values[device_address]
    req_registers_list = registers_request_list[device_address]

    # Get the values from the OD using request splitted in chunks
    new_values = []
    # Too large request size can trigger a timeout so chunk size of 70 is recommended
    chunk_size = 70
    for i in range(0, len(req_registers_list), chunk_size):
        req_registers_list_chunk = req_registers_list[i:i + chunk_size]
        if not req_registers_list_chunk:
            continue
        # The wrapper expects device_id, not device_address
        result = mmw.get_multi_device_parameter_values(device['ip'], [(device_id, req_registers_list_chunk)])
        new_values.extend(result[0][1])

    # Compare values from the configuration file with the current OD values
    for i in range(len(new_values)) :
        # Ensure the two registers compared are the same
        if new_values[i][0] == config_values[i][0] :
            if not math.isclose(new_values[i][2], config_values[i][2], rel_tol=0.0001) :
               # If values are not the same display the register values before and after
               register = f"{hex(new_values[i][0])}:{new_values[i][1]}"
               logging.warn(f"Value in register {register} is changed during the test [{config_values[i][2]} --> {new_values[i][2]}]")
               # Add the register to the list of registers changed in this test session
               if register not in registers_changed[device_address] :
                   registers_changed[device_address].append(register)


def OD_complete_restore(mmw, device, original_csv_file, request):
    """
    Restore the configuration from the config.csv. Will reset any objects
    that were changed during the course of the test duration to its value
    before the start of the test session.

    Note
    -------
    The drive configuration has to be reset at the end because not all objects
    are dynamically updated when changed.
    """
    device_id       = device['id']
    device_name     = device['name']
    device_ip       = device['ip']
    device_position = device['position']
    device_address  = device['address']

    logger.debug(f'Fetching the config.csv file from {device_name} at position {device_position} for comparing')

    current_csv_file = mmw.get_device_file(device_ip, device_id, "config.csv")

    is_setting_config_for_a_device = False

    # Comparing the current config.csv file on the drive with the original one to detect any change done by the test.
    if current_csv_file != original_csv_file.get(device_address):

        logger.info(f'config.csv file has changed for {device_name} at position {device_position}')
        logger.info('Saving the original config.csv file to the flash memory')
        # Save the original config.csv file
        mmw.set_device_file(device_ip, device_id, "config.csv", original_csv_file[device_address])

        is_setting_config_for_a_device = True

    if is_setting_config_for_a_device :
        logger.warning(f"Need to switch config for device at pos {device_position}")
        time.sleep(5)

    #Check whether the drive is in switch on disable state or not
    state_status = mmw.read_object(device_ip, device_id, 0x6041, 0) & 0b01000000

    # Configuration can be restored only in fault state or disabled state
    if mmw.has_fault(device_ip, device_id) or state_status == 0b01000000 :
        mmw.write_object(device_ip, device_id, 0x1011, 1, 0x64616f6c)
    elif state_status != 0b01000000  :
        mmw.write_object(device_ip, device_id, 0x6040, 0, 0b00000000)
        time.sleep(0.1)
        mmw.write_object(device_ip, device_id, 0x1011, 1, 0x64616f6c)
    else :
        logger.error(f"Can't restore the device {device_name} at position {device_position}")

        # Setting the list of objects that are not stored in config.csv to 0
        mmw.write_object(device_ip, device_id, 0x6071, 0, 0)           # Target Torque
        mmw.write_object(device_ip, device_id, 0x60FF, 0, 0)           # Target Velocity
        mmw.write_object(device_ip, device_id, 0x607A, 0, 0)           # Target Position
        mmw.write_object(device_ip, device_id, 0x60B2, 0, 0)           # Torque Offset
        mmw.write_object(device_ip, device_id, 0x60B1, 0, 0)           # Velocity Offset
        mmw.write_object(device_ip, device_id, 0x60FE, 2, 0xFFFFFFFF)  # Digital Output Bitmask
        mmw.write_object(device_ip, device_id, 0x60FE, 1, 0 )          # Digital Physical Output
        mmw.write_object(device_ip, device_id, 0x60FE, 2, 0)           # Digital Output Bitmask


    # Reset fault only if wanted
    clear_fault(mmw, device)

    # Reload the drive configuration for the objects that are not normally updated
    mmw.reload_drive_configuration(device_ip, device_id)

def check_motion_master_version(mmw, request):
    """
    Check the Motion Master version to ensure it meets the required version.
    """
    try:
        # Retrieve the system version of the Motion Master
        version_info = mmw.get_system_version(request.config.getoption("--address"))
    except Exception as e:
        logging.error(f"Failed to retrieve Motion Master version: {e}")
        raise

    # Extract the version string from the dictionary
    version = version_info.get('version', '')  # Default to an empty string if 'version' key is not found

    # Assert that version is not empty
    assert version != '', "Motion Master version not found or invalid."

    # Log the version of Motion Master
    logging.info(f"Motion Master version: {version}")


def check_firmware_version(mmw, device):
    """
    Check the firmware version for the given device to ensure it meets the required version.
    """
    device_id = device['id']  # Get the device ID
    device_ip = device['ip']  # Get the device IP

    try:
        # Extract the manufacturer software version
        version = mmw.read_object(device_ip, device_id, 0x100A, 0)
    except Exception as e:
        logging.error(f"Failed to retrieve firmware version for device {device_id}: {e}")
        version = '' # Set to empty to trigger assertion

    # Assert that version is not empty
    assert version != '', f"No manufacturer software version found for device {device_id}."

    # Log the manufacturer software version
    logging.debug(f"Manufacturer software version for device {device_id}: {version}")


def clear_fault(mmw, device):
    """
    Clear any faults on the given device.

    Actions:
    - Checks if a device has a fault.
    - Resets the fault if present.
    - Sets the device to 'SWITCH_ON_DISABLED' state after resetting the fault.
    """
    device_id = device['id']  # Get the device ID
    device_ip = device['ip']  # Get the device IP

    # Check if the device has any fault
    if mmw.has_fault(device_ip, device_id):
        # If fault exists, reset the fault
        mmw.reset_fault(device_ip, device_id)

    # Set the device state to 'SWITCH_ON_DISABLED' after clearing the fault
    mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)

@pytest.fixture(scope='function', autouse=True)
def initialize_and_finalize_session(mmw, device, request):
    """
    Initialize and finalize the session for a single device by automatically restoring parameters
    at the end of the test. It also monitors the connection to the specific device under test.

    Actions:
    - Starts a background thread to monitor device communication.
    - Clears any faults on the device at the start of the session.
    - Checks if the Motion Master and firmware versions are compatible.
    - Restores the original device parameters after the test is complete.
    """
    if request.node.get_closest_marker("no_initialize_and_finalize_session"):
        logger.debug(f"Skipping initialize_and_finalize_session for device {device.get('id')}")
        yield
        return

    logger.debug(f"Running initialize_and_finalize_session for device {device.get('id')} with connection monitoring")

    stop_event = threading.Event()

    def connection_checker():
        """Checks device connection periodically and exits if connection is lost."""
        while not stop_event.wait(1.0):  # wait for 1 second, or until stop_event is set
            if ut.reboot_in_progress.is_set():
                continue  # Skip check during intentional reboot
            try:
                # A lightweight check. get_device_state is a good candidate.
                mmw.get_device_state(device['ip'], device['id'])
            except requests.exceptions.RequestException as e:
                if not stop_event.is_set() and not ut.reboot_in_progress.is_set():
                    logger.error(f"Communication with device {device['id']} at {device['ip']} lost: {e}")
                    pytest.exit(f"Communication with device {device['id']} lost. Aborting test session.", returncode=1)
                return  # Stop thread

    monitor_thread = threading.Thread(target=connection_checker, daemon=True)
    monitor_thread.start()

    try:
        # Clear any faults on the device before starting the test
        clear_fault(mmw, device)

        # Ensure the Motion Master version is compatible with the test
        check_motion_master_version(mmw, request)

        # Ensure the software manufacturer version is compatible with the test
        check_firmware_version(mmw, device)

        # Yield control back to the test, allowing it to execute
        yield
    finally:
        # This block will run after the test, even if it fails.
        # Stop the monitoring thread
        stop_event.set()
        monitor_thread.join(timeout=2.0)

        # After the test is done, restore the original parameters on the device
        # Skip OD restore for tests that handle their own cleanup (e.g. PDO remapping)
        if request.node.get_closest_marker("no_od_restore"):
            logger.debug(f"Skipping OD_complete_restore for device {device.get('id')} (no_od_restore marker)")
        else:
            try:
                OD_complete_restore(mmw, device, original_csv_file, request)
                logger.info(f"OD restored for device {device.get('id')}")
            except requests.exceptions.RequestException as e:
                logger.error(f"Could not restore OD for device {device.get('id')}, connection likely lost: {e}")
            except Exception as e:
                logger.error(f"An error occurred during OD_complete_restore for device {device.get('id')}: {e}")

@pytest.fixture(scope='function', autouse=True)
def skip_if_no_devices(device_list):
    """Skip the test if there are no devices"""
    if len(device_list) < 1:
        pytest.skip("Need at least one device on the network.")
