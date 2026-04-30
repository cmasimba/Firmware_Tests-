"""
Contains helper functions and data structures for CI testing involving a Labjack DAQ device.
"""

import subprocess as sp
import random
import logging
import time
import threading
import pytest
import somanet_test_suite as sts

logger = logging.getLogger(__name__)

ETHERCAT_BIN_PATH = '/opt/etherlab/bin/ethercat'

"""
    Connection diagram on the continuous-integration testbench involving Labjack T7 DAQ device for robot_daq (ROBOT 2)
    https://drive.google.com/drive/folders/1rVpObhbfj8hIjLYjGLP88Xa2LzybY8ME

    Test setup on the continuous-integration testbench involving Labjack T4 DAQ device for robot_axis_with_daq (ROBOT 3)

    GPIO configuration on Node         Set-up for test_homing_with_switches
    -----------------------------         ----------------------
    | Node 2000 |  GPIO Config  |         | Node 2000 |Labjack |
    |-----------|---------------|         |-----------|--------|
    | DIO1      |  Input/Output |         | DIO1      |  FIO0  |
    | DIO2      |  Input/Output |         | DIO2      |  FIO1  |
    | DIO3      |  Input/Output |         | DIO3      |  FIO2  |
    | DIO4      |  Input/Output |         | DIO4      |  FIO3  |
    -----------------------------         ----------------------

    Test setup on the continuous-integration testbench involving Labjack T7 DAQ device for robot_axis_daq_torque_control
    (ROBOT 4)

    Set-up for the torque control tests

    Sensor configurations on Labjack
    ---------------------------------------------------------------------
    |                       Sensor                          |  Labjack  |
    |-------------------------------------------------------|-----------|
    | Voltage Supply to current sensor for Phase A Current  |    VS     |
    | Ground of current sensor for Phase A Current          |    GND    |
    | Phase A Current                                       |    AIN0   |
    ---------------------------------------------------------------------
    | Voltage Supply to current sensor for Phase B Current  |    VS     |
    | Ground of current sensor for Phase A Current          |    GND    |
    | Phase B Current                                       |    AIN2   |
    ---------------------------------------------------------------------
    | Voltage Supply to current sensor for Phase C Current  |    VS     |
    | Ground of current sensor for Phase C Current          |    GND    |
    | Phase C Current                                       |    AIN4   |
    ---------------------------------------------------------------------
    | Voltage Supply to current sensor for idc sensor       |    VS     |
    | Ground of idc sensor                                  |    GND    |
    | IDC Link Current                                      |    AIN6   |
    ---------------------------------------------------------------------
    | Voltage Supply to torque sensor                       |    VS     |
    | Ground of torque sensor                               |    GND    |
    | Torque Measurement                                    |    AIN8   |
    | Differential Ended  for torque measurement            |    AIN9   |
    ---------------------------------------------------------------------
    | Ground of VDC                                         |    GND    |
    | VDC                                                   |    AIN10  |
    ---------------------------------------------------------------------
"""

# Labjack configuration for all robots
# LJ_TYPE refers to the labjack type - T7,T4 etc
# LJ_CONNECTION refers to the type of connection used to connect the DAQ - can be either 'ETHERNET' or 'USB'
# LJ_ID refers to the unique labjack ID (written on the labjack)  or the IP address of the device used

# DAQ specs for the Labjack that controls the power supply to all the racks
LJM_ID_PSU_ALL              = '440018147'
LJM_TYPE_PSU_ALL            = 'T4'
LJM_CONNECTION_PSU_ALL      = 'ETHERNET'
LJM_PORT_PSU_AXIS_CHAIN_1   = 'EIO1'
LJM_PORT_PSU_AXIS_CHAIN_2   = 'EIO2'
LJM_PORT_PSU_SMM_1          = 'EIO3'
LJM_PORT_PSU_SPECIAL_SETUP_1 = 'EIO4'
LJM_PORT_PSU_DAQ_1          = 'EIO5'

# DAQ specs for the Labjack that controls the power supply to all the CI Boxes
LJM_PORT_OBLAC_AXIS_CHAIN_1      = 'CIO0'
LJM_PORT_OBLAC_AXIS_CHAIN_2      = 'CIO1'
LJM_PORT_OBLAC_SMM_1             = 'CIO2'
LJM_PORT_OBLAC_SPECIAL_SETUP_1   = 'CIO3'
LJM_PORT_OBLAC_DAQ_1             = 'EIO0'

# Labjack Configuration for the DAQ Setup on CI (DUT 1)
LJM_TYPE_DAQ_1_DUT_1       = 'T7'
LJM_CONNECTION_DAQ_1_DUT_1 = 'ETHERNET'
LJM_ID_DAQ_1_DUT_1         = '470024428'

# Labjack Configuration for Integro DAQ Setup on CI (DUT 2)
LJM_TYPE_DAQ_1_DUT_2       = 'T4'
LJM_CONNECTION_DAQ_1_DUT_2 = 'ETHERNET'
LJM_ID_DAQ_1_DUT_2         = '440022011'

# Labjack Configuration for Special Machine in the DAQ Setup on CI (DUT 1)
LJM_TYPE_SPECIAL_SETUP_1_DUT_1       = 'T7'
LJM_CONNECTION_SPECIAL_SETUP_1_DUT_1 = 'ETHERNET'
LJM_ID_SPECIAL_SETUP_1_DUT_1         = '470015640'

# Labjack Configuration for SMM Setup on CI (DUT 1)
LJM_TYPE_SMM_1_DUT_1       = 'T7'
LJM_CONNECTION_SMM_1_DUT_1 = 'ETHERNET'
LJM_ID_SMM_1_DUT_1         = '470024520'


Robot_Axis_Chain_1    = ['ci-robot-axis-chain-1'      , '172.20.1.44']
Robot_Axis_Chain_2    = ['ci-robot-axis-chain-2'      , '172.20.1.48']
Robot_SMM_1           = ['ci-robot-smm-1'             , '172.20.1.47']
Robot_Special_Setup_1 = ['ci-robot-special-setup-1'   , '172.20.1.45']
Robot_DAQ_1           = ['ci-robot-daq-1'             , '172.20.1.46']


def write_and_release_ljm(lj_type, connection_type, id, port, value) :
    # Timeout before failing to take the labjack handle
    TIMEOUT_SECONDS = 30
    TRY_FREQUENCY = 1
    timeout = time.time() + TIMEOUT_SECONDS
    daq = None
    while time.time() < timeout :
        try :
            # Try creating DAQ instance
            daq = sts.DAQLabJack(lj_type, connection_type=connection_type, id=id)
        except :
            # Display message and
            logger.warning(f"Waiting for DAQ handle, retrying in {TRY_FREQUENCY}s...")
            time.sleep(TRY_FREQUENCY)

        if daq != None :
            break

    # Check if DAQ handle has been obtained
    if daq == None :
        logger.error("Could not get the handle on DAQ")
        return

    # Write the value to the desired port
    daq.write(port, value)

    # Release the DAQ
    daq.close()

def get_daq_handle(lj_type, connection_type, id) :
    # Timeout before failing to take the labjack handle
    TIMEOUT_SECONDS = 30
    RETRY_DELAY_SECONDS = 0.5
    timeout = time.time() + TIMEOUT_SECONDS
    daq = None
    while time.time() < timeout and daq == None :
        try :
            # Try creating DAQ instance
            daq = sts.DAQLabJack(lj_type, connection_type=connection_type, id=id)
        except :
            # Display message and
            logger.warning(f"Waiting for DAQ handle, retrying in {RETRY_DELAY_SECONDS}s...")
            time.sleep(RETRY_DELAY_SECONDS)

    # Check if DAQ handle request was successful
    if daq == None :
        logger.error(f"Could not get the DAQ handle in {TIMEOUT_SECONDS}s")

    return daq

def strip(string):
    """Error description code is 8 digits in the object dictionary
    Remove white spaces from the string
    :param string: A string containing error code description
    :return: Returns string without white spaces
    """
    return string.lstrip().rstrip()


def number_of_nodes():
    """Find number of connected nodes.
    """
    cmd = ' '.join([ETHERCAT_BIN_PATH, 'slaves', '|', 'wc', '-l'])
    number_of_slaves = sp.check_output(cmd, shell=True)
    no_of_nodes = int(number_of_slaves)
    return no_of_nodes


def reboot_ci_robot(robot_list):
    """
        Start CI power supply for CI robots
        robot_list: power supply will be switched ON for these CI robots
        The list should contain oblac address without .local
    """
    # Search for any robot to reboot in the command arguments
    is_reboot_wanted = len(robot_list) > 0

    if is_reboot_wanted == True :
        racks_to_reboot = []

        for robot in robot_list :
            # Look for which DAQ to reboot (for every racks : [RACK_NAME, Rack PORT, Oblac Port VALUE_OFF, VALUE_ON])
            if robot in Robot_Axis_Chain_1:
                racks_to_reboot.append(["ci-robot-axis-chain-1"   , LJM_PORT_PSU_AXIS_CHAIN_1, 0, 1])
            if robot in Robot_Axis_Chain_2 :
                racks_to_reboot.append(["ci-robot-axis-chain-2"   , LJM_PORT_PSU_AXIS_CHAIN_2, 0, 1])
            if robot in Robot_SMM_1 :
                racks_to_reboot.append(["ci-robot-smm-1"          , LJM_PORT_PSU_SMM_1, 0, 1])
            if robot in Robot_Special_Setup_1 :
                racks_to_reboot.append(["ci-robot-special-setup-1", LJM_PORT_PSU_SPECIAL_SETUP_1, 0, 1])
            if robot in Robot_DAQ_1 :
                racks_to_reboot.append(["ci-robot-daq-1"          , LJM_PORT_PSU_DAQ_1, 0, 1])

        # Turn off the racks
        daq = get_daq_handle(LJM_TYPE_PSU_ALL, connection_type=LJM_CONNECTION_PSU_ALL, id=LJM_ID_PSU_ALL)
        for rack_to_reboot in racks_to_reboot :
            robot_name, rack_port,  value_off, value_on = rack_to_reboot
            logger.info(f"Turning off the drives on the rack under {robot_name}")
            daq.write(rack_port, value_off)

        daq.close()

        # Sleep 5s to be sure the racks are powered off
        time.sleep(5)

        # Restart the racks
        daq = get_daq_handle(LJM_TYPE_PSU_ALL, connection_type=LJM_CONNECTION_PSU_ALL, id=LJM_ID_PSU_ALL)
        for rack_to_reboot in racks_to_reboot :
            robot_name, rack_port, value_off, value_on = rack_to_reboot
            logger.info(f"Turning back on the drives on the rack under {robot_name}")
            daq.write(rack_port, value_on)
        daq.close()

        # Wait till Ethercat shows up and robots are ready
        time.sleep(30)


ROBOT_IP_MAP = {r[1]: r[0] for r in [Robot_Axis_Chain_1, Robot_Axis_Chain_2, Robot_SMM_1, Robot_Special_Setup_1, Robot_DAQ_1]}

# Flag to signal that a reboot is in progress — checked by conftest's connection_checker
# to avoid false "device lost" alarms during intentional power cycles.
reboot_in_progress = threading.Event()

# Default timeouts for reboot_robot (seconds)
REBOOT_TIMEOUT_SEC = 60
DEVICE_INIT_WAIT_SEC = 30


def reboot_robot(mmw, device, reboot_timeout=REBOOT_TIMEOUT_SEC, init_wait=DEVICE_INIT_WAIT_SEC):
    """
    Reboots the robot's power rack and waits for the device to come back online.
    If the device does not come back online, it retries the power cycle once.
    If it still fails, the test is skipped.

    Suppresses ERROR-level logs from motion_master_wrapper and conftest during
    the reboot window, since device-offline and communication-timeout errors are
    expected while the device power-cycles.  Logs are restored once the device is
    back online (or all retries are exhausted).

    Args:
        mmw: Motion Master Wrapper instance.
        device: Device dict with 'ip' and 'id' keys.
        reboot_timeout: Max seconds to wait for the device to reappear (default 60).
        init_wait: Seconds to wait after device is online for full init (default 30).
    """
    device_ip = device['ip']
    device_id = device['id']
    robot_name = ROBOT_IP_MAP.get(device_ip)
    if not robot_name:
        pytest.fail(f"Could not find robot for IP {device_ip} to reboot.")

    # Signal connection_checker to skip checks during reboot
    reboot_in_progress.set()

    # Suppress expected reboot-related error logs
    mmw_logger = logging.getLogger('motion_master_wrapper')
    conftest_logger = logging.getLogger('conftest')
    original_mmw_level = mmw_logger.level
    original_conftest_level = conftest_logger.level
    mmw_logger.setLevel(logging.CRITICAL)
    conftest_logger.setLevel(logging.CRITICAL)

    try:
        max_retries = 2
        for attempt in range(1, max_retries + 1):
            logger.info(f"Rebooting robot for device {device_id} at IP {device_ip} (Attempt {attempt}/{max_retries})")
            reboot_ci_robot([robot_name])

            # Provide time to reboot the slaves and be discovered by the EtherCAT master.
            timeout = time.time() + reboot_timeout
            is_online = False
            logger.info(f"Waiting for device {device_id} to come back online...")
            while time.time() < timeout:
                try:
                    devices_online = mmw.get_devices(device_ip)
                    if devices_online and any(d.get('id') == device_id for d in devices_online):
                        logger.info(f"Device {device_id} is back online.")
                        is_online = True
                        break
                except Exception as e:
                    logger.warning(f"Waiting for device... an error occurred during check: {e}")
                time.sleep(5)

            if is_online:
                logger.info(f"Device {device_id} is online. Waiting for full initialization...")
                time.sleep(init_wait)
                return  # Success, exit the function

            logger.warning(f"Device {device_id} did not come back online after attempt {attempt}.")

        # If the loop completes without the device coming online
        pytest.skip(f"Device {device_id} did not come back online after {max_retries} reboot attempts.")
    finally:
        # Always restore original log levels so non-reboot errors remain visible
        reboot_in_progress.clear()
        mmw_logger.setLevel(original_mmw_level)
        conftest_logger.setLevel(original_conftest_level)
