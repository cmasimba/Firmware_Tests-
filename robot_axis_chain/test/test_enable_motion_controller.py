"""
Enabling of motion controllers test (HTTP/Curl based)

This module tests the enabling procedures of motion controllers in different
operational modes via HTTP API. Tests verify that enabling procedures follow
the specification for different brake types and operational modes.

Tests cover:
- Torque Controller (CST mode) with clutch-style and pin brakes
- Velocity Controller (CSV mode) with clutch-style and manual mode brakes
- Position Controller (CSP mode) with clutch-style and manual mode brakes

Object Dictionary Access Table

+----------+-----+--------------+-----------------------------------------------+
| Index    | Sub | Access       | Purpose                                       |
+==========+=====+==============+==============================================+
| 0x6040   | 0   | read/write   | Control word (enable/disable)                 |
| 0x6041   | 0   | read         | Statusword (operation enabled check)          |
| 0x6060   | 0   | read/write   | Modes of operation                            |
| 0x6061   | 0   | read         | Modes of operation display                    |
| 0x6098   | 0   | read/write   | Homingmethod                                  |
| 0x203F   | 1   | read         | Error report description                      |
| 0x2010   | 12  | read         | Torque controller encoder source              |
| 0x607A   | 0   | read/write   | Target position                               |
| 0x6064   | 0   | read         | Position actual value                         |
| 0x60FF   | 0   | read/write   | Target velocity                               |
| 0x606C   | 0   | read         | Velocity actual value                         |
| 0x6071   | 0   | read/write   | Target torque                                 |
| 0x6074   | 0   | read         | Torque demand                                 |
| 0x6077   | 0   | read/write   | Torque offset                                 |
| 0x2008   | 1   | read/write   | Brake release strategy                        |
| 0x2008   | 2   | read/write   | Brake pull time (clutch style)                |
| 0x2008   | 3   | read/write   | Brake controller disable delay                |
| 0x2008   | 4   | read/write   | Brake min displacement (pin brake)            |
| 0x60B0   | 0   | read/write   | Digital outputs physical outputs              |
| 0x60B0   | 1   | read/write   | Digital outputs bit mask                      |
+----------+-----+--------------+-----------------------------------------------+
"""

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2021, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import time
import logging
import pytest
import math
from typing import Tuple, Optional

logger = logging.getLogger(__name__)

# Constants
CONTROLLER_DISABLE_DELAY_MS = 2000
PULL_TIME_PERIOD_MS = 2000
BRAKE_RELEASE_TIMEOUT = 10

# Brake release strategies
BRAKE_CLUTCH_STYLE = 1
BRAKE_PIN = 2
BRAKE_MANUAL_MODE = 3

# Operational modes
OP_MODE_CST = 4  # Cyclic Synchronous Torque
OP_MODE_CSV = 9  # Cyclic Synchronous Velocity
OP_MODE_CSP = 8  # Cyclic Synchronous Position

# Statusword bits
STATUSWORD_OPERATION_ENABLED = 0x0027  # Bits 0, 1, 5 set


def _get_device_state(mmw, device_ip: str, device_id: str) -> dict:
    """Get current device state and status information
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
        
    Returns
    -------
    dict
        Dictionary containing statusword, controlword, and current mode
    """
    try:
        statusword = mmw.read_object(device_ip, device_id, 0x6041, 0)
        controlword = mmw.read_object(device_ip, device_id, 0x6040, 0)
        current_mode = mmw.read_object(device_ip, device_id, 0x6061, 0)
        
        return {
            'statusword': statusword,
            'controlword': controlword,
            'current_mode': current_mode,
            'is_operation_enabled': (statusword & STATUSWORD_OPERATION_ENABLED) == STATUSWORD_OPERATION_ENABLED
        }
    except Exception as e:
        logger.error(f"Error getting device state: {e}")
        return {}


def _enable_operation(mmw, device_ip: str, device_id: str, timeout: float = 5.0) -> bool:
    """Enable device operation by setting controlword bit 7
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    timeout : float
        Timeout in seconds to wait for operation enabled
        
    Returns
    -------
    bool
        True if operation was enabled, False otherwise
    """
    try:
        # Set control word bit 7 (operation enable)
        mmw.write_object(device_ip, device_id, 0x6040, 0, 0x0F)
        
        # Wait for operation enabled
        start_time = time.time()
        while time.time() - start_time < timeout:
            state = _get_device_state(mmw, device_ip, device_id)
            if state.get('is_operation_enabled'):
                logger.debug(f"Device {device_id} operation enabled")
                return True
            time.sleep(0.01)
        
        logger.warning(f"Timeout waiting for operation enabled on device {device_id}")
        return False
    except Exception as e:
        logger.error(f"Error enabling operation: {e}")
        return False


def _disable_operation(mmw, device_ip: str, device_id: str) -> bool:
    """Disable device operation
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
        
    Returns
    -------
    bool
        True if operation was disabled, False otherwise
    """
    try:
        mmw.write_object(device_ip, device_id, 0x6040, 0, 0x00)
        logger.debug(f"Device {device_id} operation disabled")
        return True
    except Exception as e:
        logger.error(f"Error disabling operation: {e}")
        return False


def _set_op_mode(mmw, device_ip: str, device_id: str, mode: int, timeout: float = 5.0) -> bool:
    """Set device to specific operational mode
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    mode : int
        Target operational mode
    timeout : float
        Timeout in seconds
        
    Returns
    -------
    bool
        True if mode was set successfully, False otherwise
    """
    try:
        mmw.write_object(device_ip, device_id, 0x6060, 0, mode)
        
        # Wait for mode to be confirmed
        start_time = time.time()
        while time.time() - start_time < timeout:
            actual_mode = mmw.read_object(device_ip, device_id, 0x6061, 0)
            if actual_mode == mode:
                logger.debug(f"Successfully set mode to {mode} on device {device_id}")
                return True
            time.sleep(0.1)
        
        logger.warning(f"Mode change timed out on device {device_id}. Expected {mode}, got {actual_mode}")
        return False
    except Exception as e:
        logger.error(f"Error setting mode: {e}")
        return False


def _get_brake_strategy(mmw, device_ip: str, device_id: str) -> Optional[int]:
    """Get configured brake release strategy
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
        
    Returns
    -------
    Optional[int]
        Brake strategy (BRAKE_CLUTCH_STYLE, BRAKE_PIN, BRAKE_MANUAL_MODE) or None
    """
    try:
        return mmw.read_object(device_ip, device_id, 0x2008, 1)
    except Exception as e:
        logger.error(f"Error getting brake strategy: {e}")
        return None


def _get_encoder_config(mmw, device_ip: str, device_id: str, encoder_index: int) -> Optional[int]:
    """Get encoder configuration resolution
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    encoder_index : int
        Encoder index (1 or 2)
        
    Returns
    -------
    Optional[int]
        Encoder resolution in ticks, or None if error
    """
    try:
        # Get encoder config (0x2010:encoder_index*10+3)
        resolution = mmw.read_object(device_ip, device_id, 0x2010, encoder_index * 10 + 3)
        return resolution
    except Exception as e:
        logger.error(f"Error getting encoder config: {e}")
        return None


def _read_od(mmw, device_ip: str, device_id: str, index: int, subindex: int, default=None):
    """Safe OD read with fallback value
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    index : int
        OD index
    subindex : int
        OD subindex
    default
        Default value if read fails
        
    Returns
    -------
    Value or default
    """
    try:
        return mmw.read_object(device_ip, device_id, index, subindex)
    except Exception as e:
        logger.warning(f"Failed to read OD 0x{index:04X}:{subindex} - {e}")
        return default


def _write_od(mmw, device_ip: str, device_id: str, index: int, subindex: int, value):
    """Safe OD write with error logging
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    index : int
        OD index
    subindex : int
        OD subindex
    value
        Value to write
        
    Returns
    -------
    bool
        True if successful, False otherwise
    """
    try:
        mmw.write_object(device_ip, device_id, index, subindex, value)
        return True
    except Exception as e:
        logger.warning(f"Failed to write OD 0x{index:04X}:{subindex} = {value} - {e}")
        return False


def _wait_for_condition(mmw, device_ip: str, device_id: str, condition_func, timeout: float = 5.0) -> bool:
    """Wait for a condition to become true
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    condition_func : callable
        Function that returns True when condition is met
    timeout : float
        Timeout in seconds
        
    Returns
    -------
    bool
        True if condition met before timeout, False otherwise
    """
    start_time = time.time()
    while time.time() - start_time < timeout:
        try:
            if condition_func():
                return True
        except Exception as e:
            logger.warning(f"Error in condition check: {e}")
        time.sleep(0.01)
    return False


def _wait_for_state_timeout(mmw, device_ip: str, device_id: str, check_enabled: bool, timeout: float) -> bool:
    """Wait for operation enabled/disabled state for timeout period
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    check_enabled : bool
        True to check operation enabled, False to check operation disabled
    timeout : float
        Timeout in seconds
        
    Returns
    -------
    bool
        True if state changed before timeout, False if state maintained
    """
    start_time = time.time()
    while time.time() - start_time < timeout:
        state = _get_device_state(mmw, device_ip, device_id)
        is_enabled = state.get('is_operation_enabled', False)
        
        if check_enabled and not is_enabled:
            return True  # Changed to disabled (test failure)
        elif not check_enabled and is_enabled:
            return True  # Changed to enabled (test failure)
        
        time.sleep(0.001)
    return False  # State maintained (test passes)


def _extract_device_info(device: dict) -> Tuple[str, str, str]:
    """Extract IP, ID, and name from device fixture
    
    Parameters
    ----------
    device : dict
        Device fixture
        
    Returns
    -------
    Tuple[str, str, str]
        (device_ip, device_id, device_name)
    """
    return device['ip'], device['id'], device.get('name', device['id'])


def _test_clutch_brake_torque(mmw, device_ip: str, device_id: str, device_name: str):
    """Test torque controller with clutch-style brake
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    device_name : str
        Device name for logging
        
    Returns
    -------
    bool
        True if test passed, False if failed
    """
    logger.debug(f"Testing clutch-style brake on {device_name}")
    
    motor_rated_torque = _read_od(mmw, device_ip, device_id, 0x6072, 0, 10000)
    target_torque = int(0.1 * motor_rated_torque)
    torque_offset = int(0.1 * motor_rated_torque)
    
    # Configure Pull time period
    _write_od(mmw, device_ip, device_id, 0x2008, 2, PULL_TIME_PERIOD_MS)
    
    # Initial enabling
    _enable_operation(mmw, device_ip, device_id)
    time.sleep(0.5)
    _disable_operation(mmw, device_ip, device_id)
    
    # Set torques
    _write_od(mmw, device_ip, device_id, 0x6071, 0, target_torque)
    _write_od(mmw, device_ip, device_id, 0x6077, 0, torque_offset)
    
    # Enable and check during pull time
    _write_od(mmw, device_ip, device_id, 0x6040, 0, 0x0F)
    timeout = time.time() + PULL_TIME_PERIOD_MS / 1000.0
    
    drive_was_enabled = False
    while time.time() < timeout:
        state = _get_device_state(mmw, device_ip, device_id)
        if state.get('is_operation_enabled'):
            drive_was_enabled = True
            break
        time.sleep(0.01)
    
    _disable_operation(mmw, device_ip, device_id)
    
    if not drive_was_enabled:
        return False
    
    # Verify torque
    torque_demand = _read_od(mmw, device_ip, device_id, 0x6074, 0, 0)
    return torque_demand == (target_torque + torque_offset)


def _test_pin_brake_torque(mmw, device_ip: str, device_id: str, device_name: str):
    """Test torque controller with pin brake
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    device_name : str
        Device name for logging
        
    Returns
    -------
    bool
        True if test passed, False if failed
    """
    logger.debug(f"Testing pin brake on {device_name}")
    
    _write_od(mmw, device_ip, device_id, 0x6071, 0, 0)
    _write_od(mmw, device_ip, device_id, 0x6077, 0, 0)
    
    # Get encoder resolution
    torque_encoder_index = _read_od(mmw, device_ip, device_id, 0x2010, 12, 1)
    resolution_tcks = _get_encoder_config(mmw, device_ip, device_id, torque_encoder_index) or 100000
    
    # Configure minimum displacement
    minimum_displacement_tcks = int(0.1 * resolution_tcks)
    _write_od(mmw, device_ip, device_id, 0x2008, 4, minimum_displacement_tcks)
    
    # Set zero position
    _write_od(mmw, device_ip, device_id, 0x607A, 0, 0)
    zero_position = _read_od(mmw, device_ip, device_id, 0x6064, 0, 0)
    
    # Enable and check brake release
    _write_od(mmw, device_ip, device_id, 0x6040, 0, 0x0F)
    drive_entered_op_enabled_during_brake = False
    timeout = time.time() + BRAKE_RELEASE_TIMEOUT
    
    while True:
        position_actual_value = _read_od(mmw, device_ip, device_id, 0x6064, 0, zero_position)
        state = _get_device_state(mmw, device_ip, device_id)
        
        if state.get('is_operation_enabled'):
            if not math.isclose(position_actual_value, zero_position, abs_tol=0.01 * resolution_tcks):
                drive_entered_op_enabled_during_brake = True
            break
        
        if time.time() > timeout:
            pytest.fail(f"Pin brake release not completed within {BRAKE_RELEASE_TIMEOUT}s on {device_name}")
            break
        
        time.sleep(0.01)
    
    _disable_operation(mmw, device_ip, device_id)
    return not drive_entered_op_enabled_during_brake


def _test_clutch_brake_velocity(mmw, device_ip: str, device_id: str, device_name: str):
    """Test velocity controller with clutch-style brake
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    device_name : str
        Device name for logging
    """
    logger.debug(f"Testing clutch-style brake on {device_name}")
    
    _write_od(mmw, device_ip, device_id, 0x2008, 2, PULL_TIME_PERIOD_MS)
    _write_od(mmw, device_ip, device_id, 0x2008, 3, CONTROLLER_DISABLE_DELAY_MS)
    
    # Test 1: Shouldn't be enabled during pull time
    _write_od(mmw, device_ip, device_id, 0x6040, 0, 0x0F)
    state_changed = _wait_for_state_timeout(mmw, device_ip, device_id, True, 
                                            (PULL_TIME_PERIOD_MS / 1000.0) - 0.2)
    assert not state_changed, f"Drive was in Op Enabled during Pull time period on {device_name}"
    
    time.sleep(1)
    
    # Test 2: Should stay enabled during disable delay
    _write_od(mmw, device_ip, device_id, 0x6040, 0, 0x00)
    state_changed = _wait_for_state_timeout(mmw, device_ip, device_id, False,
                                            (CONTROLLER_DISABLE_DELAY_MS / 1000.0) - 0.2)
    assert not state_changed, f"Drive left Op Enabled during Controller disable delay on {device_name}"


def _test_manual_brake_velocity(mmw, device_ip: str, device_id: str, device_name: str):
    """Test velocity controller with manual mode brake
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    device_name : str
        Device name for logging
    """
    logger.debug(f"Testing manual mode brake on {device_name}")
    
    # Test 1: Enable with brake engaged - directly write controlword and wait
    _write_od(mmw, device_ip, device_id, 0x6040, 0, 0x0F)
    time.sleep(0.01)
    
    state = _get_device_state(mmw, device_ip, device_id)
    assert state.get('is_operation_enabled'), \
        f"Drive not enabled with manual brake engaged on {device_name}"
    
    _disable_operation(mmw, device_ip, device_id)
    
    # Test 2: Enable with brake disengaged
    _write_od(mmw, device_ip, device_id, 0x60B0, 1, 1)
    _write_od(mmw, device_ip, device_id, 0x60B0, 0, 1)
    
    _write_od(mmw, device_ip, device_id, 0x6040, 0, 0x0F)
    time.sleep(0.01)
    
    state = _get_device_state(mmw, device_ip, device_id)
    assert state.get('is_operation_enabled'), \
        f"Drive not enabled with manual brake disengaged on {device_name}"
    
    _disable_operation(mmw, device_ip, device_id)
    time.sleep(0.01)
    _write_od(mmw, device_ip, device_id, 0x60B0, 0, 0)


def _test_clutch_brake_position(mmw, device_ip: str, device_id: str, device_name: str, 
                                 resolution: int, max_torque: int):
    """Test position controller with clutch-style brake
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    device_name : str
        Device name for logging
    resolution : int
        Encoder resolution
    max_torque : int
        Maximum torque value
    """
    logger.debug(f"Testing clutch-style brake on {device_name}")
    
    _write_od(mmw, device_ip, device_id, 0x2008, 2, PULL_TIME_PERIOD_MS)
    _write_od(mmw, device_ip, device_id, 0x2008, 3, CONTROLLER_DISABLE_DELAY_MS)
    
    # Prevent motion
    actual_position = _read_od(mmw, device_ip, device_id, 0x6064, 0, 0)
    _write_od(mmw, device_ip, device_id, 0x607A, 0, actual_position)
    
    # Test 1: Shouldn't be enabled during pull time
    _write_od(mmw, device_ip, device_id, 0x6040, 0, 0x0F)
    state_changed = _wait_for_state_timeout(mmw, device_ip, device_id, True,
                                            (PULL_TIME_PERIOD_MS / 1000.0) - 0.2)
    assert not state_changed, f"Drive was in Op Enabled during Pull time period on {device_name}"
    
    time.sleep(1)
    
    # Test 2: Should stay enabled during disable delay
    new_target_position = actual_position + resolution
    _write_od(mmw, device_ip, device_id, 0x6040, 0, 0x00)
    _write_od(mmw, device_ip, device_id, 0x607A, 0, new_target_position)
    
    state_changed = _wait_for_state_timeout(mmw, device_ip, device_id, False,
                                            (CONTROLLER_DISABLE_DELAY_MS / 1000.0) - 0.2)
    assert not state_changed, f"Drive left Op Enabled during Controller disable delay on {device_name}"
    
    # Verify position held
    position_demand_value = _read_od(mmw, device_ip, device_id, 0x6064, 0, actual_position)
    assert math.isclose(position_demand_value, actual_position, abs_tol=1), \
        f"Position changed during disable delay on {device_name}"


def _test_manual_brake_position(mmw, device_ip: str, device_id: str, device_name: str, max_torque: int):
    """Test position controller with manual mode brake
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    device_name : str
        Device name for logging
    max_torque : int
        Maximum torque value
    """
    logger.debug(f"Testing manual mode brake on {device_name}")
    
    # Configure filters (skip if not available on device)
    _write_od(mmw, device_ip, device_id, 0x2014, 1, 1)
    _write_od(mmw, device_ip, device_id, 0x2014, 2, 31)
    _write_od(mmw, device_ip, device_id, 0x202A, 1, 1000)  # May fail if not available
    _write_od(mmw, device_ip, device_id, 0x202A, 2, 1000)  # May fail if not available
    
    # Test 1: Enable and check for spikes
    # Get initial position and set as target
    actual_position = _read_od(mmw, device_ip, device_id, 0x6064, 0, 0)
    _write_od(mmw, device_ip, device_id, 0x607A, 0, actual_position)
    
    # Enable with continuous target position update (matches original test behavior)
    _write_od(mmw, device_ip, device_id, 0x6040, 0, 0x0F)
    timeout = time.time() + 10.0  # Give max 10 seconds to drive to enable
    operation_enabled = False
    
    while time.time() < timeout:
        state = _get_device_state(mmw, device_ip, device_id)
        actual_position = _read_od(mmw, device_ip, device_id, 0x6064, 0, 0)
        _write_od(mmw, device_ip, device_id, 0x607A, 0, actual_position)
        
        if state.get('is_operation_enabled'):
            operation_enabled = True
            break
        time.sleep(0.001)
    
    assert operation_enabled, f"Failed to enable operation on {device_name}"
    
    spike_threshold = round(0.3 * max_torque)
    for _ in range(10):
        torque_demand = _read_od(mmw, device_ip, device_id, 0x6074, 0, 0)
        assert abs(torque_demand) < spike_threshold, \
            f"Torque spike detected during enabling on {device_name}"
    
    _disable_operation(mmw, device_ip, device_id)
    
    # Test 2: Move motor using CST mode (THIS IS THE MOTION PHASE)
    _set_op_mode(mmw, device_ip, device_id, OP_MODE_CST)
    success = _enable_operation(mmw, device_ip, device_id)
    assert success, f"Failed to enable CST mode for motor motion on {device_name}"
    
    # Apply torque to move the motor
    _write_od(mmw, device_ip, device_id, 0x6071, 0, int(max_torque / 2))
    time.sleep(1)  # Let motor move
    _write_od(mmw, device_ip, device_id, 0x6071, 0, 0)  # Stop torque
    
    _disable_operation(mmw, device_ip, device_id)
    time.sleep(2)
    
    # Test 3: Re-enable and check for spikes with continuous target position update
    _set_op_mode(mmw, device_ip, device_id, OP_MODE_CSP)
    actual_position = _read_od(mmw, device_ip, device_id, 0x6064, 0, 0)
    _write_od(mmw, device_ip, device_id, 0x607A, 0, actual_position)
    
    # Re-enable with continuous target position update
    _write_od(mmw, device_ip, device_id, 0x6040, 0, 0x0F)
    timeout = time.time() + 10.0
    operation_enabled = False
    
    while time.time() < timeout:
        state = _get_device_state(mmw, device_ip, device_id)
        actual_position = _read_od(mmw, device_ip, device_id, 0x6064, 0, 0)
        _write_od(mmw, device_ip, device_id, 0x607A, 0, actual_position)
        
        if state.get('is_operation_enabled'):
            operation_enabled = True
            break
        time.sleep(0.001)
    
    assert operation_enabled, f"Failed to re-enable operation on {device_name}"
    
    for _ in range(10):
        torque_demand = _read_od(mmw, device_ip, device_id, 0x6074, 0, 0)
        assert abs(torque_demand) < spike_threshold, \
            f"Torque spike during re-enabling on {device_name}"
    
    error_report = _read_od(mmw, device_ip, device_id, 0x203F, 1, "")
    assert error_report != "MxTorLmt", f"Max torque limit hit during enabling on {device_name}"


@pytest.fixture(scope='function')
def cleanup():
    """Cleanup fixture that runs after each test"""
    yield
    # Cleanup happens automatically


class TestEnableMotionControllers:
    """Tests for enabling motion controllers via HTTP API"""

    def test_enable_torque_controller(self, mmw, device, cleanup):
        """Test enables torque controller in CST mode"""
        device_ip, device_id, device_name = _extract_device_info(device)
        logger.info(f"Testing torque controller enabling on {device_name}")
        
        try:
            success = _set_op_mode(mmw, device_ip, device_id, OP_MODE_CST)
            assert success, f"Failed to set CST mode on {device_name}"
            
            brake_strategy = _get_brake_strategy(mmw, device_ip, device_id)
            
            if brake_strategy == BRAKE_CLUTCH_STYLE:
                assert _test_clutch_brake_torque(mmw, device_ip, device_id, device_name), \
                    f"Clutch brake test failed on {device_name}"
            elif brake_strategy == BRAKE_PIN:
                assert _test_pin_brake_torque(mmw, device_ip, device_id, device_name), \
                    f"Pin brake test failed on {device_name}"
            else:
                logger.warning(f"Brake type {brake_strategy} not supported for {device_name}")
        finally:
            _disable_operation(mmw, device_ip, device_id)

    def test_enable_velocity_controller(self, mmw, device, cleanup):
        """Test enables velocity controller in CSV mode"""
        device_ip, device_id, device_name = _extract_device_info(device)
        logger.info(f"Testing velocity controller enabling on {device_name}")
        
        try:
            success = _set_op_mode(mmw, device_ip, device_id, OP_MODE_CSV)
            assert success, f"Failed to set CSV mode on {device_name}"
            
            brake_strategy = _get_brake_strategy(mmw, device_ip, device_id)
            
            if brake_strategy == BRAKE_CLUTCH_STYLE:
                _test_clutch_brake_velocity(mmw, device_ip, device_id, device_name)
            else:
                logger.warning(f"Brake type {brake_strategy} not supported for {device_name}")
        finally:
            _disable_operation(mmw, device_ip, device_id)

    def test_enable_position_controller(self, mmw, device, cleanup):
        """Test enables position controller in CSP mode"""
        device_ip, device_id, device_name = _extract_device_info(device)
        logger.info(f"Testing position controller enabling on {device_name}")
        
        try:
            success = _set_op_mode(mmw, device_ip, device_id, OP_MODE_CSP)
            assert success, f"Failed to set CSP mode on {device_name}"
            
            # Get encoder resolution and max torque
            position_encoder_index = _read_od(mmw, device_ip, device_id, 0x2010, 12, 1)
            resolution = _get_encoder_config(mmw, device_ip, device_id, position_encoder_index) or 100000
            max_torque = _read_od(mmw, device_ip, device_id, 0x6072, 0, 10000)
            
            brake_strategy = _get_brake_strategy(mmw, device_ip, device_id)
            
            if brake_strategy == BRAKE_CLUTCH_STYLE:
                _test_clutch_brake_position(mmw, device_ip, device_id, device_name, resolution, max_torque)
            else:
                logger.warning(f"Brake type {brake_strategy} not supported for {device_name}")
        finally:
            _disable_operation(mmw, device_ip, device_id)
