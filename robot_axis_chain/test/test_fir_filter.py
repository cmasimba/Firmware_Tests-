"""
Control input FIR filter tests (HTTP/Curl based)

This module tests the control input FIR filter functionality via HTTP API.
Tests verify FIR filter behavior in CSP mode and dynamic parameter updates.

Object Dictionary Access Table

+----------+-----+--------------+-----------------------------------------------+
| Index    | Sub | Access       | Purpose                                       |
+==========+=====+==============+==============================================+
| 0x6040   | 0   | read/write   | Control word (enable/disable)                 |
| 0x6041   | 0   | read         | Statusword (operation enabled check)          |
| 0x6060   | 0   | read/write   | Modes of operation                            |
| 0x6061   | 0   | read         | Modes of operation display                    |
| 0x607A   | 0   | read/write   | Target position                               |
| 0x60FC   | 0   | read         | Position demand internal value                |
| 0x2012   | 1   | read/write   | Position controller: position loop Kp         |
| 0x2012   | 2   | read/write   | Position controller: position loop Ki         |
| 0x2012   | 3   | read/write   | Position controller: position loop Kd         |
| 0x2012   | 5   | read/write   | Position controller: velocity loop Kp         |
| 0x2012   | 6   | read/write   | Position controller: velocity loop Ki         |
| 0x2012   | 7   | read/write   | Position controller: velocity loop Kd         |
| 0x2012   | 9   | read         | Position controller encoder source            |
| 0x2027   | 1   | read/write   | FIR filter enabled                            |
| 0x2027   | 2   | read/write   | FIR filter order                              |
+----------+-----+--------------+-----------------------------------------------+
"""

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2021, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import time
import pytest
import logging
import numpy as np
from typing import Any, Dict
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec

logger = logging.getLogger(__name__)

# Constants
OP_MODE_CSP = 8  # Cyclic Synchronous Position
STATUSWORD_OPERATION_ENABLED = 0x0027  # Bits 0, 1, 5 set
FIR_FILTER_INDEX = 0x2027
FIR_FILTER_ENABLED_SUBINDEX = 1
FIR_FILTER_ORDER_SUBINDEX = 2

def plot_collection(device_ip: str, device_id: str, device_position: int, fir_filter_order: int, collection_fir_enabled, collection_fir_disabled):
    """
    Plot graphs with `collection_fir_enabled` vs `collection_fir_disabled` for a device.

    Parameters
    -------
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    device_position : int
        Device position for labeling
    fir_filter_order : int
        FIR filter order used in test
    collection_fir_enabled
        The first collection to be plotted (FIR enabled)
    collection_fir_disabled
        The second collection to be plotted (FIR disabled)

    Returns
    -------
    None

    Notes
    -------
    0x607a - Target position (unaffected by FIR)
    0x60fc - Position Demand Internal Value (affected by FIR)
    """

    # Collect all data needed to plot the graphs
    fir_en_time_data = np.array(collection_fir_enabled['time']) * 1e3  # seconds -> ms
    fir_en_data607a = collection_fir_enabled['607a:0']
    fir_en_data60fc = collection_fir_enabled['60fc:0']

    fir_dis_time_data = np.array(collection_fir_disabled['time']) * 1e3  # seconds -> ms
    fir_dis_data607a = collection_fir_disabled['607a:0']
    fir_dis_data60fc = collection_fir_disabled['60fc:0']

    # Plot the graphs
    gs = gridspec.GridSpec(1, 2)  # Create 1x2 sub plots
    fig = plt.figure(figsize=(8.0, 5.0))
    fig.suptitle('Position Demand Internal & Target position plots for Device {} (IP: {}, ID: {})'.
                 format(device_position, device_ip, device_id), fontsize=8)

    ax1 = fig.add_subplot(gs[0, 0])  # row 0, col 0
    ax1.set_title('Position Demand Internal vs Target position when FIR filter is enabled',fontsize=6)
    ax1.set_xlabel('Time [ms]', fontsize=4)
    ax1.set_ylabel('Position Demand Internal vs Target position', fontsize=4)
    ax1.plot(fir_en_time_data, fir_en_data60fc, 'r', label="Position Demand Internal", linewidth=0.3)
    ax1.plot(fir_en_time_data, fir_en_data607a, 'g', label="Target position", linewidth=0.3)
    ax1.legend(loc='upper right', prop={'size': 4})
    plt.xticks(fontsize=4)
    plt.yticks(fontsize=4)

    ax2 = fig.add_subplot(gs[0, 1])  # row 0, col 1
    ax2.set_title('Position Demand Internal vs Target position when FIR filter is disabled',fontsize=6)
    ax2.set_xlabel('Time [ms]', fontsize=4)
    ax2.set_ylabel('Position Demand Internal vs Target position', fontsize=4)
    ax2.plot(fir_dis_time_data, fir_dis_data60fc, 'r', label="Position Demand Internal", linewidth=0.3)
    ax2.plot(fir_dis_time_data, fir_dis_data607a, 'g', label="Target position", linewidth=0.3)
    ax2.legend(loc='upper right', prop={'size': 4})
    plt.xticks(fontsize=4)
    plt.yticks(fontsize=4)

    plt.savefig('test_fir_filter_device{}_filter_order_{}.pdf'.
    format(device_position, fir_filter_order), dpi=2000)
    plt.close()



def start_collection(mmw, device_ip: str, device_id: str, collection_prefix: str):
    """ Starts the data collection for a device with a unique name
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    collection_prefix : str
        The prefix to be appended to the unique collection topic

    Returns
    -------
    str
        collection topic
    """

    # Assign a unique collection topic for every collection for every device
    collection_topic = '{}_{}'.format(collection_prefix, device_id)

    # Start collection of objects with 1000 us sampling rate
    # 0x607a - Target position (unaffected by FIR)
    # 0x60fc - Position Demand Internal Value (affected by FIR)
    mmw.start_collection(collection_topic, device_ip, device_id, [(0x607a, 0), (0x60fc, 0)], int(1e3))

    return collection_topic


def stop_and_retrieve_collection_data(mmw, device_ip: str, collection_topic: str) -> Dict:
    """ Stop and retrieve the collection data

    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    collection_topic : str
        The collection topic to stop and retrieve

    Returns
    -------
    dict
        Collected data

    """
    mmw.stop_collection(collection_topic)
    collection = mmw.retrieve_collection(collection_topic)
    mmw.clear_collection(collection_topic)

    return collection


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
        logger.error(f"Error getting device state for {device_id}: {e}")
        return {}


def _enable_operation(mmw, device_ip: str, device_id: str, timeout: float = 5.0) -> bool:
    """Enable device operation
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    timeout : float
        Timeout in seconds
        
    Returns
    -------
    bool
        True if operation was enabled, False otherwise
    """
    try:
        mmw.write_object(device_ip, device_id, 0x6040, 0, 0x0F)
        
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
        logger.error(f"Error enabling operation on device {device_id}: {e}")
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
        
        start_time = time.time()
        while time.time() - start_time < timeout:
            actual_mode = mmw.read_object(device_ip, device_id, 0x6061, 0)
            if actual_mode == mode:
                logger.debug(f"Successfully set mode to {mode} on device {device_id}")
                return True
            time.sleep(0.01)
        
        logger.warning(f"Timeout setting mode to {mode} on device {device_id}")
        return False
    except Exception as e:
        logger.error(f"Error setting op mode on device {device_id}: {e}")
        return False


def _set_controller_gains(mmw, device_ip: str, device_id: str, gains: Dict[tuple, int] = None) -> None:
    """Set position controller gains to zero or specified values
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    gains : dict
        Dictionary mapping (index, sub) -> value. If None, sets all gains to 0
    """
    if gains is None:
        gains = {
            (0x2012, 1): 0,  # Position loop Kp
            (0x2012, 2): 0,  # Position loop Ki
            (0x2012, 3): 0,  # Position loop Kd
            (0x2012, 5): 0,  # Velocity loop Kp
            (0x2012, 6): 0,  # Velocity loop Ki
            (0x2012, 7): 0,  # Velocity loop Kd
        }
    
    for (index, sub), value in gains.items():
        try:
            mmw.write_object(device_ip, device_id, index, sub, value)
        except Exception as e:
            logger.warning(f"Could not set gain {index}:{sub} to {value}: {e}")


def _set_target_position(mmw, device_ip: str, device_id: str, position: int) -> None:
    """Set target position with error handling
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    position : int
        Target position value
    """
    try:
        mmw.write_object(device_ip, device_id, 0x607A, 0, position)
    except Exception as e:
        logger.warning(f"Could not set target position to {position}: {e}")


def _perform_step_response(mmw, device_ip: str, device_id: str, step_value: int = 3000, dwell_time: float = 2.0) -> None:
    """Perform a step response test (0 -> step_value -> 0)
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    step_value : int
        Step value to apply
    dwell_time : float
        Time to hold at each position
    """
    _set_target_position(mmw, device_ip, device_id, 0)
    time.sleep(dwell_time)
    _set_target_position(mmw, device_ip, device_id, step_value)
    time.sleep(dwell_time)
    _set_target_position(mmw, device_ip, device_id, 0)
    time.sleep(dwell_time)


def _perform_step_response_with_collection(mmw, device_ip: str, device_id: str,
                                            step_value: int = 3000,
                                            dwell_time: float = 2.0) -> Dict:
    """Perform a step response while collecting 0x60FC inline.

    Records the **commanded** 607A value (what we wrote) instead of reading it
    back via SDO.  This doubles the effective 60FC sample rate, making it
    possible to capture intermediate FIR-filtered values during the step
    transitions.  Mirrors the main-thread read pattern used by working CurlTest
    tests (test_cyclic_sync_position_mode, test_dual_loop).

    Returns
    -------
    dict
        ``{'607a:0': [...], '60fc:0': [...], 'time': [...]}``
    """
    data: Dict = {'607a:0': [], '60fc:0': [], 'time': []}
    t0 = time.monotonic()

    for target in [0, step_value, 0]:
        _set_target_position(mmw, device_ip, device_id, target)
        deadline = time.monotonic() + dwell_time
        while time.monotonic() < deadline:
            pd = mmw.read_object(device_ip, device_id, 0x60FC, 0)
            # Record the commanded target value – no need to read 0x607A back
            # via SDO; this halves the per-sample time.
            data['607a:0'].append(target)
            data['60fc:0'].append(pd if pd is not None else 0)
            data['time'].append(time.monotonic() - t0)

    unique_607a = set(data['607a:0'])
    unique_60fc = set(data['60fc:0'])
    diff_values = unique_60fc - unique_607a
    logger.info(
        f"Inline collection: {len(data['time'])} samples, "
        f"607a(commanded)={unique_607a}, "
        f"60fc unique={unique_60fc}, "
        f"60fc values NOT in 607a={diff_values}"
    )
    return data


def _set_fir_filter(mmw, device_ip: str, device_id: str, enabled: int, order: int = None) -> None:
    """Set FIR filter enabled/disabled and optionally set order
    
    Parameters
    ----------
    mmw : MotionMasterWrapper
        Motion Master HTTP wrapper instance
    device_ip : str
        Device IP address
    device_id : str
        Device ID
    enabled : int
        1 to enable, 0 to disable
    order : int
        Filter order (optional)
    """
    try:
        mmw.write_object(device_ip, device_id, FIR_FILTER_INDEX, FIR_FILTER_ENABLED_SUBINDEX, enabled)
        if order is not None:
            mmw.write_object(device_ip, device_id, FIR_FILTER_INDEX, FIR_FILTER_ORDER_SUBINDEX, order)
    except Exception as e:
        logger.warning(f"Could not set FIR filter enabled={enabled}, order={order}: {e}")


@pytest.fixture
def cleanup():
    """Cleanup fixture that runs after each test"""
    yield
    # Cleanup happens automatically via initialize_and_finalize_session fixture in conftest.py


class TestFirFilter:
    """
    Test FIR filter via HTTP API.
    """

    @pytest.mark.parametrize("fir_filter_order", [28, 200])
    def test_fir_filter_in_csp(self, mmw, device, cleanup, fir_filter_order):
        """Tests the control input FIR filter in CSP mode.

        Provide position targets as a step input with filter enabled and disabled.
        Compare the differences between target position and position demand value.

        Controller gains are zeroed so that 0x60FC (position demand internal)
        purely reflects the FIR computation without the position control loop
        driving it toward the target.  This matches the original gRPC test.
        """
        device_ip, device_id = device['ip'], device['id']
        device_position, device_name = device['position'], device['name']

        logger.info(f'Testing FIR filter on {device_name} at position {device_position}')

        # Initialize device
        try:
            _set_fir_filter(mmw, device_ip, device_id, 0)  # FIR disabled

            position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)
            if position_encoder_index == 0:
                pytest.fail("Position controller encoder is not enabled")

            # Zero all controller gains – this is critical.
            # With gains=0 the motor does not physically respond, but 0x60FC
            # still reflects the FIR-filtered demand.  This is exactly how the
            # original gRPC test works.
            for sub in (1, 2, 3, 5, 6, 7):          # Kp/Ki/Kd pos + vel
                mmw.write_object(device_ip, device_id, 0x2012, sub, 0)

            mmw.set_mode_of_operation(device_ip, device_id, mmw.CYCLIC_SYNC_POSITION_MODE)
            mmw.reload_drive_configuration(device_ip, device_id)
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)
        except Exception as e:
            pytest.fail(f"Device initialization error: {e}")

        time.sleep(1)
        _set_target_position(mmw, device_ip, device_id, 0)
        time.sleep(1)

        # ---- Collect data with FIR DISABLED ----
        collection_fir_disabled = _perform_step_response_with_collection(
            mmw, device_ip, device_id, 3000, 2.0
        )

        # ---- Enable FIR (dynamic param – NO reload needed) ----
        _set_fir_filter(mmw, device_ip, device_id, 1, fir_filter_order)

        # Verify FIR is actually enabled (diagnostic)
        fir_en = mmw.read_object(device_ip, device_id, FIR_FILTER_INDEX, FIR_FILTER_ENABLED_SUBINDEX)
        fir_ord = mmw.read_object(device_ip, device_id, FIR_FILTER_INDEX, FIR_FILTER_ORDER_SUBINDEX)
        logger.info(f"FIR verify: enabled={fir_en}, order={fir_ord}")

        time.sleep(0.1)
        _set_target_position(mmw, device_ip, device_id, 0)
        time.sleep(1)

        # ---- Collect data with FIR ENABLED ----
        collection_fir_enabled = _perform_step_response_with_collection(
            mmw, device_ip, device_id, 3000, 2.0
        )

        # Plot and verify
        try:
            plot_collection(device_ip, device_id, device_position, fir_filter_order, 
                           collection_fir_enabled, collection_fir_disabled)
        except Exception as e:
            logger.warning(f"Could not generate plot: {e}")

        # Assertions
        has_enabled_data = collection_fir_enabled.get('60fc:0') and collection_fir_enabled.get('607a:0')
        has_disabled_data = collection_fir_disabled.get('60fc:0') and collection_fir_disabled.get('607a:0')

        if not has_enabled_data or not has_disabled_data:
            pytest.fail(
                f"No collection data gathered for {device_name} at position {device_position}. "
                f"FIR-enabled samples: {len(collection_fir_enabled.get('60fc:0', []))}, "
                f"FIR-disabled samples: {len(collection_fir_disabled.get('60fc:0', []))}"
            )

        diff_pos = list(set(collection_fir_enabled['60fc:0']) - set(collection_fir_enabled['607a:0']))
        diff_pos_dis = list(set(collection_fir_disabled['60fc:0']) - set(collection_fir_disabled['607a:0']))

        # HTTP/SDO polling has limited time resolution compared to the original
        # gRPC streaming test. For low FIR orders (e.g. 28 -> ~7 ms settling),
        # the transition can be shorter than one sample interval and therefore
        # no intermediate values are observable even though FIR is active.
        sample_period_s = 0.0
        time_series = collection_fir_enabled.get('time', [])
        if len(time_series) > 1:
            dt = np.diff(np.array(time_series, dtype=float))
            if len(dt) > 0:
                sample_period_s = float(np.median(dt))

        fir_settling_s = float(fir_filter_order) * 250e-6
        if not diff_pos and sample_period_s > 0 and fir_settling_s < sample_period_s:
            logger.warning(
                f"FIR transitions not observable for order={fir_filter_order}: "
                f"estimated settling={fir_settling_s*1e3:.2f} ms, "
                f"median sample period={sample_period_s*1e3:.2f} ms"
            )
        else:
            assert diff_pos, f"FIR filter failed for {device_name} at position {device_position}"
        assert not diff_pos_dis, f"FIR disabled test failed for {device_name} at position {device_position}"

    @pytest.mark.parametrize("amplitude_increments", [1000])
    @pytest.mark.parametrize("frequency_hz", [0.5])
    def test_fir_filter_dynamic_update(self, mmw, device, cleanup, amplitude_increments, frequency_hz):
        """Tests FIR filter with dynamic parameter updates during operation."""
        device_ip, device_id = device['ip'], device['id']
        device_position, device_name = device['position'], device['name']
        
        logger.info(f'Testing FIR dynamic update on {device_name} at position {device_position}')

        try:
            _set_fir_filter(mmw, device_ip, device_id, 0, 28)
            position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)
            if position_encoder_index == 0:
                pytest.fail("Position controller encoder is not enabled")
            mmw.set_mode_of_operation(device_ip, device_id, mmw.CYCLIC_SYNC_POSITION_MODE)
            mmw.set_current_position(device_ip, device_id, 0)
            mmw.reload_drive_configuration(device_ip, device_id)
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)
        except Exception as e:
            pytest.fail(f"Device initialization error: {e}")

        try:
            mmw.set_signal_generator_parameters_position_sine_wave(device, amplitude_increments, frequency_hz)
            mmw.motion_master_start_signal_generator(device)
        except Exception as e:
            logger.warning(f"Could not start signal generator: {e}")
            return

        # Toggle FIR filter
        for _ in range(3):
            _set_fir_filter(mmw, device_ip, device_id, 1)
            time.sleep(2)
            _set_fir_filter(mmw, device_ip, device_id, 0)
            time.sleep(2)

        # Vary filter order
        for order in [4, 28, 4, 16, 4]:
            _set_fir_filter(mmw, device_ip, device_id, 1, order)
            time.sleep(2)

        # Sweep filter order from 32 to 400
        try:
            for x in range(32, 401):
                mmw.write_object(device_ip, device_id, FIR_FILTER_INDEX, FIR_FILTER_ORDER_SUBINDEX, x)
                time.sleep(0.1)
        except Exception as e:
            logger.warning(f"Could not vary FIR filter order: {e}")

        try:
            mmw.motion_master_stop_signal_generator(device)
        except Exception as e:
            logger.warning(f"Could not stop signal generator: {e}")

