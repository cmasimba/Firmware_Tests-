__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""
Encoder Tests (iC-MU)

Validates iC-MU encoder functionality on Synapticon Circulo drives:
  1. Magnet distance — magnet within operational range (19–196)
  2. Raw data linearity — master/nonius coherence during motor rotation
  3. Continuous register reading — consistent iC-MU register communication
  4. Continuous calibration mode change — reliable BiSS mode switching
"""

import logging
import math
import time
from itertools import groupby
from math import exp, log

import numpy as np
import pytest
from scipy import stats
from scipy.stats import pearsonr

logger = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# iC-MU constants
# ---------------------------------------------------------------------------

ENCODER_REGISTER_COMMUNICATION = 0
ICMU_CALIBRATION_CMD           = 1

CONFIGURATION_MODE = 0
RAW_MODE           = 1
STANDARD_MODE      = 2

DEFAULT_SLAVE_ADDRESS = 0
ENCODER_TYPE_BISS     = 4

# Register bit-field descriptors: {"address", "lsb", "msb"}
ICMU_PARAM_MPC      = {"address": 0x0F, "lsb": 0, "msb": 3}
ICMU_PARAM_SPO_MT   = {"address": 0x0F, "lsb": 4, "msb": 7}
ICMU_PARAM_OUT_MSB  = {"address": 0x11, "lsb": 0, "msb": 4}
ICMU_PARAM_MODE_ST  = {"address": 0x12, "lsb": 4, "msb": 5}
ICMU_PARAM_ACGAIN_M = {"address": 0x2B, "lsb": 3, "msb": 4}
ICMU_PARAM_AFGAIN_M = {"address": 0x2B, "lsb": 0, "msb": 2}
ICMU_PARAM_ACGAIN_N = {"address": 0x2F, "lsb": 3, "msb": 4}
ICMU_PARAM_AFGAIN_N = {"address": 0x2F, "lsb": 0, "msb": 2}

CIRCULO_7_FW_IDS = [
    "8502", "8504", "8506", "8508", "8512",
    "8516", "8518", "8520", "8522", "8524",
    "8602", "8604", "8606", "8608", "8612",
    "8616", "8618", "8620", "8622", "8624",
]

NUM_DATA_SAMPLES          = 200
COARSE_GAIN_LOOKUP        = [4.4, 7.8, 12.4, 20.7]
REGISTER_READ_RETRIES     = 5
REGISTER_READ_RETRY_DELAY = 1.0  # seconds

# ---------------------------------------------------------------------------
# Register I/O helpers
# ---------------------------------------------------------------------------

def read_icmu_register(mmw, device_ip, device_id, encoder_index,
                       register_address, slave_address=DEFAULT_SLAVE_ADDRESS):
    """Read a single 8-bit iC-MU register via BiSS OS command.

    Retries up to REGISTER_READ_RETRIES times — the BiSS bus may be busy
    with position data transfers between attempts.
    """
    b2 = slave_address << 1  # bit 0 = 0 -> read
    command = f"{ENCODER_REGISTER_COMMUNICATION}, {encoder_index}, {b2}, {register_address}, 0, 0, 0, 0"

    last_error = None
    for attempt in range(REGISTER_READ_RETRIES):
        response = mmw.run_os_command(device_ip, device_id, command)

        if isinstance(response, set):
            last_error = str(response)
            time.sleep(REGISTER_READ_RETRY_DELAY)
            continue

        if isinstance(response, dict):
            if 'error' in response:
                last_error = response['error']
                time.sleep(REGISTER_READ_RETRY_DELAY)
                continue
            return response.get('value', response.get('registerValue', 0))

        if isinstance(response, (int, float)):
            return int(response)

        last_error = f"Unexpected response type {type(response).__name__}: {response}"
        time.sleep(REGISTER_READ_RETRY_DELAY)

    raise RuntimeError(
        f"OS command failed reading register 0x{register_address:02X} after "
        f"{REGISTER_READ_RETRIES} attempts: {last_error}"
    )


def write_icmu_register(mmw, device_ip, device_id, encoder_index,
                        register_address, value, slave_address=DEFAULT_SLAVE_ADDRESS):
    """Write a single 8-bit iC-MU register via BiSS OS command."""
    b2 = 1 | (slave_address << 1)  # bit 0 = 1 -> write
    command = (f"{ENCODER_REGISTER_COMMUNICATION}, {encoder_index}, {b2}, "
               f"{register_address}, {value & 0xFF}, 0, 0, 0")
    return mmw.run_os_command(device_ip, device_id, command)


def icmu_enable_mode(mmw, device_ip, device_id, encoder_index, mode):
    """Send an iC-MU calibration mode OS command and wait for it to settle."""
    b1 = (encoder_index & 0x7) | (mode << 3)
    command = f"{ICMU_CALIBRATION_CMD}, {b1}, 0, 0, 0, 0, 0, 0"
    response = mmw.run_os_command(device_ip, device_id, command)
    time.sleep(0.5)
    return response


def _cache_icmu_registers(mmw, device_ip, device_id, encoder_index):
    """Read registers 0x11 and 0x12 in CONFIGURATION_MODE (reliable reads).

    Returns:
        Tuple (reg_11, reg_12) with the raw 8-bit values.
    """
    icmu_enable_mode(mmw, device_ip, device_id, encoder_index, CONFIGURATION_MODE)
    reg_11 = read_icmu_register(mmw, device_ip, device_id, encoder_index, 0x11)
    reg_12 = read_icmu_register(mmw, device_ip, device_id, encoder_index, 0x12)
    icmu_enable_mode(mmw, device_ip, device_id, encoder_index, STANDARD_MODE)
    return reg_11, reg_12


def _try_clear_fault(mmw, device_ip, device_id, max_wait=5.0):
    """Attempt to clear device faults until stable or timeout.

    Returns:
        True if fault-free, False if still faulted after max_wait seconds.
    """
    deadline = time.time() + max_wait
    while time.time() < deadline:
        if not mmw.has_fault(device_ip, device_id):
            time.sleep(0.2)
            if not mmw.has_fault(device_ip, device_id):
                return True
        mmw.reset_fault(device_ip, device_id)
        time.sleep(0.3)
    return False


def _read_concat_registers(mmw, ip, did, enc, address, num_regs):
    """Read *num_regs* consecutive 8-bit registers and return their concatenated value."""
    val = 0
    for i in range(num_regs):
        val |= (read_icmu_register(mmw, ip, did, enc, address + i) & 0xFF) << (8 * i)
    return val


def get_icmu_parameter(mmw, ip, did, enc, param):
    """Read an iC-MU bit-field parameter."""
    lsb, msb = param["lsb"], param["msb"]
    val = _read_concat_registers(mmw, ip, did, enc, param["address"], (msb + 8) // 8)
    return (val >> lsb) & ((1 << (msb - lsb + 1)) - 1)


# ---------------------------------------------------------------------------
# Encoder discovery and configuration
# ---------------------------------------------------------------------------

def get_enabled_icmu_encoders(mmw, device_ip, device_id):
    """Return encoder indexes (1 and/or 2) configured as BiSS (iC-MU)."""
    icmu_encoders = []
    for encoder_index in [1, 2]:
        config_object = mmw.get_encoder_config_object(encoder_index)
        sensor_port  = mmw.read_object(device_ip, device_id, config_object, 1)
        encoder_type = mmw.read_object(device_ip, device_id, config_object, 2)
        if encoder_type == ENCODER_TYPE_BISS and sensor_port != 0:
            icmu_encoders.append(encoder_index)
    return icmu_encoders


def get_magnet_distance(mmw, device_ip, device_id, encoder_index):
    """Return the worst-case magnet distance across both iC-MU channels."""
    ac_gain_m = get_icmu_parameter(mmw, device_ip, device_id, encoder_index, ICMU_PARAM_ACGAIN_M)
    af_gain_m = get_icmu_parameter(mmw, device_ip, device_id, encoder_index, ICMU_PARAM_AFGAIN_M)
    ac_gain_n = get_icmu_parameter(mmw, device_ip, device_id, encoder_index, ICMU_PARAM_ACGAIN_N)
    af_gain_n = get_icmu_parameter(mmw, device_ip, device_id, encoder_index, ICMU_PARAM_AFGAIN_N)

    distance_m = COARSE_GAIN_LOOKUP[ac_gain_m] * exp(log(20) * af_gain_m / 8)
    distance_n = COARSE_GAIN_LOOKUP[ac_gain_n] * exp(log(20) * af_gain_n / 8)

    return distance_m if abs(distance_m - 67) > abs(distance_n - 67) else distance_n


def configure_biss_raw_mode(mmw, device_ip, device_id, encoder_index, reg_11, reg_12):
    """Switch iC-MU to BiSS raw-data mode using cached register values.

    Returns:
        True if the device is fault-free after the transition, False otherwise.
    """
    icmu_enable_mode(mmw, device_ip, device_id, encoder_index, CONFIGURATION_MODE)

    new_11 = (reg_11 & 0xE0) | 14
    write_icmu_register(mmw, device_ip, device_id, encoder_index, 0x11, new_11)

    new_12 = (reg_12 & ~0x30) | (2 << 4)
    write_icmu_register(mmw, device_ip, device_id, encoder_index, 0x12, new_12)

    verify_12 = read_icmu_register(mmw, device_ip, device_id, encoder_index, 0x12)
    actual_mode_st = (verify_12 >> 4) & 0x03
    if actual_mode_st != 2:
        raise RuntimeError(
            f"iC-MU register write verification failed: MODE_ST={actual_mode_st} "
            f"(expected 2). Wrote 0x{new_12:02X} to reg 0x12, read back 0x{verify_12:02X}."
        )

    icmu_enable_mode(mmw, device_ip, device_id, encoder_index, RAW_MODE)
    return _try_clear_fault(mmw, device_ip, device_id, max_wait=5.0)


def configure_biss_normal_mode(mmw, device_ip, device_id, encoder_index, reg_11, reg_12):
    """Restore iC-MU to BiSS normal (absolute) mode using cached register values."""
    icmu_enable_mode(mmw, device_ip, device_id, encoder_index, CONFIGURATION_MODE)
    write_icmu_register(mmw, device_ip, device_id, encoder_index, 0x11, reg_11)
    write_icmu_register(mmw, device_ip, device_id, encoder_index, 0x12, reg_12)
    icmu_enable_mode(mmw, device_ip, device_id, encoder_index, STANDARD_MODE)
    _try_clear_fault(mmw, device_ip, device_id, max_wait=3.0)


def check_for_error(mmw, device_ip, device_id, device_name, device_position,
                    timeout_duration=0.5):
    """Poll the drive for faults and fail the test immediately if one is detected."""
    timeout = time.time() + timeout_duration
    while True:
        time.sleep(0.010)
        if mmw.has_fault(device_ip, device_id):
            error_description = mmw.error_report(device_ip, device_id)
            if error_description == 'BisCrc  ':
                pytest.fail(
                    f"Error {error_description} on {device_name} pos {device_position}. "
                    "iC-MU has a wrong configuration — power-cycle encoder or drive to recover."
                )
            else:
                pytest.fail(
                    f"Error {error_description} on {device_name} pos {device_position}."
                )
        elif time.time() > timeout:
            break


def get_encoder_frame(mmw, device_ip, device_id, encoder_index):
    """Return 'motor_shaft', 'drive_shaft', or None for the encoder's reference frame."""
    torque_encoder   = mmw.read_object(device_ip, device_id, 0x2010, 12)
    position_encoder = mmw.read_object(device_ip, device_id, 0x2012, 9)
    gear_ratio       = mmw.get_gear_ratio(device_ip, device_id)

    if encoder_index == torque_encoder:
        return 'motor_shaft'
    elif encoder_index == position_encoder:
        return 'motor_shaft' if gear_ratio == 1 else 'drive_shaft'
    return None


def remove_data_overflows(data, resolution):
    """Unwrap position data to produce a monotone continuous signal."""
    data = np.array(data, dtype=np.float64)
    if len(data) < 2:
        return data
    half = resolution / 2
    diff = np.diff(data)
    corrections = np.zeros_like(diff)
    corrections[diff >  half] = -resolution
    corrections[diff < -half] =  resolution
    result = data.copy()
    result[1:] += np.cumsum(corrections)
    return result


def collect_encoder_data(mmw, ip, did, num_samples=NUM_DATA_SAMPLES):
    """Poll velocity (0x606C), raw iC-MU (0x2704), and position (0x6064).

    Returns:
        Tuple ([velocity_list, raw_icmu_list, position_list], timestamps_array)
    """
    objects = [(0x606C, 0), (0x2704, 0), (0x6064, 0)]
    data = {obj: [] for obj in objects}
    timestamps = []

    for _ in range(num_samples):
        timestamps.append(time.monotonic())
        for obj in objects:
            data[obj].append(mmw.read_object(ip, did, *obj))

    return [data[obj] for obj in objects], np.array(timestamps)


# ---------------------------------------------------------------------------
# Assertion helpers
# ---------------------------------------------------------------------------

def unpack_device(device):
    """Return (name, position, ip, id) from a device dict."""
    return device['name'], device['position'], device['ip'], device['id']


def require_icmu_encoders(mmw, ip, did, name, pos):
    """Return enabled iC-MU encoders or skip the test if none are found."""
    encoders = get_enabled_icmu_encoders(mmw, ip, did)
    if not encoders:
        pytest.skip(f"No iC-MU encoder on {name} at position {pos}.")
    return encoders


def assert_linearity(data, indices, label, encoder, name, pos, tol=0.02):
    """Assert R² ≈ 1 for a linear regression of *data* vs *indices*."""
    _, _, r, _, _ = stats.linregress(indices, data)
    assert math.isclose(r ** 2, 1, abs_tol=tol), (
        f"Encoder {encoder}: {label} is not linear (R²={r**2:.6f}) on {name} at position {pos}."
    )


def assert_no_repeats(data, label, encoder, name, pos, max_consecutive=3):
    """Assert no value appears more than *max_consecutive* times in a row."""
    count, val = max((len(list(g)), k) for k, g in groupby(data))
    assert count <= max_consecutive, (
        f"Encoder {encoder}: {label} value {val} repeated {count} times on {name} at position {pos}."
    )


# ---------------------------------------------------------------------------
# Test class
# ---------------------------------------------------------------------------

class TestIcmu:
    """iC-MU encoder functional tests via the Motion Master HTTP API."""

    def test_icmu_magnet_distance(self, mmw, device):
        """Verify magnet distance is within the operational range (19–196)."""
        name, pos, ip, did = unpack_device(device)

        for enc in require_icmu_encoders(mmw, ip, did, name, pos):
            dist = get_magnet_distance(mmw, ip, did, enc)
            assert dist <= 196, f"Encoder {enc}: field not readable ({dist:.1f} > 196) on {name} pos {pos}."
            assert dist >= 19,  f"Encoder {enc}: magnet too close ({dist:.1f} < 19) on {name} pos {pos}."

    @pytest.mark.parametrize("direction", [1, -1])
    def test_icmu_raw_data(self, mmw, device, direction):
        """Verify iC-MU raw data linearity and quality during motor rotation."""
        name, pos, ip, did = unpack_device(device)

        pos_enc_idx = mmw.read_object(ip, did, 0x2012, 9)
        if not mmw.is_encoder_enabled(ip, did, pos_enc_idx):
            pytest.fail(f"Position controller encoder not enabled on {name} at position {pos}.")

        resolution = mmw.read_object(ip, did, mmw.get_encoder_config_object(pos_enc_idx), 3)
        gear_ratio  = mmw.get_gear_ratio(ip, did)

        for enc in require_icmu_encoders(mmw, ip, did, name, pos):
            frame = get_encoder_frame(mmw, ip, did, enc)
            if frame is None:
                continue

            reg_11, reg_12 = _cache_icmu_registers(mmw, ip, did, enc)

            mpc = max(1, get_icmu_parameter(mmw, ip, did, enc, ICMU_PARAM_MPC))
            # Cap speed so unwrap threshold is never crossed between two HTTP poll samples
            safe_rpm = int((1 << 13) * 20 * 60 / (6 * mpc * (1 << 14)))
            safe_rpm = max(10, min(safe_rpm, 60))

            try:
                raw_ok = configure_biss_raw_mode(mmw, ip, did, enc, reg_11, reg_12)
                if not raw_ok:
                    error_desc = mmw.error_report(ip, did)
                    pytest.fail(
                        f"Encoder {enc}: FAULT after RAW_MODE on {name} pos {pos} (error: {error_desc}). "
                        "BisCrc indicates an incorrect iC-MU register configuration."
                    )

                if frame == 'drive_shaft':
                    vel   = int(safe_rpm * direction * gear_ratio)
                    accel = int(50 * gear_ratio)
                    decel = int(50 * gear_ratio)
                else:
                    vel, accel, decel = safe_rpm * direction, 100, 100

                for idx, sub, val in [(0x605A, 0, 6), (0x6083, 0, accel),
                                      (0x6084, 0, decel), (0x60FF, 0, vel)]:
                    mmw.write_object(ip, did, idx, sub, val)
                mmw.set_mode_of_operation(ip, did, mmw.PROFILE_VELOCITY_MODE)
                mmw.set_device_state(ip, did, mmw.OPERATION_ENABLED)
                time.sleep(2)

                if mmw.get_device_state(ip, did) != 'OPERATION_ENABLED':
                    pytest.fail(
                        f"Encoder {enc}: failed to reach OPERATION_ENABLED on {name} pos {pos}."
                    )
                if abs(mmw.read_object(ip, did, 0x606C, 0)) < 5:
                    pytest.fail(
                        f"Encoder {enc}: motor not moving on {name} pos {pos}."
                    )

                (data_606c, data_2704, data_6064), timestamps = collect_encoder_data(mmw, ip, did)
                mmw.write_object(ip, did, 0x60FF, 0, 0)
                mmw.set_device_state(ip, did, mmw.SWITCH_ON_DISABLED)
            finally:
                try:
                    configure_biss_normal_mode(mmw, ip, did, enc, reg_11, reg_12)
                except Exception as exc:
                    logger.error(f"Failed to restore normal mode on encoder {enc}: {exc}")

            master_data = [x & 0x3FFF for x in data_2704]
            nonius_data = [(x >> 14) & 0x3FFF for x in data_2704]
            raw_res     = 1 << 14

            pos_cont    = remove_data_overflows(data_6064, resolution)
            master_cont = remove_data_overflows(master_data, raw_res)
            nonius_cont = remove_data_overflows(nonius_data, raw_res)

            ts = timestamps - timestamps[0]

            # Exclude physically impossible single-sample jumps (> 5× median step)
            clean_mask = np.ones(len(pos_cont), dtype=bool)
            for stream in (pos_cont, master_cont, nonius_cont):
                diffs       = np.abs(np.diff(stream))
                median_diff = np.median(diffs)
                if median_diff > 0:
                    clean_mask[np.where(diffs > 5 * median_diff)[0] + 1] = False

            n_outliers = int((~clean_mask).sum())
            assert n_outliers <= int(0.10 * len(pos_cont)), (
                f"Encoder {enc}: too many outliers ({n_outliers}/{len(pos_cont)}, >10%) "
                f"on {name} pos {pos}."
            )

            ts_clean     = ts[clean_mask]
            pos_clean    = pos_cont[clean_mask]
            master_clean = master_cont[clean_mask]
            nonius_clean = nonius_cont[clean_mask]

            for data_arr, label in [(pos_clean, "Position"),
                                    (master_clean, "Master"),
                                    (nonius_clean, "Nonius")]:
                assert_linearity(data_arr, ts_clean, label, enc, name, pos)

            corr, _ = pearsonr(pos_clean, master_clean)
            assert abs(corr) >= 0.99, (
                f"Encoder {enc}: position/master not correlated ({corr:.6f}) on {name} pos {pos}."
            )

            assert_no_repeats(nonius_data, "Nonius", enc, name, pos)
            assert_no_repeats(master_data, "Master", enc, name, pos)

    def test_icmu_continuous_register_reading(self, mmw, device):
        """Read MPC register 100× and validate against expected value (C7→5, C9→6)."""
        name, pos, ip, did = unpack_device(device)
        expected_mpc = 5 if any(did.startswith(fw) for fw in CIRCULO_7_FW_IDS) else 6

        for enc in require_icmu_encoders(mmw, ip, did, name, pos):
            icmu_enable_mode(mmw, ip, did, enc, CONFIGURATION_MODE)
            try:
                for i in range(100):
                    mpc = get_icmu_parameter(mmw, ip, did, enc, ICMU_PARAM_MPC)
                    assert mpc == expected_mpc, (
                        f"Encoder {enc}: MPC={mpc} (expected {expected_mpc}, iter {i}) "
                        f"on {name} pos {pos}."
                    )
            finally:
                icmu_enable_mode(mmw, ip, did, enc, STANDARD_MODE)

    def test_icmu_continuous_calibration_mode_change(self, mmw, device):
        """Cycle iC-MU between raw and normal mode 20× and verify no faults."""
        name, pos, ip, did = unpack_device(device)

        for enc in require_icmu_encoders(mmw, ip, did, name, pos):
            reg_11, reg_12 = _cache_icmu_registers(mmw, ip, did, enc)
            try:
                for i in range(20):
                    raw_ok = configure_biss_raw_mode(mmw, ip, did, enc, reg_11, reg_12)
                    if not raw_ok:
                        error_desc = mmw.error_report(ip, did)
                        pytest.fail(
                            f"Encoder {enc}: FAULT after RAW_MODE on iter {i + 1}/20 "
                            f"on {name} pos {pos} (error: {error_desc})."
                        )
                    configure_biss_normal_mode(mmw, ip, did, enc, reg_11, reg_12)
            except Exception:
                try:
                    icmu_enable_mode(mmw, ip, did, enc, STANDARD_MODE)
                except Exception:
                    pass
                raise

            check_for_error(mmw, ip, did, name, pos)
