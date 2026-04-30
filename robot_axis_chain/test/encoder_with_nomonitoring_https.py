"""iC-MU encoder tests converted to HTTPS/CurlTest flow (no monitoring mode)."""

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import logging
import math
import time

import numpy as np
import pytest
from scipy.stats import pearsonr

from .test_encoder import (
    CIRCULO_7_FW_IDS,
    CONFIGURATION_MODE,
    ICMU_PARAM_MPC,
    NUM_DATA_SAMPLES,
    STANDARD_MODE,
    _cache_icmu_registers,
    assert_linearity,
    assert_no_repeats,
    check_for_error,
    collect_encoder_data,
    configure_biss_normal_mode,
    configure_biss_raw_mode,
    get_encoder_frame,
    get_icmu_parameter,
    get_magnet_distance,
    icmu_enable_mode,
    remove_data_overflows,
    require_icmu_encoders,
    save_test_data,
    unpack_device,
)

logger = logging.getLogger(__name__)


class TestIcmuNoMonitoring:
    """Check basic iC-MU functionality through HTTPS API without monitoring collection."""

    def test_icmu_magnet_distance(self, mmw, device):
        name, pos, ip, did = unpack_device(device)

        for enc in require_icmu_encoders(mmw, ip, did, name, pos):
            dist = get_magnet_distance(mmw, ip, did, enc)
            assert dist <= 196, f"Encoder {enc}: field not readable ({dist:.1f} > 196) on {name} pos {pos}."
            assert dist >= 19, f"Encoder {enc}: magnet too close ({dist:.1f} < 19) on {name} pos {pos}."

    @pytest.mark.parametrize("direction", [1, -1])
    def test_icmu_raw_data(self, mmw, device, direction):
        name, pos, ip, did = unpack_device(device)

        pos_enc_idx = mmw.read_object(ip, did, 0x2012, 9)
        if not mmw.is_encoder_enabled(ip, did, pos_enc_idx):
            pytest.fail(f"Position controller encoder not enabled on {name} at position {pos}.")

        resolution = mmw.read_object(ip, did, mmw.get_encoder_config_object(pos_enc_idx), 3)
        gear_ratio = mmw.get_gear_ratio(ip, did)

        for enc in require_icmu_encoders(mmw, ip, did, name, pos):
            frame = get_encoder_frame(mmw, ip, did, enc)
            if frame is None:
                continue

            reg_11, reg_12 = _cache_icmu_registers(mmw, ip, did, enc)
            mpc = max(1, get_icmu_parameter(mmw, ip, did, enc, ICMU_PARAM_MPC))

            raw_res_half = (1 << 14) / 2
            polling_rate = 20
            jitter_margin = 6
            safe_rpm = int(raw_res_half * polling_rate * 60 / (jitter_margin * mpc * (1 << 14)))
            safe_rpm = max(10, min(safe_rpm, 60))

            try:
                raw_ok = configure_biss_raw_mode(mmw, ip, did, enc, reg_11, reg_12)
                if not raw_ok:
                    error_desc = mmw.error_report(ip, did)
                    pytest.fail(
                        f"Encoder {enc}: FAULT after RAW_MODE on {name} at position {pos} (error: {error_desc})."
                    )

                if frame == 'drive_shaft':
                    vel, accel, decel = int(safe_rpm * direction * gear_ratio), int(50 * gear_ratio), int(50 * gear_ratio)
                else:
                    vel, accel, decel = safe_rpm * direction, 100, 100

                for idx, sub, val in [(0x605A, 0, 6), (0x6083, 0, accel), (0x6084, 0, decel), (0x60FF, 0, vel)]:
                    mmw.write_object(ip, did, idx, sub, val)
                mmw.set_mode_of_operation(ip, did, mmw.PROFILE_VELOCITY_MODE)
                mmw.set_device_state(ip, did, mmw.OPERATION_ENABLED)
                time.sleep(2)

                if mmw.get_device_state(ip, did) != 'OPERATION_ENABLED':
                    pytest.fail(f"Encoder {enc}: failed to reach OPERATION_ENABLED on {name} pos {pos}.")

                vel_check = mmw.read_object(ip, did, 0x606C, 0)
                if abs(vel_check) < 5:
                    pytest.fail(f"Encoder {enc}: motor not moving (velocity={vel_check} RPM) on {name} pos {pos}.")

                (data_606c, data_2704, data_6064), timestamps, iter_meta = collect_encoder_data(
                    mmw,
                    ip,
                    did,
                    num_samples=NUM_DATA_SAMPLES,
                    enable_monitoring=False,
                )

                mmw.write_object(ip, did, 0x60FF, 0, 0)
                mmw.set_device_state(ip, did, mmw.SWITCH_ON_DISABLED)

            finally:
                try:
                    configure_biss_normal_mode(mmw, ip, did, enc, reg_11, reg_12)
                except Exception as exc:
                    logger.error(f"Failed to restore normal mode on encoder {enc}: {exc}")

            master_data = [x & 0x3FFF for x in data_2704]
            nonius_data = [(x >> 14) & 0x3FFF for x in data_2704]
            raw_res = 1 << 14
            pos_cont = remove_data_overflows(data_6064, resolution)
            master_cont = remove_data_overflows(master_data, raw_res)
            nonius_cont = remove_data_overflows(nonius_data, raw_res)

            clean_mask = np.ones(len(pos_cont), dtype=bool)
            for stream in (pos_cont, master_cont, nonius_cont):
                diffs = np.abs(np.diff(stream))
                median_diff = np.median(diffs)
                if median_diff > 0:
                    bad = np.where(diffs > 5 * median_diff)[0] + 1
                    if len(bad) > 0:
                        clean_mask[bad] = False

            n_outliers = len(pos_cont) - clean_mask.sum()
            save_test_data(
                name=name,
                did=did,
                enc=enc,
                direction=direction,
                data_606c=data_606c,
                data_2704=data_2704,
                data_6064=data_6064,
                timestamps=timestamps,
                iter_meta=iter_meta,
                mmw=None,
                topic_name=None,
                master_data=master_data,
                nonius_data=nonius_data,
                master_cont=master_cont,
                nonius_cont=nonius_cont,
                pos_cont=pos_cont,
                clean_mask=clean_mask,
                extra={
                    "velocity_rpm": vel,
                    "mpc": mpc,
                    "safe_rpm": safe_rpm,
                    "resolution": resolution,
                    "gear_ratio": gear_ratio,
                    "frame": frame,
                    "n_outliers": int(n_outliers),
                    "reg_11": reg_11,
                    "reg_12": reg_12,
                    "monitoring_enabled": False,
                },
            )

            assert n_outliers <= int(0.10 * len(pos_cont)), (
                f"Encoder {enc}: Too many outliers ({n_outliers}/{len(pos_cont)}, >10%) on {name} at position {pos}."
            )

            ts_clean = (timestamps - timestamps[0])[clean_mask]
            pos_clean = pos_cont[clean_mask]
            master_clean = master_cont[clean_mask]
            nonius_clean = nonius_cont[clean_mask]

            for data_arr, label in [(pos_clean, "Position"), (master_clean, "Master"), (nonius_clean, "Nonius")]:
                assert_linearity(data_arr, ts_clean, label, enc, name, pos)

            corr, _ = pearsonr(pos_clean, master_clean)
            assert math.isclose(corr, 1, abs_tol=0.01), (
                f"Encoder {enc}: Position/master not correlated ({corr:.6f}) on {name} pos {pos}."
            )

            assert_no_repeats(nonius_data, "Nonius", enc, name, pos)
            assert_no_repeats(master_data, "Master", enc, name, pos)

    def test_icmu_continuous_register_reading(self, mmw, device):
        name, pos, ip, did = unpack_device(device)
        expected_mpc = 5 if any(did.startswith(fw) for fw in CIRCULO_7_FW_IDS) else 6

        for enc in require_icmu_encoders(mmw, ip, did, name, pos):
            icmu_enable_mode(mmw, ip, did, enc, CONFIGURATION_MODE)
            try:
                for i in range(100):
                    mpc = get_icmu_parameter(mmw, ip, did, enc, ICMU_PARAM_MPC)
                    assert mpc == expected_mpc, (
                        f"Encoder {enc}: MPC={mpc} (expected {expected_mpc}, iter {i}) on {name} pos {pos}."
                    )
            finally:
                icmu_enable_mode(mmw, ip, did, enc, STANDARD_MODE)

    def test_icmu_continuous_calibration_mode_change(self, mmw, device):
        name, pos, ip, did = unpack_device(device)

        for enc in require_icmu_encoders(mmw, ip, did, name, pos):
            reg_11, reg_12 = _cache_icmu_registers(mmw, ip, did, enc)
            for i in range(20):
                raw_ok = configure_biss_raw_mode(mmw, ip, did, enc, reg_11, reg_12)
                if not raw_ok:
                    error_desc = mmw.error_report(ip, did)
                    pytest.fail(
                        f"Encoder {enc}: FAULT after RAW_MODE on iteration {i + 1}/20 on {name} pos {pos} "
                        f"(error: {error_desc})."
                    )
                configure_biss_normal_mode(mmw, ip, did, enc, reg_11, reg_12)

            check_for_error(mmw, ip, did, name, pos)
