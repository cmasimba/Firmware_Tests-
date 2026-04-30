#!/usr/bin/env python3
"""PP → PV Dynamic Mode Transition
===================================
"""

import logging
import time
import pytest

logger = logging.getLogger(__name__)

# ── CiA-402 constants ────────────────────────────────────────────────────
OP_PP = 1
OP_PV = 3

# Object dictionary indexes
OD_CONTROLWORD           = 0x6040
OD_STATUSWORD            = 0x6041
OD_MODES_OF_OPERATION    = 0x6060
OD_MODES_OF_OP_DISPLAY   = 0x6061
OD_POSITION_DEMAND       = 0x60FC
OD_POSITION_ACTUAL       = 0x6064
OD_VEL_DEMAND            = 0x606B
OD_VEL_ACTUAL            = 0x606C
OD_TORQUE_DEMAND         = 0x6074
OD_TARGET_POSITION       = 0x607A
OD_POLARITY              = 0x607E
OD_PROFILE_VELOCITY      = 0x6081
OD_PROFILE_ACCELERATION  = 0x6083
OD_PROFILE_DECELERATION  = 0x6084
OD_TARGET_VELOCITY       = 0x60FF
OD_POS_ENC_SRC           = 0x2012
OD_FEED_CONSTANT         = 0x2030

FEED_DISABLED = 4294967295

# ── Test parameters ──────────────────────────────────────────────────────
TEST_RPM            = 1500
FAR_TARGET          = 1147483647   # far-away positive target position
PV_HOLD_SEC         = 5.0          # time to observe PV after the switch

CRUISE_TOL_RPM      = 50     # ±50 RPM tolerance around TEST_RPM
CRUISE_STABLE_COUNT = 5      # consecutive in-band readings to confirm cruise
CRUISE_POLL_SEC     = 0.3    # interval between polls
CRUISE_TIMEOUT_SEC  = 30.0   # hard timeout to avoid infinite wait


class TestPPtoPV:
    """Dynamic PP → PV transition to expose 0x606B velocity demand bug."""

    def test_pp_to_pv_transition(self, mmw, device):
        ip   = device['ip']
        sid  = device['id']
        name = device['name']
        pos  = device['position']
        logger.info("PP→PV test on %s pos %s", name, pos)

        # ── read encoder / scaling info ───────────────────────────────
        enc_idx = mmw.read_object(ip, sid, OD_POS_ENC_SRC, 9)
        if not mmw.is_encoder_enabled(ip, sid, enc_idx):
            pytest.skip(f"Encoder not enabled for {name} pos {pos}")

        enc_obj    = mmw.get_encoder_config_object(enc_idx)
        resolution = mmw.read_object(ip, sid, enc_obj, 3)
        gear       = mmw.get_gear_ratio(ip, sid)
        si_vel     = mmw.get_si_unit_scaling_factor(ip, sid)
        prof_acc   = mmw.read_object(ip, sid, OD_PROFILE_ACCELERATION, 0)
        prof_dec   = mmw.read_object(ip, sid, OD_PROFILE_DECELERATION, 0)

        
        vel_unit = "mRPM" if si_vel < 0.01 else "RPM"

        def to_rpm(raw):
            """Convert a raw OD velocity value to RPM."""
            return raw * si_vel

        def to_mrpm(raw):
            """Convert a raw OD velocity value to mRPM."""
            return raw * si_vel * 1000.0

        def rpm_to_od(rpm_val):
            """Convert an RPM value to OD internal units."""
            return int(rpm_val / si_vel)

        def vel_str(raw):
            """Format a raw OD velocity as 'RPM (mRPM)' string."""
            return f"{to_rpm(raw):.1f} RPM ({to_mrpm(raw):.0f} mRPM)  [raw {raw} {vel_unit}]"

        logger.info("  resolution=%d  gear=%.4f", resolution, gear)
        logger.info("  SI velocity unit: %s (si_vel=%.6f)", vel_unit, si_vel)
        logger.info("  prof_acc=%d  prof_dec=%d", prof_acc, prof_dec)
        logger.info("  TEST_RPM=%d RPM → OD value=%d %s",
                    TEST_RPM, rpm_to_od(TEST_RPM), vel_unit)
        logger.info("  cruise criteria: %d±%d RPM, %d consecutive stable reads, "
                    "poll every %.1fs, timeout %.0fs",
                    TEST_RPM, CRUISE_TOL_RPM, CRUISE_STABLE_COUNT,
                    CRUISE_POLL_SEC, CRUISE_TIMEOUT_SEC)

        try:
            mmw.write_object(ip, sid, OD_POLARITY, 0, 0)
            try:
                mmw.write_object(ip, sid, OD_FEED_CONSTANT, 0, FEED_DISABLED)
            except Exception:
                pass
            mmw.set_current_position(ip, sid, 0)
            od_vel = rpm_to_od(TEST_RPM)

            mmw.set_mode_of_operation(ip, sid, OP_PP)
            mmw.set_device_state(ip, sid, mmw.OPERATION_ENABLED)

            mmw.write_object(ip, sid, OD_PROFILE_VELOCITY, 0, od_vel)
            mmw.write_object(ip, sid, OD_TARGET_VELOCITY,  0, od_vel)
            mmw.write_object(ip, sid, OD_PROFILE_ACCELERATION, 0, prof_acc)
            mmw.write_object(ip, sid, OD_PROFILE_DECELERATION, 0, prof_dec)

            logger.info("  0x6081 profile velocity = %d %s (%.1f RPM)",
                        od_vel, vel_unit, TEST_RPM)
            logger.info("  0x60FF target velocity  = %d %s (%.1f RPM)",
                        od_vel, vel_unit, TEST_RPM)
            logger.info("  0x6083 profile acc      = %d", prof_acc)
            logger.info("  0x6084 profile dec      = %d", prof_dec)

        
            # 3. Set far-away positive target and start trajectory
            mmw.write_object(ip, sid, OD_TARGET_POSITION, 0, FAR_TARGET)
            mmw.pp_start_next_position_now(ip, sid)

            logger.info("PP running — 0x6081=%d %s (%.1f RPM), "
                        "target=%d",
                        od_vel, vel_unit, TEST_RPM, FAR_TARGET)

            # 4. Poll 0x606C until velocity actual is stable at target
            #    Requires CRUISE_STABLE_COUNT consecutive readings
            #    within ±CRUISE_TOL_RPM of TEST_RPM.
            logger.info("Polling 0x606C for cruise at %d±%d RPM …",
                        TEST_RPM, CRUISE_TOL_RPM)
            stable_count = 0
            t_start = time.monotonic()
            while True:
                vel_actual_raw = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
                vel_actual_rpm = to_rpm(vel_actual_raw)
                in_band = abs(vel_actual_rpm - TEST_RPM) <= CRUISE_TOL_RPM

                if in_band:
                    stable_count += 1
                else:
                    stable_count = 0  # reset on any out-of-band sample

                elapsed = time.monotonic() - t_start
                logger.debug("  poll: vel_actual=%.1f RPM  in_band=%s  "
                             "stable=%d/%d  elapsed=%.1fs",
                             vel_actual_rpm, in_band,
                             stable_count, CRUISE_STABLE_COUNT, elapsed)

                if stable_count >= CRUISE_STABLE_COUNT:
                    logger.info("Cruise confirmed: 0x606C=%.1f RPM  "
                                "(%d consecutive reads within ±%d RPM) "
                                "after %.1fs",
                                vel_actual_rpm, CRUISE_STABLE_COUNT,
                                CRUISE_TOL_RPM, elapsed)
                    break

                if elapsed >= CRUISE_TIMEOUT_SEC:
                    pytest.fail(
                        f"Cruise velocity not reached within "
                        f"{CRUISE_TIMEOUT_SEC}s. "
                        f"Last 0x606C = {vel_actual_rpm:.1f} RPM "
                        f"(expected {TEST_RPM}±{CRUISE_TOL_RPM} RPM). "
                        f"stable_count={stable_count}/{CRUISE_STABLE_COUNT}"
                    )

                time.sleep(CRUISE_POLL_SEC)

            # 5. Read all values IMMEDIATELY BEFORE the switch
            before_vel_demand  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            before_vel_actual  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            before_torque      = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            before_pos_demand  = mmw.read_object(ip, sid, OD_POSITION_DEMAND, 0)

            logger.info("BEFORE switch (PP cruise):")
            logger.info("  0x606B vel demand      = %s", vel_str(before_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(before_vel_actual))
            logger.info("  0x606B − 0x606C        = %.1f RPM (%.0f mRPM)",
                        to_rpm(before_vel_demand - before_vel_actual),
                        to_mrpm(before_vel_demand - before_vel_actual))
            logger.info("  0x6074 torque demand   = %d", before_torque)
            logger.info("  0x60FC position demand = %d", before_pos_demand)
            # 6. Dynamic switch PP → PV  (single write only)
            #    The drive stays in Operation Enabled throughout.
            #    Nothing else is written — all parameters set at the
            #    start must be maintained across the transition.
            logger.info("Switching 0x6060: PP(%d) → PV(%d)  "
                        "[drive stays enabled, no other writes]",
                        OP_PP, OP_PV)
            mmw.write_object(ip, sid, OD_MODES_OF_OPERATION, 0, OP_PV)
            # 7. Read all values IMMEDIATELY AFTER the switch
            after_vel_demand  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            after_vel_actual  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            after_torque      = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            after_pos_demand  = mmw.read_object(ip, sid, OD_POSITION_DEMAND, 0)
            after_mode        = mmw.read_object(ip, sid, OD_MODES_OF_OP_DISPLAY, 0)

            logger.info("AFTER switch (PV):")
            logger.info("  0x6061 mode display    = %d", after_mode)
            logger.info("  0x606B vel demand      = %s", vel_str(after_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(after_vel_actual))
            logger.info("  0x6074 torque demand   = %d", after_torque)
            logger.info("  0x60FC position demand = %d", after_pos_demand)

            d_vel_demand = after_vel_demand - before_vel_demand
            d_vel_actual = after_vel_actual - before_vel_actual
            logger.info("DELTA (after − before):")
            logger.info("  vel demand  : %.1f → %.1f RPM  (Δ %.1f RPM / %.0f mRPM)",
                        to_rpm(before_vel_demand), to_rpm(after_vel_demand),
                        to_rpm(d_vel_demand), to_mrpm(d_vel_demand))
            logger.info("  vel actual  : %.1f → %.1f RPM  (Δ %.1f RPM / %.0f mRPM)",
                        to_rpm(before_vel_actual), to_rpm(after_vel_actual),
                        to_rpm(d_vel_actual), to_mrpm(d_vel_actual))
            logger.info("  torque      : %d → %d  (Δ %d)",
                        before_torque, after_torque,
                        after_torque - before_torque)
            logger.info("  pos demand  : %d → %d  (Δ %d)",
                        before_pos_demand, after_pos_demand,
                        after_pos_demand - before_pos_demand)

            # 8. Hold in PV and log final state
            time.sleep(PV_HOLD_SEC)

            final_vel_demand = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            final_vel_actual = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            final_torque     = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            final_pos_demand = mmw.read_object(ip, sid, OD_POSITION_DEMAND, 0)

            logger.info("PV after %.1fs hold:", PV_HOLD_SEC)
            logger.info("  0x606B vel demand      = %s", vel_str(final_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(final_vel_actual))
            logger.info("  0x6074 torque demand   = %d", final_torque)
            logger.info("  0x60FC position demand = %d", final_pos_demand)

        finally:
            try:
                mmw.write_object(ip, sid, OD_CONTROLWORD, 0, 0x00)
                time.sleep(0.2)
                mmw.set_device_state(ip, sid, mmw.SWITCH_ON_DISABLED)
                time.sleep(0.2)
                try:
                    mmw.reset_fault(ip, sid)
                except Exception:
                    pass
            except Exception:
                logger.debug("Cleanup failed")
