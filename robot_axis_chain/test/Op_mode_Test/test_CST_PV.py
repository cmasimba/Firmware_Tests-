#!/usr/bin/env python3
"""CST → PV Dynamic Mode Transition
===================================

Test to ensure that the velocity set by the torque target in CST mode is seamlessly continued in PV mode after switching, with no discontinuity in velocity or torque.
"""

import logging
import time
import pytest

logger = logging.getLogger(__name__)

# ── CiA-402 constants ────────────────────────────────────────────────────
OP_CST = 10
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
OD_TARGET_TORQUE         = 0x6071
OD_POLARITY              = 0x607E
OD_PROFILE_VELOCITY      = 0x6081
OD_PROFILE_ACCELERATION  = 0x6083
OD_PROFILE_DECELERATION  = 0x6084
OD_TARGET_VELOCITY       = 0x60FF
OD_POS_ENC_SRC           = 0x2012
OD_FEED_CONSTANT         = 0x2030

FEED_DISABLED = 4294967295

# ── Test parameters ──────────────────────────────────────────────────────
TEST_TORQUE         = 200    # Torque target in CST (permille of rated)
CST_HOLD_SEC        = 3.0    # Hold time in CST before switching
PV_HOLD_SEC         = 5.0    # Hold time in PV after switching
VEL_TOL_RPM         = 50     # ±50 RPM tolerance for cruise detection
TORQUE_TOL          = 200    # ±200 torque units tolerance for cruise
STABLE_COUNT        = 5      # Consecutive stable readings
POLL_SEC            = 0.3
TIMEOUT_SEC         = 30.0

# Transition continuity parameters
MAX_ACCEL              = 0xFFFFFFFF  # Maximum acceleration for instant ramp
TRANSITION_POLL_SEC    = 0.02        # 20ms polling for finer transition capture
TRANSITION_WINDOW      = 3.0         # Seconds to monitor after switch
SWITCH_VEL_DROP_TOL    = 100         # Max acceptable velocity actual drop (RPM)
SWITCH_VEL_DEMAND_TOL  = 100         # Max acceptable velocity demand drop (RPM)
SWITCH_TORQUE_TOL      = 300         # Max acceptable torque delta from pre-switch
TORQUE_FLOOR_MIN       = 10          # Torque must not drop below this (near zero = bug)

class TestCSTtoPV:
    """Dynamic CST → PV transition to ensure seamless velocity and torque."""

    def test_cst_to_pv_transition(self, mmw, device):
        ip   = device['ip']
        sid  = device['id']
        name = device['name']
        pos  = device['position']
        logger.info("CST→PV test on %s pos %s", name, pos)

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
            return raw * si_vel

        def to_mrpm(raw):
            return raw * si_vel * 1000.0

        def rpm_to_od(rpm_val):
            return int(rpm_val / si_vel)

        def vel_str(raw):
            return f"{to_rpm(raw):.1f} RPM ({to_mrpm(raw):.0f} mRPM)  [raw {raw} {vel_unit}]"

        logger.info("  resolution=%d  gear=%.4f", resolution, gear)
        logger.info("  SI velocity unit: %s (si_vel=%.6f)", vel_unit, si_vel)
        logger.info("  prof_acc=%d  prof_dec=%d", prof_acc, prof_dec)
        logger.info("  Test torque target: %d", TEST_TORQUE)

        try:
            mmw.write_object(ip, sid, OD_POLARITY, 0, 0)
            try:
                mmw.write_object(ip, sid, OD_FEED_CONSTANT, 0, FEED_DISABLED)
            except Exception:
                pass
            mmw.set_current_position(ip, sid, 0)

            mmw.set_mode_of_operation(ip, sid, OP_CST)
            mmw.set_device_state(ip, sid, mmw.OPERATION_ENABLED)

            mmw.write_object(ip, sid, OD_PROFILE_ACCELERATION, 0, prof_acc)
            mmw.write_object(ip, sid, OD_PROFILE_DECELERATION, 0, prof_dec)

            mmw.write_object(ip, sid, OD_TARGET_TORQUE, 0, TEST_TORQUE)
            logger.info("CST running — target torque = %d", TEST_TORQUE)

            # Wait for velocity to stabilize under CST
            stable_count = 0
            t_start = time.monotonic()
            last_vel = None
            while True:
                vel_actual_raw = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
                torque_actual = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
                if last_vel is not None:
                    in_band = abs(to_rpm(vel_actual_raw) - to_rpm(last_vel)) <= VEL_TOL_RPM
                else:
                    in_band = True
                torque_in_band = abs(torque_actual - TEST_TORQUE) <= TORQUE_TOL
                if in_band and torque_in_band:
                    stable_count += 1
                else:
                    stable_count = 0
                last_vel = vel_actual_raw
                elapsed = time.monotonic() - t_start
                if stable_count >= STABLE_COUNT:
                    logger.info("CST cruise confirmed: vel=%.1f RPM, torque=%d after %.1fs", to_rpm(vel_actual_raw), torque_actual, elapsed)
                    break
                if elapsed >= TIMEOUT_SEC:
                    pytest.fail(f"CST cruise not reached within {TIMEOUT_SEC}s. Last vel=%.1f RPM, torque=%d" % (to_rpm(vel_actual_raw), torque_actual))
                time.sleep(POLL_SEC)

            # Hold in CST for a bit
            time.sleep(CST_HOLD_SEC)

            # Read all values before switch
            before_vel_demand  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            before_vel_actual  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            before_torque      = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            before_pos_demand  = mmw.read_object(ip, sid, OD_POSITION_DEMAND, 0)

            logger.info("BEFORE switch (CST cruise):")
            logger.info("  0x606B vel demand      = %s", vel_str(before_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(before_vel_actual))
            logger.info("  0x6074 torque demand   = %d", before_torque)
            logger.info("  0x60FC position demand = %d", before_pos_demand)

            # ── Capture the CST velocity to use as PV target ─────────
            # The actual velocity achieved under CST torque control is
            # the velocity that PV mode MUST continue at — instantly,
            # within microseconds, with zero discontinuity.
            pv_target_vel = before_vel_actual  # raw OD units
            logger.info("CST actual velocity to carry into PV = %s",
                        vel_str(pv_target_vel))

            # ── PRE-LOAD PV parameters BEFORE the switch ─────────────
            # Write target velocity, profile velocity, and max accel
            # BEFORE the mode switch.  If the firmware preserves these
            # across the switch, PV will start instantly at the correct
            # velocity with no ramp.
            mmw.write_object(ip, sid, OD_TARGET_VELOCITY,       0, pv_target_vel)
            mmw.write_object(ip, sid, OD_PROFILE_VELOCITY,      0, abs(pv_target_vel))
            mmw.write_object(ip, sid, OD_PROFILE_ACCELERATION,  0, MAX_ACCEL)
            mmw.write_object(ip, sid, OD_PROFILE_DECELERATION,  0, MAX_ACCEL)
            logger.info("PRE-SWITCH writes (in case firmware preserves them):")
            logger.info("  0x60FF target velocity = %s", vel_str(pv_target_vel))
            logger.info("  0x6081 profile velocity= %s", vel_str(abs(pv_target_vel)))
            logger.info("  0x6083 profile accel   = 0x%X (max)", MAX_ACCEL)
            logger.info("  0x6084 profile decel   = 0x%X (max)", MAX_ACCEL)

            # ── Dynamic switch CST → PV ──────────────────────────────
            logger.info("Switching 0x6060: CST(%d) → PV(%d)", OP_CST, OP_PV)
            mmw.write_object(ip, sid, OD_MODES_OF_OPERATION, 0, OP_PV)

            # ── POST-SWITCH: re-write ALL PV parameters immediately ──
            # If the mode switch cleared the pre-loaded values, these
            # writes restore them.  Each SDO takes ~1-2ms, so all four
            # complete in <10ms.  With MAX_ACCEL the trajectory gen
            # will reach target in one control cycle if it starts from
            # zero (best-effort workaround from the application side).
            mmw.write_object(ip, sid, OD_TARGET_VELOCITY,       0, pv_target_vel)
            mmw.write_object(ip, sid, OD_PROFILE_VELOCITY,      0, abs(pv_target_vel))
            mmw.write_object(ip, sid, OD_PROFILE_ACCELERATION,  0, MAX_ACCEL)
            mmw.write_object(ip, sid, OD_PROFILE_DECELERATION,  0, MAX_ACCEL)
            logger.info("POST-SWITCH writes (redundancy):")
            logger.info("  0x60FF target velocity = %s", vel_str(pv_target_vel))
            logger.info("  0x6081 profile velocity= %s", vel_str(abs(pv_target_vel)))
            logger.info("  0x6083 profile accel   = 0x%X (max)", MAX_ACCEL)
            logger.info("  0x6084 profile decel   = 0x%X (max)", MAX_ACCEL)

            # ── Rapid-poll the transition window ──────────────────────
            # REQUIREMENT: When switching from CST to PV while the
            # drive is enabled and running, the velocity must be
            # maintained with ZERO discontinuity.
            #
            # Example: if CST was running at 1500 RPM, PV must
            # instantly be at 1500 RPM — not 0 RPM ramping up to 1500.
            #
            # We monitor three signals:
            #   0x606B  velocity demand  — trajectory generator output
            #   0x606C  velocity actual  — measured motor velocity
            #   0x6074  torque demand    — velocity controller output
            #
            # If 0x606B drops to 0, it means the PV trajectory
            # generator initialised its internal velocity from 0
            # instead of from the current actual velocity.  This
            # causes 0x6074 to go to 0 (or negative), decelerating
            # the motor — which is the discontinuity.
            logger.info("Monitoring transition for %.1fs (poll every %.0fms) …",
                        TRANSITION_WINDOW, TRANSITION_POLL_SEC * 1000)
            t_switch = time.monotonic()

            cst_vel_demand_rpm = to_rpm(before_vel_demand)
            cst_vel_actual_rpm = to_rpm(before_vel_actual)
            cst_torque         = before_torque

            min_vel_demand_rpm = cst_vel_demand_rpm
            min_vel_actual_rpm = cst_vel_actual_rpm
            max_vel_actual_rpm = cst_vel_actual_rpm
            min_torque         = cst_torque
            max_torque_delta   = 0
            transition_samples = []

            while (time.monotonic() - t_switch) < TRANSITION_WINDOW:
                vd_raw  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)    # 0x606B
                va_raw  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)    # 0x606C
                trq_raw = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0) # 0x6074
                dt      = time.monotonic() - t_switch

                vd_rpm = to_rpm(vd_raw)
                va_rpm = to_rpm(va_raw)

                min_vel_demand_rpm = min(min_vel_demand_rpm, vd_rpm)
                min_vel_actual_rpm = min(min_vel_actual_rpm, va_rpm)
                max_vel_actual_rpm = max(max_vel_actual_rpm, va_rpm)
                min_torque         = min(min_torque, trq_raw)
                max_torque_delta   = max(max_torque_delta,
                                         abs(trq_raw - cst_torque))

                transition_samples.append((dt, vd_rpm, va_rpm, trq_raw))
                logger.debug("  t+%.3fs: demand=%.1f  actual=%.1f  "
                             "torque=%d", dt, vd_rpm, va_rpm, trq_raw)
                time.sleep(TRANSITION_POLL_SEC)

            vel_demand_drop = cst_vel_demand_rpm - min_vel_demand_rpm
            vel_actual_drop = cst_vel_actual_rpm - min_vel_actual_rpm
            torque_drop     = cst_torque - min_torque

            # ── Diagnostics ──────────────────────────────────────────
            logger.info("═" * 60)
            logger.info("TRANSITION DIAGNOSTICS (%d samples over %.1fs):",
                        len(transition_samples), TRANSITION_WINDOW)
            logger.info("─" * 60)
            logger.info("  BEFORE (CST):")
            logger.info("    vel demand  (0x606B) : %.1f RPM", cst_vel_demand_rpm)
            logger.info("    vel actual  (0x606C) : %.1f RPM", cst_vel_actual_rpm)
            logger.info("    torque      (0x6074) : %d", cst_torque)
            logger.info("─" * 60)
            logger.info("  DURING TRANSITION (min/max):")
            logger.info("    Min vel DEMAND       : %.1f RPM  (drop = %.1f RPM)",
                        min_vel_demand_rpm, vel_demand_drop)
            logger.info("    Min vel ACTUAL       : %.1f RPM  (drop = %.1f RPM)",
                        min_vel_actual_rpm, vel_actual_drop)
            logger.info("    Max vel actual       : %.1f RPM", max_vel_actual_rpm)
            logger.info("    Min torque           : %d  (drop = %d)",
                        min_torque, torque_drop)
            logger.info("    Max torque delta     : %d", max_torque_delta)

            if vel_demand_drop > SWITCH_VEL_DEMAND_TOL:
                logger.error("")
                logger.error("  ╔══════════════════════════════════════════════╗")
                logger.error("  ║  FIRMWARE BUG: VELOCITY DEMAND RESET TO 0   ║")
                logger.error("  ╠══════════════════════════════════════════════╣")
                logger.error("  ║  The PV trajectory generator initialised    ║")
                logger.error("  ║  its internal velocity from 0 instead of    ║")
                logger.error("  ║  from the current actual velocity (%.0f RPM).", cst_vel_actual_rpm)
                logger.error("  ║                                              ║")
                logger.error("  ║  This causes:                                ║")
                logger.error("  ║   1. vel_demand drops to 0                   ║")
                logger.error("  ║   2. vel_demand << vel_actual                ║")
                logger.error("  ║   3. velocity controller outputs 0 torque    ║")
                logger.error("  ║   4. motor decelerates                       ║")
                logger.error("  ║   5. then ramps back up to target            ║")
                logger.error("  ║                                              ║")
                logger.error("  ║  FIX: On CST→PV mode switch, the firmware   ║")
                logger.error("  ║  must set the PV trajectory generator's     ║")
                logger.error("  ║  internal velocity = current actual velocity ║")
                logger.error("  ║  (0x606C) so that 0x606B is continuous.     ║")
                logger.error("  ╚══════════════════════════════════════════════╝")
                logger.error("")
            logger.info("═" * 60)

            # Log first 30 samples at INFO for visibility
            n_show = min(30, len(transition_samples))
            logger.info("First %d transition samples:", n_show)
            logger.info("  %4s  %8s  %12s  %12s  %8s",
                        "#", "time(s)", "demand(RPM)", "actual(RPM)", "torque")
            for i in range(n_show):
                dt, vd, va, trq = transition_samples[i]
                logger.info("  [%2d]  %7.3f  %11.1f  %11.1f  %7d",
                            i, dt, vd, va, trq)

            # ── Restore original acceleration/deceleration ────────────
            mmw.write_object(ip, sid, OD_PROFILE_ACCELERATION, 0, prof_acc)
            mmw.write_object(ip, sid, OD_PROFILE_DECELERATION, 0, prof_dec)
            logger.info("Restored original accel=%d  decel=%d",
                        prof_acc, prof_dec)

            # Read settled values
            after_vel_demand = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            after_vel_actual = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            after_torque     = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            after_mode       = mmw.read_object(ip, sid, OD_MODES_OF_OP_DISPLAY, 0)

            logger.info("SETTLED in PV:")
            logger.info("  0x6061 mode display    = %d", after_mode)
            logger.info("  0x606B vel demand      = %s", vel_str(after_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(after_vel_actual))
            logger.info("  0x6074 torque demand   = %d", after_torque)

            # ── Assertions ────────────────────────────────────────────
            # The test REQUIREMENT is: switching CST→PV while running
            # at velocity V must result in PV continuing at velocity V
            # instantly (within microseconds on the firmware side).
            # There must be NO drop to 0 and ramp back up.

            # 1. Velocity DEMAND must stay continuous (root cause check)
            assert vel_demand_drop <= SWITCH_VEL_DEMAND_TOL, (
                f"FIRMWARE BUG: Velocity demand (0x606B) dropped from "
                f"{cst_vel_demand_rpm:.1f} to {min_vel_demand_rpm:.1f} RPM "
                f"(drop={vel_demand_drop:.1f}, tol={SWITCH_VEL_DEMAND_TOL}). "
                f"PV trajectory generator must init from actual velocity, "
                f"not from 0."
            )

            # 2. Velocity ACTUAL must stay continuous
            assert vel_actual_drop <= SWITCH_VEL_DROP_TOL, (
                f"Velocity actual (0x606C) dropped from "
                f"{cst_vel_actual_rpm:.1f} to {min_vel_actual_rpm:.1f} RPM "
                f"(drop={vel_actual_drop:.1f}, tol={SWITCH_VEL_DROP_TOL})."
            )

            # 3. Torque must NOT drop to zero
            assert min_torque >= TORQUE_FLOOR_MIN, (
                f"FIRMWARE BUG: Torque demand (0x6074) dropped to "
                f"{min_torque} (floor={TORQUE_FLOOR_MIN}). "
                f"Caused by velocity demand resetting to 0 on mode switch. "
                f"CST torque was {cst_torque}."
            )

            # 4. Torque delta within tolerance
            assert max_torque_delta <= SWITCH_TORQUE_TOL, (
                f"Torque spike during switch: max delta={max_torque_delta} "
                f"(tol={SWITCH_TORQUE_TOL})."
            )

            logger.info("PASS: vel demand continuous  (drop=%.1f ≤ %d RPM)",
                        vel_demand_drop, SWITCH_VEL_DEMAND_TOL)
            logger.info("PASS: vel actual continuous  (drop=%.1f ≤ %d RPM)",
                        vel_actual_drop, SWITCH_VEL_DROP_TOL)
            logger.info("PASS: torque floor held      (min=%d ≥ %d)",
                        min_torque, TORQUE_FLOOR_MIN)
            logger.info("PASS: torque delta OK        (max Δ=%d ≤ %d)",
                        max_torque_delta, SWITCH_TORQUE_TOL)

            # Hold in PV and log final state
            time.sleep(PV_HOLD_SEC)

            final_vel_demand = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            final_vel_actual = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            final_torque     = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)

            logger.info("PV after %.1fs hold:", PV_HOLD_SEC)
            logger.info("  0x606B vel demand      = %s", vel_str(final_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(final_vel_actual))
            logger.info("  0x6074 torque demand   = %d", final_torque)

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
