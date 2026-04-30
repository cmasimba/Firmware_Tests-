#!/usr/bin/env python3
"""PP → PT Dynamic Mode Transition
====================================

Test to ensure that when the drive is moving toward a far-away target in
Profile Position (PP) mode, it can be dynamically switched to Profile Torque
(PT) mode while maintaining the same torque demand that was present during PP
cruise.  The motor must continue moving with no torque discontinuity at the
mode-switch boundary.

Test Philosophy – Torque Demand Continuity
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
During PP cruise the velocity is constant and the torque demand settles to a
steady friction/load-compensation value.  When switching to PT with the
target torque set to that same value, the motor must continue at the same
torque with no spike or drop.  Any instantaneous jump in torque demand is a
firmware artefact of the mode switch and constitutes a test failure.

Sequence:
  1. Enter PP mode with a far-away target position so the motor reaches
     cruise velocity and stays there.
  2. Wait for velocity and torque demand to settle (cruise confirmation).
  3. Read the settled torque demand (0x6074) – this is the torque the
     velocity controller outputs to maintain cruise.
  4. Pre-load the PT target torque (0x6071) with the settled torque value.
  5. Dynamically switch 0x6060 from PP (1) to PT (4) – drive stays in
     Operation Enabled, no other state changes.
  6. Rapid-poll torque demand, velocity demand, and velocity actual for
     a transition window to detect any discontinuity.
  7. Assert that torque demand did not spike or drop beyond threshold.
  8. Hold in PT and verify the motor continues at steady torque.

Object Dictionary Access Table

+----------+-----+--------------+---------------------------------------------+
| Index    | Sub | Access       | Purpose                                     |
+==========+=====+==============+=============================================+
| 0x6040   | 0   | read/write   | Controlword                                 |
| 0x6041   | 0   | read         | Statusword                                  |
| 0x6060   | 0   | write        | Modes of operation                          |
| 0x6061   | 0   | read         | Modes of operation display                  |
| 0x606B   | 0   | read         | Velocity demand value                       |
| 0x606C   | 0   | read         | Velocity actual value                       |
| 0x6071   | 0   | write        | Target torque                               |
| 0x6074   | 0   | read         | Torque demand                               |
| 0x607A   | 0   | write        | Target position                             |
| 0x607E   | 0   | write        | Polarity                                    |
| 0x6081   | 0   | read/write   | Profile velocity                            |
| 0x6083   | 0   | read/write   | Profile acceleration                        |
| 0x6084   | 0   | read/write   | Profile deceleration                        |
| 0x6087   | 0   | write        | Torque slope                                |
| 0x60FC   | 0   | read         | Position demand internal value              |
| 0x2012   | 9   | read         | Position controller encoder source          |
| 0x2030   | 0   | write        | Feed constant feed                          |
+----------+-----+--------------+---------------------------------------------+
"""

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2020-2026, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import logging
import time
import pytest

logger = logging.getLogger(__name__)

# ── CiA-402 constants ────────────────────────────────────────────────────
OP_PP = 1    # Profile Position
OP_PT = 4    # Profile Torque

# Object dictionary indexes
OD_CONTROLWORD          = 0x6040
OD_STATUSWORD           = 0x6041
OD_MODES_OF_OPERATION   = 0x6060
OD_MODES_OF_OP_DISPLAY  = 0x6061
OD_POSITION_DEMAND      = 0x60FC
OD_POSITION_ACTUAL      = 0x6064
OD_VEL_DEMAND           = 0x606B
OD_VEL_ACTUAL           = 0x606C
OD_TARGET_TORQUE        = 0x6071
OD_TORQUE_DEMAND        = 0x6074
OD_TARGET_POSITION      = 0x607A
OD_POLARITY             = 0x607E
OD_PROFILE_VELOCITY     = 0x6081
OD_PROFILE_ACCELERATION = 0x6083
OD_PROFILE_DECELERATION = 0x6084
OD_TORQUE_SLOPE         = 0x6087
OD_TARGET_VELOCITY      = 0x60FF
OD_POS_ENC_SRC          = 0x2012
OD_FEED_CONSTANT        = 0x2030

FEED_DISABLED = 4294967295

# ── Test parameters ──────────────────────────────────────────────────────
TEST_RPM            = 1500          # PP profile velocity in RPM
FAR_TARGET          = 1147483647    # Far-away positive target position (ticks)
TORQUE_SLOPE        = 10000         # Torque slope for PT (permil/s) – high so target is reached quickly

# Cruise detection parameters
CRUISE_TOL_RPM      = 50            # ±50 RPM tolerance around TEST_RPM
CRUISE_STABLE_COUNT = 5             # Consecutive in-band readings to confirm cruise
CRUISE_POLL_SEC     = 0.3           # Interval between polls
CRUISE_TIMEOUT_SEC  = 30.0          # Hard timeout for cruise detection

# Torque settling parameters (after cruise is reached, wait for torque DC to stabilize)
TORQUE_SETTLE_SEC   = 3.0           # Extra time for PI integrator to settle
TORQUE_SAMPLE_COUNT = 20            # Number of samples per torque median measurement
TORQUE_SAMPLE_INTERVAL = 0.02       # 20 ms between samples
TORQUE_DRIFT_TOL    = 8.0           # Max permil drift between two median measurements

# Transition monitoring parameters
TRANSITION_POLL_SEC  = 0.02         # 20 ms polling for fine transition capture
TRANSITION_WINDOW    = 3.0          # Seconds to monitor after the switch
PT_HOLD_SEC          = 5.0          # Hold time in PT after transition monitoring

# Pass/fail thresholds
TORQUE_JUMP_TOL     = 100           # Max allowed torque demand jump at switch (permil)
TORQUE_FLOOR_MIN    = -1000         # Torque demand must not drop below this (saturation guard)
VEL_DROP_TOL_RPM    = 200           # Max acceptable velocity actual drop during transition


class TestPPtoPT:
    """Dynamic PP → PT transition: maintain torque continuity at the switch."""

    def test_pp_to_pt_transition(self, mmw, device):
        """
        Move in PP toward a far target, reach cruise, then switch to PT
        with target torque = the settled PP cruise torque.  Assert that
        the torque demand is continuous across the mode boundary.
        """
        ip   = device['ip']
        sid  = device['id']
        name = device['name']
        pos  = device['position']
        logger.info("PP→PT test on %s pos %s", name, pos)

        # ── Read encoder / scaling info ───────────────────────────────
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
            # ── 1. Prepare drive ──────────────────────────────────────
            mmw.write_object(ip, sid, OD_POLARITY, 0, 0)
            try:
                mmw.write_object(ip, sid, OD_FEED_CONSTANT, 0, FEED_DISABLED)
            except Exception:
                pass
            mmw.set_current_position(ip, sid, 0)

            od_vel = rpm_to_od(TEST_RPM)

            # ── 2. Enter PP mode and configure profile ────────────────
            mmw.set_mode_of_operation(ip, sid, OP_PP)
            mmw.set_device_state(ip, sid, mmw.OPERATION_ENABLED)

            mmw.write_object(ip, sid, OD_PROFILE_VELOCITY, 0, od_vel)
            mmw.write_object(ip, sid, OD_PROFILE_ACCELERATION, 0, prof_acc)
            mmw.write_object(ip, sid, OD_PROFILE_DECELERATION, 0, prof_dec)

            logger.info("  0x6081 profile velocity = %d %s (%.1f RPM)",
                         od_vel, vel_unit, TEST_RPM)
            logger.info("  0x6083 profile acc      = %d", prof_acc)
            logger.info("  0x6084 profile dec      = %d", prof_dec)

            # ── 3. Set far-away target and start PP trajectory ────────
            mmw.write_object(ip, sid, OD_TARGET_POSITION, 0, FAR_TARGET)
            mmw.pp_start_next_position_now(ip, sid)

            logger.info("PP running — profile vel=%d %s (%.1f RPM), "
                         "target=%d", od_vel, vel_unit, TEST_RPM, FAR_TARGET)

            # ── 4. Wait for cruise velocity ───────────────────────────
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
                    stable_count = 0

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

            # ── 5. Wait for torque demand to settle ───────────────────
            #    The velocity PI integrator needs time to converge to the
            #    exact friction/load compensation value.
            logger.info("Waiting %.1fs for torque DC to settle …",
                         TORQUE_SETTLE_SEC)
            time.sleep(TORQUE_SETTLE_SEC)

            # Take two median-of-N torque measurements separated by 500 ms.
            # If they agree within TORQUE_DRIFT_TOL the integrator has settled.
            def sample_torque(n=TORQUE_SAMPLE_COUNT):
                samples = []
                for _ in range(n):
                    try:
                        samples.append(
                            float(mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)))
                    except Exception:
                        pass
                    time.sleep(TORQUE_SAMPLE_INTERVAL)
                if not samples:
                    return 0.0
                import numpy as np
                return float(np.median(samples))

            tq_median_a = sample_torque()
            time.sleep(0.5)
            tq_median_b = sample_torque()
            tq_drift = abs(tq_median_b - tq_median_a)

            if tq_drift > TORQUE_DRIFT_TOL:
                logger.warning("Torque DC still drifting (%.1f → %.1f, "
                                "drift=%.1f permil). Waiting 2 more seconds.",
                                tq_median_a, tq_median_b, tq_drift)
                time.sleep(2.0)
                tq_median_b = sample_torque()

            settled_torque = int(round(tq_median_b))
            logger.info("Settled torque demand = %d permil "
                         "(medians: %.1f → %.1f, drift=%.1f)",
                         settled_torque, tq_median_a, tq_median_b, tq_drift)

            # ── 6. Read all values IMMEDIATELY BEFORE the switch ──────
            before_vel_demand = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            before_vel_actual = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            before_torque     = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            before_pos_demand = mmw.read_object(ip, sid, OD_POSITION_DEMAND, 0)

            logger.info("BEFORE switch (PP cruise):")
            logger.info("  0x606B vel demand      = %s", vel_str(before_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(before_vel_actual))
            logger.info("  0x6074 torque demand   = %d", before_torque)
            logger.info("  0x60FC position demand = %d", before_pos_demand)

            # ── 7. Pre-load PT target torque = settled PP torque ──────
            #    The key idea: set the PT target torque to exactly the
            #    torque that the velocity controller was outputting during
            #    PP cruise.  This way, after the switch to PT, the motor
            #    should maintain the same torque (and therefore the same
            #    velocity, modulo friction changes).
            pt_target_torque = settled_torque
            logger.info("Setting PT target torque (0x6071) = %d permil "
                         "(= PP cruise torque demand)",
                         pt_target_torque)
            mmw.write_object(ip, sid, OD_TARGET_TORQUE, 0, pt_target_torque)
            mmw.write_object(ip, sid, OD_TORQUE_SLOPE, 0, TORQUE_SLOPE)
            logger.info("  0x6071 target torque   = %d permil", pt_target_torque)
            logger.info("  0x6087 torque slope    = %d permil/s", TORQUE_SLOPE)

            # ── 8. Dynamic switch PP → PT ─────────────────────────────
            #    Single write to 0x6060.  The drive stays in Operation
            #    Enabled throughout.  No other state changes.
            logger.info("Switching 0x6060: PP(%d) → PT(%d)  "
                         "[drive stays enabled, no other writes]",
                         OP_PP, OP_PT)
            mmw.write_object(ip, sid, OD_MODES_OF_OPERATION, 0, OP_PT)

            # ── 9. Read all values IMMEDIATELY AFTER the switch ───────
            after_vel_demand = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            after_vel_actual = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            after_torque     = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            after_pos_demand = mmw.read_object(ip, sid, OD_POSITION_DEMAND, 0)
            after_mode       = mmw.read_object(ip, sid, OD_MODES_OF_OP_DISPLAY, 0)

            logger.info("AFTER switch (PT):")
            logger.info("  0x6061 mode display    = %d", after_mode)
            logger.info("  0x606B vel demand      = %s", vel_str(after_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(after_vel_actual))
            logger.info("  0x6074 torque demand   = %d", after_torque)
            logger.info("  0x60FC position demand = %d", after_pos_demand)

            d_torque = after_torque - before_torque
            d_vel_actual = after_vel_actual - before_vel_actual
            logger.info("DELTA (after − before):")
            logger.info("  torque      : %d → %d  (Δ %d permil)",
                         before_torque, after_torque, d_torque)
            logger.info("  vel demand  : %s → %s",
                         vel_str(before_vel_demand), vel_str(after_vel_demand))
            logger.info("  vel actual  : %s → %s  (Δ %.1f RPM)",
                         vel_str(before_vel_actual), vel_str(after_vel_actual),
                         to_rpm(d_vel_actual))

            # ── 10. Rapid-poll the transition window ──────────────────
            #    Monitor torque demand, velocity demand, and velocity
            #    actual for TRANSITION_WINDOW seconds to detect any
            #    discontinuity.
            logger.info("Monitoring transition for %.1fs (poll every %.0fms) …",
                         TRANSITION_WINDOW, TRANSITION_POLL_SEC * 1000)
            t_switch = time.monotonic()

            pp_torque       = before_torque
            pp_vel_actual   = to_rpm(before_vel_actual)

            min_torque      = after_torque
            max_torque      = after_torque
            max_torque_delta = abs(d_torque)
            min_vel_rpm     = to_rpm(after_vel_actual)
            transition_samples = []

            while (time.monotonic() - t_switch) < TRANSITION_WINDOW:
                trq_raw = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
                va_raw  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
                vd_raw  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
                dt      = time.monotonic() - t_switch

                va_rpm = to_rpm(va_raw)
                vd_rpm = to_rpm(vd_raw)

                min_torque = min(min_torque, trq_raw)
                max_torque = max(max_torque, trq_raw)
                max_torque_delta = max(max_torque_delta,
                                       abs(trq_raw - pp_torque))
                min_vel_rpm = min(min_vel_rpm, va_rpm)

                transition_samples.append((dt, trq_raw, vd_rpm, va_rpm))
                logger.debug("  t+%.3fs: torque=%d  vel_demand=%.1f  "
                              "vel_actual=%.1f RPM",
                              dt, trq_raw, vd_rpm, va_rpm)
                time.sleep(TRANSITION_POLL_SEC)

            torque_drop = pp_torque - min_torque
            torque_spike = max_torque - pp_torque
            vel_drop = pp_vel_actual - min_vel_rpm

            # ── 11. Diagnostics ───────────────────────────────────────
            logger.info("═" * 60)
            logger.info("TRANSITION DIAGNOSTICS (%d samples over %.1fs):",
                         len(transition_samples), TRANSITION_WINDOW)
            logger.info("─" * 60)
            logger.info("  BEFORE (PP cruise):")
            logger.info("    torque demand (0x6074) : %d permil", pp_torque)
            logger.info("    vel actual    (0x606C) : %.1f RPM", pp_vel_actual)
            logger.info("    PT target     (0x6071) : %d permil", pt_target_torque)
            logger.info("─" * 60)
            logger.info("  DURING TRANSITION (min/max):")
            logger.info("    Min torque demand      : %d permil  (drop = %d)",
                         min_torque, torque_drop)
            logger.info("    Max torque demand      : %d permil  (spike = %d)",
                         max_torque, torque_spike)
            logger.info("    Max |Δtorque|           : %d permil", max_torque_delta)
            logger.info("    Min vel actual         : %.1f RPM  (drop = %.1f RPM)",
                         min_vel_rpm, vel_drop)

            if max_torque_delta > TORQUE_JUMP_TOL:
                logger.error("")
                logger.error("  ╔═══════════════════════════════════════════════╗")
                logger.error("  ║  TORQUE DISCONTINUITY AT PP → PT SWITCH      ║")
                logger.error("  ╠═══════════════════════════════════════════════╣")
                logger.error("  ║  Torque demand jumped by %d permil at the", max_torque_delta)
                logger.error("  ║  mode switch boundary.  The PP cruise torque  ║")
                logger.error("  ║  was %d and the PT target was set to %d.", pp_torque, pt_target_torque)
                logger.error("  ║                                               ║")
                logger.error("  ║  A bumpless transfer from PP to PT should     ║")
                logger.error("  ║  maintain the torque demand across the switch ║")
                logger.error("  ║  with zero discontinuity.                     ║")
                logger.error("  ╚═══════════════════════════════════════════════╝")
                logger.error("")
            logger.info("═" * 60)

            # Log first 30 transition samples at INFO for visibility
            n_show = min(30, len(transition_samples))
            logger.info("First %d transition samples:", n_show)
            logger.info("  %4s  %8s  %8s  %12s  %12s",
                         "#", "time(s)", "torque", "demand(RPM)", "actual(RPM)")
            for i in range(n_show):
                dt, trq, vd, va = transition_samples[i]
                logger.info("  [%2d]  %7.3f  %7d  %11.1f  %11.1f",
                             i, dt, trq, vd, va)

            # ── 12. Hold in PT and log final state ────────────────────
            time.sleep(PT_HOLD_SEC)

            final_torque     = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            final_vel_actual = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            final_vel_demand = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            final_mode       = mmw.read_object(ip, sid, OD_MODES_OF_OP_DISPLAY, 0)

            logger.info("PT after %.1fs hold:", PT_HOLD_SEC)
            logger.info("  0x6061 mode display    = %d", final_mode)
            logger.info("  0x6074 torque demand   = %d", final_torque)
            logger.info("  0x606B vel demand      = %s", vel_str(final_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(final_vel_actual))

            # ── 13. Assertions ────────────────────────────────────────

            # A. Mode must have switched to PT
            assert after_mode == OP_PT, (
                f"Mode did not switch to PT. "
                f"0x6061 = {after_mode} (expected {OP_PT})"
            )

            # B. Torque demand must be continuous at the switch boundary.
            #    The primary pass/fail criterion: no torque spike.
            assert max_torque_delta <= TORQUE_JUMP_TOL, (
                f"TORQUE DISCONTINUITY: torque demand jumped by "
                f"{max_torque_delta} permil at PP→PT switch "
                f"(tolerance={TORQUE_JUMP_TOL}). "
                f"PP cruise torque was {pp_torque}, PT target was "
                f"{pt_target_torque}. Min={min_torque}, Max={max_torque}."
            )

            # C. Torque demand must not saturate (firmware clamping bug)
            assert min_torque >= TORQUE_FLOOR_MIN, (
                f"TORQUE SATURATION: torque demand dropped to "
                f"{min_torque} permil during transition "
                f"(floor={TORQUE_FLOOR_MIN}). "
                f"This indicates a firmware clamping or reset bug."
            )

            # D. Velocity must not drop excessively (consequence of torque
            #    discontinuity — diagnostic, not root cause)
            assert vel_drop <= VEL_DROP_TOL_RPM, (
                f"Velocity dropped from {pp_vel_actual:.1f} to "
                f"{min_vel_rpm:.1f} RPM during transition "
                f"(drop={vel_drop:.1f}, tolerance={VEL_DROP_TOL_RPM}). "
                f"Likely caused by a torque demand discontinuity."
            )

            # E. Final mode must still be PT after the hold period
            assert final_mode == OP_PT, (
                f"Mode changed during PT hold. "
                f"0x6061 = {final_mode} (expected {OP_PT})"
            )

            logger.info("PASS: torque continuous    (max |Δ|=%d ≤ %d permil)",
                         max_torque_delta, TORQUE_JUMP_TOL)
            logger.info("PASS: torque floor held    (min=%d ≥ %d permil)",
                         min_torque, TORQUE_FLOOR_MIN)
            logger.info("PASS: vel drop acceptable  (drop=%.1f ≤ %d RPM)",
                         vel_drop, VEL_DROP_TOL_RPM)
            logger.info("PASS: mode confirmed PT    (0x6061=%d)", final_mode)

        finally:
            # ── Cleanup: disable drive safely ─────────────────────────
            try:
                mmw.write_object(ip, sid, OD_CONTROLWORD, 0, 0x00)
                time.sleep(0.2)
                mmw.set_device_state(ip, sid, mmw.SWITCH_ON_DISABLED)
                time.sleep(0.2)
                # Restore original profile parameters
                mmw.write_object(ip, sid, OD_PROFILE_ACCELERATION, 0, prof_acc)
                mmw.write_object(ip, sid, OD_PROFILE_DECELERATION, 0, prof_dec)
                logger.info("Restored original accel=%d  decel=%d",
                             prof_acc, prof_dec)
                try:
                    mmw.reset_fault(ip, sid)
                except Exception:
                    pass
            except Exception:
                logger.debug("Cleanup failed")
