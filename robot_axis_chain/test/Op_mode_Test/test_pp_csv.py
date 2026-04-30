#!/usr/bin/env python3
"""PP → CSV → PP Dynamic Mode Transition (Round-Trip)
======================================================

Test to ensure that when the drive is moving toward a target position in
Profile Position (PP) mode at cruise velocity, it can be dynamically
switched to Cyclic Synchronous Velocity (CSV) mode and then back to PP
mode — all while the motor is still in motion, before arriving at the
target position.

Both transitions must maintain constant velocity and torque demand.

Test Philosophy – Velocity & Torque Continuity
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
During PP cruise the motor moves at a constant velocity and the torque
demand settles to a steady friction/load-compensation value.

**PP → CSV switch:**
  The target velocity (0x60FF) is pre-loaded with the motor's actual
  cruise velocity BEFORE the mode switch so that on the first CSV
  control cycle the drive sees the same velocity it was already
  running at.

**CSV → PP switch:**
  The original PP target position is still pending and far away.  When
  switching back to PP the profiler resumes toward that target.  The
  profile velocity (0x6081) is still set to the cruise speed, so the
  profiler should continue at the same velocity with no transient.

Any instantaneous jump in torque demand or velocity at either mode-switch
boundary is a firmware artefact and constitutes a test failure.

Sequence:
   1. Enter PP mode with a far-away target so the motor reaches cruise.
   2. Wait for velocity cruise confirmation and torque demand settling.
   3. Capture pre-switch baseline (PP cruise values).
   4. Pre-load 0x60FF with the actual cruise velocity.
   5. Switch PP → CSV.  Rapid-poll the transition window.
   6. Hold in CSV for CSV_HOLD_SEC (capture steady-state CSV data).
   7. Verify the motor has NOT reached the original PP target yet.
   8. Read pre-switch baseline (CSV steady-state values).
   9. Switch CSV → PP (the original target is still far away).
  10. Re-trigger the PP trajectory (new set-point acknowledge).
  11. Rapid-poll the CSV→PP transition window.
  12. Hold in PP and verify the motor resumes cruise toward the target.
  13. Assert continuity at both transitions.
  14. Disable the drive.

Object Dictionary Access Table

+----------+-----+--------------+---------------------------------------------+
| Index    | Sub | Access       | Purpose                                     |
+==========+=====+==============+=============================================+
| 0x6040   | 0   | read/write   | Controlword                                 |
| 0x6041   | 0   | read         | Statusword                                  |
| 0x6060   | 0   | write        | Modes of operation                          |
| 0x6061   | 0   | read         | Modes of operation display                  |
| 0x6064   | 0   | read         | Position actual value                       |
| 0x606B   | 0   | read         | Velocity demand value                       |
| 0x606C   | 0   | read         | Velocity actual value                       |
| 0x6074   | 0   | read         | Torque demand                               |
| 0x607A   | 0   | read/write   | Target position                             |
| 0x607E   | 0   | write        | Polarity                                    |
| 0x6081   | 0   | read/write   | Profile velocity                            |
| 0x6083   | 0   | read/write   | Profile acceleration                        |
| 0x6084   | 0   | read/write   | Profile deceleration                        |
| 0x60FC   | 0   | read         | Position demand internal value              |
| 0x60FF   | 0   | read/write   | Target velocity                             |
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
import numpy as np

logger = logging.getLogger(__name__)

# ── CiA-402 constants ────────────────────────────────────────────────────
OP_PP  = 1    # Profile Position
OP_CSV = 9    # Cyclic Synchronous Velocity

# Object dictionary indexes
OD_CONTROLWORD          = 0x6040
OD_STATUSWORD           = 0x6041
OD_MODES_OF_OPERATION   = 0x6060
OD_MODES_OF_OP_DISPLAY  = 0x6061
OD_POSITION_DEMAND      = 0x60FC
OD_POSITION_ACTUAL      = 0x6064
OD_VEL_DEMAND           = 0x606B
OD_VEL_ACTUAL           = 0x606C
OD_TORQUE_DEMAND        = 0x6074
OD_TARGET_POSITION      = 0x607A
OD_POLARITY             = 0x607E
OD_PROFILE_VELOCITY     = 0x6081
OD_PROFILE_ACCELERATION = 0x6083
OD_PROFILE_DECELERATION = 0x6084
OD_TARGET_VELOCITY      = 0x60FF
OD_POS_ENC_SRC          = 0x2012
OD_FEED_CONSTANT        = 0x2030

FEED_DISABLED = 4294967295

# ── Test parameters ──────────────────────────────────────────────────────
TEST_RPM            = 1500          # PP profile velocity in RPM
FAR_TARGET          = 1147483647    # Far-away positive target position (ticks)

# Cruise detection parameters
CRUISE_TOL_RPM      = 50            # ±50 RPM tolerance around TEST_RPM
CRUISE_STABLE_COUNT = 5             # Consecutive in-band readings to confirm cruise
CRUISE_POLL_SEC     = 0.3           # Interval between polls
CRUISE_TIMEOUT_SEC  = 30.0          # Hard timeout for cruise detection

# Torque settling parameters
TORQUE_SETTLE_SEC       = 3.0       # Extra time for PI integrator to settle
TORQUE_SAMPLE_COUNT     = 20        # Number of samples per torque median measurement
TORQUE_SAMPLE_INTERVAL  = 0.02      # 20 ms between samples
TORQUE_DRIFT_TOL        = 8.0       # Max permil drift between two median measurements

# Transition monitoring parameters
TRANSITION_POLL_SEC  = 0.02         # 20 ms polling for fine transition capture
TRANSITION_WINDOW    = 3.0          # Seconds to monitor after each switch
CSV_HOLD_SEC         = 5.0          # Hold time in CSV between the two switches
PP_RESUME_HOLD_SEC   = 5.0          # Hold time in PP after switching back

# Pass/fail thresholds (same for both transitions)
TORQUE_JUMP_TOL         = 100       # Max allowed torque demand jump at switch (permil)
TORQUE_FLOOR_MIN        = -1000     # Torque must not drop below this (saturation guard)
VEL_DROP_TOL_RPM        = 200       # Max acceptable velocity actual drop during transition
VEL_DEMAND_DROP_TOL_RPM = 200       # Max acceptable velocity demand drop during transition


# ═══════════════════════════════════════════════════════════════════════════
# Helper: rapid-poll a transition window and return diagnostics
# ═══════════════════════════════════════════════════════════════════════════

def _monitor_transition(mmw, ip, sid, ref_torque, ref_vel_demand_rpm,
                        ref_vel_actual_rpm, to_rpm, vel_str, label,
                        window=TRANSITION_WINDOW, poll_sec=TRANSITION_POLL_SEC):
    """Rapid-poll torque/velocity for *window* seconds after a mode switch.

    Parameters
    ----------
    ref_torque : int
        Torque demand (raw) immediately before the switch.
    ref_vel_demand_rpm, ref_vel_actual_rpm : float
        Velocity demand/actual in RPM immediately before the switch.
    label : str
        Human-readable label for log messages (e.g. "PP→CSV").

    Returns
    -------
    dict with keys:
        samples            – list of (dt, torque, vel_demand_rpm, vel_actual_rpm, pos_demand)
        max_torque_delta   – int
        min_torque         – int
        max_torque         – int
        min_vel_actual_rpm – float
        min_vel_demand_rpm – float
        vel_actual_drop    – float
        vel_demand_drop    – float
    """
    logger.info("Monitoring %s transition for %.1fs (poll every %.0fms) …",
                 label, window, poll_sec * 1000)

    t0 = time.monotonic()

    # Seed with the first immediate reading
    first_trq = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
    first_vd  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
    first_va  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
    first_pd  = mmw.read_object(ip, sid, OD_POSITION_DEMAND, 0)

    min_torque          = first_trq
    max_torque          = first_trq
    max_torque_delta    = abs(first_trq - ref_torque)
    min_vel_actual_rpm  = to_rpm(first_va)
    min_vel_demand_rpm  = to_rpm(first_vd)
    samples = [(time.monotonic() - t0, first_trq,
                to_rpm(first_vd), to_rpm(first_va), first_pd)]

    while (time.monotonic() - t0) < window:
        trq_raw = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
        vd_raw  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
        va_raw  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
        pd_raw  = mmw.read_object(ip, sid, OD_POSITION_DEMAND, 0)
        dt      = time.monotonic() - t0

        vd_rpm = to_rpm(vd_raw)
        va_rpm = to_rpm(va_raw)

        min_torque = min(min_torque, trq_raw)
        max_torque = max(max_torque, trq_raw)
        max_torque_delta = max(max_torque_delta, abs(trq_raw - ref_torque))
        min_vel_actual_rpm = min(min_vel_actual_rpm, va_rpm)
        min_vel_demand_rpm = min(min_vel_demand_rpm, vd_rpm)

        samples.append((dt, trq_raw, vd_rpm, va_rpm, pd_raw))
        logger.debug("  t+%.3fs: torque=%d  vel_demand=%.1f  "
                      "vel_actual=%.1f RPM  pos_demand=%d",
                      dt, trq_raw, vd_rpm, va_rpm, pd_raw)
        time.sleep(poll_sec)

    vel_actual_drop = ref_vel_actual_rpm - min_vel_actual_rpm
    vel_demand_drop = ref_vel_demand_rpm - min_vel_demand_rpm

    return {
        'samples':            samples,
        'max_torque_delta':   max_torque_delta,
        'min_torque':         min_torque,
        'max_torque':         max_torque,
        'min_vel_actual_rpm': min_vel_actual_rpm,
        'min_vel_demand_rpm': min_vel_demand_rpm,
        'vel_actual_drop':    vel_actual_drop,
        'vel_demand_drop':    vel_demand_drop,
    }


def _log_transition_diagnostics(label, ref_torque, ref_vel_demand_rpm,
                                ref_vel_actual_rpm, result, extra_info=""):
    """Pretty-print transition diagnostics to the logger."""
    samples         = result['samples']
    min_torque      = result['min_torque']
    max_torque      = result['max_torque']
    max_td          = result['max_torque_delta']
    min_vd_rpm      = result['min_vel_demand_rpm']
    min_va_rpm      = result['min_vel_actual_rpm']
    vel_actual_drop = result['vel_actual_drop']
    vel_demand_drop = result['vel_demand_drop']
    torque_drop     = ref_torque - min_torque
    torque_spike    = max_torque - ref_torque

    logger.info("═" * 60)
    logger.info("%s TRANSITION DIAGNOSTICS (%d samples over %.1fs):",
                 label, len(samples),
                 samples[-1][0] if samples else 0.0)
    logger.info("─" * 60)
    logger.info("  BEFORE switch:")
    logger.info("    torque demand (0x6074) : %d permil", ref_torque)
    logger.info("    vel demand    (0x606B) : %.1f RPM", ref_vel_demand_rpm)
    logger.info("    vel actual    (0x606C) : %.1f RPM", ref_vel_actual_rpm)
    if extra_info:
        logger.info("    %s", extra_info)
    logger.info("─" * 60)
    logger.info("  DURING TRANSITION (min/max):")
    logger.info("    Min torque demand      : %d permil  (drop = %d)",
                 min_torque, torque_drop)
    logger.info("    Max torque demand      : %d permil  (spike = %d)",
                 max_torque, torque_spike)
    logger.info("    Max |Δtorque|           : %d permil", max_td)
    logger.info("    Min vel demand         : %.1f RPM  (drop = %.1f RPM)",
                 min_vd_rpm, vel_demand_drop)
    logger.info("    Min vel actual         : %.1f RPM  (drop = %.1f RPM)",
                 min_va_rpm, vel_actual_drop)

    if max_td > TORQUE_JUMP_TOL:
        logger.error("")
        logger.error("  ╔═══════════════════════════════════════════════╗")
        logger.error("  ║  TORQUE DISCONTINUITY AT %s SWITCH  ║", label.center(11))
        logger.error("  ╠═══════════════════════════════════════════════╣")
        logger.error("  ║  Torque demand jumped by %d permil.", max_td)
        logger.error("  ║  Pre-switch torque was %d permil.", ref_torque)
        logger.error("  ║                                               ║")
        logger.error("  ║  A bumpless transfer must preserve the        ║")
        logger.error("  ║  velocity loop integrator state so that       ║")
        logger.error("  ║  torque output does not change.               ║")
        logger.error("  ╚═══════════════════════════════════════════════╝")
        logger.error("")

    if vel_demand_drop > VEL_DEMAND_DROP_TOL_RPM:
        logger.error("")
        logger.error("  ╔═══════════════════════════════════════════════╗")
        logger.error("  ║  VELOCITY DEMAND DISCONTINUITY (%s) ║", label.center(7))
        logger.error("  ╠═══════════════════════════════════════════════╣")
        logger.error("  ║  Vel demand dropped from %.1f to %.1f RPM.",
                      ref_vel_demand_rpm, min_vd_rpm)
        logger.error("  ╚═══════════════════════════════════════════════╝")
        logger.error("")
    logger.info("═" * 60)

    # Log first 30 samples at INFO
    n_show = min(30, len(samples))
    logger.info("First %d %s transition samples:", n_show, label)
    logger.info("  %4s  %8s  %8s  %12s  %12s  %12s",
                 "#", "time(s)", "torque", "demand(RPM)",
                 "actual(RPM)", "pos_demand")
    for i in range(n_show):
        dt, trq, vd, va, pd = samples[i]
        logger.info("  [%2d]  %7.3f  %7d  %11.1f  %11.1f  %11d",
                     i, dt, trq, vd, va, pd)


# ═══════════════════════════════════════════════════════════════════════════
# Test Class
# ═══════════════════════════════════════════════════════════════════════════

class TestPPtoCSVtoPP:
    """Dynamic PP → CSV → PP round-trip: maintain velocity and torque
    continuity at both transitions, and return to PP before arriving at
    the target position."""

    def test_pp_csv_pp_round_trip(self, mmw, device):
        """
        1. Move in PP toward a far target, reach cruise.
        2. Switch to CSV — verify torque and velocity continuity.
        3. Hold in CSV (capture steady-state data).
        4. Switch back to PP — verify torque and velocity continuity.
        5. Hold in PP and confirm the motor resumes toward the target.
        """
        ip   = device['ip']
        sid  = device['id']
        name = device['name']
        pos  = device['position']
        logger.info("PP→CSV→PP round-trip test on %s pos %s", name, pos)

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

        def sample_torque(n=TORQUE_SAMPLE_COUNT):
            """Take median-of-N torque demand samples."""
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
            return float(np.median(samples))

        def wait_for_cruise(phase_label, timeout=CRUISE_TIMEOUT_SEC):
            """Poll 0x606C until velocity is stable at TEST_RPM.
            Returns the raw velocity actual at cruise."""
            logger.info("[%s] Polling 0x606C for cruise at %d±%d RPM …",
                         phase_label, TEST_RPM, CRUISE_TOL_RPM)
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
                    logger.info("[%s] Cruise confirmed: 0x606C=%.1f RPM  "
                                 "(%d consecutive reads within ±%d RPM) "
                                 "after %.1fs",
                                 phase_label, vel_actual_rpm,
                                 CRUISE_STABLE_COUNT, CRUISE_TOL_RPM, elapsed)
                    return vel_actual_raw

                if elapsed >= timeout:
                    pytest.fail(
                        f"[{phase_label}] Cruise velocity not reached within "
                        f"{timeout}s. "
                        f"Last 0x606C = {vel_actual_rpm:.1f} RPM "
                        f"(expected {TEST_RPM}±{CRUISE_TOL_RPM} RPM). "
                        f"stable_count={stable_count}/{CRUISE_STABLE_COUNT}"
                    )

                time.sleep(CRUISE_POLL_SEC)

        def wait_for_torque_settle(phase_label):
            """Wait for PI integrator to converge, return settled torque."""
            logger.info("[%s] Waiting %.1fs for torque DC to settle …",
                         phase_label, TORQUE_SETTLE_SEC)
            time.sleep(TORQUE_SETTLE_SEC)

            tq_median_a = sample_torque()
            time.sleep(0.5)
            tq_median_b = sample_torque()
            tq_drift = abs(tq_median_b - tq_median_a)

            if tq_drift > TORQUE_DRIFT_TOL:
                logger.warning("[%s] Torque DC still drifting "
                                "(%.1f → %.1f, drift=%.1f permil). "
                                "Waiting 2 more seconds.",
                                phase_label, tq_median_a, tq_median_b, tq_drift)
                time.sleep(2.0)
                tq_median_b = sample_torque()
                tq_drift = abs(tq_median_b - tq_median_a)

            logger.info("[%s] Settled torque demand = %.1f permil "
                         "(medians: %.1f → %.1f, drift=%.1f)",
                         phase_label, tq_median_b,
                         tq_median_a, tq_median_b, tq_drift)
            return tq_median_b

        try:
            # ===========================================================
            #  PHASE 1 — PP cruise toward far target
            # ===========================================================
            logger.info("=" * 60)
            logger.info("PHASE 1: PP cruise toward far target")
            logger.info("=" * 60)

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
            mmw.write_object(ip, sid, OD_PROFILE_ACCELERATION, 0, prof_acc)
            mmw.write_object(ip, sid, OD_PROFILE_DECELERATION, 0, prof_dec)

            logger.info("  0x6081 profile velocity = %d %s (%.1f RPM)",
                         od_vel, vel_unit, TEST_RPM)
            logger.info("  0x6083 profile acc      = %d", prof_acc)
            logger.info("  0x6084 profile dec      = %d", prof_dec)

            mmw.write_object(ip, sid, OD_TARGET_POSITION, 0, FAR_TARGET)
            mmw.pp_start_next_position_now(ip, sid)

            logger.info("PP running — profile vel=%d %s (%.1f RPM), "
                         "target=%d (positive direction)",
                         od_vel, vel_unit, TEST_RPM, FAR_TARGET)

            # Wait for cruise and torque settling
            wait_for_cruise("PP-initial")
            wait_for_torque_settle("PP-initial")

            # ===========================================================
            #  PHASE 2 — PP → CSV switch
            # ===========================================================
            logger.info("=" * 60)
            logger.info("PHASE 2: PP → CSV switch")
            logger.info("=" * 60)

            # Read baseline BEFORE the switch
            pp_before_vel_demand = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            pp_before_vel_actual = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            pp_before_torque     = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            pp_before_pos_actual = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)

            logger.info("BEFORE PP→CSV switch:")
            logger.info("  0x606B vel demand      = %s", vel_str(pp_before_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(pp_before_vel_actual))
            logger.info("  0x6074 torque demand   = %d", pp_before_torque)
            logger.info("  0x6064 position actual = %d", pp_before_pos_actual)
            logger.info("  Distance to target     = %d ticks",
                         FAR_TARGET - pp_before_pos_actual)

            # Pre-load CSV target velocity = PP cruise actual velocity
            csv_target_vel = pp_before_vel_actual  # raw OD units
            logger.info("Pre-loading 0x60FF = %s (PP cruise actual velocity)",
                         vel_str(csv_target_vel))
            mmw.write_object(ip, sid, OD_TARGET_VELOCITY, 0, csv_target_vel)

            # Switch PP → CSV
            logger.info("Switching 0x6060: PP(%d) → CSV(%d)  "
                         "[drive stays enabled, target_vel pre-loaded]",
                         OP_PP, OP_CSV)
            mmw.write_object(ip, sid, OD_MODES_OF_OPERATION, 0, OP_CSV)

            # Redundancy: re-write target velocity immediately
            mmw.write_object(ip, sid, OD_TARGET_VELOCITY, 0, csv_target_vel)

            # Read immediate post-switch values
            pp_csv_after_mode = mmw.read_object(ip, sid, OD_MODES_OF_OP_DISPLAY, 0)
            pp_csv_after_trq  = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            pp_csv_after_vd   = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            pp_csv_after_va   = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)

            logger.info("IMMEDIATELY AFTER PP→CSV switch:")
            logger.info("  0x6061 mode display    = %d", pp_csv_after_mode)
            logger.info("  0x6074 torque demand   = %d", pp_csv_after_trq)
            logger.info("  0x606B vel demand      = %s", vel_str(pp_csv_after_vd))
            logger.info("  0x606C vel actual      = %s", vel_str(pp_csv_after_va))

            d_trq = pp_csv_after_trq - pp_before_torque
            d_vd  = pp_csv_after_vd - pp_before_vel_demand
            d_va  = pp_csv_after_va - pp_before_vel_actual
            logger.info("DELTA (after − before):")
            logger.info("  torque      : %d → %d  (Δ %d permil)",
                         pp_before_torque, pp_csv_after_trq, d_trq)
            logger.info("  vel demand  : %s → %s  (Δ %.1f RPM)",
                         vel_str(pp_before_vel_demand),
                         vel_str(pp_csv_after_vd), to_rpm(d_vd))
            logger.info("  vel actual  : %s → %s  (Δ %.1f RPM)",
                         vel_str(pp_before_vel_actual),
                         vel_str(pp_csv_after_va), to_rpm(d_va))

            # Rapid-poll the PP→CSV transition window
            pp_csv_result = _monitor_transition(
                mmw, ip, sid,
                ref_torque=pp_before_torque,
                ref_vel_demand_rpm=to_rpm(pp_before_vel_demand),
                ref_vel_actual_rpm=to_rpm(pp_before_vel_actual),
                to_rpm=to_rpm, vel_str=vel_str,
                label="PP→CSV")

            _log_transition_diagnostics(
                "PP→CSV", pp_before_torque,
                to_rpm(pp_before_vel_demand),
                to_rpm(pp_before_vel_actual),
                pp_csv_result,
                extra_info=f"CSV target vel (0x60FF) : {vel_str(csv_target_vel)}")

            # ===========================================================
            #  PHASE 3 — Hold in CSV (capture steady-state data)
            # ===========================================================
            logger.info("=" * 60)
            logger.info("PHASE 3: Hold in CSV for %.1fs", CSV_HOLD_SEC)
            logger.info("=" * 60)

            # Keep writing target velocity during CSV hold to maintain
            # the cruise velocity (application responsibility in CSV).
            t_hold_start = time.monotonic()
            csv_hold_samples = []
            while (time.monotonic() - t_hold_start) < CSV_HOLD_SEC:
                # Continuously write the target velocity — this is what
                # a real CSV application would do every cycle.
                mmw.write_object(ip, sid, OD_TARGET_VELOCITY, 0, csv_target_vel)
                trq_raw = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
                vd_raw  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
                va_raw  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
                pa_raw  = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)
                dt = time.monotonic() - t_hold_start
                csv_hold_samples.append((dt, trq_raw, to_rpm(vd_raw),
                                         to_rpm(va_raw), pa_raw))
                time.sleep(0.1)

            csv_end_pos = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)
            csv_end_trq = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            csv_end_vd  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            csv_end_va  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)

            logger.info("CSV hold complete:")
            logger.info("  0x6064 position actual = %d", csv_end_pos)
            logger.info("  0x6074 torque demand   = %d", csv_end_trq)
            logger.info("  0x606B vel demand      = %s", vel_str(csv_end_vd))
            logger.info("  0x606C vel actual      = %s", vel_str(csv_end_va))
            logger.info("  Distance to target     = %d ticks",
                         FAR_TARGET - csv_end_pos)

            # Verify the motor has NOT reached the target yet
            assert csv_end_pos < FAR_TARGET, (
                f"Motor reached the target position during CSV hold! "
                f"pos_actual={csv_end_pos} >= target={FAR_TARGET}. "
                f"Cannot test CSV→PP switch."
            )
            logger.info("✓ Motor still far from target "
                         "(pos=%d, target=%d, remaining=%d ticks)",
                         csv_end_pos, FAR_TARGET, FAR_TARGET - csv_end_pos)

            # Log CSV hold samples (first/last few)
            n_csv = len(csv_hold_samples)
            n_show = min(10, n_csv)
            logger.info("CSV hold: %d samples, showing first %d:", n_csv, n_show)
            logger.info("  %4s  %8s  %8s  %12s  %12s  %12s",
                         "#", "time(s)", "torque", "demand(RPM)",
                         "actual(RPM)", "pos_actual")
            for i in range(n_show):
                dt, trq, vd, va, pa = csv_hold_samples[i]
                logger.info("  [%2d]  %7.3f  %7d  %11.1f  %11.1f  %11d",
                             i, dt, trq, vd, va, pa)

            # ===========================================================
            #  PHASE 4 — CSV → PP switch
            # ===========================================================
            logger.info("=" * 60)
            logger.info("PHASE 4: CSV → PP switch")
            logger.info("=" * 60)

            # Read baseline BEFORE the CSV→PP switch
            csv_before_vel_demand = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            csv_before_vel_actual = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            csv_before_torque     = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            csv_before_pos_actual = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)

            logger.info("BEFORE CSV→PP switch:")
            logger.info("  0x606B vel demand      = %s", vel_str(csv_before_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(csv_before_vel_actual))
            logger.info("  0x6074 torque demand   = %d", csv_before_torque)
            logger.info("  0x6064 position actual = %d", csv_before_pos_actual)

            # Ensure PP profile parameters are still correct before switching back
            mmw.write_object(ip, sid, OD_PROFILE_VELOCITY, 0, od_vel)
            mmw.write_object(ip, sid, OD_PROFILE_ACCELERATION, 0, prof_acc)
            mmw.write_object(ip, sid, OD_PROFILE_DECELERATION, 0, prof_dec)
            # The original target position is still set from Phase 1.
            # Re-write it for safety.
            mmw.write_object(ip, sid, OD_TARGET_POSITION, 0, FAR_TARGET)

            logger.info("PRE-SWITCH writes (restoring PP parameters):")
            logger.info("  0x6081 profile velocity = %d %s (%.1f RPM)",
                         od_vel, vel_unit, TEST_RPM)
            logger.info("  0x6083 profile acc      = %d", prof_acc)
            logger.info("  0x6084 profile dec      = %d", prof_dec)
            logger.info("  0x607A target position  = %d", FAR_TARGET)

            # Switch CSV → PP
            logger.info("Switching 0x6060: CSV(%d) → PP(%d)  "
                         "[drive stays enabled, original target still pending]",
                         OP_CSV, OP_PP)
            mmw.write_object(ip, sid, OD_MODES_OF_OPERATION, 0, OP_PP)

            # Re-trigger PP trajectory so the profiler resumes toward
            # the far target from the current position.
            mmw.pp_start_next_position_now(ip, sid)
            logger.info("PP trajectory re-triggered (new set-point acknowledge)")

            # Read immediate post-switch values
            csv_pp_after_mode = mmw.read_object(ip, sid, OD_MODES_OF_OP_DISPLAY, 0)
            csv_pp_after_trq  = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            csv_pp_after_vd   = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            csv_pp_after_va   = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)

            logger.info("IMMEDIATELY AFTER CSV→PP switch:")
            logger.info("  0x6061 mode display    = %d", csv_pp_after_mode)
            logger.info("  0x6074 torque demand   = %d", csv_pp_after_trq)
            logger.info("  0x606B vel demand      = %s", vel_str(csv_pp_after_vd))
            logger.info("  0x606C vel actual      = %s", vel_str(csv_pp_after_va))

            d_trq2 = csv_pp_after_trq - csv_before_torque
            d_vd2  = csv_pp_after_vd - csv_before_vel_demand
            d_va2  = csv_pp_after_va - csv_before_vel_actual
            logger.info("DELTA (after − before):")
            logger.info("  torque      : %d → %d  (Δ %d permil)",
                         csv_before_torque, csv_pp_after_trq, d_trq2)
            logger.info("  vel demand  : %s → %s  (Δ %.1f RPM)",
                         vel_str(csv_before_vel_demand),
                         vel_str(csv_pp_after_vd), to_rpm(d_vd2))
            logger.info("  vel actual  : %s → %s  (Δ %.1f RPM)",
                         vel_str(csv_before_vel_actual),
                         vel_str(csv_pp_after_va), to_rpm(d_va2))

            # Rapid-poll the CSV→PP transition window
            csv_pp_result = _monitor_transition(
                mmw, ip, sid,
                ref_torque=csv_before_torque,
                ref_vel_demand_rpm=to_rpm(csv_before_vel_demand),
                ref_vel_actual_rpm=to_rpm(csv_before_vel_actual),
                to_rpm=to_rpm, vel_str=vel_str,
                label="CSV→PP")

            _log_transition_diagnostics(
                "CSV→PP", csv_before_torque,
                to_rpm(csv_before_vel_demand),
                to_rpm(csv_before_vel_actual),
                csv_pp_result,
                extra_info=f"PP target position (0x607A) : {FAR_TARGET}")

            # ===========================================================
            #  PHASE 5 — Hold in PP, verify motor resumes cruise
            # ===========================================================
            logger.info("=" * 60)
            logger.info("PHASE 5: Hold in PP for %.1fs, verify cruise resumes",
                         PP_RESUME_HOLD_SEC)
            logger.info("=" * 60)

            time.sleep(PP_RESUME_HOLD_SEC)

            final_mode       = mmw.read_object(ip, sid, OD_MODES_OF_OP_DISPLAY, 0)
            final_torque     = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            final_vel_demand = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            final_vel_actual = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            final_pos_actual = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)

            logger.info("PP after %.1fs hold:", PP_RESUME_HOLD_SEC)
            logger.info("  0x6061 mode display    = %d", final_mode)
            logger.info("  0x6074 torque demand   = %d", final_torque)
            logger.info("  0x606B vel demand      = %s", vel_str(final_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(final_vel_actual))
            logger.info("  0x6064 position actual = %d", final_pos_actual)
            logger.info("  Distance to target     = %d ticks",
                         FAR_TARGET - final_pos_actual)

            # Verify the motor is still moving (position advanced)
            assert final_pos_actual > csv_end_pos, (
                f"Motor stopped after CSV→PP switch! "
                f"pos_actual={final_pos_actual} not greater than "
                f"CSV end pos={csv_end_pos}."
            )

            # ===========================================================
            #  ASSERTIONS
            # ===========================================================
            logger.info("=" * 60)
            logger.info("ASSERTIONS")
            logger.info("=" * 60)

            # ── PP → CSV transition assertions ────────────────────────

            # A1. Mode must have switched to CSV
            assert pp_csv_after_mode == OP_CSV, (
                f"[PP→CSV] Mode did not switch to CSV. "
                f"0x6061 = {pp_csv_after_mode} (expected {OP_CSV})"
            )

            # A2. Torque demand continuous at PP→CSV boundary
            assert pp_csv_result['max_torque_delta'] <= TORQUE_JUMP_TOL, (
                f"[PP→CSV] TORQUE DISCONTINUITY: torque demand jumped by "
                f"{pp_csv_result['max_torque_delta']} permil "
                f"(tolerance={TORQUE_JUMP_TOL}). "
                f"PP cruise torque was {pp_before_torque}. "
                f"Min={pp_csv_result['min_torque']}, "
                f"Max={pp_csv_result['max_torque']}."
            )

            # A3. Torque floor at PP→CSV
            assert pp_csv_result['min_torque'] >= TORQUE_FLOOR_MIN, (
                f"[PP→CSV] TORQUE SATURATION: torque demand dropped to "
                f"{pp_csv_result['min_torque']} permil "
                f"(floor={TORQUE_FLOOR_MIN})."
            )

            # A4. Velocity actual continuous at PP→CSV
            assert pp_csv_result['vel_actual_drop'] <= VEL_DROP_TOL_RPM, (
                f"[PP→CSV] Velocity actual dropped by "
                f"{pp_csv_result['vel_actual_drop']:.1f} RPM "
                f"(tolerance={VEL_DROP_TOL_RPM})."
            )

            # A5. Velocity demand continuous at PP→CSV
            assert pp_csv_result['vel_demand_drop'] <= VEL_DEMAND_DROP_TOL_RPM, (
                f"[PP→CSV] Velocity demand dropped by "
                f"{pp_csv_result['vel_demand_drop']:.1f} RPM "
                f"(tolerance={VEL_DEMAND_DROP_TOL_RPM})."
            )

            logger.info("PASS [PP→CSV]: torque continuous     "
                         "(max |Δ|=%d ≤ %d permil)",
                         pp_csv_result['max_torque_delta'], TORQUE_JUMP_TOL)
            logger.info("PASS [PP→CSV]: torque floor held     "
                         "(min=%d ≥ %d permil)",
                         pp_csv_result['min_torque'], TORQUE_FLOOR_MIN)
            logger.info("PASS [PP→CSV]: vel actual continuous "
                         "(drop=%.1f ≤ %d RPM)",
                         pp_csv_result['vel_actual_drop'], VEL_DROP_TOL_RPM)
            logger.info("PASS [PP→CSV]: vel demand continuous "
                         "(drop=%.1f ≤ %d RPM)",
                         pp_csv_result['vel_demand_drop'], VEL_DEMAND_DROP_TOL_RPM)

            # ── CSV → PP transition assertions ────────────────────────

            # B1. Mode must have switched back to PP
            assert csv_pp_after_mode == OP_PP, (
                f"[CSV→PP] Mode did not switch to PP. "
                f"0x6061 = {csv_pp_after_mode} (expected {OP_PP})"
            )

            # B2. Torque demand continuous at CSV→PP boundary
            assert csv_pp_result['max_torque_delta'] <= TORQUE_JUMP_TOL, (
                f"[CSV→PP] TORQUE DISCONTINUITY: torque demand jumped by "
                f"{csv_pp_result['max_torque_delta']} permil "
                f"(tolerance={TORQUE_JUMP_TOL}). "
                f"CSV torque was {csv_before_torque}. "
                f"Min={csv_pp_result['min_torque']}, "
                f"Max={csv_pp_result['max_torque']}."
            )

            # B3. Torque floor at CSV→PP
            assert csv_pp_result['min_torque'] >= TORQUE_FLOOR_MIN, (
                f"[CSV→PP] TORQUE SATURATION: torque demand dropped to "
                f"{csv_pp_result['min_torque']} permil "
                f"(floor={TORQUE_FLOOR_MIN})."
            )

            # B4. Velocity actual continuous at CSV→PP
            assert csv_pp_result['vel_actual_drop'] <= VEL_DROP_TOL_RPM, (
                f"[CSV→PP] Velocity actual dropped by "
                f"{csv_pp_result['vel_actual_drop']:.1f} RPM "
                f"(tolerance={VEL_DROP_TOL_RPM})."
            )

            # B5. Velocity demand continuous at CSV→PP
            assert csv_pp_result['vel_demand_drop'] <= VEL_DEMAND_DROP_TOL_RPM, (
                f"[CSV→PP] Velocity demand dropped by "
                f"{csv_pp_result['vel_demand_drop']:.1f} RPM "
                f"(tolerance={VEL_DEMAND_DROP_TOL_RPM})."
            )

            logger.info("PASS [CSV→PP]: torque continuous     "
                         "(max |Δ|=%d ≤ %d permil)",
                         csv_pp_result['max_torque_delta'], TORQUE_JUMP_TOL)
            logger.info("PASS [CSV→PP]: torque floor held     "
                         "(min=%d ≥ %d permil)",
                         csv_pp_result['min_torque'], TORQUE_FLOOR_MIN)
            logger.info("PASS [CSV→PP]: vel actual continuous "
                         "(drop=%.1f ≤ %d RPM)",
                         csv_pp_result['vel_actual_drop'], VEL_DROP_TOL_RPM)
            logger.info("PASS [CSV→PP]: vel demand continuous "
                         "(drop=%.1f ≤ %d RPM)",
                         csv_pp_result['vel_demand_drop'], VEL_DEMAND_DROP_TOL_RPM)

            # ── Final state assertions ────────────────────────────────

            # C1. Final mode must be PP
            assert final_mode == OP_PP, (
                f"Final mode is not PP. "
                f"0x6061 = {final_mode} (expected {OP_PP})"
            )

            # C2. Motor must still be moving toward target
            final_vel_rpm = to_rpm(final_vel_actual)
            assert final_vel_rpm > 0, (
                f"Motor is not moving after returning to PP. "
                f"vel_actual = {final_vel_rpm:.1f} RPM."
            )

            logger.info("PASS: final mode is PP       (0x6061=%d)", final_mode)
            logger.info("PASS: motor still moving     (vel=%.1f RPM)",
                         final_vel_rpm)
            logger.info("")
            logger.info("═" * 60)
            logger.info("  ALL ASSERTIONS PASSED — PP → CSV → PP round-trip OK")
            logger.info("═" * 60)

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
