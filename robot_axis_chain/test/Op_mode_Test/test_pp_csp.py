#!/usr/bin/env python3
"""PP → CSP Dynamic Mode Transition
=====================================

Test to ensure that when the drive is moving toward a far-away positive
target in Profile Position (PP) mode at cruise velocity, it can be
dynamically switched to Cyclic Synchronous Position (CSP) mode while
maintaining constant velocity and torque.

Test Philosophy – Velocity & Torque Continuity
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
During PP cruise the motor moves at a constant velocity and the torque
demand settles to a steady friction/load-compensation value.  When
switching to CSP the application becomes responsible for generating
target positions.  A predictive-ramp background thread is started
**before** the switch, writing target positions that advance at the
motor's current cruise speed.  This ensures that when the firmware
activates CSP:

  * The target position is always close to the actual position
    → no position-error spike → no torque spike.
  * The velocity implied by the target-position trajectory matches
    the motor's actual velocity → no velocity discontinuity.

Any instantaneous jump in torque demand or velocity at the mode-switch
boundary is a firmware artefact and constitutes a test failure.

Sequence:
  1. Enter PP mode with a far-away positive target so the motor reaches
     cruise velocity and stays there.
  2. Wait for velocity cruise confirmation and torque demand settling.
  3. Start a predictive CSP ramp thread (writes target positions at the
     cruise velocity) — this runs BEFORE the switch so that the first
     target position CSP sees is up-to-date.
  4. Dynamically switch 0x6060 from PP (1) to CSP (8) — drive stays in
     Operation Enabled.
  5. Rapid-poll torque demand, velocity demand/actual, and position
     demand for a transition window to detect any discontinuity.
  6. Assert that torque and velocity remained constant across the switch.
  7. Hold in CSP and verify the motor continues at steady state.
  8. Stop the CSP ramp thread and disable the drive.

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
import threading
import pytest

logger = logging.getLogger(__name__)

# ── CiA-402 constants ────────────────────────────────────────────────────
OP_PP  = 1    # Profile Position
OP_CSP = 8    # Cyclic Synchronous Position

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
CSP_RAMP_REVOLUTIONS = 500          # Distance for CSP ramp (motor cruises long before reaching it)
CSP_SUSTAIN_SEC     = 30.0          # CSP thread sustain time at final position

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
TRANSITION_WINDOW    = 3.0          # Seconds to monitor after the switch
CSP_HOLD_SEC         = 5.0          # Hold time in CSP after transition monitoring

# Pass/fail thresholds
TORQUE_JUMP_TOL         = 100       # Max allowed torque demand jump at switch (permil)
TORQUE_FLOOR_MIN        = -1000     # Torque must not drop below this (saturation guard)
VEL_DROP_TOL_RPM        = 200       # Max acceptable velocity actual drop during transition
VEL_DEMAND_DROP_TOL_RPM = 200       # Max acceptable velocity demand drop during transition


# ===========================================================================
# CSP Predictive Ramp Thread
# ===========================================================================

def _start_csp_predictive_ramp(mmw, ip, sid, start_pos, cruise_vel_tps,
                                target_vel_tps, acc_tps2, dec_tps2,
                                ramp_ticks, sustain_sec=30.0):
    """Start a background thread that writes target positions for CSP mode.

    Uses **predictive** position generation — computes target positions
    purely from time and known velocity.  Only one SDO *write* per
    iteration (no reads), minimising per-loop latency.

    The thread starts **immediately**.  Before the CSP mode switch the
    writes are harmless (PP ignores externally written target_position
    since its own profiler overwrites it).  After the switch, CSP picks
    up the latest written position.

    Parameters
    ----------
    mmw : object
        Motion master wrapper.
    ip, sid : str, int
        Device network address and slave ID.
    start_pos : int
        The motor's position at thread start time.
    cruise_vel_tps : float
        The motor's current velocity in ticks/second.  The ramp starts
        at this velocity for bumpless continuity.
    target_vel_tps : float
        The target cruise velocity in ticks/second.
    acc_tps2, dec_tps2 : float
        Acceleration/deceleration in ticks/second².
    ramp_ticks : int
        Total distance to travel before decelerating.
    sustain_sec : float
        Time to hold at the final position after ramp completes.

    Returns
    -------
    (stop_event, thread) : (threading.Event, threading.Thread)
        Set stop_event to abort the ramp.
    """
    stop_event = threading.Event()
    start_time = time.monotonic()

    def _predictive_ramp():
        vel = float(cruise_vel_tps)
        pos = float(start_pos)
        dist = 0.0
        total_dist = float(ramp_ticks)
        t_prev = start_time

        while not stop_event.is_set():
            now = time.monotonic()
            dt = max(0.001, min(now - t_prev, 0.5))
            t_prev = now

            remaining = total_dist - dist
            decel_d = (vel ** 2) / (2.0 * dec_tps2) if vel > 0 and dec_tps2 > 0 else 0

            if remaining <= decel_d and vel > 0:
                vel = max(0, vel - dec_tps2 * dt)
            elif vel < target_vel_tps:
                vel = min(target_vel_tps, vel + acc_tps2 * dt)

            if vel <= 0 and dist >= total_dist * 0.99:
                final_pos = start_pos + ramp_ticks
                try:
                    mmw.write_object(ip, sid, OD_TARGET_POSITION, 0, final_pos)
                except Exception:
                    pass
                break

            step = vel * dt
            dist += step
            pos += step  # always positive direction

            try:
                mmw.write_object(ip, sid, OD_TARGET_POSITION, 0, int(round(pos)))
            except Exception:
                pass

            stop_event.wait(0.001)

        # Sustain at final position
        if not stop_event.is_set():
            stop_event.wait(sustain_sec)

    thread = threading.Thread(target=_predictive_ramp, daemon=True)
    thread.start()
    return stop_event, thread


# ===========================================================================
# Test Class
# ===========================================================================

class TestPPtoCSP:
    """Dynamic PP → CSP transition: maintain constant velocity and torque."""

    def test_pp_to_csp_transition(self, mmw, device):
        """
        Move in PP toward a far positive target, reach cruise, then switch
        to CSP with a background thread providing target positions at the
        same cruise velocity.  Assert that torque demand and velocity
        remain constant across the mode boundary.
        """
        ip   = device['ip']
        sid  = device['id']
        name = device['name']
        pos  = device['position']
        logger.info("PP→CSP test on %s pos %s", name, pos)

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

        def rpm_to_tps(rpm_val):
            """Convert RPM to ticks per second."""
            return abs(rpm_val) * resolution / (60.0 * gear)

        def od_acc_to_tps2(od_val):
            """Convert OD acceleration value to ticks/s²."""
            return abs(od_val) * resolution / (60.0 * gear)

        logger.info("  resolution=%d  gear=%.4f", resolution, gear)
        logger.info("  SI velocity unit: %s (si_vel=%.6f)", vel_unit, si_vel)
        logger.info("  prof_acc=%d  prof_dec=%d", prof_acc, prof_dec)
        logger.info("  TEST_RPM=%d RPM → OD value=%d %s",
                     TEST_RPM, rpm_to_od(TEST_RPM), vel_unit)
        logger.info("  cruise criteria: %d±%d RPM, %d consecutive stable reads, "
                     "poll every %.1fs, timeout %.0fs",
                     TEST_RPM, CRUISE_TOL_RPM, CRUISE_STABLE_COUNT,
                     CRUISE_POLL_SEC, CRUISE_TIMEOUT_SEC)

        csp_stop_event = None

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

            # ── 3. Set far-away positive target and start PP trajectory
            mmw.write_object(ip, sid, OD_TARGET_POSITION, 0, FAR_TARGET)
            mmw.pp_start_next_position_now(ip, sid)

            logger.info("PP running — profile vel=%d %s (%.1f RPM), "
                         "target=%d (positive direction)",
                         od_vel, vel_unit, TEST_RPM, FAR_TARGET)

            # ── 4. Wait for cruise velocity ───────────────────────────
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
            logger.info("Waiting %.1fs for torque DC to settle …",
                         TORQUE_SETTLE_SEC)
            time.sleep(TORQUE_SETTLE_SEC)

            import numpy as np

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

            settled_torque = tq_median_b
            logger.info("Settled torque demand = %.1f permil "
                         "(medians: %.1f → %.1f, drift=%.1f)",
                         settled_torque, tq_median_a, tq_median_b, tq_drift)

            # ── 6. Read all values BEFORE the switch ──────────────────
            before_vel_demand = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            before_vel_actual = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            before_torque     = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            before_pos_demand = mmw.read_object(ip, sid, OD_POSITION_DEMAND, 0)
            before_pos_actual = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)

            logger.info("BEFORE switch (PP cruise):")
            logger.info("  0x606B vel demand      = %s", vel_str(before_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(before_vel_actual))
            logger.info("  0x6074 torque demand   = %d", before_torque)
            logger.info("  0x60FC position demand = %d", before_pos_demand)
            logger.info("  0x6064 position actual = %d", before_pos_actual)

            # ── 7. Start CSP predictive ramp thread BEFORE the switch ─
            #    The thread writes target positions at the motor's
            #    current cruise velocity.  Before the switch these
            #    writes are harmless (PP's profiler overwrites 0x607A).
            #    After the switch, CSP picks up the latest written
            #    position which closely matches actual_pos.
            cruise_vel_tps = rpm_to_tps(to_rpm(before_vel_actual))
            target_vel_tps = rpm_to_tps(TEST_RPM)
            acc_tps2 = od_acc_to_tps2(prof_acc)
            dec_tps2 = od_acc_to_tps2(prof_dec)
            ramp_ticks = int(CSP_RAMP_REVOLUTIONS * resolution / gear)

            logger.info("Starting CSP predictive ramp thread:")
            logger.info("  start_pos      = %d", before_pos_actual)
            logger.info("  cruise_vel     = %.1f ticks/s (%.1f RPM)",
                         cruise_vel_tps, to_rpm(before_vel_actual))
            logger.info("  target_vel     = %.1f ticks/s (%.1f RPM)",
                         target_vel_tps, TEST_RPM)
            logger.info("  ramp distance  = %d ticks (%.1f revolutions)",
                         ramp_ticks, CSP_RAMP_REVOLUTIONS)

            csp_stop_event, csp_thread = _start_csp_predictive_ramp(
                mmw, ip, sid,
                start_pos=before_pos_actual,
                cruise_vel_tps=cruise_vel_tps,
                target_vel_tps=target_vel_tps,
                acc_tps2=acc_tps2,
                dec_tps2=dec_tps2,
                ramp_ticks=ramp_ticks,
                sustain_sec=CSP_SUSTAIN_SEC)

            # Give the ramp thread a moment to write the first few
            # target positions so CSP has a valid starting point.
            time.sleep(0.05)

            # ── 8. Dynamic switch PP → CSP ────────────────────────────
            #    Single write to 0x6060.  The drive stays in Operation
            #    Enabled throughout.  The CSP ramp thread is already
            #    feeding target positions that match the motor's speed.
            logger.info("Switching 0x6060: PP(%d) → CSP(%d)  "
                         "[drive stays enabled, CSP ramp thread running]",
                         OP_PP, OP_CSP)
            mmw.write_object(ip, sid, OD_MODES_OF_OPERATION, 0, OP_CSP)

            # ── 9. Read all values IMMEDIATELY AFTER the switch ───────
            after_vel_demand = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            after_vel_actual = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            after_torque     = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            after_pos_demand = mmw.read_object(ip, sid, OD_POSITION_DEMAND, 0)
            after_pos_actual = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)
            after_mode       = mmw.read_object(ip, sid, OD_MODES_OF_OP_DISPLAY, 0)

            logger.info("AFTER switch (CSP):")
            logger.info("  0x6061 mode display    = %d", after_mode)
            logger.info("  0x606B vel demand      = %s", vel_str(after_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(after_vel_actual))
            logger.info("  0x6074 torque demand   = %d", after_torque)
            logger.info("  0x60FC position demand = %d", after_pos_demand)
            logger.info("  0x6064 position actual = %d", after_pos_actual)

            d_torque     = after_torque - before_torque
            d_vel_demand = after_vel_demand - before_vel_demand
            d_vel_actual = after_vel_actual - before_vel_actual
            logger.info("DELTA (after − before):")
            logger.info("  torque      : %d → %d  (Δ %d permil)",
                         before_torque, after_torque, d_torque)
            logger.info("  vel demand  : %s → %s  (Δ %.1f RPM)",
                         vel_str(before_vel_demand), vel_str(after_vel_demand),
                         to_rpm(d_vel_demand))
            logger.info("  vel actual  : %s → %s  (Δ %.1f RPM)",
                         vel_str(before_vel_actual), vel_str(after_vel_actual),
                         to_rpm(d_vel_actual))
            logger.info("  pos demand  : %d → %d  (Δ %d)",
                         before_pos_demand, after_pos_demand,
                         after_pos_demand - before_pos_demand)

            # ── 10. Rapid-poll the transition window ──────────────────
            logger.info("Monitoring transition for %.1fs (poll every %.0fms) …",
                         TRANSITION_WINDOW, TRANSITION_POLL_SEC * 1000)
            t_switch = time.monotonic()

            pp_torque       = before_torque
            pp_vel_demand   = to_rpm(before_vel_demand)
            pp_vel_actual   = to_rpm(before_vel_actual)

            min_torque       = after_torque
            max_torque       = after_torque
            max_torque_delta = abs(d_torque)
            min_vel_actual_rpm  = to_rpm(after_vel_actual)
            min_vel_demand_rpm  = to_rpm(after_vel_demand)
            transition_samples  = []

            while (time.monotonic() - t_switch) < TRANSITION_WINDOW:
                trq_raw = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
                vd_raw  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
                va_raw  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
                pd_raw  = mmw.read_object(ip, sid, OD_POSITION_DEMAND, 0)
                dt      = time.monotonic() - t_switch

                vd_rpm = to_rpm(vd_raw)
                va_rpm = to_rpm(va_raw)

                min_torque = min(min_torque, trq_raw)
                max_torque = max(max_torque, trq_raw)
                max_torque_delta = max(max_torque_delta,
                                       abs(trq_raw - pp_torque))
                min_vel_actual_rpm = min(min_vel_actual_rpm, va_rpm)
                min_vel_demand_rpm = min(min_vel_demand_rpm, vd_rpm)

                transition_samples.append((dt, trq_raw, vd_rpm, va_rpm, pd_raw))
                logger.debug("  t+%.3fs: torque=%d  vel_demand=%.1f  "
                              "vel_actual=%.1f RPM  pos_demand=%d",
                              dt, trq_raw, vd_rpm, va_rpm, pd_raw)
                time.sleep(TRANSITION_POLL_SEC)

            torque_drop    = pp_torque - min_torque
            torque_spike   = max_torque - pp_torque
            vel_actual_drop = pp_vel_actual - min_vel_actual_rpm
            vel_demand_drop = pp_vel_demand - min_vel_demand_rpm

            # ── 11. Diagnostics ───────────────────────────────────────
            logger.info("═" * 60)
            logger.info("TRANSITION DIAGNOSTICS (%d samples over %.1fs):",
                         len(transition_samples), TRANSITION_WINDOW)
            logger.info("─" * 60)
            logger.info("  BEFORE (PP cruise):")
            logger.info("    torque demand (0x6074) : %d permil", pp_torque)
            logger.info("    vel demand    (0x606B) : %.1f RPM", pp_vel_demand)
            logger.info("    vel actual    (0x606C) : %.1f RPM", pp_vel_actual)
            logger.info("─" * 60)
            logger.info("  DURING TRANSITION (min/max):")
            logger.info("    Min torque demand      : %d permil  (drop = %d)",
                         min_torque, torque_drop)
            logger.info("    Max torque demand      : %d permil  (spike = %d)",
                         max_torque, torque_spike)
            logger.info("    Max |Δtorque|           : %d permil", max_torque_delta)
            logger.info("    Min vel demand         : %.1f RPM  (drop = %.1f RPM)",
                         min_vel_demand_rpm, vel_demand_drop)
            logger.info("    Min vel actual         : %.1f RPM  (drop = %.1f RPM)",
                         min_vel_actual_rpm, vel_actual_drop)

            if max_torque_delta > TORQUE_JUMP_TOL:
                logger.error("")
                logger.error("  ╔═══════════════════════════════════════════════╗")
                logger.error("  ║  TORQUE DISCONTINUITY AT PP → CSP SWITCH     ║")
                logger.error("  ╠═══════════════════════════════════════════════╣")
                logger.error("  ║  Torque demand jumped by %d permil.", max_torque_delta)
                logger.error("  ║  PP cruise torque was %d permil.", pp_torque)
                logger.error("  ║                                               ║")
                logger.error("  ║  Possible causes:                             ║")
                logger.error("  ║   1. Position error spike at switch → torque  ║")
                logger.error("  ║      spike from position PID.                 ║")
                logger.error("  ║   2. Feedforward filter not reset to 0.       ║")
                logger.error("  ║   3. Notch filter wrongly reset.              ║")
                logger.error("  ║                                               ║")
                logger.error("  ║  FIX: On PP→CSP switch, the CSP controller    ║")
                logger.error("  ║  must see target_pos ≈ actual_pos so that     ║")
                logger.error("  ║  position error is near zero on the first     ║")
                logger.error("  ║  cycle. The predictive ramp thread ensures    ║")
                logger.error("  ║  this from the application side.              ║")
                logger.error("  ╚═══════════════════════════════════════════════╝")
                logger.error("")

            if vel_demand_drop > VEL_DEMAND_DROP_TOL_RPM:
                logger.error("")
                logger.error("  ╔═══════════════════════════════════════════════╗")
                logger.error("  ║  VELOCITY DEMAND DISCONTINUITY               ║")
                logger.error("  ╠═══════════════════════════════════════════════╣")
                logger.error("  ║  Vel demand dropped from %.1f to %.1f RPM.", pp_vel_demand, min_vel_demand_rpm)
                logger.error("  ║  This means the CSP position trajectory is   ║")
                logger.error("  ║  not advancing fast enough, causing the      ║")
                logger.error("  ║  velocity loop to slow down.                 ║")
                logger.error("  ╚═══════════════════════════════════════════════╝")
                logger.error("")
            logger.info("═" * 60)

            # Log first 30 transition samples at INFO for visibility
            n_show = min(30, len(transition_samples))
            logger.info("First %d transition samples:", n_show)
            logger.info("  %4s  %8s  %8s  %12s  %12s  %12s",
                         "#", "time(s)", "torque", "demand(RPM)",
                         "actual(RPM)", "pos_demand")
            for i in range(n_show):
                dt, trq, vd, va, pd = transition_samples[i]
                logger.info("  [%2d]  %7.3f  %7d  %11.1f  %11.1f  %11d",
                             i, dt, trq, vd, va, pd)

            # ── 12. Hold in CSP and log final state ───────────────────
            time.sleep(CSP_HOLD_SEC)

            final_torque     = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            final_vel_demand = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            final_vel_actual = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            final_pos_demand = mmw.read_object(ip, sid, OD_POSITION_DEMAND, 0)
            final_pos_actual = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)
            final_mode       = mmw.read_object(ip, sid, OD_MODES_OF_OP_DISPLAY, 0)

            logger.info("CSP after %.1fs hold:", CSP_HOLD_SEC)
            logger.info("  0x6061 mode display    = %d", final_mode)
            logger.info("  0x6074 torque demand   = %d", final_torque)
            logger.info("  0x606B vel demand      = %s", vel_str(final_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(final_vel_actual))
            logger.info("  0x60FC position demand = %d", final_pos_demand)
            logger.info("  0x6064 position actual = %d", final_pos_actual)

            # ── 13. Assertions ────────────────────────────────────────

            # A. Mode must have switched to CSP
            assert after_mode == OP_CSP, (
                f"Mode did not switch to CSP. "
                f"0x6061 = {after_mode} (expected {OP_CSP})"
            )

            # B. Torque demand must be continuous at the switch boundary.
            #    Primary pass/fail criterion: no torque spike.
            assert max_torque_delta <= TORQUE_JUMP_TOL, (
                f"TORQUE DISCONTINUITY: torque demand jumped by "
                f"{max_torque_delta} permil at PP→CSP switch "
                f"(tolerance={TORQUE_JUMP_TOL}). "
                f"PP cruise torque was {pp_torque}. "
                f"Min={min_torque}, Max={max_torque}."
            )

            # C. Torque demand must not saturate (firmware clamping bug)
            assert min_torque >= TORQUE_FLOOR_MIN, (
                f"TORQUE SATURATION: torque demand dropped to "
                f"{min_torque} permil during transition "
                f"(floor={TORQUE_FLOOR_MIN}). "
                f"This indicates a firmware clamping or reset bug."
            )

            # D. Velocity actual must not drop excessively
            assert vel_actual_drop <= VEL_DROP_TOL_RPM, (
                f"Velocity actual dropped from {pp_vel_actual:.1f} to "
                f"{min_vel_actual_rpm:.1f} RPM during transition "
                f"(drop={vel_actual_drop:.1f}, tolerance={VEL_DROP_TOL_RPM}). "
                f"Likely caused by a position-error spike at the switch."
            )

            # E. Velocity demand must not drop excessively
            assert vel_demand_drop <= VEL_DEMAND_DROP_TOL_RPM, (
                f"Velocity demand dropped from {pp_vel_demand:.1f} to "
                f"{min_vel_demand_rpm:.1f} RPM during transition "
                f"(drop={vel_demand_drop:.1f}, tolerance={VEL_DEMAND_DROP_TOL_RPM}). "
                f"CSP target position trajectory may not be advancing "
                f"fast enough."
            )

            # F. Final mode must still be CSP after the hold period
            assert final_mode == OP_CSP, (
                f"Mode changed during CSP hold. "
                f"0x6061 = {final_mode} (expected {OP_CSP})"
            )

            logger.info("PASS: torque continuous      (max |Δ|=%d ≤ %d permil)",
                         max_torque_delta, TORQUE_JUMP_TOL)
            logger.info("PASS: torque floor held      (min=%d ≥ %d permil)",
                         min_torque, TORQUE_FLOOR_MIN)
            logger.info("PASS: vel actual continuous  (drop=%.1f ≤ %d RPM)",
                         vel_actual_drop, VEL_DROP_TOL_RPM)
            logger.info("PASS: vel demand continuous  (drop=%.1f ≤ %d RPM)",
                         vel_demand_drop, VEL_DEMAND_DROP_TOL_RPM)
            logger.info("PASS: mode confirmed CSP     (0x6061=%d)", final_mode)

        finally:
            # ── Cleanup: stop CSP thread and disable drive ────────────
            if csp_stop_event is not None:
                csp_stop_event.set()
                logger.info("CSP ramp thread stop requested")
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
