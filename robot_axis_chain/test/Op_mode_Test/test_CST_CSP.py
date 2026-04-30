#!/usr/bin/env python3
"""CST -> CSP Dynamic Mode Transition
=====================================

Test to ensure that when the drive is running in Cyclic Synchronous
Torque (CST) mode at a constant torque, it can be dynamically switched
to Cyclic Synchronous Position (CSP) mode while maintaining constant
velocity and torque throughout the transition.

Test Philosophy -- Velocity & Torque Continuity
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
In CST mode the motor is driven with a constant target torque.  After
the velocity stabilises the motor reaches a constant cruise speed
determined by the applied torque vs. friction/load.  At that point the
position is a linear ramp:

    P(t) = P0 + V_cruise * t

When switching to CSP, target_position becomes position_demand each
firmware cycle.  The position controller computes:

    velocity_demand = f(target_position - position_actual)

To maintain the same ramp (constant velocity) after switching, a
background thread writes:

    target_position(t) = P_start + V_cruise * (t - t_start + LEAD)

The LEAD term is critical: each SDO write takes ~200 ms to propagate
through the HTTP REST -> Motion Master -> EtherCAT path.  Without lead
compensation the target that the firmware receives is always
V_cruise * 200 ms ticks BEHIND the motor's actual position.  When CSP
activates it would see target < actual -> negative position error ->
position controller commands reverse -> position demand drops backward
-> torque and velocity spike.

With lead-time compensation every target is computed for
``LEAD`` seconds into the future.  By the time the SDO arrives at the
firmware, the target is approximately aligned with (or slightly ahead
of) position_actual:

    position_error ≈ V_cruise * (LEAD - SDO_latency)  ≥  0

This is started **before** the mode switch.  While still in CST the
writes to 0x607A are harmless (CST ignores target position).  The
instant CSP activates it picks up the latest written target_position
which is ahead of the motor's actual position, so:

  * Position error is small and positive (target slightly ahead)
    -> no backward dip in position demand.
  * The velocity implied by the target trajectory matches the motor's
    actual velocity -> no velocity discontinuity.
  * Torque demand remains close to what it was in CST.

No max-motor-speed manipulation, no lookahead hacking, no trapezoidal
profile -- just a pure linear ramp at the measured cruise velocity
with a lead-time offset to compensate for SDO transport latency.

Sequence:
  1. Enter CST mode with target torque.
  2. Wait for velocity and torque to stabilise (cruise confirmation).
  3. Capture the constant CST velocity baseline.
  4. Start a linear-ramp background thread at the CST cruise velocity
     (writes target positions BEFORE the mode switch).
  5. Dynamically switch 0x6060 from CST (10) to CSP (8) -- drive stays
     in Operation Enabled.
  6. Rapid-poll torque demand, velocity demand/actual and position
     demand for a transition window to detect any discontinuity.
  7. Assert that torque and velocity remained constant across the switch.
  8. Hold in CSP and verify the motor continues at steady state.
  9. Stop the ramp thread and disable the drive.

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
| 0x6071   | 0   | read/write   | Target torque                               |
| 0x6074   | 0   | read         | Torque demand                               |
| 0x607A   | 0   | read/write   | Target position                             |
| 0x607E   | 0   | write        | Polarity                                    |
| 0x6080   | 0   | read/write   | Max motor speed                             |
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
import threading
import pytest

logger = logging.getLogger(__name__)

# -- CiA-402 constants -----------------------------------------------------
OP_CST = 10   # Cyclic Synchronous Torque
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
OD_TARGET_TORQUE        = 0x6071
OD_TORQUE_DEMAND        = 0x6074
OD_TARGET_POSITION      = 0x607A
OD_POLARITY             = 0x607E
OD_MAX_MOTOR_SPEED      = 0x6080
OD_PROFILE_VELOCITY     = 0x6081
OD_PROFILE_ACCELERATION = 0x6083
OD_PROFILE_DECELERATION = 0x6084
OD_TARGET_VELOCITY      = 0x60FF
OD_POS_ENC_SRC          = 0x2012
OD_FEED_CONSTANT        = 0x2030

FEED_DISABLED = 4294967295

# -- Test parameters ------------------------------------------------------
TEST_TORQUE         = 25           # Target torque in CST (permille of rated)

# CST cruise detection parameters
VEL_TOL_RPM         = 50            # +/-50 RPM tolerance for velocity stability
TORQUE_TOL          = 50            # +/-50 permille tolerance for torque stability
STABLE_COUNT        = 5             # Consecutive stable readings to confirm cruise
POLL_SEC            = 0.3           # Interval between stability polls
TIMEOUT_SEC         = 30.0          # Hard timeout for cruise detection
CST_HOLD_SEC        = 3.0           # Hold time in CST after cruise before switching

# Linear ramp thread parameters
RAMP_WRITE_INTERVAL = 0.004         # ~4 ms between SDO writes (250 Hz)
SDO_LEAD_TIME_SEC   = 2.89           # Lead-time offset (seconds) to compensate
                                    # for SDO write transport latency (~200 ms).
                                    # Each target is computed 0.5 s "into the
                                    # future" so that when the firmware receives
                                    # it (~200 ms later) the target is still
                                    # ~0.3 s ahead of position_actual.  This
                                    # prevents position demand from dipping
                                    # backward at the CST->CSP switch.
SDO_SETTLE_SEC      = 1.5           # Seconds to wait after starting the ramp
                                    # thread before issuing the mode switch.
                                    # Must be >> SDO round-trip (~200 ms) so
                                    # that multiple ramp writes have propagated
                                    # to the firmware before CSP activates.

# Transition monitoring parameters
TRANSITION_POLL_SEC  = 0.02         # 20 ms polling for fine transition capture
TRANSITION_WINDOW    = 3.0          # Seconds to monitor after the switch
CSP_HOLD_SEC         = 5.0          # Hold time in CSP after transition monitoring

# Pass/fail thresholds
TORQUE_JUMP_TOL         = 100       # Max allowed torque demand jump at switch (permil)
TORQUE_FLOOR_MIN        = -1000     # Torque must not drop below this (saturation guard)
VEL_DROP_TOL_RPM        = 200       # Max acceptable velocity actual drop during transition
VEL_DEMAND_DROP_TOL_RPM = 200       # Max acceptable velocity demand drop during transition




def _start_csp_linear_ramp(mmw, ip, sid, start_pos, cruise_vel_tps,
                          lead_time_sec=SDO_LEAD_TIME_SEC):
    """Start a background thread that writes a linear position ramp for CSP.

    The thread writes:

        target_position = start_pos + cruise_vel_tps * (elapsed + lead_time)

    The ``lead_time`` shifts every target into the future by a fixed
    amount to compensate for the SDO write transport latency.  Without
    it, the target that the firmware *receives* is always
    ``V * SDO_latency`` ticks behind the motor's actual position,
    which causes position demand to jump backward when CSP activates.

    With ``lead_time ≈ SDO_latency + margin`` the target is always at
    or slightly ahead of position_actual when the firmware processes it.

    Parameters
    ----------
    mmw : object
        Motion master wrapper.
    ip, sid : str, int
        Device network address and slave ID.
    start_pos : int
        The motor's actual position at ramp start time.
    cruise_vel_tps : float
        The motor's current velocity in ticks/second (positive).
    lead_time_sec : float
        Seconds to look ahead when computing each target position.
        Should be >= expected SDO round-trip latency (~0.2 s).

    Returns
    -------
    (stop_event, thread) : (threading.Event, threading.Thread)
        Set stop_event to terminate the ramp thread.
    """
    stop_event = threading.Event()

    def _linear_ramp():
        t_start = time.monotonic()

        while not stop_event.is_set():
            elapsed = time.monotonic() - t_start
            # Compute target for (elapsed + lead_time) seconds from start.
            # By the time this SDO write propagates through the
            # HTTP -> Motion Master -> EtherCAT path (~200 ms), the
            # motor will have advanced to approximately this position,
            # keeping position error small and always positive (target
            # ahead of actual).
            target = int(round(
                start_pos + cruise_vel_tps * (elapsed + lead_time_sec)
            ))

            try:
                mmw.write_object(ip, sid, OD_TARGET_POSITION, 0, target)
            except Exception:
                pass

            stop_event.wait(RAMP_WRITE_INTERVAL)

    thread = threading.Thread(target=_linear_ramp, daemon=True)
    thread.start()
    return stop_event, thread



class TestCSTtoCSP:
    """Dynamic CST -> CSP transition: maintain constant velocity and torque.

    The motor starts in CST with a constant torque.  Once it reaches a
    stable velocity the test transitions to CSP mode with a linear-ramp
    thread providing target positions at the same cruise velocity.
    Because the target trajectory advances at exactly the motor's actual
    speed, velocity and torque remain constant throughout the switch.
    """

    def test_cst_to_csp_transition(self, mmw, device):
        """
        Run in CST at constant torque, capture the resulting constant
        velocity, then switch to CSP with a linear ramp thread writing
        target positions at the same cruise velocity.
        Assert that torque demand and velocity remain constant across
        the mode boundary.
        """
        ip   = device['ip']
        sid  = device['id']
        name = device['name']
        pos  = device['position']
        logger.info("CST->CSP test on %s pos %s", name, pos)

        # -- Read encoder / scaling info --------------------------------
        enc_idx = mmw.read_object(ip, sid, OD_POS_ENC_SRC, 9)
        if not mmw.is_encoder_enabled(ip, sid, enc_idx):
            pytest.skip(f"Encoder not enabled for {name} pos {pos}")

        enc_obj    = mmw.get_encoder_config_object(enc_idx)
        resolution = mmw.read_object(ip, sid, enc_obj, 3)
        gear       = mmw.get_gear_ratio(ip, sid)
        si_vel     = mmw.get_si_unit_scaling_factor(ip, sid)
        prof_acc   = mmw.read_object(ip, sid, OD_PROFILE_ACCELERATION, 0)
        prof_dec   = mmw.read_object(ip, sid, OD_PROFILE_DECELERATION, 0)
        orig_max_speed = mmw.read_object(ip, sid, OD_MAX_MOTOR_SPEED, 0)

        vel_unit = "mRPM" if si_vel < 0.01 else "RPM"

        def to_rpm(raw):
            """Convert a raw OD velocity value to RPM."""
            return raw * si_vel

        def to_mrpm(raw):
            """Convert a raw OD velocity value to mRPM."""
            return raw * si_vel * 1000.0

        def vel_str(raw):
            """Format a raw OD velocity as 'RPM (mRPM)' string."""
            return f"{to_rpm(raw):.1f} RPM ({to_mrpm(raw):.0f} mRPM)  [raw {raw} {vel_unit}]"

        def rpm_to_tps(rpm_val):
            """Convert RPM to ticks per second."""
            return abs(rpm_val) * resolution / (60.0 * gear)

        logger.info("  resolution=%d  gear=%.4f", resolution, gear)
        logger.info("  SI velocity unit: %s (si_vel=%.6f)", vel_unit, si_vel)
        logger.info("  prof_acc=%d  prof_dec=%d", prof_acc, prof_dec)
        logger.info("  original max motor speed (0x6080) = %d", orig_max_speed)
        logger.info("  Test torque target: %d permil", TEST_TORQUE)

        csp_stop_event = None

        try:
            # -- 1. Prepare drive ---------------------------------------
            mmw.write_object(ip, sid, OD_POLARITY, 0, 0)
            try:
                mmw.write_object(ip, sid, OD_FEED_CONSTANT, 0, FEED_DISABLED)
            except Exception:
                pass
            mmw.set_current_position(ip, sid, 0)

            # -- 2. Enter CST mode and apply constant torque ------------
            mmw.set_mode_of_operation(ip, sid, OP_CST)
            mmw.set_device_state(ip, sid, mmw.OPERATION_ENABLED)

            mmw.write_object(ip, sid, OD_PROFILE_ACCELERATION, 0, prof_acc)
            mmw.write_object(ip, sid, OD_PROFILE_DECELERATION, 0, prof_dec)

            mmw.write_object(ip, sid, OD_TARGET_TORQUE, 0, TEST_TORQUE)
            logger.info("CST running -- target torque = %d permil", TEST_TORQUE)

            # -- 3. Wait for velocity and torque to stabilise -----------
            #    Under constant torque the velocity ramps up and settles
            #    to a constant cruise value determined by the load.
            stable_count = 0
            t_start = time.monotonic()
            last_vel = None
            while True:
                vel_actual_raw = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
                torque_actual  = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)

                if last_vel is not None:
                    vel_in_band = abs(to_rpm(vel_actual_raw) - to_rpm(last_vel)) <= VEL_TOL_RPM
                else:
                    vel_in_band = True
                torque_in_band = abs(torque_actual - TEST_TORQUE) <= TORQUE_TOL

                if vel_in_band and torque_in_band:
                    stable_count += 1
                else:
                    stable_count = 0

                last_vel = vel_actual_raw
                elapsed = time.monotonic() - t_start

                if stable_count >= STABLE_COUNT:
                    logger.info("CST cruise confirmed: vel=%.1f RPM, torque=%d "
                                "after %.1fs",
                                to_rpm(vel_actual_raw), torque_actual, elapsed)
                    break

                if elapsed >= TIMEOUT_SEC:
                    pytest.fail(
                        f"CST cruise not reached within {TIMEOUT_SEC}s. "
                        f"Last vel={to_rpm(vel_actual_raw):.1f} RPM, "
                        f"torque={torque_actual}"
                    )

                time.sleep(POLL_SEC)

            # Hold in CST and PRE-SEED target_position
            # ---------------------------------------------------------
            # During CST, writes to 0x607A are harmless (CST ignores
            # target_position).  But we write target_position =
            # position_actual periodically so the firmware already has
            # a valid, up-to-date target when CSP eventually activates.
            #
            # Without this, the firmware's target_position could still
            # be 0 (from set_current_position(0) at start), causing a
            # huge backward position-error spike the instant CSP turns
            # on -- that's the "dip" in position demand.
            # ---------------------------------------------------------
            logger.info("Holding in CST for %.1fs (pre-seeding target_position) ...",
                        CST_HOLD_SEC)
            hold_start = time.monotonic()
            seed_count = 0
            while (time.monotonic() - hold_start) < CST_HOLD_SEC:
                pa = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)
                mmw.write_object(ip, sid, OD_TARGET_POSITION, 0, pa)
                seed_count += 1
                time.sleep(0.4)  # write every ~400 ms
            logger.info("  Pre-seeded target_position %d times (last = %d)",
                        seed_count, pa)

            # -- 4. Capture baseline before the switch ------------------
            before_vel_demand  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            before_vel_actual  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            before_torque      = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            before_pos_demand  = mmw.read_object(ip, sid, OD_POSITION_DEMAND, 0)
            before_pos_actual  = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)

            logger.info("BEFORE switch (CST cruise):")
            logger.info("  0x606B vel demand      = %s", vel_str(before_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(before_vel_actual))
            logger.info("  0x6074 torque demand   = %d", before_torque)
            logger.info("  0x60FC position demand = %d", before_pos_demand)
            logger.info("  0x6064 position actual = %d", before_pos_actual)

            cst_cruise_vel_rpm = to_rpm(before_vel_actual)

            logger.info("CST cruise velocity = %.1f RPM", cst_cruise_vel_rpm)

            # -- 5. Start linear ramp thread BEFORE the switch ----------
            #    Convert cruise velocity to ticks/second for the ramp.
            #    Read a fresh position as the ramp start point.
            #    The thread writes target_position = start + V * t.
            #    While in CST these writes are harmless (CST ignores
            #    0x607A).  After the switch CSP picks up the latest
            #    written position which advances at the motor's speed.
            cruise_vel_tps = rpm_to_tps(cst_cruise_vel_rpm)
            ramp_start_pos = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)

            lead_offset_ticks = int(cruise_vel_tps * SDO_LEAD_TIME_SEC)

            logger.info("Starting CSP linear ramp thread:")
            logger.info("  start_pos       = %d (fresh actual position read)",
                        ramp_start_pos)
            logger.info("  cruise_vel      = %.1f ticks/s (%.1f RPM)",
                        cruise_vel_tps, cst_cruise_vel_rpm)
            logger.info("  SDO lead time   = %.3f s", SDO_LEAD_TIME_SEC)
            logger.info("  lead offset     = %d ticks (%.1f revs)",
                        lead_offset_ticks,
                        lead_offset_ticks / resolution if resolution else 0)
            logger.info("  -> first target = %d  (start + V * lead)",
                        ramp_start_pos + lead_offset_ticks)
            logger.info("  write interval  = %.1f ms", RAMP_WRITE_INTERVAL * 1000)

            csp_stop_event, csp_thread = _start_csp_linear_ramp(
                mmw, ip, sid,
                start_pos=ramp_start_pos,
                cruise_vel_tps=cruise_vel_tps,
                lead_time_sec=SDO_LEAD_TIME_SEC)

            # Wait for ramp-thread SDO writes to propagate to firmware.
            # ---------------------------------------------------------
            # Each SDO write takes ~200 ms to travel through the
            # HTTP -> Motion Master -> EtherCAT path.  We must wait
            # long enough that MULTIPLE ramp writes have arrived at the
            # firmware before we issue the mode switch.  If we switch
            # too early, the firmware's target_position is still the old
            # pre-seeded value (or worse, 0) and position demand dips.
            # ---------------------------------------------------------
            logger.info("Waiting %.1fs for ramp thread writes to propagate ...",
                        SDO_SETTLE_SEC)
            time.sleep(SDO_SETTLE_SEC)

            # Read back target_position to confirm the firmware has a
            # fresh value (diagnostic only -- the ramp thread keeps
            # writing regardless).
            tp_verify = mmw.read_object(ip, sid, OD_TARGET_POSITION, 0)
            pa_verify = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)
            logger.info("  Pre-switch verify: target_pos=%d  pos_actual=%d  "
                        "delta=%d ticks",
                        tp_verify, pa_verify, tp_verify - pa_verify)

            # -- 6. Dynamic switch CST -> CSP ---------------------------
            #    Single write to 0x6060.  The drive stays in Operation
            #    Enabled throughout.  The linear ramp thread is already
            #    feeding target positions that match the motor's speed
            #    and the firmware has received multiple fresh targets.
            logger.info("Switching 0x6060: CST(%d) -> CSP(%d)  "
                        "[drive stays enabled, linear ramp thread running]",
                        OP_CST, OP_CSP)
            mmw.write_object(ip, sid, OD_MODES_OF_OPERATION, 0, OP_CSP)

            # -- 7. Read values IMMEDIATELY AFTER the switch ------------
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
            logger.info("DELTA (after - before):")
            logger.info("  torque      : %d -> %d  (d %d permil)",
                        before_torque, after_torque, d_torque)
            logger.info("  vel demand  : %s -> %s  (d %.1f RPM)",
                        vel_str(before_vel_demand), vel_str(after_vel_demand),
                        to_rpm(d_vel_demand))
            logger.info("  vel actual  : %s -> %s  (d %.1f RPM)",
                        vel_str(before_vel_actual), vel_str(after_vel_actual),
                        to_rpm(d_vel_actual))
            logger.info("  pos demand  : %d -> %d  (d %d)",
                        before_pos_demand, after_pos_demand,
                        after_pos_demand - before_pos_demand)

            # -- 8. Rapid-poll the transition window --------------------
            logger.info("Monitoring transition for %.1fs (poll every %.0fms) ...",
                        TRANSITION_WINDOW, TRANSITION_POLL_SEC * 1000)
            t_switch = time.monotonic()

            cst_torque         = before_torque
            cst_vel_demand_rpm = to_rpm(before_vel_demand)
            cst_vel_actual_rpm = to_rpm(before_vel_actual)

            min_torque          = after_torque
            max_torque          = after_torque
            max_torque_delta    = abs(d_torque)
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
                                       abs(trq_raw - cst_torque))
                min_vel_actual_rpm = min(min_vel_actual_rpm, va_rpm)
                min_vel_demand_rpm = min(min_vel_demand_rpm, vd_rpm)

                transition_samples.append((dt, trq_raw, vd_rpm, va_rpm, pd_raw))
                logger.debug("  t+%.3fs: torque=%d  vel_demand=%.1f  "
                             "vel_actual=%.1f RPM  pos_demand=%d",
                             dt, trq_raw, vd_rpm, va_rpm, pd_raw)
                time.sleep(TRANSITION_POLL_SEC)

            torque_drop     = cst_torque - min_torque
            torque_spike    = max_torque - cst_torque
            vel_actual_drop = cst_vel_actual_rpm - min_vel_actual_rpm
            vel_demand_drop = cst_vel_demand_rpm - min_vel_demand_rpm

            # -- 9. Diagnostics -----------------------------------------
            logger.info("=" * 60)
            logger.info("TRANSITION DIAGNOSTICS (%d samples over %.1fs):",
                        len(transition_samples), TRANSITION_WINDOW)
            logger.info("-" * 60)
            logger.info("  BEFORE (CST cruise):")
            logger.info("    torque demand (0x6074) : %d permil", cst_torque)
            logger.info("    vel demand    (0x606B) : %.1f RPM", cst_vel_demand_rpm)
            logger.info("    vel actual    (0x606C) : %.1f RPM", cst_vel_actual_rpm)
            logger.info("-" * 60)
            logger.info("  DURING TRANSITION (min/max):")
            logger.info("    Min torque demand      : %d permil  (drop = %d)",
                        min_torque, torque_drop)
            logger.info("    Max torque demand      : %d permil  (spike = %d)",
                        max_torque, torque_spike)
            logger.info("    Max |d_torque|         : %d permil", max_torque_delta)
            logger.info("    Min vel demand         : %.1f RPM  (drop = %.1f RPM)",
                        min_vel_demand_rpm, vel_demand_drop)
            logger.info("    Min vel actual         : %.1f RPM  (drop = %.1f RPM)",
                        min_vel_actual_rpm, vel_actual_drop)

            if max_torque_delta > TORQUE_JUMP_TOL:
                logger.error("")
                logger.error("  +===============================================+")
                logger.error("  |  TORQUE DISCONTINUITY AT CST -> CSP SWITCH    |")
                logger.error("  +===============================================+")
                logger.error("  |  Torque demand jumped by %d permil.", max_torque_delta)
                logger.error("  |  CST cruise torque was %d permil.", cst_torque)
                logger.error("  |                                               |")
                logger.error("  |  Possible causes:                             |")
                logger.error("  |   1. Position error spike at switch -> torque |")
                logger.error("  |      spike from position PID.                 |")
                logger.error("  |   2. Feedforward filter not reset to 0.       |")
                logger.error("  |   3. Notch filter wrongly reset.              |")
                logger.error("  +===============================================+")
                logger.error("")

            if vel_demand_drop > VEL_DEMAND_DROP_TOL_RPM:
                logger.error("")
                logger.error("  +===============================================+")
                logger.error("  |  VELOCITY DEMAND DISCONTINUITY                |")
                logger.error("  +===============================================+")
                logger.error("  |  Vel demand dropped from %.1f to %.1f RPM.",
                             cst_vel_demand_rpm, min_vel_demand_rpm)
                logger.error("  |  The linear ramp target is not advancing     |")
                logger.error("  |  fast enough or SDO write latency is too     |")
                logger.error("  |  high, causing the position controller to    |")
                logger.error("  |  slow down.                                  |")
                logger.error("  +===============================================+")
                logger.error("")
            logger.info("=" * 60)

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

            # -- 10. Hold in CSP and log final state --------------------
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

            # -- 11. Assertions -----------------------------------------

            # A. Mode must have switched to CSP
            assert after_mode == OP_CSP, (
                f"Mode did not switch to CSP. "
                f"0x6061 = {after_mode} (expected {OP_CSP})"
            )

            # B. Torque demand must be continuous at the switch boundary.
            assert max_torque_delta <= TORQUE_JUMP_TOL, (
                f"TORQUE DISCONTINUITY: torque demand jumped by "
                f"{max_torque_delta} permil at CST->CSP switch "
                f"(tolerance={TORQUE_JUMP_TOL}). "
                f"CST cruise torque was {cst_torque}. "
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
                f"Velocity actual dropped from {cst_vel_actual_rpm:.1f} to "
                f"{min_vel_actual_rpm:.1f} RPM during transition "
                f"(drop={vel_actual_drop:.1f}, tolerance={VEL_DROP_TOL_RPM}). "
                f"Likely caused by a position-error spike at the switch."
            )

            # E. Velocity demand must not drop excessively
            #    NOTE: In CST mode vel_demand is 0 (velocity loop unused).
            #    After switching to CSP, vel_demand should jump to
            #    ~cruise_velocity.  We check that it does not go
            #    *negative* during the transition (reverse motion).
            assert min_vel_demand_rpm >= -VEL_DEMAND_DROP_TOL_RPM, (
                f"Velocity demand went negative: min={min_vel_demand_rpm:.1f} RPM "
                f"during transition (tolerance={VEL_DEMAND_DROP_TOL_RPM}). "
                f"This indicates the position controller is commanding "
                f"reverse motion -- possible SDO latency or firmware issue."
            )

            # F. Final mode must still be CSP after the hold period
            assert final_mode == OP_CSP, (
                f"Mode changed during CSP hold. "
                f"0x6061 = {final_mode} (expected {OP_CSP})"
            )

            logger.info("PASS: torque continuous      (max |d|=%d <= %d permil)",
                        max_torque_delta, TORQUE_JUMP_TOL)
            logger.info("PASS: torque floor held      (min=%d >= %d permil)",
                        min_torque, TORQUE_FLOOR_MIN)
            logger.info("PASS: vel actual continuous  (drop=%.1f <= %d RPM)",
                        vel_actual_drop, VEL_DROP_TOL_RPM)
            logger.info("PASS: vel demand no reverse  (min=%.1f >= %d RPM)",
                        min_vel_demand_rpm, -VEL_DEMAND_DROP_TOL_RPM)
            logger.info("PASS: mode confirmed CSP     (0x6061=%d)", final_mode)

        finally:
            # -- Cleanup: stop ramp thread and disable drive ------------
            if csp_stop_event is not None:
                csp_stop_event.set()
                logger.info("Linear ramp thread stop requested")
            try:
                mmw.write_object(ip, sid, OD_CONTROLWORD, 0, 0x00)
                time.sleep(0.2)
                mmw.set_device_state(ip, sid, mmw.SWITCH_ON_DISABLED)
                time.sleep(0.2)
                # Restore original parameters
                mmw.write_object(ip, sid, OD_PROFILE_ACCELERATION, 0, prof_acc)
                mmw.write_object(ip, sid, OD_PROFILE_DECELERATION, 0, prof_dec)
                mmw.write_object(ip, sid, OD_MAX_MOTOR_SPEED, 0, orig_max_speed)
                logger.info("Restored original accel=%d  decel=%d  "
                            "max_motor_speed=%d",
                            prof_acc, prof_dec, orig_max_speed)
                try:
                    mmw.reset_fault(ip, sid)
                except Exception:
                    pass
            except Exception:
                logger.debug("Cleanup failed")
