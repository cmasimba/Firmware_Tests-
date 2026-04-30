#!/usr/bin/env python3
"""PP → CST Dynamic Mode Transition
=====================================

Test to ensure that when the drive is moving toward a far-away target in
Profile Position (PP) mode at cruise velocity, it can be dynamically
switched to Cyclic Synchronous Torque (CST) mode — while the motor is
still in motion — and that the same torque demand and velocity are
maintained seamlessly across the switch boundary.

Test Philosophy – Torque & Velocity Continuity
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
During PP cruise the motor moves at a constant velocity and the torque
demand settles to a steady friction/load-compensation value.  When
switching to CST the application becomes responsible for providing the
target torque.

**PP → CST switch:**
  Before the switch the CST target torque (0x6071) is pre-loaded with
  the PP cruise torque demand value read from 0x6074.  This ensures
  that on the first CST control cycle the drive sees the exact same
  torque it was already producing.

  When 0x6060 is written from PP (1) to CST (10) the firmware must
  perform a bumpless transfer: the CST controller inherits the current
  torque demand and velocity state so that no torque spike, velocity
  discontinuity or position jerk occurs.

Any instantaneous jump in torque demand or velocity at the mode-switch
boundary is a firmware artefact and constitutes a test failure.

Bumpless Transfer Rules (relevant subset):
  Rule 3: When switching to velocity control, set integrator state =
           torque demand before switch.
  Rule 1: Always initialize profilers with corresponding filtered
           actual value.

  For PP → CST specifically:
    - The target torque (0x6071) should be set to the current torque
      demand (0x6074) from PP so the current loop sees no step change.
    - The velocity should coast at whatever speed the friction/load
      torque sustains — it should NOT spike or collapse.

Sequence:
   1. Enter PP mode with a far-away target so the motor reaches cruise.
   2. Wait for velocity cruise confirmation and torque demand settling.
   3. Capture pre-switch baseline (PP cruise values).
   4. Pre-load 0x6071 (target torque) = PP cruise torque demand.
   5. Switch PP → CST (0x6060 = 10).
   6. Rapid-poll the transition window for torque / velocity.
   7. Hold in CST and verify the motor continues at similar velocity.
   8. Assert continuity at the transition.
   9. Disable the drive.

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
| 0x6077   | 0   | read         | Torque actual value                         |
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
OP_CST = 10   # Cyclic Synchronous Torque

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
OD_TORQUE_ACTUAL        = 0x6077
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

# Mode switch confirmation
MODE_CONFIRM_TIMEOUT_SEC = 2.0      # Max time to wait for 0x6061 to reflect new mode
MODE_CONFIRM_POLL_SEC    = 0.01     # 10 ms poll interval for mode confirmation

# Transition monitoring parameters
TRANSITION_POLL_SEC  = 0.02         # 20 ms polling for fine transition capture
TRANSITION_WINDOW    = 3.0          # Seconds to monitor after the switch
CST_HOLD_SEC         = 5.0          # Hold time in CST after transition monitoring

# Pass/fail thresholds
TORQUE_JUMP_TOL         = 100       # Max allowed torque demand jump at switch (permil)
TORQUE_ACTUAL_JUMP_TOL  = 100       # Max allowed torque actual jump at switch (permil)
TORQUE_FLOOR_MIN        = -1000     # Torque must not drop below this (saturation guard)
VEL_DROP_TOL_RPM        = 200       # Max acceptable velocity actual drop during transition
VEL_DEMAND_DROP_TOL_RPM = 200       # Max acceptable velocity demand drop during transition
VEL_SPIKE_TOL_RPM       = 200       # Max acceptable velocity actual spike (upward) during transition

# Instantaneous (first-sample) thresholds — stricter than window thresholds
# These verify that the VERY FIRST control cycle after the switch is identical.
INSTANT_TORQUE_TOL      = 50        # Max torque demand delta at first sample (permil)
INSTANT_TORQUE_ACT_TOL  = 50        # Max torque actual delta at first sample (permil)
INSTANT_VEL_TOL_RPM     = 100       # Max velocity demand/actual delta at first sample (RPM)

# ── Torque sign-reversal & velocity-collapse detection ────────────────
TORQUE_SIGN_REVERSAL_ALLOWED = False  # torque must NOT change sign
VEL_COLLAPSE_FRACTION = 0.3          # velocity must not drop below 30% of cruise


# ═══════════════════════════════════════════════════════════════════════════
# Helper: rapid-poll a transition window and return diagnostics
# ═══════════════════════════════════════════════════════════════════════════

def _monitor_transition(mmw, ip, sid, ref_torque, ref_torque_actual,
                        ref_vel_demand_rpm, ref_vel_actual_rpm,
                        to_rpm, vel_str, label,
                        window=TRANSITION_WINDOW, poll_sec=TRANSITION_POLL_SEC):
    """Rapid-poll torque/velocity for *window* seconds after a mode switch.

    Tracks torque demand AND torque actual, plus velocity demand/actual.
    Also captures the very first sample for instantaneous-equality checks.

    Parameters
    ----------
    ref_torque : int
        Torque demand (raw) immediately before the switch.
    ref_torque_actual : int
        Torque actual (raw, 0x6077) immediately before the switch.
    ref_vel_demand_rpm, ref_vel_actual_rpm : float
        Velocity demand/actual in RPM immediately before the switch.
    label : str
        Human-readable label for log messages (e.g. "PP→CST").

    Returns
    -------
    dict with keys:
        samples              – list of (dt, trq_demand, trq_actual,
                               vel_demand_rpm, vel_actual_rpm, pos_demand)
        first_trq_demand     – int   (torque demand at very first sample)
        first_trq_actual     – int   (torque actual at very first sample)
        first_vel_demand_rpm – float (velocity demand at first sample)
        first_vel_actual_rpm – float (velocity actual at first sample)
        max_torque_delta     – int   (max |trq_demand − ref| over window)
        max_torque_act_delta – int   (max |trq_actual − ref_actual| over window)
        min_torque           – int
        max_torque           – int
        min_torque_actual    – int
        max_torque_actual    – int
        min_vel_actual_rpm   – float
        max_vel_actual_rpm   – float
        min_vel_demand_rpm   – float
        max_vel_demand_rpm   – float
        vel_actual_drop      – float  (positive = drop below ref)
        vel_actual_spike     – float  (positive = spike above ref)
        vel_demand_drop      – float
        vel_demand_spike     – float
        torque_sign_reversed – bool  (True if torque demand crossed zero)
        torque_reversal_value – int|None (first torque sample that crossed zero)
        vel_collapsed        – bool   (True if vel dropped below VEL_COLLAPSE_FRACTION of cruise)
        vel_collapse_threshold_rpm – float (the threshold that was used)
    """
    logger.info("Monitoring %s transition for %.1fs (poll every %.0fms) …",
                 label, window, poll_sec * 1000)

    t0 = time.monotonic()

    # Determine the sign of the reference torque so we can detect reversals
    ref_torque_sign = 1 if ref_torque >= 0 else -1

    # Seed with the first immediate reading
    first_trq = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
    first_tqa = mmw.read_object(ip, sid, OD_TORQUE_ACTUAL, 0)
    first_vd  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
    first_va  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
    first_pd  = mmw.read_object(ip, sid, OD_POSITION_DEMAND, 0)

    first_vd_rpm = to_rpm(first_vd)
    first_va_rpm = to_rpm(first_va)

    min_torque          = first_trq
    max_torque          = first_trq
    max_torque_delta    = abs(first_trq - ref_torque)
    min_torque_actual   = first_tqa
    max_torque_actual   = first_tqa
    max_torque_act_delta = abs(first_tqa - ref_torque_actual)
    min_vel_actual_rpm  = first_va_rpm
    max_vel_actual_rpm  = first_va_rpm
    min_vel_demand_rpm  = first_vd_rpm
    max_vel_demand_rpm  = first_vd_rpm
    torque_sign_reversed = False
    torque_reversal_value = None

    # Check first sample for sign reversal
    if ref_torque_sign > 0 and first_trq < 0:
        torque_sign_reversed = True
        torque_reversal_value = first_trq
    elif ref_torque_sign < 0 and first_trq > 0:
        torque_sign_reversed = True
        torque_reversal_value = first_trq

    samples = [(time.monotonic() - t0, first_trq, first_tqa,
                first_vd_rpm, first_va_rpm, first_pd)]

    while (time.monotonic() - t0) < window:
        trq_raw = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
        tqa_raw = mmw.read_object(ip, sid, OD_TORQUE_ACTUAL, 0)
        vd_raw  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
        va_raw  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
        pd_raw  = mmw.read_object(ip, sid, OD_POSITION_DEMAND, 0)
        dt      = time.monotonic() - t0

        vd_rpm = to_rpm(vd_raw)
        va_rpm = to_rpm(va_raw)

        min_torque = min(min_torque, trq_raw)
        max_torque = max(max_torque, trq_raw)
        max_torque_delta = max(max_torque_delta, abs(trq_raw - ref_torque))
        min_torque_actual = min(min_torque_actual, tqa_raw)
        max_torque_actual = max(max_torque_actual, tqa_raw)
        max_torque_act_delta = max(max_torque_act_delta,
                                    abs(tqa_raw - ref_torque_actual))
        min_vel_actual_rpm = min(min_vel_actual_rpm, va_rpm)
        max_vel_actual_rpm = max(max_vel_actual_rpm, va_rpm)
        min_vel_demand_rpm = min(min_vel_demand_rpm, vd_rpm)
        max_vel_demand_rpm = max(max_vel_demand_rpm, vd_rpm)

        # Detect torque sign reversal (positive→negative or vice versa)
        if not torque_sign_reversed:
            if ref_torque_sign > 0 and trq_raw < 0:
                torque_sign_reversed = True
                torque_reversal_value = trq_raw
            elif ref_torque_sign < 0 and trq_raw > 0:
                torque_sign_reversed = True
                torque_reversal_value = trq_raw

        samples.append((dt, trq_raw, tqa_raw, vd_rpm, va_rpm, pd_raw))
        logger.debug("  t+%.3fs: trq_demand=%d  trq_actual=%d  "
                      "vel_demand=%.1f  vel_actual=%.1f RPM  pos_demand=%d",
                      dt, trq_raw, tqa_raw, vd_rpm, va_rpm, pd_raw)
        time.sleep(poll_sec)

    vel_actual_drop  = ref_vel_actual_rpm - min_vel_actual_rpm
    vel_actual_spike = max_vel_actual_rpm - ref_vel_actual_rpm
    vel_demand_drop  = ref_vel_demand_rpm - min_vel_demand_rpm
    vel_demand_spike = max_vel_demand_rpm - ref_vel_demand_rpm

    # Velocity collapse: did velocity drop below VEL_COLLAPSE_FRACTION
    # of the reference?  (e.g. from 1500 RPM down to <450 RPM)
    collapse_threshold_rpm = abs(ref_vel_actual_rpm) * VEL_COLLAPSE_FRACTION
    vel_collapsed = (min_vel_actual_rpm < collapse_threshold_rpm
                     ) if ref_vel_actual_rpm > 0 else False

    return {
        'samples':              samples,
        'first_trq_demand':     first_trq,
        'first_trq_actual':     first_tqa,
        'first_vel_demand_rpm': first_vd_rpm,
        'first_vel_actual_rpm': first_va_rpm,
        'max_torque_delta':     max_torque_delta,
        'max_torque_act_delta': max_torque_act_delta,
        'min_torque':           min_torque,
        'max_torque':           max_torque,
        'min_torque_actual':    min_torque_actual,
        'max_torque_actual':    max_torque_actual,
        'min_vel_actual_rpm':   min_vel_actual_rpm,
        'max_vel_actual_rpm':   max_vel_actual_rpm,
        'min_vel_demand_rpm':   min_vel_demand_rpm,
        'max_vel_demand_rpm':   max_vel_demand_rpm,
        'vel_actual_drop':      vel_actual_drop,
        'vel_actual_spike':     vel_actual_spike,
        'vel_demand_drop':      vel_demand_drop,
        'vel_demand_spike':     vel_demand_spike,
        'torque_sign_reversed': torque_sign_reversed,
        'torque_reversal_value': torque_reversal_value,
        'vel_collapsed':        vel_collapsed,
        'vel_collapse_threshold_rpm': collapse_threshold_rpm,
    }


def _log_transition_diagnostics(label, ref_torque, ref_torque_actual,
                                ref_vel_demand_rpm, ref_vel_actual_rpm,
                                result, extra_info=""):
    """Pretty-print transition diagnostics to the logger."""
    samples          = result['samples']
    min_torque       = result['min_torque']
    max_torque       = result['max_torque']
    max_td           = result['max_torque_delta']
    min_tqa          = result['min_torque_actual']
    max_tqa          = result['max_torque_actual']
    max_tqa_d        = result['max_torque_act_delta']
    min_vd_rpm       = result['min_vel_demand_rpm']
    max_vd_rpm       = result['max_vel_demand_rpm']
    min_va_rpm       = result['min_vel_actual_rpm']
    max_va_rpm       = result['max_vel_actual_rpm']
    vel_actual_drop  = result['vel_actual_drop']
    vel_actual_spike = result['vel_actual_spike']
    vel_demand_drop  = result['vel_demand_drop']
    vel_demand_spike = result['vel_demand_spike']
    torque_drop      = ref_torque - min_torque
    torque_spike     = max_torque - ref_torque

    logger.info("═" * 70)
    logger.info("%s TRANSITION DIAGNOSTICS (%d samples over %.1fs):",
                 label, len(samples),
                 samples[-1][0] if samples else 0.0)
    logger.info("─" * 70)
    logger.info("  BEFORE switch (PP cruise steady-state):")
    logger.info("    torque demand  (0x6074) : %d permil", ref_torque)
    logger.info("    torque actual  (0x6077) : %d permil", ref_torque_actual)
    logger.info("    vel demand     (0x606B) : %.1f RPM", ref_vel_demand_rpm)
    logger.info("    vel actual     (0x606C) : %.1f RPM", ref_vel_actual_rpm)
    if extra_info:
        logger.info("    %s", extra_info)
    logger.info("─" * 70)
    logger.info("  FIRST SAMPLE (instant after switch):")
    logger.info("    torque demand  : %d permil  (Δ = %d from PP)",
                 result['first_trq_demand'],
                 result['first_trq_demand'] - ref_torque)
    logger.info("    torque actual  : %d permil  (Δ = %d from PP)",
                 result['first_trq_actual'],
                 result['first_trq_actual'] - ref_torque_actual)
    logger.info("    vel demand     : %.1f RPM   (Δ = %.1f from PP)",
                 result['first_vel_demand_rpm'],
                 result['first_vel_demand_rpm'] - ref_vel_demand_rpm)
    logger.info("    vel actual     : %.1f RPM   (Δ = %.1f from PP)",
                 result['first_vel_actual_rpm'],
                 result['first_vel_actual_rpm'] - ref_vel_actual_rpm)
    logger.info("─" * 70)
    logger.info("  DURING TRANSITION (min/max over full window):")
    logger.info("    Torque demand  : min=%d  max=%d  (drop=%d, spike=%d)",
                 min_torque, max_torque, torque_drop, torque_spike)
    logger.info("    Max |Δtorque demand|    : %d permil", max_td)
    logger.info("    Torque actual  : min=%d  max=%d  (max |Δ|=%d)",
                 min_tqa, max_tqa, max_tqa_d)
    logger.info("    Vel demand     : min=%.1f  max=%.1f RPM  "
                 "(drop=%.1f, spike=%.1f)",
                 min_vd_rpm, max_vd_rpm, vel_demand_drop, vel_demand_spike)
    logger.info("    Vel actual     : min=%.1f  max=%.1f RPM  "
                 "(drop=%.1f, spike=%.1f)",
                 min_va_rpm, max_va_rpm, vel_actual_drop, vel_actual_spike)

    # ── Root-cause diagnosis ─────────────────────────────────────────
    torque_sign_reversed = result['torque_sign_reversed']
    vel_collapsed        = result['vel_collapsed']
    collapse_thr_rpm     = result['vel_collapse_threshold_rpm']

    if torque_sign_reversed or vel_collapsed:
        logger.error("")
        logger.error("  ╔══════════════════════════════════════════════════════════╗")
        logger.error("  ║       ROOT-CAUSE DIAGNOSIS: BUMPLESS TRANSFER FAILURE   ║")
        logger.error("  ╠══════════════════════════════════════════════════════════╣")
        if torque_sign_reversed:
            logger.error("  ║  TORQUE SIGN REVERSAL DETECTED                         ║")
            logger.error("  ║  Pre-switch torque was %+d permil (motor driving fwd).  ",
                          ref_torque)
            logger.error("  ║  After switch torque crossed zero to %+d permil         ",
                          result['torque_reversal_value'])
            logger.error("  ║  (motor BRAKING).  This means the CST controller       ║")
            logger.error("  ║  received a target torque that differs from the PP     ║")
            logger.error("  ║  cruise torque, or the bumpless transfer failed.       ║")
            logger.error("  ║                                                         ║")
        if vel_collapsed:
            logger.error("  ║  VELOCITY COLLAPSE DETECTED                             ║")
            logger.error("  ║  Velocity dropped from %.1f RPM to %.1f RPM             ",
                          ref_vel_actual_rpm, min_va_rpm)
            logger.error("  ║  (below %.0f%% of cruise = %.1f RPM threshold).          ",
                          VEL_COLLAPSE_FRACTION * 100, collapse_thr_rpm)
            logger.error("  ║                                                         ║")
        logger.error("  ║  LIKELY CAUSE:                                          ║")
        logger.error("  ║  The CST controller did not correctly inherit the PP    ║")
        logger.error("  ║  torque demand.  Either the target torque (0x6071) was  ║")
        logger.error("  ║  not correctly applied, or the firmware reset internal  ║")
        logger.error("  ║  state during the transition.                           ║")
        logger.error("  ║                                                         ║")
        logger.error("  ║  FIX (firmware):                                        ║")
        logger.error("  ║  On PP→CST dynamic switch the firmware MUST carry over  ║")
        logger.error("  ║  the current torque demand to the CST torque output     ║")
        logger.error("  ║  without any discontinuity.  The target torque (0x6071) ║")
        logger.error("  ║  was pre-loaded with the PP cruise torque value.        ║")
        logger.error("  ╚══════════════════════════════════════════════════════════╝")
        logger.error("")

    if max_td > TORQUE_JUMP_TOL:
        logger.error("")
        logger.error("  ╔═══════════════════════════════════════════════╗")
        logger.error("  ║  TORQUE DEMAND DISCONTINUITY AT %s   ║", label.center(9))
        logger.error("  ╠═══════════════════════════════════════════════╣")
        logger.error("  ║  Torque demand jumped by %d permil.", max_td)
        logger.error("  ║  Pre-switch torque was %d permil.", ref_torque)
        logger.error("  ║                                               ║")
        logger.error("  ║  A bumpless transfer must preserve the        ║")
        logger.error("  ║  torque output so that the motor continues    ║")
        logger.error("  ║  at the same speed without discontinuity.     ║")
        logger.error("  ╚═══════════════════════════════════════════════╝")
        logger.error("")

    if max_tqa_d > TORQUE_ACTUAL_JUMP_TOL:
        logger.error("")
        logger.error("  ╔═══════════════════════════════════════════════╗")
        logger.error("  ║  TORQUE ACTUAL DISCONTINUITY AT %s    ║", label.center(9))
        logger.error("  ╠═══════════════════════════════════════════════╣")
        logger.error("  ║  Torque actual jumped by %d permil.", max_tqa_d)
        logger.error("  ║  Pre-switch torque actual was %d permil.",
                      ref_torque_actual)
        logger.error("  ╚═══════════════════════════════════════════════╝")
        logger.error("")

    if vel_actual_drop > VEL_DROP_TOL_RPM:
        logger.error("")
        logger.error("  ╔═══════════════════════════════════════════════╗")
        logger.error("  ║  VELOCITY ACTUAL DROP (%s)              ║", label.center(7))
        logger.error("  ╠═══════════════════════════════════════════════╣")
        logger.error("  ║  Vel actual dropped from %.1f to %.1f RPM.",
                      ref_vel_actual_rpm, min_va_rpm)
        logger.error("  ╚═══════════════════════════════════════════════╝")
        logger.error("")
    logger.info("═" * 70)

    # Log first 30 samples at INFO — includes torque actual
    n_show = min(30, len(samples))
    logger.info("First %d %s transition samples:", n_show, label)
    logger.info("  %4s  %8s  %8s  %8s  %12s  %12s  %12s",
                 "#", "time(s)", "trq_dem", "trq_act",
                 "demand(RPM)", "actual(RPM)", "pos_demand")
    for i in range(n_show):
        dt, trq, tqa, vd, va, pd = samples[i]
        logger.info("  [%2d]  %7.3f  %7d  %7d  %11.1f  %11.1f  %11d",
                     i, dt, trq, tqa, vd, va, pd)


# ═══════════════════════════════════════════════════════════════════════════
# Test Class
# ═══════════════════════════════════════════════════════════════════════════

class TestPPtoCST:
    """Dynamic PP → CST transition: the drive starts in PP mode cruising
    toward a far-away target.  While cruising at constant velocity and
    torque, the mode is switched to CST with the target torque pre-loaded
    to the PP cruise torque demand.  The torque and velocity must remain
    continuous across the switch boundary."""

    def test_pp_to_cst_transition(self, mmw, device):
        """
        1. Enter PP mode with a far-away target so the motor reaches cruise.
        2. Wait for velocity cruise confirmation and torque demand settling.
        3. Capture pre-switch baseline (PP cruise values).
        4. Pre-load 0x6071 (target torque) = PP cruise torque demand.
        5. Switch PP → CST (0x6060 = 10).
        6. Rapid-poll the transition window — verify continuity.
        7. Hold in CST and confirm the motor continues at similar velocity.
        8. Assert continuity.
        9. Disable the drive.
        """
        ip   = device['ip']
        sid  = device['id']
        name = device['name']
        pos  = device['position']
        logger.info("PP→CST test on %s pos %s", name, pos)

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
            cruise_vel_raw = wait_for_cruise("PP-cruise")
            settled_torque = wait_for_torque_settle("PP-cruise")

            # ===========================================================
            #  PHASE 2 — PP → CST switch
            # ===========================================================
            logger.info("=" * 60)
            logger.info("PHASE 2: PP → CST switch")
            logger.info("=" * 60)

            # Read baseline BEFORE the switch — all key quantities
            pp_before_vel_demand  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            pp_before_vel_actual  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            pp_before_torque      = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            pp_before_torque_act  = mmw.read_object(ip, sid, OD_TORQUE_ACTUAL, 0)
            pp_before_pos_actual  = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)

            logger.info("BEFORE PP→CST switch:")
            logger.info("  0x606B vel demand      = %s", vel_str(pp_before_vel_demand))
            logger.info("  0x606C vel actual      = %s", vel_str(pp_before_vel_actual))
            logger.info("  0x6074 torque demand   = %d permil", pp_before_torque)
            logger.info("  0x6077 torque actual   = %d permil", pp_before_torque_act)
            logger.info("  0x6064 position actual = %d", pp_before_pos_actual)
            logger.info("  Distance to target     = %d ticks",
                         FAR_TARGET - pp_before_pos_actual)

            # ── Pre-load CST target torque ────────────────────────────
            # The target torque for CST is set to the PP cruise torque
            # demand.  This is the torque that the velocity controller
            # was producing during PP cruise to maintain the motor at
            # TEST_RPM against friction and load.
            #
            # In CST mode, the firmware directly uses 0x6071 as the
            # torque command to the current loop.  By setting it to
            # the PP cruise torque demand, we ensure the current loop
            # sees no step change at the mode boundary.
            #
            # The velocity will coast freely under this torque — it
            # should remain approximately constant if the torque equals
            # the friction torque.  A small velocity drift is acceptable
            # because CST has no velocity control loop.  But there must
            # be NO instantaneous discontinuity at the switch instant.
            cst_target_torque = pp_before_torque

            mmw.write_object(ip, sid, OD_TARGET_TORQUE, 0, cst_target_torque)

            logger.info("PRE-SWITCH writes:")
            logger.info("  [1] 0x6071 target torque = %d permil "
                         "(= PP cruise torque demand)",
                         cst_target_torque)
            logger.info("")
            logger.info("  CST will directly apply this torque to the current")
            logger.info("  loop.  Since it equals the PP cruise friction/load")
            logger.info("  compensation torque, the motor should continue at")
            logger.info("  approximately the same velocity with no transient.")

            # Switch PP → CST
            logger.info("Switching 0x6060: PP(%d) → CST(%d)  "
                         "[drive stays enabled, target torque pre-loaded]",
                         OP_PP, OP_CST)
            mmw.write_object(ip, sid, OD_MODES_OF_OPERATION, 0, OP_CST)

            # ── Wait for firmware to confirm the mode switch ──────────
            t_confirm_start = time.monotonic()
            mode_confirmed = False
            while (time.monotonic() - t_confirm_start) < MODE_CONFIRM_TIMEOUT_SEC:
                current_mode = mmw.read_object(ip, sid, OD_MODES_OF_OP_DISPLAY, 0)
                if current_mode == OP_CST:
                    mode_confirmed = True
                    break
                time.sleep(MODE_CONFIRM_POLL_SEC)

            confirm_elapsed = time.monotonic() - t_confirm_start
            if mode_confirmed:
                logger.info("Mode confirmed CST (0x6061=%d) after %.3fs",
                             OP_CST, confirm_elapsed)
            else:
                logger.warning("Mode NOT confirmed as CST within %.1fs! "
                                "0x6061=%d  (proceeding anyway)",
                                MODE_CONFIRM_TIMEOUT_SEC, current_mode)

            # Redundancy: re-write target torque immediately after switch
            mmw.write_object(ip, sid, OD_TARGET_TORQUE, 0, cst_target_torque)

            # Read immediate post-switch values
            pp_cst_after_mode = mmw.read_object(ip, sid, OD_MODES_OF_OP_DISPLAY, 0)
            pp_cst_after_trq  = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            pp_cst_after_tqa  = mmw.read_object(ip, sid, OD_TORQUE_ACTUAL, 0)
            pp_cst_after_vd   = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            pp_cst_after_va   = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)

            logger.info("IMMEDIATELY AFTER PP→CST switch:")
            logger.info("  0x6061 mode display    = %d", pp_cst_after_mode)
            logger.info("  0x6074 torque demand   = %d permil", pp_cst_after_trq)
            logger.info("  0x6077 torque actual   = %d permil", pp_cst_after_tqa)
            logger.info("  0x606B vel demand      = %s", vel_str(pp_cst_after_vd))
            logger.info("  0x606C vel actual      = %s", vel_str(pp_cst_after_va))

            d_trq  = pp_cst_after_trq - pp_before_torque
            d_tqa  = pp_cst_after_tqa - pp_before_torque_act
            d_vd   = pp_cst_after_vd - pp_before_vel_demand
            d_va   = pp_cst_after_va - pp_before_vel_actual
            logger.info("DELTA (after − before):")
            logger.info("  torque dem  : %d → %d  (Δ %d permil)",
                         pp_before_torque, pp_cst_after_trq, d_trq)
            logger.info("  torque act  : %d → %d  (Δ %d permil)",
                         pp_before_torque_act, pp_cst_after_tqa, d_tqa)
            logger.info("  vel demand  : %s → %s  (Δ %.1f RPM)",
                         vel_str(pp_before_vel_demand),
                         vel_str(pp_cst_after_vd), to_rpm(d_vd))
            logger.info("  vel actual  : %s → %s  (Δ %.1f RPM)",
                         vel_str(pp_before_vel_actual),
                         vel_str(pp_cst_after_va), to_rpm(d_va))

            # Rapid-poll the PP→CST transition window
            pp_cst_result = _monitor_transition(
                mmw, ip, sid,
                ref_torque=pp_before_torque,
                ref_torque_actual=pp_before_torque_act,
                ref_vel_demand_rpm=to_rpm(pp_before_vel_demand),
                ref_vel_actual_rpm=to_rpm(pp_before_vel_actual),
                to_rpm=to_rpm, vel_str=vel_str,
                label="PP→CST")

            _log_transition_diagnostics(
                "PP→CST", pp_before_torque, pp_before_torque_act,
                to_rpm(pp_before_vel_demand),
                to_rpm(pp_before_vel_actual),
                pp_cst_result,
                extra_info=(f"CST target torque (0x6071) : {cst_target_torque} permil"))

            # ===========================================================
            #  PHASE 3 — Hold in CST, verify motor continues
            # ===========================================================
            logger.info("=" * 60)
            logger.info("PHASE 3: Hold in CST for %.1fs, verify motor continues",
                         CST_HOLD_SEC)
            logger.info("=" * 60)

            # Keep writing target torque during CST hold (application
            # responsibility in CST — maintain the torque command).
            t_hold_start = time.monotonic()
            cst_hold_samples = []
            while (time.monotonic() - t_hold_start) < CST_HOLD_SEC:
                mmw.write_object(ip, sid, OD_TARGET_TORQUE, 0, cst_target_torque)
                trq_raw = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
                tqa_raw = mmw.read_object(ip, sid, OD_TORQUE_ACTUAL, 0)
                vd_raw  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
                va_raw  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
                pa_raw  = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)
                dt = time.monotonic() - t_hold_start
                cst_hold_samples.append((dt, trq_raw, tqa_raw,
                                         to_rpm(vd_raw), to_rpm(va_raw), pa_raw))
                time.sleep(0.1)

            cst_end_pos = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)
            cst_end_trq = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            cst_end_tqa = mmw.read_object(ip, sid, OD_TORQUE_ACTUAL, 0)
            cst_end_vd  = mmw.read_object(ip, sid, OD_VEL_DEMAND, 0)
            cst_end_va  = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)

            logger.info("CST hold complete:")
            logger.info("  0x6064 position actual = %d", cst_end_pos)
            logger.info("  0x6074 torque demand   = %d permil", cst_end_trq)
            logger.info("  0x6077 torque actual   = %d permil", cst_end_tqa)
            logger.info("  0x606B vel demand      = %s", vel_str(cst_end_vd))
            logger.info("  0x606C vel actual      = %s", vel_str(cst_end_va))

            # Verify the motor is still moving (position advanced)
            assert cst_end_pos > pp_before_pos_actual, (
                f"Motor stopped after PP→CST switch! "
                f"pos_actual={cst_end_pos} not greater than "
                f"PP pos at switch={pp_before_pos_actual}."
            )
            logger.info("✓ Motor still moving "
                         "(pos=%d > switch_pos=%d, advanced=%d ticks)",
                         cst_end_pos, pp_before_pos_actual,
                         cst_end_pos - pp_before_pos_actual)

            # Log CST hold samples (first/last few)
            n_cst = len(cst_hold_samples)
            n_show = min(10, n_cst)
            logger.info("CST hold: %d samples, showing first %d:", n_cst, n_show)
            logger.info("  %4s  %8s  %8s  %8s  %12s  %12s  %12s",
                         "#", "time(s)", "trq_dem", "trq_act",
                         "demand(RPM)", "actual(RPM)", "pos_actual")
            for i in range(n_show):
                dt, trq, tqa, vd, va, pa = cst_hold_samples[i]
                logger.info("  [%2d]  %7.3f  %7d  %7d  %11.1f  %11.1f  %11d",
                             i, dt, trq, tqa, vd, va, pa)

            # ===========================================================
            #  PHASE 4 — Final state read
            # ===========================================================
            logger.info("=" * 60)
            logger.info("PHASE 4: Final state")
            logger.info("=" * 60)

            final_mode       = mmw.read_object(ip, sid, OD_MODES_OF_OP_DISPLAY, 0)
            final_torque     = mmw.read_object(ip, sid, OD_TORQUE_DEMAND, 0)
            final_vel_actual = mmw.read_object(ip, sid, OD_VEL_ACTUAL, 0)
            final_pos_actual = mmw.read_object(ip, sid, OD_POSITION_ACTUAL, 0)

            logger.info("Final state after CST hold:")
            logger.info("  0x6061 mode display    = %d", final_mode)
            logger.info("  0x6074 torque demand   = %d permil", final_torque)
            logger.info("  0x606C vel actual      = %s", vel_str(final_vel_actual))
            logger.info("  0x6064 position actual = %d", final_pos_actual)

            # ===========================================================
            #  ASSERTIONS
            # ===========================================================
            logger.info("=" * 60)
            logger.info("ASSERTIONS")
            logger.info("=" * 60)

            # ── A. Instantaneous first-sample equality ────────────────
            #    The very first reading after the switch must be
            #    virtually identical to the PP baseline.  This proves
            #    the CST controller picked up instantly — no reset.

            inst_trq_d = abs(pp_cst_result['first_trq_demand'] - pp_before_torque)
            inst_tqa_d = abs(pp_cst_result['first_trq_actual'] - pp_before_torque_act)
            inst_vd_d  = abs(pp_cst_result['first_vel_demand_rpm']
                            - to_rpm(pp_before_vel_demand))
            inst_va_d  = abs(pp_cst_result['first_vel_actual_rpm']
                            - to_rpm(pp_before_vel_actual))

            logger.info("INSTANT (first sample) deltas:")
            logger.info("  torque demand  Δ = %d permil  (tol %d)",
                         inst_trq_d, INSTANT_TORQUE_TOL)
            logger.info("  torque actual  Δ = %d permil  (tol %d)",
                         inst_tqa_d, INSTANT_TORQUE_ACT_TOL)
            logger.info("  vel demand     Δ = %.1f RPM   (tol %d)",
                         inst_vd_d, INSTANT_VEL_TOL_RPM)
            logger.info("  vel actual     Δ = %.1f RPM   (tol %d)",
                         inst_va_d, INSTANT_VEL_TOL_RPM)

            assert inst_trq_d <= INSTANT_TORQUE_TOL, (
                f"[PP→CST] INSTANT torque demand changed! "
                f"PP={pp_before_torque}, first CST sample="
                f"{pp_cst_result['first_trq_demand']} "
                f"(Δ={inst_trq_d}, tolerance={INSTANT_TORQUE_TOL})."
            )

            assert inst_tqa_d <= INSTANT_TORQUE_ACT_TOL, (
                f"[PP→CST] INSTANT torque actual changed! "
                f"PP={pp_before_torque_act}, first CST sample="
                f"{pp_cst_result['first_trq_actual']} "
                f"(Δ={inst_tqa_d}, tolerance={INSTANT_TORQUE_ACT_TOL})."
            )

            assert inst_va_d <= INSTANT_VEL_TOL_RPM, (
                f"[PP→CST] INSTANT velocity actual changed! "
                f"PP={to_rpm(pp_before_vel_actual):.1f}, first CST sample="
                f"{pp_cst_result['first_vel_actual_rpm']:.1f} RPM "
                f"(Δ={inst_va_d:.1f}, tolerance={INSTANT_VEL_TOL_RPM})."
            )

            logger.info("PASS [PP→CST]: INSTANT torque demand identical  "
                         "(Δ=%d ≤ %d permil)", inst_trq_d, INSTANT_TORQUE_TOL)
            logger.info("PASS [PP→CST]: INSTANT torque actual identical  "
                         "(Δ=%d ≤ %d permil)", inst_tqa_d, INSTANT_TORQUE_ACT_TOL)
            logger.info("PASS [PP→CST]: INSTANT vel actual identical     "
                         "(Δ=%.1f ≤ %d RPM)", inst_va_d, INSTANT_VEL_TOL_RPM)

            # ── B. Mode switch confirmation ───────────────────────────
            assert pp_cst_after_mode == OP_CST, (
                f"[PP→CST] Mode did not switch to CST. "
                f"0x6061 = {pp_cst_after_mode} (expected {OP_CST})"
            )

            # ── C. Torque demand continuous over full transition window ─
            assert pp_cst_result['max_torque_delta'] <= TORQUE_JUMP_TOL, (
                f"[PP→CST] TORQUE DEMAND DISCONTINUITY: jumped by "
                f"{pp_cst_result['max_torque_delta']} permil "
                f"(tolerance={TORQUE_JUMP_TOL}). "
                f"PP cruise torque was {pp_before_torque}. "
                f"Min={pp_cst_result['min_torque']}, "
                f"Max={pp_cst_result['max_torque']}."
            )

            # ── D. Torque actual continuous over full transition window ─
            assert pp_cst_result['max_torque_act_delta'] <= TORQUE_ACTUAL_JUMP_TOL, (
                f"[PP→CST] TORQUE ACTUAL DISCONTINUITY: jumped by "
                f"{pp_cst_result['max_torque_act_delta']} permil "
                f"(tolerance={TORQUE_ACTUAL_JUMP_TOL}). "
                f"PP torque actual was {pp_before_torque_act}. "
                f"Min={pp_cst_result['min_torque_actual']}, "
                f"Max={pp_cst_result['max_torque_actual']}."
            )

            # ── E. Torque floor (saturation guard) ────────────────────
            assert pp_cst_result['min_torque'] >= TORQUE_FLOOR_MIN, (
                f"[PP→CST] TORQUE SATURATION: torque demand dropped to "
                f"{pp_cst_result['min_torque']} permil "
                f"(floor={TORQUE_FLOOR_MIN}). "
                f"This indicates a firmware clamping or reset bug."
            )

            # ── F. Velocity actual — no excessive drop or spike ───────
            #    Note: In CST mode the velocity is NOT actively
            #    controlled (no velocity loop), so the motor's velocity
            #    will naturally drift over time as load conditions change.
            #    We only check that there is no INSTANTANEOUS
            #    discontinuity at the switch boundary.  The transition
            #    window captures the first few seconds; a gradual drift
            #    within tolerance is acceptable.
            assert pp_cst_result['vel_actual_drop'] <= VEL_DROP_TOL_RPM, (
                f"[PP→CST] Velocity actual DROPPED by "
                f"{pp_cst_result['vel_actual_drop']:.1f} RPM "
                f"(tolerance={VEL_DROP_TOL_RPM}). "
                f"PP cruise was {to_rpm(pp_before_vel_actual):.1f} RPM."
            )
            assert pp_cst_result['vel_actual_spike'] <= VEL_SPIKE_TOL_RPM, (
                f"[PP→CST] Velocity actual SPIKED UP by "
                f"{pp_cst_result['vel_actual_spike']:.1f} RPM "
                f"(tolerance={VEL_SPIKE_TOL_RPM}). "
                f"PP cruise was {to_rpm(pp_before_vel_actual):.1f} RPM."
            )

            logger.info("PASS [PP→CST]: torque demand continuous  "
                         "(max |Δ|=%d ≤ %d permil)",
                         pp_cst_result['max_torque_delta'], TORQUE_JUMP_TOL)
            logger.info("PASS [PP→CST]: torque actual continuous  "
                         "(max |Δ|=%d ≤ %d permil)",
                         pp_cst_result['max_torque_act_delta'],
                         TORQUE_ACTUAL_JUMP_TOL)
            logger.info("PASS [PP→CST]: torque floor held         "
                         "(min=%d ≥ %d permil)",
                         pp_cst_result['min_torque'], TORQUE_FLOOR_MIN)
            logger.info("PASS [PP→CST]: vel actual continuous     "
                         "(drop=%.1f ≤ %d, spike=%.1f ≤ %d RPM)",
                         pp_cst_result['vel_actual_drop'], VEL_DROP_TOL_RPM,
                         pp_cst_result['vel_actual_spike'], VEL_SPIKE_TOL_RPM)

            # ── G. Torque must NOT reverse sign ───────────────────────
            if not TORQUE_SIGN_REVERSAL_ALLOWED:
                assert not pp_cst_result['torque_sign_reversed'], (
                    f"[PP→CST] TORQUE SIGN REVERSAL: torque was "
                    f"{pp_before_torque} permil during PP cruise "
                    f"and crossed zero to {pp_cst_result['torque_reversal_value']} "
                    f"permil after switching to CST.  The motor is now "
                    f"braking.  ROOT CAUSE: CST controller did not inherit "
                    f"the PP torque demand.  FIX: Bumpless transfer — "
                    f"CST must start with torque = PP cruise torque demand."
                )
                logger.info("PASS [PP→CST]: torque sign preserved   "
                             "(no reversal across zero)")

            # ── H. Velocity must NOT collapse ─────────────────────────
            assert not pp_cst_result['vel_collapsed'], (
                f"[PP→CST] VELOCITY COLLAPSE: velocity dropped from "
                f"{to_rpm(pp_before_vel_actual):.1f} RPM to "
                f"{pp_cst_result['min_vel_actual_rpm']:.1f} RPM "
                f"(below {VEL_COLLAPSE_FRACTION*100:.0f}% of cruise = "
                f"{pp_cst_result['vel_collapse_threshold_rpm']:.1f} RPM).  "
                f"The CST controller did not inherit the PP torque. "
                f"FIX: Bumpless transfer — CST must receive the same "
                f"torque that PP was producing."
            )
            logger.info("PASS [PP→CST]: no velocity collapse     "
                         "(min=%.1f RPM > %.0f%% of cruise)",
                         pp_cst_result['min_vel_actual_rpm'],
                         VEL_COLLAPSE_FRACTION * 100)

            # ── I. Final state assertions ─────────────────────────────

            assert final_mode == OP_CST, (
                f"Final mode is not CST. "
                f"0x6061 = {final_mode} (expected {OP_CST})"
            )

            final_vel_rpm = to_rpm(final_vel_actual)
            assert final_vel_rpm > 0, (
                f"Motor is not moving after PP→CST switch. "
                f"vel_actual = {final_vel_rpm:.1f} RPM."
            )

            logger.info("PASS: final mode is CST      (0x6061=%d)", final_mode)
            logger.info("PASS: motor still moving     (vel=%.1f RPM)",
                         final_vel_rpm)
            logger.info("")
            logger.info("═" * 70)
            logger.info("  ALL ASSERTIONS PASSED — PP → CST transition OK")
            logger.info("  CST continues with SAME torque demand, torque actual,")
            logger.info("  and velocity as PP cruise — NO discontinuity at the")
            logger.info("  switch boundary.")
            logger.info("═" * 70)

        finally:
            # ── Cleanup: disable drive safely ─────────────────────────
            try:
                # Set target torque to 0 before disabling to prevent
                # any torque command lingering
                mmw.write_object(ip, sid, OD_TARGET_TORQUE, 0, 0)
                time.sleep(0.1)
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
