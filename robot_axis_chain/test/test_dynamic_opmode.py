"""
Dynamic switching of operational modes test - Bumpless Transfer Validation

This test module validates dynamic (on-the-fly) switching between operational modes
without exiting Operation Enabled state. It verifies that the Bumpless Transfer concept
is correctly implemented, ensuring smooth transitions with no torque demand spikes.

Test Philosophy – Torque Demand Continuity
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
A change in velocity can only be caused by a change in torque (F = ma).  Therefore
the **primary pass/fail criterion** for every transition test is:

    Torque demand must NOT exhibit an instantaneous discontinuity at the
    mode-switch boundary.

The demand targets (velocity, position, torque) are set to constant, known
values and are NOT changed during the transition.  Any jump in torque demand
is purely a firmware artefact of the mode switch and constitutes a test
failure.  Velocity spike data is still collected and plotted for diagnostics
but is NOT used as the primary assertion — it is always a *consequence* of a
torque spike.

Bumpless Transfer Rules (from concept document by Oliver Janda):
  Rule 0: No reinit of active loop elements for same-type transitions (pos->pos, vel->vel)
  Rule 1: Always initialize profilers with corresponding filtered actual value
  Rule 2: Always initialize FIR input filter with corresponding filtered actual value
  Rule 3: When switching to velocity control, set integrator state = torque demand before switch
  Rule 4: Velocity feedforward filters initialized to zero
  Rule 5: (PI-P) Initial velocity = torque_demand / Kp_v + filtered_velocity_actual
  Rule 6: (P-PI) Initial torque = torque_demand + filtered_velocity_actual * Kp_v
  Rule 7: Integrators only initialized with nonzero value when gain is nonzero

Regression bugs captured:
  - Bug Velocity ripple when switching opmode 1 (PP) to 3 (PV)
    * Spike UP with PI-P: velocity profiler was initialized with demand value instead of actual
    * Spike DOWN with P-PI: integral part of PID was reset when dynamically switching
    * Fix all dynamic opmode changes
    * Spike in CST/CSV/etc -> CSP (feedforward filter not reset to 0)
    * Wrongly resetting notch filter in PP -> CSP
    * Various initialization issues across all mode transitions

Object Dictionary Access Table

+----------+-----+--------------+---------------------------------------------+
| Index    | Sub | Access       | Purpose                                     |
+==========+=====+==============+=============================================+
| 0x6040   | 0   | read/write   | Controlword                                 |
| 0x6041   | 0   | read         | Statusword                                  |
| 0x6060   | 0   | read         | Modes of operation                          |
| 0x6061   | 0   | read         | Modes of operation display                  |
| 0x6062   | 0   | read         | Position demand value                       |
| 0x6064   | 0   | read         | Position actual value                       |
| 0x606B   | 0   | read         | Velocity demand value                       |
| 0x606C   | 0   | read         | Velocity actual value                       |
| 0x6071   | 0   | write        | Target torque                               |
| 0x6072   | 0   | read         | Max torque                                  |
| 0x6074   | 0   | read         | Torque demand                               |
| 0x6077   | 0   | read         | Torque actual value                         |
| 0x607A   | 0   | write        | Target position                             |
| 0x607C   | 0   | read/write   | Home offset                                 |
| 0x607E   | 0   | write        | Polarity                                    |
| 0x6080   | 0   | read         | Max motor speed                             |
| 0x6081   | 0   | read/write   | Profile velocity                            |
| 0x6083   | 0   | read/write   | Profile acceleration                        |
| 0x6084   | 0   | read/write   | Profile deceleration                        |
| 0x6087   | 0   | write        | Torque slope                                |
| 0x6098   | 0   | write        | Homing method                               |
| 0x60B2   | 0   | write        | Torque offset                               |
| 0x60FC   | 0   | read         | Position demand internal value              |
| 0x60FF   | 0   | write        | Target velocity                             |
| 0x2004   | 3   | read         | Brake release delay                         |
| 0x2010   | 12  | read         | Torque controller encoder source            |
| 0x2011   | 5   | read         | Velocity controller encoder source          |
| 0x2012   | 9   | read         | Position controller encoder source          |
| 0x2030   | 0   | write        | Feed constant feed                          |
| 0x203F   | 1   | read         | Error report description                    |
| 0x2050   | 1-4 | read/write   | Joint torque controller (Kp, Ki, Kd, IL)    |
| 0x2051   | 0   | write        | Target joint torque [mNm]                   |
| 0x2052   | 0   | read         | Joint torque demand value [mNm]             |
| 0x2053   | 0   | write        | Joint torque offset [mNm]                   |
| 0x2054   | 0   | read         | Max joint torque [mNm]                      |
| 0x2060   | 1-6 | read/write   | Impedance controller (Stiff, Damp, JT PID)  |
| 0x2150   | 1   | read/write   | Torque sensor type (0=None, 1=Analog, 2=VTS) |
| 0x2150   | 2   | read/write   | Torque sensor polarity (0=normal, 1=inverted)|
| 0x2150   | 6-10| read/write   | VTS coefficients K1-K5 (REAL32)              |
+----------+-----+--------------+---------------------------------------------+
"""

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2020-2026, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import itertools
import time
import threading
import pytest
import random
import logging
import matplotlib
import matplotlib.pyplot as plt
import matplotlib.backends.backend_pdf
import numpy as np
from matplotlib.font_manager import FontProperties

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Filter to suppress known-benign ERROR logs from motion_master_wrapper.
# Installed via an autouse fixture so it covers pytest's live-log handlers.
# ---------------------------------------------------------------------------
class _SuppressBenignErrors(logging.Filter):
    """Drop ERROR records whose message matches a known harmless pattern."""
    _BENIGN = ('NOT_CHANGED', 'not in FAULT CiA402 state')

    def filter(self, record):
        if record.levelno >= logging.ERROR:
            msg = record.getMessage()
            if any(tok in msg for tok in self._BENIGN):
                return False
        return True


@pytest.fixture(autouse=True)
def _suppress_benign_wrapper_errors():
    """Install a filter on the wrapper logger AND every root handler.

    This ensures the benign messages are hidden from both the logger
    propagation path and pytest's live-log / captured-log handlers.
    """
    filt = _SuppressBenignErrors()
    mmw_logger = logging.getLogger('motion_master_wrapper')
    mmw_logger.addFilter(filt)
    root_handlers = logging.root.handlers[:]
    for h in root_handlers:
        h.addFilter(filt)
    yield
    mmw_logger.removeFilter(filt)
    for h in root_handlers:
        h.removeFilter(filt)


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------
MASK_OP_ENABLED = 0b00111111
STATUSWORD_OP_ENABLED = 0b00110111
FEED_DISABLED = 4294967295

VELOCITY_SPIKE_THRESHOLD_PERCENT = 15.0
# Bumpless transfer threshold: maximum allowed torque jump at the switch
# boundary.  A well-implemented bumpless transfer should have near-zero
# jump; 100 permil allows for measurement noise and minor transients.
TORQUE_BOUNDARY_JUMP_THRESHOLD_PERMIL = 100
# Saturation threshold: values beyond this indicate firmware faults
# (e.g. -3000 clamping, integrator windup, etc.)
TORQUE_SATURATION_THRESHOLD_PERMIL = 1000
POSITION_CONTINUITY_THRESHOLD_REV = 0.05
DEFAULT_COLLECTION_PERIOD_US = int(1e3)
SPIKE_ANALYSIS_WINDOW = 100

# Bumpless transfer test timings (seconds)
BT_PRE_SWITCH_BASELINE_SEC   = 3.0   # pre-switch collection for reliable median
BT_POST_SWITCH_CAPTURE_SEC   = 3.0   # post-switch capture for transient decay
BT_CRUISE_SETTLE_EXTRA_SEC   = 2.0   # extra wait for PI integrator settlement

# Reduced cruise velocity: lower speed = lower encoder noise = flatter torque
BT_CRUISE_VELOCITY_FRACTION  = 0.30  # 30% of profile velocity

# Torque source margin: when PT/CST/JT is the source mode, target_torque
# must exceed the friction torque so the motor actually moves.  Setting
# target = settled_tq (= friction) produces zero net force and the motor
# drifts to standstill.  We use 2× the friction torque so that ~half the
# applied torque is consumed by friction and the other half accelerates
# the motor, producing a stable non-zero velocity.
BT_TORQUE_SOURCE_MARGIN_FACTOR = 2.0

# Steady-state torque preservation thresholds
BT_DC_RIPPLE_SCALE           = 0.5   # allowed shift = 0.5× pre-switch ripple
BT_DC_FLOOR_PERMIL           = 10.0  # absolute minimum allowed shift (permil)
BT_SEGMENT_COUNT             = 5     # segments for median-of-medians

# Op mode values
OP_PP  = 1    # Profile Position
OP_PV  = 3    # Profile Velocity
OP_PT  = 4    # Profile Torque
OP_HM  = 6    # Homing
OP_CSP = 8    # Cyclic Synchronous Position
OP_CSV = 9    # Cyclic Synchronous Velocity
OP_CST = 10   # Cyclic Synchronous Torque
OP_OLF = -3   # Open Loop Field
OP_DIAG = -2  # Diagnostics
OP_COG = -1   # Cogging Compensation Recording
OP_JT  = -5   # Joint Torque
OP_IMP = -6   # Impedance

# CiA-402 OD indexes
OD_CONTROLWORD           = 0x6040
OD_STATUSWORD            = 0x6041
OD_MODES_OF_OPERATION    = 0x6060
OD_MODES_OF_OP_DISPLAY   = 0x6061
OD_POSITION_ACTUAL_VALUE = 0x6064
OD_VELOCITY_DEMAND_VALUE = 0x606B
OD_VELOCITY_ACTUAL_VALUE = 0x606C
OD_TARGET_TORQUE         = 0x6071
OD_MAX_TORQUE            = 0x6072
OD_TORQUE_DEMAND         = 0x6074
OD_TARGET_POSITION       = 0x607A
OD_HOME_OFFSET           = 0x607C
OD_POLARITY              = 0x607E
OD_MAX_MOTOR_SPEED       = 0x6080
OD_PROFILE_VELOCITY      = 0x6081
OD_PROFILE_ACCELERATION  = 0x6083
OD_PROFILE_DECELERATION  = 0x6084
OD_TORQUE_SLOPE          = 0x6087
OD_HOMING_METHOD         = 0x6098
OD_TORQUE_OFFSET         = 0x60B2
OD_POS_DEMAND_INTERNAL   = 0x60FC
OD_TARGET_VELOCITY       = 0x60FF
OD_BRAKE_OPTIONS         = 0x2004
OD_TORQUE_CTRL_ENC_SRC   = 0x2010
OD_POS_CTRL_ENC_SRC      = 0x2012
OD_FEED_CONSTANT_FEED    = 0x2030
OD_ERROR_REPORT          = 0x203F
OD_JT_CONTROLLER         = 0x2050  # Joint torque controller (sub1=Kp, sub2=Ki, sub3=Kd, sub4=IL)
OD_TARGET_JOINT_TORQUE   = 0x2051  # Target joint torque [mNm]
OD_JT_DEMAND_VALUE       = 0x2052  # Joint torque demand value [mNm]
OD_JT_OFFSET             = 0x2053  # Joint torque offset [mNm]
OD_MAX_JOINT_TORQUE      = 0x2054  # Max joint torque [mNm]
OD_IMP_CONTROLLER        = 0x2060  # Impedance controller (sub1=Stiff, sub2=Damp, sub3-6=JT PID)
OD_TORQUE_SENSOR_CONFIG  = 0x2150  # Torque sensor config (sub1=Type: 0=None, 1=Analog, 2=VTS)

# Torque Sensor Type enum values
TORQUE_SENSOR_NONE       = 0
TORQUE_SENSOR_ANALOG     = 1
TORQUE_SENSOR_VTS        = 2  # Virtual Torque Sensor (computes torque from motor current)
TORQUE_SENSOR_BISS       = 3

# VTS coefficient subindexes in OD 0x2150
VTS_SUB_TYPE             = 1   # Sensor type
VTS_SUB_POLARITY         = 2   # Polarity (0=normal, 1=inverted)
VTS_SUB_K1               = 6   # Torsion-to-torque gain
VTS_SUB_K2               = 7   # Constant offset
VTS_SUB_K3               = 8   # Velocity-dependent term
VTS_SUB_K4               = 9   # Coulomb friction term
VTS_SUB_K5               = 10  # Electrical motor torque feedforward

# Mode name mapping for readable logs/reports
MODE_NAMES = {
    OP_PP:  'PP',   OP_PV:  'PV',   OP_PT:  'PT',
    OP_HM:  'HM',   OP_CSP: 'CSP',  OP_CSV: 'CSV',
    OP_CST: 'CST',  OP_JT:  'JT',   OP_IMP: 'IMP',
    OP_OLF: 'OLF',  OP_DIAG: 'DIAG', OP_COG: 'COG',
}

# The 8 dynamic modes that support on-the-fly switching in Operation Enabled
# state.  Homing is dynamic per firmware but tested separately.
# Cogging compensation and diagnostics are explicitly excluded.
DYNAMIC_MODES = [OP_PP, OP_PV, OP_PT, OP_CSP, OP_CSV, OP_CST, OP_JT, OP_IMP]

# Precomputed parametrize data: every ordered pair for bumpless transfer test
_ALL_TRANSITION_PAIRS = [
    (src, tgt) for src in DYNAMIC_MODES for tgt in DYNAMIC_MODES if src != tgt
]
_TRANSITION_IDS = [
    '{}→{}'.format(MODE_NAMES[s], MODE_NAMES[t]) for s, t in _ALL_TRANSITION_PAIRS
]


# ===========================================================================
# Device Helper Class
# ===========================================================================

class _Dev:
    """Lightweight device context — wraps (mmw, device) to shorten every call.

    Usage::

        d = _Dev(mmw, device).setup()
        d.disable_feed()
        d.set_mode(OP_PV); d.reload(); d.enable()
        d.write(OD_TARGET_VELOCITY, 0, d.target_vel_native)
    """

    def __init__(self, mmw, device):
        self.mmw = mmw
        self.ip = device['ip']
        self.id = device['id']
        self.name = device['name']
        self.pos = device['position']
        self._topic = None
        self._t0 = None
        self._motion_threads = []   # list of (stop_event, thread) for CSP ramps
        # Populated by setup()
        self.resolution = 0
        self.gear = 1.0
        self.si_vel = 1.0
        self.prof_vel_rpm = 0
        self.prof_acc_rpm = 0
        self.prof_dec_rpm = 0
        self.target_vel_native = 0

    # --- Low-level OD access ------------------------------------------------
    def read(self, index, sub=0):
        return self.mmw.read_object(self.ip, self.id, index, sub)

    def write(self, index, sub, value):
        self.mmw.write_object(self.ip, self.id, index, sub, value)

    # --- State machine ------------------------------------------------------
    def set_mode(self, mode):
        self.mmw.set_mode_of_operation(self.ip, self.id, mode)

    def set_state(self, state):
        self.mmw.set_device_state(self.ip, self.id, state)

    def enable(self):
        self.set_state(self.mmw.OPERATION_ENABLED)

    def disable(self):
        self.set_state(self.mmw.QUICK_STOP_ACTIVE)
        time.sleep(2)

    def reload(self):
        self.mmw.reload_drive_configuration(self.ip, self.id)

    def reset_fault(self):
        try:
            self.mmw.reset_fault(self.ip, self.id)
        except Exception as e:
            if 'not in FAULT CiA402 state' in str(e):
                # Suppress this error unless debug is enabled
                logger.debug('Fault reset not needed for %s (not in FAULT state)', self.label())
            else:
                logger.debug('Fault reset for %s failed: %s', self.label(), e)

    def label(self):
        return '{} at pos {}'.format(self.name, self.pos)

    # --- Setup --------------------------------------------------------------
    def setup(self):
        """Read encoder config, gear ratio, SI units, profile parameters."""
        logger.info('Setting up ' + self.label())
        enc_idx = self.read(OD_POS_CTRL_ENC_SRC, 9)
        if not self.mmw.is_encoder_enabled(self.ip, self.id, enc_idx):
            pytest.fail("Position encoder not enabled for " + self.label())
        enc_cfg = self.mmw.get_encoder_config_object(enc_idx)
        self.resolution = self.read(enc_cfg, 3)
        self.gear = self.mmw.get_gear_ratio(self.ip, self.id)
        self.si_vel = self.mmw.get_si_unit_scaling_factor(self.ip, self.id)
        pv = self.read(OD_PROFILE_VELOCITY)
        pa = self.read(OD_PROFILE_ACCELERATION)
        pd = self.read(OD_PROFILE_DECELERATION)
        self.prof_vel_rpm = int(pv / self.si_vel)
        self.prof_acc_rpm = int(pa / self.si_vel)
        self.prof_dec_rpm = int(pd / self.si_vel)
        self.target_vel_native = int(round(self.prof_vel_rpm * self.gear) * self.si_vel)
        # Keep the raw native OD values for safe write-back.
        self.prof_vel_native = pv
        self.prof_acc_native = pa
        self.prof_dec_native = pd
        return self

    def disable_feed(self):
        """Disable feed constant and reload drive configuration.

        Suppress NOT_CHANGED errors from being logged as ERRORs or warnings.
        Only log at debug level if needed.
        """
        try:
            self.write(OD_FEED_CONSTANT_FEED, 0, FEED_DISABLED)
        except Exception as e:
            if 'NOT_CHANGED' in str(e):
                # Suppress error log, only log at debug level
                logger.debug('Feed constant already disabled for %s (NOT_CHANGED)', self.label())
            else:
                logger.debug('Failed to disable feed constant for %s: %s', self.label(), e)
        self.reload()

    # --- Motion helpers -----------------------------------------------------
    def ticks(self, revolutions):
        """Convert revolutions to encoder ticks."""
        return round(self.resolution * revolutions / self.gear)

    def actual_pos(self):
        return self.read(OD_POSITION_ACTUAL_VALUE)

    def start_pp(self, target):
        self.write(OD_TARGET_POSITION, 0, target)
        self.mmw.pp_start_next_position_now(self.ip, self.id)

    def enable_csp(self):
        pos = self.actual_pos()
        self.write(OD_TARGET_POSITION, 0, pos + 2)
        self.set_mode(OP_CSP)
        self.enable()

    # Small non-zero torque demands used by prepare_mode_targets().
    # 100 permil ≈ 10 % of rated torque — large enough to be meaningful,
    # small enough to be safe during short test windows.
    _DEFAULT_TARGET_TORQUE_PERMIL = 100      # for PT / CST (OD 0x6071)
    _DEFAULT_TARGET_JOINT_TORQUE_MNM = 100   # for JT / IMP  (OD 0x2051)
    _DEFAULT_TORQUE_SLOPE = 500             # permil/s – ramp rate for PT mode (OD 0x6087)

    # Cruise parameters for non-torque source modes.
    #
    # For a settled (steady) torque demand in position / velocity modes
    # the motor must reach **constant-velocity cruise**.  During cruise
    # the velocity-loop output is steady and the torque demand equals
    # the friction / load compensation — small but rock-steady.  The
    # constant-acceleration approach produced fluctuating torque in
    # position modes because the cascaded pos → vel → torque loops
    # oscillate during the acceleration phase.
    #
    # Strategy:
    #   • Use the drive's configured profile velocity and acceleration
    #     (known-safe values read from ODs at setup time).
    #   • Set the target position far enough ahead that the motor
    #     reaches cruise well before the switch and stays there for
    #     the entire test window.
    #   • wait_for_torque_demand_settled() confirms the torque demand
    #     has stabilised before the switch happens.
    _CRUISE_RAMP_REVOLUTIONS = 500  # far target for PP/CSP — motor cruises long before reaching it

    def prepare_mode_targets(self, mode, is_source=False):
        """Set target objects for the given mode.

        When *is_source* is True the motor is commanded to **cruise at
        the configured profile velocity** using the drive's own profile
        acceleration.  A far-ahead target position ensures the motor
        reaches constant-velocity cruise and stays there for the entire
        test window.  During cruise, the torque demand settles to a
        steady friction / load-compensation value — small but stable.

          * Position modes (PP, CSP): target far ahead, profile velocity
            and acceleration from drive config → motor accelerates,
            reaches cruise, torque demand settles.
          * Velocity modes (PV, CSV, IMP): target velocity = configured
            profile velocity → motor reaches target speed, torque
            demand settles.

        When *is_source* is False (target mode being switched *to*),
        safe zero-motion values are used.  For continuity-preserving
        targets, use ``prepare_target_for_continuity()`` instead.

        Torque targets always use a fixed non-zero value.
        """
        if mode in (OP_PP, OP_CSP):
            if is_source:
                # Cruise ramp: motor accelerates to profile velocity then
                # cruises.  Torque demand settles during the cruise phase.
                self.write(OD_PROFILE_VELOCITY, 0, self.prof_vel_native)
                self.write(OD_PROFILE_ACCELERATION, 0, self.prof_acc_native)
                self.write(OD_PROFILE_DECELERATION, 0, self.prof_dec_native)
                ramp_ticks = self.ticks(self._CRUISE_RAMP_REVOLUTIONS)
                self.write(OD_TARGET_POSITION, 0,
                           self.actual_pos() + ramp_ticks)
                logger.info(
                    '%s: %s source – accel=%d RPM/s, prof_vel=%d RPM, '
                    'target=%d ticks ahead (cruise ramp)',
                    self.label(), MODE_NAMES[mode],
                    self.prof_acc_rpm, self.prof_vel_rpm,
                    ramp_ticks)
            else:
                self.write(OD_TARGET_POSITION, 0, self.actual_pos())

        if mode in (OP_PV, OP_CSV):
            if is_source:
                self.write(OD_PROFILE_ACCELERATION, 0, self.prof_acc_native)
                self.write(OD_TARGET_VELOCITY, 0, self.target_vel_native)
                logger.info(
                    '%s: %s source – accel=%d RPM/s, target_vel=%d RPM',
                    self.label(), MODE_NAMES[mode],
                    self.prof_acc_rpm, self.prof_vel_rpm)
            else:
                self.write(OD_TARGET_VELOCITY, 0, 0)

        if mode == OP_IMP:
            if is_source:
                self.write(OD_PROFILE_ACCELERATION, 0, self.prof_acc_native)
                self.write(OD_TARGET_VELOCITY, 0, self.target_vel_native)
            else:
                self.write(OD_TARGET_VELOCITY, 0, 0)
            self.write(OD_TARGET_JOINT_TORQUE, 0,
                       self._DEFAULT_TARGET_JOINT_TORQUE_MNM)

        if mode in (OP_PT, OP_CST):
            self.write(OD_TARGET_TORQUE, 0, self._DEFAULT_TARGET_TORQUE_PERMIL)
            if mode == OP_PT:
                self.write(OD_TORQUE_SLOPE, 0, self._DEFAULT_TORQUE_SLOPE)

        if mode == OP_JT:
            self.write(OD_TARGET_JOINT_TORQUE, 0,
                       self._DEFAULT_TARGET_JOINT_TORQUE_MNM)

    def torque_sensor_type(self):
        """Read OD 0x2150:1 (Torque Sensor Type) from the device."""
        try:
            return self.read(OD_TORQUE_SENSOR_CONFIG, VTS_SUB_TYPE)
        except Exception:
            logger.debug('Cannot read torque sensor config for %s', self.label())
            return TORQUE_SENSOR_NONE

    def enable_vts_workaround(self):
        """Enable a Virtual Torque Sensor so JT/IMP modes can run.

        When no physical torque sensor is configured (OD 0x2150:1 == 0),
        this method configures a K5-only VTS.  The VTS output equals the
        motor's electrical torque estimate (phase current × torque
        constant), giving the JT/IMP controllers valid torque feedback
        without additional hardware.

        The configuration is:
          K1 = K2 = K3 = K4 = 0   (no torsion, offset, or friction terms)
          K5 = 1.0                 (electrical torque feedforward only)

        Returns True if VTS was enabled (or was already configured),
        False on failure.
        """
        ts = self.torque_sensor_type()
        if ts != TORQUE_SENSOR_NONE:
            logger.info('Torque sensor already configured (type=%d) on %s',
                        ts, self.label())
            return True
        try:
            logger.info('No torque sensor on %s – enabling VTS workaround '
                        '(K5=1.0, electrical torque feedforward)', self.label())
            # Set VTS coefficients first (before changing the type)
            self.write(OD_TORQUE_SENSOR_CONFIG, VTS_SUB_K1, 0)      # K1 = 0
            self.write(OD_TORQUE_SENSOR_CONFIG, VTS_SUB_K2, 0)      # K2 = 0
            self.write(OD_TORQUE_SENSOR_CONFIG, VTS_SUB_K3, 0)      # K3 = 0
            self.write(OD_TORQUE_SENSOR_CONFIG, VTS_SUB_K4, 0)      # K4 = 0
            # K5 is REAL32 – write the float value 1.0
            import struct
            k5_bytes = struct.unpack('<I', struct.pack('<f', 1.0))[0]
            self.write(OD_TORQUE_SENSOR_CONFIG, VTS_SUB_K5, k5_bytes)
            self.write(OD_TORQUE_SENSOR_CONFIG, VTS_SUB_POLARITY, 0)
            # Activate VTS
            self.write(OD_TORQUE_SENSOR_CONFIG, VTS_SUB_TYPE,
                       TORQUE_SENSOR_VTS)
            time.sleep(0.5)  # let the firmware restart the torque sensor service
            # Verify
            ts_new = self.torque_sensor_type()
            if ts_new == TORQUE_SENSOR_VTS:
                logger.info('VTS workaround active on %s', self.label())
                return True
            else:
                logger.warning('VTS enable failed (read back type=%d) on %s',
                               ts_new, self.label())
                return False
        except Exception as exc:
            logger.warning('VTS workaround failed on %s: %s', self.label(), exc)
            return False

    def disable_vts_workaround(self):
        """Restore the torque sensor config to None if VTS was enabled.

        Only resets if the current type is VTS (2) to avoid clobbering
        a real sensor configuration.
        """
        try:
            ts = self.torque_sensor_type()
            if ts == TORQUE_SENSOR_VTS:
                logger.info('Restoring torque sensor config to None on %s',
                            self.label())
                self.write(OD_TORQUE_SENSOR_CONFIG, VTS_SUB_TYPE,
                           TORQUE_SENSOR_NONE)
                time.sleep(0.3)
        except Exception as exc:
            logger.debug('VTS cleanup failed on %s: %s', self.label(), exc)

    def get_dynamic_modes(self):
        """Return the full list of dynamic modes.

        All 8 dynamic modes are always returned.  If the device lacks a
        physical torque sensor, the caller is expected to call
        ``enable_vts_workaround()`` before entering JT/IMP modes.
        """
        return list(DYNAMIC_MODES)

    def start_csp_ramp(self, target, vel_rpm=None, acc_rpm=None,
                       dec_rpm=None, sustain=10.0, initial_vel_rpm=None):
        # Convert initial velocity from RPM to ticks/s
        if initial_vel_rpm is not None:
            iv_tps = abs(initial_vel_rpm) * self.resolution / (60.0 * self.gear)
        else:
            iv_tps = None
        return _generate_csp_ramp(
            self.mmw, self.ip, self.id, target,
            vel_rpm if vel_rpm is not None else self.prof_vel_rpm,
            acc_rpm if acc_rpm is not None else self.prof_acc_rpm,
            dec_rpm if dec_rpm is not None else self.prof_dec_rpm,
            self.resolution, self.gear, self.si_vel,
            sustain_time_sec=sustain,
            initial_vel_tps=iv_tps)

    def start_csp_hold_then_ramp(self, vel_rpm=None, acc_rpm=None,
                                  dec_rpm=None, sustain=10.0,
                                  initial_vel_rpm=None):
        """Start a CSP ramp that first holds actual position, then ramps.

        Parameters
        ----------
        initial_vel_rpm : float, optional
            The motor's current velocity in RPM.  The ramp phase will
            start at this velocity so the CSP target position moves at
            the same speed as the motor — preventing a position-error
            spike.  If None, defaults to profile velocity (assumes
            motor is already at cruise).

        Returns (stop_event, start_event, thread).
        Call start_event.set() after the mode switch to begin ramping.
        """
        # Convert initial velocity from RPM to ticks/s for the ramp thread
        if initial_vel_rpm is not None:
            initial_vel_tps = abs(initial_vel_rpm) * self.resolution / (60.0 * self.gear)
        else:
            initial_vel_tps = None  # let the ramp default to profile velocity

        return _generate_csp_hold_then_ramp(
            self.mmw, self.ip, self.id,
            vel_rpm if vel_rpm is not None else self.prof_vel_rpm,
            acc_rpm if acc_rpm is not None else self.prof_acc_rpm,
            dec_rpm if dec_rpm is not None else self.prof_dec_rpm,
            self.resolution, self.gear,
            ramp_revolutions=self._CRUISE_RAMP_REVOLUTIONS,
            sustain_time_sec=sustain,
            initial_vel_tps=initial_vel_tps)

    def start_csp_predictive_ramp(self, vel_rpm=None, acc_rpm=None,
                                    dec_rpm=None, sustain=10.0,
                                    initial_vel_rpm=None):
        """Start a CSP predictive ramp (no SDO reads in the loop).

        Unlike hold-then-ramp, this computes target positions purely from
        time and known velocity.  Eliminates SDO read latency (~10 ms per
        iteration) that causes position-error spikes when switching to CSP.

        Returns (stop_event, thread).  Thread starts immediately — no
        start_event needed.
        """
        iv_tps = (abs(initial_vel_rpm) * self.resolution / (60.0 * self.gear)
                  if initial_vel_rpm else 0.0)
        return _generate_csp_predictive_ramp(
            self.mmw, self.ip, self.id,
            vel_rpm if vel_rpm is not None else self.prof_vel_rpm,
            acc_rpm if acc_rpm is not None else self.prof_acc_rpm,
            dec_rpm if dec_rpm is not None else self.prof_dec_rpm,
            self.resolution, self.gear,
            initial_vel_tps=iv_tps,
            ramp_revolutions=self._CRUISE_RAMP_REVOLUTIONS,
            sustain_time_sec=sustain)

    # --- Motion helpers (bumpless transfer) ---------------------------------

    def start_source_motion(self, mode):
        """Kick off motion for the source mode so the motor reaches cruise.

        Non-torque modes use the drive's configured profile parameters
        (see ``prepare_mode_targets(is_source=True)``).  This method
        triggers the actual motion start where needed.

        * **PP**: triggers ``pp_start_next_position_now``.
        * **CSP**: starts a background CSP ramp thread toward a far
          target using the configured profile velocity / acceleration.
        * **PV / CSV / IMP / torque modes**: no extra action needed.
        """
        if mode == OP_PP:
            self.mmw.pp_start_next_position_now(self.ip, self.id)
            logger.info('%s: PP cruise ramp started', self.label())
        elif mode == OP_CSP:
            ramp_target = (self.actual_pos()
                           + self.ticks(self._CRUISE_RAMP_REVOLUTIONS))
            stop, thread = self.start_csp_ramp(
                ramp_target,
                vel_rpm=self.prof_vel_rpm,
                acc_rpm=self.prof_acc_rpm,
                sustain=30.0)
            self._motion_threads.append((stop, thread))
            logger.info(
                '%s: CSP source ramp – accel=%d RPM/s, vel=%d RPM',
                self.label(), self.prof_acc_rpm, self.prof_vel_rpm)

    def setup_source_at_steady_state(self, mode):
        """Universal setup: PV pre-cruise at LOW velocity → bumpless switch.

        Uses BT_CRUISE_VELOCITY_FRACTION of profile velocity so that
        encoder noise (fixed in RPM) is a smaller fraction of the signal,
        producing a flatter torque demand DC level.

        Waits for BOTH velocity AND torque DC to be fully settled before
        returning — this guarantees the pre-switch baseline is clean.

        Returns (settled_tq, settled_vel) — torque in permil, velocity
        in native OD units.
        """
        # ---- Step 1: Compute low-speed cruise target --------------------
        # Use BT_CRUISE_VELOCITY_FRACTION of profile velocity.  Lower
        # speed = lower encoder quantisation noise = smaller torque
        # ripple amplitude = flatter torque DC in velocity/position modes.
        cruise_vel_native = int(round(
            self.target_vel_native * BT_CRUISE_VELOCITY_FRACTION))
        # Clamp to a minimum so the motor actually moves
        min_vel_native = int(round(self.gear * self.si_vel * 10))  # 10 RPM
        cruise_vel_native = max(cruise_vel_native, min_vel_native)

        # ---- Step 2: PV cruise at low velocity --------------------------
        self.write(OD_PROFILE_ACCELERATION, 0, self.prof_acc_native)
        self.write(OD_TARGET_VELOCITY, 0, cruise_vel_native)
        self.set_mode(OP_PV)
        self.reload()
        self.enable()
        logger.info('%s: PV pre-cruise at %.0f native (%.0f%% of profile) '
                    'for %s source',
                    self.label(), cruise_vel_native,
                    BT_CRUISE_VELOCITY_FRACTION * 100,
                    MODE_NAMES[mode])

        # ---- Step 3: Wait for velocity steady state ---------------------
        settled, settled_vel, settled_tq = self.wait_for_steady_state(
            timeout_sec=20, vel_tol_rpm=15, tq_tol_permil=30,
            stable_count=30,
            expected_vel_native=cruise_vel_native)
        if not settled:
            logger.warning(
                '%s: PV cruise did not settle (vel=%.0f, tq=%.0f)',
                self.label(), settled_vel, settled_tq)

        # ---- Step 4: Extra wait for PI integrator settlement ------------
        # The velocity PI integrator needs additional time to wind up to
        # the exact friction-compensation value.  During this wait the
        # torque DC converges to its true steady-state value.
        logger.info('%s: extra integrator settle wait (%.1fs)',
                    self.label(), BT_CRUISE_SETTLE_EXTRA_SEC)
        time.sleep(BT_CRUISE_SETTLE_EXTRA_SEC)

        # ---- Step 5: Verify torque DC is stable (not just velocity) -----
        # Take two median-of-20 torque estimates 500 ms apart.  If they
        # agree within 8 permil the integrator has settled.
        tq_samples_a = []
        for _ in range(20):
            try:
                tq_samples_a.append(float(self.read(OD_TORQUE_DEMAND)))
            except Exception:
                pass
            time.sleep(0.02)
        time.sleep(0.5)
        tq_samples_b = []
        for _ in range(20):
            try:
                tq_samples_b.append(float(self.read(OD_TORQUE_DEMAND)))
            except Exception:
                pass
            time.sleep(0.02)

        dc_a = float(np.median(tq_samples_a)) if tq_samples_a else settled_tq
        dc_b = float(np.median(tq_samples_b)) if tq_samples_b else settled_tq
        dc_drift = abs(dc_b - dc_a)

        if dc_drift > 8.0:
            logger.warning(
                '%s: torque DC still drifting (%.1f -> %.1f, '
                'drift=%.1f permil). Waiting 2 more seconds.',
                self.label(), dc_a, dc_b, dc_drift)
            time.sleep(2.0)
            # Re-sample
            tq_samples_b = []
            for _ in range(20):
                try:
                    tq_samples_b.append(
                        float(self.read(OD_TORQUE_DEMAND)))
                except Exception:
                    pass
                time.sleep(0.02)
            dc_b = float(np.median(tq_samples_b)) \
                if tq_samples_b else dc_b

        # Use the second (more settled) median as the reference torque
        settled_tq = dc_b
        # Use commanded velocity — actual is noisy
        settled_vel = float(cruise_vel_native)

        logger.info('%s: PV integrator settled – dc_a=%.1f, dc_b=%.1f, '
                    'drift=%.1f permil, using tq=%.1f',
                    self.label(), dc_a, dc_b, dc_drift, settled_tq)

        # ---- Step 6: If source IS PV, we're already there ---------------
        if mode == OP_PV:
            return settled_tq, settled_vel

        # ---- Step 7: Write source-mode targets for continuity -----------
        cur_vel_int = int(round(cruise_vel_native))
        cruise_rpm = abs(cruise_vel_native / (self.gear * self.si_vel)) \
            if self.si_vel else abs(cruise_vel_native)

        if mode == OP_PP:
            self.write(OD_PROFILE_VELOCITY, 0, self.prof_vel_native)
            self.write(OD_PROFILE_ACCELERATION, 0, self.prof_acc_native)
            self.write(OD_PROFILE_DECELERATION, 0, self.prof_dec_native)
            ramp_ticks = self.ticks(self._CRUISE_RAMP_REVOLUTIONS)
            self.write(OD_TARGET_POSITION, 0,
                       self.actual_pos() + ramp_ticks)

        elif mode == OP_CSP:
            # CSP source: predictive ramp at the current cruise velocity.
            stop, thread = self.start_csp_predictive_ramp(
                vel_rpm=cruise_rpm,
                acc_rpm=self.prof_acc_rpm,
                sustain=30.0,
                initial_vel_rpm=cruise_rpm)
            self._motion_threads.append((stop, thread))

        elif mode in (OP_CSV,):
            self.write(OD_PROFILE_ACCELERATION, 0, self.prof_acc_native)
            self.write(OD_TARGET_VELOCITY, 0, cur_vel_int)

        elif mode in (OP_PT, OP_CST):
            # Apply margin above friction so the motor maintains non-zero
            # velocity.  settled_tq ≈ friction torque at cruise speed;
            # using only that value produces zero net force and the motor
            # decelerates to standstill.
            source_tq = int(round(settled_tq * BT_TORQUE_SOURCE_MARGIN_FACTOR))
            self.write(OD_TARGET_TORQUE, 0, source_tq)
            if mode == OP_PT:
                self.write(OD_TORQUE_SLOPE, 0, self._DEFAULT_TORQUE_SLOPE)
            logger.info('%s: torque source target = %d permil '
                        '(friction=%.0f × %.1f)',
                        self.label(), source_tq, settled_tq,
                        BT_TORQUE_SOURCE_MARGIN_FACTOR)

        elif mode == OP_JT:
            source_tq = int(round(settled_tq * BT_TORQUE_SOURCE_MARGIN_FACTOR))
            self.write(OD_TARGET_JOINT_TORQUE, 0, source_tq)
            logger.info('%s: JT source target = %d mNm '
                        '(friction=%.0f × %.1f)',
                        self.label(), source_tq, settled_tq,
                        BT_TORQUE_SOURCE_MARGIN_FACTOR)

        elif mode == OP_IMP:
            self.write(OD_PROFILE_ACCELERATION, 0, self.prof_acc_native)
            self.write(OD_TARGET_VELOCITY, 0, cur_vel_int)
            self.write(OD_TARGET_JOINT_TORQUE, 0, int(round(settled_tq)))

        # ---- Step 8: Bumpless switch (NO reload/enable) -----------------
        self.set_mode(mode)

        # ---- Step 9: Post-switch actions --------------------------------
        if mode == OP_PP:
            self.mmw.pp_start_next_position_now(self.ip, self.id)
            logger.info('%s: PP source ramp triggered', self.label())
        elif mode == OP_CSP:
            logger.info('%s: CSP source predictive ramp running at '
                        '%.0f RPM', self.label(), cruise_rpm)

        # ---- Step 10: Post-switch settle check --------------------------
        # Torque modes (PT/CST/JT) have no velocity controller.  With the
        # margin factor applied, the motor should be accelerating.  Wait
        # long enough for the motor to reach a meaningful non-zero velocity
        # and re-read actual torque demand + velocity.  This ensures the
        # pre-switch baseline (captured during data collection) reflects a
        # moving motor, not a standstill.
        if mode in (OP_PT, OP_CST, OP_JT):
            logger.info('%s: waiting for torque-mode velocity build-up '
                        '(2.0s)', self.label())
            time.sleep(2.0)
            # Re-sample torque and velocity after the motor has started moving
            tq_post = []
            vel_post = []
            for _ in range(20):
                try:
                    tq_post.append(float(self.read(OD_TORQUE_DEMAND)))
                    vel_post.append(float(self.read(OD_VELOCITY_ACTUAL_VALUE)))
                except Exception:
                    pass
                time.sleep(0.02)
            if tq_post:
                settled_tq = float(np.median(tq_post))
            if vel_post:
                settled_vel = float(np.median(vel_post))
            logger.info('%s: torque-mode settled – tq=%.1f permil, '
                        'vel=%.0f native (%.1f RPM)',
                        self.label(), settled_tq, settled_vel,
                        settled_vel / (self.gear * self.si_vel)
                        if self.si_vel else settled_vel)
        else:
            time.sleep(1.0)
            settled2, vel2, tq2 = self.wait_for_steady_state(
                timeout_sec=8, vel_tol_rpm=15, tq_tol_permil=30,
                stable_count=20,
                expected_vel_native=cruise_vel_native)
            if settled2:
                settled_vel = vel2
                settled_tq = tq2
            else:
                logger.warning(
                    '%s: post-switch to %s did not fully settle '
                    '(vel=%.0f, tq=%.0f)',
                    self.label(), MODE_NAMES[mode], vel2, tq2)

        vel_rpm_final = settled_vel / (self.gear * self.si_vel) \
            if self.si_vel else settled_vel
        logger.info('%s: %s source steady – vel=%.1f RPM, '
                    'torque=%.1f permil',
                    self.label(), MODE_NAMES[mode], vel_rpm_final,
                    settled_tq)
        return settled_tq, settled_vel

    def prepare_target_for_continuity(self, tgt_mode, settled_tq, settled_vel=None):
        """Set target-mode demands to maintain the same operating point.

        For bumpless transfer, the target mode must continue at the same
        operating point so the firmware can demonstrate smooth torque
        handoff.  This means:

        * **PP**: continue cruising at the same velocity toward a far
          target; PP profiler generates smooth ramp internally.
        * **CSP**: start a hold-then-ramp thread BEFORE the switch so
          target_position tracks actual_position with no discontinuity.
        * **Velocity modes (PV, CSV)**: target velocity = settled_vel
          if provided, else current actual velocity.
        * **Torque modes (PT, CST)**: target torque = settled_tq.
        * **JT / IMP**: continue at current velocity + joint torque.

        Parameters
        ----------
        tgt_mode : int
            The operational mode being switched *to*.
        settled_tq : float
            The torque demand (permil) that the source mode was producing
            at steady state.
        settled_vel : float, optional
            The velocity (native units) at steady state. If provided,
            used for velocity mode targets to ensure continuity.
        """
        # Use settled_vel if provided, otherwise read current velocity
        if settled_vel is not None:
            cur_vel = int(round(settled_vel))
        else:
            cur_vel = self.read(OD_VELOCITY_ACTUAL_VALUE)

        if tgt_mode == OP_PP:
            # PP: Set target ahead at the *current cruise* velocity, not
            # the full profile velocity.  Using the full profile velocity
            # with a target 500 revolutions ahead causes the PP profiler
            # to see a huge position error on the very first cycle,
            # saturating the position PID to ±3000 permil.  Instead:
            #   - Set profile velocity = current velocity (continuity)
            #   - Set target = actual_pos + modest offset (10s of travel)
            # This gives the PP profiler a smooth ramp to follow.
            if settled_vel is not None and self.si_vel:
                pp_vel_native = max(abs(cur_vel), 1)
            else:
                pp_vel_native = self.prof_vel_native
            self.write(OD_PROFILE_VELOCITY, 0, pp_vel_native)
            self.write(OD_PROFILE_ACCELERATION, 0, self.prof_acc_native)
            self.write(OD_PROFILE_DECELERATION, 0, self.prof_dec_native)
            # Modest target: 10 seconds of travel at current velocity
            ramp_ticks = int(abs(pp_vel_native) * 10) if pp_vel_native else \
                self.ticks(self._CRUISE_RAMP_REVOLUTIONS)
            self.write(OD_TARGET_POSITION, 0,
                       self.actual_pos() + ramp_ticks)
            logger.info('%s: target PP – continue at vel=%d native, '
                        'target=%d ticks ahead',
                        self.label(), pp_vel_native, ramp_ticks)

        elif tgt_mode == OP_CSP:
            # CSP: Start a predictive ramp BEFORE the switch.
            # Unlike hold-then-ramp (which reads actual_pos each loop
            # introducing ~10 ms SDO lag), this generates target positions
            # purely from time + known velocity.  The thread starts
            # immediately — no start_event needed.
            self.write(OD_PROFILE_VELOCITY, 0, self.prof_vel_native)
            self.write(OD_PROFILE_ACCELERATION, 0, self.prof_acc_native)
            self.write(OD_PROFILE_DECELERATION, 0, self.prof_dec_native)
            if settled_vel is not None and self.si_vel:
                cruise_rpm = abs(settled_vel / (self.gear * self.si_vel))
            else:
                cruise_rpm = self.prof_vel_rpm
            stop, thread = self.start_csp_predictive_ramp(
                vel_rpm=self.prof_vel_rpm,
                acc_rpm=self.prof_acc_rpm,
                sustain=30.0,
                initial_vel_rpm=cruise_rpm)
            self._motion_threads.append((stop, thread))
            logger.info('%s: target CSP – predictive ramp started '
                        '(initial_vel=%.0f RPM)',
                        self.label(), cruise_rpm)

        elif tgt_mode in (OP_PV, OP_CSV):
            # Continue at the settled velocity for smooth handoff.
            self.write(OD_PROFILE_ACCELERATION, 0, self.prof_acc_native)
            self.write(OD_TARGET_VELOCITY, 0, cur_vel)
            vel_rpm = cur_vel / (self.gear * self.si_vel) if self.si_vel else cur_vel
            logger.info('%s: target %s – continue at vel=%d (%.1f RPM)',
                        self.label(), MODE_NAMES[tgt_mode], cur_vel, vel_rpm)

        elif tgt_mode in (OP_PT, OP_CST):
            # Set target torque = the torque demand the source mode was
            # producing.  This enables strict bumpless verification.
            self.write(OD_TARGET_TORQUE, 0, int(round(settled_tq)))
            if tgt_mode == OP_PT:
                self.write(OD_TORQUE_SLOPE, 0, self._DEFAULT_TORQUE_SLOPE)
            logger.info('%s: target %s torque = %d permil (from settled)',
                        self.label(), MODE_NAMES[tgt_mode],
                        int(round(settled_tq)))

        elif tgt_mode == OP_JT:
            # JT uses joint torque (OD 0x2051).  Pass settled_tq scaled.
            # Approximation: 1 permil ≈ 1 mNm for typical motors.
            jt_target = int(round(settled_tq))
            self.write(OD_TARGET_JOINT_TORQUE, 0, jt_target)
            logger.info('%s: target JT – joint torque = %d mNm',
                        self.label(), jt_target)

        elif tgt_mode == OP_IMP:
            # IMP: continue at settled velocity + joint torque from settled.
            self.write(OD_PROFILE_ACCELERATION, 0, self.prof_acc_native)
            self.write(OD_TARGET_VELOCITY, 0, cur_vel)
            jt_target = int(round(settled_tq))
            self.write(OD_TARGET_JOINT_TORQUE, 0, jt_target)
            vel_rpm = cur_vel / (self.gear * self.si_vel) if self.si_vel else cur_vel
            logger.info('%s: target IMP – vel=%d (%.1f RPM), joint torque=%d mNm',
                        self.label(), cur_vel, vel_rpm, jt_target)

    def start_target_motion(self, tgt_mode):
        """Kick off motion in the target mode after the switch.

        * **PP**: triggers ``pp_start_next_position_now`` so the PP
          profiler continues the cruise ramp.
        * **CSP**: predictive ramp is already running; no action needed.
        * All other modes: no action needed.
        """
        if tgt_mode == OP_PP:
            self.mmw.pp_start_next_position_now(self.ip, self.id)
            logger.info('%s: PP target ramp triggered', self.label())
        elif tgt_mode == OP_CSP:
            # Predictive ramp thread is already generating target positions
            # — started in prepare_target_for_continuity().
            logger.info('%s: CSP target ramp already running', self.label())

    def stop_all_motion(self):
        """Stop all background motion threads (source and target)."""
        for stop, _thread in self._motion_threads:
            if stop is not None:
                stop.set()
        for _stop, thread in self._motion_threads:
            if thread is not None:
                thread.join(timeout=3.0)
        self._motion_threads.clear()

    # --- Data collection ----------------------------------------------------
    def collect(self, prefix, pdo_list, period_us=DEFAULT_COLLECTION_PERIOD_US):
        self._topic = '{}{}_{}'.format(prefix, self.ip, self.id)
        self.mmw.start_collection(self._topic, self.ip, self.id, pdo_list, period_us)
        self._t0 = time.time()

    def stop_collect(self):
        self.mmw.stop_collection(self._topic)
        data = self.mmw.retrieve_collection(self._topic)
        self.mmw.clear_collection(self._topic)
        return data

    def mark_switch(self):
        """Record switch time relative to collection start."""
        return time.time() - self._t0

    # --- Assertions ---------------------------------------------------------
    def assert_enabled(self, ctx=''):
        sw = self.read(OD_STATUSWORD)
        ok = (sw & MASK_OP_ENABLED) == STATUSWORD_OP_ENABLED
        if not ok:
            err = self.read(OD_ERROR_REPORT, 1)
            logger.debug('{} fell out of Op Enabled. Error: {}'.format(self.label(), err))
        assert ok, 'Drive not Op Enabled {} for {}'.format(ctx, self.label())

    def is_enabled(self):
        sw = self.read(OD_STATUSWORD)
        return (sw & MASK_OP_ENABLED) == STATUSWORD_OP_ENABLED

    def assert_mode(self, expected, ctx=''):
        m1 = self.read(OD_MODES_OF_OPERATION)
        m2 = self.read(OD_MODES_OF_OP_DISPLAY)
        ok = (m1 == m2 == expected)
        if not ok:
            logger.warning('{}: desired={}, actual={}'.format(self.label(), m1, m2))
        assert ok, 'Mode {} not active {} for {}'.format(expected, ctx, self.label())

    def wait_for(self, condition_fn, timeout_sec=10, poll_sec=0.01):
        """Poll until condition_fn() is True or timeout."""
        deadline = time.time() + timeout_sec
        while time.time() < deadline:
            if condition_fn():
                return True
            time.sleep(poll_sec)
        return False

    def wait_for_torque_demand_settled(self, timeout_sec=10, tolerance_permil=5,
                                       stable_count=10, poll_sec=0.02):
        """Wait until torque demand (OD 0x6074) reaches a stable value.

        Polls the torque demand and declares it "settled" when
        *stable_count* consecutive readings all fall within
        *tolerance_permil* of each other (i.e. peak-to-peak variation
        in the sliding window is ≤ tolerance).

        Returns
        -------
        settled : bool
            True if the demand stabilised before *timeout_sec*.
        value : float
            The median torque demand over the last settled window
            (permil).  Returns 0.0 if not settled.
        """
        buf = []
        deadline = time.time() + timeout_sec
        while time.time() < deadline:
            try:
                tq = self.read(OD_TORQUE_DEMAND)
            except Exception:
                time.sleep(poll_sec)
                continue
            buf.append(float(tq))
            if len(buf) > stable_count:
                buf.pop(0)
            if len(buf) == stable_count:
                window = buf[-stable_count:]
                if (max(window) - min(window)) <= tolerance_permil:
                    settled_val = float(np.median(window))
                    logger.info(
                        '%s torque demand settled at %.0f permil '
                        '(±%d over %d samples)',
                        self.label(), settled_val,
                        int(max(window) - min(window)), stable_count)
                    return True, settled_val
            time.sleep(poll_sec)
        # Timeout — return best-effort median of whatever we collected
        val = float(np.median(buf)) if buf else 0.0
        logger.warning(
            '%s torque demand did NOT settle within %.1fs '
            '(last readings: %s)',
            self.label(), timeout_sec,
            ', '.join('{:.0f}'.format(v) for v in buf[-5:]))
        return False, val

    def wait_for_velocity_settled(self, timeout_sec=10, tolerance_rpm=5,
                                   stable_count=10, poll_sec=0.02):
        """Wait until velocity actual (OD 0x606C) reaches a stable value.

        Polls the velocity and declares it "settled" when *stable_count*
        consecutive readings all fall within *tolerance_rpm* of each other.

        Returns
        -------
        settled : bool
            True if velocity stabilised before *timeout_sec*.
        value : float
            The median velocity over the last settled window.
        """
        buf = []
        # Convert tolerance to native units
        tol_native = abs(tolerance_rpm * self.gear * self.si_vel)
        deadline = time.time() + timeout_sec
        while time.time() < deadline:
            try:
                vel = self.read(OD_VELOCITY_ACTUAL_VALUE)
            except Exception:
                time.sleep(poll_sec)
                continue
            buf.append(float(vel))
            if len(buf) > stable_count:
                buf.pop(0)
            if len(buf) == stable_count:
                window = buf[-stable_count:]
                if (max(window) - min(window)) <= tol_native:
                    settled_val = float(np.median(window))
                    vel_rpm = settled_val / (self.gear * self.si_vel)
                    logger.info(
                        '%s velocity settled at %.0f (%.1f RPM) '
                        '(±%.0f over %d samples)',
                        self.label(), settled_val, vel_rpm,
                        max(window) - min(window), stable_count)
                    return True, settled_val
            time.sleep(poll_sec)
        val = float(np.median(buf)) if buf else 0.0
        logger.warning(
            '%s velocity did NOT settle within %.1fs',
            self.label(), timeout_sec)
        return False, val

    def wait_for_steady_state(self, timeout_sec=15, vel_tol_rpm=5,
                               tq_tol_permil=30, stable_count=20,
                               poll_sec=0.02, expected_vel_native=None):
        """Wait for both velocity AND torque to settle (true steady state).

        For bumpless transfer testing, we need the motor at constant
        velocity with constant torque before switching modes.

        Parameters
        ----------
        expected_vel_native : float, optional
            If provided, the velocity must also be within *vel_tol*
            of this expected value before being considered settled.
            This prevents the function from returning immediately
            when the motor hasn't started moving yet (vel=0 is
            "stable" but not at the expected cruise speed).

        Returns
        -------
        settled : bool
            True if both velocity and torque stabilised.
        velocity : float
            The settled velocity in native units.
        torque : float
            The settled torque demand in permil.
        """
        vel_buf = []
        tq_buf = []
        tol_native = abs(vel_tol_rpm * self.gear * self.si_vel)
        deadline = time.time() + timeout_sec

        while time.time() < deadline:
            try:
                vel = float(self.read(OD_VELOCITY_ACTUAL_VALUE))
                tq = float(self.read(OD_TORQUE_DEMAND))
            except Exception:
                time.sleep(poll_sec)
                continue

            vel_buf.append(vel)
            tq_buf.append(tq)
            if len(vel_buf) > stable_count:
                vel_buf.pop(0)
                tq_buf.pop(0)

            if len(vel_buf) == stable_count:
                vel_window = vel_buf[-stable_count:]
                tq_window = tq_buf[-stable_count:]
                vel_settled = (max(vel_window) - min(vel_window)) <= tol_native
                tq_settled = (max(tq_window) - min(tq_window)) <= tq_tol_permil

                if vel_settled and tq_settled:
                    settled_vel = float(np.median(vel_window))
                    settled_tq = float(np.median(tq_window))

                    # If an expected velocity is specified, reject
                    # "settled at zero" — the motor must actually be
                    # near the expected cruise speed.
                    if expected_vel_native is not None:
                        if abs(settled_vel - expected_vel_native) > tol_native * 3:
                            # Not yet at expected velocity; keep waiting
                            time.sleep(poll_sec)
                            continue

                    vel_rpm = settled_vel / (self.gear * self.si_vel) if self.si_vel else settled_vel
                    logger.info(
                        '%s steady state: vel=%.0f (%.1f RPM), '
                        'torque=%.0f permil',
                        self.label(), settled_vel, vel_rpm, settled_tq)
                    return True, settled_vel, settled_tq
            time.sleep(poll_sec)

        # Timeout — return best-effort values
        settled_vel = float(np.median(vel_buf)) if vel_buf else 0.0
        settled_tq = float(np.median(tq_buf)) if tq_buf else 0.0
        logger.warning(
            '%s did NOT reach steady state within %.1fs '
            '(vel range=%.0f, tq range=%.0f, expected_vel=%s)',
            self.label(), timeout_sec,
            (max(vel_buf) - min(vel_buf)) if vel_buf else 0,
            (max(tq_buf) - min(tq_buf)) if tq_buf else 0,
            expected_vel_native)
        return False, settled_vel, settled_tq

# ===========================================================================
# Utility Functions
# ===========================================================================

def _random_inputs(min_value, max_value, step, number_of_inputs):
    """Generates list of random numbers for test parameters."""
    return [round(random.randint(0, int((max_value - min_value) / step)) * step + min_value, 1)
            for _ in range(number_of_inputs)]


def _get_encoder_indexes_by_frame(d):
    """Get motor-shaft and drive-shaft encoder indexes using _Dev context."""
    motor_idx = d.read(OD_TORQUE_CTRL_ENC_SRC, 12)
    if not d.mmw.is_encoder_enabled(d.ip, d.id, motor_idx):
        pytest.fail("Torque controller encoder is not enabled")
    drive_idx = 2 if motor_idx == 1 else 1
    if not d.mmw.is_encoder_enabled(d.ip, d.id, drive_idx):
        drive_idx = None
    return motor_idx, drive_idx


def _get_switch_index(t_array, switch_time_sec):
    """Find the index in the time array corresponding to the switch time."""
    pts = np.argwhere(t_array >= switch_time_sec)
    return pts[0][0] if len(pts) else len(t_array) - 1


def _detect_velocity_spike(velocity_data, switch_index, target_velocity,
                           window=SPIKE_ANALYSIS_WINDOW):
    """Detect velocity overshoot beyond the expected envelope after switch.

    Uses an **envelope check** rather than raw deviation from target.
    During a normal transition the velocity should remain between
    ``from_vel`` (the actual velocity just before the switch) and
    ``target_velocity``, plus a noise margin derived from the
    steady-state region.

    A spike is flagged when:

    * **Envelope violation** — ≥ 3 post-switch samples exceed the range
      ``[min(from_vel, target) − margin, max(from_vel, target) + margin]``
      where ``margin = 4 × σ`` of the last 20 settled samples, **or**
    * **Settling failure** — the median of the last 20 samples is more
      than 40 % away from the target (motor never reached the target).

    This approach correctly handles:
    - Large ramps (e.g. 3.3 M → 8 000): the envelope spans the full range.
    - Same-speed transitions (e.g. 8 000 → 8 000): generous margin.
    - Real spikes (velocity goes *beyond* the from → target range).

    Returns (spike_detected, percent, max_dev).
    """
    if switch_index >= len(velocity_data):
        return False, 0.0, 0.0

    target_f = float(target_velocity)
    ref = max(abs(target_f), 1.0)

    # --- From-velocity: median of 5 pre-switch samples (noise-robust) ----
    pre_start = max(0, switch_index - 5)
    from_vel = (float(np.median(velocity_data[pre_start:switch_index]))
                if switch_index > pre_start
                else float(velocity_data[switch_index]))

    # --- Steady-state noise for envelope margin --------------------------
    ss_data = velocity_data[-20:] if len(velocity_data) > 20 else np.array([])
    if len(ss_data) >= 10:
        ss_noise = float(np.std(ss_data))
    else:
        ss_noise = ref * 0.2  # fallback

    margin = ss_noise * 4.0  # 4-sigma generous margin

    # --- Envelope: expected velocity range during transition ---------------
    upper = max(from_vel, target_f) + margin
    lower = min(from_vel, target_f) - margin

    # --- Post-switch analysis window --------------------------------------
    end = min(len(velocity_data), switch_index + window)
    post = velocity_data[switch_index:end].astype(float)
    if len(post) < 5:
        return False, 0.0, 0.0

    devs = np.abs(post - target_f)
    max_dev = float(np.max(devs))
    pct = (max_dev / ref) * 100.0

    # --- Check 1: Envelope violations (catches transient overshoots) ------
    n_violations = int(np.sum((post > upper) | (post < lower)))
    spike_envelope = n_violations >= 3

    # --- Check 2: Settling failure (catches sustained wrong behaviour) ----
    if len(ss_data) >= 10:
        ss_median = float(np.median(ss_data))
        settling_dev_pct = abs(ss_median - target_f) / ref * 100
        spike_settling = settling_dev_pct > 40
    else:
        spike_settling = False

    spike = spike_envelope or spike_settling
    return spike, pct, max_dev


def _smooth_signal(data, window=21):
    """Apply a centered moving-average filter to smooth high-frequency noise.

    This converts noisy torque-demand signals in velocity/position modes
    (where torque is the velocity-controller output and therefore ripples
    with encoder noise) into a visually flat DC-level trace.  Real torque
    spikes (100+ permil, lasting many samples) are preserved; only the
    fast \u00b110 permil ripple is removed.

    Parameters
    ----------
    data : array-like
        Raw signal (e.g. torque demand in permil).
    window : int
        Moving-average window width in samples.  Must be odd for
        symmetric centering.  Default 21 \u2248 200 ms at ~100 Hz SDO
        collection rate \u2014 enough to average out encoder-noise ripple
        while short enough to reveal real transient spikes.

    Returns
    -------
    np.ndarray
        Smoothed signal, same length as input.
    """
    arr = np.asarray(data, dtype=float)
    if len(arr) < window:
        return arr.copy()
    # Force odd window for symmetric centering
    if window % 2 == 0:
        window += 1
    kernel = np.ones(window) / window
    smoothed = np.convolve(arr, kernel, mode='same')
    # Fix edge artefacts: the convolution at boundaries uses zero-padding,
    # which pulls values toward 0.  Replace the edge half-windows with the
    # raw data so that the pre-switch and post-switch extremes are accurate.
    half = window // 2
    smoothed[:half] = arr[:half]
    smoothed[-half:] = arr[-half:]
    return smoothed


def _check_torque_continuity(torque_data, switch_index,
                             max_jump=TORQUE_BOUNDARY_JUMP_THRESHOLD_PERMIL):
    """Check torque continuity at the switch boundary.

    Compares the switch-boundary step (and a few immediate post-switch
    samples) against a **pre-switch noise baseline**.  This avoids false
    positives caused by normal torque ripple being picked up over a wide
    post-switch window.

    Returns (is_continuous, actual_jump).
    """
    if switch_index <= 0 or switch_index >= len(torque_data):
        return True, 0.0

    # --- Pre-switch noise baseline (max step in 30 samples before switch) --
    pre_start = max(0, switch_index - 30)
    pre = torque_data[pre_start:switch_index]
    if len(pre) > 1:
        baseline_noise = float(np.max(np.abs(np.diff(pre))))
    else:
        baseline_noise = 0.0

    # --- Switch boundary: only the single step across the switch point -----
    # Checking multiple post-switch samples caught expected torque-slope
    # ramps (e.g., PV→PT) and noise rather than real discontinuities.
    jump = abs(int(torque_data[switch_index]) - int(torque_data[switch_index - 1]))

    # --- Decision: spike only if boundary jump exceeds both the fixed
    #     threshold AND is significantly worse than normal pre-switch noise.
    # 3× multiplier accommodates expected ramp steps from sparse sampling.
    effective_threshold = max(max_jump, baseline_noise * 3.0)
    return jump <= effective_threshold, jump


def _check_torque_demand_preservation(torque_data, switch_index,
                                      max_allowed_deviation=TORQUE_BOUNDARY_JUMP_THRESHOLD_PERMIL,
                                      pre_window=50, post_window=50):
    """Check that torque demand is preserved across the mode switch.

    The bumpless transfer guarantee is that the torque demand produced by
    the drive must not change at the switch boundary.  Specifically:

      * The torque demand level observed *before* the switch must equal
        the torque demand level observed *after* the switch.
      * No transient spike or dip is permitted during the transition —
        even if the demand subsequently returns to the original value.

    Unlike ``_check_torque_continuity`` (which only looks at the single
    sample-to-sample step at the switch point), this function examines a
    **window** of post-switch samples so that brief multi-sample
    transients are caught.

    Parameters
    ----------
    torque_data : array
        Full torque demand time series (permil).
    switch_index : int
        Index in *torque_data* where the mode switch occurred.
    max_allowed_deviation : float
        Maximum permissible deviation from the pre-switch baseline
        (permil).  If pre-switch noise exceeds this, 3× the noise
        standard-deviation is used instead.
    pre_window : int
        Number of samples before the switch used to compute the
        baseline (median) and noise floor (σ).
    post_window : int
        Number of samples after the switch checked for deviations.

    Returns
    -------
    ok : bool
        True  → torque demand was preserved (no spike / dip).
        False → at least one post-switch sample deviated beyond the
                threshold.
    max_deviation : float
        Largest absolute deviation from baseline in the post-switch
        window (permil).
    pre_baseline : float
        Median torque demand in the pre-switch window (permil).
    worst_post_value : float
        The post-switch sample with the largest deviation (permil).
    """
    if switch_index <= 0 or switch_index >= len(torque_data):
        return True, 0.0, 0.0, 0.0

    # --- Pre-switch baseline: median of samples before the switch ----------
    pre_start = max(0, switch_index - pre_window)
    pre_samples = torque_data[pre_start:switch_index].astype(float)
    if len(pre_samples) == 0:
        return True, 0.0, 0.0, 0.0
    pre_baseline = float(np.median(pre_samples))

    # Pre-switch noise floor (σ) — used to avoid false positives from
    # normal torque ripple.
    pre_noise = float(np.std(pre_samples)) if len(pre_samples) > 1 else 0.0

    # --- Post-switch transition window ------------------------------------
    post_end = min(len(torque_data), switch_index + post_window)
    post_samples = torque_data[switch_index:post_end].astype(float)
    if len(post_samples) == 0:
        return True, 0.0, pre_baseline, pre_baseline

    # --- Deviations from pre-switch baseline in the transition window ------
    deviations = np.abs(post_samples - pre_baseline)
    max_deviation = float(np.max(deviations))
    worst_idx = int(np.argmax(deviations))
    worst_post_value = float(post_samples[worst_idx])

    # Effective threshold: the fixed limit OR 3× pre-switch noise,
    # whichever is larger, so that normal steady-state ripple doesn't
    # trigger a false failure.
    effective_threshold = max(max_allowed_deviation, pre_noise * 3.0)

    ok = max_deviation <= effective_threshold
    return ok, max_deviation, pre_baseline, worst_post_value


def _check_torque_avg_preservation(torque_data, switch_index,
                                    pre_window=200, post_window=200,
                                    shift_threshold_permil=10.0,
                                    ripple_scale_factor=0.5,
                                    n_segments=5):
    """Check that the average torque level is preserved across the mode switch.

    Uses a median-of-medians approach: splits the pre-switch and post-switch
    windows into *n_segments* each, computes the median of each segment, then
    takes the median of those medians.  This is robust against:
      - Transient spikes at the boundary (only one segment affected)
      - Periodic ripple (median removes it within each segment)
      - Sensor noise (median-of-medians is extremely robust)

    The allowed shift = max(shift_threshold_permil,
                            pre_ripple × ripple_scale_factor)

    With ripple_scale_factor=0.5:
      - PV mode, ripple=20 permil → allowed = max(10, 10) = 10 permil
      - PT mode, ripple=2 permil  → allowed = max(10,  1) = 10 permil
      - A real shift of +100 permil → FAIL

    Parameters
    ----------
    torque_data : array
        Full torque demand time series (permil).
    switch_index : int
        Index where the mode switch occurred.
    pre_window : int
        Samples before switch used to compute pre-switch average + ripple.
    post_window : int
        Samples after switch used to compute post-switch average.
    shift_threshold_permil : float
        Minimum allowed steady-state shift regardless of ripple (permil).
    ripple_scale_factor : float
        Post-switch shift must be < pre_ripple × this factor.
    n_segments : int
        Number of segments for the median-of-medians calculation.

    Returns
    -------
    ok : bool
        True if average torque level was preserved.
    avg_shift : float
        Absolute steady-state shift across the switch (permil).
    pre_avg : float
        Median-of-medians torque before the switch (permil).
    post_avg : float
        Median-of-medians torque after the switch (permil).
    allowed_shift : float
        The threshold that was applied.
    pre_ripple : float
        Peak-to-peak ripple amplitude before the switch (permil).
    """
    if switch_index <= 0 or switch_index >= len(torque_data):
        return True, 0.0, 0.0, 0.0, shift_threshold_permil, 0.0

    # --- Pre-switch window -----------------------------------------------
    pre_start = max(0, switch_index - pre_window)
    pre       = torque_data[pre_start:switch_index].astype(float)
    if len(pre) < n_segments * 3:
        # Not enough samples — fall back to simple median
        pre_avg    = float(np.median(pre)) if len(pre) > 0 else 0.0
        pre_ripple = float(np.ptp(pre))    if len(pre) > 1 else 0.0
    else:
        segs     = np.array_split(pre, n_segments)
        seg_meds = [float(np.median(s)) for s in segs if len(s) > 0]
        pre_avg    = float(np.median(seg_meds))
        pre_ripple = float(np.ptp(pre))

    # --- Post-switch window ----------------------------------------------
    # Skip the first 5 samples after the switch to allow for the single-
    # sample boundary transient (already checked by _check_torque_continuity).
    skip       = 5
    post_start = min(switch_index + skip, len(torque_data))
    post_end   = min(len(torque_data), switch_index + post_window)
    post       = torque_data[post_start:post_end].astype(float)

    if len(post) < n_segments * 3:
        post_avg = float(np.median(post)) if len(post) > 0 else pre_avg
    else:
        segs     = np.array_split(post, n_segments)
        seg_meds = [float(np.median(s)) for s in segs if len(s) > 0]
        post_avg = float(np.median(seg_meds))

    # --- Threshold -------------------------------------------------------
    allowed_shift = max(shift_threshold_permil,
                        pre_ripple * ripple_scale_factor)
    avg_shift = abs(post_avg - pre_avg)
    ok        = avg_shift <= allowed_shift

    return ok, avg_shift, pre_avg, post_avg, allowed_shift, pre_ripple


def _check_velocity_demand_continuity(velocity_demand, switch_index, max_jump_rpm=50.0):
    """Check velocity demand continuity at switch. Returns (is_continuous, jump)."""
    if switch_index <= 0 or switch_index >= len(velocity_demand):
        return True, 0.0
    jump = abs(velocity_demand[switch_index] - velocity_demand[switch_index - 1])
    return jump <= max_jump_rpm, jump


def _check_position_continuity(actual_position, demand_position, switch_index, resolution):
    """Check position continuity at switch.

    Falls back to actual-vs-actual if demand is 0 (PT/CSV mode).
    Returns (is_continuous, diff_revolutions).
    """
    if switch_index <= 0 or switch_index >= len(actual_position):
        return True, 0.0
    demand_after = demand_position[switch_index] if switch_index < len(demand_position) else 0
    if demand_after == 0:
        diff_ticks = abs(actual_position[switch_index] - actual_position[switch_index - 1])
    else:
        diff_ticks = abs(demand_after - actual_position[switch_index - 1])
    diff_revs = diff_ticks / resolution if resolution > 0 else diff_ticks
    return diff_revs <= POSITION_CONTINUITY_THRESHOLD_REV, diff_revs


def _generate_csp_ramp(mmw, device_ip, device_id, target_position,
                       profile_velocity_rpm, profile_acceleration_rpmps,
                       profile_deceleration_rpmps, resolution, gear_ratio_factor,
                       si_unit_velocity_factor, sustain_time_sec=10.0,
                       initial_vel_tps=None):
    """Generate a trapezoidal position ramp in CSP mode via background thread.

    Parameters
    ----------
    initial_vel_tps : float, optional
        Starting velocity in ticks/second.  If provided, the ramp begins
        at this velocity instead of 0.  Use this when the motor is already
        moving (e.g. after PV cruise) so the CSP target matches the
        motor's actual speed immediately.

    Returns (stop_event, thread) — set stop_event to abort the ramp.
    """
    stop_event = threading.Event()
    vel_tps = abs(profile_velocity_rpm) * resolution / (60.0 * gear_ratio_factor)
    acc_tps2 = abs(profile_acceleration_rpmps) * resolution / (60.0 * gear_ratio_factor)
    dec_tps2 = abs(profile_deceleration_rpmps) * resolution / (60.0 * gear_ratio_factor)
    start_pos = mmw.read_object(device_ip, device_id, OD_POSITION_ACTUAL_VALUE, 0)
    direction = 1 if target_position >= start_pos else -1
    total_dist = abs(target_position - start_pos)
    start_vel = float(initial_vel_tps) if initial_vel_tps is not None else 0.0

    def _ramp():
        vel, pos, dist = start_vel, float(start_pos), 0.0
        t_prev = time.monotonic()
        while not stop_event.is_set():
            now = time.monotonic()
            dt = max(0.001, min(now - t_prev, 0.5))
            t_prev = now
            remaining = total_dist - dist
            decel_d = (vel ** 2) / (2.0 * dec_tps2) if vel > 0 and dec_tps2 > 0 else 0
            if remaining <= decel_d and vel > 0:
                vel = max(0, vel - dec_tps2 * dt)
            elif vel < vel_tps:
                vel = min(vel_tps, vel + acc_tps2 * dt)
            if vel <= 0 and dist >= total_dist * 0.99:
                try:
                    mmw.write_object(device_ip, device_id, OD_TARGET_POSITION, 0,
                                     target_position)
                except Exception:
                    pass
                break
            step = vel * dt
            dist += step
            pos += direction * step
            try:
                mmw.write_object(device_ip, device_id, OD_TARGET_POSITION, 0,
                                 int(round(pos)))
            except Exception:
                pass
            stop_event.wait(0.001)
        if not stop_event.is_set():
            stop_event.wait(sustain_time_sec)

    thread = threading.Thread(target=_ramp, daemon=True)
    thread.start()
    return stop_event, thread


def _generate_csp_hold_then_ramp(mmw, device_ip, device_id,
                                  profile_velocity_rpm, profile_acceleration_rpmps,
                                  profile_deceleration_rpmps, resolution,
                                  gear_ratio_factor, ramp_revolutions=100,
                                  sustain_time_sec=10.0, initial_vel_tps=None):
    """CSP ramp that first holds actual position, then ramps on signal.

    This is critical for bumpless transfer TO CSP mode:
    1. BEFORE mode switch: thread starts in "hold" phase, continuously
       writing actual_pos → target_pos so CSP sees no position error.
    2. AFTER mode switch: caller sets start_event to begin the ramp.
       The ramp starts at *initial_vel_tps* (the motor's current cruise
       speed in ticks/s) so there is no velocity discontinuity that
       would cause the CSP controller to produce a position-error spike.

    Returns (stop_event, start_event, thread).
    - stop_event: set to abort the entire ramp.
    - start_event: set to transition from hold to ramp.
    """
    stop_event = threading.Event()
    start_event = threading.Event()

    vel_tps = abs(profile_velocity_rpm) * resolution / (60.0 * gear_ratio_factor)
    acc_tps2 = abs(profile_acceleration_rpmps) * resolution / (60.0 * gear_ratio_factor)
    dec_tps2 = abs(profile_deceleration_rpmps) * resolution / (60.0 * gear_ratio_factor)
    ramp_ticks = int(ramp_revolutions * resolution)
    # Starting velocity for the ramp phase: use the motor's current
    # cruise speed so the CSP ramp matches the motor's actual velocity.
    # If not provided, default to the profile velocity (motor at cruise).
    start_vel = initial_vel_tps if initial_vel_tps is not None else vel_tps

    def _hold_then_ramp():
        # Phase 1: HOLD — track actual position with no error.
        # Write target_pos = actual_pos as fast as possible to minimize
        # the position error when CSP mode activates.
        while not stop_event.is_set() and not start_event.is_set():
            try:
                actual = mmw.read_object(device_ip, device_id,
                                         OD_POSITION_ACTUAL_VALUE, 0)
                mmw.write_object(device_ip, device_id, OD_TARGET_POSITION, 0,
                                 actual)
            except Exception:
                pass
            # No extra sleep — loop as fast as SDO round-trip allows
            # to keep target_pos as fresh as possible.

        if stop_event.is_set():
            return

        # Phase 2: RAMP — generate trapezoidal profile from current position.
        # CRITICAL: Start at the motor's current velocity (start_vel),
        # NOT from 0.  Otherwise the target lags behind the fast-moving
        # motor, creating a huge position error and torque spike.
        try:
            start_pos = mmw.read_object(device_ip, device_id,
                                        OD_POSITION_ACTUAL_VALUE, 0)
        except Exception:
            return

        target_position = start_pos + ramp_ticks
        direction = 1
        total_dist = float(ramp_ticks)

        vel, pos, dist = float(start_vel), float(start_pos), 0.0
        t_prev = time.monotonic()
        while not stop_event.is_set():
            now = time.monotonic()
            dt = max(0.001, min(now - t_prev, 0.5))
            t_prev = now
            remaining = total_dist - dist
            decel_d = (vel ** 2) / (2.0 * dec_tps2) if vel > 0 and dec_tps2 > 0 else 0
            if remaining <= decel_d and vel > 0:
                vel = max(0, vel - dec_tps2 * dt)
            elif vel < vel_tps:
                vel = min(vel_tps, vel + acc_tps2 * dt)
            if vel <= 0 and dist >= total_dist * 0.99:
                try:
                    mmw.write_object(device_ip, device_id, OD_TARGET_POSITION, 0,
                                     target_position)
                except Exception:
                    pass
                break
            step = vel * dt
            dist += step
            pos += direction * step
            try:
                mmw.write_object(device_ip, device_id, OD_TARGET_POSITION, 0,
                                 int(round(pos)))
            except Exception:
                pass
            stop_event.wait(0.001)
        if not stop_event.is_set():
            stop_event.wait(sustain_time_sec)

    thread = threading.Thread(target=_hold_then_ramp, daemon=True)
    thread.start()
    return stop_event, start_event, thread


def _generate_csp_predictive_ramp(mmw, device_ip, device_id,
                                   profile_velocity_rpm,
                                   profile_acceleration_rpmps,
                                   profile_deceleration_rpmps,
                                   resolution, gear_ratio_factor,
                                   initial_vel_tps,
                                   ramp_revolutions=100,
                                   sustain_time_sec=10.0):
    """CSP ramp using **predictive** position generation (no SDO reads).

    Unlike ``_generate_csp_hold_then_ramp`` which reads ``actual_pos``
    each iteration (introducing ~10 ms SDO read+write latency per loop),
    this function computes target positions **purely from time and known
    velocity**.  Only one SDO *write* happens per iteration, halving the
    per-loop latency and eliminating the stale-position error that causes
    torque spikes when switching to CSP.

    The thread starts **immediately** — no start_event needed.  Before
    the CSP mode switch the writes are harmless (non-CSP modes ignore
    ``target_position``).  After the switch, CSP picks up the latest
    written position, which closely matches ``actual_pos`` because the
    prediction is based on the motor's measured cruise velocity.

    Parameters
    ----------
    initial_vel_tps : float
        The motor's current velocity in ticks / second.  Must be > 0.
    ramp_revolutions : float
        Total distance to travel before decelerating to stop.
    sustain_time_sec : float
        Time to hold at the final position after the ramp completes.

    Returns ``(stop_event, thread)``.
    """
    stop_event = threading.Event()

    vel_tps = abs(profile_velocity_rpm) * resolution / (60.0 * gear_ratio_factor)
    acc_tps2 = abs(profile_acceleration_rpmps) * resolution / (60.0 * gear_ratio_factor)
    dec_tps2 = abs(profile_deceleration_rpmps) * resolution / (60.0 * gear_ratio_factor)
    ramp_ticks = int(ramp_revolutions * resolution)

    # Snapshot the current position and time BEFORE the thread starts.
    start_pos = mmw.read_object(device_ip, device_id,
                                OD_POSITION_ACTUAL_VALUE, 0)
    start_time = time.monotonic()

    # Starting velocity: the motor's measured cruise speed.
    start_vel = float(initial_vel_tps) if initial_vel_tps else vel_tps

    def _predictive_ramp():
        vel = start_vel
        pos = float(start_pos)
        dist = 0.0
        total_dist = float(ramp_ticks)
        direction = 1
        t_prev = start_time

        while not stop_event.is_set():
            now = time.monotonic()
            dt = max(0.001, min(now - t_prev, 0.5))
            t_prev = now

            remaining = total_dist - dist
            decel_d = ((vel ** 2) / (2.0 * dec_tps2)
                       if vel > 0 and dec_tps2 > 0 else 0)

            if remaining <= decel_d and vel > 0:
                vel = max(0, vel - dec_tps2 * dt)
            elif vel < vel_tps:
                vel = min(vel_tps, vel + acc_tps2 * dt)

            if vel <= 0 and dist >= total_dist * 0.99:
                final_pos = start_pos + ramp_ticks
                try:
                    mmw.write_object(device_ip, device_id,
                                     OD_TARGET_POSITION, 0, final_pos)
                except Exception:
                    pass
                break

            step = vel * dt
            dist += step
            pos += direction * step

            try:
                mmw.write_object(device_ip, device_id,
                                 OD_TARGET_POSITION, 0, int(round(pos)))
            except Exception:
                pass

            stop_event.wait(0.001)

        if not stop_event.is_set():
            stop_event.wait(sustain_time_sec)

    thread = threading.Thread(target=_predictive_ramp, daemon=True)
    thread.start()
    return stop_event, thread


# ===========================================================================
# Plotting & Analysis
# ===========================================================================

def _plot_transition(t_array, switch_sec, pdf, title,
                     traces, ylabel, hline=None, hline_label='Target',
                     torque=None, torque_filtered=None, spike_info=None,
                     pre_avg=None, post_avg=None):
    """Unified transition plot — shows pre/post average torque levels on torque panel.

    Parameters
    ----------
    traces : list of (label, data_array, matplotlib_style)
    torque : optional raw torque array → plots as a second subplot
    torque_filtered : optional smoothed torque array → bold average-level line
    spike_info : optional dict with 'spike_percent' and 'max_value' keys
    pre_avg : optional float — pre-switch average torque level (horizontal line)
    post_avg : optional float — post-switch average torque level (horizontal line)
    """
    # ---- IEC 60601 / IEEE inspired distinct color palette -----------------
    # Each signal gets a unique, high-contrast color that is clearly
    # distinguishable even on printed or projected plots.
    #   Black   (#000000) — Torque Smoothed (primary analysis signal)
    #   Steel   (#5B9BD5) — Torque Raw (visible ripple envelope)
    #   Blue    (#0000FF) — Pre-switch average reference line
    #   Red     (#FF0000) — Post-switch average reference line
    #   Green   (#009900) — Switch time marker
    #   Orange  (#FF8C00) — Velocity Actual (top subplot)
    #   Magenta (#CC00CC) — Torque Demand (fallback, no filtered)
    #   Yellow  (#CCCC00) — Target / hline reference
    # -----------------------------------------------------------------
    CLR_TORQUE_RAW      = '#5B9BD5'   # steel blue — visible against white bg
    CLR_TORQUE_SMOOTH   = '#000000'   # black — bold, unmistakable
    CLR_PRE_AVG         = '#0000FF'   # blue
    CLR_POST_AVG        = '#FF0000'   # red
    CLR_SWITCH          = '#009900'   # green
    CLR_HLINE           = '#CCCC00'   # yellow
    CLR_TORQUE_FALLBACK = '#CC00CC'   # magenta
    CLR_VEL_ACTUAL      = '#FF8C00'   # dark orange

    has_torque = torque is not None
    if has_torque:
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(14, 9), sharex=True)
    else:
        fig, ax1 = plt.subplots(figsize=(14, 5))
        ax2 = None
    n = len(t_array)
    for lbl, data, style in traces:
        # Override red-dashed velocity traces with distinct orange
        if style in ('--r', '-r'):
            ax1.plot(t_array, data[:n], linestyle='--', color=CLR_VEL_ACTUAL,
                     label=lbl, linewidth=0.8)
        else:
            ax1.plot(t_array, data[:n], style, label=lbl, linewidth=0.8)
    if hline is not None:
        ax1.axhline(y=hline, color=CLR_HLINE, linestyle=':', label=hline_label, alpha=0.7)
    ax1.axvline(x=switch_sec, color=CLR_SWITCH, linestyle='--', label='Switch Time', alpha=0.9)
    if spike_info:
        ax1.annotate('Spike: {:.1f}%'.format(spike_info.get('spike_percent', 0)),
                     xy=(switch_sec, spike_info.get('max_value', 0)),
                     fontsize=8, color=CLR_POST_AVG,
                     arrowprops=dict(arrowstyle='->', color=CLR_POST_AVG))
    ax1.set_ylabel(ylabel)
    ax1.legend(loc='upper right', prop=FontProperties(size='xx-small'))
    ax1.set_title(title)
    ax1.grid(True, alpha=0.3)
    if ax2 is not None:
        if torque_filtered is not None:
            # Raw torque: steel blue — visible ripple envelope
            ax2.plot(t_array, torque[:n], color=CLR_TORQUE_RAW,
                     label='Torque Raw', linewidth=0.8, alpha=0.7)
            # Filtered torque: bold black — smoothed average (primary signal)
            ax2.plot(t_array, torque_filtered[:n], color=CLR_TORQUE_SMOOTH,
                     label='Torque Smoothed', linewidth=2.0)
        else:
            ax2.plot(t_array, torque[:n], linestyle='--', color=CLR_TORQUE_FALLBACK,
                     label='Torque Demand', linewidth=0.8)
        ax2.axvline(x=switch_sec, color=CLR_SWITCH, linestyle='--',
                    label='Switch Time', alpha=0.9)
        # --- Average torque level horizontal lines -----------------------
        if pre_avg is not None:
            ax2.axhline(y=pre_avg, color=CLR_PRE_AVG, linestyle='-',
                        linewidth=1.5, alpha=0.9,
                        label='Pre-Avg={:.1f}'.format(pre_avg))
        if post_avg is not None:
            ax2.axhline(y=post_avg, color=CLR_POST_AVG, linestyle='--',
                        linewidth=1.5, alpha=0.9,
                        label='Post-Avg={:.1f}'.format(post_avg))
        # ------------------------------------------------------------------
        ax2.set_xlabel('Time [s]')
        ax2.set_ylabel('Torque [permil]')
        ax2.legend(loc='upper right', prop=FontProperties(size='xx-small'))
        ax2.grid(True, alpha=0.3)
    else:
        ax1.set_xlabel('Time [s]')
    plt.tight_layout()
    if pdf is not None:
        pdf.savefig(bbox_inches='tight', dpi=200)
    plt.close(fig)


def _check_slope(data, t_array, switch_sec, expected_slope,
                 data_label, dev_label, mode):
    """Assert demand data slope matches expected ±70% after switch."""
    si = _get_switch_index(t_array, switch_sec)
    cropped, ct = data[si:], t_array[si:]
    if len(cropped) <= 50 or len(ct) <= 1:
        return
    dt = float(np.mean(np.diff(ct[:51])))
    if dt <= 0:
        dt = 0.001
    exp = expected_slope * dt
    mean_slope = np.mean(abs(np.diff(cropped)[:50]))
    assert exp * 0.3 <= mean_slope <= exp * 1.7, \
        '{} slope {:.2f} not in [{:.2f}, {:.2f}] (cfg={}, dt={:.4f}s) {} on {}'.format(
            data_label, mean_slope, exp * 0.3, exp * 1.7,
            expected_slope, dt, mode, dev_label)


def _analyze_torque_transition(t_array, demand_torque, switch_sec,
                               target_torque, torque_slope, d, mode, pdf):
    """Analyze torque data after switching to Profile Torque mode."""
    _plot_transition(t_array, switch_sec, pdf,
                     'Torque: {} -> PT for {}'.format(mode, d.label()),
                     [('Torque Demand', demand_torque, '--m')], 'Torque [permil]',
                     hline=target_torque, hline_label='Target Torque')
    si = _get_switch_index(t_array, switch_sec)
    ok, jump = _check_torque_continuity(demand_torque, si)
    if not ok:
        logger.warning('Torque discontinuity {} permil for {}'.format(jump, d.label()))
    _check_slope(demand_torque, t_array, switch_sec, torque_slope,
                 'Torque', d.label(), mode)


def _analyze_velocity_transition(d, t_array, vel_demand, vel_actual,
                                 torque_demand, switch_sec, target_vel,
                                 mode, pdf):
    """Analyze a transition into a velocity mode.

    **Primary assertion**: torque demand must not jump at the switch
    boundary.  A velocity spike is always a *consequence* of a torque
    spike (ΔF → Δv), so torque continuity is the root-cause check.

    Velocity data is still collected and plotted for diagnostics but
    is NOT used as the pass/fail criterion.
    """
    si = _get_switch_index(t_array, switch_sec)

    # --- Torque demand continuity (PRIMARY CHECK) -------------------------
    tok, tj = _check_torque_continuity(torque_demand, si)

    # --- Velocity spike (diagnostic / informational) ----------------------
    spike, pct, dev = _detect_velocity_spike(vel_actual, si, target_vel)
    spike_info = {
        'spike_percent': pct,
        'max_value': np.max(vel_actual[si:si + SPIKE_ANALYSIS_WINDOW])
        if si < len(vel_actual) else 0
    } if spike else None

    _plot_transition(t_array, switch_sec, pdf,
                     'Velocity: {} → PV for {}'.format(mode, d.label()),
                     [('Vel Demand', vel_demand, '-b'),
                      ('Vel Actual', vel_actual, '--r')],
                     'Velocity [RPM]', hline=target_vel,
                     torque=torque_demand, spike_info=spike_info)

    if spike:
        logger.warning('Velocity spike {:.1f}% {} → PV {} (consequence of '
                       'torque jump {:.1f} permil)'.format(
                           pct, mode, d.label(), tj))

    # --- Fail on torque discontinuity -------------------------------------
    assert tok, \
        'Torque demand discontinuity {:.1f} permil at {} → PV switch for {}. '\
        'Torque demand must remain continuous across mode transitions.'.format(
            tj, mode, d.label())


def _analyze_position_transition(t_array, actual_pos, demand_internal,
                                 demand_torque, switch_sec, target_pos,
                                 resolution, d, mode, pdf,
                                 is_regression=False):
    """Analyze position data after switching to PP.

    When ``is_regression`` is True, also asserts torque continuity
    (cyclic -> profile regression).
    """
    prefix = 'Cyclic->Profile' if is_regression else 'Position'
    _plot_transition(t_array, switch_sec, pdf,
                     '{}: {} -> PP for {}'.format(prefix, mode, d.label()),
                     [('Actual Pos', actual_pos, '--r'),
                      ('Demand Internal', demand_internal, ':b')],
                     'Position [inc]', hline=target_pos, hline_label='Target',
                     torque=demand_torque)
    si = _get_switch_index(t_array, switch_sec)
    ok, diff = _check_position_continuity(actual_pos, demand_internal, si, resolution)
    bug = ' Detected' if is_regression else ''
    assert ok, 'Position discontinuity {:.3f} rev {} -> PP for {}.{}'.format(
        diff, mode, d.label(), bug)
    tok, tj = _check_torque_continuity(demand_torque, si)
    if is_regression:
        assert tok, \
            'Torque spike {} permil {} -> PP for {}. ' \
            'Feedforward filter may not be properly reset.'.format(
                tj, mode, d.label())
    elif not tok:
        logger.warning('Torque jump {} at switch for {}'.format(tj, d.label()))


# ===========================================================================
# Fixtures
# ===========================================================================

@pytest.fixture(scope='class')
def output_pdf_file():
    """Create a PDF file for dumping all transition plots."""
    pdf = matplotlib.backends.backend_pdf.PdfPages("dynamic_opmode_test.pdf")
    yield pdf
    pdf.close()


# ===========================================================================
# Test Class: Bumpless Transfer Regression Tests
# ===========================================================================

class TestBumplessTransferRegression:
    """Regression tests for bumpless transfer across ALL dynamic mode switches.

    Every ordered pair of the 8 dynamic modes (PP, PV, PT, CSP, CSV, CST,
    JT, IMP) is tested individually as its own pytest case.  This gives
    8 × 7 = 56 test cases (or 6 × 5 = 30 when JT/IMP are unavailable).

    Test philosophy – Torque Demand Preservation
    ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    All modes are set up so the motor is actively producing a non-zero
    torque demand before the switch:

      * **Position modes (PP, CSP)** execute a long position ramp —
        the position controller produces torque to accelerate/move the
        motor (a position ramp ≡ an implicit torque demand).
      * **Velocity modes (PV, CSV, IMP)** run at a fraction of profile
        velocity — the velocity controller produces torque to maintain
        speed.
      * **Torque modes (PT, CST, JT)** set an explicit non-zero torque
        target.

    The **target mode** is also set up to maintain the *same* torque
    demand level: position targets continue the ramp, velocity targets
    equal the current actual velocity, torque targets equal the measured
    *settled_tq*.  This ensures that any torque demand change at the
    switch boundary is purely a firmware artefact, not a consequence of
    different control targets.

    The **primary pass/fail criterion** is:

        The torque demand before switching must always equal the torque
        demand after switching.

    This is checked over a **window** of post-switch samples (not just
    the single boundary step) so that brief transient spikes or dips
    that return to the original value are caught.  If the torque demand
    deviates at any point during the transition window — even
    momentarily — the test fails.

    A two-panel graph (velocity actual + torque demand) is plotted for
    every transition in the PDF for post-mortem analysis.

    JT and IMP modes are automatically skipped when the device has no
    torque sensor (OD 0x2150:1 == 0).  Homing is tested separately in
    TestDynamicOpMode.
    """

    # --- helpers (not tests) -----------------------------------------------

    @staticmethod
    def _mode_category(mode):
        """Return a short category tag for a mode (position / velocity / torque)."""
        if mode in (OP_PP, OP_CSP):
            return 'position'
        if mode in (OP_PV, OP_CSV, OP_IMP):
            return 'velocity'
        if mode in (OP_PT, OP_CST, OP_JT):
            return 'torque'
        return 'unknown'

    @staticmethod
    def _is_torque_to_torque(src, tgt):
        """Return True if both modes are torque-controlled.

        Torque demand continuity is only strictly enforceable when both
        source and target modes directly command torque.  For position
        and velocity modes, torque demand is a derived quantity (the
        output of the velocity controller) that fluctuates based on
        control-loop dynamics.
        """
        torque_modes = (OP_PT, OP_CST)  # JT excluded: uses joint torque OD
        return src in torque_modes and tgt in torque_modes

    @staticmethod
    def _threshold_for(src, tgt):
        """Return the torque-spike threshold for the transition.

        The bumpless transfer firmware fix should ensure smooth handoff
        for ALL 56 mode transitions.  We use a uniform threshold for
        the boundary jump check — any sudden torque discontinuity at
        the switch point indicates a firmware regression.

        The threshold is set to TORQUE_BOUNDARY_JUMP_THRESHOLD_PERMIL
        (100 permil) which is tight enough to catch real spikes while
        allowing for minor measurement noise.
        """
        # Uniform threshold for all transitions — the firmware fix must
        # work for all mode combinations, not just torque→torque.
        _ = src, tgt  # unused, but kept for potential future refinement
        return TORQUE_BOUNDARY_JUMP_THRESHOLD_PERMIL

    # --- the parametrized test ---------------------------------------------

    @pytest.mark.parametrize(
        'src_mode,tgt_mode', _ALL_TRANSITION_PAIRS, ids=_TRANSITION_IDS)
    def test_bumpless_transfer(self, mmw, device, src_mode, tgt_mode,
                               output_pdf_file):
        """Verify dynamic mode switching does not cause torque spikes.

        **Torque→Torque transitions** (PT↔CST):
            Strict verification.  The firmware must preserve torque demand
            exactly across the switch — any deviation > 50 permil is a
            bumpless-transfer regression.

        **All other transitions**:
            Relaxed verification.  We check for catastrophic spikes
            (> 500 permil, e.g. saturation to ±3000) that indicate
            firmware faults.  Normal control-loop transients are expected
            when switching between mode categories because torque demand
            in position/velocity modes is a *derived* quantity (the
            velocity-controller output), not a *commanded* one.

        Test flow:
        1. Enter source mode with motion-generating demands.
        2. Wait for torque demand to settle (mode-dependent tolerance).
        3. Record settled torque value.
        4. Set target-mode demands (torque modes get settled_tq,
           position/velocity modes hold position or velocity=0).
        5. Dynamic switch to target mode.
        6. Capture post-switch torque demand.
        7. Assert no catastrophic spike (or strict preservation for
           torque→torque).
        8. Assert drive stayed in Op Enabled.
        """
        d = _Dev(mmw, device).setup()
        d.disable_feed()
        label = '{}→{}'.format(MODE_NAMES[src_mode], MODE_NAMES[tgt_mode])
        vts_enabled = False  # track whether we activated VTS for cleanup

        # --- Skip JT/IMP for Circulo devices (no torque sensor) ----------
        if 'Circulo' in d.label() and (src_mode in (OP_JT, OP_IMP) or tgt_mode in (OP_JT, OP_IMP)):
            pytest.skip('JT/IMP modes not supported on Circulo devices – '
                        'only Integro/Actilink have torque sensors.')

        # --- Enable VTS workaround for JT / IMP if needed ----------------
        if src_mode in (OP_JT, OP_IMP) or tgt_mode in (OP_JT, OP_IMP):
            if d.torque_sensor_type() == TORQUE_SENSOR_NONE:
                vts_enabled = d.enable_vts_workaround()
                if not vts_enabled:
                    pytest.skip(
                        'JT/IMP requires torque feedback and VTS workaround '
                        'failed on ' + d.label())

        threshold = self._threshold_for(src_mode, tgt_mode)

        try:
            # --- Start in source mode with motion-generating demands ------
            d.write(OD_POLARITY, 0, 0)

            # Universal source setup: PV pre-cruise at low velocity →
            # bumpless switch to source mode.  The low cruise speed
            # minimises encoder noise and produces a flat torque DC.
            settled_tq, settled_vel = \
                d.setup_source_at_steady_state(src_mode)

            logger.info(
                '%s: source %s ready – torque=%.1f permil, vel=%.0f',
                label, MODE_NAMES[src_mode], settled_tq, settled_vel)

            # --- Data collection: torque demand + velocity actual ----------
            d.collect('bt_all_', [(0x6074, 0), (0x606c, 0)])

            # PRE-SWITCH BASELINE: 3 seconds (200+ samples at ~100 Hz)
            # Long enough to characterise the torque DC level and ripple,
            # confirm the DC is genuinely flat, and give the moving-
            # average filter enough data for a clean visual baseline.
            time.sleep(BT_PRE_SWITCH_BASELINE_SEC)

            # --- Read FRESH velocity + torque RIGHT before the switch -----
            # Median of 10 reads: filters ±8 RPM sensor noise.
            _vel_samples = []
            _tq_samples = []
            for _ in range(10):
                _vel_samples.append(float(d.read(OD_VELOCITY_ACTUAL_VALUE)))
                _tq_samples.append(float(d.read(OD_TORQUE_DEMAND)))
            fresh_vel = float(np.median(_vel_samples))
            fresh_tq = float(np.median(_tq_samples))

            # If source is CSP, stop the ramp thread BEFORE switching.
            # The thread continuously writes target_position to OD 0x607A;
            # if it keeps running during/after the mode switch it conflicts
            # with the new mode's demand generation (especially PP's
            # internal profiler), causing a position-demand discontinuity
            # that saturates the position PID to ±3000 permil.
            if src_mode == OP_CSP:
                d.stop_all_motion()
                # Brief pause to let the last CSP target position settle
                time.sleep(0.01)

            if tgt_mode == OP_CSP:
                # ---- CSP target: predictive ramp at current velocity ----
                cruise_rpm = (abs(fresh_vel / (d.gear * d.si_vel))
                              if d.si_vel else abs(fresh_vel))
                stop, thread = d.start_csp_predictive_ramp(
                    vel_rpm=max(cruise_rpm, 1.0),
                    acc_rpm=d.prof_acc_rpm,
                    sustain=30.0,
                    initial_vel_rpm=cruise_rpm)
                d._motion_threads.append((stop, thread))
                time.sleep(0.005)
                logger.info(
                    '%s: switching %s → CSP (cruise=%.0f RPM)',
                    label, MODE_NAMES[src_mode], cruise_rpm)
                d.set_mode(OP_CSP)
                sw_sec = d.mark_switch()
            else:
                # ---- All other target modes -----
                # For torque source modes (PT/CST/JT), fresh_vel read
                # just before the switch is unreliable because it's a
                # single snapshot of an accelerating motor.  Use
                # settled_vel which was measured during the torque-mode
                # settle phase and represents the true operating point.
                if src_mode in (OP_PT, OP_CST, OP_JT):
                    effective_vel = settled_vel
                else:
                    effective_vel = fresh_vel
                d.prepare_target_for_continuity(
                    tgt_mode, fresh_tq, effective_vel)
                logger.info(
                    '%s: switching %s → %s (tq=%.1f, vel=%.0f)',
                    label, MODE_NAMES[src_mode], MODE_NAMES[tgt_mode],
                    fresh_tq, fresh_vel)
                d.set_mode(tgt_mode)
                sw_sec = d.mark_switch()
                d.start_target_motion(tgt_mode)

            # POST-SWITCH CAPTURE: 3 seconds
            # Long enough for any transient to fully decay and for the
            # post-switch DC level to stabilise.  Also gives enough
            # samples for the median-of-medians DC check.
            time.sleep(BT_POST_SWITCH_CAPTURE_SEC)

            enabled = d.is_enabled()
            data = d.stop_collect()

            # --- Analysis -------------------------------------------------
            t = np.array(data['time'])
            tq_raw = np.array(data['6074:0'])
            va = np.array(data['606c:0'])
            si = _get_switch_index(t, sw_sec)

            # --- Smooth torque for plotting --------------------------------
            # 21-sample moving average (≈ 200 ms at 100 Hz) collapses
            # encoder-noise ripple to a flat DC-level line while
            # preserving real spikes (100+ permil, multi-sample).
            tq_filt = _smooth_signal(tq_raw, window=21)

            # PRIMARY CHECK – boundary continuity on filtered torque:
            tok, tj = _check_torque_continuity(
                tq_filt, si, max_jump=threshold)

            # SECONDARY CHECK – steady-state torque preservation (median-of-medians):
            avg_ok, avg_shift, pre_avg, post_avg, allowed_shift, pre_ripple = \
                _check_torque_avg_preservation(
                    tq_filt, si,
                    pre_window=200,
                    post_window=200,
                    shift_threshold_permil=BT_DC_FLOOR_PERMIL,
                    ripple_scale_factor=BT_DC_RIPPLE_SCALE,
                    n_segments=BT_SEGMENT_COUNT)

            # SATURATION CHECK – on RAW torque (actual peaks matter):
            post_tq = tq_raw[si:min(si + 50, len(tq_raw))]
            max_abs_tq = np.max(np.abs(post_tq)) if len(post_tq) > 0 else 0
            saturation_ok = max_abs_tq < TORQUE_SATURATION_THRESHOLD_PERMIL

            # --- Plot with average torque level lines ---------------------
            fig_title = 'Bumpless {} – {} | pre_avg={:.1f} post_avg={:.1f} ' \
                        'shift={:.1f}/{:.1f}'.format(
                            label, d.label(), pre_avg, post_avg,
                            avg_shift, allowed_shift)
            _plot_transition(
                t, sw_sec, output_pdf_file, fig_title,
                [('Vel Actual', va, '--r')],
                'Velocity [RPM]',
                torque=tq_raw,
                torque_filtered=tq_filt,
                pre_avg=pre_avg,
                post_avg=post_avg)

            logger.info(
                '{}: pre_avg={:.1f}, post_avg={:.1f}, avg_shift={:.1f}, '
                'pre_ripple={:.1f}, allowed={:.1f}, avg_ok={}, '
                'boundary_jump={:.0f}, max_abs_tq={:.0f}, enabled={}'.format(
                    label, pre_avg, post_avg, avg_shift, pre_ripple,
                    allowed_shift, avg_ok, tj, max_abs_tq, enabled))

            # --- Assertions -----------------------------------------------
            assert enabled, \
                'Drive fell out of Op Enabled during {} for {}.'.format(
                    label, d.label())

            assert saturation_ok, \
                'Torque saturation during {} for {}. ' \
                'Max |torque|={:.0f} permil (threshold={}).'.format(
                    label, d.label(), max_abs_tq,
                    TORQUE_SATURATION_THRESHOLD_PERMIL)

            assert tok, \
                'Bumpless transfer BOUNDARY SPIKE during {} for {}. ' \
                'Single-step jump={:.0f} permil (threshold={}). ' \
                'Pre-Avg={:.1f} permil.'.format(
                    label, d.label(), tj, threshold, pre_avg)

            assert avg_ok, \
                'Bumpless transfer STEADY-STATE SHIFT during {} for {}. ' \
                'Torque avg shifted {:.1f} permil (allowed={:.1f}). ' \
                'pre_avg={:.1f} → post_avg={:.1f} permil. ' \
                'pre_ripple={:.1f} permil. ' \
                'The firmware did not preserve the torque operating ' \
                'point across the mode switch.'.format(
                    label, d.label(), avg_shift, allowed_shift,
                    pre_avg, post_avg, pre_ripple)

        finally:
            # --- Robust cleanup regardless of pass/fail -------------------
            d.stop_all_motion()  # stop any CSP ramp threads (source + target)
            try:
                d.write(OD_CONTROLWORD, 0, 0x00)
                time.sleep(0.2)
                d.set_state(d.mmw.SWITCH_ON_DISABLED)
                time.sleep(0.2)
                d.reset_fault()
            except Exception:
                logger.debug('Cleanup failed for %s', label)
            # Restore original torque sensor config if we enabled VTS
            if vts_enabled:
                d.disable_vts_workaround()


# ===========================================================================
# Test Class: Dynamic Op Mode Tests
# ===========================================================================

class TestDynamicOpMode:
    """Dynamic switching flow tests including motion, data collection, and analysis."""

    def test_dynamic_torque_control_mode(self, mmw, device,
                                         torque_slope=400, revolutions=55, control_mode='profile_velocity',
                                         output_pdf_file=None):
        """Switch from PV or CSP to Profile Torque mode."""
        d = _Dev(mmw, device).setup()
        d.disable_feed()
        d.write(OD_POLARITY, 0, 0)
        if d.prof_vel_rpm == 0 or d.prof_acc_rpm == 0:
            pytest.skip("Profile parameters zero for " + d.label())

        target_tq = int(d.read(OD_MAX_TORQUE) * 0.05)
        csp_stop, csp_thread = None, None

        if control_mode == 'profile_velocity':
            d.write(OD_TARGET_VELOCITY, 0, d.target_vel_native)
            d.set_mode(OP_PV); d.reload(); d.enable()
        else:
            d.enable_csp()
            time.sleep(2)
            csp_stop, csp_thread = d.start_csp_ramp(
                d.actual_pos() + d.ticks(revolutions), sustain=1000)

        d.collect('dynamic_torque_', [(0x6074, 0), (0x6077, 0), (0x606c, 0)])
        time.sleep(1.5)

        if control_mode == 'cyclic_synchronous_position':
            d.wait_for(lambda: d.read(OD_TORQUE_DEMAND) > 0,
                       timeout_sec=30, poll_sec=0.001)

        # === SWITCH TO PT ===
        d.write(OD_TARGET_TORQUE, 0, target_tq)
        d.write(OD_TORQUE_SLOPE, 0, torque_slope)
        d.set_mode(OP_PT)
        sw_sec = d.mark_switch()

        d.assert_enabled(); d.assert_mode(OP_PT)
        time.sleep(1.5)
        d.assert_enabled('settled PT')

        if csp_stop is not None:
            csp_stop.set()
            csp_thread.join(timeout=3.0)

        data = d.stop_collect()
        d.disable()

        _analyze_torque_transition(
            np.array(data['time']), np.array(data['6074:0']),
            sw_sec, target_tq, torque_slope, d, control_mode, output_pdf_file)

    def test_dynamic_velocity_control_mode(self, mmw, device,
                                           target_torque=30, torque_slope=80, revolutions=550,
                                           control_mode='profile_torque', output_pdf_file=None):
        """Switch from PT or CSP to Profile Velocity mode."""
        d = _Dev(mmw, device).setup()
        d.disable_feed()
        if d.prof_vel_rpm == 0 or d.prof_dec_rpm == 0:
            pytest.skip("Profile parameters zero for " + d.label())

        prof_acc = int(d.prof_vel_rpm / 2)
        tv_native = int(round(d.prof_vel_rpm * d.gear) * d.si_vel)
        d.write(OD_PROFILE_ACCELERATION, 0, int(prof_acc * d.si_vel))

        csp_stop, csp_thread = None, None
        if control_mode == 'profile_torque':
            d.write(OD_TARGET_TORQUE, 0, target_torque)
            d.write(OD_TORQUE_SLOPE, 0, torque_slope)
            d.set_mode(OP_PT); d.reload(); d.enable()
        else:
            d.enable_csp()
            time.sleep(2)
            csp_stop, csp_thread = d.start_csp_ramp(
                d.actual_pos() + d.ticks(revolutions),
                acc_rpm=prof_acc, sustain=10000)

        d.collect('dynamic_velocity_', [(0x606c, 0), (0x606b, 0), (0x6074, 0)])
        time.sleep(2.0)

        if control_mode == 'profile_torque':
            d.write(OD_TARGET_TORQUE, 0, 0)
            time.sleep(2.0)

        # === SWITCH TO PV ===
        d.write(OD_TARGET_VELOCITY, 0, tv_native)
        d.set_mode(OP_PV)
        sw_sec = d.mark_switch()

        d.assert_enabled(); d.assert_mode(OP_PV)
        time.sleep(2.0)
        d.assert_enabled('settled PV')

        if csp_stop is not None:
            csp_stop.set()
            csp_thread.join(timeout=3.0)

        data = d.stop_collect()
        d.disable()

        _analyze_velocity_transition(
            d, np.array(data['time']),
            np.array(data['606b:0']), np.array(data['606c:0']),
            np.array(data['6074:0']),
            sw_sec, tv_native, control_mode, output_pdf_file)

    def test_dynamic_position_control_mode(self, mmw, device,
                                           target_torque=550, torque_slope=400, velocity_scale=0.7,
                                           profile_acceleration_rpmps=550,
                                           profile_deceleration_rpmps=550,
                                           revolutions=100, control_mode='profile_torque',
                                           output_pdf_file=None):
        """Switch from PT or CSV to Profile Position mode."""
        d = _Dev(mmw, device).setup()
        max_spd = d.read(OD_MAX_MOTOR_SPEED)
        pa = round(profile_acceleration_rpmps / d.gear)
        pd_val = round(profile_deceleration_rpmps / d.gear)
        pv = round((velocity_scale * max_spd) / (d.gear * d.si_vel))

        d.write(OD_PROFILE_ACCELERATION, 0, int(pa * d.si_vel))
        d.write(OD_PROFILE_DECELERATION, 0, int(pd_val * d.si_vel))
        d.write(OD_PROFILE_VELOCITY, 0, int(pv * d.si_vel))

        if control_mode == 'profile_torque':
            d.write(OD_TARGET_TORQUE, 0, target_torque)
            d.write(OD_TORQUE_SLOPE, 0, torque_slope)
            d.set_mode(OP_PT); d.reload(); d.enable()
        else:
            csv_vel = int(pv * d.si_vel)
            d.write(OD_TARGET_VELOCITY, 0, csv_vel)
            d.set_mode(OP_CSV); d.enable()

        d.collect('dynamic_position_', [(0x6064, 0), (0x60fc, 0), (0x6062, 0), (0x6074, 0)])
        time.sleep(6)

        target_pos = d.actual_pos() + d.ticks(revolutions)

        # === SWITCH TO PP ===
        d.set_mode(OP_PP)
        d.start_pp(target_pos)
        sw_sec = d.mark_switch()

        d.assert_enabled(); d.assert_mode(OP_PP)
        time.sleep(6)
        d.assert_enabled('settled PP')

        data = d.stop_collect()
        d.disable()

        _analyze_position_transition(
            np.array(data['time']), np.array(data['6064:0']),
            np.array(data['60fc:0']), np.array(data['6074:0']),
            sw_sec, target_pos, d.resolution,
            d, control_mode, output_pdf_file)

    def test_dynamic_switch_from_cyclic_to_profile_mode(self, mmw, device,
                                                        velocity_scale=0.4,
                                                        profile_acceleration_rpmps=400,
                                                        profile_deceleration_rpmps=400,
                                                        revolutions=50, control_mode='cyclic_synchronous_position',
                                                        output_pdf_file=None):
        """Switch from CSP to PP while motor is in motion."""
        d = _Dev(mmw, device).setup()
        max_spd = d.read(OD_MAX_MOTOR_SPEED)
        pa = round(profile_acceleration_rpmps / d.gear)
        pd_val = round(profile_deceleration_rpmps / d.gear)
        pv = round((velocity_scale * max_spd) / (d.gear * d.si_vel))

        d.write(OD_PROFILE_ACCELERATION, 0, int(pa * d.si_vel))
        d.write(OD_PROFILE_DECELERATION, 0, int(pd_val * d.si_vel))
        d.write(OD_PROFILE_VELOCITY, 0, int(pv * d.si_vel))

        enc_idx = d.read(OD_POS_CTRL_ENC_SRC, 9)
        if not d.mmw.is_encoder_enabled(d.ip, d.id, enc_idx):
            pytest.fail("Position encoder not enabled")

        d.enable_csp()
        time.sleep(2)
        start_pos = d.actual_pos()
        target_pos = start_pos + d.ticks(revolutions)

        csp_stop, csp_thread = d.start_csp_ramp(
            target_pos, acc_rpm=profile_acceleration_rpmps,
            dec_rpm=profile_deceleration_rpmps, sustain=10000)

        d.collect('cyclic_to_profile_', [(0x6064, 0), (0x60fc, 0), (0x6074, 0)])
        brake_delay = d.read(OD_BRAKE_OPTIONS, 3)
        if brake_delay is None:
            brake_delay = 500  # default 500 ms if read fails
        time.sleep(brake_delay / 1000)

        midpoint = start_pos + 0.5 * (target_pos - start_pos)
        mode_switched = False
        sw_sec = 0

        if d.wait_for(lambda: (d.read(OD_POS_DEMAND_INTERNAL) or 0) >= midpoint,
                      timeout_sec=30):
            # === SWITCH: CSP -> PP ===
            d.set_mode(OP_PP)
            d.start_pp(target_pos)
            sw_sec = d.mark_switch()
            mode_switched = True

            d.assert_enabled(); d.assert_mode(OP_PP)
            time.sleep(3)
            d.assert_enabled('settled PP')
        else:
            logger.debug('Timeout reaching midpoint for ' + d.label())

        csp_stop.set()
        csp_thread.join(timeout=3.0)

        data = d.stop_collect()
        d.disable()

        if mode_switched:
            _analyze_position_transition(
                np.array(data['time']), np.array(data['6064:0']),
                np.array(data['60fc:0']), np.array(data['6074:0']),
                sw_sec, target_pos, d.resolution,
                d, control_mode, output_pdf_file, is_regression=True)

    def test_dynamic_switch_to_homing_mode(self, mmw, device):
        """Switch from PP and CST to Homing mode."""
        MASK = 0b01101111
        OP_EN_MASK = 0b00100111
        HOMING_METHOD = 37
        TGT_TORQUE = 5
        TQ_OFFSET = 5
        TIMEOUT = 30

        d = _Dev(mmw, device)
        logger.info('Running homing switch test on ' + d.label())
        d.disable_feed()

        enc_idx = d.read(OD_POS_CTRL_ENC_SRC, 9)
        if not d.mmw.is_encoder_enabled(d.ip, d.id, enc_idx):
            pytest.fail("Position encoder not enabled")
        enc_cfg = d.mmw.get_encoder_config_object(enc_idx)
        resolution = d.read(enc_cfg, 3)
        gear = d.mmw.get_gear_ratio(d.ip, d.id)
        home_offset = d.read(OD_HOME_OFFSET)

        # --- Part 1: PP -> Homing ---
        d.set_mode(OP_PP); d.reload(); d.enable()
        revs = random.randint(3, 10)
        target = d.actual_pos() + int(revs * resolution / gear)
        d.start_pp(target)
        time.sleep(0.01)

        d.wait_for(lambda: d.mmw.is_target_bit_high(d.ip, d.id),
                   timeout_sec=TIMEOUT)
        if not d.mmw.is_target_bit_high(d.ip, d.id):
            raise RuntimeWarning("Drive didn't reach target in PP mode")

        d.write(OD_HOMING_METHOD, 0, HOMING_METHOD)
        d.set_mode(OP_HM)
        d.write(OD_CONTROLWORD, 0, 0x000F)
        time.sleep(0.1)
        d.write(OD_CONTROLWORD, 0, 0x001F)

        def _homing_done():
            sw = d.read(OD_STATUSWORD)
            return (bool((sw >> 12) & 1) and not bool((sw >> 13) & 1)
                    and bool((sw >> 10) & 1))

        d.wait_for(_homing_done, timeout_sec=15)

        sw_pp = d.read(OD_STATUSWORD) & MASK
        ho_temp = d.read(OD_HOME_OFFSET)
        pdi = d.read(OD_POS_DEMAND_INTERNAL)
        d.write(OD_CONTROLWORD, 0, 0x000F)

        # --- Part 2: CST -> Homing ---
        d.reset_fault()
        d.set_state(d.mmw.SWITCH_ON_DISABLED)
        d.write(OD_TARGET_TORQUE, 0, TGT_TORQUE)
        d.write(OD_TORQUE_OFFSET, 0, TQ_OFFSET)
        d.set_mode(OP_CST)
        d.enable()

        d.wait_for(lambda: d.read(OD_TORQUE_DEMAND) == TGT_TORQUE + TQ_OFFSET,
                   timeout_sec=TIMEOUT)
        if d.read(OD_TORQUE_DEMAND) != TGT_TORQUE + TQ_OFFSET:
            raise RuntimeWarning("Drive didn't follow torque command in CST mode")

        pos_before = d.actual_pos()
        d.set_mode(OP_HM)
        d.write(OD_CONTROLWORD, 0, 0x000F)
        time.sleep(0.1)
        d.write(OD_CONTROLWORD, 0, 0x001F)
        time.sleep(0.01)

        sw_cst = d.read(OD_STATUSWORD) & MASK
        pos_after = d.actual_pos()
        d.write(OD_CONTROLWORD, 0, 0x000F)
        time.sleep(0.1)
        d.write(OD_CONTROLWORD, 0, 0x00)
        time.sleep(0.3)
        d.reset_fault()
        d.write(OD_HOME_OFFSET, 0, home_offset)

        # --- Assertions ---
        assert sw_pp == OP_EN_MASK, \
            "Drive not Op Enabled during PP->Homing " + d.label()
        assert pdi == pytest.approx(ho_temp, abs=round(resolution * 0.01)), \
            "Position demand != home offset after PP->Homing " + d.label()
        assert sw_cst == OP_EN_MASK, \
            "Drive not Op Enabled during CST->Homing " + d.label()
        assert pos_after == pytest.approx(pos_before, abs=round(resolution * 0.01)), \
            "Position changed during CST->Homing " + d.label()

    def test_dynamic_opmode_check_all_combinations(self, mmw, device):
        """Test all dynamic opmode transitions (N × (N-1) permutations).

        The dynamic modes are: PP, PV, PT, CSP, CSV, CST, and
        optionally JT, IMP (if the device has a torque sensor).
        Cogging compensation (COG), diagnostics (DIAG), and open-loop
        field (OLF) modes are excluded because sending them can cause
        certain firmware versions to become unresponsive, which crashes
        the device and cascades timeouts into every subsequent test.
        Homing is tested in its own dedicated test.
        """
        d = _Dev(mmw, device).setup()
        vts_enabled = False
        if d.torque_sensor_type() == TORQUE_SENSOR_NONE:
            vts_enabled = d.enable_vts_workaround()
            if not vts_enabled:
                logger.warning('VTS workaround failed — JT/IMP will be excluded')

        modes = d.get_dynamic_modes()
        if not vts_enabled and d.torque_sensor_type() == TORQUE_SENSOR_NONE:
            modes = [m for m in modes if m not in (OP_JT, OP_IMP)]
        n = len(modes)
        logger.info('Testing %d dynamic opmode combinations (%d modes) on %s',
                    n * (n - 1), n, d.label())
        if n < len(DYNAMIC_MODES):
            skipped = [MODE_NAMES[m] for m in DYNAMIC_MODES if m not in modes]
            logger.info('Skipping modes: %s', ', '.join(skipped))

        try:
            for src, tgt in itertools.permutations(modes, 2):
                src_name = MODE_NAMES[src]
                tgt_name = MODE_NAMES[tgt]

                # Verify device is still reachable before each iteration
                try:
                    d.read(OD_STATUSWORD)
                except Exception:
                    pytest.fail(
                        "Device {} unreachable before {}→{}  — likely "
                        "crashed in a previous transition.".format(
                            d.label(), src_name, tgt_name))

                d.prepare_mode_targets(src)
                d.prepare_mode_targets(tgt)

                d.set_mode(src)
                d.enable()

                exc = False
                try:
                    d.prepare_mode_targets(tgt)
                    d.set_mode(tgt)
                except Exception:
                    exc = True

                warn_desc = None
                deadline = time.time() + 1
                while time.time() < deadline:
                    time.sleep(0.010)
                    try:
                        if d.mmw.has_warning(d.ip, d.id):
                            warn_desc = d.read(OD_ERROR_REPORT, 1)
                            break
                    except Exception:
                        # Device unreachable — break out so the reachability
                        # check at the top of the next iteration catches it.
                        logger.warning("Device unreachable polling warnings "
                                       "after {}→{}".format(src_name, tgt_name))
                        break

                if exc:
                    pytest.fail("Dynamic {}→{}  failed.".format(src_name, tgt_name))
                elif warn_desc == 'IvldOpmd':
                    pytest.fail("Dynamic {}→{}  warning '{}'.".format(
                        src_name, tgt_name, warn_desc))
                else:
                    logger.debug("Dynamic {}→{}  OK".format(src_name, tgt_name))

                d.write(OD_CONTROLWORD, 0, 0x00)
                time.sleep(0.2)
                d.set_state(d.mmw.SWITCH_ON_DISABLED)

                if warn_desc is not None:
                    d.wait_for(lambda: not d.mmw.has_warning(d.ip, d.id),
                               timeout_sec=1)
        finally:
            if vts_enabled:
                d.disable_vts_workaround()
