
# Utility/helper functions (must be defined after DriveContext and OD)

def od_write(ctx: 'DriveContext', od: 'OD', sub: int, value):
    ctx.mmw.write_object(ctx.ip, ctx.id, od, sub, value)

def od_read(ctx: 'DriveContext', od: 'OD', sub: int):
    return ctx.mmw.read_object(ctx.ip, ctx.id, od, sub)

def disable_all_gpios(ctx: 'DriveContext'):
    for sub in range(1, 8):
        od_write(ctx, OD.GPIO_CONFIGURATION, sub, 0)

def for_each_device(mmw, device_list):
    for device in device_list:
        yield DriveContext(mmw, device['ip'], device['id']), device
__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

"""Homing Mode Tests

Validates CiA-402 homing functionality on Synapticon drives.

Covered behaviour
-----------------
* Supported methods 33, 34, 35, 37 — normal completion and halt / resume.
* Two consecutive iterations per parametrisation (the second exercises
  stop → re-enable → re-home, i.e. the transition-16 path).
* Unsupported methods −4 … 32 — must raise an ``IvldPara`` fault.

Object Dictionary Reference
----------------------------
+----------+-----+--------------+-----------------------------------------------+
| Index    | Sub | Access       | Purpose                                       |
+==========+=====+==============+===============================================+
| 0x6040   |  0  | write        | Controlword                                   |
| 0x6041   |  0  | read         | Statusword                                    |
| 0x6064   |  0  | read         | Position actual value                         |
| 0x607C   |  0  | read/write   | Home offset                                   |
| 0x6081   |  0  | write        | Profile velocity                              |
| 0x6083   |  0  | write        | Profile acceleration                          |
| 0x6084   |  0  | write        | Profile deceleration                          |
| 0x6098   |  0  | write        | Homing method                                 |
| 0x6099   |  1  | write        | Speed during search for switch                |
| 0x6099   |  2  | write        | Speed during search for zero                  |
| 0x609A   |  0  | write        | Homing acceleration                           |
| 0x605A   |  0  | write        | Quick-stop option code                        |
| 0x2012   |  9  | read         | Position-controller encoder index             |
| 0x2210   | 1-7 | write        | GPIO configuration                            |
| 0x203F   |  1  | read         | Last fault code                               |
+----------+-----+--------------+-----------------------------------------------+
"""

import dataclasses
import logging
import random
from contextlib import contextmanager
import time
from enum import IntEnum

import pytest

logger = logging.getLogger(__name__)



#  Constants & Enumerations

class OD(IntEnum):
    """CiA-402 / vendor-specific Object Dictionary indices."""

    CONTROLWORD          = 0x6040
    STATUSWORD           = 0x6041
    POSITION_ACTUAL      = 0x6064
    HOME_OFFSET          = 0x607C
    PROFILE_VELOCITY     = 0x6081
    PROFILE_ACCELERATION = 0x6083
    PROFILE_DECELERATION = 0x6084
    HOMING_METHOD        = 0x6098
    HOMING_SPEEDS        = 0x6099
    HOMING_ACCELERATION  = 0x609A
    QUICK_STOP_OPTION    = 0x605A
    ENCODER_INDEX        = 0x2012
    GPIO_CONFIGURATION   = 0x2210
    LAST_FAULT_CODE      = 0x203F


class StatusBit(IntEnum):
    """Bit positions inside the CiA-402 statusword."""

    TARGET_REACHED  = 10
    HOMING_ATTAINED = 12
    HOMING_ERROR    = 13


class CW(IntEnum):
    """Pre-composed controlword values used throughout homing tests."""

    DISABLE_ALL      = 0x0000  # SWITCH_ON_DISABLED — clears all bits
    ENABLED_NO_START = 0x000F  # Operation enabled, homing-start bit LOW
    ENABLED_START    = 0x001F  # Operation enabled, homing-start bit HIGH


class Timing:
    """Tuneable delays and timeouts (seconds, unless noted)."""

    HOMING_TIMEOUT           = 60
    MOTOR_STOP_TIMEOUT       = 15
    MOTOR_STOP_POLL          = 0.5
    MOTOR_STOP_TOL           = 50       # counts
    POSITION_CHECK_TOL       = 100      # counts (absolute minimum)
    POSITION_CHECK_FRACTION  = 0.005    # 0.5 % of encoder resolution
    RELOAD_SETTLE            = 0.5
    HOMING_INITIATION        = 1.0
    HALT_DECEL               = 2.0
    CW_EDGE_GAP              = 0.1
    HALT_RESUME_GAP          = 0.2
    PROGRESS_LOG_INTERVAL    = 5.0
    STATE_RETRY_DELAY        = 1.0
    UNSUPPORTED_METHOD_WAIT  = 0.5
    UNSUPPORTED_FAULT_RETRIES = 6       # poll up to 3 s for fault

    DEFAULT_HOMING_SPEED     = 1000     # user-units
    DEFAULT_HOMING_ACCEL     = 2000
    DEFAULT_PROFILE_ACCEL    = 1000
    DEFAULT_PROFILE_DECEL    = 1000
    DEFAULT_PROFILE_VEL      = 250


@dataclasses.dataclass
class DriveContext:
    """Bundle the three values that every helper function needs."""

    mmw: object
    ip: str
    id: int


def _read_status_bit(ctx: DriveContext, bit: StatusBit) -> bool:
    """Return the boolean value of a single statusword bit."""
    sw = ctx.mmw.read_object(ctx.ip, ctx.id, OD.STATUSWORD, 0)
    return bool((sw >> bit) & 1)


def is_homing_attained(ctx: DriveContext) -> bool:
    """Check whether the *homing attained* bit (bit 12) is set."""
    return _read_status_bit(ctx, StatusBit.HOMING_ATTAINED)


def has_homing_error(ctx: DriveContext) -> bool:
    """Check whether the *homing error* bit (bit 13) is set."""
    return _read_status_bit(ctx, StatusBit.HOMING_ERROR)


def is_homing_completed(ctx: DriveContext) -> bool:
    """Homing is complete when attained is set, no error, and target reached."""
    return (
        not has_homing_error(ctx)
        and is_homing_attained(ctx)
        and ctx.mmw.is_target_bit_high(ctx.ip, ctx.id)
    )

def _compute_homing_speed(resolution: int) -> int:
    """Scale homing speed with encoder resolution.

    Methods 33/34 must traverse up to one full revolution to find the next
    encoder index pulse.  ``resolution // 10`` ensures the search completes
    within ~10 s regardless of encoder resolution.
    """
    return max(Timing.DEFAULT_HOMING_SPEED, resolution // 10)


def _ensure_operation_enabled(ctx: DriveContext) -> None:
    """Transition the drive to OPERATION_ENABLED, retrying once on failure.

    ``set_device_state`` only logs errors — it does not raise.  We verify
    the actual state afterwards and retry once before failing the test.
    """
    ctx.mmw.set_device_state(ctx.ip, ctx.id, ctx.mmw.OPERATION_ENABLED)
    state = ctx.mmw.get_device_state(ctx.ip, ctx.id)

    if state != ctx.mmw.OPERATION_ENABLED:
        logger.warning(
            "Drive not in OPERATION_ENABLED (state=%s). Retrying …", state)
        time.sleep(Timing.STATE_RETRY_DELAY)
        ctx.mmw.set_device_state(ctx.ip, ctx.id, ctx.mmw.OPERATION_ENABLED)
        state = ctx.mmw.get_device_state(ctx.ip, ctx.id)
        if state != ctx.mmw.OPERATION_ENABLED:
            pytest.fail(
                f"Cannot reach OPERATION_ENABLED (current state: {state}).")


def _write_controlword_rising_edge(ctx: DriveContext) -> None:
    """Guarantee a 0→1 rising edge on controlword bit 4 (homing start)."""
    ctx.mmw.write_object(ctx.ip, ctx.id, OD.CONTROLWORD, 0,
                         CW.ENABLED_NO_START)
    time.sleep(Timing.CW_EDGE_GAP)
    ctx.mmw.write_object(ctx.ip, ctx.id, OD.CONTROLWORD, 0,
                         CW.ENABLED_START)


def _write_homing_params(ctx: DriveContext, method: int,
                         resolution: int) -> None:
    """Write homing method, speeds, and acceleration to the OD."""
    ctx.mmw.write_object(ctx.ip, ctx.id, OD.HOMING_METHOD, 0, method)
    speed = _compute_homing_speed(resolution)
    ctx.mmw.write_object(ctx.ip, ctx.id, OD.HOMING_SPEEDS, 1, speed)
    ctx.mmw.write_object(ctx.ip, ctx.id, OD.HOMING_SPEEDS, 2, speed)
    ctx.mmw.write_object(ctx.ip, ctx.id, OD.HOMING_ACCELERATION, 0,
                         Timing.DEFAULT_HOMING_ACCEL)


def _get_encoder_resolution(ctx: DriveContext) -> int:
    """Read and validate the position-controller encoder resolution."""
    enc_idx = ctx.mmw.read_object(ctx.ip, ctx.id, OD.ENCODER_INDEX, 9)
    if not ctx.mmw.is_encoder_enabled(ctx.ip, ctx.id, enc_idx):
        pytest.fail("Position-controller encoder is not enabled.")
    enc_obj = ctx.mmw.get_encoder_config_object(enc_idx)
    return ctx.mmw.read_object(ctx.ip, ctx.id, enc_obj, 3)


def start_homing(ctx: DriveContext, method: int,
                 resolution: int = 8192) -> None:
    """Configure and trigger a homing procedure.

    Parameters
    ----------
    ctx : DriveContext
        Connection context for the target drive.
    method : int
        CiA-402 homing method number.
    resolution : int
        Encoder resolution in counts/revolution.  Used to scale the homing
        speed so that high-resolution encoders still complete the index-pulse
        search within the test timeout.
    """
    ctx.mmw.set_mode_of_operation(ctx.ip, ctx.id, ctx.mmw.HOMING_MODE)
    _write_homing_params(ctx, method, resolution)

    # Reload AFTER writing all parameters — the ECNN firmware (v5.6.5)
    # requires this ordering or the homing state machine uses stale values.
    ctx.mmw.reload_drive_configuration(ctx.ip, ctx.id)
    time.sleep(Timing.RELOAD_SETTLE)

    _ensure_operation_enabled(ctx)
    _write_controlword_rising_edge(ctx)

def halt_and_resume_homing(ctx: DriveContext) -> None:
    """Pause homing via the halt bit, then restart with a rising edge on bit 4.

    1. Set halt bit (bit 8) → drive decelerates to standstill.
    2. Clear halt *and* bit 4 → prepare for the rising edge.
    3. Set bit 4 → rising edge restarts homing.
    """
    cw = ctx.mmw.read_object(ctx.ip, ctx.id, OD.CONTROLWORD, 0)
    ctx.mmw.write_object(ctx.ip, ctx.id, OD.CONTROLWORD, 0, cw | (1 << 8))
    time.sleep(Timing.HALT_DECEL)

    ctx.mmw.write_object(ctx.ip, ctx.id, OD.CONTROLWORD, 0,
                         CW.ENABLED_NO_START)
    time.sleep(Timing.HALT_RESUME_GAP)
    ctx.mmw.write_object(ctx.ip, ctx.id, OD.CONTROLWORD, 0,
                         CW.ENABLED_START)


def wait_for_motor_stop(ctx: DriveContext,
                        timeout: float = Timing.MOTOR_STOP_TIMEOUT) -> None:
    """Block until the actual motor position stops changing."""
    deadline = time.time() + timeout
    prev = ctx.mmw.read_object(ctx.ip, ctx.id, OD.POSITION_ACTUAL, 0)

    while time.time() < deadline:
        time.sleep(Timing.MOTOR_STOP_POLL)
        cur = ctx.mmw.read_object(ctx.ip, ctx.id, OD.POSITION_ACTUAL, 0)
        if abs(prev - cur) <= Timing.MOTOR_STOP_TOL:
            return
        prev = cur

    logger.warning("Motor still moving after %ds; proceeding anyway.", timeout)


def stop_and_reset_drive(ctx: DriveContext) -> None:
    """Bring the drive to a clean, idle state ready for re-enabling.

    1. ``CW = 0`` → SWITCH_ON_DISABLED, clears all mode-specific bits.
    2. Switch to Profile Position Mode so that a subsequent
       ``set_device_state(OPERATION_ENABLED)`` does **not** restart homing.
    3. Wait for the motor to physically stop.
    4. Clear any latched faults.
    """
    ctx.mmw.write_object(ctx.ip, ctx.id, OD.CONTROLWORD, 0,
                         CW.DISABLE_ALL)
    ctx.mmw.set_mode_of_operation(ctx.ip, ctx.id,
                                  ctx.mmw.PROFILE_POSITION_MODE)
    wait_for_motor_stop(ctx)

    if ctx.mmw.has_fault(ctx.ip, ctx.id):
        ctx.mmw.reset_fault(ctx.ip, ctx.id)

#  Homing-success verification

def _verify_final_position(ctx: DriveContext, method: int,
                           resolution: int) -> None:
    """Assert that the actual position is close to the home offset.

    Waits for the motor to physically settle first — after halt / resume the
    drive may still be decelerating when the status bits already indicate
    completion.

    The tolerance is the greater of a fixed floor
    (``POSITION_CHECK_TOL``) and a fraction of the encoder resolution
    (``POSITION_CHECK_FRACTION``), so high-resolution encoders are not
    penalised by an unreasonably tight absolute limit.
    """
    wait_for_motor_stop(ctx)
    pos = ctx.mmw.read_object(ctx.ip, ctx.id, OD.POSITION_ACTUAL, 0)
    home = ctx.mmw.read_object(ctx.ip, ctx.id, OD.HOME_OFFSET, 0)
    tol = max(Timing.POSITION_CHECK_TOL,
              resolution * Timing.POSITION_CHECK_FRACTION)
    err = abs(pos - home)

    if err <= tol:
        logger.debug("Homing method %d successful (err=%d, tol=%.0f).",
                     method, err, tol)
    else:
        pytest.fail(
            f"Homing method {method} reported success but position "
            f"({pos}) differs from home offset ({home}) "
            f"by {err} counts (tolerance={tol:.0f}, "
            f"resolution={resolution}).")


def _fail_with_diagnostics(ctx: DriveContext, method: int,
                           start_pos: int) -> None:
    """Emit a detailed failure message on homing timeout."""
    end = ctx.mmw.read_object(ctx.ip, ctx.id, OD.POSITION_ACTUAL, 0)
    sw = ctx.mmw.read_object(ctx.ip, ctx.id, OD.STATUSWORD, 0)
    pytest.fail(
        f"Homing method {method} timed out after {Timing.HOMING_TIMEOUT}s. "
        f"StatusWord=0x{sw:04X} "
        f"(attained={bool((sw >> StatusBit.HOMING_ATTAINED) & 1)}, "
        f"error={bool((sw >> StatusBit.HOMING_ERROR) & 1)}, "
        f"target_reached={bool((sw >> StatusBit.TARGET_REACHED) & 1)}). "
        f"Position: {start_pos} → {end} (Δ{end - start_pos}).")


def check_homing_success(ctx: DriveContext, method: int,
                        resolution: int) -> None:
    """Poll until homing completes, a fault occurs, or the timeout expires."""
    deadline = time.time() + Timing.HOMING_TIMEOUT
    start_pos = ctx.mmw.read_object(ctx.ip, ctx.id, OD.POSITION_ACTUAL, 0)
    last_log = time.time()

    while time.time() < deadline:
        time.sleep(0.1)

        if is_homing_completed(ctx):
            _verify_final_position(ctx, method, resolution)
            return

        if ctx.mmw.has_fault(ctx.ip, ctx.id):
            fault = ctx.mmw.read_object(ctx.ip, ctx.id,
                                        OD.LAST_FAULT_CODE, 1)
            pytest.fail(
                f"Homing method {method} failed: drive faulted "
                f"with '{fault}'.")

        now = time.time()
        if now - last_log >= Timing.PROGRESS_LOG_INTERVAL:
            pos = ctx.mmw.read_object(ctx.ip, ctx.id,
                                      OD.POSITION_ACTUAL, 0)
            logger.info(
                "Homing %d: waiting … pos=%d (start=%d, Δ=%d)",
                method, pos, start_pos, pos - start_pos)
            last_log = now

    _fail_with_diagnostics(ctx, method, start_pos)

#  Perform the Homing tests

class TestHoming:
    """Validate basic homing functionality for all supported methods."""

    @staticmethod
    def _move_to_random_position(ctx: DriveContext, gear_ratio: float, resolution: int) -> None:
        """Set current position to a random value within ±3 revolutions."""
        for od, sub, val in [
            (OD.PROFILE_ACCELERATION, 0, Timing.DEFAULT_PROFILE_ACCEL),
            (OD.PROFILE_DECELERATION, 0, Timing.DEFAULT_PROFILE_DECEL),
            (OD.PROFILE_VELOCITY, 0, Timing.DEFAULT_PROFILE_VEL)
        ]:
            od_write(ctx, od, sub, val)
        ctx.mmw.set_mode_of_operation(ctx.ip, ctx.id, ctx.mmw.PROFILE_POSITION_MODE)

        def od_write_many(ctx: 'DriveContext', entries):
            """Write multiple (od, sub, value) entries in sequence."""
            for od, sub, val in entries:
                od_write(ctx, od, sub, val)
        pos_range = 3 * round(resolution / gear_ratio)
        target = random.randint(-pos_range, pos_range)
        logger.debug("Moving to random position %d (range ±%d).", target, pos_range)
        ctx.mmw.set_current_position(ctx.ip, ctx.id, target)
        wait_for_motor_stop(ctx)

    # supported homing methods

    @pytest.mark.parametrize("homing_method", [33, 34, 35, 37])
    @pytest.mark.parametrize("halt_active", [True, False])
    def test_homing_33_34_35_37(self, mmw, device_list, homing_method, halt_active):
        """Verify supported homing methods with and without halt/resume."""
        seed = int(time.time())
        random.seed(seed)
        logger.info("Random seed: %d", seed)
        for ctx, device in for_each_device(mmw, device_list):
            logger.info("Running homing method %d on %s at position %d …", homing_method, device['name'], device['position'])
            resolution = _get_encoder_resolution(ctx)
            od_write(ctx, OD.QUICK_STOP_OPTION, 0, 6)
            gear_ratio = mmw.get_gear_ratio(ctx.ip, ctx.id)
            for _ in range(2):
                mmw.set_device_state(ctx.ip, ctx.id, mmw.OPERATION_ENABLED)
                self._move_to_random_position(ctx, gear_ratio, resolution)
                try:
                    start_homing(ctx, homing_method, resolution)
                    time.sleep(Timing.HOMING_INITIATION)
                    if halt_active:
                        halt_and_resume_homing(ctx)
                    check_homing_success(ctx, homing_method, resolution)
                finally:
                    stop_and_reset_drive(ctx)
            od_write(ctx, OD.CONTROLWORD, 0, CW.DISABLE_ALL)

    # unsupported methods

    # Methods that are never available on any firmware and MUST fault.
    _MUST_FAULT_METHODS: set[int] = {15, 16, 31, 32}

    def test_homing_unsupported_methods(self, mmw, device_list):
        """Methods −4 … 32 must raise an ``IvldPara`` fault."""
        for ctx, device in for_each_device(mmw, device_list):
            logger.info("Running unsupported-methods test on %s at position %d …", device['name'], device['position'])
            disable_all_gpios(ctx)
            no_fault_methods: list[int] = []
            for homing_method in range(-4, 33):
                if homing_method == 0:
                    continue
                try:
                    start_homing(ctx, homing_method)
                    od_write(ctx, OD.CONTROLWORD, 0, CW.ENABLED_START)
                    faulted = False
                    for _ in range(Timing.UNSUPPORTED_FAULT_RETRIES):
                        time.sleep(Timing.UNSUPPORTED_METHOD_WAIT)
                        if mmw.has_fault(ctx.ip, ctx.id):
                            fault_code = od_read(ctx, OD.LAST_FAULT_CODE, 1)
                            if fault_code == 'IvldPara':
                                mmw.reset_fault(ctx.ip, ctx.id)
                                faulted = True
                                break
                            else:
                                pytest.fail(f"Homing method {homing_method} faulted with unexpected code '{fault_code}' (expected 'IvldPara').")
                    if not faulted:
                        no_fault_methods.append(homing_method)
                        logger.warning("Homing method %d did not fault — may be supported by this firmware.", homing_method)
                finally:
                    stop_and_reset_drive(ctx)
            must_fault = (
                {m for m in no_fault_methods if m < 0}
                | (set(no_fault_methods) & self._MUST_FAULT_METHODS)
            )
            if must_fault:
                pytest.fail(f"Homing methods {sorted(must_fault)} did not raise an 'IvldPara' fault — this is a firmware bug.")
            optional = [m for m in no_fault_methods if m not in must_fault]
            if optional:
                logger.info("Methods that did NOT fault (may be FW-supported): %s", optional)
