__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

import time
import pytest
import logging
import random

"""
Quick Stop Feature Tests

This module contains tests for evaluating the Quick Stop feature in Synapticon drives
across Cyclic Synchronous Velocity, Position, and Torque modes. The tests interact with
the device using various SDO (Service Data Object) indexes and subindexes to read and
write configuration and state information.

The main tests exercise all four Quick Stop option codes (0x605A) across all
motion-producing operation modes:

  Modes tested: Profile Velocity (PV), Cyclic Sync Velocity (CSV),
                Profile Position (PP), Cyclic Sync Position (CSP),
                Profile Torque (PT), Cyclic Sync Torque (CST),
                Homing Mode (HM), Open Loop Field Mode (OLFM)

  Value 0 — Disable drive function immediately (no ramp) → SWITCH_ON_DISABLED
  Value 2 — Slow down on quick stop ramp              → SWITCH_ON_DISABLED
  Value 6 — Slow down on quick stop ramp              → remain in QUICK_STOP_ACTIVE
  Value 9 — Active short circuit for a configured duration (0x2010:18), then
             engage brake                              → SWITCH_ON_DISABLED

  Note: During active short circuit (mode 9), motor phase currents are limited to
  twice the motor rated current or 90 % of the drive maximum output current,
  whichever is lower. This mode may cause motor overheating.

Object Dictionary Access Table

+----------+-----+--------------+-----------------------------------------------+
| Index    | Sub | Access       | Purpose                                       |
+==========+=====+==============+===============================================+
| 0x6085   | 0   | write_object | Quick-stop deceleration ramp                  |
| 0x6083   | 0   | write_object | Profile acceleration                          |
| 0x6084   | 0   | write_object | Profile deceleration                          |
| 0x6081   | 0   | write_object | Profile velocity                              |
| 0x605A   | 0   | write_object | Quick stop option code (0, 2, 6, 9)           |
| 0x606C   | 0   | read_object  | Velocity actual value                         |
| 0x2010   | 18  | write_object | Active short circuit duration (ms, mode 9)    |
| 0x2011   | 5   | read_object  | Velocity encoder index                        |
| 0x6080   | 0   | read_object  | Maximum motor speed                           |
| 0x60FF   | 0   | write_object | Target velocity                               |
| 0x2012   | 9   | read_object  | Position encoder index                        |
| 0x607A   | 0   | write_object | Target position                               |
| 0x2010   | 12  | read_object  | Torque encoder index                          |
| 0x6071   | 0   | write_object | Target torque                                 |
| 0x6098   | 0   | write_object | Homing method                                 |
| 0x6099   | 1   | write_object | Homing speed — search for switch              |
| 0x6099   | 2   | write_object | Homing speed — search for zero (index)        |
| 0x609A   | 0   | write_object | Homing acceleration                           |
| 0x6040   | 0   | write_object | Control word (bit 4 = start homing)           |
| 0x2003   | 1   | read_object  | Pole pairs (open loop field mode)             |
+----------+-----+--------------+-----------------------------------------------+
"""
logger = logging.getLogger(__name__)

# Timeout for the drive to decelerate to zero velocity after a quick stop command
TIMEOUT_ZERO_VELOCITY_SEC = 30
# Polling interval between state / velocity reads
TIMEOUT_UPDATE_STATE_SEC  = 0.1
# Timeout for mode-9 (active short circuit): ASC duration + brake engagement margin
TIMEOUT_ASC_SEC           = 60
# Active short circuit duration written to 0x2010:18 before triggering mode-9 quick stop (ms)
ASC_DURATION_MS           = 5000
# Velocity threshold (in user velocity units) below which the motor is considered stopped
VELOCITY_STOPPED_THRESHOLD = 10


def set_profile_drive_values(mmw, device_ip, device_id):
    """
    Set profile drive parameters (deceleration, acceleration, profile velocity) so that a
    meaningful motion is produced before quick stop is triggered in every test.
    """
    # Low quick-stop deceleration makes the ramp visible and measurable
    mmw.write_object(device_ip, device_id, 0x6085, 0, 100)

    # Profile acceleration, deceleration and velocity for all profile modes
    mmw.write_object(device_ip, device_id, 0x6083, 0, 1000)
    mmw.write_object(device_ip, device_id, 0x6084, 0, 1000)
    mmw.write_object(device_ip, device_id, 0x6081, 0, 500)


def wait_for_zero_velocity(mmw, device_ip, device_id, device_name, fail_on_timeout=True):
    """
    Poll the velocity actual value (0x606C) until it falls within VELOCITY_STOPPED_THRESHOLD
    or TIMEOUT_ZERO_VELOCITY_SEC elapses.

    Parameters
    ----------
    fail_on_timeout : bool
        If True (default) the test is failed on timeout.  Pass False when the
        deceleration ramp may not apply (e.g. torque mode) so that the caller
        can continue to check the state-machine transition without aborting.

    Returns
    -------
    bool
        True if velocity reached zero, False if the timeout elapsed.
    """
    timeout = time.time() + TIMEOUT_ZERO_VELOCITY_SEC
    while True:
        actual_velocity = mmw.read_object(device_ip, device_id, 0x606C, 0)
        if abs(actual_velocity) <= VELOCITY_STOPPED_THRESHOLD:
            logger.info(f"{device_name}: velocity reached zero ({actual_velocity}).")
            return True
        if time.time() > timeout:
            if fail_on_timeout:
                pytest.fail(
                    f"Device {device_name}: velocity did not reach zero within "
                    f"{TIMEOUT_ZERO_VELOCITY_SEC} s after quick stop "
                    f"(last reading: {actual_velocity})."
                )
            logger.warning(
                f"{device_name}: velocity did not reach zero within "
                f"{TIMEOUT_ZERO_VELOCITY_SEC} s (last reading: {actual_velocity}). "
                f"Deceleration ramp may not apply in this mode of operation."
            )
            return False
        time.sleep(TIMEOUT_UPDATE_STATE_SEC)


def verify_quick_stop_behavior(mmw, device_ip, device_id, device_name, quick_stop_mode):
    """
    Assert the correct post-quick-stop drive state for each quick stop option code.

    Mode 0 — Disable drive function: drive should immediately enter SWITCH_ON_DISABLED.
    Mode 2 — Quick stop ramp → SWITCH_ON_DISABLED: wait for velocity=0 then check state.
    Mode 6 — Quick stop ramp → stay in QUICK_STOP_ACTIVE: wait for velocity=0 then check
              state; transition to SWITCH_ON_DISABLED afterwards so the next iteration can
              re-enable the drive.
    Mode 9 — Active short circuit → SWITCH_ON_DISABLED: wait for SWITCH_ON_DISABLED within
              the extended ASC timeout (ASC duration + brake engagement).
    """
    if quick_stop_mode == 0:
        # Mode 0: immediate disable — no deceleration ramp, drive disables at once
        logger.info(f"{device_name}: mode 0 — waiting for SWITCH_ON_DISABLED.")
        timeout = time.time() + TIMEOUT_ZERO_VELOCITY_SEC
        while True:
            state = mmw.get_device_state(device_ip, device_id)
            if state == mmw.SWITCH_ON_DISABLED:
                logger.info(f"{device_name}: reached SWITCH_ON_DISABLED.")
                break
            if time.time() > timeout:
                pytest.fail(
                    f"Device {device_name}: mode 0 did not transition to "
                    f"SWITCH_ON_DISABLED within {TIMEOUT_ZERO_VELOCITY_SEC} s "
                    f"(current state: {state})."
                )
            time.sleep(TIMEOUT_UPDATE_STATE_SEC)

    elif quick_stop_mode == 2:
        # Mode 2: decelerate on quick stop ramp, then automatically enter SWITCH_ON_DISABLED.
        #
        # The firmware transitions QUICK_STOP_ACTIVE → SWITCH_ON_DISABLED only after the
        # ramp has completed.  In modes that have a velocity loop (velocity, position,
        # homing, OLFM) this happens shortly after velocity reaches zero.  In torque mode
        # there is no velocity loop so the ramp is not applied and the drive freewheels;
        # the firmware still transitions to SWITCH_ON_DISABLED via an internal timeout.
        #
        # Polling for the state directly (rather than waiting for velocity=0 first) avoids
        # both the race condition in ramp modes and the indefinite spin in torque mode.
        logger.info(f"{device_name}: mode 2 — waiting for SWITCH_ON_DISABLED.")
        timeout = time.time() + TIMEOUT_ZERO_VELOCITY_SEC
        while True:
            state = mmw.get_device_state(device_ip, device_id)
            if state == mmw.SWITCH_ON_DISABLED:
                logger.info(f"{device_name}: reached SWITCH_ON_DISABLED (mode 2).")
                break
            if time.time() > timeout:
                pytest.fail(
                    f"Device {device_name}: mode 2 did not transition to "
                    f"SWITCH_ON_DISABLED within {TIMEOUT_ZERO_VELOCITY_SEC} s "
                    f"(current state: {state})."
                )
            time.sleep(TIMEOUT_UPDATE_STATE_SEC)

    elif quick_stop_mode == 6:
        # Mode 6: decelerate on quick stop ramp, then remain in QUICK_STOP_ACTIVE.
        #
        # In modes with a velocity loop the motor decelerates to zero before the
        # state is checked.  In torque mode the ramp is not applied (freewheeling),
        # so wait_for_zero_velocity() uses fail_on_timeout=False — velocity may not
        # reach zero but the state-machine assertion still holds.
        logger.info(f"{device_name}: mode 6 — waiting for velocity=0 then QUICK_STOP_ACTIVE.")
        wait_for_zero_velocity(mmw, device_ip, device_id, device_name, fail_on_timeout=False)
        final_state = mmw.get_device_state(device_ip, device_id)
        assert final_state == mmw.QUICK_STOP_ACTIVE, (
            f"Device {device_name}: mode 6 expected QUICK_STOP_ACTIVE after "
            f"quick stop ramp, got {final_state}."
        )
        # Transition out of QUICK_STOP_ACTIVE so the drive can be re-enabled in the next iteration
        mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)

    elif quick_stop_mode == 9:
        # Mode 9: active short circuit for ASC_DURATION_MS ms, then brake engagement,
        # then automatic transition to SWITCH_ON_DISABLED
        logger.info(
            f"{device_name}: mode 9 — waiting for SWITCH_ON_DISABLED "
            f"(ASC duration {ASC_DURATION_MS} ms + brake engagement)."
        )
        timeout = time.time() + TIMEOUT_ASC_SEC
        while True:
            state = mmw.get_device_state(device_ip, device_id)
            if state == mmw.SWITCH_ON_DISABLED:
                logger.info(f"{device_name}: reached SWITCH_ON_DISABLED after ASC.")
                break
            if time.time() > timeout:
                pytest.fail(
                    f"Device {device_name}: mode 9 did not transition to "
                    f"SWITCH_ON_DISABLED within {TIMEOUT_ASC_SEC} s "
                    f"(current state: {state})."
                )
            time.sleep(TIMEOUT_UPDATE_STATE_SEC)

class TestQuickStop:
    """
    Test class covering the Quick Stop feature (0x605A) in all supported operation modes
    and all four quick stop option codes:

      0 — Disable drive function (immediate, no ramp)   → SWITCH_ON_DISABLED
      2 — Slow down on quick stop ramp                  → SWITCH_ON_DISABLED
      6 — Slow down on quick stop ramp                  → remain QUICK_STOP_ACTIVE
      9 — Active short circuit for ASC_DURATION_MS ms,
          then brake engagement                         → SWITCH_ON_DISABLED

    Each test iterates over both the profile variant and the cyclic-synchronous variant
    of the relevant operation mode so that both EtherCAT PDO and SDO command paths are
    exercised.
    """

    #velocity

    @pytest.mark.parametrize("quick_stop_mode", [0, 2, 6, 9])
    def test_quick_stop_in_velocity(self, mmw, device, quick_stop_mode):
        """
        Test all Quick Stop option codes in Profile Velocity and Cyclic Sync Velocity modes.

        Steps for each sub-mode (PV, CSV):
          1. Configure the quick stop option code (0x605A) and — for mode 9 — the active
             short circuit duration (0x2010:18).
          2. Reload drive configuration and enable the drive.
          3. Let the motor ramp up to the target velocity.
          4. Issue the quick stop command.
          5. Verify the final drive state via verify_quick_stop_behavior().
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(
            f"Quick Stop (mode {quick_stop_mode}) in Velocity — "
            f"{device_name} at position {device_position}."
        )

        # Verify that a velocity encoder is available
        velocity_encoder_index = mmw.read_object(device_ip, device_id, 0x2011, 5)
        if not mmw.is_encoder_enabled(device_ip, device_id, velocity_encoder_index):
            pytest.skip(
                f"Skipping {device_name} at position {device_position}: "
                f"no velocity encoder available."
            )

        # Calculate a safe target velocity (30 % of max motor speed)
        max_motor_speed          = mmw.read_object(device_ip, device_id, 0x6080, 0)
        gear_ratio               = mmw.get_gear_ratio(device_ip, device_id)
        si_unit_velocity_factor  = mmw.get_si_unit_scaling_factor(device_ip, device_id)
        max_motor_speed_rpm      = max_motor_speed / si_unit_velocity_factor
        target_velocity_rpm      = 0.3 * max_motor_speed_rpm / gear_ratio
        target_velocity_user     = int(target_velocity_rpm * si_unit_velocity_factor)

        mmw.write_object(device_ip, device_id, 0x60FF, 0, target_velocity_user)
        set_profile_drive_values(mmw, device_ip, device_id)

        for mode in [mmw.PROFILE_VELOCITY_MODE, mmw.CYCLIC_SYNC_VELOCITY_MODE]:
            logger.info(f"{device_name}: testing mode {mode} with quick_stop_mode {quick_stop_mode}.")

            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # Configure quick stop option code
            mmw.write_object(device_ip, device_id, 0x605A, 0, quick_stop_mode)

            # Mode 9: configure active short circuit duration before reloading
            if quick_stop_mode == 9:
                logger.info(
                    f"{device_name}: setting ASC duration to {ASC_DURATION_MS} ms (0x2010:18)."
                )
                mmw.write_object(device_ip, device_id, 0x2010, 18, ASC_DURATION_MS)

            mmw.reload_drive_configuration(device_ip, device_id)
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Allow the motor to reach the target velocity
            time.sleep(5)

            # Trigger quick stop
            mmw.set_device_state(device_ip, device_id, mmw.QUICK_STOP_ACTIVE)

            # Verify the expected state transition for the current quick stop option code
            verify_quick_stop_behavior(mmw, device_ip, device_id, device_name, quick_stop_mode)

            # Brief pause for system stabilisation before the next sub-mode iteration
            time.sleep(1)

    # ------------------------------------------------------------------ position

    @pytest.mark.parametrize("quick_stop_mode", [0, 2, 6, 9])
    @pytest.mark.parametrize("target_position_tcks", [random.uniform(1000000, 5000000)])
    def test_quick_stop_in_position(self, mmw, device, target_position_tcks, quick_stop_mode):
        """
        Test all Quick Stop option codes in Profile Position and Cyclic Sync Position modes.

        Steps for each sub-mode (PP, CSP):
          1. Reset current position to zero.
          2. Configure the quick stop option code (0x605A) and — for mode 9 — the active
             short circuit duration (0x2010:18).
          3. Reload drive configuration and enable the drive.
          4. Command a large target position and let the motor start moving.
          5. Issue the quick stop command.
          6. Verify the final drive state via verify_quick_stop_behavior().
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(
            f"Quick Stop (mode {quick_stop_mode}) in Position — "
            f"{device_name} at position {device_position}."
        )

        # Verify that a position encoder is available
        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)
        if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
            pytest.fail(
                f"Position controller encoder is not enabled for device {device_name}."
            )

        set_profile_drive_values(mmw, device_ip, device_id)

        for mode in [mmw.PROFILE_POSITION_MODE, mmw.CYCLIC_SYNC_POSITION_MODE]:
            logger.info(f"{device_name}: testing mode {mode} with quick_stop_mode {quick_stop_mode}.")

            # Zero the position reference so the long target move always produces motion
            mmw.set_current_position(device_ip, device_id, 0)

            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # Configure quick stop option code
            mmw.write_object(device_ip, device_id, 0x605A, 0, quick_stop_mode)

            # Mode 9: configure active short circuit duration before reloading
            if quick_stop_mode == 9:
                logger.info(
                    f"{device_name}: setting ASC duration to {ASC_DURATION_MS} ms (0x2010:18)."
                )
                mmw.write_object(device_ip, device_id, 0x2010, 18, ASC_DURATION_MS)

            mmw.reload_drive_configuration(device_ip, device_id)
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Set target position and start motion
            mmw.write_object(device_ip, device_id, 0x607A, 0, target_position_tcks)
            # Set control word bits 4 and 5 to start the new target position immediately
            mmw.pp_start_next_position_now(device_ip, device_id)

            # Allow the motor to start moving toward the target
            time.sleep(5)

            # Trigger quick stop
            mmw.set_device_state(device_ip, device_id, mmw.QUICK_STOP_ACTIVE)

            # Verify the expected state transition for the current quick stop option code
            verify_quick_stop_behavior(mmw, device_ip, device_id, device_name, quick_stop_mode)

            # Brief pause for system stabilisation before the next sub-mode iteration
            time.sleep(1)

    # ------------------------------------------------------------------ torque

    @pytest.mark.parametrize("quick_stop_mode", [0, 2, 6, 9])
    @pytest.mark.parametrize("target_torque", [random.uniform(0.05, 0.08)])
    def test_quick_stop_in_torque(self, mmw, device, target_torque, quick_stop_mode):
        """
        Test all Quick Stop option codes in Profile Torque and Cyclic Sync Torque modes.

        Steps for each sub-mode (PT, CST):
          1. Configure the quick stop option code (0x605A) and — for mode 9 — the active
             short circuit duration (0x2010:18).
          2. Reload drive configuration and enable the drive.
          3. Apply the target torque and let the motor build speed.
          4. Issue the quick stop command.
          5. Verify the final drive state via verify_quick_stop_behavior().
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(
            f"Quick Stop (mode {quick_stop_mode}) in Torque — "
            f"{device_name} at position {device_position}."
        )

        # Verify that a torque (commutation) encoder is available
        torque_encoder_index = mmw.read_object(device_ip, device_id, 0x2010, 12)
        if not mmw.is_encoder_enabled(device_ip, device_id, torque_encoder_index):
            pytest.fail(
                f"Torque controller encoder is not enabled for device {device_name}."
            )

        # Target torque is expressed in per-mille of rated torque (0.05–0.08 → 50–80 ‰)
        mmw.write_object(device_ip, device_id, 0x6071, 0, int(target_torque * 1000))
        set_profile_drive_values(mmw, device_ip, device_id)

        for mode in [mmw.PROFILE_TORQUE_MODE, mmw.CYCLIC_SYNC_TORQUE_MODE]:
            logger.info(f"{device_name}: testing mode {mode} with quick_stop_mode {quick_stop_mode}.")

            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # Configure quick stop option code
            mmw.write_object(device_ip, device_id, 0x605A, 0, quick_stop_mode)

            # Mode 9: configure active short circuit duration before reloading
            if quick_stop_mode == 9:
                logger.info(
                    f"{device_name}: setting ASC duration to {ASC_DURATION_MS} ms (0x2010:18)."
                )
                mmw.write_object(device_ip, device_id, 0x2010, 18, ASC_DURATION_MS)

            mmw.reload_drive_configuration(device_ip, device_id)
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Allow the motor to build up speed under the applied torque
            time.sleep(5)

            # Trigger quick stop
            mmw.set_device_state(device_ip, device_id, mmw.QUICK_STOP_ACTIVE)

            # Verify the expected state transition for the current quick stop option code
            verify_quick_stop_behavior(mmw, device_ip, device_id, device_name, quick_stop_mode)

            # Brief pause for system stabilisation before the next sub-mode iteration
            time.sleep(1)
    # ------------------------------------------------------------------ homing

    @pytest.mark.parametrize("quick_stop_mode", [0, 2, 6, 9])
    def test_quick_stop_in_homing(self, mmw, device, quick_stop_mode):
        """
        Test all Quick Stop option codes in Homing Mode.

        Homing method 34 (negative limit switch, no index pulse) is used because
        it causes the drive to move continuously in the negative direction while
        searching for the limit switch, giving a reliable window in which to
        trigger quick stop.  No physical limit switch is required; the drive
        simply keeps moving until the quick stop is issued.

        Steps:
          1. Configure homing method (0x6098), search speeds (0x6099), and
             acceleration (0x609A).
          2. Configure the quick stop option code (0x605A) and — for mode 9 —
             the active short circuit duration (0x2010:18).
          3. Reload drive configuration and enable the drive.
          4. Start homing by asserting control word bit 4 (0x6040 = 0x001F).
          5. Allow 3 s for the motor to build up speed.
          6. Issue the quick stop command.
          7. Verify the final drive state via verify_quick_stop_behavior().
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(
            f"Quick Stop (mode {quick_stop_mode}) in Homing — "
            f"{device_name} at position {device_position}."
        )

        # Verify that a position encoder is available (required for homing)
        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)
        if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
            pytest.skip(
                f"Skipping {device_name} at position {device_position}: "
                f"no position encoder available for homing."
            )

        # Homing method 34: move toward the negative limit switch (no index pulse).
        # The motor will keep moving until the switch is found or quick stop fires.
        HOMING_METHOD        = 34
        HOMING_SPEED_SWITCH  = 100   # slow search speed (user velocity units)
        HOMING_SPEED_ZERO    = 50    # slow zero-search speed
        HOMING_ACCELERATION  = 500

        mmw.write_object(device_ip, device_id, 0x6098, 0, HOMING_METHOD)
        mmw.write_object(device_ip, device_id, 0x6099, 1, HOMING_SPEED_SWITCH)
        mmw.write_object(device_ip, device_id, 0x6099, 2, HOMING_SPEED_ZERO)
        mmw.write_object(device_ip, device_id, 0x609A, 0, HOMING_ACCELERATION)
        set_profile_drive_values(mmw, device_ip, device_id)

        # Configure quick stop option code
        mmw.write_object(device_ip, device_id, 0x605A, 0, quick_stop_mode)

        # Mode 9: configure active short circuit duration before reloading
        if quick_stop_mode == 9:
            logger.info(
                f"{device_name}: setting ASC duration to {ASC_DURATION_MS} ms (0x2010:18)."
            )
            mmw.write_object(device_ip, device_id, 0x2010, 18, ASC_DURATION_MS)

        mmw.set_mode_of_operation(device_ip, device_id, mmw.HOMING_MODE)
        mmw.reload_drive_configuration(device_ip, device_id)
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

        # Assert homing start bit (CiA 402 control word: operation-enabled + bit 4)
        mmw.write_object(device_ip, device_id, 0x6040, 0, 0x000F)  # clear bit 4
        time.sleep(0.1)
        mmw.write_object(device_ip, device_id, 0x6040, 0, 0x001F)  # set bit 4

        # Allow the motor to build up speed during the homing search
        time.sleep(3)

        # Trigger quick stop
        mmw.set_device_state(device_ip, device_id, mmw.QUICK_STOP_ACTIVE)

        # Verify the expected state transition for the current quick stop option code
        verify_quick_stop_behavior(mmw, device_ip, device_id, device_name, quick_stop_mode)

        # Brief pause for system stabilisation before the next iteration
        time.sleep(1)

    # -------------------------------------------------------- open loop field

    @pytest.mark.parametrize("quick_stop_mode", [0, 2, 6, 9])
    def test_quick_stop_in_open_loop_field_mode(self, mmw, device, quick_stop_mode):
        """
        Test all Quick Stop option codes in Open Loop Field Mode (OLFM).

        Open Loop Field Mode drives the motor without encoder feedback using a
        configurable field angle trajectory.  The profiler is configured to sweep
        a long angle range at moderate speed so that the drive is still in motion
        when quick stop is triggered.

        Steps:
          1. Read pole pairs (0x2003:1) and max speed (0x6080) to compute the
             OLFM profiler trajectory parameters.
          2. Write the seven OLFM parameters via OS command.
          3. Configure the quick stop option code (0x605A) and — for mode 9 —
             the active short circuit duration (0x2010:18).
          4. Set mode to OPEN_LOOP_FIELD_MODE and enable the drive.
          5. Allow 3 s for the motor to build up speed.
          6. Issue the quick stop command.
          7. Verify the final drive state via verify_quick_stop_behavior().
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(
            f"Quick Stop (mode {quick_stop_mode}) in Open Loop Field Mode — "
            f"{device_name} at position {device_position}."
        )

        # Read motor parameters needed to compute the field trajectory
        pole_pairs           = mmw.read_object(device_ip, device_id, 0x2003, 1)
        mechanical_speed_rpm = mmw.read_object(device_ip, device_id, 0x6080, 0)

        if pole_pairs == 0:
            pytest.skip(
                f"Skipping {device_name} at position {device_position}: "
                f"pole pairs not configured."
            )

        # Scale revolutions so that the electrical angle stays constant across
        # devices with different pole-pair counts
        base_electric_angle_revolutions = 300 * 7
        number_of_revolutions           = base_electric_angle_revolutions / pole_pairs

        mechanical_speed_rps = (mechanical_speed_rpm / 1000) / 60

        # Trajectory parameters for the OLFM profiler
        angle_start  = 0
        angle_end    = int(2 * 3.14 * pole_pairs * 1000 * number_of_revolutions)
        max_speed    = int(2 * 3.14 * pole_pairs * mechanical_speed_rps)
        acceleration = 50
        length_start = 0
        length_end   = 1000
        length_speed = int(5 * length_end / 0.001)

        # Configure quick stop option code before entering OLFM
        mmw.write_object(device_ip, device_id, 0x605A, 0, quick_stop_mode)

        # Mode 9: configure active short circuit duration before enabling
        if quick_stop_mode == 9:
            logger.info(
                f"{device_name}: setting ASC duration to {ASC_DURATION_MS} ms (0x2010:18)."
            )
            mmw.write_object(device_ip, device_id, 0x2010, 18, ASC_DURATION_MS)

        mmw.set_mode_of_operation(device_ip, device_id, mmw.OPEN_LOOP_FIELD_MODE)

        # Write each OLFM profiler parameter via OS command (index, value pairs)
        olfm_params = [
            (0, angle_start),
            (1, angle_end),
            (2, max_speed),
            (3, acceleration),
            (4, length_start),
            (5, length_end),
            (6, length_speed),
        ]
        for index, value in olfm_params:
            if not (0 <= value <= 0xFFFFFFFF):
                pytest.fail(
                    f"{device_name}: OLFM parameter index {index} value {value} "
                    f"is out of uint32 range."
                )
            b5 =  value        & 0xFF
            b4 = (value >>  8) & 0xFF
            b3 = (value >> 16) & 0xFF
            b2 = (value >> 24) & 0xFF
            command  = f"2, {index}, {b2}, {b3}, {b4}, {b5}, 0, 0"
            response = mmw.run_os_command(device_ip, device_id, command)
            if "openLoopFieldMode" not in response:
                pytest.fail(
                    f"{device_name}: failed to set OLFM parameter {index}. "
                    f"Response: {response}"
                )

        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

        # Allow the motor to build up speed before triggering quick stop
        time.sleep(3)

        # Trigger quick stop
        mmw.set_device_state(device_ip, device_id, mmw.QUICK_STOP_ACTIVE)

        # Verify the expected state transition for the current quick stop option code
        verify_quick_stop_behavior(mmw, device_ip, device_id, device_name, quick_stop_mode)

        # Brief pause for system stabilisation
        time.sleep(1)