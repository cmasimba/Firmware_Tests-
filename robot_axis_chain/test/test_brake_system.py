__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2020, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""
Module: test_brake_system

This module provides automated tests for verifying the brake system functionality of motor devices.

Test Coverage:
1. test_pull_voltage_fault     — Verifies 'BkHiPull' warning fires when pull voltage exceeds limit.
                                  Applicable to Clutch Style Brake and Pin Brake modes.
2. test_hold_voltage_fault     — Verifies 'BkHiHold' warning fires when hold voltage exceeds limit.
                                  Applicable to all brake modes (Manual, Clutch Style, Pin Brake).
3. test_brake_engage_stops_motion — Functional brake test: spins the motor in Profile Velocity
                                  Mode, engages the brake (CiA 402 Quick Stop), and confirms
                                  the motor decelerates to zero velocity within the allowed window.
                                  Only runs on devices that have a brake configured (0x2004:4 != 0).

Object Dictionary Access Table:
+----------+-----+----------------+------------------------------------------+
| Index    | Sub | Access         | Purpose                                  |
+==========+=====+================+==========================================+
| 0x2004   | 1   | read/write     | Pull brake voltage                       |
| 0x2004   | 2   | read/write     | Hold brake voltage                       |
| 0x2004   | 4   | read/write     | Brake mode (0=Manual,1=Clutch,2=Pin)     |
| 0x2004   | 10  | read/write     | Manual hold voltage                      |
| 0x203F   | 1   | read           | Error/warning description                |
| 0x6041   | 0   | read           | CiA 402 Statusword                       |
| 0x6040   | 0   | write          | CiA 402 Controlword                      |
| 0x606C   | 0   | read           | Velocity Actual Value (encoder units)    |
| 0x60FF   | 0   | write          | Target Velocity                          |
| 0x6060   | 0   | write          | Modes of Operation                       |
+----------+-----+----------------+------------------------------------------+

Usage:
- Run with pytest. Requires the mmw and device fixtures from conftest.py.
- test_brake_engage_stops_motion requires a brake-equipped device (0x2004:4 != 0).
  Devices without a brake configured are skipped automatically.

"""

import logging
import pytest
import time

logger = logging.getLogger(__name__)

# Velocity command used during the functional brake test (encoder units / s).
# Low enough to be safe; high enough to confirm measurable motion before braking.
BRAKE_TEST_VELOCITY         = 500    # inc/s — target velocity for velocity modes
BRAKE_TEST_TORQUE           = 200    # mNm   — small torque for torque modes
BRAKE_TEST_POSITION_OFFSET  = 50000  # inc   — initial position offset for position modes
BRAKE_TEST_POSITION_STEP    = 5000   # inc   — target advance per 50 ms update (~100k inc/s)
MOTION_RAMP_UP_S            = 1.0    # s     — time to allow motion to ramp up
# Maximum time allowed for velocity to reach zero after brake is engaged.
BRAKE_STOP_TIMEOUT_S   = 5.0
# Velocity threshold below which the motor is considered stopped (encoder units / s).
VELOCITY_STOPPED_THRESHOLD = 10
# High voltage value that exceeds the hardware brake limit — used for fault injection tests.
HIGH_VOLTAGE_VALUE     = 65535


class TestBrakeSystem:
    """
    Tests for the brake system functionality of SOMANET motor drives.

    Covers:
    - Over-voltage warning detection on pull and hold brake circuits.
    - Functional brake engagement: motor is spun up then braked, and the
      resulting deceleration to standstill is verified.
    """

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def set_brake_mode(self, mmw, device_ip, device_id, mode: int):
        """Write brake mode to 0x2004:4 and reload configuration."""
        mmw.write_object(device_ip, device_id, 0x2004, 4, mode)
        mmw.reload_drive_configuration(device_ip, device_id)
        time.sleep(1)

    # ------------------------------------------------------------------
    # Voltage fault tests
    # ------------------------------------------------------------------

    @pytest.mark.parametrize("mode_info", [
        (1, "Clutch Style Brake"),
        (2, "Pin Brake"),
    ], ids=["Clutch Style Brake", "Pin Brake"])
    def test_pull_voltage_fault(self, mmw, device, mode_info):
        """
        Set pull voltage above the hardware limit and verify 'BkHiPull' warning is raised.
        Applicable to Clutch Style Brake (mode 1) and Pin Brake (mode 2).

        Skipped automatically on devices that have no automated brake configured
        (0x2004:4 == 0), to prevent false-positive results caused by forcibly
        writing a brake mode on hardware that has no brake present.
        """
        mode, mode_name = mode_info
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        if not mmw.has_brake(device_ip, device_id):
            pytest.skip(
                f"No automated brake configured on {device_name} pos {device_position} "
                f"(0x2004:4 == 0). Skipping pull voltage fault test."
            )

        logger.info(f"[{device_name} pos {device_position}] Pull voltage fault test — mode: {mode_name}")

        self.set_brake_mode(mmw, device_ip, device_id, mode)

        mmw.write_object(device_ip, device_id, 0x2004, 1, HIGH_VOLTAGE_VALUE)
        mmw.reload_drive_configuration(device_ip, device_id)
        time.sleep(1)

        error_description = mmw.read_object(device_ip, device_id, 0x203F, 1)
        assert mmw.has_warning(device_ip, device_id) and error_description == "BkHiPull", (
            f"Expected 'BkHiPull' warning in mode '{mode_name}' on {device_name} pos {device_position}, "
            f"got '{error_description}'"
        )

        # Restore
        mmw.write_object(device_ip, device_id, 0x2004, 1, 0)
        mmw.reload_drive_configuration(device_ip, device_id)

    @pytest.mark.parametrize("mode_info", [
        (0, "Manual Voltage"),
        (1, "Clutch Style Brake"),
        (2, "Pin Brake"),
    ], ids=["Manual Voltage", "Clutch Style Brake", "Pin Brake"])
    def test_hold_voltage_fault(self, mmw, device, mode_info):
        """
        Set hold voltage above the hardware limit and verify 'BkHiHold' warning is raised.
        Applicable to all brake modes.

        Skipped automatically on devices that have no automated brake configured
        (0x2004:4 == 0), to prevent false-positive results on brakeless hardware.
        """
        mode, mode_name = mode_info
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        if not mmw.has_brake(device_ip, device_id):
            pytest.skip(
                f"No automated brake configured on {device_name} pos {device_position} "
                f"(0x2004:4 == 0). Skipping hold voltage fault test."
            )

        logger.info(f"[{device_name} pos {device_position}] Hold voltage fault test — mode: {mode_name}")

        self.set_brake_mode(mmw, device_ip, device_id, mode)

        if mode_name == "Manual Voltage":
            mmw.write_object(device_ip, device_id, 0x2004, 10, HIGH_VOLTAGE_VALUE)
            mmw.write_object(device_ip, device_id, 0x60FE, 1, 1)
        else:
            mmw.write_object(device_ip, device_id, 0x2004, 2, HIGH_VOLTAGE_VALUE)

        mmw.reload_drive_configuration(device_ip, device_id)
        time.sleep(1)

        error_description = mmw.read_object(device_ip, device_id, 0x203F, 1)
        assert mmw.has_warning(device_ip, device_id) and error_description == "BkHiHold", (
            f"Expected 'BkHiHold' warning in mode '{mode_name}' on {device_name} pos {device_position}, "
            f"got '{error_description}'"
        )

        # Restore
        if mode_name == "Manual Voltage":
            mmw.write_object(device_ip, device_id, 0x2004, 10, 0)
            mmw.write_object(device_ip, device_id, 0x60FE, 1, 0)
        else:
            mmw.write_object(device_ip, device_id, 0x2004, 2, 0)
        mmw.reload_drive_configuration(device_ip, device_id)

    # ------------------------------------------------------------------
    # Functional brake engagement test — all motion modes
    # ------------------------------------------------------------------

    # Each entry: (mode_value, mode_name, motion_type)
    # motion_type drives which OD entry is used to command motion:
    #   "velocity" → 0x60FF (Profile Velocity, Cyclic Sync Velocity)
    #   "torque"   → 0x6071 (Profile Torque, Cyclic Sync Torque)
    #   "position" → 0x607A (Profile Position, Cyclic Sync Position)
    MOTION_MODES = [
        (3,  "Profile Velocity Mode",      "velocity"),
        (9,  "Cyclic Sync Velocity Mode",  "velocity"),
        (4,  "Profile Torque Mode",        "torque"),
        (10, "Cyclic Sync Torque Mode",    "torque"),
        (1,  "Profile Position Mode",      "position"),
        (8,  "Cyclic Sync Position Mode",  "position"),
    ]

    @pytest.mark.parametrize("mode_info", MOTION_MODES,
                             ids=[m[1] for m in MOTION_MODES])
    def test_brake_engage_stops_motion(self, mmw, device, mode_info):
        """
        Functional test: verify the brake physically stops motor rotation in each
        motion-capable operation mode.

        Procedure for each mode:
        1. Skip if no brake is configured on this device (0x2004:4 == 0).
        2. Set the target mode of operation and enable the drive.
        3. Command motion using the mode-appropriate OD entry:
           - Velocity modes  → write BRAKE_TEST_VELOCITY to 0x60FF
           - Torque modes    → write BRAKE_TEST_TORQUE to 0x6071
           - Position modes  → write current_pos + BRAKE_TEST_POSITION_OFFSET to 0x607A
        4. Wait for the motor to reach measurable velocity (0x606C).
        5. Engage the brake: transition to Quick Stop Active.
        6. Assert velocity actual (0x606C) falls to zero within BRAKE_STOP_TIMEOUT_S.
        7. Restore the drive to a clean state before the next parametrized run.
        """
        mode_value, mode_name, motion_type = mode_info
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        # --- Skip if no brake is fitted ---
        if not mmw.has_brake(device_ip, device_id):
            pytest.skip(
                f"No brake configured on {device_name} pos {device_position} "
                f"(0x2004:4 == 0). Skipping."
            )

        logger.info(
            f"[{device_name} pos {device_position}] "
            f"Brake engagement test — mode: {mode_name}"
        )

        # --- Step 1: Configure and enable ---
        # Zero all motion targets before enabling to prevent unexpected movement
        mmw.write_object(device_ip, device_id, 0x60FF, 0, 0)   # target velocity
        mmw.write_object(device_ip, device_id, 0x6071, 0, 0)   # target torque

        mmw.set_mode_of_operation(device_ip, device_id, mode_value)
        mmw.reload_drive_configuration(device_ip, device_id)
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

        assert mmw.get_device_state(device_ip, device_id) == mmw.OPERATION_ENABLED, (
            f"{device_name} pos {device_position} failed to reach OPERATION_ENABLED "
            f"in {mode_name}."
        )

        # --- Step 2: Command motion (mode-specific) ---
        # For velocity/torque modes: write the target and sleep to let the
        # motor ramp up, then sample velocity once.
        # For position modes: a single target write is not sufficient —
        #   PP  — the motor reaches the target and decelerates before we sample.
        #   CSP — requires a continuous stream of advancing targets (cyclic master
        #         behaviour); a single write is treated as "go here, then stop".
        # Fix for position modes: stream advancing targets at ~20 Hz and poll
        # velocity on each iteration. Break as soon as velocity exceeds the
        # threshold so the brake is engaged while the motor is still in motion.
        velocity_before = None

        if motion_type == "velocity":
            mmw.write_object(device_ip, device_id, 0x60FF, 0, BRAKE_TEST_VELOCITY)
            time.sleep(MOTION_RAMP_UP_S)
            velocity_before = mmw.read_object(device_ip, device_id, 0x606C, 0)

        elif motion_type == "torque":
            mmw.write_object(device_ip, device_id, 0x6071, 0, BRAKE_TEST_TORQUE)
            time.sleep(MOTION_RAMP_UP_S)
            velocity_before = mmw.read_object(device_ip, device_id, 0x606C, 0)

        elif motion_type == "position":
            current_pos = mmw.read_object(device_ip, device_id, 0x6064, 0)

            if mode_value == 1:
                # Profile Position Mode: stream an advancing target.
                # The drive has its own trajectory generator, so incrementing
                # the target faster than it can arrive keeps the motor moving.
                target_pos = current_pos + BRAKE_TEST_POSITION_OFFSET
                mmw.write_object(device_ip, device_id, 0x607A, 0, target_pos)
                mmw.pp_start_next_position_now(device_ip, device_id)

                stream_deadline = time.time() + MOTION_RAMP_UP_S * 10  # 10 s max
                while time.time() < stream_deadline:
                    target_pos += BRAKE_TEST_POSITION_STEP
                    mmw.write_object(device_ip, device_id, 0x607A, 0, target_pos)
                    mmw.pp_start_next_position_now(device_ip, device_id)
                    time.sleep(0.05)  # ~20 Hz
                    velocity_before = mmw.read_object(device_ip, device_id, 0x606C, 0)
                    if abs(velocity_before) > VELOCITY_STOPPED_THRESHOLD:
                        break  # Motor confirmed moving — engage brake immediately
            else:
                # Cyclic Sync Position Mode: the drive's position controller
                # tracks whatever target is written each cycle. Streaming small
                # steps allows the controller to follow with near-zero following
                # error, so velocity stays at zero.
                # Fix: re-write a large constant offset ahead of the actual
                # position on every iteration. This sustains a large following
                # error and forces the velocity controller to drive the motor
                # at high speed regardless of how fast it moves.
                stream_deadline = time.time() + MOTION_RAMP_UP_S * 10  # 10 s max
                while time.time() < stream_deadline:
                    live_pos   = mmw.read_object(device_ip, device_id, 0x6064, 0)
                    target_pos = live_pos + BRAKE_TEST_POSITION_OFFSET
                    mmw.write_object(device_ip, device_id, 0x607A, 0, target_pos)
                    time.sleep(0.05)  # ~20 Hz
                    velocity_before = mmw.read_object(device_ip, device_id, 0x606C, 0)
                    if abs(velocity_before) > VELOCITY_STOPPED_THRESHOLD:
                        break  # Motor confirmed moving — engage brake immediately

        # --- Step 3: Confirm motor is actually moving ---
        logger.info(
            f"[{device_name} pos {device_position}] [{mode_name}] "
            f"Velocity before brake: {velocity_before}"
        )

        assert velocity_before is not None and abs(velocity_before) > VELOCITY_STOPPED_THRESHOLD, (
            f"Motor did not reach measurable velocity before brake engagement "
            f"in {mode_name} on {device_name} pos {device_position}. "
            f"Velocity actual = {velocity_before}. "
            f"Check encoder, drive enable, and motion command."
        )

        # --- Step 4: Engage brake via Quick Stop ---
        logger.info(
            f"[{device_name} pos {device_position}] [{mode_name}] "
            f"Engaging brake (Quick Stop)..."
        )
        mmw.set_device_state(device_ip, device_id, mmw.QUICK_STOP_ACTIVE)

        # --- Step 5: Confirm motor stops ---
        deadline = time.time() + BRAKE_STOP_TIMEOUT_S
        stopped  = False
        while time.time() < deadline:
            velocity_actual = mmw.read_object(device_ip, device_id, 0x606C, 0)
            if abs(velocity_actual) <= VELOCITY_STOPPED_THRESHOLD:
                stopped = True
                logger.info(
                    f"[{device_name} pos {device_position}] [{mode_name}] "
                    f"Motor stopped. Velocity actual = {velocity_actual}."
                )
                break
            time.sleep(0.05)

        assert stopped, (
            f"Brake did not stop motor within {BRAKE_STOP_TIMEOUT_S}s "
            f"in {mode_name} on {device_name} pos {device_position}. "
            f"Final velocity actual = "
            f"{mmw.read_object(device_ip, device_id, 0x606C, 0)}."
        )

        logger.info(
            f"[{device_name} pos {device_position}] [{mode_name}] "
            f"Brake engagement test PASSED."
        )

        # --- Restore ---
        mmw.write_object(device_ip, device_id, 0x60FF, 0, 0)
        mmw.write_object(device_ip, device_id, 0x6071, 0, 0)
        mmw.reload_drive_configuration(device_ip, device_id)
