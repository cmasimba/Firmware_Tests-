__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2021, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""
Halt Bit Tests for Cyclic Synchronous Modes

This module contains tests for evaluating the behavior of the Halt bit (control word)
in Cyclic Synchronous Torque, Velocity, and Position modes on Synapticon drives.
The tests interact with the device using various SDO (Service Data Object) indexes
and subindexes to read and write configuration and state information.

The main test sets the device into each cyclic mode, commands a target value,
waits for the target to be reached, sets the Halt bit, and verifies the expected
motor response (stop, hold position, or hold torque) within a defined tolerance.

Object Dictionary Access Table

+----------+-----+--------------+-------------------------------------------------------------+
| Index    | Sub | Access       | Purpose                                                     |
+==========+=====+==============+=============================================================+
| 0x606C   | 0   | read_object  | Actual velocity                                             |
| 0x6074   | 0   | read_object  | Torque demand value (used to verify torque target in CST)   |
| 0x6041   | 0   | read_object  | Statusword (verify drive state after enabling)              |
| 0x6064   | 0   | read_object  | Actual position                                             |
| 0x6071   | 0   | read_object  | Target torque (read for comparison)                         |
| 0x60FF   | 0   | read_object  | Target velocity (read for comparison)                       |
| 0x60FC   | 0   | read_object  | Internal position (target position in position mode)        |
| 0x6040   | 0   | read_object  | Control word (read before setting Halt bit)                 |
| 0x6040   | 0   | write_object | Control word (write to set/clear Halt bit)                  |
| 0x6072   | 0   | read_object  | Max torque (used to calculate target torque)                |
| 0x6071   | 0   | write_object | Target torque (write target value)                          |
| 0x6080   | 0   | read_object  | Max motor speed (used to calculate target velocity)         |
| 0x60FF   | 0   | write_object | Target velocity (write target value)                        |
| 0x2012   | 9   | read_object  | Position encoder index (used for encoder config)            |
| <dynamic>| 3   | read_object  | Encoder resolution (object index from encoder config)        |
| 0x607A   | 0   | write_object | Target position (write target value)                        |
+----------+-----+--------------+-------------------------------------------------------------+
"""

import pytest
import logging
import time

# Set up a logger for the script
logger = logging.getLogger(__name__)

# Tolerance value
TOLERANCE = 0.01

def verify_halt_bit_function(mmw, device_ip, device_id, mode, target_torque, expected_position, timeout=15):
    """
    This function verifies the behavior of the Halt bit.
    The Halt bit is expected to work as follows:
        - In CYCLIC_SYNC_VELOCITY_MODE: The motor should stop when the velocity reaches 0.
        - In CYCLIC_SYNC_TORQUE_MODE: The motor will not stop. It will hold the current target torque.
        - In CYCLIC_SYNC_POSITION_MODE: The motor will hold the current target position.
    """

    # Start the timer to track the elapsed time for timeout logic
    start_time = time.time()

    while True:
        # Read the current velocity, torque demand, and position from the motor
        actual_velocity = mmw.read_object(device_ip, device_id, 0x606C, 0)
        torque_demand   = mmw.read_object(device_ip, device_id, 0x6074, 0)
        actual_position = mmw.read_object(device_ip, device_id, 0x6064, 0)

        # Depending on the mode, check if the motor has stopped or is holding the target state
        if mode == mmw.CYCLIC_SYNC_VELOCITY_MODE and actual_velocity == 0:
            break  # Motor has stopped in velocity mode (velocity reached 0)
        elif mode == mmw.CYCLIC_SYNC_TORQUE_MODE and abs(torque_demand - target_torque) <= target_torque * TOLERANCE:
            break  # Motor is holding the target torque demand (within 1% tolerance)
        elif mode == mmw.CYCLIC_SYNC_POSITION_MODE and abs(actual_position - expected_position) <= abs(expected_position * TOLERANCE):
            break  # Motor is holding the target position (within 1% tolerance)

        # Calculate elapsed time and check if it exceeds timeout
        elapsed_time = time.time() - start_time
        if elapsed_time > timeout:
            pytest.fail(f"Motor is still running while test timed out")  # Test fails if the motor hasn't stopped or held target within timeout

def wait_for_motor_to_reach_target(mmw, device_ip, device_id, mode, timeout=15):
    """
    This function waits for the motor to reach its target position, torque, or velocity depending on the mode.
    If the motor does not reach the target within the specified timeout, the test will fail.
    """
    internal_position = 0
    target_torque = 0

    # Start the timer for timeout logic
    start_time = time.time()

    while True:
        # If the mode is position control, wait for the target position
        if mode == mmw.CYCLIC_SYNC_POSITION_MODE:
            actual_position = mmw.read_object(device_ip, device_id, 0x6064, 0)
            internal_position = mmw.read_object(device_ip, device_id, 0x60FC, 0)

            tolerance = TOLERANCE * internal_position  # 1% tolerance on position
            if abs(actual_position - internal_position) <= abs(tolerance):
                break  # Motor has reached the target position

        # If the mode is torque control, wait for the torque demand to match the target
        elif mode == mmw.CYCLIC_SYNC_TORQUE_MODE:
            torque_demand = mmw.read_object(device_ip, device_id, 0x6074, 0)
            target_torque = mmw.read_object(device_ip, device_id, 0x6071, 0)

            tolerance = TOLERANCE * target_torque  # 1% tolerance on torque demand
            if abs(torque_demand - target_torque) <= tolerance:
                break  # Torque demand has reached the target torque

        # If the mode is velocity control, wait for the target velocity
        elif mode == mmw.CYCLIC_SYNC_VELOCITY_MODE:
            actual_velocity = mmw.read_object(device_ip, device_id, 0x606C, 0)
            target_velocity = mmw.read_object(device_ip, device_id, 0x60FF, 0)

            tolerance = TOLERANCE * target_velocity  # 1% tolerance on velocity
            if abs(actual_velocity - target_velocity) <= tolerance:
                break  # Motor has reached the target velocity

        # Check if the timeout has been exceeded
        elapsed_time = time.time() - start_time
        if elapsed_time > timeout:
            pytest.fail(f"Timeout While target value didn't reach")

    # Set bit 8 (Halt bit) of the control word to 1 to stop the motor
    mask = 1 << 8
    control_word = mmw.read_object(device_ip, device_id, 0x6040, 0) | mask
    mmw.write_object(device_ip, device_id, 0x6040, 0, control_word)

    # Wait for the motor to stop after setting the Halt bit, with a timeout of 60 seconds
    verify_halt_bit_function(mmw, device_ip, device_id, mode, target_torque, internal_position, timeout=60)

def set_motor_parameters(mmw, device_ip, device_id, mode, si_unit_factor, gear_ratio_factor):
    """
    This function sets the motor parameters depending on the mode (Torque, Velocity, or Position).
    It calculates and writes the appropriate target values to the device.
    """
    if mode == mmw.CYCLIC_SYNC_TORQUE_MODE:
        max_torque = mmw.read_object(device_ip, device_id, 0x6072, 0)
        target_torque = int(0.05 * max_torque)  # Set target torque to 5% of max torque
        mmw.write_object(device_ip, device_id, 0x6071, 0, target_torque)

    elif mode == mmw.CYCLIC_SYNC_VELOCITY_MODE:
        # Set the Max motor speed to 10% of the default value
        target_velocity_user = int(200 / gear_ratio_factor * si_unit_factor)
        mmw.write_object(device_ip, device_id, 0x60FF, 0, target_velocity_user)

    elif mode == mmw.CYCLIC_SYNC_POSITION_MODE:
        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)
        if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
            pytest.fail("Position controller encoder is not enabled")

        position_encoder_object = mmw.get_encoder_config_object(position_encoder_index)
        resolution = mmw.read_object(device_ip, device_id, position_encoder_object, 3)

        actual_position = mmw.read_object(device_ip, device_id, 0x6064, 0)
        target_position = actual_position + round(2 * resolution / gear_ratio_factor)

        mmw.write_object(device_ip, device_id, 0x607A, 0, target_position)

class TestHaltBitCyclicModes:
    """
    Test class to check the behavior of the Halt bit (Control Word) for different cyclic synchronization modes.
    This test ensures the Halt bit works correctly in Torque, Velocity, and Position modes.
    """

    def test_haltbit(self, mmw, device):
        """
        This test iterates over the devices in the device list, and for each device, it performs the Halt bit test
        in various cyclic synchronization modes (Torque, Velocity, Position).
        It checks that the motor stops after the Halt bit is set and the motor reaches the target value.
        """
        # Iterate through each device in the device list
        # Extract device information
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']

        # Log the start of the test for the device
        logger.info(f"Running Halt bit test on {device_name} at position {device_position}...")

        # List of modes to test
        modes = [mmw.CYCLIC_SYNC_TORQUE_MODE, mmw.CYCLIC_SYNC_VELOCITY_MODE, mmw.CYCLIC_SYNC_POSITION_MODE]

        for mode in modes:
            # Get the gear ratio and SI unit scaling factor for the motor
            gear_ratio_factor = mmw.get_gear_ratio(device_ip, device_id)
            si_unit_factor = mmw.get_si_unit_scaling_factor(device_ip, device_id)

            # Set motor parameters (target values for torque, velocity, or position)
            set_motor_parameters(mmw, device_ip, device_id, mode, si_unit_factor, gear_ratio_factor)

            # Set the operating mode to the current mode
            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # Enable motor operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Verify the drive actually transitioned to OPERATION_ENABLED
            actual_state = mmw.get_device_state(device_ip, device_id)
            assert actual_state == mmw.OPERATION_ENABLED, \
                f"Drive failed to reach OPERATION_ENABLED state (current state: {actual_state}). " \
                f"Check for active faults, STO input, or hardware issues on device {device_id}."

            # Wait for the motor to reach the target position, torque, or velocity
            wait_for_motor_to_reach_target(mmw, device_ip, device_id, mode)

            # Disable the motor after the test and clear the Halt bit
            mmw.write_object(device_ip, device_id, 0x6040, 0, 0)

            # Disable the motor operation after the test
            mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)

            logger.info(f"Halt Bit Phase {mode} Passed")
