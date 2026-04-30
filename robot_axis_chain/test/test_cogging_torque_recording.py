"""
Cogging torque recording tests implemented using the CurlTest framework.
"""

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2024, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import logging
import pytest
import matplotlib.pyplot as plt
import numpy as np
import time
from random import randint, choice
from enum import Enum, unique
from typing import Tuple

logger = logging.getLogger(__name__)
COGGING_TORQUE_FILENAME = 'cogging_torque.bin'


@unique
class CoggingRecordingState(Enum):
    NO_DATA = 0
    IN_PROGRESS = 1
    SAVING = 2
    DATA_EXISTS = 3


@unique
class CoggingRecordingEnabled(Enum):
    DISABLED = 0
    ENABLED = 1


@unique
class EncoderType(Enum):
    HALL_SENSOR = 1
    INCREMENTAL = 2
    A_FORMAT = 3
    BISS = 4
    REM_16MT = 5
    SSI = 7
    SINCOS = 9


def plot_collection_data(device_name, device_position, time_data, pos_data):
    """Plots the collected position data for a single device."""
    plt.figure(figsize=(12, 6))
    plt.plot(time_data, pos_data, '.-', label="Actual position")
    plt.legend()
    plt.title(f"Cogging Torque Movement for {device_name} (pos {device_position})")
    plt.ylabel(f"Position [ticks]")
    plt.xlabel("Time [ms]")
    plt.grid(True)
    plt.savefig(f'test_ctr_movement_{device_name}_pos{device_position}.png', bbox_inches='tight', dpi=250)
    plt.close()


def plot_torque_data(device_name, device_position, existing_cogging_torque_list, new_cogging_torque_list):
    """Plots the comparison of old and new cogging torque data."""
    cogging_torque_error_list = new_cogging_torque_list - existing_cogging_torque_list
    fig, axs = plt.subplots(3, figsize=(12, 9), sharex=True)
    fig.suptitle(f"Cogging Torque Data for {device_name} (pos {device_position})")

    axs[0].plot(range(len(existing_cogging_torque_list)), existing_cogging_torque_list, '.-', color='r',
                label="Initial recording")
    axs[0].set_ylabel("Torque")
    axs[0].legend(loc="upper right")
    axs[0].grid(True)

    axs[1].plot(range(len(new_cogging_torque_list)), new_cogging_torque_list, '.-', color='g',
                label="New recording")
    axs[1].set_ylabel("Torque")
    axs[1].legend(loc="upper right")
    axs[1].grid(True)

    axs[2].plot(range(len(cogging_torque_error_list)), cogging_torque_error_list, '.-', color='b',
                label="Recording error")
    axs[2].set_ylabel("Torque Error")
    axs[2].set_xlabel("Index")
    axs[2].legend(loc="upper right")
    axs[2].grid(True)

    plt.savefig(f"test_ctr_torque_{device_name}_pos{device_position}.png", bbox_inches='tight', dpi=250)
    plt.close()


def check_for_error(mmw, device_ip, device_id):
    """Checks if a fault has occurred on the device and resets it."""
    if mmw.has_fault(device_ip, device_id):
        error_description = mmw.error_report(device_ip, device_id)
        mmw.reset_fault(device_ip, device_id)
        return error_description
    return None


@pytest.fixture()
def cleanup(mmw, device):
    """
    Cleans up after a test by restoring the original cogging torque file
    if it was backed up. Other cleanup like fault reset and OD restore is
    handled by the global initialize_and_finalize_session fixture.
    """
    values = {}
    yield values
    logger.info(f"Cleaning up cogging torque file for device at position {device['position']}...")

    device_ip = device['ip']
    device_id = device['id']
    device_position = device['position']

    # Restore cogging torque file if it was backed up during the test
    if f"existing_cogging_torque_file_{device_position}" in values:
        mmw.set_device_file(device_ip, device_id, COGGING_TORQUE_FILENAME,
                            values[f"existing_cogging_torque_file_{device_position}"])
        # The global fixture will handle the final config reload.


class TestCoggingTorqueRecording:
    """
    Test suite for the cogging torque recording feature.
    This implementation uses the motion_master_wrapper from the CurlTest framework.
    """

    def test_ctr_turns(self, mmw, device, cleanup):
        """
        Executes cogging torque recording, checks that the number of turns is correct,
        and verifies the creation and content of the cogging_torque.bin file.
        """
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']
        logger.info(f"Running test_ctr_turns on {device_name} at position {device_position}...")

        # Get the position controller encoder resolution
        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)
        if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
            pytest.fail("Position controller encoder is not enabled")
        position_encoder_config_object = mmw.get_encoder_config_object(position_encoder_index)
        resolution = mmw.read_object(device_ip, device_id, position_encoder_config_object, 3)

        # Get range limits
        min_position_range_limit = mmw.read_object(device_ip, device_id, 0x607D, 1)
        max_position_range_limit = mmw.read_object(device_ip, device_id, 0x607D, 2)

        # Skip test if it can't run (e.g., gear ratio != 1 or Hall sensor used)
        motor_shaft_encoder_index, _ = mmw.get_encoder_indexes_by_frame(device_ip, device_id)
        encoder_config_object = mmw.get_encoder_config_object(motor_shaft_encoder_index)
        motor_shaft_encoder_type = mmw.read_object(device_ip, device_id, encoder_config_object, 2)
        if mmw.get_gear_ratio(device_ip, device_id) != 1 or motor_shaft_encoder_type == EncoderType.HALL_SENSOR.value:
            pytest.skip("Cogging torque recording can't run if position encoder is not in the motor shaft.")

        # Backup and remove existing cogging_torque.bin file
        file_list = mmw.get_device_files(device_ip, device_id)
        assert COGGING_TORQUE_FILENAME in file_list, f"File '{COGGING_TORQUE_FILENAME}' not found."
        existing_cogging_torque_file = mmw.get_device_file(device_ip, device_id, COGGING_TORQUE_FILENAME)
        cleanup[f"existing_cogging_torque_file_{device_position}"] = existing_cogging_torque_file
        mmw.delete_file(device_ip, device_id, COGGING_TORQUE_FILENAME)
        assert COGGING_TORQUE_FILENAME not in mmw.get_device_files(device_ip, device_id), "Failed to delete file."

        # Set current position to a random number
        mmw.set_current_position(device_ip, device_id, randint(-3 * resolution, 3 * resolution))

        # Set Software position limits
        mmw.write_object(device_ip, device_id, 0x607D, 1, round(min_position_range_limit / 2))
        mmw.write_object(device_ip, device_id, 0x607D, 2, max_position_range_limit)
        mmw.reload_drive_configuration(device_ip, device_id)

        # Start Cogging torque recording
        mmw.set_mode_of_operation(device_ip, device_id, mmw.COGGING_COMPENSATION_RECORDING_MODE)
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

        # Wait until state changes to IN_PROGRESS
        timeout = time.time() + 5
        while mmw.read_object(device_ip, device_id, 0x2008, 1) != CoggingRecordingState.IN_PROGRESS.value:
            time.sleep(0.01)
            if time.time() > timeout:
                error = check_for_error(mmw, device_ip, device_id)
                pytest.fail(f"Cogging torque state didn't change to 'In progress'. Error: {error}")

        logger.info("Cogging torque recording procedure has started.")

        # Poll for data while waiting for the procedure to finish
        timeout = time.time() + 240
        start_time = time.time()
        time_data, pos_data = [], []
        while mmw.read_object(device_ip, device_id, 0x2008, 1) != CoggingRecordingState.DATA_EXISTS.value:
            pos_data.append(mmw.read_object(device_ip, device_id, 0x6064, 0))
            time_data.append((time.time() - start_time) * 1000)
            time.sleep(0.010)
            error = check_for_error(mmw, device_ip, device_id)
            if error:
                pytest.fail(f"Error '{error}' raised during recording.")
            if time.time() > timeout:
                pytest.fail("Cogging torque recording procedure timed out.")

        logger.info("Cogging torque recording procedure has finished successfully.")
        mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)
        time.sleep(1)

        # --- Verification ---
        # Verify new cogging torque file
        file_list = mmw.get_device_files(device_ip, device_id)
        assert COGGING_TORQUE_FILENAME in file_list, f"File '{COGGING_TORQUE_FILENAME}' was not created."
        new_cogging_torque_file = mmw.get_device_file(device_ip, device_id, COGGING_TORQUE_FILENAME)

        # Compare new and old files
        existing_cogging_torque_list = np.frombuffer(existing_cogging_torque_file, dtype=np.int16)
        new_cogging_torque_list = np.frombuffer(new_cogging_torque_file, dtype=np.int16)
        assert len(existing_cogging_torque_list) == len(new_cogging_torque_list), "Cogging torque files have different lengths."

        plot_torque_data(device_name, device_position, existing_cogging_torque_list, new_cogging_torque_list)
        cogging_torque_error_list = new_cogging_torque_list - existing_cogging_torque_list
        allowed_error = 10
        assert (abs(cogging_torque_error_list) <= allowed_error).any(), f"Recording error is bigger than {allowed_error}."

        # Verify movement profile
        plot_collection_data(device_name, device_position, time_data, pos_data)
        np_position_list = np.array(pos_data)
        # Detect initial direction from the first ~20 samples only.
        # At ~70 ms/sample this covers ~1.4 s — safely within the initial
        # approach phase before any turnaround.  Using 500 samples (as
        # before) spans ~35 s, which includes the first turnaround and
        # part of the recording pass, causing the mean gradient to flip
        # sign and misidentify the direction.
        n_dir = min(20, len(np_position_list) - 1)
        direction = np.sign(np.mean(np.gradient(np_position_list[:n_dir])))

        sub_lists = 5
        if np_position_list.size % sub_lists > 0:
            np_position_list = np_position_list[:-(np_position_list.size % sub_lists)]
        split_list = np.split(np_position_list, sub_lists)

        local_maxima = [a.max() for a in split_list]
        local_minima = [a.min() for a in split_list]

        # Use actual first/last recorded samples for start/end comparison,
        # since the 5-way split extrema may not align with the true
        # start/end positions due to unequal phase durations.
        start_position = np.array(pos_data)[0]
        end_position = np.array(pos_data)[-1]

        if direction == -1:
            first_turn, second_turn, third_turn = local_minima[1], local_maxima[2], local_minima[3]
        else:
            first_turn, second_turn, third_turn = local_maxima[1], local_minima[2], local_maxima[3]

        # 1. Check first turn (1.2 to 2.2 turns)
        ticks_diff = abs(first_turn - start_position)
        expected_ticks = ((1.2 * resolution * 0.9) + (2.2 * resolution * 1.1)) / 2
        tolerance = expected_ticks - round(1.2 * resolution * 0.9)
        assert ticks_diff == pytest.approx(expected_ticks, abs=tolerance), f"First movement was {ticks_diff / resolution:.2f} turns, expected 1.2-2.2."

        # 2. Check second turn (1.4 turns)
        expected_ticks = 1.4 * resolution
        ticks_diff = abs(second_turn - first_turn)
        assert ticks_diff == pytest.approx(expected_ticks, rel=0.1), f"Second movement was {ticks_diff / resolution:.2f} turns, expected 1.4."

        # 3. Check third turn (1.4 turns)
        ticks_diff = abs(third_turn - second_turn)
        assert ticks_diff == pytest.approx(expected_ticks, rel=0.1), f"Third movement was {ticks_diff / resolution:.2f} turns, expected 1.4."

        # 4. Check fourth turn (1.2 to 2.2 turns)
        ticks_diff = abs(end_position - third_turn)
        expected_ticks = ((1.2 * resolution * 0.9) + (2.2 * resolution * 1.1)) / 2
        tolerance = expected_ticks - round(1.2 * resolution * 0.9)
        assert ticks_diff == pytest.approx(expected_ticks, abs=tolerance), f"Fourth movement was {ticks_diff / resolution:.2f} turns, expected 1.2-2.2."

        # 5. Check start and end position
        assert start_position == pytest.approx(end_position, abs=resolution * 0.4), \
            f"Start and end positions differ by {abs(start_position - end_position) / resolution:.3f} revolutions (> 0.4 rev)."

    @pytest.mark.parametrize(("lower_limit_factor", "upper_limit_factor"), [(1, 1 / 2), (1 / 2, 1)])
    def test_ctr_initial_direction(self, mmw, device, cleanup, lower_limit_factor, upper_limit_factor):
        """Checks if the initial rotation direction is correct based on software limits."""
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']
        logger.info(f"Running test_ctr_initial_direction on {device_name} at pos {device_position}...")

        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)
        position_encoder_config_object = mmw.get_encoder_config_object(position_encoder_index)
        resolution = mmw.read_object(device_ip, device_id, position_encoder_config_object, 3)

        min_pos_limit = mmw.read_object(device_ip, device_id, 0x607D, 1)
        max_pos_limit = mmw.read_object(device_ip, device_id, 0x607D, 2)

        lower_limit = round(min_pos_limit * lower_limit_factor)
        upper_limit = round(max_pos_limit * upper_limit_factor)

        mmw.set_current_position(device_ip, device_id, randint(-3 * resolution, 3 * resolution))

        mmw.write_object(device_ip, device_id, 0x607D, 1, lower_limit)
        mmw.write_object(device_ip, device_id, 0x607D, 2, upper_limit)
        mmw.reload_drive_configuration(device_ip, device_id)

        initial_position = mmw.read_object(device_ip, device_id, 0x6064, 0)
        mmw.set_mode_of_operation(device_ip, device_id, mmw.COGGING_COMPENSATION_RECORDING_MODE)
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

        timeout = time.time() + 5
        while mmw.read_object(device_ip, device_id, 0x2008, 1) != CoggingRecordingState.IN_PROGRESS.value:
            time.sleep(0.01)
            if time.time() > timeout:
                pytest.fail("Cogging torque state didn't change to 'In progress'.")

        time.sleep(1)
        new_position = mmw.read_object(device_ip, device_id, 0x6064, 0)

        if lower_limit_factor == 1:  # Closer to min limit, should move negative
            assert new_position < initial_position, "Motor moved in the wrong direction (expected negative)."
        else:  # Closer to max limit, should move positive
            assert new_position > initial_position, "Motor moved in the wrong direction (expected positive)."

    def test_ctr_start_outside_limit(self, mmw, device, cleanup):
        """Checks if SwPosLmt error is raised when starting outside software limits."""
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']
        logger.info(f"Running test_ctr_start_outside_limit on {device_name} at pos {device_position}...")

        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)
        position_encoder_config_object = mmw.get_encoder_config_object(position_encoder_index)
        resolution = mmw.read_object(device_ip, device_id, position_encoder_config_object, 3)
        max_pos_limit = mmw.read_object(device_ip, device_id, 0x607D, 2)

        # Set SW limits
        min_sw_limit = round(max_pos_limit / 2)
        max_sw_limit = max_pos_limit
        mmw.write_object(device_ip, device_id, 0x607D, 1, min_sw_limit)
        mmw.write_object(device_ip, device_id, 0x607D, 2, max_sw_limit)
        mmw.reload_drive_configuration(device_ip, device_id)
        # Set position to be just outside the new limits to ensure the test condition is met
        mmw.set_current_position(device_ip, device_id, min_sw_limit - 1000)

        mmw.set_mode_of_operation(device_ip, device_id, mmw.COGGING_COMPENSATION_RECORDING_MODE)
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

        time.sleep(1) # Give time for fault to occur

        assert mmw.has_fault(device_ip, device_id), "No fault was raised."
        error_description = mmw.error_report(device_ip, device_id)
        assert 'SwPosLmt' in error_description, f"Expected 'SwPosLmt' fault, but got '{error_description}'."

    def test_quick_stop_cogging_recording(self, mmw, device, cleanup):
        """Starts cogging recording and aborts it with a quick stop."""
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']
        logger.info(f"Running test_quick_stop_cogging_recording on {device_name} at pos {device_position}...")

        # Store initial state
        initial_enabled_state = mmw.read_object(device_ip, device_id, 0x2008, 0)
        initial_recording_state = mmw.read_object(device_ip, device_id, 0x2008, 1)

        # Start recording
        mmw.set_mode_of_operation(device_ip, device_id, mmw.COGGING_COMPENSATION_RECORDING_MODE)
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

        timeout = time.time() + 5
        while mmw.read_object(device_ip, device_id, 0x2008, 1) != CoggingRecordingState.IN_PROGRESS.value:
            time.sleep(0.01)
            if time.time() > timeout:
                pytest.fail("Cogging recording procedure did not start.")

        time.sleep(3)
        mmw.set_device_state(device_ip, device_id, mmw.QUICK_STOP_ACTIVE)
        time.sleep(1) # Allow time for state to update

        # Check that state is no longer IN_PROGRESS
        final_recording_state = mmw.read_object(device_ip, device_id, 0x2008, 1)
        assert final_recording_state != CoggingRecordingState.IN_PROGRESS.value, "State did not change from IN_PROGRESS after quick stop."

        # Check that state reverted to original
        final_enabled_state = mmw.read_object(device_ip, device_id, 0x2008, 0)
        assert final_recording_state == initial_recording_state, "Recording state did not revert to original."
        assert final_enabled_state == initial_enabled_state, "Enabled state did not revert to original."

    def test_transition_16_cogging_recording(self, mmw, device, cleanup):
        """
        Executes a cogging recording, triggers a quick stop, and then re-enables
        to verify the procedure restarts correctly.
        """
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']
        logger.info(f"Running test_transition_16_cogging_recording on {device_name} at pos {device_position}...")

        # Configure quick stop to stay in Quick Stop Active state
        mmw.write_object(device_ip, device_id, 0x605A, 0, 6)
        mmw.reload_drive_configuration(device_ip, device_id)

        # Start recording
        mmw.set_mode_of_operation(device_ip, device_id, mmw.COGGING_COMPENSATION_RECORDING_MODE)
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)
        time.sleep(1)

        # Trigger quick stop
        mmw.set_device_state(device_ip, device_id, mmw.QUICK_STOP_ACTIVE)

        # Wait for ramp down
        timeout = time.time() + 10
        while True:
            vel = mmw.read_object(device_ip, device_id, 0x606C, 0)
            if abs(vel) < 10: # Check if velocity is near zero
                break
            if time.time() > timeout:
                pytest.fail("Quick stop ramp down timed out.")
            time.sleep(0.1)

        # Verify state is Quick Stop Active
        assert mmw.get_device_state(device_ip, device_id) == mmw.QUICK_STOP_ACTIVE

        # Trigger transition 16 (back to Operation Enabled)
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)
        time.sleep(1)

        # Verify procedure restarted
        final_state = mmw.read_object(device_ip, device_id, 0x2008, 1)
        assert final_state == CoggingRecordingState.IN_PROGRESS.value, "Cogging recording did not restart after transition 16."