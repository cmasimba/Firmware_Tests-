"""
Test the Profile Position Control Word Bit 6

This test is part of the Synapticon Motion Drive software.

Specification document link: https://docs.google.com/document/d/1JZyo43ICNob0855qOesUUUbdcJKtyvhPeHitew07pu8/edit?tab=t.0#heading=h.9mqg5qkxywog

Test case 1:

control word bit 6 = 0, position_option_code_bit_0 = 0, position_option_code_bit_1 = 0

Expected behavior:

- The target position should be considered as absolute.

Test case 2:

control word bit 6 = 0, position_option_code_bit_0 = 0, position_option_code_bit_1 = 1

Expected behavior:

- The target position should be considered as absolute.

Test case 3:

control word bit 6 = 0, position_option_code_bit_0 = 1, position_option_code_bit_1 = 0
Expected behavior:

- The target position should be considered as absolute.

Test case 4:
control word bit 6 = 0, position_option_code_bit_0 = 1, position_option_code_bit_1 = 1

Skip the test as 1 and 1 is reserved

Test case 5:

control word bit 6 = 1, position_option_code_bit_0 = 0, position_option_code_bit_1 = 0

Expected behavior:

- The target position should be considered as relative to the previous target position, if there is no previous target then, previous target should 0
- The target position is set a target position,
- and the the halt bit is activated
- Then the target position is set again by togeling bit 4
- The new target position should 2 * previous target position


"""

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2025, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import logging
import pytest
import time
import re

logger = logging.getLogger(__name__)

# Global constants
POSITIONING_OPTION_CODE_3 = 3
TARGET_POSITION_DEGREE = 300
CONTROL_WORD_PP_BIT_4 = 31  # Enable operation + new setpoint
CONTROL_WORD_HALT_IN_OP_ENABLE = 271  # Halt bit (8) + enable operation (0-3)
ERROR_THRESHOLD_DEGREE = int(0.1 * TARGET_POSITION_DEGREE) # This is not used in the test/ version, but I'll keep it for now. The test/ version calculates it inside the test.
ERROR_THRESHOLD_TIME_MS = 10000
SLEEP_TIME_SHORT = 0.1
SLEEP_TIME_MEDIUM = 0.5

# Firmware version thresholds
FIRMWARE_VERSION_BIT6_SUPPORT = (5, 6, 5)  # Minimum version that supports Control Word Bit 6 (relative positioning)
FIRMWARE_VERSION_POC_VALIDATION = (5, 6, 5)  # Minimum version that validates positioning option codes


def parse_firmware_version(firmware_string):
    """
    Extract version tuple from firmware string.

    Parameters
    ----------
    firmware_string : str
        Firmware string (e.g., "v5.6.5+15.g493086ccc", "v5.4.4+14.g91b2f0ba4", "v5.4.0-rc.1")

    Returns
    -------
    tuple
        Version tuple (major, minor, patch) or (0, 0, 0) if parsing fails
    """
    if not firmware_string:
        logger.warning("Firmware string is empty or None")
        return (0, 0, 0)

    # Convert to string to handle various input types
    firmware_str = str(firmware_string)

    # Extract version numbers from strings like:
    # - "v5.6.5+15.g493086ccc"
    # - "v5.4.4+14.g91b2f0ba4"
    # - "v5.4.0-rc.1"
    match = re.match(r'v?(\d+)\.(\d+)\.(\d+)', firmware_str)
    if match:
        version = tuple(map(int, match.groups()))
        logger.info(f"Parsed firmware version: {firmware_str} -> {version}")
        return version

    logger.warning(f"Could not parse firmware version from: {firmware_str}")
    return (0, 0, 0)


def firmware_supports_bit6(firmware_version):
    """
    Check if firmware supports Control Word Bit 6 (relative positioning).

    Parameters
    ----------
    firmware_version : tuple
        Firmware version tuple (major, minor, patch)

    Returns
    -------
    bool
        True if firmware version is >= 5.6.5, False otherwise
    """
    return firmware_version >= FIRMWARE_VERSION_BIT6_SUPPORT


def firmware_supports_poc_validation(firmware_version):
    """
    Check if firmware supports positioning option code validation.

    Parameters
    ----------
    firmware_version : tuple
        Firmware version tuple (major, minor, patch)

    Returns
    -------
    bool
        True if firmware version is >= 5.6.5, False otherwise
    """
    return firmware_version >= FIRMWARE_VERSION_POC_VALIDATION


def is_target_reached(mmw, device_ip, device_id, target_position_user, target_tolerance_user):
    """
    Check if the target position is reached
    Parameters
    ----------
    mmw
        Motion Master Wrapper
    device_ip
        IP address of the device
    device_id
        ID of the device
    target_position_user
        Target position in user units
    target_tolerance_user
        Tolerance in user units

    Returns
    -------
        bool
            True if target is reached, False otherwise

    """
    position_demand_internal_value = mmw.read_object(device_ip, device_id, 0x60FC, 0)
    return abs(position_demand_internal_value - target_position_user) <= target_tolerance_user


class TestProfilePositionControlWordBit6:

    @pytest.mark.parametrize(
        "controlWordBit6, Positioning_option_code_bit_0, Positioning_option_code_bit_1",
        [
            (0, 0, 0), (0, 0, 1), (0, 1, 0),  # Absolute modes
            (1, 0, 0), (1, 0, 1), (1, 1, 0),  # Relative modes
            (0, 1, 1), (1, 1, 1)  # Reserved/Skip cases
        ]
    )
    def test_profile_position_control_word_bit_6(self, mmw, device,
                                                 controlWordBit6,
                                                 Positioning_option_code_bit_0,
                                                 Positioning_option_code_bit_1):
        """
        Test the Profile Position Control Word Bit 6.
        """
        device_ip = device['ip']
        device_id = device['id']

        # Get firmware version and check support
        firmware_string = device.get('initial_firmware', '')
        if firmware_string is None:
            firmware_string = ''
        firmware_version = parse_firmware_version(firmware_string)
        logger.info(f"Device firmware version: {firmware_string} (parsed as {firmware_version})")
        logger.debug(f"Firmware version comparison: {firmware_version} >= {FIRMWARE_VERSION_BIT6_SUPPORT} = {firmware_version >= FIRMWARE_VERSION_BIT6_SUPPORT}")

        # Calculate positioning option code early for skip logic
        positioning_option_code = Positioning_option_code_bit_0 + (Positioning_option_code_bit_1 << 1)

        # Skip reserved positioning option code (3) tests
        # POC=3 is reserved and behavior varies by firmware version and bit6 setting
        if positioning_option_code == POSITIONING_OPTION_CODE_3:
            pytest.skip("Skipping reserved positioning option code (3)")

        if not firmware_supports_bit6(firmware_version) and controlWordBit6 == 1:
            logger.info(f"Skipping Bit6 test: firmware {firmware_version} < {FIRMWARE_VERSION_BIT6_SUPPORT}")
            pytest.skip(
                f"Skipping relative positioning test (controlWordBit6=1) on firmware {firmware_string} "
                f"(requires v5.6.5+). Control Word Bit 6 relative positioning was added in firmware v5.6.5."
            )

        absolute_target_position_user = 0
        mmw.set_current_position(device_ip, device_id, 0)

        # Read Feed constant and calculate scale from ticks to user position unit
        feed = mmw.read_object(device_ip, device_id, 0x6092, 1)
        output_shaft_revs = mmw.read_object(device_ip, device_id, 0x6092, 2)
        if feed == 4294967295:
            feed_constant = 1
        else:
            feed_constant = feed / output_shaft_revs

        max_motor_speed = mmw.read_object(device_ip, device_id, 0x6080, 0)

        # get the encoder resolution used for the position control
        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)
        torque_controller_encoder_index = mmw.read_object(device_ip, device_id, 0x2010, 12)

        # if the position control encoder is not enabled, fail the test
        if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
            pytest.fail("Position controller encoder is not enabled")
        position_encoder_config_object = mmw.get_encoder_config_object(position_encoder_index)
        encoder_resolution = mmw.read_object(device_ip, device_id, position_encoder_config_object, 3)

        gear_ratio_motor_revolutions = mmw.read_object(device_ip, device_id, 0x6091, 1)
        gear_ratio_shaft_revolutions = mmw.read_object(device_ip, device_id, 0x6091, 2)
        gear_ratio = gear_ratio_motor_revolutions / gear_ratio_shaft_revolutions
        # Convert the target position from degrees to encoder ticks
        if (position_encoder_index != torque_controller_encoder_index):
            target_position_degress_shaft = TARGET_POSITION_DEGREE / gear_ratio_motor_revolutions
            profile_velocity = int((max_motor_speed / gear_ratio) / 2)
            profile_acceleration = int(max_motor_speed / gear_ratio)
            profile_deceleration = int(max_motor_speed / gear_ratio)
        else:
            profile_velocity = int(max_motor_speed / 2)
            profile_acceleration = int(max_motor_speed)
            profile_deceleration = int(max_motor_speed)
            target_position_degress_shaft = TARGET_POSITION_DEGREE

        mmw.write_object(device_ip, device_id, 0x6081, 0, profile_velocity)
        mmw.write_object(device_ip, device_id, 0x6083, 0, profile_acceleration)
        mmw.write_object(device_ip, device_id, 0x6084, 0, profile_deceleration)
        target_position_tcks = int(encoder_resolution * target_position_degress_shaft / 360)

        # Set target position
        position_actual_value_before_setting_new_target = mmw.read_object(device_ip, device_id, 0x6064, 0)
        target_position_user = target_position_tcks * feed_constant
        mmw.write_object(device_ip, device_id, 0x607A, 0, target_position_user)

        # Set positioning option code (already calculated above for skip logic)
        mmw.write_object(device_ip, device_id, 0x60F2, 0, positioning_option_code)

        # Set opmode to profile position
        mmw.set_mode_of_operation(device_ip, device_id, mmw.PROFILE_POSITION_MODE)

        # Clear controlword before state transitions
        mmw.write_object(device_ip, device_id, 0x6040, 0, 0)

        mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)
        time.sleep(SLEEP_TIME_MEDIUM)

        # Read current controlword and ensure bit 4 is low before setting it high
        # (Profile Position mode triggers on the 0→1 transition of bit 4)
        # Using read-modify-write preserves other bits set by set_device_state
        current_controlword = mmw.read_object(device_ip, device_id, 0x6040, 0)
        if current_controlword is None:
            current_controlword = 0x0F  # Fallback to standard operation enabled
        
        # Set bit 6 if needed for relative mode, clear bit 4
        controlword_base = (current_controlword | (controlWordBit6 << 6)) & ~(1 << 4)
        mmw.write_object(device_ip, device_id, 0x6040, 0, controlword_base)
        time.sleep(SLEEP_TIME_SHORT)

        # Now set bit 4 (and bit 5 for immediate change) to trigger the new setpoint
        controlword = controlword_base | (1 << 4) | (1 << 5)
        mmw.write_object(device_ip, device_id, 0x6040, 0, controlword)

        time.sleep(SLEEP_TIME_SHORT)

        demand_before_setting_new_target = 0
        if positioning_option_code in [0, 1]:
            mmw.write_object(device_ip, device_id, 0x6040, 0, CONTROL_WORD_HALT_IN_OP_ENABLE)
            time.sleep(SLEEP_TIME_MEDIUM)
            demand_before_setting_new_target = mmw.read_object(device_ip, device_id, 0x6062, 0)
            mmw.write_object(device_ip, device_id, 0x607A, 0, target_position_user)
            mmw.write_object(device_ip, device_id, 0x6040, 0, controlword)

        if controlWordBit6 == 1:
            if positioning_option_code == 0:
                absolute_target_position_user = target_position_user * 2
            elif positioning_option_code == 1:
                absolute_target_position_user = demand_before_setting_new_target + target_position_user
            elif positioning_option_code == 2:
                absolute_target_position_user = position_actual_value_before_setting_new_target + target_position_user
            else:
                # This case should be covered by the skip logic for poc=3, but we fail explicitly
                # to catch any unexpected values.
                pytest.fail(f"Unhandled positioning_option_code: {positioning_option_code}")
        else:  # controlWordBit6 == 0
            absolute_target_position_user = target_position_user

        # Wait for the target position to be reached
        error_threshold_ticks = int(ERROR_THRESHOLD_DEGREE * encoder_resolution / 360)
        error_threshold_user = error_threshold_ticks * feed_constant

        timeout = time.time() + (ERROR_THRESHOLD_TIME_MS / 1000)
        while time.time() < timeout:
            if is_target_reached(mmw, device_ip, device_id, absolute_target_position_user, error_threshold_user):
                break  # Target reached, exit loop successfully
            time.sleep(SLEEP_TIME_SHORT)
        else:
            # This block executes only if the while loop completes without a 'break' (i.e., a timeout)
            current_pos = mmw.read_object(device_ip, device_id, 0x60FC, 0)
            pytest.fail(
                f"Timeout ({ERROR_THRESHOLD_TIME_MS}ms) reached while waiting for target position.\n"
                f"  - Expected:  {absolute_target_position_user}\n"
                f"  - Current:   {current_pos}\n"
                f"  - Tolerance: {error_threshold_user}"
            )
