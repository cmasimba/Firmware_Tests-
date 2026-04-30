"""
Test polarity
"""

__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

import logging
import pytest
import time

"""
Polarity Tests

This module contains tests for evaluating the polarity configuration
on Synapticon drives. The tests interact with the device using various SDO (Service Data Object)
indexes and subindexes to read and write configuration and state information.

The main test sets the system polarity, verifies encoder direction, and ensures
the motor rotates in the expected direction according to the polarity setting.

Object Dictionary Access Table

| Index    | Sub | Access       | Purpose                                                      |
|----------|-----|--------------|--------------------------------------------------------------|
| 0x2012   | 9   | read_object  | Position controller encoder index in test_system_polarity    |
| 0x2011   | 5   | read_object  | Velocity controller encoder index in test_system_polarity    |
| 0x2111   | 2   | read_object  | Raw encoder value (encoder_object=0x2110)                    |
| 0x2113   | 2   | read_object  | Raw encoder value (encoder_object=0x2112)                    |
| 0x60FF   | 0   | write_object | Target velocity in set_motor_parameters                      |
| 0x200D   | 0   | write_object | Polarity mode in test_system_polarity                        |
"""

logger = logging.getLogger(__name__)

TARGET_VELOCITY = 1000

def set_motor_parameters(mmw, device_ip, device_id, mode):
    """
    This function sets the motor parameters depending on the mode (Torque, Velocity, or Position).
    It calculates and writes the appropriate target values to the device.
    """
    # Get the gear ratio and SI unit scaling factor for the motor
    gear_ratio_factor = mmw.get_gear_ratio(device_ip, device_id)
    si_unit_factor = mmw.get_si_unit_scaling_factor(device_ip, device_id)

    if mode == mmw.CYCLIC_SYNC_VELOCITY_MODE:
        # Set the Max motor speed to 10% of the default value
        target_velocity_user = int(200 / gear_ratio_factor * si_unit_factor)
        mmw.write_object(device_ip, device_id, 0x60FF, 0, target_velocity_user)

class TestPolarity:

    def verify_encoder_raw_value_direction(self, mmw, device_ip, device_id, encoder_object):
        "This function will verify whether the change in polarity is changing the raw values of the encoder or not"

        if encoder_object ==0x2110:
            raw_encoder_current_value = mmw.read_object(device_ip, device_id, 0x2111, 2)
            time.sleep(5)
            raw_encoder_next_value = mmw.read_object(device_ip, device_id, 0x2111, 2)

        elif encoder_object ==0x2112:
            raw_encoder_current_value = mmw.read_object(device_ip, device_id, 0x2113, 2)
            time.sleep(5)
            raw_encoder_next_value = mmw.read_object(device_ip, device_id, 0x2113, 2)

        else:
            raw_encoder_current_value= 0
            raw_encoder_next_value   = 0

        logger.info(f"raw_encoder_current_value{raw_encoder_current_value}, raw_encoder_next_value{raw_encoder_next_value}")
        if raw_encoder_next_value > raw_encoder_current_value:
            return 1
        elif raw_encoder_next_value < raw_encoder_current_value:
            return -1
        else:
            return 0

    @pytest.mark.parametrize("polarity_mode", [1, 0])
    def test_system_polarity(self, mmw, device, polarity_mode):

        # Iterate over each device in the device list
        # Extract device parameters
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info(f"Running System Polarity on {device_name} at position {device_position}...")

        # Read the encoder resolution index for the position velocity and torque controller
        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)
        velocity_encoder_index = mmw.read_object(device_ip, device_id, 0x2011, 5)

        # Ensure the encoder is enabled; if not, fail the test
        if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
            pytest.fail("Position controller encoder is not enabled")

        # Ensure the encoder is enabled; if not, fail the test
        if not mmw.is_encoder_enabled(device_ip, device_id, velocity_encoder_index):
            pytest.fail("Velocity controller encoder is not enabled")

        encoder_object = mmw.get_encoder_config_object(position_encoder_index)

        # List of modes to test
        modes = [ mmw.CYCLIC_SYNC_VELOCITY_MODE]

        #Set polarity of the system
        mmw.write_object(device_ip, device_id, 0x200D, 0, polarity_mode)

        # Reload the drive configuration after making changes
        mmw.reload_drive_configuration(device_ip, device_id)

        #TEST SYSTEM POLARITY
        for mode in modes:

            # set the operation mode
            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # set motor parameter
            set_motor_parameters(mmw, device_ip, device_id, mode)

            # Enable the drive
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # direction of raw values
            direction = self.verify_encoder_raw_value_direction(mmw, device_ip, device_id, encoder_object)

            # Inverted polarity
            if polarity_mode==1:
                assert direction == -1, f"Motor is not rotating in negative direction"

            # Normal polarity
            elif polarity_mode==0:
                assert direction == 1, f"Motor is not rotating in positive direction"

            # Enable the drive
            mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)
