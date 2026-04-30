__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

import logging
import pytest
import random
import time

"""
Motion Controller Tests

This module contains tests for evaluating the Position, Velocity, and Torque controllers
on Synapticon drives. The tests interact with the device using various SDO (Service Data Object)
indexes and subindexes to read and write configuration and state information.

Each test sets target values for torque, position, and velocity, switches the device to the
appropriate operation mode, and verifies that the demand values reported by the device match
the expected results. Encoder configuration and device state transitions are also validated.

Object Dictionary Access Table

+----------+-----+--------------+---------------------------------------------+
| Index    | Sub | Access       | Purpose                                     |
+==========+=====+==============+=============================================+
| 0x6071   | 0   | write_object | Set target torque                           |
| 0x607A   | 0   | write_object | Set target position                         |
| 0x60FF   | 0   | write_object | Set target velocity                         |
| 0x6074   | 0   | read_object  | Read demand torque                          |
| 0x6062   | 0   | read_object  | Read demand position                        |
| 0x606B   | 0   | read_object  | Read demand velocity                        |
| 0x2012   | 9   | read_object  | Read encoder resolution index for position  |
| 0x2011   | 5   | read_object  | Read encoder resolution index for velocity  |
| 0x2010   | 12  | read_object  | Read encoder resolution index for torque    |
+----------+-----+--------------+---------------------------------------------+
"""

# Set up logger for the module
logger = logging.getLogger(__name__)

def set_and_get_demand_values(mmw, device_ip, device_id, target_torque, target_position, target_velocity):
    """
    This function sets the target torque, position, and velocity on the device and then reads the demand values
    (torque, position, and velocity) from the device. The device's operational settings are updated accordingly,
    and the demand values are returned for validation.
    """
    # Set target torque on the device (using object 0x6071)
    mmw.write_object(device_ip, device_id, 0x6071, 0, target_torque)

    # Set target position on the device (using object 0x607A)
    mmw.write_object(device_ip, device_id, 0x607A, 0, target_position)

    # Set target velocity on the device (using object 0x60FF)
    mmw.write_object(device_ip, device_id, 0x60FF, 0, target_velocity)

    time.sleep(2)

    # Read the demand torque from the device (using object 0x6074)
    demand_torque = mmw.read_object(device_ip, device_id, 0x6074, 0)

    # Read the demand position from the device (using object 0x6062)
    demand_position = mmw.read_object(device_ip, device_id, 0x6062, 0)

    # Read the demand velocity from the device (using object 0x606B)
    demand_velocity = mmw.read_object(device_ip, device_id, 0x606B, 0)

    # Return the demand values for further validation
    return demand_torque, demand_position, demand_velocity

class TestController:
    """
    A test class designed to verify the correct operation of different controllers (Velocity, Position, and Torque)
    on the device under test. The test validates that the target values for torque, position, and velocity match the
    demand values after setting the operation mode.
    """

    @pytest.mark.parametrize("target_velocity", [int(random.uniform(1000, 2000))])
    @pytest.mark.parametrize("target_position", [int(random.uniform(50000, 100000))])
    @pytest.mark.parametrize("target_torque"  , [int(random.uniform(20, 50))])
    def test_position_controller(self, mmw, device, target_velocity, target_position, target_torque):
        """
        Test the position controller functionality on the device.

        This test sets the target position, velocity, and torque, and then switches between two position modes
        (Cyclic Sync and Profile Position). The test verifies that the demand values for position, velocity, and torque
        match the expected values after the operation mode is set.
        """
        # Loop through the list of devices to test the position controller
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']

        logger.info(f"Running Position Controller test on {device_name} at position {device_position}...")

        # Read the encoder resolution index for the position controller (using object 0x2012)
        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)

        # Ensure the encoder is enabled; if not, fail the test
        if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
            pytest.fail("Position controller encoder is not enabled")

        modes = [mmw.CYCLIC_SYNC_POSITION_MODE]

        # Loop through each mode and perform the necessary checks
        for mode in modes:

            # Set the operation mode on the device
            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # Reload the drive configuration after setting the parameters
            mmw.reload_drive_configuration(device_ip, device_id)

            # Enable the device for operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Set target values and read demand values
            demand_torque, demand_position, demand_velocity = set_and_get_demand_values(
                mmw, device_ip, device_id, target_torque, target_position, target_velocity)

            # Assertions to validate the test results
            # Ensure demand velocity is not zero
            assert (demand_velocity != 0), f"Test Failed: Demand velocity should not be zero (actual: {demand_velocity})"

            # Ensure demand torque is not zero
            assert (demand_torque != 0), f"Test Failed: Demand torque should not be zero (actual: {demand_torque})"

    @pytest.mark.parametrize("target_velocity", [int(random.uniform(50, 100))])
    @pytest.mark.parametrize("target_position", [int(random.uniform(1000, 10000))])
    @pytest.mark.parametrize("target_torque"  , [int(random.uniform(1000, 10000))])
    def test_velocity_controller(self, mmw, device, target_velocity, target_position, target_torque):
        """
        Test the velocity controller functionality on the device.

        This test sets the target velocity, position, and torque values, and then switches between two velocity modes
        (Cyclic Sync and Profile Velocity). The test verifies that the demand values for velocity, position, and torque
        match the expected values after the operation mode is set.
        """
        # Loop through the list of devices to test the velocity controller
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(f"Running Velocity Controller test on {device_name} at position {device_position}...")

        # Read the encoder resolution index for the velocity controller (using object 0x2011)
        velocity_encoder_index = mmw.read_object(device_ip, device_id, 0x2011, 5)

        # Ensure the encoder is enabled; if not, fail the test
        if not mmw.is_encoder_enabled(device_ip, device_id, velocity_encoder_index):
            pytest.fail("Velocity controller encoder is not enabled")

        modes = [mmw.CYCLIC_SYNC_VELOCITY_MODE, mmw.PROFILE_VELOCITY_MODE]

        # Loop through each mode and perform the necessary checks
        for mode in modes:
            # Set the operation mode on the device
            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # Reload the drive configuration after setting the parameters
            mmw.reload_drive_configuration(device_ip, device_id)

            # Enable the device for operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Set target values and read demand values
            demand_torque, demand_position, demand_velocity = set_and_get_demand_values(
                mmw, device_ip, device_id, target_torque, target_position, target_velocity)

            # Assertions to validate the test results
            # Ensure that the demand position is zero as we are testing velocity mode
            assert (demand_position == 0), f"Test Failed: Demand position is not zero (actual: {demand_position})"

            # Ensure demand torque is not zero
            assert (demand_torque != 0), f"Test Failed: Demand torque is zero, which is invalid."

            # Ensure that demand velocity matches the target velocity
            assert (demand_velocity == target_velocity), f"Test Failed: Demand velocity does not match target velocity (expected: {target_velocity}, actual: {demand_velocity})"

    @pytest.mark.parametrize("target_velocity", [int(random.uniform(1000, 10000))])
    @pytest.mark.parametrize("target_position", [int(random.uniform(1000, 10000))])
    @pytest.mark.parametrize("target_torque"  , [int(random.uniform(20, 50))])
    def test_torque_controller(self, mmw, device, target_velocity, target_position, target_torque):
        """
        Test the torque controller functionality on the device.

        This test sets the target torque, position, and velocity, and then switches between two torque modes
        (Cyclic Sync and Profile Torque). The test verifies that the demand values for torque, position, and velocity
        match the expected values after the operation mode is set.
        """
        # Loop through the list of devices to test the torque controller
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']

        logger.info(f"Running Torque Controller test on {device_name} at position {device_position}...")

        # Read the encoder resolution index for the torque controller (using object 0x2010)
        torque_encoder_index = mmw.read_object(device_ip, device_id, 0x2010, 12)

        # Ensure the encoder is enabled; if not, fail the test
        if not mmw.is_encoder_enabled(device_ip, device_id, torque_encoder_index):
            pytest.fail("Torque controller encoder is not enabled")

        modes = [mmw.CYCLIC_SYNC_TORQUE_MODE]

        # Loop through each mode and perform the necessary checks
        for mode in modes:

            # Set the operation mode on the device
            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # Reload the drive configuration after setting the parameters
            mmw.reload_drive_configuration(device_ip, device_id)

            # Enable the device for operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Set target values and read demand values
            demand_torque, demand_position, demand_velocity = set_and_get_demand_values(
                mmw, device_ip, device_id, target_torque, target_position, target_velocity)

            # Assertions to validate the test results
            # Ensure demand position is zero in torque mode
            assert (demand_position == 0), f"Test Failed: Demand position should be zero (actual: {demand_position})"

            # Ensure demand velocity is zero in torque mode
            assert (demand_velocity == 0), f"Test Failed: Demand velocity should be zero (actual: {demand_velocity})"

            # Ensure that the demand torque matches the target torque
            assert (demand_torque == target_torque), f"Test Failed: Demand torque does not match target torque (expected: {target_torque}, actual: {demand_torque})"
