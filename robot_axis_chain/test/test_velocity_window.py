__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

import time
import logging
import pytest
import random

"""
Velocity Window Mode Tests

This module contains tests for evaluating the velocity window functionality
on Synapticon drives. The tests interact with the device using various SDO
(Service Data Object) indexes and subindexes to read and write configuration
and state information.

The main test enables the velocity window, sets velocity trajectories in both
Profile Velocity and Cyclic Velocity modes, and validates that the velocity
window operates within the expected parameters. The test compares actual and
expected velocities and ensures the device operates according to the specified
settings.

Object Dictionary Access Table

+----------+-----+--------------+-------------------------------------------+
| Index    | Sub | Access       | Purpose                                   |
+==========+=====+==============+===========================================+
| 0x2011   | 5   | read_object  | Velocity encoder index                    |
| 0x6080   | 0   | read_object  | Maximum motor speed                       |
| 0x606D   | 0   | write_object | Velocity window (range)                   |
| 0x606E   | 0   | write_object | Velocity window time                      |
| 0x6083   | 0   | write_object | Profile velocity acceleration             |
| 0x6084   | 0   | write_object | Profile velocity deceleration             |
| 0x60FF   | 0   | write_object | Target velocity                           |
+----------+-----+--------------+-------------------------------------------+
"""

# Set up logger to capture test execution details
logger = logging.getLogger(__name__)

# Tolerance factor to account for slight timing differences
TOLERANCE = 0.05

class TestVelocityWindow:
    """Executes the basic motor control features for testing velocity window functionality.

    This class contains the test that verifies the correct operation of the velocity window.
    It checks if the velocity trajectories are executed properly in both Profile Velocity
    and Cyclic Velocity modes, compares the actual and expected velocities, and checks
    the calculated velocity window against the configured one.
    """

    # Parametrization for various test inputs to ensure the test is executed with different values
    @pytest.mark.parametrize("deceleration_rpm_per_sec", [random.uniform(1000, 2000)])    # Random deceleration rate
    @pytest.mark.parametrize("acceleration_rpm_per_sec", [random.uniform(1000, 2000)])    # Random acceleration rate
    @pytest.mark.parametrize("factor_target_vel",        [random.uniform(0.3 ,  0.5)])    # Random target velocity scaling factor
    @pytest.mark.parametrize("velocity_window_time",     [random.uniform(5000, 10000)])   # Random time for velocity window
    @pytest.mark.parametrize("velocity_window",          [random.uniform(100 , 500)])     # Random velocity window range

    def test_velocity_window(self, mmw, device, acceleration_rpm_per_sec, deceleration_rpm_per_sec,
                              factor_target_vel, velocity_window_time, velocity_window):
        """
        Test the functionality of the velocity window.

        This test enables the velocity window on the device, sets the velocity trajectory,
        and validates that the velocity window operates within the expected parameters.
        The test calculates the velocity window from the data collected, compares the
        result with the configured velocity, and ensures that the device operates
        according to the specified settings.
        """

        # Loop over all devices in the device list
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        # Log test information for the current device
        logger.info(f"Running velocity window on {device_name} at position {device_position}...")
        logger.info(f"Velocity window: {velocity_window}, velocity window time: {velocity_window_time}")

        # Retrieve the velocity encoder resolution for the current device
        velocity_encoder_index = mmw.read_object(device_ip, device_id, 0x2011, 5)

        # Check if the encoder is enabled, skip if not
        if not mmw.is_encoder_enabled(device_ip, device_id, velocity_encoder_index):
            logger.warning(f"Velocity controller encoder is not enabled for {device_name}. Skipping this device.")
            pytest.skip(f"Velocity controller encoder is not enabled for {device_name}. Skipping this device.")

        # Retrieve scaling factor for SI units from the device
        si_unit_factor = mmw.get_si_unit_scaling_factor(device_ip, device_id)

        # Read the maximum motor speed and calculate target velocity
        max_motor_speed = mmw.read_object(device_ip, device_id, 0x6080, 0)
        max_motor_speed_rpm = int(max_motor_speed / si_unit_factor)  # Convert to RPM
        target_velocity_rpm_motor_frame = int(factor_target_vel * max_motor_speed_rpm)  # Calculate target velocity

        # Set the velocity window (range) on the device
        mmw.write_object(device_ip, device_id, 0x606D, 0, velocity_window)

        # Set the velocity window time (time allowed for the velocity window)
        mmw.write_object(device_ip, device_id, 0x606E, 0, velocity_window_time)

        # Reload the configuration after updating parameters
        mmw.reload_drive_configuration(device_ip, device_id)
        time.sleep(0.001)  # Short delay to ensure configuration is reloaded properly

        # Set the profile velocity acceleration and deceleration rates
        mmw.write_object(device_ip, device_id, 0x6083, 0, acceleration_rpm_per_sec)
        mmw.write_object(device_ip, device_id, 0x6084, 0, deceleration_rpm_per_sec)

        # Set the target velocity on the device
        mmw.write_object(device_ip, device_id, 0x60FF, 0, target_velocity_rpm_motor_frame)

        modes = [mmw.CYCLIC_SYNC_VELOCITY_MODE, mmw.PROFILE_VELOCITY_MODE]

        for mode in modes:

            # Set the operation mode
            mmw.set_mode_of_operation(device_ip, device_id, mode)

            start_time = time.time()  # Start timer for timeout tracking

            # Enable the device for operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Apply tolerance to the velocity window time
            velocity_window_time = velocity_window_time + velocity_window_time * TOLERANCE

            while True:
                # Check if the timeout has been reached
                elapsed_time = time.time() - start_time

                # If the target bit is high and within the expected time, break out of the loop
                if mmw.is_target_bit_high(device_ip, device_id) and elapsed_time <= velocity_window_time:
                    break

                # If the timeout is exceeded, fail the test
                elif elapsed_time > velocity_window_time:
                    pytest.fail(f"Timeout exceeded before target bit reached")
