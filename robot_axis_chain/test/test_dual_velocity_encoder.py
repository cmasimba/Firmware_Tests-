__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

# Import required libraries
import time
import logging
import pytest
import random
import numpy as np

# Logger setup to capture test information
logger = logging.getLogger(__name__)

# Tolerance for velocity error (percentage)
TOLERANCE = 0.05

"""
Dual Encoder Velocity Control Tests

This module contains tests for evaluating dual encoder velocity control functionality
on Synapticon drives. The tests interact with the device using various SDO (Service Data Object)
indexes and subindexes to read and write configuration and state information.

The main test executes velocity profiles using different encoder configurations, collects demand and actual
velocity data, computes the velocity error, and ensures the error remains within a defined tolerance.

Object Dictionary Access Table

+----------+-----+--------------+---------------------------------------------+
| Index    | Sub | Access       | Purpose                                     |
+==========+=====+==============+=============================================+
| 0x606B   | 0   | read_object  | Velocity demand                             |
| 0x606C   | 0   | read_object  | Actual velocity                             |
| 0x2011   | 5   | read_object  | Encoder configuration (position control)    |
| 0x2012   | 9   | read_object  | Encoder configuration (velocity control)    |
| 0x2011   | 5   | write_object | Set encoder index for position control      |
| 0x2012   | 5   | write_object | Set encoder index for velocity control      |
| 0x6080   | 0   | read_object  | Maximum motor speed                         |
| 0x6083   | 0   | write_object | Profile acceleration                        |
| 0x6084   | 0   | write_object | Profile deceleration                        |
| 0x6081   | 0   | write_object | Profile velocity                            |
| 0x60FF   | 0   | write_object | Target velocity                             |
+----------+-----+--------------+---------------------------------------------+
"""

def collect_velocity_data(mmw, device_ip, device_id):
    """
    Collects velocity demand and actual velocity data from the device.

    This function communicates with the device to collect velocity demand
    and actual velocity values. It collects 100 data points for both the
    demand and actual velocities and returns them as numpy arrays for easier
    manipulation and analysis.
    """
    # Initialize lists to store velocity data
    velocity_demand_data = []
    velocity_actual_data = []

    # Loop to collect data 100 times
    for _ in range(100):
        # Read the velocity demand (object 0x606B) and store it
        velocity_demand_data.append(mmw.read_object(device_ip, device_id, 0x606B, 0))
        # Read the actual velocity (object 0x606C) and store it
        velocity_actual_data.append(mmw.read_object(device_ip, device_id, 0x606C, 0))

    # Return the velocity data as numpy arrays for easier processing
    return np.array(velocity_demand_data), np.array(velocity_actual_data)

class TestDualEncoderVelocityControl:
    """
    Test class for validating dual encoder velocity control functionality.

    This class contains a single test that ensures proper velocity control
    using dual encoders. It tests the velocity control for different encoder
    configurations, acceleration/deceleration rates, and target velocities.
    """

    @pytest.mark.parametrize("deceleration_rpm_per_sec", [random.uniform(1000, 2000)])  # Random deceleration rate
    @pytest.mark.parametrize("acceleration_rpm_per_sec", [random.uniform(1000, 2000)])  # Random acceleration rate
    @pytest.mark.parametrize("factor_target_vel",        [random.uniform(0.3, 0.5)])    # Random velocity scaling factor
    def test_dual_encoder_velocity_control(self, mmw, device, factor_target_vel, acceleration_rpm_per_sec, deceleration_rpm_per_sec):
        """
        Test to ensure dual encoder velocity control functionality.

        This test validates that the velocity sensor function works as expected
        on the motor shaft and ensures the correct execution of the velocity
        trajectory for both encoder configurations. It compares the actual
        velocity data against a reference trajectory and ensures the error
        stays within a defined tolerance.
        """
        # Iterate through the list of devices to test each one
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(f"Running Dual Encoder Velocity Control test on {device_name} at position {device_position}...")

        # Retrieve the encoder resolution for the device
        velocity_encoder_index = mmw.read_object(device_ip, device_id, 0x2011, 5)

        # Check if the encoder is enabled, skip the test if not
        if not mmw.is_encoder_enabled(device_ip, device_id, velocity_encoder_index):
            logger.warning(f"Skipping test for {device_name} at position {device_position} as no encoders are available.")
            pytest.skip(f"Skipping test for {device_name} at position {device_position} as no encoders are available.")

        # Change the encoder source if necessary
        motor_shaft_encoder_index, drive_shaft_encoder_index = mmw.get_encoder_indexes_by_frame(device_ip, device_id)

        # Check what is the initial position and velocity encoder configuration
        position_control_encoder_index = mmw.read_object(device_ip, device_id, 0x2011, 5)
        velocity_control_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)

        # Change the function of motor shaft sensor if it does not have velocity function configured on it
        if position_control_encoder_index == velocity_control_encoder_index:
            mmw.write_object(device_ip, device_id, 0x2011, 5, motor_shaft_encoder_index)
            mmw.write_object(device_ip, device_id, 0x2012, 5, drive_shaft_encoder_index)
            mmw.reload_drive_configuration(device_ip, device_id)

        # Reset any faults on the device before starting the test
        if mmw.has_fault(device_ip, device_id):
            mmw.reset_fault(device_ip, device_id)

        # Get the gear ratio and scaling factor for the device
        gear_ratio = mmw.get_gear_ratio(device_ip, device_id)
        si_unit_factor = mmw.get_si_unit_scaling_factor(device_ip, device_id)

        # Read the maximum motor speed and calculate the target velocity
        max_motor_speed = mmw.read_object(device_ip, device_id, 0x6080, 0)
        max_motor_speed_rpm = int(max_motor_speed / si_unit_factor)
        target_velocity_rpm_motor_frame = int(factor_target_vel * max_motor_speed_rpm)

        # Calculate acceleration and deceleration profiles based on the gear ratio and scaling factor
        profile_acceleration_rpmps_motor_frame = int(acceleration_rpm_per_sec * gear_ratio / si_unit_factor)
        profile_deceleration_rpmps_motor_frame = int(deceleration_rpm_per_sec * gear_ratio / si_unit_factor)

        # Write the acceleration, deceleration, and target velocity to the device
        mmw.write_object(device_ip, device_id, 0x6083, 0, profile_acceleration_rpmps_motor_frame)
        mmw.write_object(device_ip, device_id, 0x6084, 0, profile_deceleration_rpmps_motor_frame)
        mmw.write_object(device_ip, device_id, 0x6081, 0, target_velocity_rpm_motor_frame)

        # Set Target Velocity
        mmw.write_object(device_ip, device_id, 0x60FF, 0, target_velocity_rpm_motor_frame)

        # Define modes to test quick stop behavior
        modes = [mmw.PROFILE_VELOCITY_MODE, mmw.CYCLIC_SYNC_VELOCITY_MODE]

        # Loop through each mode and test the quick stop behavior
        for mode in modes:

            # Set device to current mode
            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # Reload the device configuration to apply the changes
            mmw.reload_drive_configuration(device_ip, device_id)

            # Enable operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Collect the velocity data (demand and actual) from the device
            velocity_demand_data, velocity_actual_data = collect_velocity_data(mmw, device_ip, device_id)

            # Compute the error between demand and actual velocity values
            error = np.abs(velocity_demand_data - velocity_actual_data)

            # Calculate the maximum allowed tolerance for the error
            max_tolerance = TOLERANCE * target_velocity_rpm_motor_frame

            # Assert that the maximum error is within the allowed tolerance
            assert max(error) <= abs(max_tolerance), f'Max error {max(error)} exceeds the threshold value {max_tolerance} for {device_name} at position {device_position}.'

            # Wait for 5 seconds before the next iteration
            time.sleep(5)

        logger.info(f"Dual Encoder Phase 1 Passed")

        #------------------------------------------------------------------------------------------------------------------------#
        # Change the encoder source if necessary
        motor_shaft_encoder_index, drive_shaft_encoder_index = mmw.get_encoder_indexes_by_frame(device_ip, device_id)

        # Check what is the initial position and velocity encoder configuration
        position_control_encoder_index = mmw.read_object(device_ip, device_id, 0x2011, 5)
        velocity_control_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)

        # Change the function of motor shaft sensor if it does not have velocity function configured on it
        if position_control_encoder_index != velocity_control_encoder_index:
            mmw.write_object(device_ip, device_id, 0x2011, 5, drive_shaft_encoder_index)
            mmw.write_object(device_ip, device_id, 0x2012, 5, drive_shaft_encoder_index)
            mmw.reload_drive_configuration(device_ip, device_id)

        # Define modes to test quick stop behavior
        modes = [mmw.PROFILE_VELOCITY_MODE, mmw.CYCLIC_SYNC_VELOCITY_MODE]

        # Loop through each mode and test the quick stop behavior
        for mode in modes:

            # Set device to current mode
            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # Reload the device configuration to apply the changes
            mmw.reload_drive_configuration(device_ip, device_id)

            # Enable operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Collect the velocity data (demand and actual) from the device
            velocity_demand_data, velocity_actual_data = collect_velocity_data(mmw, device_ip, device_id)

            # Compute the error between demand and actual velocity values
            error = np.abs(velocity_demand_data - velocity_actual_data)

            # Calculate the maximum allowed tolerance for the error
            max_tolerance = TOLERANCE * target_velocity_rpm_motor_frame

            # Assert that the maximum error is within the allowed tolerance
            assert max(error) <= abs(max_tolerance), f'Max error {max(error)} exceeds the threshold value {max_tolerance} for {device_name} at position {device_position}.'

            # Wait for 5 seconds before the next iteration
            time.sleep(5)

        logger.info(f"Dual Encoder Phase 2 Passed")
