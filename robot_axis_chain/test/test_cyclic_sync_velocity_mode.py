__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

import logging
import pytest
import time
import random
import numpy as np

"""
Cyclic Synchronous Velocity Mode Tests

This module contains tests for evaluating the Cyclic Synchronous Velocity (CSV) mode
on Synapticon drives. The tests interact with the device using various SDO (Service Data Object)
indexes and subindexes to read and write configuration and state information.

The main test executes a bidirectional velocity profile in CSV mode, collects demand and actual
velocity data, computes the velocity error, and ensures the error remains within a defined tolerance.
Additionally, the tests verify the correct transition of the device to the Quick Stop state.

Object Dictionary Access Table

+----------+-----+--------------+---------------------------------------------+
| Index    | Sub | Access       | Purpose                                     |
+==========+=====+==============+=============================================+
| 0x2011   | 5   | read_object  | Velocity encoder index                      |
| 0x6080   | 0   | read_object  | Max motor speed                             |
| 0x606B   | 0   | read_object  | Velocity demand data                        |
| 0x606C   | 0   | read_object  | Actual velocity data                        |
| 0x6041   | 0   | read_object  | Statusword (Quick Stop check)               |
| 0x605A   | 0   | write_object | Quick stop option                           |
| 0x60FF   | 0   | write_object | Target velocity                             |
| 0x607E   | 0   | write_object | Polarity                                    |
| 0x2013   | 1   | write_object | Gain scheduling enable/disable              |
+----------+-----+--------------+---------------------------------------------+
"""

logger = logging.getLogger(__name__)

TOLERANCE                   = 0.05
POLARITY_NORMAL             = 0
VELOCITY_POLARITY_INVERTED  = 64
MASK_QSA                    = 0b00011111
STATUSWORD_QSA              = 0b00010111


def collect_velocity_data(mmw, device_ip, device_id):
    """
    Collects velocity demand and actual velocity data from the device.
    """

    # Initialize lists to store the demand velocity data and the actual velocity data
    velocity_demand_data = []
    velocity_actual_data = []

    # Loop to collect data 100 times
    for _ in range(0, 100):
        # Read the velocity demand data (using object 0x606B)
        # Append the value to the velocity_demand_data list
        velocity_demand_data.append(mmw.read_object(device_ip, device_id, 0x606B, 0))

        # Read the actual velocity data (using object 0x606C)
        # Append the value to the velocity_actual_data list
        velocity_actual_data.append(mmw.read_object(device_ip, device_id, 0x606C, 0))

    # Convert the lists of velocity data into NumPy arrays for further processing
    # This allows easier manipulation, math operations, and analysis later
    return np.array(velocity_demand_data), np.array(velocity_actual_data)

class TestCyclicVelocityProfileMode:
    """
    Test class to execute and evaluate cyclic velocity profile mode.
    This mode evaluates the behavior of drives with bidirectional velocity trajectories
    in CSV mode and checks for tolerance between demand and actual velocities.
    """

    @pytest.mark.parametrize("scale_target_velocity", [random.uniform(0.3, 0.5)])
    @pytest.mark.parametrize("polarity",              [POLARITY_NORMAL,VELOCITY_POLARITY_INVERTED])
    def test_cyclic_sync_velocity_mode(self, mmw, device, scale_target_velocity, polarity):
        """
        This test moves the drives in a cyclic velocity trajectory, evaluates the behavior of the
        drive system, and checks if the error between the demand and actual velocity is within tolerance.

        The test covers:
        1. Transition from Quick Stop Active state to Operational Enabled state.
        2. Verification of velocity profile and comparison with the target.
        3. Evaluation of gain scheduling configuration and proper operation.
        """

        # Loop through each device in the device list
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(f"Running Cyclic Velocity Profile Mode on {device_name} at position {device_position}...")

        # Retrieve the encoder resolution for the device
        velocity_encoder_index = mmw.read_object(device_ip, device_id, 0x2011, 5)

        # Check if the encoder is enabled, skip the test if not
        if not mmw.is_encoder_enabled(device_ip, device_id, velocity_encoder_index):
            logger.warning(f"Skipping test for {device_name} at position {device_position} as no encoders are available.")
            pytest.skip(f"Skipping test for {device_name} at position {device_position} as no encoders are available.")

        # Set quick stop option to 6
        mmw.write_object(device_ip, device_id, 0x605A, 0, 6)

        # Retrieve the maximum motor speed (in user-defined units)
        max_motor_speed = mmw.read_object(device_ip, device_id, 0x6080, 0)

        # Get the gear ratio for the device
        gear_ratio = mmw.get_gear_ratio(device_ip, device_id)

        # Calculate target velocity based on the input scale and max motor speed
        target_velocity = round(scale_target_velocity * max_motor_speed / gear_ratio)

        # Set the target velocity in the device (velocity signal generator)
        mmw.write_object(device_ip, device_id, 0x60FF, 0, target_velocity)

        # Set the polarity for the velocity control
        mmw.write_object(device_ip, device_id, 0x607E, 0, polarity)

        # Enable or disable gain scheduling depending on the parameter
        mmw.write_object(device_ip, device_id, 0x2013, 1, 0)

        # Set the device mode to CYCLIC_SYNC_VELOCITY_MODE
        mmw.set_mode_of_operation(device_ip, device_id, mmw.CYCLIC_SYNC_VELOCITY_MODE)

        # Reload the drive configuration after changing the mode
        mmw.reload_drive_configuration(device_ip, device_id)

        # Loop through each mode and test the quick stop behavior
        for _ in range(0, 2):

            # Enable operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Collect the velocity demand and actual velocity data
            velocity_demand_data, velocity_actual_data = collect_velocity_data(mmw, device_ip, device_id)

            # Compute the error between the demand and actual velocity
            error = np.abs(velocity_demand_data - velocity_actual_data)

            # Calculate the maximum allowed tolerance
            max_tolerance = TOLERANCE * target_velocity

            # Assert that the error is within the allowable tolerance
            assert max(error) <= abs(max_tolerance), f'Max error {max(error)} exceeds the threshold value {max_tolerance} for {device_name} at position {device_position}.'

            # Set the device to Quick Stop Active state
            mmw.set_device_state(device_ip, device_id, mmw.QUICK_STOP_ACTIVE)

            # Check whether the device reached Quick Stop state
            status = mmw.read_object(device_ip, device_id, 0x6041, 0)
            assert status & MASK_QSA == STATUSWORD_QSA, f"Device {device_name} at position {device_position} didn't reach Quick stop"

            # Enable operation
            mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)

            # Wait for 5 seconds to allow the system to transition
            time.sleep(5)
