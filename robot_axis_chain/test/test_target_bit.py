__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2024, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

import time
import logging
import pytest
import random

"""
Target Reached Bit Tests

This module contains tests for evaluating the Target Reached Bit functionality on Synapticon drives.
The tests interact with the device using various SDO (Service Data Object) indexes and subindexes to
read and write configuration and state information.

The main test sets the device into Cyclic Synchronous Torque, Velocity, and Position modes, configures
target parameters, and verifies the correct behavior of the Target Reached Bit under different window
configurations. The test ensures that the bit is set or cleared as expected and that the device transitions
through the required states.

Object Dictionary Access Table

+----------+-----+--------------+---------------------------------------------+
| Index    | Sub | Access       | Purpose                                     |
+==========+=====+==============+=============================================+
| 0x6072   | 0   | read_object  | Maximum torque                              |
| 0x6071   | 0   | write_object | Target torque                               |
| 0x60B2   | 0   | write_object | Torque offset                               |
| 0x2014   | 1   | write_object | Torque window                               |
| 0x2014   | 2   | write_object | Torque window time                          |
| 0x6080   | 0   | read_object  | Maximum motor speed                         |
| 0x60FF   | 0   | write_object | Target velocity                             |
| 0x60B1   | 0   | write_object | Velocity offset                             |
| 0x606D   | 0   | write_object | Velocity window                             |
| 0x606E   | 0   | write_object | Velocity window time                        |
| 0x2012   | 9   | read_object  | Position controller encoder index           |
| <dynamic>| 3   | read_object  | Encoder resolution (object index is dynamic)|
| 0x6064   | 0   | read_object  | Actual position                             |
| 0x607A   | 0   | write_object | Target position                             |
| 0x6067   | 0   | write_object | Position window                             |
| 0x6068   | 0   | write_object | Position window time                        |
| 0x6041   | 0   | read_object  | Statusword (Target Reached Bit)             |
+----------+-----+--------------+---------------------------------------------+
"""

logger = logging.getLogger(__name__)

# Constants for disabling torque and position control
DISABLE_VALUE = 65535
POSITION_DISABLE_VALUE = 4294967295

def set_torque_parameter(mmw, device_ip, device_id, torque_window):
    """
    Set the target torque for a motor device by scaling the maximum torque with a random value between 0.1, 0.2, or 0.3.
    It also sets the torque offset, disables the torque window, and sets the torque window time to 0.
    """
    # Generate a random scale factor between 0.01, 0.02, or 0.03
    scale_target_torque = random.choice([0.01, 0.02, 0.03])
    
    # Read the maximum torque from the device
    max_torque = mmw.read_object(device_ip, device_id, 0x6072, 0)
    
    # Calculate the target torque by scaling the maximum torque with the random scale factor
    target_torque = round(scale_target_torque * max_torque)
    
    # Set the target torque to the device
    mmw.write_object(device_ip, device_id, 0x6071, 0, target_torque)
    
    # Set the torque offset to 0, disable the torque window, and set torque window time to 0
    mmw.write_object(device_ip, device_id, 0x60B2, 0, 0)  # Torque Offset
    mmw.write_object(device_ip, device_id, 0x2014, 1, torque_window)  # Torque Window
    mmw.write_object(device_ip, device_id, 0x2014, 2, 1)  # Torque Window time
    
def set_velocity_parameter(mmw, device_ip, device_id, velocity_window):
    """
    Set the target velocity for a motor device by scaling the maximum motor speed with a random factor 
    and setting the velocity window.
    """
    # Get the gear ratio factor for the motor
    gear_ratio_factor = mmw.get_gear_ratio(device_ip, device_id)
    
    # Generate a random scale factor between 0.01, 0.02, or 0.03
    scale_target_velocity = random.choice([0.01, 0.02, 0.03])

    # Read the maximum motor speed
    max_motor_speed = mmw.read_object(device_ip, device_id, 0x6080, 0)
    
    # Calculate the target velocity based on the maximum motor speed and gear ratio
    target_velocity = round(scale_target_velocity * max_motor_speed / gear_ratio_factor)
    
    # Set the target velocity to the device
    mmw.write_object(device_ip, device_id, 0x60FF, 0, target_velocity)

    # Set the velocity offset, disable the velocity window, and set the velocity window time to 0
    mmw.write_object(device_ip, device_id, 0x60B1, 0, 0)  # Velocity Offset
    mmw.write_object(device_ip, device_id, 0x606D, 0, velocity_window)  # Velocity Window
    mmw.write_object(device_ip, device_id, 0x606E, 0, 1)  # Velocity Window time

def set_position_parameter(mmw, device_ip, device_id, position_window):
    """
    Set the target position for the motor device by calculating a new position based on encoder resolution.
    Also configures the position window and sets the position window time.
    """
    # Read the encoder resolution index for the position controller
    position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)
    
    # Check if the encoder is enabled, and if not, fail the test
    if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
        pytest.fail("Position controller encoder is not enabled")
    
    # Get the encoder configuration object and resolution
    position_encoder_object = mmw.get_encoder_config_object(position_encoder_index)
    resolution = mmw.read_object(device_ip, device_id, position_encoder_object, 3)
    
    # Calculate the target position as the actual position + 2x resolution
    actual_position = mmw.read_object(device_ip, device_id, 0x6064, 0)
    
    # Read the gear ratio to adjust the position calculation
    gear_ratio_factor = mmw.get_gear_ratio(device_ip, device_id)
    
    # Set the direction for target position (+1 for positive, -1 for negative direction)
    direction = 1 if actual_position > 0 else -1
    target_position = actual_position + direction * round(resolution / gear_ratio_factor)
    
    # Set the target position to the device
    mmw.write_object(device_ip, device_id, 0x607A, 0, target_position)

    # Set the position window value (disable position window if DISABLE_VALUE is passed)
    if position_window == DISABLE_VALUE:
        mmw.write_object(device_ip, device_id, 0x6067, 0, POSITION_DISABLE_VALUE)
    else:
        mmw.write_object(device_ip, device_id, 0x6067, 0, position_window)
    
    # Set position offset and disable the position window time
    mmw.write_object(device_ip, device_id, 0x6068, 0, 1)  # Position Window time

def is_target_reached_bit(mmw, device_ip, device_id):
    """
    Reads the target reached bit from the device to check if the target has been reached.
    """
    # Read the fault status from object 0x6041, and check if bit 10 is set (Target Reached Bit)
    target_reached_bit = (mmw.read_object(device_ip, device_id, 0x6041, 0) >> 10) & 1

    # Return 1 if the bit is set (target reached), otherwise 0
    return target_reached_bit

class TestTargetBit:
    """
    Test the functionality of the Target Reached Bit in different operating modes.
    This test will set various device parameters and check if the Target Reached Bit behaves as expected.
    """

    @pytest.mark.parametrize("window", [DISABLE_VALUE, int(random.uniform(0, 100))])
    def test_target_reached_bit_csv(self, mmw, device, window):
        """
        This test validates the behavior of the Target Reached Bit in different operating modes.

        Steps:
        1. Sets the device in one of the operating modes (Cyclic Sync Torque, Velocity, Position).
        2. Configures target torque, velocity, or position.
        3. Verifies if the Target Reached Bit is set correctly for each mode and window configuration.
        """
        # Timeout for the test loop
        TRAJ_TIME_OUT_SEC = 3

        # Iterate over each device in the device list and apply the test
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']
        logger.info(f"Running target bit test on {device_name} at position {device_position}...")

        # Define the modes to test: Torque, Velocity, and Position modes
        modes = [mmw.CYCLIC_SYNC_TORQUE_MODE, mmw.CYCLIC_SYNC_VELOCITY_MODE, mmw.CYCLIC_SYNC_POSITION_MODE]

        # Iterate through each mode to test the behavior
        for mode in modes:

            # Set the mode of operation for the device
            mmw.set_mode_of_operation(device_ip, device_id, mode)

            # Set the respective parameters based on the mode
            if mode == mmw.CYCLIC_SYNC_TORQUE_MODE:
                set_torque_parameter(mmw, device_ip, device_id, window)
            elif mode == mmw.CYCLIC_SYNC_VELOCITY_MODE:
                set_velocity_parameter(mmw, device_ip, device_id, window)
            elif mode == mmw.CYCLIC_SYNC_POSITION_MODE:
                set_position_parameter(mmw, device_ip, device_id, window)

            # Enable the device for operation
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

            # Set a timeout for the test duration
            time_out = time.time() + TRAJ_TIME_OUT_SEC

            # Check the Target Reached Bit status
            while True:
                status = is_target_reached_bit(mmw, device_ip, device_id)

                # Check if the status matches the expected value
                if status == 0 and window == DISABLE_VALUE:
                    logger.info(f"Test Passed for {mode} in Window disable mode")
                    break
                elif status == 1 and window != DISABLE_VALUE:
                    logger.info(f"Test Passed for {mode} in Window Enable mode")
                    break

                # If timeout occurs, fail the test
                if time.time() > time_out:
                    pytest.fail(f"Test failed in {mode} for device {device_name} at position {device_position} due to timeout.")

                # Small delay to avoid excessive polling
                time.sleep(0.001)

            # Set the device to shutdown state after the test
            mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)

            # Allow time for the shutdown operation to complete
            time.sleep(5)
