__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

"""
Open Loop Field Mode Tests

This module contains tests for evaluating the Open Loop Field mode
on Synapticon drives. The tests configure the drive to operate in open-loop field mode,
set relevant parameters, and verify that the target is reached within a specified time.
The tests interact with the device using various SDO (Service Data Object) indexes and subindexes
to read and write configuration and state information.

Object Dictionary Access Table

+----------+-----+--------------+---------------------------------------------+
| Index    | Sub | Access       | Purpose                                     |
+==========+=====+==============+=============================================+
| 0x2003   | 1   | read_object  | Pole pairs                                  |
| 0x6080   | 0   | read_object  | Mechanical speed (RPM)                      |
| 0x605A   | 0   | write_object | Quick stop option code                      |
+----------+-----+--------------+---------------------------------------------+
"""

import logging
import pytest
import time


# Logger setup for logging messages during the test process
logger = logging.getLogger(__name__)

# Timeout Configuration (in seconds)
TIMEOUT_REACH_TARGET_SECONDS = 60

def configure_open_loop_field_controller(mmw, device_ip, device_id):
    """
    Configures the parameters required for the open-loop field controller.

    Returns:
    - A tuple containing the calculated configuration parameters (angles, speed, acceleration, etc.).
    """
    # Constants for the motor setup
    pole_pairs = mmw.read_object(device_ip, device_id, 0x2003, 1)
    logger.info("Pole pairs: %s ", pole_pairs)
    number_of_revolutions = 300

    #Scale mechanical revolutions to maintain a constant elctrical angle across all the devices
    #From Electrical angle = 2 * pi * Pole pairs * Mechanical revolutions
    # We want constant electrical angle, so: revolutions = target_electrical_angle / (2π × pole_pairs)
    base_electric_angle_revolutions = 300*7
    number_of_revolutions = (base_electric_angle_revolutions / pole_pairs) if pole_pairs > 0 else number_of_revolutions

    # Read the mechanical speed in RPM and convert to RPS (revolutions per second)
    mechanical_speed_rpm = mmw.read_object(device_ip, device_id, 0x6080, 0)
    mechanical_speed_rpm = mechanical_speed_rpm/1000
    mechanical_speed_rps = mechanical_speed_rpm / 60

    # Start and end angles in milli-radians
    angle_start_milli_radian = 0
    angle_end_milli_radian = int(2 * 3.14 * pole_pairs * 1000 * number_of_revolutions)  

    # Maximum rotational speed in radians per second
    max_rotational_speed_rad_per_second = int(2 * 3.14 * pole_pairs * mechanical_speed_rps)  

    # Rotational acceleration in radians per squared second
    rotational_acceleration_rad_per_squared_second = 50 

    # Length configuration (based on current)
    length_start_per_thousand_rated_current = 0
    length_end_per_thousand_rated_current = 1000
    length_speed_per_thousand_rated_current_per_second = int(5 * length_end_per_thousand_rated_current / 0.001) 

    angle_resolution = 4096
    angle_start_milli_tick = int((angle_start_milli_radian / 1000) * (angle_resolution / (2 * 3.14)) * 1000)
    angle_end_milli_tick = int((angle_end_milli_radian / 1000) * (angle_resolution / (2 * 3.14)) * 1000)

    # Return the parameters as a tuple for further processing
    return (angle_start_milli_radian,
            angle_end_milli_radian,
            max_rotational_speed_rad_per_second,
            rotational_acceleration_rad_per_squared_second,
            length_start_per_thousand_rated_current,
            length_end_per_thousand_rated_current,
            length_speed_per_thousand_rated_current_per_second)

def set_open_loop_field_mode_parameter(mmw, device_ip, device_id, index, value):
    """
    Generic function to set various parameters for the OpenLoopFieldMode profiler.
    """
    # Ensure the value is within acceptable range for uint32 (0 to 0xFFFFFFFF)
    if not (0 <= value <= 0xFFFFFFFF):
        raise ValueError(f"Value {value} is out of range for a 32-bit unsigned integer")

    # The value is split from least significant byte (b5) to the most significant byte (b2)
    b5 = value & 0x000000FF
    b4 = (value & 0x0000FF00) >> 8
    b3 = (value & 0x00FF0000) >> 16
    b2 = (value & 0xFF000000) >> 24

    # Construct the command as a string
    command = f"2, {index}, {b2}, {b3}, {b4}, {b5}, 0, 0"

    # Send the command to the device and capture the response
    response = mmw.run_os_command(device_ip, device_id, command)

    # Check if the response indicates success
    if "openLoopFieldMode" in response:
        logger.info(f"Parameter with index {index} set to {value} successfully.")
    else:
        # Fail the test if the parameter could not be set
        pytest.fail(f"Failed to set parameter with index {index} for device {device_id}. Response: {response}")

def is_target_reached_bit(mmw, device_ip, device_id, timeout_reach_target, device_name, device_position, time_start):
    """
    Wait for the target to be reached. If the target is reached within the given timeout, it logs a success message.
    If the target is not reached within the timeout, it fails the test.
    """
    while True:

        # Check if the target has been reached and if the current time is before the timeout
        if mmw.is_target_bit_high(device_ip, device_id) and time.time() < timeout_reach_target:
            logger.info(f"Test Open Loop Field passed with in {time.time() - time_start}s")
            break

        # If the timeout is exceeded, fail the test
        if time.time() > timeout_reach_target:
            pytest.fail(f"Target is not reached in expected time for {device_name} at position {device_position}.")

class TestOpenLoopField:
    def test_openloopfield(self, mmw, device):
        """
        Test the open-loop field mode operation for a list of devices.

        The test follows these steps:
        1. Set the configuration for open-loop-field control on the device.
        2. Enable the drive in open-loop-field mode.
        3. Monitor the status word and specifically check the "target_reached" bit.

        If the "target_reached" bit changes to 1 within 10 seconds, the test is passed.
        Otherwise, the test fails. The configuration of the open loop field mode profiler
        must be such that it finishes its profile within 10 seconds.
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(f"Running Open Loop Field test on {device_name} at position {device_position}...")

        # Configure the quick stop procedure to quick stop active
        mmw.write_object(device_ip, device_id, 0x605A, 0, 2)

        # Set the device's operating mode to open-loop-field mode
        mmw.set_mode_of_operation(device_ip, device_id, mmw.OPEN_LOOP_FIELD_MODE)

        # Call the function to configure the controller and unpack the returned values
        (
            angle_start_milli_radian,
            angle_end_milli_radian,
            max_rotational_speed_rad_per_second,
            rotational_acceleration_rad_per_squared_second,
            length_start_per_thousand_rated_current,
            length_end_per_thousand_rated_current,
            length_speed_per_thousand_rated_current_per_second
        ) = configure_open_loop_field_controller(mmw, device_ip, device_id)

        # List of parameters and their corresponding indices
        parameters = [
            (angle_start_milli_radian,                           0),
            (angle_end_milli_radian,                             1),
            (max_rotational_speed_rad_per_second,                2),
            (rotational_acceleration_rad_per_squared_second,     3),
            (length_start_per_thousand_rated_current,            4),
            (length_end_per_thousand_rated_current,              5),
            (length_speed_per_thousand_rated_current_per_second, 6)
        ]

        # Set each parameter using the generic function
        for value, index in parameters:
            set_open_loop_field_mode_parameter(mmw, device_ip, device_id, index, value)

        # Enable motor operation after configuration
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

        """ Check if the target is reached within 60 seconds """
        timeout_reach_target = time.time() + TIMEOUT_REACH_TARGET_SECONDS
        time_start = time.time()

        # verify whether target bit is reached or not
        is_target_reached_bit(mmw, device_ip, device_id, timeout_reach_target, device_name, device_position, time_start)

        # Test transition 16: Perform offset detection and check the behavior after transition from quick stop to operation enabled.
        mmw.set_device_state(device_ip, device_id, mmw.QUICK_STOP_ACTIVE)
        time.sleep(3)
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

        # Check if target is reached again after transition
        timeout_reach_target = time.time() + TIMEOUT_REACH_TARGET_SECONDS
        time_start = time.time()

        # verify whether target bit is reached or not
        is_target_reached_bit(mmw, device_ip, device_id, timeout_reach_target, device_name, device_position, time_start)
