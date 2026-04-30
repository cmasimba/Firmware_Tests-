"""
Positioning modulo functionality
"""

__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2022, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

import random
import logging

"""
Positioning Modulo Functionality Tests

This module contains tests for evaluating the positioning modulo functionality
on Synapticon drives. The tests interact with the device using various SDO (Service Data Object)
indexes and subindexes to read and write configuration and state information.

The main test enables the drive in CSP mode and verifies that when the target position wraps
around the encoder range limit, the motor moves in the direction of the shortest path toward
the demand position. The direction is validated by checking the sign of the demand velocity.

Object Dictionary Access Table

+----------+-----+----------------+---------------------------------------------+
| Index    | Sub | Access         | Purpose                                     |
+==========+=====+================+=============================================+
| 0x607D   | 1/2 | write_object   | Set lower (1) and upper (2) position limits |
| 0x200C   | 0   | write_object   | Set over speed limit                        |
| 0x6080   | 0   | read/write_obj | Read and set max motor speed                |
| 0x6092   | 1   | write_object   | Disable the Feed                            |
| 0x6064   | 0   | read_object    | Read actual position                        |
| 0x607A   | 0   | write_object   | Set target position                         |
| 0x606B   | 0   | read_object    | Read demand velocity                        |
+----------+-----+----------------+---------------------------------------------+
"""
logger = logging.getLogger(__name__)

class TestPositioningModuloShortestWay:

    def test_positioning_modulo_shortest_path(self, mmw, device):
        """
        Test enables the drive in CSP mode while Target position wraps
        around encoder range limit. Motor should start moving in direction of
        the shortest path towards demand position. If that is not the case, test fails.
        Direction is determined by the value of demand velocity.

        Parameters:
        configured_direction (int): Direction to test, either 1 (positive) or -1 (negative).
        """

        # Constants for position limits and direction
        POSITIVE_DIRECTION = 1
        NEGATIVE_DIRECTION = -1
        FEED_DISABLED = 4294967295
        MIN_POSITION_RANGE_LIMIT = -2147483648
        MAX_POSITION_RANGE_LIMIT = 2147483647

        directions = [-1,1]
        # Iterate over each device in the device list
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']
        logger.info(f"Running Modulo Functionality test on {device_name} at position {device_position}...")

        for direction in directions:
            # Disable software position limits during the test by setting them to extreme values
            mmw.write_object(device_ip, device_id, 0x607D, 1, MIN_POSITION_RANGE_LIMIT)  # Set lower limit
            mmw.write_object(device_ip, device_id, 0x607D, 2, MAX_POSITION_RANGE_LIMIT)  # Set upper limit

            # Set Over speed limit to max
            mmw.write_object(device_ip, device_id, 0x200C, 0 , 255)

            # Set max motor speed to 5% of its initial value to reduce movement speed during the test
            max_motor_speed_rpm = mmw.read_object(device_ip, device_id, 0x6080, 0)
            mmw.write_object(device_ip, device_id, 0x6080, 0, int(0.05 * max_motor_speed_rpm))

            # Disable the Feed
            mmw.write_object(device_ip, device_id, 0x6092, 1, FEED_DISABLED)

            # Reload the drive configuration after making changes
            mmw.reload_drive_configuration(device_ip, device_id)

            # Set current position to half of the max. encoder range limit
            if direction == POSITIVE_DIRECTION:
                mmw.set_current_position(device_ip, device_id, int(MAX_POSITION_RANGE_LIMIT / 2))
            elif direction == NEGATIVE_DIRECTION:
                mmw.set_current_position(device_ip, device_id, int(MIN_POSITION_RANGE_LIMIT / 2))

            # Read Actual Position Value
            actual_position = mmw.read_object(device_ip, device_id, 0x6064, 0)

            # Set the Target position so it wraps around the range limit for random number of ticks
            nr_wrapped_ticks = random.randint(2, 100)
            if direction == POSITIVE_DIRECTION:
                target_position = MIN_POSITION_RANGE_LIMIT + nr_wrapped_ticks
            elif direction == NEGATIVE_DIRECTION:
                target_position = MAX_POSITION_RANGE_LIMIT - nr_wrapped_ticks
            else:
                target_position = 0

            # Set target position
            mmw.write_object(device_ip, device_id, 0x607A, 0, target_position)

            # List of modes to test
            modes = [mmw.PROFILE_POSITION_MODE, mmw.CYCLIC_SYNC_POSITION_MODE]

            for mode in modes:

                # Enable the drive and set the operation mode
                mmw.set_mode_of_operation(device_ip, device_id, mode)
                mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)

                # We expect the motor to move in the shortest way towards the demand position
                demand_velocity = mmw.read_object(device_ip, device_id, 0x606B, 0)

                # We can check the sign of the demand velocity value in order to validate the direction
                direction = POSITIVE_DIRECTION if demand_velocity > 0 else NEGATIVE_DIRECTION

                # Assert that the motor moves in the shortest direction towards the target position
                assert direction == direction, \
                    f"Motor at {actual_position} didn't follow the shortest path towards {target_position} for {device_name} at position {device_position}."

                # Disable the drive
                mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)

                logger.info(f"Modulo Functionality Phase {mode} Passed")

