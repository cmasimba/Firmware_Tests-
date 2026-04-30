__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import logging
import random
import time

"""
State Machine Tests

This module contains automated tests for validating the state machine functionality
of Synapticon motor control systems. The tests verify correct transitions between
various operational and fault states by interacting with the device using SDO
(Service Data Object) indexes and subindexes to read and write configuration and
state information.

The main test covers transitions such as Switch On Disable, Ready to Switch On,
Switch On, Operation Enabled, Quick Stop, and fault conditions. It ensures that
the device responds as expected to control word changes and fault injections,
and that recovery from fault states returns the device to a safe state.

Object Dictionary Access Table

+-------------+-----+--------------+-------------------------------------------+
| Index       | Sub | Access       | Purpose                                   |
+=============+=====+==============+===========================================+
| 0x6040      | 0   | write_object | Control word/state                        |
| 0x6041      | 0   | read_object  | Status word/state                         |
| 0x6060      | 0   | write_object | Mode of operation                         |
| 0x605A      | 0   | write_object | Quick stop option code                    |
| 0x2006      | 2   | read_object  | Fault injection value                     |
| 0x2006      | 2   | write_object | Fault injection value                     |
+-------------+-----+--------------+-------------------------------------------+
"""


# Initialize logger
logger = logging.getLogger(__name__)

# Define the transition sequence (from -> to)
operatinal_state_transitions = [
    # Column Descriptions:
    # from_state_binary    - The current state in binary representation
    # to_state_binary      - The next state in binary representation
    # expected_status      - A binary value indicating the expected status for the transition
    # from_state           - A human-readable string for the current state
    # to_state             - A human-readable string for the next state

    # Transition Level 1 (Switch On Disable -> Ready to Switch On)
    (0b00000000, 0b00000110, 0b00100001, "Switch On Disable", "Ready to Switch On"),
    (0b00000110, 0b00000000, 0b01000000, "Ready to Switch On", "Switch On Disable"),
    (0b00000000, 0b00000110, 0b00100001, "Switch On Disable", "Ready to Switch On"),

    # Transition Level 2 (Ready to Switch On -> Switch On)
    (0b00000110, 0b00000111, 0b00100011, "Ready to Switch On", "Switch On"),
    (0b00000111, 0b00000110, 0b00100001, "Switch On", "Ready to Switch On"),
    (0b00000110, 0b00000111, 0b00100011, "Ready to Switch On", "Switch On"),

    # Transition Level 3
    (0b00000111, 0b00000000, 0b01000000, "Switch On", "Switch On Disable"),
    (0b00000000, 0b00000110, 0b00100001, "Switch On Disable", "Ready to Switch On"),
    (0b00000110, 0b00000111, 0b00100011, "Ready to Switch On", "Switch On"),

    # Transition Level 4
    (0b00000111, 0b00001111, 0b00010011, "Switch On", "Operation Enabled"),
    (0b00001111, 0b00000111, 0b00100011, "Operation Enabled", "Switch On"),
    (0b00000111, 0b00001111, 0b00100111, "Switch On", "Operation Enabled"),

    # Transition Level 5
    (0b00001111, 0b00000000, 0b01000000, "Operation Enabled", "Switch On Disable"),
    (0b00000000, 0b00000110, 0b00100001, "Switch On Disable", "Ready to Switch On"),
    (0b00000110, 0b00000111, 0b00100011, "Ready to Switch On", "Switch On"),
    (0b00000111, 0b00001111, 0b00100111, "Switch On", "Operation Enabled"),

    # Transition Level 6
    (0b00001111, 0b00000110, 0b00100001, "Operation Enabled", "Ready to Switch On"),
    (0b00000110, 0b00000111, 0b00100011, "Ready to Switch On", "Switch On"),
    (0b00000111, 0b00001111, 0b00100111, "Switch On", "Operation Enabled"),

    # Transition Level 7
    (0b00001111, 0b00000010, 0b00000111, "Operation Enabled", "Quick Stop State"),
    (0b00000010, 0b00001111, 0b00100111, "Quick Stop State", "Operation Enabled"),
    (0b00001111, 0b00000010, 0b00000111, "Operation Enabled", "Quick Stop State"),

    # Transition Level 8
    (0b00000010, 0b00000000, 0b01000000, "Quick Stop State", "Switch On Disable"),
]

class TestStateMachine:
    """
    Class to validate the functionality of the motor control state machine.

    This test class checks the behavior of the motor during transitions between various operational states and fault conditions.
    """

    def test_state_machine(self, mmw, device):
        """
        Automated test for verifying state machine transitions for motor control.

        The test verifies the following transitions:
        1. Switch On Disable        -> Ready to Switch On
        2. Ready to Switch On       -> Switch On Disable
        3. Ready to Switch On       -> Switch On
        4. Switch On                -> Ready to Switch On
        5. Switch On                -> Ready to Switch On Disable
        6. Switch On                -> Operation Enabled
        7. Operation Enabled        -> Switch On
        8. Operation Enabled        -> Switch On Disable
        9. Operation Enabled        -> Ready to Switch On
        10. Operation Enabled       -> Quick Stop State
        11. Quick Stop Active State -> Operation Enabled
        12. Quick Stop Active State -> Switch On Disable

        Fault states to be verified:
        1. Fault State in Switch On Disable state
        2. Fault State in Ready to Switch On state
        3. Fault State in Switch On state
        4. Fault State in Ready to Quick Stop state

        The transitions are tested by changing modes and verifying status word values.
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info(f"Running state machine test on {device_name} at position {device_position}...")

        logger.info("\nPhase 1: Testing the transitions of normal operational states within the state machine.")

        # Set device to Quick Stop mode initially, so that it can don't change directly to the switch on disable
        mmw.write_object(device_ip, device_id, 0x605A, 0, 6)
        mmw.write_object(device_ip, device_id, 0x6060, 0, 1) # Enable mode of operation
        mmw.write_object(device_ip, device_id, 0x6040, 0, 0) # Current state to switch on disable

        # Set to track already tested transitions to avoid redundancy
        tested_transitions = set()

        # Phase 1: Loop through the different state operatinal_state_transitions and verify each
        for from_state, to_state, expected_status, from_state_str, to_state_str in operatinal_state_transitions:

            # Use a tuple of from_state and to_state to uniquely identify the transition
            transition_key = (from_state, to_state)

            # Set the device's control word to the "from" state
            mmw.write_object(device_ip, device_id, 0x6040, 0, to_state)

            # Skip the transition if it has already been tested
            if transition_key in tested_transitions:
                continue

            logger.info(f"Testing transition: {from_state_str} -> {to_state_str}")

            # Implement delay to simulate real-world conditions
            time.sleep(random.uniform(0.5, 1))

            # Fetch current status word
            current_status = mmw.read_object(device_ip, device_id, 0x6041, 0)

            # Assert to compare the status word with the expected state
            assert (expected_status & current_status) == expected_status, \
                f"Test Failed: Expected status {expected_status}, but got {current_status}"

            # Mark this transition as tested
            tested_transitions.add(transition_key)

        logger.info("\nPhase 2: Testing the transitions between operational states and fault state.")

        # CLear to track already tested transitions to avoid redundancy
        tested_transitions.clear()

        # Now, testing fault states by setting the device into a fault condition
        for from_state, to_state, expected_status, from_state_str, to_state_str in operatinal_state_transitions:

            # Use a tuple of from_state and to_state to uniquely identify the transition
            transition_key = (from_state, to_state)

            # Set the device's control word to the "from" state
            mmw.write_object(device_ip, device_id, 0x6040, 0, to_state)

            # Skip the transition if it has already been tested
            if transition_key in tested_transitions:
                continue

            logger.info(f"Testing transition: {to_state_str} -> Fault state")

            # Trigger a fault (e.g., force a fault state by setting a fault condition)
            current_value = mmw.read_object(device_ip, device_id, 0x2006, 2)
            mmw.write_object(device_ip, device_id, 0x2006, 2, 1)

            time.sleep(random.uniform(2, 5))

            # Verify the device is in a fault state
            assert mmw.has_fault(device_ip, device_id), f"Test Failed: Device did not enter fault state."

            logger.info(f"Testing transition: Fault state -> Switch On Disable...")

            # Reset the fault condition (clear the fault)
            mmw.write_object(device_ip, device_id, 0x2006, 2, current_value)

            # Reload the Drive
            mmw.reload_drive_configuration(device_ip, device_id)

            # Verify the device has recovered to "Switch On Disable" state
            recovery_status = mmw.read_object(device_ip, device_id, 0x6041, 0)
            assert (recovery_status & 0b01000000) == 0b01000000, \
                f"Test Failed: After fault reset, device did not return to 'Switch On Disable' state. Status: {recovery_status}"

            # Mark this transition as tested
            tested_transitions.add(transition_key)
