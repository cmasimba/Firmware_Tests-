__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""
Diagnostic Test

This script provides a suite of diagnostic tests designed to validate the functionality of motor devices
within a motor control system. These tests cover various diagnostic procedures related to motor parameters,
such as phase detection, resistance measurement, inductance measurement, pole pair detection, phase order detection,
commutation angle offset, and torque constant measurement.

The diagnostics tests are executed through a series of OS commands sent to the motor devices. The tests ensure that the
motor devices respond correctly to these diagnostic commands and that the expected results are returned.

Object Dictionary Access Table
+------------+-----+--------------+-----------------------------------------------+
| Index      | Sub | Access       | Purpose                                       |
+============+=====+==============+===============================================+
| 0x605A     | 0   | write_object | Quick stop option code                        |
| 0x2004     | 7   | write_object | Brake control                                 |
| 0x6041     | 0   | read_object  | Statusword (used to check device state)       |
"""

import logging
import time
import pytest

logger = logging.getLogger(__name__)

STATE_POLL_INTERVAL_SEC = 0.5
STATE_POLL_TIMEOUT_SEC  = 15


def wait_for_operation_enabled(mmw, device_ip, device_id, device_name):
    """Poll until the device confirms OPERATION_ENABLED state or fail after timeout.

    The Safe Motion (ECANSM) variant performs additional safety checks during state
    transitions, so it may not be ready immediately after set_device_state returns.
    """
    deadline = time.monotonic() + STATE_POLL_TIMEOUT_SEC
    while time.monotonic() < deadline:
        if mmw.get_device_state(device_ip, device_id) == mmw.OPERATION_ENABLED:
            return
        time.sleep(STATE_POLL_INTERVAL_SEC)
    pytest.fail(f"Device {device_name} ({device_id}) did not reach OPERATION_ENABLED within {STATE_POLL_TIMEOUT_SEC}s")


def wait_for_diagnostics_mode(mmw, device_ip, device_id, device_name):
    """Poll 0x6061 (modes of operation display) until the device confirms DIAGNOSTICS_MODE.

    set_mode_of_operation() only writes the desired mode (0x6060); the device
    acknowledges the actual active mode via 0x6061.  On Safe Motion devices
    this handshake can take several seconds because the safety subsystem must
    also be notified before OS diagnostic commands are accepted.
    """
    deadline = time.monotonic() + STATE_POLL_TIMEOUT_SEC
    while time.monotonic() < deadline:
        active_mode = mmw.read_object(device_ip, device_id, 0x6061, 0)
        if active_mode == mmw.DIAGNOSTICS_MODE:
            return
        time.sleep(STATE_POLL_INTERVAL_SEC)
    active_mode = mmw.read_object(device_ip, device_id, 0x6061, 0)
    pytest.fail(
        f"Device {device_name} ({device_id}) did not confirm DIAGNOSTICS_MODE in 0x6061 "
        f"within {STATE_POLL_TIMEOUT_SEC}s (last read: {active_mode})"
    )

MASK_QSA                    = 0b00011111
STATUSWORD_QSA              = 0b00010111

# Command mappings for each diagnostic
diagnostics = [
    #Commands                  #Code                    # Message
    ("6, 0, 0, 0, 0, 0, 0, 0", 'phaseOpened'           , "Open Phase Detection "        ),
    ("8, 0, 0, 0, 0, 0, 0, 0", 'phaseResistance'       , "Phase Resistance Measurement "),
    ("9, 0, 0, 0, 0, 0, 0, 0", 'phaseInductance'       , "Phase Inductance Measurement "),
    ("7, 0, 0, 0, 0, 0, 0, 0", 'numberOfPolePairs'     , "Pole Pair Detection          "),
    ("4, 0, 0, 0, 0, 0, 0, 0", 'motorPhaseOrder'       , "Phase Order Detection "       ),
    ("5, 0, 0, 0, 0, 0, 0, 0", 'commutationAngleOffset', "Offset Detection Measurement "),
    ("10, 0, 0, 0, 0, 0, 0, 0", 'torqueConstant'       , "Torque Constant Measurement " ),
]

def run_diagnostics_command(mmw, device_ip, device_id, command, check_key, message):
    """Generic function to run a diagnostic command and validate its response."""

    # Send the command and get the response
    response = mmw.run_os_command(device_ip, device_id, command)

    # Check if the key exists in the response
    if check_key in response:
        logger.info(f"{message} passed")
    else:
        pytest.fail(f"{message} failed for device {device_id}. Response: {response}")

class TestDiagnostics:
    """Check basic functionality of diagnostics OS commands."""

    def test_diagnostics(self, mmw, device):
        """Configure and start different motor diagnostics"""

        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']

        logger.info(f"Running diagnostics test on {device_name} at position {device_position}...")

        # Configure the quick stop procedure to quick stop active
        mmw.write_object(device_ip, device_id, 0x605A, 0, 6)

        # Set the mode of operation for the device
        mmw.set_mode_of_operation(device_ip, device_id, mmw.DIAGNOSTICS_MODE)

        # Enable the motor operation after configuration
        mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)
        wait_for_operation_enabled(mmw, device_ip, device_id, device_name)

        # Confirm the device has actually applied DIAGNOSTICS_MODE (0x6061 display register).
        # Safe Motion devices require additional time for the safety subsystem to acknowledge
        # the mode change before OS diagnostic commands can be accepted.
        wait_for_diagnostics_mode(mmw, device_ip, device_id, device_name)

        # Check if brakes are available on the device, skip test if no brakes
        if mmw.has_brake(device_ip, device_id):
            mmw.write_object(device_ip, device_id, 0x2004, 7, 2)

        # Run all diagnostic commands normally
        for command, check_key, message in diagnostics:
            run_diagnostics_command(mmw, device_ip, device_id, command, check_key, message)

            # Executes a offset detection procedure, and evaluates behavior after transition from Quick stop active to Op Enabled state.
            mmw.set_device_state(device_ip, device_id, mmw.QUICK_STOP_ACTIVE)

            # Check whether the drive is in quick stop state or not
            status = mmw.read_object(device_ip, device_id, 0x6041, 0)
            assert status & MASK_QSA == STATUSWORD_QSA, f"Device {device_name} at position {device_position} didn't reach Quick stop"

            # Enable the motor operation after configuration
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)
            wait_for_operation_enabled(mmw, device_ip, device_id, device_name)
