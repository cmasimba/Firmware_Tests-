"""Test SMM safety user password change via HTTP API.

Objects Used:
+-------------------+---------+---------------------------------------------------------------+
| Name              | Access  | Purpose                                                       |
+===================+=========+===============================================================+
| fs-buffer         | R/W     | FoE buffer for SMM file exchange (login, password change)     |
| OS command 11     | Exec    | SMM logoff, login, change password, restart                   |
| 0x0001:0          | R       | SMM MCU firmware version (info/logging)                       |
| Serial number     | R       | SMM serial (for master password recovery, OS command 13/0x0003)|
+-------------------+---------+---------------------------------------------------------------+

Steps:
  0. Recover password to known default state (self-contained)
  1. Log off any active session
  2. Log in with old password
  3. Change password (old → new)
  4. Restart SMM
"""

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2021, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import logging
import time

import pytest

from test_safety_fsoe_parameter_download import (
    _smm_change_password,
    _smm_login,
    _smm_logoff,
    _smm_restart,
)

logger = logging.getLogger(__name__)

DEFAULT_PASSWORD    = "SomanetSMM"
PASSWORD_PREFIX     = "Desepticon"


def _recover_password_to_default(mmw, device_ip, device_id):
    """Recover the SMM password to the default using the master password.

    This makes the test self-contained regardless of what password the
    SMM currently has.  Uses the same algorithm as
    ``somanet_safety_assistant.recover_password()``.
    """
    smm_serial = mmw.read_smm_serial_number(device_ip, device_id)
    master_password = PASSWORD_PREFIX + smm_serial[11:15]

    time.sleep(0.5)
    _smm_logoff(mmw, device_ip, device_id)
    _smm_login(mmw, device_ip, device_id, password=master_password)
    _smm_change_password(mmw, device_ip, device_id, master_password, DEFAULT_PASSWORD)
    _smm_logoff(mmw, device_ip, device_id)
    logger.info("Password recovered to default via master password")


@pytest.mark.no_initialize_and_finalize_session
class TestSafetyPasswordChange:
    """Test SMM safety user password change.
    Marked no_initialize_and_finalize_session: does not change OD or require CiA 402 state handling.
    """

    @pytest.mark.no_od_restore
    @pytest.mark.parametrize(
        "username, old_password, new_password",
        [
            ("Pytest", "SomanetSMM", "NewPass123"),
            ("Pytest", "NewPass123", "SomanetSMM"),
        ],
    )
    def test_safe_password_change(self, mmw, device, username, old_password, new_password):
        """Change the SMM safety user password and restart."""
        device_ip = device["ip"]
        device_id = device["id"]
        device_name = device["name"]

        # Device info
        logger.info("SMM Password Change")
        logger.info("Device : %s", device_name)
        logger.info("Serial : %s", device["serial_number"])
        logger.info("Pos.   : %s", device["position"])
        logger.info("User   : %s", username)

        # Step 0: Read firmware version for logging
        smm_fw_version = mmw.read_smm_firmware_version(device_ip, device_id)
        logger.info("SMM firmware: v%s", smm_fw_version)

        # Step 1: Always recover to default password (self-contained regardless of test order)
        _recover_password_to_default(mmw, device_ip, device_id)

        # Step 1b: If this case starts from a non-default password, set it up
        if old_password != DEFAULT_PASSWORD:
            _smm_logoff(mmw, device_ip, device_id)
            _smm_login(mmw, device_ip, device_id, username=username, password=DEFAULT_PASSWORD)
            _smm_change_password(mmw, device_ip, device_id, DEFAULT_PASSWORD, old_password)
            _smm_restart(mmw, device_ip, device_id)
            logger.info("Pre-condition: password set to '%s'", old_password)

        # Step 2: Logoff, login with old password
        _smm_logoff(mmw, device_ip, device_id)
        _smm_login(mmw, device_ip, device_id, username=username, password=old_password)
        logger.info("Logged in as '%s'", username)

        # Step 3: Change password
        _smm_change_password(mmw, device_ip, device_id, old_password, new_password)
        logger.info("Password changed successfully")

        # Step 4: Restart SMM
        _smm_restart(mmw, device_ip, device_id)
        logger.info("SMM restarted — password change complete")
