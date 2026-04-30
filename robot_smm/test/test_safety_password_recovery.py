"""Test SMM password recovery via Master Password (HTTP/Curl based).

Steps:
  1. Read SMM firmware version and serial number
  2. Generate master password = prefix + last 4 digits of sequential serial
  3. Log off any active session
  4. Log in with default safety user and master password
  5. Change password (master → new)
  6. Restart SMM
"""

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2022, Synapticon GmbH"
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

SMM_PASSWORD_PREFIX = "Desepticon"
SMM_NEW_PASSWORD    = "Test"


@pytest.mark.no_initialize_and_finalize_session
class TestSmmPasswordRecovery:
    """SMM password recovery via Master Password.

    Marked no_initialize_and_finalize_session: does not change OD or
    require CiA 402 state handling.
    """

    @pytest.mark.no_od_restore
    def test_smm_password_recovery(self, mmw, device):
        """Recover the SMM password using the master password and restart."""
        device_ip   = device["ip"]
        device_id   = device["id"]
        device_name = device["name"]

        # Step 1: Device & SMM information
        logger.info("SMM Password Recovery")
        logger.info("Device : %s", device_name)
        logger.info("Serial : %s", device["serial_number"])
        logger.info("Pos.   : %s", device["position"])

        fw_version      = mmw.read_object(device_ip, device_id, 0x100A, 0)
        smm_fw_version  = mmw.read_smm_firmware_version(device_ip, device_id)
        smm_serial      = mmw.read_smm_serial_number(device_ip, device_id)

        logger.info("SOMANET FW      : %s", fw_version)
        logger.info("SMM firmware    : v%s", smm_fw_version)
        logger.info("SMM serial no.  : %s", smm_serial)

        # Step 2: Generate master password (prefix + last 4 digits of sequential serial)
        master_password = SMM_PASSWORD_PREFIX + smm_serial[11:15]
        logger.info("Master password generated")

        # Brief settle time after consecutive SMM OS commands
        time.sleep(0.5)

        # Step 3: Logoff
        _smm_logoff(mmw, device_ip, device_id)
        logger.debug("Logoff OK")

        # Step 4: Login with recovery credentials (default safety user)
        _smm_login(mmw, device_ip, device_id, password=master_password)
        logger.info("Logged in with master password")

        # Step 5: Change password
        _smm_change_password(mmw, device_ip, device_id, master_password, SMM_NEW_PASSWORD)
        logger.info("Password changed successfully")

        # Step 6: Restart SMM
        _smm_restart(mmw, device_ip, device_id)
        logger.info("SMM restarted — password recovery complete")
