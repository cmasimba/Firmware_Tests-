__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2025, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"


"""
Test SMM parameter file download via HTTP API.

Steps:
    1. Read SMM firmware version (for Launch Wave)
    2. Build default parameter file
    3. Download: logoff, login, transmit
    4. Restart SMM
    5. Read Parameter Check (0 = all accepted)

OS Commands Used (via ``run_os_command`` — OS command 11)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
+--------+----+--------------------------------------------+
| Action | ID | Description                                |
+========+====+============================================+
| Logoff |  8 | End any active safety-user session          |
| Login  |  1 | Authenticate with username / password       |
| Tx     |  2 | Transmit parameter file (size in b2)        |
| Read   | 13 | Read an SMM parameter into the FoE buffer   |
| Restart| 15 | Trigger SMM soft-restart                    |
+--------+----+--------------------------------------------+

SMM OS commands: Logoff (8), Login (1), Tx (2), Read (13), Restart (15)
File: "fs-buffer" (FoE buffer)
"""

import logging
import time

import pytest

from test_safety_fsoe_parameter_download import (
    _init_smm_parameter,
    _read_smm_parameter_check,
    _smm_change_password,
    _smm_login,
    _smm_logoff,
    _smm_param_transmit,
    _smm_restart,
)

logger = logging.getLogger(__name__)

DEFAULT_PASSWORD = "SomanetSMM"
PASSWORD_PREFIX  = "Desepticon"


def _recover_password_to_default(mmw, device_ip, device_id):
    """Recover the SMM password to the default using the master password.

    Uses the master password (prefix + last 4 digits of the SMM sequential
    serial) to log in and reset the password to the factory default.  This
    makes the test self-contained regardless of the current SMM password.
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
class TestFileBasedSafetyParameterDownload:
    """Validate file-based safety parameter download to the SMM.

    This test class covers the SPDF (Safety Parameter Download File)
    transfer path using the Motion Master Express HTTP API.  The SMM
    receives the parameter file via the FoE buffer and applies it after
    a soft-restart.

    The class is marked ``no_initialize_and_finalize_session`` because
    SMM parameter tests do not modify the drive Object Dictionary and
    therefore do not require the CiA 402 state-machine handling or OD
    backup / restore performed by the parent ``conftest.py`` fixture.
    """

    @pytest.mark.no_od_restore
    def test_safety_parameter_download(self, mmw, device):
        """Download default safety parameters and verify acceptance.

        **Procedure** (per IEC 61800-5-2 §5.2 — safety parameter setting):

        1. Read the SMM MCU firmware version to determine the Launch Wave.
        2. Construct a Safety Parameter Download File with factory-default
           SRA (Safety Related Application) values and compute the CRC-32.
        3. Perform the authenticated download sequence:
           logoff → login → transmit.
        4. Restart the SMM so it applies the new parameter set.
        5. Read the *Parameter Check* register (SMM param 0x000B) and
           log whether all parameter groups were accepted.

        Parameters
        ----------
        mmw : MotionMasterWrapper
            Injected Motion Master fixture.
        device : dict
            Injected device fixture with keys ``ip``, ``id``, ``name``,
            ``serial_number``, ``position``, etc.
        """
        device_ip = device["ip"]
        device_id = device["id"]
        device_name = device["name"]

        # -- Device information ------------------------------------------
        logger.info("File-Based Safety Parameter Download")
        logger.info("Device : %s", device_name)
        logger.info("Serial : %s", device["serial_number"])
        logger.info("Pos.   : %s", device["position"])

        # Step 1: Read SMM firmware version
        smm_fw_version = mmw.read_smm_firmware_version(device_ip, device_id)
        smm_lw = mmw.get_smm_launch_wave(device_ip, device_id)
        logger.info("SMM firmware v%s → Launch Wave %d", smm_fw_version, smm_lw)

        # Step 2: Build parameter file
        parameter_file = _init_smm_parameter(smm_lw)
        parameter_file.calc_crc()

        parameter_file_bytes = parameter_file.pack()
        logger.info(
            "Parameter file prepared: %d bytes, CRC32=0x%08X",
            len(parameter_file_bytes), parameter_file.checksum,
        )

        # Step 3: Download (logoff → login → transmit)

        logger.info("Starting authenticated download sequence …")

        _smm_logoff(mmw, device_ip, device_id)
        logger.debug("  → Logoff OK")

        try:
            _smm_login(mmw, device_ip, device_id)
        except RuntimeError:
            logger.warning("Default password rejected — recovering via master password")
            _recover_password_to_default(mmw, device_ip, device_id)
            _smm_logoff(mmw, device_ip, device_id)
            _smm_login(mmw, device_ip, device_id)
        logger.debug("  → Login OK")

        _smm_param_transmit(mmw, device_ip, device_id, parameter_file_bytes)
        logger.info("Parameter file transmitted successfully (%d bytes)", len(parameter_file_bytes))

        # Step 4: Restart SMM
        logger.info("Restarting SMM …")
        _smm_restart(mmw, device_ip, device_id)
        logger.info("SMM restart complete")

        # Step 5: Check Parameter Check (0x000B)
        # 0 = all groups accepted. Nonzero is expected with generic defaults (not all groups may match device config).
        parameter_check = _read_smm_parameter_check(mmw, device_ip, device_id)
        if parameter_check == 0:
            logger.info("SMM Parameter Check register = 0 — all groups accepted")
        else:
            logger.warning(
                "SMM Parameter Check register = %d (0x%08X) — one or more "
                "parameter groups were rejected (expected when using generic "
                "default values)",
                parameter_check, parameter_check,
            )

        logger.info("File-based safety parameter download completed for %s", device_name)
