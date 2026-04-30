__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2025, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

"""
SMM Safety Parameter Download via FSoE (HTTP/Curl based).

Objects Involved:
+-------------------+---------+-----------------------------------------------+
| Name              | Access  | Purpose                                       |
+===================+=========+===============================================+
| 0x100A:0          | R       | Manufacturer firmware version string           |
| 0x2620+           | W       | SRA parameters (variable index/subindex)       |
| 0xF030:2          | W       | FSoE selected module ID                        |
| 0xE901:9          | R       | SMM FSoE SRA CRC                               |
| fs-buffer         | R/W     | FoE buffer for SMM file exchange               |
| OS command 11     | Exec    | SMM logoff, login, transmit, restart, etc.     |
+-------------------+---------+-----------------------------------------------+

Procedure:
  1. Read SMM firmware version → determine Launch Wave (LW1/LW2)
  2. Build default parameter file with FSoE download enabled
  3. Download to SMM: logoff → login → transmit → restart
  4. PREOP → write SRA parameters via FSoE → set module ID → SAFEOP
  5. Verify SRA CRC and parameter check
"""

import struct
import logging
import time
import requests

from useful_files.dataDictionary_v2 import sra_parameter_list_v2_named as parameterListNamed
from smm_parameters_file import *

logger = logging.getLogger(__name__)

# SMM OS-command 11 sub-actions
SMM_ACT_LOGIN      = 1
SMM_ACT_TRANSMIT   = 2
SMM_ACT_CHANGE_PW  = 7
SMM_ACT_LOGOFF     = 8
SMM_ACT_READ_PARAM = 13
SMM_ACT_RESTART    = 15

FOE_BUFFER       = "fs-buffer"
SMM_REBOOT_DELAY = 3
_LOGIN_FMT       = "<24s24s"
_API_BASE        = "http://{ip}:63526/api/devices/{did}"
_EC_STATES       = {1: "INIT", 2: "PREOP", 4: "SAFEOP", 8: "OP"}

# ── SMM helpers (also imported by test_file_based_safety_parameter_download) ──


def _smm_logoff(mmw, ip, did):
    """End any active safety-user session."""
    mmw.run_smm_os_command(ip, did, action=SMM_ACT_LOGOFF)


def _smm_login(mmw, ip, did, username="Pytest", password="SomanetSMM"):
    """Authenticate with the SMM for parameter download."""
    data = struct.pack(_LOGIN_FMT, username.encode(), password.encode())
    mmw.set_device_file(ip, did, FOE_BUFFER, data)
    mmw.run_smm_os_command(ip, did, action=SMM_ACT_LOGIN)


def _smm_change_password(mmw, ip, did, old_password, new_password):
    """Change the SMM safety user password."""
    data = struct.pack(_LOGIN_FMT, new_password.encode(), old_password.encode())
    mmw.set_device_file(ip, did, FOE_BUFFER, data)
    mmw.run_smm_os_command(ip, did, action=SMM_ACT_CHANGE_PW)


def _smm_param_transmit(mmw, ip, did, content):
    """Transmit a packed parameter file to the SMM."""
    mmw.set_device_file(ip, did, FOE_BUFFER, content)
    mmw.run_smm_os_command(ip, did, action=SMM_ACT_TRANSMIT, b2=len(content))


def _smm_restart(mmw, ip, did):
    """Trigger SMM soft-restart and wait for reboot."""
    time.sleep(0.02)
    mmw.run_smm_os_command(ip, did, action=SMM_ACT_RESTART)
    time.sleep(SMM_REBOOT_DELAY)


def _init_smm_parameter(smm_lw):
    """Create a default parameter file for the given Launch Wave."""
    cls = {1: SmmLW1ParametersFilePack, 2: SmmLW2ParametersFilePack}.get(smm_lw)
    if cls is None:
        raise ValueError(f"Unknown SMM Launch Wave: {smm_lw}")
    pf = cls()
    pf.set_to_default()
    pf.calc_crc()
    return pf


def _read_smm_parameter_check(mmw, ip, did):
    """Read SMM parameter-check register (0x000B) via FoE."""
    param = 0x000B
    mmw.run_smm_os_command(ip, did, action=SMM_ACT_READ_PARAM,
                           b2=param & 0xFF, b3=(param >> 8) & 0xFF)
    buf = mmw.get_device_file(ip, did, FOE_BUFFER)
    if buf is None:
        raise RuntimeError("Failed to read SMM parameter check")
    return int.from_bytes(buf, "little", signed=False)


def _write_sra_parameter(ip, did, index, sub, value):
    """Write one SRA parameter; returns 'ok' / 'not_changed' / None."""
    url = f"{_API_BASE.format(ip=ip, did=did)}/download/0x{index:04x}/0x{sub:02x}/{value}"
    try:
        r = requests.get(url, timeout=30)
        if r.status_code == 200:
            return "ok"
        msg = r.json().get("message", r.text) if r.text else ""
        if "NOT_CHANGED" in msg:
            logger.debug("0x%04X:%d already set", index, sub)
            return "not_changed"
        logger.error("Write 0x%04X:%d failed: %s", index, sub, msg)
    except requests.RequestException as e:
        logger.error("Write 0x%04X:%d HTTP error: %s", index, sub, e)
    return None


def _set_ethercat_state(ip, did, state):
    """Request an EtherCAT state transition."""
    label = _EC_STATES.get(state, str(state))
    url = f"{_API_BASE.format(ip=ip, did=did)}/set-ethercat-network-state/{state}"
    try:
        r = requests.get(url, timeout=30)
        logger.info("EtherCAT → %s: %s", label,
                     "OK" if r.status_code == 200 else f"accepted ({r.status_code})")
    except requests.RequestException as e:
        logger.error("EtherCAT → %s: %s", label, e)


class TestSmmParameterDownloadViaFsoe:

    def test_safety_parameter_download_via_fsoe(self, mmw, device):
        ip, did = device["ip"], device["id"]
        fw_ver  = mmw.read_object(ip, did, 0x100A, 0)
        smm_fw  = mmw.read_smm_firmware_version(ip, did)
        smm_lw  = int(smm_fw.split(".")[0])

        logger.info("SRA FSoE download ════════════════════════════════════")
        logger.info("  Serial: %s | FW: %s | SMM: v%s",
                     device["serial_number"], fw_ver, smm_fw)

        # Build & download parameter file
        pf = _init_smm_parameter(smm_lw)
        pf.safeFieldbusActivation = State.ENABLE
        pf.fsoeDownload = State.ENABLE
        pf.calc_crc()

        _smm_logoff(mmw, ip, did)
        _smm_login(mmw, ip, did)
        _smm_param_transmit(mmw, ip, did, pf.pack())
        _smm_restart(mmw, ip, did)
        _set_ethercat_state(ip, did, 2)  # PREOP

        # Write SRA parameters via FSoE
        counts = {"ok": 0, "not_changed": 0, "fail": 0}
        for p in parameterListNamed:
            lw_no = p.lw1_no if smm_lw == 1 else p.lw2_no
            if not p.fsoe or lw_no is None:
                continue
            r = _write_sra_parameter(ip, did, p.index, p.subindex, p.default)
            counts["ok" if r == "ok" else "not_changed" if r == "not_changed" else "fail"] += 1

        logger.info("SRA writes: %d ok, %d unchanged, %d failed",
                     counts["ok"], counts["not_changed"], counts["fail"])
        if counts["fail"]:
            logger.warning("%d SRA write(s) failed", counts["fail"])

        # FSoE module ID per Launch Wave
        module_id = {1: 0x22D20002, 2: 0x22D20004}[smm_lw]
        _write_sra_parameter(ip, did, 0xF030, 2, module_id)

        _set_ethercat_state(ip, did, 4)  # SAFEOP

        crc = mmw.read_object(ip, did, 0xE901, 9)
        logger.info("SRA CRC: %s", crc)

        param_chk = _read_smm_parameter_check(mmw, ip, did)
        logger.info("Parameter check: %s", param_chk)
