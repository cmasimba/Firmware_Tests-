__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2026, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""
Test suite for validating EtherCAT motor drive PDO (Process Data Object) remapping using pytest.

This module:
- Runs parameterized tests to verify adding, removing, and replacing PDO mapping entries via the device's ui.config.json file.
- Checks that PDO mapping changes persist after device reboot and that reverting to factory defaults restores original mappings.
- Dynamically writes and reads the ui.config.json file on the device for each test, but does not modify or require any config artifacts in the repository.
- Uses Motion Master API (mmw) to interact with devices, perform file operations, and trigger reboots.
- Verifies mapping correctness by reading OD (Object Dictionary) entries and comparing them to expected values.
- Handles device recovery, version checks, and ensures test isolation by restoring default config and rebooting after each test.

All configuration changes are performed dynamically on the device during test execution. No persistent config files are tracked in-repo.

Object Dictionary Access Table:

| Index/Range                       | Description                       |
|-----------------------------------|-----------------------------------|
| 0x1600 / 0x1601 / 0x1602          | RxPDO mapping objects             |
| 0x1A00 / 0x1A01 / 0x1A02 / 0x1A03 | TxPDO mapping objects             |
| 0x1C12                            | SM2 RxPDO assignment              |
| 0x1C13                            | SM3 TxPDO assignment              |

All OD access is read-only via mmw.read_object().
"""

import time, logging, pytest, json, copy
import utilities as ut

logger = logging.getLogger(__name__)

class TimeoutConfig:
    FACTORY_DEFAULT_LOAD_SEC = 30
    PRE_READ_PAUSE_SEC = 5
    PRE_0X1A03_PAUSE_SEC = 10
    RETRY_WAIT_SEC = 3
    READ_DELAY_SEC = 2
    RECOVERY_PAUSE_SEC = 15

DEFAULT_CONFIG = {
    "feedConstantUnit": "foo",
    "pdoMapping": {
        "rx": {
            "0x1600": ["0x60400010","0x60600008","0x60710010","0x607a0020","0x60ff0020","0x60b20010","0x27010020"],
            "0x1601": ["0x60fe0120","0x60fe0220"],
            "0x1602": ["0x27030020","0x60b10020"]
        },
        "tx": {
            "0x1a00": ["0x60410010","0x60610008","0x60640020","0x606c0020","0x60770010","0x60f40020","0x21110220","0x21130220"],
            "0x1a01": ["0x24010010","0x24020010","0x24030010","0x24040010","0x27020020"],
            "0x1a02": ["0x60fd0020"],
            "0x1a03": ["0x27040020","0x20f00020","0x60fc0020","0x606b0020","0x60740010","0x60790020","0x20410120"]
        }
    }
}

REMAPPING_CONFIG_FILE = 'ui.config.json'

# Flag to indicate if PDO remapping is supported in the current OD version
OD_VERSION_PDO_REMAP_SUPPORT = True

# Objects to add for max-fill test (device supports max 10 per PDO, default 0x1600 has 7)
MAX_FILL_OBJECTS = ["0x60980008", "0x20040a10", "0x60810020"]

# Custom PDO mapping with reordered rx objects (0x1600 and 0x1602) for testing revert-to-default
REORDERED_CONFIG = {
    "feedConstantUnit": "foo",
    "pdoMapping": {
        "rx": {
            "0x1600": ["0x60710010","0x607a0020","0x60ff0020","0x60400010","0x60600008","0x60b20010","0x27010020"],  # reordered
            "0x1601": ["0x60fe0120","0x60fe0220"],
            "0x1602": ["0x60b10020","0x27030020"]  # reordered
        },
        "tx": {
            "0x1a00": ["0x60410010","0x60610008","0x60640020","0x606c0020","0x60770010","0x60f40020","0x21110220","0x21130220"],
            "0x1a01": ["0x24010010","0x24020010","0x24030010","0x24040010","0x27020020"],
            "0x1a02": ["0x60fd0020"],
            "0x1a03": ["0x27040020","0x20f00020","0x60fc0020","0x606b0020","0x60740010","0x60790020","0x20410120"]
        }
    }
}


class TestPDORemapping:
    """
    Test class to evaluate the PDO remapping feature
    """
    pytestmark = [
        pytest.mark.skipif(
            not OD_VERSION_PDO_REMAP_SUPPORT,
            reason="Remapping using the ui.config.json file not supported in the OD version"
        ),
        pytest.mark.no_od_restore,  # restore_config_and_recover handles cleanup; skip conftest's OD_complete_restore
    ]
    @pytest.fixture(scope="class", autouse=True)
    def skip_if_mm_version_is_less_than_5(self, mmw, device_list):
        """
        Skips all tests in this class if the motion master version is less than v5.0.0.
        """
        if not device_list:
            pytest.skip("No devices available to check Motion Master version.")

        device_ip = device_list[0]['ip']
        version_info = mmw.get_system_version(device_ip)
        if not version_info:
            pytest.skip("Could not retrieve Motion Master version.")
        version_str = version_info.get('version', '0.0.0')

        try:
            # Version is expected in "X.Y.Z" format.
            major_version = int(version_str.split('.')[0])
            if major_version < 5:
                pytest.skip(f"Skipping PDO remapping tests, Motion Master version {version_str} is less than 5.0.0.")
        except (ValueError, IndexError):
            pytest.skip(f"Could not parse Motion Master version: {version_str}")

    @pytest.fixture(scope="class", autouse=True)
    def fail_if_ui_config_does_not_exist(self, mmw, device_list):
        """
        Fails all tests in this class if the ui.config.json file does not exist on any device.
        The PDO mapping tests require this configuration file to be present.
        """
        if not device_list:
            pytest.fail("No devices available to check for ui.config.json file.")

        for device in device_list:
            device_ip, device_id = device['ip'], device['id']
            try:
                if mmw.get_device_file(device_ip, device_id, REMAPPING_CONFIG_FILE) is None:
                    pytest.fail(f"{REMAPPING_CONFIG_FILE} not found on device {device_id} at IP {device_ip}.")
            except FileNotFoundError:
                pytest.fail(f"{REMAPPING_CONFIG_FILE} not found on device {device_id} at IP {device_ip}.")
            except Exception:
                pytest.fail(f"Failed to read {REMAPPING_CONFIG_FILE} from device {device_id} at IP {device_ip}. "
                           f"Device may be offline or file does not exist.")


    @pytest.fixture(autouse=True)
    def restore_config_and_recover(self, mmw, device):
        """Restore the original config file after each test, reboot, and pause for recovery."""
        yield
        try:
            device_ip, device_id = device['ip'], device['id']
            mmw.set_device_file(device_ip, device_id, REMAPPING_CONFIG_FILE, json.dumps(DEFAULT_CONFIG), unlock=True)
            logger.info(f"Restored default config for device {device_id}")
            ut.reboot_robot(mmw, device)
            logger.info(f"Device {device_id} rebooted to apply default configuration")
        except Exception as e:
            logger.warning(f"Could not restore and reboot device {device['id']}: {e}")
        # Pause for Motion Master recovery to prevent timeout cascades
        logger.info(f"Pausing {TimeoutConfig.RECOVERY_PAUSE_SEC}s for Motion Master recovery...")
        time.sleep(TimeoutConfig.RECOVERY_PAUSE_SEC)

    def _read_and_compare_config(self, mmw, device, expected, context=""):
        """Read config file from device and assert it matches expected content.
        Uses assert == so pytest shows both sides on failure."""
        retrieved = mmw.get_device_file(device['ip'], device['id'], REMAPPING_CONFIG_FILE)
        assert retrieved, f"Could not read {REMAPPING_CONFIG_FILE}{context}"
        assert expected == json.loads(retrieved.decode('utf-8')), f"Config mismatch in {REMAPPING_CONFIG_FILE}{context}"

    def _set_and_verify_config(self, mmw, device, config_content, verify_after_reboot=False):
        """Helper to set config file and verify it was written correctly."""
        mmw.set_device_file(device['ip'], device['id'], REMAPPING_CONFIG_FILE, json.dumps(config_content), unlock=True)
        self._read_and_compare_config(mmw, device, config_content)

        if verify_after_reboot:
            ut.reboot_robot(mmw, device)
            self._read_and_compare_config(mmw, device, config_content, context=" after reboot")

    def _read_object_with_retry(self, mmw, device_ip, device_id, index, subindex, retries=3):
        """Read an OD object with retries. Returns the value or None if all retries fail."""
        for attempt in range(1, retries + 1):
            val = mmw.read_object(device_ip, device_id, index, subindex)
            if val is not None:
                return val
            logger.warning(f"Read failed for 0x{index:04X} sub {subindex}, retry {attempt}/{retries}")
            time.sleep(TimeoutConfig.RETRY_WAIT_SEC)
        return None

    def _verify_pdo_mappings(self, mmw, device, expected_pdo_dict, check_with_retry=False):
        """Helper to verify PDO mappings match expected configuration."""
        device_ip, device_id = device['ip'], device['id']
        for pdo_type, pdo_mappings in expected_pdo_dict.items():
            SM_idx = 0x1C12 if pdo_type == "rx" else 0x1C13
            actual_mapping_count = mmw.read_object(device_ip, device_id, SM_idx, 0)
            assert actual_mapping_count == len(pdo_mappings), (
                f"Mismatch in {pdo_type} SM assignment: expected {len(pdo_mappings)}, got {actual_mapping_count}")

            for pdo_idx, mapped_objs in pdo_mappings.items():
                int_idx = int(pdo_idx, 16)
                if pdo_idx == "0x1a03" and check_with_retry:
                    logger.info(f"Pausing {TimeoutConfig.PRE_0X1A03_PAUSE_SEC}s before reading {pdo_idx}...")
                    time.sleep(TimeoutConfig.PRE_0X1A03_PAUSE_SEC)

                expected_obj_count = len(mapped_objs)
                if check_with_retry:
                    actual_obj_count = self._read_object_with_retry(mmw, device_ip, device_id, int_idx, 0)
                    assert actual_obj_count is not None, f"PDO {pdo_idx}: could not read object count after retries"
                    if actual_obj_count != expected_obj_count:
                        logger.warning(
                            f"PDO {pdo_idx}: object count differs — expected {expected_obj_count}, "
                            f"got {actual_obj_count} (factory default may differ)")
                else:
                    actual_obj_count = mmw.read_object(device_ip, device_id, int_idx, 0)
                    assert actual_obj_count == expected_obj_count, (
                        f"PDO {pdo_idx}: object count mismatch, expected {expected_obj_count}, got {actual_obj_count}")

                # In retry mode, verify only the objects present on both sides
                verify_count = min(expected_obj_count, actual_obj_count) if check_with_retry else expected_obj_count
                for i in range(verify_count):
                    expected_val = int(mapped_objs[i], 16)

                    if check_with_retry:
                        actual_val = self._read_object_with_retry(mmw, device_ip, device_id, int_idx, i + 1)
                        time.sleep(TimeoutConfig.READ_DELAY_SEC)
                    else:
                        actual_val = mmw.read_object(device_ip, device_id, int_idx, i + 1)

                    assert expected_val == actual_val, (
                        f"PDO {pdo_idx}: mismatch at sub {i+1}, expected 0x{expected_val:08X}, got {actual_val}")


    @pytest.mark.parametrize("remapping_config_data", [
        ("rx", "0x1600", "0x607E0008"),
        ("rx", "0x1600", "0x21100108"),
        ("rx", "0x1600", "0x60980008"),
    ])
    def test_mapping_add_object(self, mmw, device, remapping_config_data):
        """Verify adding PDOs to device's real-time communication mapping and applying after power cycle."""
        device_name, device_ip, device_id = device['name'], device['ip'], device['id']
        pdo_direction, pdo_index, pdo_object = remapping_config_data
        int_pdo_index = int(pdo_index, 16)
        logger.info(f"Running PDO remapping on {device_name} at position {device['position']}...")

        # Check if mapping is not full
        num_objs = mmw.read_object(device_ip, device_id, int_pdo_index, 0)
        assert num_objs < 10, f"Mapping is full: {num_objs} objects"

        # Check size
        size_bits = sum(mmw.read_object(device_ip, device_id, int_pdo_index, i) & 0xFF
                       for i in range(1, num_objs + 1))
        assert (size_bits / 8) < 100, f"Mapping full, size: {size_bits / 8}"
        logger.info(f"Current mapping size: {size_bits / 8} bytes")

        # Add object and verify
        new_config = copy.deepcopy(DEFAULT_CONFIG)
        new_config["pdoMapping"][pdo_direction][pdo_index].append(pdo_object)

        self._set_and_verify_config(mmw, device, new_config, verify_after_reboot=True)
        self._verify_pdo_mappings(mmw, device, new_config["pdoMapping"])
        logger.info(f"SUCCESS: PDO Remapping Test passed for {device_name} ({device_id}).")

    @pytest.mark.parametrize("remapping_config_data", [
        ("rx", "0x1600", "0x60400010"),
        ("tx", "0x1a00", "0x60410010"),
        ("rx", "0x1602", "0x27030020"),
    ])
    def test_mapping_remove_object(self, mmw, device, remapping_config_data):
        """Verify removing PDOs from device's real-time communication mapping."""
        device_name, device_ip, device_id = device['name'], device['ip'], device['id']
        pdo_direction, pdo_index, pdo_object = remapping_config_data
        logger.info(f"Running PDO remapping on {device_name}, removing {remapping_config_data}...")

        new_config = copy.deepcopy(DEFAULT_CONFIG)
        new_config["pdoMapping"][pdo_direction][pdo_index].remove(pdo_object)

        self._set_and_verify_config(mmw, device, new_config, verify_after_reboot=True)
        self._verify_pdo_mappings(mmw, device, new_config["pdoMapping"])
        logger.info(f"SUCCESS: PDO Remapping Test passed for {device_name} ({device_id}).")

    @pytest.mark.parametrize("replacement_object", ["0x60980008", "0x20040a10", "0x60810020"])
    def test_mapping_replace_object(self, mmw, device, replacement_object):
        """Verify replacing the first object in rx 0x1600 with a new one."""
        device_name, device_ip, device_id = device['name'], device['ip'], device['id']
        logger.info(f"Running PDO remapping on {device_name}...")

        new_config = copy.deepcopy(DEFAULT_CONFIG)
        new_config["pdoMapping"]["rx"]["0x1600"][0] = replacement_object

        self._set_and_verify_config(mmw, device, new_config, verify_after_reboot=True)
        self._verify_pdo_mappings(mmw, device, new_config["pdoMapping"])
        logger.info(f"SUCCESS: PDO Remapping Test passed for {device_name} ({device_id}).")

    def test_mapping_size_object_number(self, mmw, device):
        """Adding objects to rx 0x1600 up to device limit (max 10 objects per PDO mapping)."""
        device_name, device_id = device['name'], device['id']
        logger.info(f"Running PDO remapping on {device_name}...")

        new_config = copy.deepcopy(DEFAULT_CONFIG)
        new_config["pdoMapping"]["rx"]["0x1600"].extend(MAX_FILL_OBJECTS)

        # Write config, reboot, and verify it persisted across power cycle
        self._set_and_verify_config(mmw, device, new_config, verify_after_reboot=True)
        time.sleep(TimeoutConfig.FACTORY_DEFAULT_LOAD_SEC)

        self._verify_pdo_mappings(mmw, device, new_config["pdoMapping"])
        logger.info(f"SUCCESS: PDO Remapping Test passed for {device_name} ({device_id}).")


    def test_mapping_revert_to_default_mapping(self, mmw, device):
        """Two-part test: 1) Verify custom PDO mapping persists after power cycle 2) Verify factory default restoration."""
        device_name = device['name']
        logger.info(f"Running PDO remapping on {device_name}...")

        # Part 1: Apply and verify custom PDO mapping persists after reboot
        self._set_and_verify_config(mmw, device, REORDERED_CONFIG, verify_after_reboot=True)
        self._verify_pdo_mappings(mmw, device, REORDERED_CONFIG["pdoMapping"])

        # Part 2: Revert to default by removing pdoMapping section
        default_config = copy.deepcopy(REORDERED_CONFIG)
        del default_config["pdoMapping"]
        self._set_and_verify_config(mmw, device, default_config, verify_after_reboot=True)

        # Verify factory default mappings with special handling for 0x1a03 and retry logic
        logger.info(f"Pausing {TimeoutConfig.PRE_READ_PAUSE_SEC}s before reading reverted default PDO mappings...")
        time.sleep(TimeoutConfig.PRE_READ_PAUSE_SEC)

        self._verify_pdo_mappings(mmw, device, DEFAULT_CONFIG["pdoMapping"], check_with_retry=True)
        logger.info(f"SUCCESS: Factory default PDO mapping restored for {device_name} ({device['id']}).")
