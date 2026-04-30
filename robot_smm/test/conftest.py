__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2023, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import time
import logging
import pytest
import random

logger = logging.getLogger(__name__)

SMM_SDI1A = "EIO7"
SMM_SDI1B = "EIO6"

SMM_SDI2A = "EIO5"
SMM_SDI2B = "EIO4"

SMM_SDI3A = "EIO3"
SMM_SDI3B = "EIO2"

SMM_SDI4A = "EIO1"
SMM_SDI4B = "EIO0"

OUTPUT_PROPAGATION_TIME = 0.02 # Seconds

SDI_ON  = 0
SDI_OFF = 1

# NOTE: The following fixtures require legacy utilities and somanet_test_suite modules
# that are not available in the HTTP-based test environment.
# They are commented out for HTTP/Curl-based tests.

# @pytest.fixture()
# def smm_daq():
#     """Initialize DAQ device"""
#     daq = sts.DAQLabJack(ut.LJM_TYPE_SMM_1_DUT_1,
#                 connection_type=ut.LJM_CONNECTION_SMM_1_DUT_1,
#                 id=ut.LJM_ID_SMM_1_DUT_1)
#
#     daq.write([(SMM_SDI1A, SDI_OFF), (SMM_SDI1B, SDI_OFF),
#                (SMM_SDI2A, SDI_OFF), (SMM_SDI2B, SDI_OFF),
#                (SMM_SDI3A, SDI_OFF), (SMM_SDI3B, SDI_OFF),
#                (SMM_SDI4A, SDI_OFF), (SMM_SDI4B, SDI_OFF)])
#
#     # close the device
#     daq.close()

class SmmHelpers:
    """Helper class for SMM digital input operations (legacy, not used in HTTP tests)"""
    pass

@pytest.fixture
def smm_helpers():
    return SmmHelpers

# Override parent conftest fixtures for SMM tests
@pytest.fixture(scope='session', autouse=True)
def OD_complete_backup(mmw, device_list, request):
    """
    Skip OD backup for SMM tests.
    SMM tests don't modify the config.csv, so we skip this fixture.
    """
    logger.debug("Skipping OD_complete_backup for SMM HTTP tests")
    yield
    # No cleanup needed for SMM tests

@pytest.fixture(scope='session', autouse=True)
def report_config_changes(mmw, device_list, request):
    """
    Skip config change reporting for SMM tests.
    """
    logger.debug("Skipping report_config_changes for SMM HTTP tests")
    yield

@pytest.fixture(scope='function', autouse=True)
def initialize_and_finalize_session(mmw, device, request):
    """
    Override the parent conftest's initialize_and_finalize_session for SMM tests.

    The parent fixture clears faults (transitions to SWITCH_ON_DISABLED) and
    restores the config.csv after every test.  Neither is appropriate for SMM
    safety tests:
      - The safety device may legitimately be in FAULT state and the
        SWITCH_ON_DISABLED transition times out.
      - SMM tests don't modify config.csv so OD backup/restore is not needed,
        and the global ``original_csv_file`` is never populated (causing a
        NameError in the parent teardown).

    This override simply yields without any setup or teardown.
    """
    logger.debug(f"SMM: skipping fault-clear and OD restore for device {device.get('id')}")
    yield
