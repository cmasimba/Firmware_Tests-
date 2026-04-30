__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2020, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import logging
import pytest
import utilities as ut
import somanet_test_suite as sts
import time
from labjack import ljm

logger = logging.getLogger(__name__)


def pytest_addoption(parser):
    parser.addoption("--control_psu3", action="store_true", help="Remote control Power Supply")


class CollectDataForTransientStateTest(sts.DAQLabJack):

    def stream_port(self, num_scans=20, scan_rate=2000):
        """
        Acquire a number of samples from a port and return the average.
        :param port:
        :param num_scans: number of samples to acquire
        :type num_scans: int
        :param scan_rate: sampling frequency in Hz
        :type scan_rate: int
        :return:
        """
        # Declare the ports from where the signal will be written
        port_address_0 = ljm.nameToAddress('AIN0')[0]  # returns (Address, DataType) ## Phase A
        port_address_2 = ljm.nameToAddress('AIN2')[0]  # returns (Address, DataType) ## Phase B
        port_address_4 = ljm.nameToAddress('AIN4')[0]  # returns (Address, DataType) ## Phase C
        port_address = [port_address_0, port_address_2, port_address_4]
        sampled_data = ljm.streamBurst(self._handle, len(port_address), port_address, scan_rate, num_scans)[1]  # returns tuple (ScanRate, samples_acquired)
        # Filter data in the Labjack cause of occasional returns of high values, such as -4496.733 or -506.242, etc.
        return sampled_data


class CollectDataForSteadyStateTest(sts.DAQLabJack):

    def stream_port(self, num_scans=20, scan_rate=2000):
        """
        Acquire a number of samples from a port and average the return.
        :param num_scans: number of samples to acquire
        :type num_scans: int
        :param scan_rate: sampling frequency in Hz
        :type scan_rate: int
        :return:
        """
        # Declare the ports from where the signal will be written
        port_address_0 = ljm.nameToAddress('AIN0')[0]  # returns (Address, DataType)
        port_address_2 = ljm.nameToAddress('AIN2')[0]  # returns (Address, DataType)
        port_address_4 = ljm.nameToAddress('AIN4')[0]  # returns (Address, DataType)
        port_address = [port_address_0, port_address_2, port_address_4]
        time.sleep(0.01)  # delay in seconds
        sampled_data = ljm.streamBurst(self._handle, len(port_address), port_address, scan_rate, num_scans)[1]  # returns tuple (ScanRate, samples_acquired)
        # Filter data in the Labjack cause of occasional returns of high values, such as -4496.733 or -506.242, etc.
        return sampled_data


class CollectDataForEfficiencyTest(sts.DAQLabJack):
    def stream_port(self, num_scans=20, scan_rate=2000):
        """
       Acquire a number of samples from a port and return an array.
        :param num_scans: number of samples to acquire
        :type num_scans: int
        :param scan_rate: sampling frequency in Hz
        :type scan_rate: int
        """
        # Declare the ports from where the signal will be written
        port_address_6 = ljm.nameToAddress('AIN6')[0]  # returns (Address, DataType)
        port_address_8 = ljm.nameToAddress('AIN8')[0]  # returns (Address, DataType)
        port_address = [port_address_6, port_address_8]
        time.sleep(0.01)  # delay in seconds
        sampled_data = ljm.streamBurst(self._handle, len(port_address), port_address, scan_rate, num_scans)[1]  # returns tuple (ScanRate, samples_acquired)
        # Filter data in the Labjack cause of occasional returns of high values, such as -4496.733 or -506.242, etc.
        return sampled_data

    def write_differential(self, port, reference_port):
        """
        Set as a differential ended the established analog input ports from the labjack
        param port: String name of an analog input
        reference_port: Number af the negative ended channel
        Take in consideration that the port should be an even number and the negative ended port should be the next
        channel
        """
        self.write('%s_NEGATIVE_CH' % port, reference_port)


@pytest.fixture(scope='class')
def daq_collection_for_transient_state_test():
    """Initialize DAQ device"""
    daq = CollectDataForTransientStateTest(ut.LJM_TYPE_SPECIAL_SETUP_1_DUT_1, connection_type=ut.LJM_CONNECTION_SPECIAL_SETUP_1_DUT_1, id=ut.LJM_ID_SPECIAL_SETUP_1_DUT_1)
    yield daq
    daq.close()


@pytest.fixture(scope='class')
def daq_collection_for_steady_state_test():
    """Initialize DAQ device"""
    # Establish and close connection with Labjack
    daq = CollectDataForSteadyStateTest(ut.LJM_TYPE_SPECIAL_SETUP_1_DUT_1, connection_type=ut.LJM_CONNECTION_SPECIAL_SETUP_1_DUT_1, id=ut.LJM_ID_SPECIAL_SETUP_1_DUT_1)
    yield daq
    daq.close()


@pytest.fixture(scope='class')
def daq_collection_for_efficiency_test():
    """Initialize DAQ device"""
    # Establish and close connection with LabJack
    daq = CollectDataForEfficiencyTest(ut.LJM_TYPE_SPECIAL_SETUP_1_DUT_1, connection_type=ut.LJM_CONNECTION_SPECIAL_SETUP_1_DUT_1, id=ut.LJM_ID_SPECIAL_SETUP_1_DUT_1)
    yield daq
    daq.close()


@pytest.fixture()
def daq():
    """Initialize DAQ device"""
    daq = sts.DAQLabJack(ut.LJM_TYPE_SPECIAL_SETUP_1_DUT_1, connection_type=ut.LJM_CONNECTION_SPECIAL_SETUP_1_DUT_1, id=ut.LJM_ID_SPECIAL_SETUP_1_DUT_1)
    yield daq
    # For safety board activate safe-state
    daq.write(ut.SAFETY_STO_INPUT_1, 0)
    daq.write(ut.SAFETY_STO_INPUT_2, 0)
    # For safety board deactivate internal fault
    daq.write(ut.SAFETY_INT_FAULT, 0)
    # close the device
    daq.close()
