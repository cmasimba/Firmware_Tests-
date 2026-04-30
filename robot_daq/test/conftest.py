__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2020, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

import time
import logging
import pytest
import utilities as ut
from labjack import ljm

# Setup logger for capturing test logs
logger = logging.getLogger(__name__)

# These are the I/O channels for the safety features such as Safe Torque Off (STO) and Fault Indicator.
SAFETY_STO_INPUT_1 = "EIO5"  # First input for Safe
SAFETY_STO_INPUT_2 = "EIO4"  # Second input for Safe
SAFETY_INT_FAULT   = "EIO6"  # Internal fault indicator input

class DAQDevice:
    """Class to handle DAQ device interactions"""

    def __init__(self, handle):
        """Initialize the DAQ device with a given handle."""
        self.handle = handle

    def write(self, pin, state):
        """
        Write a state (High/Low) to a specified pin on the DAQ device.
        
        Args:
            pin (str): The pin name (e.g., "FIO0", "DAC0").
            state (int): The state to set (0 for Low, 1 for High).
        """
        try:
            ljm.eWriteName(self.handle, pin, state)
        except ljm.LJMError as e:
            logger.error(f"LJM Error: {e}")

    def read(self, pin):
        """
        Read the state of a specified pin on the DAQ device.
        
        Args:
            pin (str): The pin name (e.g., "FIO0", "AIN0").
        
        Returns:
            float: The state of the pin (0.0 or 1.0 for digital pins).
            None: If an error occurs.
        """
        try:
            state = ljm.eReadName(self.handle, pin)
            return state
        except ljm.LJMError as e:
            logger.error(f"LJM Error: {e}")
            return None

    def close(self):
        """Close the DAQ device."""
        try:
            ljm.close(self.handle)
        except ljm.LJMError as e:
            logger.error(f"LJM Error while closing: {e}")

@pytest.fixture(scope='function')
def daq():
    """
    Fixture for opening the DAQ device connection, performing safety setup, 
    and resetting pins before each test.
    """
    # Open the DAQ device connection
    handle = ljm.openS(ut.LJM_TYPE_DAQ_1_DUT_1, ut.LJM_CONNECTION_DAQ_1_DUT_1, ut.LJM_ID_DAQ_1_DUT_1)
    
    # Initialize DAQDevice with the connection handle
    daq_device = DAQDevice(handle)
    
    # Safety setup: Activate Safe-State by setting the STO (Safe Torque Off) inputs to 0
    daq_device.write(SAFETY_STO_INPUT_1, 0)
    daq_device.write(SAFETY_STO_INPUT_2, 0)
    
    # Safety setup: Deactivate the internal fault indicator by setting it to 0
    daq_device.write(SAFETY_INT_FAULT, 0)
    
    # Reset all digital and analog pins to ensure a clean state before test
    for pin in ["DAC0", "DAC1", "CIO0", "CIO1", "CIO2", "CIO3", "EIO0", "EIO1", "EIO2", "EIO3"]:
        daq_device.write(pin, 0)
    
    # Allow time for the system to settle
    time.sleep(1)
    
    # Yield DAQ device for the test to use
    yield daq_device
    
    # Cleanup actions after the test completes
    daq_device.write(SAFETY_STO_INPUT_1, 0)
    daq_device.write(SAFETY_STO_INPUT_2, 0)
    daq_device.write(SAFETY_INT_FAULT, 0)
    
    # Reset all digital and analog pins again to ensure no residual state from the test
    for pin in ["DAC0", "DAC1", "CIO0", "CIO1", "CIO2", "CIO3", "EIO0", "EIO1", "EIO2", "EIO3"]:
        daq_device.write(pin, 0)
    
    # Allow time for the system to settle after cleanup
    time.sleep(1)
    
    # Close the DAQ device to release resources after the test
    daq_device.close()
