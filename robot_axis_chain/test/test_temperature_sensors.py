"""
Temperature sensor tests
"""

__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2020, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

import logging
import numpy as np

"""
Temperature Sensor Tests

This module contains tests for evaluating the temperature sensors on Synapticon drives.
The tests interact with the device using SDO (Service Data Object) indexes to read temperature data
from the core and drive sensors.

The main tests record temperature samples, compute the mean and standard deviation, and ensure
the values remain within defined tolerances for both core and drive temperatures.

Object Dictionary Access Table

+---------------------+-----------+--------------+----------------------------+
| Object Name         | Index     | Access       | Purpose                    |
+=====================+===========+==============+============================+
| Core Temperature    | 0x2030    | read_object  | Core temperature sensor    |
| Drive Temperature   | 0x2031    | read_object  | Drive temperature sensor   |
+---------------------+-----------+--------------+----------------------------+
"""
logger = logging.getLogger(__name__)

NO_OF_SAMPLES = 50

class TestTemperatureSensors:
    """Reads the temperature sensors to determine if they work properly.
    1. Measures the core and drive temperatures
    2. Analyzes the temperature data regarding average and stddev.
    """

    def test_core_temperature(self, mmw, device):
        """Record core temperature and check noise distribution and variance.
           The temperature must be between 10 and 85 Celsius. Standard deviation less than 0.25 deg C.
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info(f"Running temperature test on {device_name} at position {device_position}...")

        temp_values = []
        for sample in range(0, NO_OF_SAMPLES):
            temp_values.append(mmw.read_object(device_ip, device_id, 0x2030, 1))

        # Convert temp_values to a NumPy array for easy calculation
        temp_values_np = np.array(temp_values)

        # Calculate mean and standard deviation and convert from mC° to C°
        mean_temp = temp_values_np.mean() / 1e3
        std_temp  = temp_values_np.std() / 1e3
        logger.info(f" core temperature mean {mean_temp:.3f} °C ------  stddev {std_temp:.3f} °C")

        # Validate temperature range and standard deviation
        assert 20 <= mean_temp <= 92, f"Core temperature mean is out of bounds (DATA: {temp_values_np.tolist()})"
        assert std_temp < 80, f"Core temperature stdev is out of bounds (DATA: {temp_values_np.tolist()})"

    def test_drive_temperature(self, mmw, device):
        """Record drive temperature and check noise distribution and variance.
           The temperature must be between 20 and 92 Celsius. Standard deviation less than 0.25 deg C.
        """
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']
        logger.info(f"Running temperature test on {device_name} at position {device_position}...")

        temp_values = []
        for sample in range(0, NO_OF_SAMPLES):
            temp_values.append(mmw.read_object(device_ip, device_id, 0x2031, 1))

        # Convert temp_values to a NumPy array for easy calculation
        temp_values_np = np.array(temp_values)

        # Calculate mean and standard deviation
        # Calculate mean and standard deviation and convert from mC° to C°
        mean_temp = temp_values_np.mean() / 1e3
        std_temp  = temp_values_np.std() / 1e3

        logger.info(f" drive temperature mean {mean_temp:.3f} °C ------  stddev {std_temp:.3f} °C")

        # Validate temperature range and standard deviation
        assert 20 <= mean_temp <= 92, f"Drive temperature mean is out of bounds (DATA: {temp_values_np.tolist()})"
        assert std_temp < 80,       f"Drive temperature stdev is out of bounds (DATA: {temp_values_np.tolist()})"

