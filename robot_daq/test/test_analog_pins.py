__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2020, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""
Check Analog Pins of Node

This module contains tests for verifying the analog inputs of devices such as Circulo and Node.
It covers both single-ended and differential-ended inputs with various voltage levels.
"""

import logging
import pytest
import re
import time
import random

# Logger setup
logger = logging.getLogger(__name__)

# Constants
ANALOG_SAMPLE_COUNT    = 20
ANALOG_ERROR_TO_ALLOW  = 0.8
RESOLUTION_SCALE_RATIO = 2
ANALOG_VALUES_TO_TEST  = 5
ANALOG_MAX_OUTPUT      = 4.8
ADC_RESOLUTION         = 16
ANALOG_IN_RANGE        = (1 << ADC_RESOLUTION)-1
V_REF_ANALOG           = 5.0
ANALOG_MAX_OUTPUT      = 4.8
DAC_CALIBRATE          = 2 - (ANALOG_MAX_OUTPUT / 5)

# AIN_SIN = Analog Input Single Ended
AIN_SIN = [('DAC0', 'AIN1', 0x2401),
           ('DAC0', 'AIN2', 0x2402), ]

# AIN_DIFF = Analog Input Differential Ended
AIN_DIFF = [('DAC0', 'AIN3', 0x2403),
            ('DAC0', 'AIN4', 0x2404), ]

def get_voltage_samples(n_samples, max_voltage_output):
    """
    Return a sample of voltages including max, and min
    according to a number of samples in a defined range
    # Example: for 10 items and 4.9 as Max output:
    # return(0.0, 0.1, 0.8, 1.4, 1.8, 2.0, 3.0, 3.2, 3.7, 4.4, 4.8, ANALOG_MAX_OUTPUT)
    :param n_samples: number of samples
    :param max_voltage_output: maximum voltage to apply
    :return: list of voltages to apply
    """
    values = [0.0]
    values.extend([round(random.uniform(x, x + 1) * max_voltage_output / n_samples, 2) for x in range(0, n_samples)])
    values.append(max_voltage_output)
    return values

SAMPLE_VALUES_SINGLE_ANALOG_IN = get_voltage_samples(ANALOG_VALUES_TO_TEST, ANALOG_MAX_OUTPUT)

def analog_to_voltage(analog_value):
    """
        Convert the analog input to voltage.
    """
    return float(analog_value * (V_REF_ANALOG / ANALOG_IN_RANGE))

def diff_analog_to_voltage(analog_value, adc_voltage_difference):
    """
        The range of the differential Analog input ADC values are between 0 - 65535
        Difference of ADC voltage is based on different drives.
        The equation is based on the ADC conversion.
    """
    return float((analog_value * adc_voltage_difference) / ANALOG_IN_RANGE) - (adc_voltage_difference / 2)

@pytest.mark.usefixtures("mmw", "daq")
class TestAnalogPins:
    """
    Test Analog Inputs on various devices.

    Documentation and resources:
    - Connection diagram: https://drive.google.com/drive/folders/1rVpObhbfj8hIjLYjGLP88Xa2LzybY8ME
    - Analog input scaling: https://www.synapticon.com/documentation/circulo/SW5.1/Encoders%20and%20IO/analog_input_scaling.html
    - Circulo and Node documentation: https://doc.synapticon.com/index.html
    """

    @pytest.mark.parametrize('applied_voltage', SAMPLE_VALUES_SINGLE_ANALOG_IN)
    def test_analog_single_ended(self, mmw, device, applied_voltage, daq):
        """
        Test for Analog Single-ended inputs.

        - Circulo has one single-ended input (0-5V) at Analog Input 1 (0x2401)
        - Node has 2 single-ended inputs (0-10V) at Analog Input 1 (0x2401), and Input 2 (0x2402)

        The labjack provides a max of 5V, so Node inputs are scaled accordingly.

        Steps:
        1. Write the value to the pins
        2. Read the value from the drive
        3. Compare the read value with the written value
        """

        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']

        logger.info(f"Running test on {device_name} at position {device_position}")

        # Write voltage to DAQ and wait for stabilization
        daq.write('DAC1', applied_voltage * DAC_CALIBRATE)
        time.sleep(2)

        measured_voltage = []
        analog_input = 0

        # Processing Circulo device
        if re.search(r'(Circulo)', device_name):
            # Collect multiple analog readings from the Circulo device, based on ANALOG_SAMPLE_COUNT
            for _ in range(ANALOG_SAMPLE_COUNT):
                # Read an analog value from the device at register 0x2401
                analog_input = analog_input + mmw.read_object(device_ip, device_id, 0x2401, 0)

            # Calculate the average of the analog readings
            analog_input = analog_input / ANALOG_SAMPLE_COUNT

            # Convert the average analog input to a voltage and append to the measured_voltage list
            measured_voltage.append(analog_to_voltage(analog_input))

        # Processing Node device
        elif re.search(r'(Node)', device_name):
            # Iterate over the AIN_SIN (single-ended analog input ports) list for the Node device
            for port in AIN_SIN:
                # Collect multiple analog readings from each port, based on ANALOG_SAMPLE_COUNT
                for _ in range(ANALOG_SAMPLE_COUNT):
                    # Read an analog value from the device at the specified port
                    analog_input = analog_input + mmw.read_object(device_ip, device_id, port[2], 0)

                # Calculate the average of the analog readings for this port
                analog_input = analog_input / ANALOG_SAMPLE_COUNT

                # Convert the average analog reading to voltage, applying a resolution scale ratio for Node device
                measured_voltage.append(analog_to_voltage(analog_input * RESOLUTION_SCALE_RATIO))

                # Reset analog_input to 0 for the next port
                analog_input = 0

        else:
            # Log a warning if the device is neither a Circulo nor a Node
            pytest.skip(f"Device {device_name} at position {device_position} is not tested in this test. "
                        "This test supports only Circulo and Node devices.")

        # Reset the DAQ voltage
        daq.write('DAC1', 0)

        # Compare the measured voltage with the applied voltage
        for voltage in measured_voltage:
            range_min_voltage = applied_voltage - ANALOG_ERROR_TO_ALLOW
            range_max_voltage = applied_voltage + ANALOG_ERROR_TO_ALLOW

            # Assert that the measured voltage is within the allowed range of the applied voltage
            assert voltage == pytest.approx(applied_voltage, abs=ANALOG_ERROR_TO_ALLOW), \
                f"For an applied voltage of {applied_voltage} V, the average measured value {voltage} V is " \
                f"not in the range [{range_min_voltage}, {range_max_voltage}] for device {device_name} at " \
                f"position {device_position}"

    DIFFERENTIAL_VOLTAGE_CASES = [
        # (applied_voltage_dac0, applied_voltage_dac1) -> resulting_diff
        (0.0, 0.0),    # ->  0.0V: Zero differential, zero input
        (2.5, 2.5),    # ->  0.0V: Zero differential, non-zero input (common mode)
        (0.0, 4.5),    # ->  4.5V: Max positive differential
        (4.5, 0.0),    # -> -4.5V: Max negative differential
        (2.0, 2.5),    # ->  0.5V: Small positive differential
        (2.5, 2.0),    # -> -0.5V: Small negative differential
    ]
    @pytest.mark.parametrize(('applied_voltage_dac0', 'applied_voltage_dac1'), DIFFERENTIAL_VOLTAGE_CASES)
    def test_analog_differential_ended(self, mmw, device, applied_voltage_dac0, applied_voltage_dac1, daq):
        """
        Test for Analog Differential-ended inputs.

        - Circulo has one differential analog input at Analog Input 2 (Object 0x2402)
        - Node has two differential-ended inputs (Objects 0x2403-0x2404)

        Steps:
        1. Write voltage values to the DAC pins
        2. Read the differential input values
        3. Compare the read value with the difference between the written values
        """

        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']

        logger.info(f"Running test on {device_name} at position {device_position}")

        # Write voltages to DAQ and wait for stabilization
        daq.write('DAC0', applied_voltage_dac0 * DAC_CALIBRATE)
        daq.write('DAC1', applied_voltage_dac1 * DAC_CALIBRATE)
        time.sleep(2)

        measured_voltage = []
        analog_input = 0

        # Processing Circulo device
        if re.search(r'(Circulo)', device_name):
            # Set the voltage difference for the ADC (analog-to-digital converter) for Circulo device
            adc_voltage_difference = 10

            # Collect multiple analog readings from the device, based on ANALOG_SAMPLE_COUNT
            for _ in range(ANALOG_SAMPLE_COUNT):
                # Read an analog pin 2 value from the device at the specified register (0x2402)
                analog_input = analog_input + mmw.read_object(device_ip, device_id, 0x2402, 0)

            # Calculate the average of the analog readings
            analog_input = analog_input / ANALOG_SAMPLE_COUNT

            # Convert the average analog reading to a voltage and append to the measured_voltage list
            measured_voltage.append(diff_analog_to_voltage(analog_input, adc_voltage_difference))

        # Processing Node device
        elif re.search(r'(Node)', device_name):
            # Set the voltage difference for the ADC for Node device
            adc_voltage_difference = 20

            # Iterate over the AIN_DIFF (differential analog input ports) list
            for port in AIN_DIFF:
                # Collect multiple analog readings from each port, based on ANALOG_SAMPLE_COUNT
                for _ in range(ANALOG_SAMPLE_COUNT):
                    # Read an analog value from the device at the specified port and register
                    analog_input = analog_input + mmw.read_object(device_ip, device_id, port[2], 0)

                # Calculate the average of the analog readings for this port
                analog_input = analog_input / ANALOG_SAMPLE_COUNT

                # Convert the average analog reading to a voltage and append to the measured_voltage list
                measured_voltage.append(diff_analog_to_voltage(analog_input, adc_voltage_difference))

                # Reset analog_input to 0 for the next port
                analog_input = 0

        else:
            # Log a warning if the device is not recognized (not a Circulo or Node device)
            pytest.skip(f"{device_name} at position {device_position} is not a supported device.")

        # Reset the DAQ voltages
        daq.write('DAC0', 0)
        daq.write('DAC1', 0)

        # Compare the measured voltage with the expected voltage difference
        for voltage in measured_voltage:
            diff_voltage = applied_voltage_dac1 - applied_voltage_dac0
            min_range_diff_voltage = diff_voltage - ANALOG_ERROR_TO_ALLOW
            max_range_diff_voltage = diff_voltage + ANALOG_ERROR_TO_ALLOW

            # Assert that the measured voltage is within the expected range
            assert voltage == pytest.approx(diff_voltage, abs=ANALOG_ERROR_TO_ALLOW), \
                f"For an applied differential voltage of {diff_voltage} V, the measured value {voltage} V " \
                f"is not within the range [{min_range_diff_voltage}, {max_range_diff_voltage}] for device " \
                f"{device_name} at position {device_position}"
