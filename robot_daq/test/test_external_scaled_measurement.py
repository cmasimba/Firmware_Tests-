__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2020, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"


"""
Tests for External Scaled Measurements on Analog Inputs
This script tests the external scaled measurements of analog inputs on Synapticon devices by applying voltage through a
DAQ (Data Acquisition) system and verifying the corresponding scaled measurements. The tests ensure that the measured
scaled values remain within acceptable error limits when compared to calculated values based on polynomial coefficients.
It also verifies the behavior of the system when input voltages fall below warning or error thresholds, testing for
proper error and warning reporting.
"""

import time
import math
import pytest
import random
import logging

logger = logging.getLogger(__name__)

REFERENCE_ERROR    = 3
REFERENCE_WARNING  = REFERENCE_ERROR - (0.05 * REFERENCE_ERROR)
LOWER_THAN_WARNING = REFERENCE_WARNING - 1.5
HIGHER_THAN_ERROR  = REFERENCE_ERROR + 1.5
HIGHER_THAN_WARNING_LOWER_THAN_ERROR = (REFERENCE_ERROR + REFERENCE_WARNING) / 2
ANALOG_MAX_OUTPUT  = 5
DAC_CALIBRATE      = 2 - (ANALOG_MAX_OUTPUT / 5)

@pytest.mark.usefixtures("mmw", "device_list", 'skip_if_no_devices', 'daq')
class TestExternalScaledMeasurements:
    """
    Contains the following tests on the External Scaled Measurements:
    - test_scaled_measurement_error - Tests the error between calculated and measured scaled measurements.
    - test_scaled_measurement_limits - Tests the error and warning limits applied on the external scaled measurements.

    """
    @pytest.mark.parametrize('resistance_daq', (0,   int(random.uniform(1, 1000))))
    def test_scaled_measurement_error(self, mmw, device, daq,resistance_daq):
        """
        Evaluate, for an Analog input, the error between the value read by the device
        and the value calculated through the polynomial.

        - Generate and set random external scaled measurement polynomial coefficients and the external resistance.
        - Generate a random value to be set through the Labjack DAQ device to the analog input of the Node.
        - Based on the above values, calculate the corresponding external scaled measurement.
        - Read the corresponding measured external scaled measurement value directly from the node.
        - ASSERT - the measured and the calculated values should fall within a recommended error %.
        """
        # Maximum difference allowed is 6% (decided based on Circulo tolerance levels as per HW team investigation)
        MAXIMUM_ERROR = 0.06

        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info("running on {} at position {}".format(device_name, device_position))

        # Reset Fault
        if mmw.has_fault(device_ip, device_id):
            mmw.reset_fault(device_ip, device_id)

        # Choose Analog Input Channel 1
        mmw.write_object(device_ip, device_id, 0x2038, 2, 1)

        # Set the error thresholds to a large value to avoid triggering the fault while testing
        mmw.write_object(device_ip, device_id, 0x2038, 11, 2147483640)
        mmw.write_object(device_ip, device_id, 0x2038, 12, -2147483640)

        # Randomly select the coefficients for the polynomial and the resistance used for scaling the analog inputs.
        a0 = random.uniform(0, 1)
        a1 = random.uniform(0, 0.1)
        a2 = random.uniform(0, 0.01)
        a3 = random.uniform(0, 0.001)
        a4 = random.uniform(0, 0.0001)
        a5 = random.uniform(0, 0.00001)

        # Apply the above selected coefficients and the resistance on the device
        mmw.write_object(device_ip, device_id, 0x2038, 3, resistance_daq)
        mmw.write_object(device_ip, device_id, 0x2038, 4, a0)
        mmw.write_object(device_ip, device_id, 0x2038, 5, a1)
        mmw.write_object(device_ip, device_id, 0x2038, 6, a2)
        mmw.write_object(device_ip, device_id, 0x2038, 7, a3)
        mmw.write_object(device_ip, device_id, 0x2038, 8, a4)
        mmw.write_object(device_ip, device_id, 0x2038, 9, a5)

        # Without force re-loading, some od parameters my not be correctly parsed
        mmw.reload_drive_configuration(device_ip, device_id)

        # Write a random value to DAC1 port
        daq_value = round(random.uniform(0, 5)) * DAC_CALIBRATE
        daq.write('DAC1', daq_value)
        time.sleep(1)

        no_of_samples = 100
        analog_input  = 0
        scaled_measurement_collected = 0

        for _ in range(0, no_of_samples):
            # Read the analog input 1 from the Node that corresponds to the output from the labjack
            analog_input += mmw.read_object(device_ip, device_id, 0x2401, 0)
            # Read the corresponding scaled measurement which is the filtered and polynomial fitted analog input
            scaled_measurement_collected += mmw.read_object(device_ip, device_id, 0x2038, 1)


        # Fix Me: Circulo seems to be noisier so averaging the analog input and scaled measurement
        analog_input = analog_input / no_of_samples
        scaled_measurement_collected = scaled_measurement_collected / no_of_samples

        # The resistance indicates the pull down-resistor connected to the analog input.
        if resistance_daq == 0:
            x = analog_input
        else:
            x = resistance_daq / (65535 / analog_input - 1)

        # Construct the polynomial to calculated the value of the sensor
        scaled_measurement_calculated = (a5 * x**5) + (a4 * x**4) + (a3 * x**3) + (a2 * x**2) + (a1 * x) + a0

        # Evaluate difference between the value read and the value calculated
        error = abs((scaled_measurement_collected - scaled_measurement_calculated) / scaled_measurement_collected)

        # Set the port back to 0, no need to wait
        daq.write('DAC1', 0)

        # The error between the calculated & the measured scaled values should be within the stipulated percentage.
        assert error < MAXIMUM_ERROR, f"The measured ({scaled_measurement_collected}) & calculated ({scaled_measurement_calculated}) values differ by {error*100}% which " \
                                      f"exceeds the maximum error allowed.({MAXIMUM_ERROR*100}%) for {device_name} at position {device_position}."

    @pytest.mark.parametrize("daq_voltage, expected_warning, expected_fault", [
        (LOWER_THAN_WARNING, False, False),                   # No warning, No error
        (HIGHER_THAN_WARNING_LOWER_THAN_ERROR, True, False),  # Warning, No error
        (HIGHER_THAN_ERROR, True, True)                       # No warning, Error
    ])
    def test_scaled_measurement_limits(self, mmw, device, daq, daq_voltage, expected_warning, expected_fault):
        """
        Tests the external scaled analog input measurement limits by triggering the appropriate warnings and errors.

        - Set an Analog input error threshold.
        - Set a specific analog input below the error & warning threshold by using a DAQ device.
        - ASSERT: No corresponding error or warning has been reported.
        - Set a specific analog input above the warning threshold but below the error threshold by using a DAQ device.
        - ASSERT: A corresponding warning has been reported but no error report.
        - Set a specific analog input above the error threshold by using a DAQ device.
        - ASSERT: A corresponding error has been reported.
        """

        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info("running on {} at position {}".format(device_name, device_position))

        # Reset Fault
        if mmw.has_fault(device_ip, device_id):
            mmw.reset_fault(device_ip, device_id)

        # Choose Analog Input Channel 1
        mmw.write_object(device_ip, device_id, 0x2038, 2, 1)

        # Write DAC1 port to low
        daq.write('DAC1', 0)
        time.sleep(1)

        # Set the coefficients of the polynomial for external measurements scaling.
        mmw.write_object(device_ip, device_id, 0x2038, 4, 0)
        mmw.write_object(device_ip, device_id, 0x2038, 5, 1)
        mmw.write_object(device_ip, device_id, 0x2038, 6, 0)
        mmw.write_object(device_ip, device_id, 0x2038, 7, 0)
        mmw.write_object(device_ip, device_id, 0x2038, 8, 0)
        mmw.write_object(device_ip, device_id, 0x2038, 9, 0)

        # Set a value for the resistance and set the parameter in the OD
        mmw.write_object(device_ip, device_id, 0x2038, 3, 0)

        # Without force re-loading, some od parameters my not be correctly parsed
        mmw.reload_drive_configuration(device_ip, device_id)
        time.sleep(1)

        # Read the value of the analog input after applying the scalar measurement transformation
        daq.write('DAC1', REFERENCE_ERROR * DAC_CALIBRATE)
        time.sleep(2)

        error_threshold = mmw.read_object(device_ip, device_id, 0x2038, 1)
        error_threshold = math.ceil(error_threshold)
        mmw.write_object(device_ip, device_id, 0x2038, 11, error_threshold)
        daq.write('DAC1', 0)
        time.sleep(1)

        # Without force re-loading some parameters may not be correctly parsed
        mmw.reload_drive_configuration(device_ip, device_id)
        time.sleep(1)

        # Apply the desired voltage using the DAQ device as per the parametrized value
        daq.write('DAC1', daq_voltage * DAC_CALIBRATE)
        time.sleep(2)

        # Assert that the correct fault and warning statuses are generated
        if expected_warning:
            assert mmw.has_warning(device_ip, device_id), f"Warning not reported for device {device_name} at position {device_position}"

        if expected_fault:
            assert mmw.has_fault(device_ip, device_id), f"Fault not reported for device {device_name} at position {device_position}"

        # Reset the DAQ output to 0
        daq.write('DAC1', 0)
        time.sleep(1)
