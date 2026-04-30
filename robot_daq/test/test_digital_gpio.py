__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2020, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

"""Check Digital pins of the node"""

import re
import time
import random
import logging

logger = logging.getLogger(__name__)

CIRCULO_LABJACK_PINS = ["EIO0", "EIO1", "EIO2", "EIO3"]
NODE_LABJACK_PINS    = ["CIO0", "CIO1", "CIO2", "CIO3"]

def configure_gpio(mmw, device_ip, device_id, gpio_range, direction):
    """
    Configure GPIO pins as input/output.
    """
    for i in gpio_range:
        mmw.write_object(device_ip, device_id, 0x2210, i, direction)
    mmw.reload_drive_configuration(device_ip, device_id)

def write_labjack_values(daq, pins, output_list):
    """
    Write random 1s and 0s to Labjack output pins.
    """
    for x in pins:
        val = random.randint(0, 1)
        daq.write(x, val)
        output_list.append(val)

def read_digital_inputs(mmw, device_ip, device_id, gpio_mask):
    """
    Read digital inputs from the device and apply the appropriate mask.
    """
    digital_input = mmw.read_object(device_ip, device_id, 0x60FD, 0) >> 16
    digital_input = digital_input & gpio_mask
    digital_input_str = format(digital_input, '0{}b'.format(len(bin(gpio_mask))-2))
    digital_input_list = [int(x) for x in str(digital_input_str)]
    digital_input_list.reverse()
    return digital_input_list

def reset_labjack(daq, pins):
    """
    Reset the Labjack by setting all output pins to 0.
    """
    for x in pins:
        daq.write(x, 0)

def reset_gpio(mmw, device_ip, device_id, gpio_range):
    """
    Reset GPIO configuration to input and reload the configuration.
    """
    for i in gpio_range:
        mmw.write_object(device_ip, device_id, 0x2210, i, 0)
    mmw.reload_drive_configuration(device_ip, device_id)

def check_labjack_low_voltage(daq, pins, threshold=0.5):
    """
    Check if the voltage on the Labjack pins is below the given threshold.
    Returns True if all pins are below the threshold, otherwise False.
    """
    for pin in pins:
        voltage = daq.read(pin)  # Read voltage from the Labjack pin
        if voltage >= threshold:  # If any pin voltage is above the threshold
            return False
    return True

def check_labjack_high_voltage(daq, pins, threshold=0.5):
    """
    Check if the voltage on the Labjack pins is below the given threshold.
    Returns True if all pins are below the threshold, otherwise False.
    """
    for pin in pins:
        voltage = daq.read(pin)  # Read voltage from the Labjack pin
        if voltage < threshold:  # If any pin voltage is above the threshold
            return False
    return True

class TestDigitalPins:
    """
    Test Digital GPIOs in both input and output configurations with the help of a Labjack T7 DAQ device
    """

    def test_digital_input_pins(self, mmw, device, daq):
        """
        Test all four Digital GPIOs configured as digital inputs.
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info("running on {} at position {}".format(device_name, device_position))

        mmw.write_object(device_ip, device_id, 0x6040, 0, 0)

        if re.search(r'(Circulo)', device_name):
            # Configure first 3 GPIOs as input for Circulo
            configure_gpio(mmw, device_ip, device_id, range(1, 4), 2)

            labjack_output = []
            write_labjack_values(daq, ["EIO0", "EIO1", "EIO2"], labjack_output)

            time.sleep(2)

            digital_input_list = read_digital_inputs(mmw, device_ip, device_id, 0b111)

            # Reset labjack and GPIOs
            reset_labjack(daq, ["EIO0", "EIO1", "EIO2"])

        else:
            # Configure all 4 GPIOs as input
            configure_gpio(mmw, device_ip, device_id, range(1, 5), 2)

            labjack_output = []
            write_labjack_values(daq, NODE_LABJACK_PINS, labjack_output)

            time.sleep(2)

            digital_input_list = read_digital_inputs(mmw, device_ip, device_id, 0b1111)

            # Reset labjack and GPIOs
            reset_labjack(daq, NODE_LABJACK_PINS)

        # Reset GPIOS
        reset_gpio(mmw, device_ip, device_id, range(1, 5))

        # Assert that the applied values match the measured values
        assert digital_input_list == labjack_output, \
            f"Applied Labjack output is not what was measured as digital input values for device {device_name} at position {device_position}."

        # Additional assert to check that the digital inputs are low (0) after resetting the GPIOs
        digital_inputs_after_reset = read_digital_inputs(mmw, device_ip, device_id, 0b1111)

        assert all(value == 0 for value in digital_inputs_after_reset), \
            f"Not all digital input pins are low after resetting GPIOs for device {device_name} at position {device_position}."

    def test_digital_output_pins(self, mmw, device, daq):
        """
        Test all four Digital GPIOs configured as digital outputs.
        """
        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info("running on {} at position {}".format(device_name, device_position))

        # Configure all GPIOs as output
        configure_gpio(mmw, device_ip, device_id, range(1, 5), 3)

        time.sleep(5)

        # Generate a random integer between 0 and 15 (inclusive)
        output_value = random.randint(0, 15)

        # Convert the output value to a 4-bit binary string (e.g., '0001' for 1)
        output_value_str = format(output_value, '04b')

        # Convert the binary string to a list of integers (e.g., ['0', '0', '0', '1'] for 1)
        output_value_list = [int(x) for x in output_value_str]

        # Reverse the list to match the expected order of bits (least significant bit first)
        output_value_list.reverse()

        # Write the output value to digital physical and digital mask object
        mmw.write_object(device_ip, device_id, 0x60FE, 2, 4294901760)
        mmw.write_object(device_ip, device_id, 0x60FE, 1, output_value << 16)

        labjack_input = []

        if re.search(r'(Circulo)', device_name):
            for x in CIRCULO_LABJACK_PINS:
                labjack_input.append(daq.read(x))
            reset_gpio(mmw, device_ip, device_id, range(1, 5))

            # Check if the voltages on the Labjack pins are low (i.e., less than a certain threshold)
            assert check_labjack_low_voltage(daq, CIRCULO_LABJACK_PINS, threshold=0.5), \
                f"Labjack input voltages are not low after resetting the GPIOs for device {device_name} at position {device_position}."

        else:
            for x in NODE_LABJACK_PINS:
                labjack_input.append(daq.read(x))
            reset_gpio(mmw, device_ip, device_id, range(1, 5))

            # Check if the voltages on the Labjack pins are High (i.e., less than a certain threshold)
            assert check_labjack_high_voltage(daq, NODE_LABJACK_PINS, threshold=0.5), \
                f"Labjack input voltages are not low after resetting the GPIOs for device {device_name} at position {device_position}."

        # Reset the output physical output by writing 0 to 0x60FE
        mmw.write_object(device_ip, device_id, 0x60FE, 1, 0)

        # Assert that the applied output matches the measured labjack input
        assert output_value_list == labjack_input, \
            f"Applied output is not what was measured on labjack input for device {device_name} at position {device_position}."
