__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

import logging
import pytest
import time
import random
import math
import re
import numpy as np

# Set up logger for the module
logger = logging.getLogger(__name__)

# Object Dictionary Indices for Touch Probe Functionality (from IEC 61800-7-201)
OBJ_GPIO_PIN_CONFIG                 = 0x2210
OBJ_TOUCH_PROBE_FUNCTION            = 0x60B8
OBJ_TOUCH_PROBE_STATUS              = 0x60B9
OBJ_TOUCH_PROBE_POS1_POS_VAL        = 0x60BA  # This object stores the precise position of the motor once the drive detecets a rising edge on its touch probe input 1
OBJ_TOUCH_PROBE_POS1_TIME_POS_VAL   = 0x60D1  # This object stores the timestamp once the drive detecets a rising edge on its touch probe input 1
OBJ_TOUCH_PROBE_POS1_NEG_VAL        = 0x60BB  # This object stores the precise position of the motor once the drive detecets a falling edge on its touch probe input 1
OBJ_TOUCH_PROBE_POS1_TIME_NEG_VAL   = 0x60D2  # This object stores the timestamp once the drive detecets a falling edge on its touch probe input 1
OBJ_TOUCH_PROBE_SOURCE              = 0x60D0
OBJ_POSITION_ACTUAL_VALUE           = 0x6064
OBJ_CONTROL_WORD                    = 0x6040
OBJ_MODES_OF_OPERATION              = 0x6060

# Touch Probe Function Bits (from IEC 61800-7-201, 0x60B8)
TP1_ENABLE_BIT                = 0
TP1_TRIGGER_MODE              = 1 # 0: Trigger first event, 1: Continuous
TP1_TRIGGER_SOURCE_BIT_0      = 2
TP1_TRIGGER_SOURCE_BIT_1      = 3
TP1_POS_EDGE_SAMPLE_ENABLE_BIT= 4
TP1_NEG_EDGE_SAMPLE_ENABLE_BIT= 5
TP2_ENABLE_BIT                = 8
TP2_TRIGGER_MODE_BIT_0        = 9
TP2_TRIGGER_SOURCE_BIT_0      = 10
TP2_TRIGGER_SOURCE_BIT_1      = 11
TP2_POS_EDGE_SAMPLE_ENABLE_BIT= 12
TP2_NEG_EDGE_SAMPLE_ENABLE_BIT= 13

# Touch Probe Status Bits (from IEC 61800-7-201, 0x60B9)
TP1_IS_ENABLED_BIT            = 0
TP1_POS_EDGE_VALUE_STORED_BIT = 1
TP1_NEG_EDGE_VALUE_STORED_BIT = 2
TP2_IS_ENABLED_BIT            = 8
TP2_POS_EDGE_VALUE_STORED_BIT = 9
TP2_NEG_EDGE_VALUE_STORED_BIT = 10


CIRCULO_LABJACK_PINS = ["EIO0", "EIO1", "EIO2", "EIO3"]
NODE_LABJACK_PINS    = ["CIO0", "CIO1", "CIO2", "CIO3"]
INTEGRO_LABJACK_PINS    = ["CIO0", "EIO2", "CIO2"]


def write_labjack_values(daq, pins, output_list):
    """
    Write random 1s and 0s to Labjack output pins.
    """
    for x in pins:
        val = random.randint(0, 1)
        daq.write(x, val)
        output_list.append(val)

def get_expected_precision_ns(gpio_subindex, device_name):
        """
        Returns the expected time precision in nanoseconds based on the DIO port type.
        This function needs to be populated with your device's actual specifications.
        Your spec mentions: 1-bit port (1.94 us), 4-bit port (7.8 us), etc.
        Converting these to nanoseconds.
        """
        if re.search(r'(Node)', device_name):
                return 1940 # All pins are 1-bit ports -> 1.94 us = 1940 ns
        elif re.search(r'(Circulo)', device_name):
            if gpio_subindex == 1 | gpio_subindex == 2 | gpio_subindex == 3 :
                return 1940
            elif gpio_subindex == 4 | gpio_subindex == 5 | gpio_subindex == 6 :
                return 7800
            elif gpio_subindex == 7:
                return 15620
        elif re.search(r'(Integro)', device_name):
            if gpio_subindex == 1 | gpio_subindex == 2:
                return 1940
            elif gpio_subindex == 3 | gpio_subindex == 4:
                return 7800
        else:
            return 0

def skip_if_firmware_is_older_than(device, required_major, required_minor):
    """
    Skips the test if the device firmware is older than the required version.
    """
    firmware_version_str = device.get('initial_firmware', 'v0.0.0')

    # Extract version numbers using regex, e.g., from "v5.6.0-..."
    match = re.search(r'v(\d+)\.(\d+)', firmware_version_str)
    if not match:
        pytest.skip(f"Could not parse firmware version '{firmware_version_str}'. Skipping test.")
        return

    major = int(match.group(1))
    minor = int(match.group(2))

    if major < required_major or (major == required_major and minor < required_minor):
        pytest.skip(f"Test requires firmware v{required_major}.{required_minor} or newer, but device has {firmware_version_str}. Skipping.")



class TestTouchProbe:
    """
    Test suite for validating the touch probe functionality of Synapticon devices based on IEC 61800-7-201.
    """
    @pytest.fixture(autouse=True)
    def check_firmware(self, device):
        """
        This fixture automatically runs for each test in the class.
        It skips the test if the device firmware is older than v5.6.
        """
        skip_if_firmware_is_older_than(device, 5, 6)

    @pytest.mark.parametrize("gpio_pin_subindex", [1]) # In this test case we are using the GPIO pin 1
    @pytest.mark.parametrize("trigger_source ", [0, 1, 2, 3])
    def test_invalid_source(self, mmw, device, gpio_pin_subindex, trigger_source):
        """
        Tests that setting unsupported touch probe sources or configurations in 0x60B8
        raises the appropriate error (TpFnCfg).
        """
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']

        logger.info(f"Running invalid configuration test on device {device_name} at position {device_position} ")
        logger.info(f"Current drive state {mmw.get_device_state(device_ip,device_id )} ")

        mmw.write_object(device_ip, device_id, OBJ_GPIO_PIN_CONFIG, gpio_pin_subindex, 27)

        touch_prob_func_object_init = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_FUNCTION, 0)

        # Enabling Touch prob 1 and Setting the trigger source
        # 0x60B8: bit 0 (Enable TP1) | bits 2,3 (= trigger_source)

        enable_touch_probe = (1 << TP1_ENABLE_BIT)
        touch_probe_function_config = enable_touch_probe | ( trigger_source << TP1_TRIGGER_SOURCE_BIT_0)

        logger.info(f"Attempting Touch probe configuration: {bin(touch_probe_function_config)}")
        mmw.write_object(device_ip, device_id, OBJ_TOUCH_PROBE_FUNCTION, 0, touch_probe_function_config)

        mmw.reload_drive_configuration(device_ip, device_id)

        error_report = mmw.error_report(device_ip, device_id)

        if not trigger_source:
            assert "NoFault" in error_report and not(mmw.has_fault(device_ip, device_id)), \
            f"Test Failed: Expected NoFault for toutch prob source input 1, got '{error_report}' for {device_id}"
        else:
            if mmw.has_fault(device_ip, device_id):
                logger.warning(f"Fault state! Error raised: {error_report}")
                assert "TpFnCfg" in error_report, \
                    f"Test Failed: Expected TpFnCfg error for touch probe source {trigger_source}, got '{error_report}' "
            else:
                pytest.fail(reason= "No fault state detected")


        if mmw.has_fault(device_ip, device_id):
        # If fault exists, reset the fault
            mmw.write_object(device_ip, device_id, OBJ_TOUCH_PROBE_FUNCTION, 0, touch_prob_func_object_init)
            mmw.reset_fault(device_ip, device_id)
            mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)
            logger.info(f"Current drive state after resetting fault {mmw.get_device_state(device_ip,device_id )} ")

        time.sleep(0.5)


    @pytest.mark.parametrize("gpio_pin_subindex", [1]) # In this test case we are using the GPIO pin 1
    def test_enable_touch_probe_2(self, mmw, device, gpio_pin_subindex):
        """
        Tests that setting unsupported touch probe sources or configurations in 0x60B8
        raises the appropriate error (TpFnCfg).
        """
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']

        logger.info(f"Running invalid configuration test on device {device_name} at position {device_position} ")
        logger.info(f"Current drive state {mmw.get_device_state(device_ip,device_id )} ")

        mmw.write_object(device_ip, device_id, OBJ_GPIO_PIN_CONFIG, gpio_pin_subindex, 27)

        touch_prob_func_object_init = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_FUNCTION, 0)

        # Enabling Touch prob 2
        # 0x60B8: bit 8 (Enable TP2)

        invalid_config_tp2_enable = (1 << TP2_ENABLE_BIT)

        logger.info(f"Attempting Touch probe configuration: {bin(invalid_config_tp2_enable)}")
        mmw.write_object(device_ip, device_id, OBJ_TOUCH_PROBE_FUNCTION, 0, invalid_config_tp2_enable)

        mmw.reload_drive_configuration(device_ip, device_id)

        error_report = mmw.error_report(device_ip, device_id)

        if mmw.has_fault(device_ip, device_id):
            logger.warning(f"Fault state! Error raised: {error_report}")
            assert "TpFnCfg" in error_report, \
                f"Test Failed: Expected TpFnCfg error for enabling touch probe 2' "
        else:
            pytest.fail(reason= "No fault state detected")


        if mmw.has_fault(device_ip, device_id):
        # If fault exists, reset the fault
            mmw.write_object(device_ip, device_id, OBJ_TOUCH_PROBE_FUNCTION, 0, touch_prob_func_object_init)
            mmw.reset_fault(device_ip, device_id)
            mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)
            logger.info(f"Current drive state after resetting fault {mmw.get_device_state(device_ip,device_id )} ")

        time.sleep(0.5)


    @pytest.mark.parametrize("gpio_pin_subindex", [1]) # In this test case we are using the GPIO pin 1
    def test_reset_when_disabling(self, mmw, device, gpio_pin_subindex, daq):
        """
        Tests that setting unsupported touch probe sources or configurations in 0x60B8
        raises the appropriate error (TpFnCfg).
        """
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']

        logger.info(f"Running invalid configuration test on device {device_name} at position {device_position} ")
        logger.info(f"Current drive state {mmw.get_device_state(device_ip,device_id )} ")

        mmw.write_object(device_ip, device_id, OBJ_GPIO_PIN_CONFIG, gpio_pin_subindex, 27)

        touch_prob_func_object_init = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_FUNCTION, 0)
        rising_edge_init_timestamp = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_POS_VAL, 0)
        falling_edge_init_timestamp = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_NEG_VAL, 0)

        # Enabling Touch prob 2
        # 0x60B8: bit 8 (Enable TP2)

        enable_sampling_on_rising_falling_edges = (1 << TP1_ENABLE_BIT)|(1 << TP1_POS_EDGE_SAMPLE_ENABLE_BIT) | (1 << TP1_NEG_EDGE_SAMPLE_ENABLE_BIT)
        enable_continuous_sampling = enable_sampling_on_rising_falling_edges | (1 << TP1_TRIGGER_MODE)

        logger.info(f"Attempting Touch probe configuration: {bin(enable_continuous_sampling)}")
        mmw.write_object(device_ip, device_id, OBJ_TOUCH_PROBE_FUNCTION, 0, enable_continuous_sampling)

        mmw.reload_drive_configuration(device_ip, device_id)

        error_report = mmw.error_report(device_ip, device_id)
        assert not mmw.has_fault(device_ip, device_id), \
            f"Test Failed: Device in fault state "


        # Checking if the touch probe is working as expected by checking if the edges trigger a chnage in the timestamps and the status
        # we are not testing the variance in position because the is no motors connected to the daq drives

        # Trigger a rising edge

        if re.search(r'(Circulo)', device_name):
            daq.write(CIRCULO_LABJACK_PINS [gpio_pin_subindex-1], 1)
        elif re.search(r'(Node)', device_name):
            daq.write(NODE_LABJACK_PINS [gpio_pin_subindex-1],  1)
        elif re.search(r'(Integro)', device_name):
            daq.write(INTEGRO_LABJACK_PINS [gpio_pin_subindex-1],  1)

        rising_edge_timestamp = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_POS_VAL, 0)
        status_after_edge = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_STATUS, 0)

        assert rising_edge_init_timestamp != rising_edge_timestamp, \
            f"Test Failed: No change in the timestamp after rising edge. Touch probe is not working as expected "

        assert status_after_edge & (1 << TP1_POS_EDGE_VALUE_STORED_BIT ), \
            f"Test Failed: No positive edge value stored "

        time.sleep(3)

        # Trigger a falling edge
        if re.search(r'(Circulo)', device_name):
            daq.write(CIRCULO_LABJACK_PINS [gpio_pin_subindex-1], 0)
        elif re.search(r'(Node)', device_name):
            daq.write(NODE_LABJACK_PINS [gpio_pin_subindex-1],  0)
        elif re.search(r'(Integro)', device_name):
            daq.write(INTEGRO_LABJACK_PINS [gpio_pin_subindex-1],  0)

        falling_edge_timestamp = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_NEG_VAL, 0)
        status_after_edge = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_STATUS, 0)

        assert falling_edge_init_timestamp != falling_edge_timestamp, \
            f"Test Failed: No changes deteceted after falling edge. Touch probe is not working as expected"

        assert status_after_edge & (1 << TP1_NEG_EDGE_VALUE_STORED_BIT ), \
            f"Test Failed: No negative edge value stored"

        # Disable touch probe
        disable_touch_probe_config = enable_continuous_sampling & (not (1 << TP1_IS_ENABLED_BIT) )
        mmw.write_object(device_ip, device_id, OBJ_TOUCH_PROBE_FUNCTION, 0, disable_touch_probe_config)

        # Check that the first 3bits of touch probe status are set to 0

        status_after_switch_off= mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_STATUS, 0)
        assert not (status_after_switch_off & 7), \
            f"Test Failed: Touch probe status not reset"

        rising_edge_timestamp_after_switch_off = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_POS_VAL, 0)
        assert rising_edge_timestamp_after_switch_off == rising_edge_timestamp , \
            f"Test Failed: Diabling touch probe did not conserve the value of the positive edge timestamp"

        falling_edge_timestamp_after_switch_off = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_NEG_VAL, 0)
        assert falling_edge_timestamp_after_switch_off == falling_edge_timestamp , \
            f"Test Failed: Diabling touch probe did not conserve the value of the negative edge timestamp"


    @pytest.mark.parametrize("gpio_pin_subindex", [1]) # In this test case we are using the GPIO pin 1
    def test_first_time_trigger(self, mmw, device, gpio_pin_subindex, daq):
        """
        Tests that setting unsupported touch probe sources or configurations in 0x60B8
        raises the appropriate error (TpFnCfg).
        """
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']

        logger.info(f"Running invalid configuration test on device {device_name} at position {device_position} ")
        logger.info(f"Current drive state {mmw.get_device_state(device_ip,device_id )} ")

        mmw.write_object(device_ip, device_id, OBJ_GPIO_PIN_CONFIG, gpio_pin_subindex, 27)

        # Enabling Touch prob 2
        # 0x60B8: bit 8 (Enable TP2)

        enable_sampling_on_rising_falling_edges = (1 << TP1_ENABLE_BIT)|(1 << TP1_POS_EDGE_SAMPLE_ENABLE_BIT) | (1 << TP1_NEG_EDGE_SAMPLE_ENABLE_BIT)
        enable_trigger_first_event_sampling = enable_sampling_on_rising_falling_edges | (0 << TP1_TRIGGER_MODE)

        logger.info(f"Attempting Touch probe configuration: {bin(enable_trigger_first_event_sampling)}")
        mmw.write_object(device_ip, device_id, OBJ_TOUCH_PROBE_FUNCTION, 0, enable_trigger_first_event_sampling)
        mmw.reload_drive_configuration(device_ip, device_id)

        error_report = mmw.error_report(device_ip, device_id)
        assert not mmw.has_fault(device_ip, device_id), \
            f"Test Failed: Device in fault state "


        rising_edge_timestamp = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_POS_VAL, 0)
        falling_edge_timestamp = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_NEG_VAL, 0)

        rising_edge_pos_val = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_POS_VAL, 0)
        falling_edge_pos_val = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_NEG_VAL, 0)

        status = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_STATUS, 0)

        # Checking that touch probe is enabled
        assert status & (1 << TP1_IS_ENABLED_BIT), \
            f"Test Failed: Touch probe not enabled "



        for i in range(2):
            # Trigger a rising edge
            if re.search(r'(Circulo)', device_name):
                daq.write(CIRCULO_LABJACK_PINS [gpio_pin_subindex-1], 1)
            elif re.search(r'(Node)', device_name):
                daq.write(NODE_LABJACK_PINS [gpio_pin_subindex-1],  1)
            elif re.search(r'(Integro)', device_name):
                daq.write(INTEGRO_LABJACK_PINS [gpio_pin_subindex-1], 1)


            status_post_edge = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_STATUS, 0)
            assert status_post_edge & (1 << TP1_POS_EDGE_VALUE_STORED_BIT ), \
                f"Test Failed: No positive edge values stored "


            rising_edge_timestamp_post_rising_edge = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_POS_VAL, 0)
            rising_edge_pos_val_post_rising_edge = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_POS_VAL, 0)

            if not i:
                assert (rising_edge_timestamp != rising_edge_timestamp_post_rising_edge), \
                    f"Test Failed: No change in the positive timestamp and position after rising edge. Touch probe is not working as expected "
            else:
                assert (rising_edge_timestamp == rising_edge_timestamp_post_rising_edge), \
                    f"Test Failed: Change in the positive timestamp and position after the second rising edge. Touch probe is not working as expected "


            falling_edge_timestamp_post_rising_edge = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_NEG_VAL, 0)
            falling_edge_pos_val_post_rising_edge = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_NEG_VAL, 0)

            assert (falling_edge_timestamp == falling_edge_timestamp_post_rising_edge) and (falling_edge_pos_val_post_rising_edge == falling_edge_pos_val), \
                f"Test Failed: changes in the negative timestamp and position after rising edge. Touch probe is not working as expected "

            time.sleep(3)

            # Trigger a falling edge
            if re.search(r'(Circulo)', device_name):
                daq.write(CIRCULO_LABJACK_PINS [gpio_pin_subindex-1], 0)
            elif re.search(r'(Node)', device_name):
                daq.write(NODE_LABJACK_PINS [gpio_pin_subindex-1],  0)
            elif re.search(r'(Integro)', device_name):
                daq.write(INTEGRO_LABJACK_PINS [gpio_pin_subindex-1],  0)


            status_post_edge = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_STATUS, 0)
            assert status_post_edge & (1 << TP1_NEG_EDGE_VALUE_STORED_BIT ), \
                f"Test Failed: No negative edge values stored "


            rising_edge_timestamp = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_POS_VAL, 0)
            rising_edge_pos_val= mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_POS_VAL, 0)


            assert (rising_edge_timestamp_post_rising_edge == rising_edge_timestamp) and (rising_edge_pos_val== rising_edge_pos_val_post_rising_edge), \
                f"Test Failed: changes in the positive timestamp and position after rising edge. Touch probe is not working as expected "


            falling_edge_timestamp = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_NEG_VAL, 0)
            falling_edge_pos_val = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_NEG_VAL, 0)
            if not i:
                assert (falling_edge_timestamp != falling_edge_timestamp_post_rising_edge), \
                    f"Test Failed: No changes in the negative timestamp and position after rising edge. Touch probe is not working as expected "
            else:
                assert (falling_edge_timestamp == falling_edge_timestamp_post_rising_edge), \
                    f"Test Failed: Changes in the negative timestamp and position after the second falling edge. Touch probe is not working as expected "

            time.sleep(3)


    @pytest.mark.parametrize("gpio_pin_subindex", [1]) # In this test case we are using the GPIO pin 1
    def test_continuous_trigger(self, mmw, device, gpio_pin_subindex, daq):
        """
        Tests that setting unsupported touch probe sources or configurations in 0x60B8
        raises the appropriate error (TpFnCfg).
        """
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']

        logger.info(f"Running invalid configuration test on device {device_name} at position {device_position} ")
        logger.info(f"Current drive state {mmw.get_device_state(device_ip,device_id )} ")

        mmw.write_object(device_ip, device_id, OBJ_GPIO_PIN_CONFIG, gpio_pin_subindex, 27)

        # Enabling Touch prob 2
        # 0x60B8: bit 8 (Enable TP2)

        enable_sampling_on_rising_falling_edges = (1 << TP1_ENABLE_BIT)|(1 << TP1_POS_EDGE_SAMPLE_ENABLE_BIT) | (1 << TP1_NEG_EDGE_SAMPLE_ENABLE_BIT)
        enable_trigger_continuous_sampling = enable_sampling_on_rising_falling_edges | (1 << TP1_TRIGGER_MODE)

        logger.info(f"Attempting Touch probe configuration: {bin(enable_trigger_continuous_sampling)}")
        mmw.write_object(device_ip, device_id, OBJ_TOUCH_PROBE_FUNCTION, 0, enable_trigger_continuous_sampling)
        mmw.reload_drive_configuration(device_ip, device_id)

        error_report = mmw.error_report(device_ip, device_id)
        assert not mmw.has_fault(device_ip, device_id), \
            f"Test Failed: Device in fault state "

        rising_edge_timestamp = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_POS_VAL, 0)
        falling_edge_timestamp = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_NEG_VAL, 0)

        rising_edge_pos_val = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_POS_VAL, 0)
        falling_edge_pos_val = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_NEG_VAL, 0)

        status_init = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_STATUS, 0)

        # Checking that touch probe is enabled
        assert status_init & (1 << TP1_IS_ENABLED_BIT), \
            f"Test Failed: Touch probe not enabled "

        for i in range(5):

            # Trigger a rising edge
            if re.search(r'(Circulo)', device_name):
                daq.write(CIRCULO_LABJACK_PINS [gpio_pin_subindex-1], 1)
            elif re.search(r'(Node)', device_name):
                daq.write(NODE_LABJACK_PINS [gpio_pin_subindex-1],  1)
            elif re.search(r'(Integro)', device_name):
                daq.write(INTEGRO_LABJACK_PINS [gpio_pin_subindex-1],  1)


            status_post_edge = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_STATUS, 0)
            assert status_post_edge & (1 << TP1_POS_EDGE_VALUE_STORED_BIT ), \
                f"Test Failed: No positive edge values stored "


            rising_edge_timestamp_post_rising_edge = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_POS_VAL, 0)
            rising_edge_pos_val_post_rising_edge = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_POS_VAL, 0)


            assert (rising_edge_timestamp != rising_edge_timestamp_post_rising_edge), \
                f"Test Failed: No change in the positive timestamp and position after rising edge. Touch probe is not working as expected "


            falling_edge_timestamp_post_rising_edge = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_NEG_VAL, 0)
            falling_edge_pos_val_post_rising_edge = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_NEG_VAL, 0)

            assert (falling_edge_timestamp == falling_edge_timestamp_post_rising_edge) and (falling_edge_pos_val_post_rising_edge == falling_edge_pos_val), \
                f"Test Failed: changes in the negative timestamp and position after rising edge. Touch probe is not working as expected "

            time.sleep(1)


            # Trigger a falling edge
            if re.search(r'(Circulo)', device_name):
                daq.write(CIRCULO_LABJACK_PINS [gpio_pin_subindex-1], 0)
            elif re.search(r'(Node)', device_name):
                daq.write(NODE_LABJACK_PINS [gpio_pin_subindex-1],  0)
            elif re.search(r'(Integro)', device_name):
                daq.write(INTEGRO_LABJACK_PINS [gpio_pin_subindex-1],  0)


            status_post_edge = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_STATUS, 0)
            assert status_post_edge & (1 << TP1_NEG_EDGE_VALUE_STORED_BIT ), \
                f"Test Failed: No negative edge values stored "


            rising_edge_timestamp = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_POS_VAL, 0)
            rising_edge_pos_val = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_POS_VAL, 0)


            assert (rising_edge_timestamp_post_rising_edge == rising_edge_timestamp) and (rising_edge_pos_val == rising_edge_pos_val_post_rising_edge), \
                f"Test Failed: changes in the positive timestamp and position after rising edge. Touch probe is not working as expected "


            falling_edge_timestamp = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_NEG_VAL, 0)
            falling_edge_pos_val = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_NEG_VAL, 0)

            assert (falling_edge_timestamp != falling_edge_timestamp_post_rising_edge), \
                f"Test Failed: No changes in the negative timestamp and position after rising edge. Touch probe is not working as expected "

            time.sleep(3)



    @pytest.mark.skip(reason="This test in under development")
    @pytest.mark.parametrize("gpio_pin_subindex", [1]) # In this test case we are using the GPIO pin 1
    @pytest.mark.parametrize("toggle_count", [100])
    @pytest.mark.parametrize("constant_velocity", [50000])

    def test_precision(self, mmw, device, gpio_pin_subindex, toggle_count, constant_velocity, daq):
        """
        Tests that setting unsupported touch probe sources or configurations in 0x60B8
        raises the appropriate error (TpFnCfg).
        """
        device_name = device['name']
        device_position = device['position']
        device_ip = device['ip']
        device_id = device['id']


        encoder_enabled = False

        logger.info(f"Running touch probe precision test on device {device_name} at position {device_position} ")

        mmw.write_object(device_ip, device_id, OBJ_GPIO_PIN_CONFIG, gpio_pin_subindex, 27)

        enable_sampling_on_rising_falling_edges = (1 << TP1_ENABLE_BIT)|(1 << TP1_POS_EDGE_SAMPLE_ENABLE_BIT) | (1 << TP1_NEG_EDGE_SAMPLE_ENABLE_BIT)
        enable_trigger_continuous_sampling = enable_sampling_on_rising_falling_edges | (1 << TP1_TRIGGER_MODE)

        logger.info(f"Attempting Touch probe configuration: {bin(enable_trigger_continuous_sampling)}")
        mmw.write_object(device_ip, device_id, OBJ_TOUCH_PROBE_FUNCTION, 0, enable_trigger_continuous_sampling)
        mmw.reload_drive_configuration(device_ip, device_id)

        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)
        if position_encoder_index:
            if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
                logger.info("Position controller encoder is not enabled, position will always be set to 0")
            else:
                mmw.set_mode_of_operation(device_ip, device_id, mmw.PROFILE_VELOCITY_MODE)
                mmw.reload_drive_configuration(device_ip, device_id)
                mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)
                mmw.write_object(device_ip, device_id, 0x60FF, 0, constant_velocity) # Target velocity
                encoder_enabled = True



        error_report = mmw.error_report(device_ip, device_id)
        assert not mmw.has_fault(device_ip, device_id), \
            f"Test Failed: Device in fault state "

        status_init = mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_STATUS, 0)
        # Checking that touch probe is enabled
        assert status_init & (1 << TP1_IS_ENABLED_BIT), \
            f"Test Failed: Touch probe not enabled "


        trigger_time = []
        actual_positions= []
        recorded_pos_values= []  # This list will store the values in 0x60BA at each rising edge
        recorded_timestamp_values= [] # This list will store the values in 0x60D1 at each rising edge

        for i in range(1, toggle_count+1):

            # Trigger an edge
            if re.search(r'(Circulo)', device_name):
                daq.write(CIRCULO_LABJACK_PINS [gpio_pin_subindex-1], (i % 2))
            elif re.search(r'(Node)', device_name):
                daq.write(NODE_LABJACK_PINS [gpio_pin_subindex-1],  (i % 2))
            elif re.search(r'(Integro)', device_name):
                daq.write(INTEGRO_LABJACK_PINS [gpio_pin_subindex-1],  (i % 2))


            trigger_time.append(time.time())
            actual_positions.append(mmw.read_object(device_ip, device_id, OBJ_POSITION_ACTUAL_VALUE, 0) )

            if (i % 2): # A rising edge
                recorded_pos_values.append(mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_POS_VAL, 0) )
                recorded_timestamp_values.append(mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_POS_VAL, 0) )
            else:
                recorded_pos_values.append(mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_NEG_VAL, 0) )
                recorded_timestamp_values.append(mmw.read_object(device_ip, device_id, OBJ_TOUCH_PROBE_POS1_TIME_NEG_VAL, 0) )

            time.sleep(random.uniform(0.05, 0.1))

        if encoder_enabled:
            encoder_resolution = mmw.read_object(device_ip, device_id, mmw.get_encoder_config_object(position_encoder_index), 3)
            mmw.write_object(device_ip, device_id, 0x60FF, 0, 0) # Set target velocity to 0
            time.sleep(0.5)
            mmw.set_device_state(device_ip, device_id, mmw.READY_TO_SWITCH_ON)
            mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)

        else:
            encoder_resolution = 0

        # Analyze recorded data
        expected_precision_ns = get_expected_precision_ns(gpio_pin_subindex, device_name)
        logger.info(f"Expected time precision for subindex {gpio_pin_subindex}: {expected_precision_ns} ns")

        position_tolerance = max(100, int(encoder_resolution * (expected_precision_ns / 1_000_000_000.0) * 2))
        logger.info(f"Calculated position tolerance: {position_tolerance} encoder counts")


        # Validate Position: Recorded position should be close to the actual position read at that time.
        assert (abs(np.array (recorded_pos_values) - np.array (actual_positions)) <= position_tolerance).all(), \
            f"Position mismatch for device {device_id}"


        timestamp_tolerance = expected_precision_ns * 0.1
        logger.info(f"Calculated timestamp tolerance: {timestamp_tolerance}")
        # Validate timestamp: Recorded timestamp should be close to the actual timestamp read at that time.
        assert (abs(np.array(recorded_timestamp_values) - np.array(trigger_time)) <= timestamp_tolerance).all(), \
            f"timestamp mismatch for device {device_id}"


        for i in range(len(recorded_timestamp_values) - 1):
            recorded_time_current = recorded_timestamp_values[i]
            recorded_time_next= recorded_timestamp_values[i+1]

            time_diff_device = abs(recorded_time_next - recorded_time_current)

            if time_diff_device < expected_precision_ns:
                logger.debug(f"Time difference {time_diff_device} ns is smaller than precision {expected_precision_ns} ns. Skipping modular check for {device_id}.")
                continue

            # Check if the time difference is a multiple of the expected precision
            mod_result = time_diff_device % expected_precision_ns
            assert mod_result < (expected_precision_ns * 0.5), \
                   f"Timestamp precision issue for device {device_id}, toggle {i}-{i+1}: " \
                   f"Recorded time diff={time_diff_device} ns. Expected multiple of {expected_precision_ns} ns. " \
                   f"Modulo result: {mod_result} ns. This indicates a granularity mismatch."
