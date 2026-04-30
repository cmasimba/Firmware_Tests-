"""
Encoder tests
"""

# pyright: reportMissingImports=false

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import logging
import pytest
from typing import Any, Dict
import time
import math
from scipy import stats
from itertools import groupby
import matplotlib.pyplot as plt
import numpy as np
from scipy.stats import pearsonr

try:
    import somanet_icmu_helpers as sih
    import somanet_toolbox as stb
    from somanet_profiler_helpers import VelocityProfileHandler
    from somanet_toolbox import MotionReferenceFrame
except ImportError:  # Legacy implementation is kept only as compatibility shim.
    sih = None
    stb = None
    VelocityProfileHandler = None
    MotionReferenceFrame = None

logger = logging.getLogger(__name__)


@pytest.fixture()
def on_failure(request, mmw, lookup):
    """Plot the collection data in case the test fails.
    """
    values = {}

    yield values

    if request.node.rep_call.failed and 'device' in values:
        if 'collection_topic' in values:
            mmw.stop_collection(values['collection_topic'])
            collection = mmw.retrieve_collection(values['collection_topic'])
            mmw.clear_collection(values['collection_topic'])
            values.pop("collection_topic")
            values["collection"] = collection

        if 'collection' in values:
            # Plot collection
            plot_collection_data(lookup, values['device'], values['collection'], values['encoder'],
                                 values['direction'], values['encoder_frame'])
            values.pop("collection")


def plot_collection_data(lookup, device, collection, encoder, direction, encoder_frame):
    """Process and plot collection data. Return processed values.
    """
    device_address = device['info'].device_address
    device_position = device['info'].position

    # Process collected data
    data606c = collection['606c:0']
    data6064 = collection['6064:0']
    master_data = [x & 0x3fff for x in collection['2704:0']]
    nonius_data = [x >> 14 & 0x3fff for x in collection['2704:0']]
    time_data = list((stb.remove_soc_timer_wraparound(np.array(collection['time']) / 1e3)))
    # TODO Convert position and velocity data to the encoder frame, and velocity data to RPM
    # if encoder_frame == MotionReferenceFrame.MOTOR_SHAFT_FRAME:
    #     position_multiplier = lookup[device_address]['gear_ratio_factor']
    #     velocity_multiplier = lookup[device_address]['tachometer_ratio_factor'] / lookup[device_address][
    #         'si_unit_factor']
    # else:
    #     position_multiplier = lookup[device_address]['gear_ratio_factor'] / lookup[device_address]['gearbox_ratio']
    #     velocity_multiplier = lookup[device_address]['tachometer_ratio_factor'] / lookup[device_address][
    #         'gearbox_ratio'] / lookup[device_address]['si_unit_factor']
    # data6064[:] = [x * position_multiplier for x in data6064]
    # data606c[:] = [x * velocity_multiplier for x in data606c]
    # Remove wrapping from position data
    position_data_continuous = stb.remove_data_overflows(data6064, lookup[device_address]['resolution'])
    # Remove wrapping from nonius and master data
    raw_data_resolution = 1 << 14
    master_data_continuous = stb.remove_data_overflows(master_data, raw_data_resolution)
    nonius_data_continuous = stb.remove_data_overflows(nonius_data, raw_data_resolution)
    # Master derivative
    dt = np.diff(np.array(time_data))
    dp = np.diff(np.array(master_data_continuous))
    master_derivative = np.divide(dp, dt)
    # Nonius derivative
    dt = np.diff(np.array(time_data))
    dp = np.diff(np.array(nonius_data_continuous))
    nonius_derivative = np.divide(dp, dt)

    # Plot data
    fig, axs = plt.subplots(4, sharex=True)
    # Plot 1 (continuous data)
    axs[0].plot(time_data, position_data_continuous, "y.", label="Position data(continuous)", alpha=0.5)
    axs[0].plot(time_data, master_data_continuous, "r.", label="Master data (continuous)", alpha=0.5)
    axs[0].plot(time_data, nonius_data_continuous, "b.", label="Nonius data (continuous)", alpha=0.5)
    axs[0].legend()
    axs[0].set(ylabel='[ticks]')
    # Plot 2 (raw data)
    axs[1].plot(time_data, master_data, "r.", label="Master data", alpha=0.5)
    axs[1].plot(time_data, nonius_data, "b.", label="Nonius data", alpha=0.5)
    axs[1].legend()
    axs[1].set(ylabel='[ticks]')
    # Plot 3 (derivatives)
    axs[2].plot(time_data[0:len(master_derivative)], master_derivative, "r-", label="d(Master data)/dt",
                alpha=0.5)
    axs[2].plot(time_data[0:len(nonius_derivative)], nonius_derivative, "b-", label="d(Nonius data)/dt",
                alpha=0.5)
    axs[2].legend()
    axs[2].set(ylabel='[d(ticks)/dt]')
    # Plot 4 (velocity)
    axs[3].plot(time_data, data606c, "g-", label="Velocity actual value")
    axs[3].legend()
    axs[3].set(ylabel='[RPM]')

    plt.xlabel("Time [ms]")
    fig.savefig(
        "Raw_data_encoder_{}_direction_{}_node_{}.png".format(encoder, direction, device_position),
        bbox_inches='tight', dpi=250)
    fig.clf()

    return position_data_continuous, master_data_continuous, nonius_data_continuous, nonius_data, master_data, time_data


def check_for_error(sc, od, timeout_duration=0.5):
    """Check if there is a drive error.
    """
    timeout = time.time() + timeout_duration
    while True:
        time.sleep(0.010)
        if sc.has_fault():
            error_description = od.error_report_description()
            if error_description == 'BisCrc  ':
                pytest.fail(
                    "Error {} was received, most likely the iC-MU has a wrong configuration. "
                    "This can only be fixed by power-cycling the encoder or the drive.".format(error_description))
            else:
                pytest.fail("Error {} was received.")
        elif time.time() > timeout:
            break


class TestIcmu:
    """Check basic functionality of the IC-MU encoder.
    """

    def test_icmu_magnet_distance(self, device_list, cleanup):
        """Read iC-MU magnet distance and make sure it's within the allowed range of values.
        """
        for device in device_list:
            od = device['object_dictionary']
            device_position = device['info'].position
            device_name = device['hardware_description']['device']['name']
            logger.info('running on {} at position {}'.format(device_name, device_position))
            icmu_encoders = stb.get_enabled_circulo_internal_encoders(od)
            if not icmu_encoders:
                logger.warning("Doesn't have an iC-MU configured. Skipping the test for {} at position {}."
                            .format(device_name, device_position))
                continue

            for encoder in icmu_encoders:
                ich = sih.IcmuHandler(od, encoder)
                magnet_distance = ich.get_magnet_distance()
                assert magnet_distance <= 196, "Encoder {}: Magnetic field not readable ({} > 196).".format(
                    encoder, magnet_distance)
                assert magnet_distance >= 19, "Encoder {}: Magnet is too close ({} < 19).".format(
                    encoder, magnet_distance)

    @pytest.mark.parametrize("direction", [1, -1])
    def test_icmu_raw_data(self, mmw, device_list, lookup, direction, cleanup, on_failure):
        """Read iC-MU raw data and perform multiple checks to ensure it is sane.
        """
        for device in device_list:
            od = device['object_dictionary']
            sc = device['state_control']
            device_address = device['info'].device_address
            device_position = device['info'].position
            device_name = device['hardware_description']['device']['name']
            logger.info('running on {} at position {}'.format(device_name, device_position))

            # Get the position controller encoder resolution
            position_encoder_index = od.position_controller_encoder_source()
            if not stb.is_encoder_enabled(od, position_encoder_index):
                pytest.fail("Position controller encoder is not enabled")
            position_encoder_config_object = stb.get_encoder_config_object(position_encoder_index)
            resolution = od.parameter(position_encoder_config_object, 3)
            lookup[device_address]['resolution'] = resolution

            gear_ratio_factor = stb.get_gear_ratio(od)
            lookup[device_address]['gear_ratio_factor'] = gear_ratio_factor

            si_unit_factor = stb.get_si_unit_scaling_factor(od)
            lookup[device_address]['si_unit_factor'] = si_unit_factor

            icmu_encoders = stb.get_enabled_circulo_internal_encoders(od)
            if not icmu_encoders:
                logger.warning(
                    "Doesn't have an iC-MU configured. Skipping the test for {} at position {}.".format(device_name,
                                                                                                        device_position
                                                                                                        ))
                continue

            for encoder in icmu_encoders:
                ich = sih.IcmuHandler(od, encoder)

                # Check the frame where the encoder is mounted
                if encoder == od.torque_controller_encoder_source():
                    encoder_frame = MotionReferenceFrame.MOTOR_SHAFT_FRAME
                elif encoder == od.position_controller_encoder_source():
                    if lookup[device_address]['gear_ratio_factor'] == 1:
                        encoder_frame = MotionReferenceFrame.MOTOR_SHAFT_FRAME
                    else:
                        encoder_frame = MotionReferenceFrame.DRIVE_SHAFT_FRAME
                else:
                    encoder_frame = None
                    logger.warning(
                        "Encoder {} is not configured for position or commutation. "
                        "Skipping the test for {} at position {}.".format(encoder, device_name, device_position))
                    continue

                # Change to BiSS raw mode
                ich.configure_biss_raw_mode()
                check_for_error(sc, od)

                # Configure the velocity profiler
                vph = VelocityProfileHandler(sc, od)
                target_velocity = 0
                acceleration = 0
                deceleration = 0
                target_tolerance = 0
                if encoder_frame == MotionReferenceFrame.DRIVE_SHAFT_FRAME:
                    # Find vph configuration values in motor shaft frame
                    gear_ratio_factor = lookup[device_address]['gear_ratio_factor']
                    target_velocity = int(20 * direction * gear_ratio_factor)
                    acceleration = int(50 * gear_ratio_factor)
                    deceleration = int(50 * gear_ratio_factor)
                    target_tolerance = abs(0.1 * target_velocity)
                elif encoder_frame == MotionReferenceFrame.MOTOR_SHAFT_FRAME:
                    target_velocity = 60 * direction
                    acceleration = 100
                    deceleration = 100
                    target_tolerance = abs(0.1 * target_velocity)

                vph.set_profiler_configuration(acceleration, deceleration, target_tolerance)
                vph.set_op_mode()

                # Go to target velocity
                vph.enable_profiler()
                vph.go_to_velocity(target_velocity)

                # Record collection for 1 seconds
                collection_topic = 'test_icmu_encoder_{}_{}'.format(encoder, device_address)
                mmw.start_collection(collection_topic, device_address,
                                     [(0x606c, 0), (0x2704, 0), (0x6064, 0)], int(1e3))

                # Save collection to plot the data in case the test fails
                on_failure['collection_topic'] = collection_topic
                on_failure['device'] = device
                on_failure['encoder'] = encoder
                on_failure['direction'] = direction
                on_failure['encoder_frame'] = encoder_frame

                time.sleep(1)

                # Stop collection
                mmw.stop_collection(collection_topic)
                collection = mmw.retrieve_collection(collection_topic)
                mmw.clear_collection(collection_topic)

                # Remove collection topic and add collection to plot the data in case the test fails
                on_failure.pop("collection_topic")
                on_failure["collection"] = collection

                # Stop profiler
                vph.go_to_velocity(0)
                sc.shutdown()

                # Go back to BiSS normal mode
                ich.configure_biss_normal_mode()
                check_for_error(sc, od)

                # Process and plot collection
                on_failure.pop("collection")
                position_data_continuous, master_data_continuous, nonius_data_continuous, nonius_data, master_data,\
                time_data = plot_collection_data(
                                                 lookup, device, collection, encoder, direction, encoder_frame)

                # Check that master and position are lineal and have similar slope
                slope_p, intercept_p, r_value_p, p_value_p, std_err_p = stats.linregress(time_data,
                                                                                         position_data_continuous)
                slope_m, intercept_m, r_value_m, p_value_m, std_err_m = stats.linregress(time_data,
                                                                                         master_data_continuous)
                slope_n, intercept_n, r_value_n, p_value_n, std_err_n = stats.linregress(time_data,
                                                                                         nonius_data_continuous)
                correlation, _ = pearsonr(position_data_continuous, master_data_continuous)
                assert math.isclose(r_value_p ** 2, 1,
                                    abs_tol=0.001), "Encoder {}: Position data is not lineal (R-squared is {}).".format(
                    encoder, r_value_p ** 2)
                assert math.isclose(r_value_m ** 2, 1,
                                    abs_tol=0.001), "Encoder {}: Master data is not lineal (R-squared is {}).".format(
                    encoder, r_value_m ** 2)
                assert math.isclose(r_value_n ** 2, 1,
                                    abs_tol=0.001), "Encoder {}: Nonius data is not lineal (R-squared is {}).".format(
                    encoder, r_value_n ** 2)
                assert math.isclose(correlation, 1,
                                    abs_tol=0.001), \
                    "Encoder {}: Position and master data are not correlated ({} vs {}).".format(
                        encoder, correlation, 1)

                # Check that there are no repeated values in the raw data
                num_times, value = max((len(list(values)), key) for key, values in groupby(nonius_data))
                assert num_times <= 3, "Encoder {}: Nonius value {} was received {} consecutive times.".format(
                    encoder, value, num_times)
                num_times, value = max((len(list(values)), key) for key, values in groupby(master_data))
                assert num_times <= 3, "Encoder {}: Master value {} was received {} consecutive times.".format(
                    encoder, value, num_times)

    def test_icmu_continuous_register_reading(self, device_list, cleanup):
        """Perform iC-MU register reading continuously and ensure the received response is always right.
        """
        for device in device_list:
            od = device['object_dictionary']
            device_position = device['info'].position
            device_name = device['hardware_description']['device']['name']
            logger.info('running on {} at position {}'.format(device_name, device_position))
            icmu_encoders = stb.get_enabled_circulo_internal_encoders(od)
            if not icmu_encoders:
                logger.warning(
                    "Doesn't have an iC-MU configured. Skipping the test for {} at position {}.".format(device_name,
                                                                                                        device_position
                                                                                                        ))
                continue

            circulo_7_fw_id = ["8502", "8504", "8506", "8508", "8512",
                               "8516", "8518", "8520", "8522", "8524",
                               "8602", "8604", "8606", "8608", "8612",
                               "8616", "8618", "8620", "8622", "8624"]
            if any(od.manufacturer_device_name().startswith(id) for id in circulo_7_fw_id):
                # Circulo 7
                expected_mpc = 5
            else:
                # Circulo 9
                expected_mpc = 6
            for encoder in icmu_encoders:
                ich = sih.IcmuHandler(od, encoder)
                for i in range(100):
                    mpc = ich.get_parameter(ich.ICMU_PARAMETER.MPC)
                    assert mpc == expected_mpc, "Encoder {}: The value of register MPC was {} instead of {}.".format(
                        encoder, mpc, expected_mpc)

    def test_icmu_continuous_calibration_mode_change(self, device_list, cleanup):
        """Change iC-MU calibration mode continuously and ensure no error is received.
        """
        for device in device_list:
            od = device['object_dictionary']
            sc = device['state_control']
            device_position = device['info'].position
            device_name = device['hardware_description']['device']['name']
            logger.info('running on {} at position {}'.format(device_name, device_position))
            icmu_encoders = stb.get_enabled_circulo_internal_encoders(od)
            if not icmu_encoders:
                logger.warning(
                    "Doesn't have an iC-MU configured. Skipping the test for {} at position {}.".format(device_name,
                                                                                                        device_position
                                                                                                        ))
                continue
            for encoder in icmu_encoders:
                ich = sih.IcmuHandler(od, encoder)
                for i in range(20):
                    ich.configure_biss_raw_mode()
                    ich.configure_biss_normal_mode()
                check_for_error(sc, od)
