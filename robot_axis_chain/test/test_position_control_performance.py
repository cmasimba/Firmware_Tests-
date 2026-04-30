__author__    = "Synapticon GmbH"
__copyright__ = "Copyright 2019, Synapticon GmbH"
__license__   = "Closed"
__email__     = "support@synapticon.com"

import logging
import pytest
import numpy as np
import time

"""
Position Control Performance Tests

This module contains tests for evaluating the position control loop performance
on Synapticon drives. The tests interact with the device using various SDO (Service Data Object)
indexes and subindexes to read and write configuration and state information.

The main test executes multiple step responses with random position targets,
collects the actual and target position data, and computes key performance metrics:
- Overshoot: The percentage by which the system's response exceeds the target value.
- Rise Time: The time taken for the response to rise from 10% to 90% of the target value.
- Settling Time: The time taken for the system's response to remain within a specified tolerance band.

The test will:
1. Execute several step responses with random position targets.
2. Collect and analyze the step response data.
3. Calculate overshoot, rise time, and settling time.
4. Compare the calculated values to predefined target values and tolerances.
5. Log the results and assert that the performance metrics are within acceptable limits.

Object Dictionary Access Table

| Index    | Sub | Access       | Purpose                                                      |
|----------|-----|--------------|--------------------------------------------------------------|
| 0x6064   | 0   | read_object  | Actual Position                                              |
| 0x60fc   | 0   | read_object  | Target Position                                              |
| 0x60A8   | 0   | read_object  | Position SI unit (configured drive position unit)            |
| 0x607D   | 1/2 | read_object  | Software position limits (min/max in configured position unit)|
| 0x2012   | 9   | read_object  | Position controller encoder index                            |
| <dyn>    | 3   | read_object  | Encoder resolution (object from config)                      |
| 0x607A   | 0   | write_object | Target Position Command                                      |

Note:
- <dyn> refers to the encoder config object returned by mmw.get_encoder_config_object(position_encoder_index)
- Descriptions are based on common CANopen/DS402 object dictionary usage.
"""

logger = logging.getLogger(__name__)
class TestStepPosition:
    """Execute to see changes in position control loop performance"""

    @staticmethod
    def _to_signed_32(value):
        """Convert API-returned integer value to signed 32-bit if needed."""
        if value is None:
            return None
        value = int(value)
        if value >= (1 << 31):
            value -= (1 << 32)
        return value

    def calculate_settling_time(self, time_value, actual_value, target_value, tolerance=0.02):
        """Calculate the settling time for a step response."""

        # Find the final value of the system (final value is typically the last value after the system has settled)
        final_value = target_value[-1]

        # Calculate the tolerance band
        lower_bound = final_value * (1 - tolerance)
        upper_bound = final_value * (1 + tolerance)

        # Find the point where the system enters the tolerance band and stays within it
        for i in range(len(actual_value)):
            if actual_value[i] >= lower_bound and actual_value[i] <= upper_bound:
                # Once the system enters the tolerance band, check if it stays within the band
                if all(lower_bound <= actual_value[j] <= upper_bound for j in range(i, len(actual_value))):
                    # Settling time is the time at which the system first stays within the tolerance range
                    return time_value[i]

        # If the system never stays within the tolerance band, return 0
        return 0

    def calculate_rise_time(self, time_value, actual_value, target_value):
        """Calculate the rise time of the step response, defined as the time it takes
        for the actual value to go from 10% to 90% of the final value.

        Note: time_value must be normalised so that t=0 is the step trigger moment.
        If the first sample is already above 90% of the target the rise happened
        faster than the HTTP sampling rate; in that case post_time[0] is returned
        as an upper bound and logged as a warning.
        """

        final_value = target_value[-1]  # Final target value (assumed to be constant)

        if final_value == 0:
            return 0  # Degenerate case: zero target

        # Find the 10% and 90% values of the final target
        rise_10 = final_value * 0.10
        rise_90 = final_value * 0.90

        # Find the index where the actual_value crosses 10% and 90% of the final value
        start_time = next((time_value[i] for i in range(len(actual_value)) if actual_value[i] >= rise_10), None)
        end_time   = next((time_value[i] for i in range(len(actual_value)) if actual_value[i] >= rise_90), None)

        # If start_time or end_time is None, the signal never crossed the desired threshold
        if start_time is None or end_time is None:
            logger.warning(
                "calculate_rise_time: signal never crossed rise thresholds "
                "(rise_10=%.0f, rise_90=%.0f, actual_max=%.0f). Returning 0.",
                rise_10, rise_90, max(actual_value),
            )
            return 0

        # If the motor had already passed 90% by the first sample the true rise time
        # is shorter than our HTTP sampling interval — return first sample time as upper bound.
        if end_time == time_value[0]:
            logger.warning(
                "calculate_rise_time: motor reached 90%% target before first post-step sample "
                "(t=%.1f ms). Rise time < %.1f ms (HTTP sample resolution). "
                "Returning first sample time as upper bound.",
                time_value[0], time_value[0],
            )
            return time_value[0]  # upper bound

        # Calculate the rise time (difference between the times at 90% and 10%)
        rise_time = end_time - start_time

        return rise_time

    def check_target_reached(self, actual_value, target_value, tolerance_percentage=0.1, num_points=10):
        """
        Check if the actual value has reached the target value within a specified tolerance over the last N points.
        """
        # Calculate the tolerance based on the final target value
        tolerance = tolerance_percentage * abs(target_value[-1])

        # Calculate the absolute error between the actual and target values for the last N points
        error = np.abs(actual_value[-num_points:] - target_value[-num_points:])

        # Check if the mean error is greater than the tolerance
        if np.mean(error) >= tolerance:
            return True

        return False

    def validate_step_response_data(self, actual_value, target_value):
        """Assist function to check if the step response data is valid"""

        # Checking if target data has more than 2 unique values
        if len(np.unique(target_value)) > 2:
            raise ValueError("Target data has more than 2 values. It is not a step.")

        # Checking if the target is reached (using a 10% tolerance over the last 10 points)
        if self.check_target_reached(actual_value, target_value):
            raise ValueError("Target is not reached.")

        # If both conditions are passed, return True (indicating the data is valid)
        return True

    def get_stepinfo(self, time_value, actual_value, target_value, step_time_ms=0.0):
        """Computes step response characteristics (settling time, rise time, and overshoot).

        Only post-step data (timestamps > step_time_ms) is used so that pre-step
        baseline samples do not corrupt threshold calculations.  Time values are
        normalised so that t=0 corresponds to the moment the step was triggered.

        Parameters
        ----------
        time_value : array-like
            Sample timestamps in milliseconds (absolute, from start of collection).
        actual_value : array-like
            Actual position readings (0x6064).
        target_value : array-like
            Demand position readings (0x60fc).
        step_time_ms : float
            Timestamp (ms) when the step was triggered (returned by
            collect_step_response_data).  Defaults to 0 (all data treated as
            post-step).
        """

        time_arr   = np.asarray(time_value,   dtype=float)
        actual_arr = np.asarray(actual_value, dtype=float)
        target_arr = np.asarray(target_value, dtype=float)

        # --- Select only post-step samples and normalise time to t=0 at step ---
        post_mask = time_arr > step_time_ms
        if not np.any(post_mask):
            logger.warning("get_stepinfo: no post-step samples found, returning zeros.")
            return 0, 0, 0

        post_time   = time_arr[post_mask] - step_time_ms   # t=0 at step trigger
        post_actual = np.abs(actual_arr[post_mask])
        post_target = np.abs(target_arr[post_mask])

        logger.debug(
            "get_stepinfo: %d post-step samples, time window %.1f – %.1f ms, "
            "actual[0]=%.0f actual[-1]=%.0f target[-1]=%.0f",
            len(post_time), post_time[0], post_time[-1],
            post_actual[0], post_actual[-1], post_target[-1],
        )

        # Validate if the given data corresponds to a valid step response
        if self.validate_step_response_data(post_actual, post_target):

            # Calculate overshoot: percentage by which the system exceeds the target
            peak_value        = post_actual.max()
            target_value_final = post_target[-1]

            # Overshoot is the difference between the peak value and the target value,
            # expressed as a percentage of the target
            overshoot = abs((peak_value - target_value_final) / target_value_final) * 100

            # Calculate rise time: time taken for response to rise from 10 % to 90 % of
            # the final value, measured from t=0 (step trigger)
            rise_time = self.calculate_rise_time(post_time, post_actual, post_target)

            # Calculate settling time: time (ms from step trigger) for response to stay
            # within 2 % of its final value
            settling_time = self.calculate_settling_time(post_time, post_actual, post_target)

            return settling_time, rise_time, overshoot

        # Data validation failed — not a valid step response
        return 0, 0, 0

    def collect_step_response_data(self, mmw, device_ip, device_id,
                                    pre_samples=10, post_samples=90, enable_callback=None):
        """
        Collect step response data capturing the full transient.

        Collects `pre_samples` before the step is triggered, then calls
        `enable_callback()` (which enables the drive) and collects `post_samples`
        after the step so the transient is visible in the data.

        Time is in milliseconds, relative to the first pre-step sample.

        Returns
        -------
        time_data : list[float]
            Timestamps in ms from start of collection.
        actual_position_data : list
            Actual position (0x6064) samples.
        target_position_data : list
            Demand position (0x60fc) samples.
        step_time_ms : float
            Timestamp (ms) at which the enable callback returned, i.e. t=0 for
            the step response. All post-step metrics should be computed relative
            to this value.
        """
        actual_position_data = []
        target_position_data = []
        time_data = []

        start_time = time.time()

        # --- Pre-step baseline samples (motor not yet enabled) ---
        for _ in range(pre_samples):
            actual_position_data.append(mmw.read_object(device_ip, device_id, 0x6064, 0))
            target_position_data.append(mmw.read_object(device_ip, device_id, 0x60fc, 0))
            time_data.append((time.time() - start_time) * 1000.0)

        # --- Trigger the step (enable the motor) and record the exact trigger time ---
        if enable_callback is not None:
            enable_callback()
        step_time_ms = (time.time() - start_time) * 1000.0

        # --- Post-step samples (motor is now moving toward target) ---
        for _ in range(post_samples):
            actual_position_data.append(mmw.read_object(device_ip, device_id, 0x6064, 0))
            target_position_data.append(mmw.read_object(device_ip, device_id, 0x60fc, 0))
            time_data.append((time.time() - start_time) * 1000.0)

        return time_data, actual_position_data, target_position_data, step_time_ms

    def get_step_amplitude_in_configured_position_unit(self, mmw, device_ip, device_id, resolution):
        """Return a safe random step amplitude in the drive configured position unit."""

        position_si_unit = mmw.read_object(device_ip, device_id, 0x60A8, 0)
        min_position_limit_raw = mmw.read_object(device_ip, device_id, 0x607D, 1)
        max_position_limit_raw = mmw.read_object(device_ip, device_id, 0x607D, 2)

        # Base fallback amplitude derived from encoder scaling in current configuration.
        gear_ratio = max(1, abs(int(mmw.get_gear_ratio(device_ip, device_id))))
        base_step_amplitude = max(1, int(round(int(resolution) / gear_ratio)))

        # Prefer software limits because they are expressed in the configured position unit.
        try:
            min_position_limit = self._to_signed_32(min_position_limit_raw)
            max_position_limit = self._to_signed_32(max_position_limit_raw)
            if max_position_limit > min_position_limit:
                span = max_position_limit - min_position_limit

                # Ignore obviously unbounded/default full-range limits.
                is_effectively_full_range = span >= (2**31)
                if not is_effectively_full_range:
                    step_amplitude = max(1, int(span * 0.10))
                    # Keep step amplitude realistic for dynamic tests.
                    step_amplitude = min(step_amplitude, 10 * base_step_amplitude)
                    return step_amplitude, position_si_unit, "software-position-limits"
        except (TypeError, ValueError):
            pass

        # Fallback for drives without configured software limits or missing 0x60A8 support.
        return base_step_amplitude, position_si_unit, "encoder-resolution-fallback"

    def test_step_response(self, mmw, device):
        """ This test repeats step responses several times and evaluates the mean values of:
        Overshoot, settling time, rise time
        """

        # Initialize data storage variables
        overshoot_results     = []      # Stores the overshoot percentage values for each test run
        settling_time_results = []      # Stores the settling time values (in ms) for each test run
        rise_time_results     = []      # Stores the rise time values (in ms) for each test run

        # Set test targets and tolerances (in milliseconds and percentage)
        target_rise_time     = 100       # Target rise time in milliseconds.
        target_settling_time = 250       # Target settling time in milliseconds.
        target_overshoot     = 40        # Target overshoot in percentage.

        device_name     = device['name']
        device_position = device['position']
        device_ip       = device['ip']
        device_id       = device['id']
        logger.info(f"Running Control Performance on {device_name} at position {device_position}...")

        # Get the position controller encoder resolution
        position_encoder_index = mmw.read_object(device_ip, device_id, 0x2012, 9)

        # Check if the encoder is enabled
        if not mmw.is_encoder_enabled(device_ip, device_id, position_encoder_index):
            pytest.fail("Position controller encoder is not enabled")

        position_encoder_object = mmw.get_encoder_config_object(position_encoder_index)

        # Get the encoder resolution
        resolution = mmw.read_object(device_ip, device_id, position_encoder_object, 3)

        step_amplitude, position_si_unit, amplitude_source = self.get_step_amplitude_in_configured_position_unit(
            mmw, device_ip, device_id, resolution
        )
        logger.info(
            "Configured position unit (0x60A8): %s, random-step source: %s, amplitude: ±%d",
            position_si_unit,
            amplitude_source,
            step_amplitude,
        )

        # Iterate over the step tests (5 iterations)
        for _ in range(0, 5):

            # Generate a random target step in the configured drive position unit.
            target_position = int(np.random.uniform(-step_amplitude, step_amplitude))

            # Avoid no-op steps.
            if target_position == 0:
                target_position = step_amplitude

            logger.info(f"Random target step in configured position unit: {target_position}")

            # Set the current position of the device to 0 (home position)
            mmw.set_current_position(device_ip, device_id, 0)

            # Set the target position in the configured drive position unit
            mmw.write_object(device_ip, device_id, 0x607A, 0, target_position)

            # Set the device's operating mode (CSP) before the step.
            mmw.set_mode_of_operation(device_ip, device_id, mmw.CYCLIC_SYNC_POSITION_MODE)

            # Define the enable callback — called mid-collection to trigger the step.
            def _enable(ip=device_ip, did=device_id):
                mmw.set_device_state(ip, did, mmw.OPERATION_ENABLED)

            # Collect pre-step baseline, trigger enable, then collect post-step transient.
            # pre_samples=2 minimises the delay between write_object and enable so
            # the first post-step sample arrives as early as possible.
            # step_time_ms is the exact moment the drive was enabled (t=0 for the step response).
            time_data, actual_value, target_value, step_time_ms = self.collect_step_response_data(
                mmw, device_ip, device_id,
                pre_samples=2, post_samples=98,
                enable_callback=_enable,
            )
            logger.info(
                "Step triggered at %.1f ms into collection window. Post-step window: %.1f ms.",
                step_time_ms, time_data[-1] - step_time_ms,
            )

            # Log first/last post-step actual and target values for diagnostics
            post_start = next((i for i, t in enumerate(time_data) if t > step_time_ms), None)
            if post_start is not None:
                logger.info(
                    "Post-step data: actual[0]=%.0f → actual[-1]=%.0f, target[-1]=%.0f, "
                    "first_sample_delay=%.1f ms",
                    actual_value[post_start], actual_value[-1], target_value[-1],
                    time_data[post_start] - step_time_ms,
                )

            # ShutDown the System
            mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)

            # Process the collected data to extract the settling time, rise time, and overshoot.
            # step_time_ms ensures metrics are computed only on post-step data, t=0 at step.
            settling_time, rise_time, overshoot = self.get_stepinfo(
                time_data, actual_value, target_value, step_time_ms=step_time_ms
            )

            # Append the calculated results (overshoot, settling time, and rise time) to their respective result lists
            if (settling_time !=0 or rise_time !=0  or overshoot !=0 ):
                overshoot_results.append(overshoot)
                settling_time_results.append(settling_time)
                rise_time_results.append(rise_time)

        logger.info("-----Test results-----")
        logger.info("Mean overshoot: %8.1f%%, Mean rise time: %8.1f ms, Mean settling time: %8.1f ms",
                    np.mean(overshoot_results), np.mean(rise_time_results), np.mean(settling_time_results))

        # Check if the mean overshoot is within the specified tolerance
        assert np.mean(overshoot_results) < target_overshoot, "Overshoot is out of tolerances"

        # Check if the mean rise time is within the specified tolerance
        assert np.mean(rise_time_results) < target_rise_time, "Rise time is out of tolerances"

        # Check if the mean settling time is within the specified tolerance
        assert np.mean(settling_time_results) < target_settling_time, "Settling time is out of tolerances"
