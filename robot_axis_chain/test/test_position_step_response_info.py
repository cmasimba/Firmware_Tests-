"""
Controller position step response test
"""

__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2020, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

import time
import logging
from dataclasses import dataclass
from typing import Dict, List, Optional

import pytest
import numpy as np
import matplotlib
import matplotlib.pyplot as plt
import matplotlib.backends.backend_pdf

logger = logging.getLogger(__name__)

# ── Constants ────────────────────────────────────────────────────────────────
RISE_LOWER = 0.1          # 10% of step
RISE_UPPER = 0.9          # 90% of step
STEADY_STATE_BAND = 0.10  # ±10% to accept steady-state
SETTLE_STRICT = 0.02      # 2% settling threshold
SETTLE_MILD = 0.05        # 5% settling threshold


@dataclass
class StepResponseMetrics:
    """Aggregated metrics for a single step-response slice."""
    rise_time: float
    settling_time: float
    overshoot_pct: float
    peak_response: float
    peak_response_time: float

@pytest.fixture(scope='class')
def output_pdf_file():
    """Create a PDF file in which all plots are dumped."""
    pdf = matplotlib.backends.backend_pdf.PdfPages("CSP_step_response_profile_test.pdf")
    yield pdf
    pdf.close()


def _stop_and_retrieve_collection_data(mmw, topic: str) -> Dict:
    """Stop, retrieve and clear a collection topic."""
    mmw.stop_collection(topic)
    data = mmw.retrieve_collection(topic)
    mmw.clear_collection(topic)
    return data


def _first_crossing(signal: np.ndarray, threshold: float) -> Optional[int]:
    """Return the first index where *signal* >= *threshold*, or ``None``."""
    idx = np.argwhere(signal >= threshold)
    return int(idx[0, 0]) if idx.size else None


def _save_fig(pdf):
    """Save current figure to *pdf* and close it to free memory."""
    pdf.savefig(bbox_inches='tight', dpi=250)
    plt.close()


def _detect_step_edges(demand: np.ndarray, target: float, zero_pos: float):
    """Return *(rising, falling)* index arrays from demand proximity to target."""
    step_size = abs(target - zero_pos)
    tol = max(step_size * 0.1, 100)
    near = np.abs(demand - target) <= tol
    diff = np.diff(near.astype(int))
    return np.where(diff == 1)[0], np.where(diff == -1)[0]

def get_step_response_input_data(device_context: Dict, sustain_time, output_pdf_file):
    """Extract per-cycle slices of (time, actual, demand) from collected data.

    Returns (t, y, yr) as numpy object-arrays of per-cycle numpy arrays.
    """
    empty = np.array([], dtype=object)
    if 'collected_data' not in device_context:
        return empty, empty, empty

    collected = device_context.pop('collected_data')
    t_array = np.array(collected['time']) * 1e3       # s → ms
    actual = np.array(collected['6064:0'])

    demand_fc = collected.get('60fc:0', [])
    demand = (np.array(demand_fc)
              if demand_fc and any(v is not None for v in demand_fc)
              else np.array(collected.get('607a:0', [])))

    target = device_context['target_position']
    zero_pos = device_context.get('zero_position', 0)

    fig, ax = plt.subplots(figsize=(10, 5))
    ax.plot(t_array, actual, '--r', label='Actual Position')
    ax.plot(t_array, demand, ':b', label='Demand Position')
    ax.set(xlabel='Time [ms]', ylabel='Position [ticks]')
    ax.set_title(f"Complete Response  addr:{device_context['device_address']}  "
                 f"pos:{device_context['device_position']}  target:{target}  sustain:{sustain_time}")
    ax.legend(loc='upper right', frameon=False)
    _save_fig(output_pdf_file)

    y1, y2 = _detect_step_edges(demand, target, zero_pos)
    if y1.size == 0:
        pytest.fail("No positive position step was detected in collected demand data")

    slices: List[tuple] = []
    if y2.size == 0:
        # Single upward step (HTTP path without signal-generator down step)
        s = y1[0] + 1
        slices.append((t_array[s:], actual[s:], demand[s:]))
    else:
        if y1[0] > y2[0]:                              # trim partial half-cycles
            y1, y2 = np.delete(y1, -1), np.delete(y2, 0)
        n = min(y1.size, y2.size)
        if n == 0:
            pytest.fail("No complete position step cycle was detected in collected demand data")
        for k in range(n):
            lo, hi = y1[k] + 1, y2[k] + 1
            slices.append((t_array[lo:hi], actual[lo:hi], demand[lo:hi]))

    slices = [s for s in slices if len(s[0]) > 1]      # drop single-sample slices

    t  = np.array([s[0] for s in slices], dtype=object)
    y  = np.array([s[1] for s in slices], dtype=object)
    yr = np.array([s[2] for s in slices], dtype=object)
    return t, y, yr


# ── Per-slice metric computation ─────────────────────────────────────────────
def _compute_slice_metrics(p: np.ndarray, q: np.ndarray, ss: float) -> Optional[StepResponseMetrics]:
    """Return step-response metrics for one (actual, time) slice, or None if steady-state not reached."""
    step = ss - p[0]
    thresh_90 = p[0] + RISE_UPPER * step
    thresh_10 = p[0] + RISE_LOWER * step

    idx_90 = _first_crossing(p, thresh_90) or 0
    if not (ss * (1 - STEADY_STATE_BAND) <= np.mean(p[idx_90:]) <= ss * (1 + STEADY_STATE_BAND)):
        return None

    # Peak
    peak_idx = int(np.argmax(p))
    peak_val = float(np.max(p))
    peak_time = float(q[peak_idx] - q[0])

    # Overshoot
    overshoot = 100.0 * max(0.0, peak_val / ss - 1.0)

    # Rise time (10% → 90%)
    idx_10 = _first_crossing(p, thresh_10)
    rise = float(q[idx_90] - q[idx_10]) if (idx_10 is not None and _first_crossing(p, thresh_90) is not None) else 0.0

    # Settling time
    err = np.abs(p - ss)
    tol = SETTLE_STRICT * ss
    out = np.argwhere(err > tol)

    if out.size == 0:
        settle = 0.0
    else:
        last = int(out[-1, 0])
        if last + 1 >= len(q):
            mild = np.argwhere((err > tol) & (err < SETTLE_MILD * ss))
            if mild.size and int(mild[-1, 0]) == last:
                settle = float(q[last] - q[0])
                logger.debug('Response settled within 5%% of steady state')
            else:
                settle = float('nan')
                logger.debug('Response has NOT settled within 2%% or 5%%')
        else:
            settle = float(q[last + 1] - q[0])

    return StepResponseMetrics(rise, settle, overshoot, peak_val, peak_time)


def get_step_response_info(t, y, yr):
    """Compute averaged step-response metrics across all slices.

    Returns (rise_time, settling_time, overshoot_pct, peak_response, peak_response_time).
    """
    n = y.shape[0]
    if n == 0 or t.shape[0] != n or yr.shape[0] != n:
        raise RuntimeWarning("The data seems to be of unequal length or empty")

    ss = float(yr[0][0])
    metrics: List[StepResponseMetrics] = []
    for i in range(n):
        m = _compute_slice_metrics(np.asarray(y[i], dtype=float),
                                   np.asarray(t[i], dtype=float), ss)
        if m is None:
            raise RuntimeWarning("The system does not reach steady state")
        if np.isnan(m.settling_time):
            pytest.fail("The settling time can not be calculated")
        metrics.append(m)

    def _avg(attr):
        return float(np.mean([getattr(m, attr) for m in metrics]))

    rise_time        = _avg('rise_time')
    settling_time    = _avg('settling_time')
    overshoot_pct    = _avg('overshoot_pct')
    peak_response    = _avg('peak_response')
    peak_response_time = _avg('peak_response_time')

    logger.debug('Rise Time: %s | Settling Time: %s | Overshoot: %s%% | Peak: %s @ %s ms',
                 rise_time, settling_time, overshoot_pct, peak_response, peak_response_time)

    return rise_time, settling_time, overshoot_pct, peak_response, peak_response_time


# ── Plotting ─────────────────────────────────────────────────────────────────
def plot_collected_data_step_info(device_context, test_title, t, y, yr,
                                  output_pdf_file, sustain_time,
                                  rise_time, settling_time, overshoot_pct,
                                  peak_response, peak_response_time):
    """Generate per-slice and overlay plots, saved into the PDF."""
    addr = device_context['device_address']
    pos  = device_context['device_position']
    target = device_context['target_position']

    # Per-slice plots
    for d in range(t.shape[0]):
        fig, ax = plt.subplots(figsize=(10, 5))
        ax.plot(t[d], y[d], '--r', label='Actual position')
        ax.plot(t[d], yr[d], ':b', label='Demand position')
        ax.set(xlabel='Time [ms]', ylabel='Position [ticks]')
        ax.set_title(f'Actual vs Demand  addr:{addr}  pos:{pos}  target:{target}  sustain:{sustain_time}')
        ax.legend(loc='upper right', frameon=False)
        _save_fig(output_pdf_file)

    # Overlay plot with annotations
    fig, ax = plt.subplots(figsize=(10, 5))
    for e in range(y.shape[0]):
        ax.plot(t[e] - t[e][0], y[e], '-', label=f'Actual Position:{e}')
    ax.set(xlabel='Time [ms]', ylabel='Position [ticks]')
    ax.legend(loc='lower right', frameon=False)
    ax.set_title(test_title)
    ax.annotate(f'Overshoot {overshoot_pct:.2f}%',
                xy=(peak_response_time, peak_response),
                arrowprops=dict(facecolor='green', shrink=0.05))
    ax.annotate(f'Settling time {settling_time:.2f} ms',
                xy=(settling_time, target),
                arrowprops=dict(facecolor='yellow', shrink=0.05))
    ax.annotate(f'Rise time {rise_time:.2f} ms',
                xy=(rise_time, 0),
                arrowprops=dict(facecolor='blue', shrink=0.05))
    _save_fig(output_pdf_file)


# ── Test class ───────────────────────────────────────────────────────────────
class TestPositionStepResponseInfo:
    @pytest.mark.parametrize("sustain_time", [500])      # ms
    @pytest.mark.parametrize("revolutions", [0.1])       # motor revolutions
    def test_position_step_response_info(self, mmw, device, output_pdf_file,
                                         revolutions, sustain_time):
        """Execute a step position input in CSP mode and evaluate the step info.

        Moves the drive with a position step, records demand and actual position,
        then calculates overshoot, settling time and rise time.
        """
        device_ip       = device['ip']
        device_id       = device['id']
        device_address  = device['address']
        device_name     = device['name']
        device_position = device['position']
        logger.info("Running on %s at position %s", device_name, device_position)

        # Encoder resolution & gear ratio
        enc_idx = mmw.read_object(device_ip, device_id, 0x2012, 9)
        if not mmw.is_encoder_enabled(device_ip, device_id, enc_idx):
            pytest.fail("Position controller encoder is not enabled")

        enc_cfg    = mmw.get_encoder_config_object(enc_idx)
        resolution = mmw.read_object(device_ip, device_id, enc_cfg, 3)
        gear_ratio = mmw.get_gear_ratio(device_ip, device_id)

        # Disable FIR filter to evaluate raw response
        mmw.write_object(device_ip, device_id, 0x2027, 1, 0)

        # Zero the position reference
        mmw.set_current_position(device_ip, device_id, 0)
        zero_pos   = mmw.read_object(device_ip, device_id, 0x6064, 0)
        target_pos = zero_pos + round(resolution * revolutions / gear_ratio)

        ctx = {
            'device_ip': device_ip,       'device_id': device_id,
            'device_address': device_address, 'device_name': device_name,
            'device_position': device_position,
            'target_position': target_pos, 'zero_position': zero_pos,
        }

        title = (f'Test for position step response  addr:{device_address}  '
                 f'pos:{device_position}  Target:{target_pos}  Sustain:{sustain_time}')
        topic = f'test_step_response_{device_id}'

        try:
            mmw.set_mode_of_operation(device_ip, device_id, mmw.CYCLIC_SYNC_POSITION_MODE)
            mmw.set_device_state(device_ip, device_id, mmw.OPERATION_ENABLED)
            mmw.start_collection(topic, device_ip, device_id,
                                 [(0x6064, 0), (0x60fc, 0), (0x607a, 0)], int(1e3))
            time.sleep(0.1)

            # Step up → hold → step down
            mmw.write_object(device_ip, device_id, 0x607A, 0, target_pos)
            time.sleep(sustain_time / 1000.0)
            mmw.write_object(device_ip, device_id, 0x607A, 0, zero_pos)
            time.sleep(max(sustain_time / 2000.0, 0.2))

            ctx['collected_data'] = _stop_and_retrieve_collection_data(mmw, topic)
        finally:
            mmw.set_device_state(device_ip, device_id, mmw.SWITCH_ON_DISABLED)
            mmw.write_object(device_ip, device_id, 0x2027, 1, 1)

        t, y, yr = get_step_response_input_data(ctx, sustain_time, output_pdf_file)
        rise, settle, overshoot, peak, peak_t = get_step_response_info(t, y, yr)
        plot_collected_data_step_info(ctx, title, t, y, yr, output_pdf_file,
                                      sustain_time, rise, settle, overshoot, peak, peak_t)
