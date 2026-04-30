#!/usr/bin/env python3
"""
Visualize saved encoder test data to diagnose 0x2704 HTTP corruption.
Usage: python plot_encoder_data.py [data_directory]
If no directory given, uses the most recent one in encoder_test_data/.
"""
import csv, sys, os, json
import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path

def load_data(data_dir):
    raw_2704, pos_6064, vel_606c, timestamps = [], [], [], []
    with open(f"{data_dir}/raw_data.csv") as f:
        for row in csv.DictReader(f):
            raw_2704.append(int(row['raw_icmu_0x2704']))
            pos_6064.append(int(row['position_0x6064']))
            vel_606c.append(int(row['velocity_0x606C']))
            timestamps.append(float(row['host_timestamp']))

    with open(f"{data_dir}/test_info.json") as f:
        info = json.load(f)

    masters = [v & 0x3FFF for v in raw_2704]
    noniuses = [(v >> 14) & 0x3FFF for v in raw_2704]
    ts = np.array(timestamps)
    ts -= ts[0]  # relative time

    return {
        'raw_2704': raw_2704, 'pos_6064': pos_6064, 'vel_606c': vel_606c,
        'masters': masters, 'noniuses': noniuses, 'ts': ts, 'info': info,
    }


def unwrap(data, period=16384):
    """Unwrap with period (same as remove_data_overflows in the test)."""
    arr = np.array(data, dtype=float)
    half = period / 2
    for i in range(1, len(arr)):
        d = arr[i] - arr[i - 1]
        if d > half:
            arr[i:] -= period
        elif d < -half:
            arr[i:] += period
    return arr


def plot(data_dir):
    d = load_data(data_dir)
    info = d['info']
    mpc = info['mpc']
    direction = info['direction']
    rpm = info['velocity_rpm']
    title_suffix = (f"Device {info['device_id']}  enc{info['encoder_index']}  "
                    f"dir={direction:+d}  {rpm} RPM  MPC={mpc}")

    ts = d['ts']
    masters = np.array(d['masters'])
    noniuses = np.array(d['noniuses'])
    pos = np.array(d['pos_6064'], dtype=float)
    vel = np.array(d['vel_606c'])
    raw_res = 16384

    # --- Compute expected master from position ---
    # Position uses resolution=524288 per mech rev. Master uses 16384 per elec rev.
    # master_expected = (position / 524288 * mpc * 16384) mod 16384
    # But position is absolute with large offset. Use relative position.
    pos_rel = pos - pos[0]
    # counts per mechanical revolution on master = mpc * 16384
    master_from_pos = (pos_rel / info['resolution'] * mpc * raw_res) % raw_res

    # --- Unwrap master and nonius ---
    master_unwrapped = unwrap(d['masters'], raw_res)
    nonius_unwrapped = unwrap(d['noniuses'], raw_res)

    # --- Expected step ---
    dt = np.median(np.diff(ts))
    counts_per_sec = rpm / 60.0 * mpc * raw_res  # master counts per second
    expected_step = counts_per_sec * dt

    # --- Diffs ---
    master_diffs = np.diff(masters.astype(float))
    pos_diffs = np.diff(pos)

    # --- Detect corrupted samples ---
    # A sample is "corrupted" if the modular distance from predicted position is
    # larger than 2× expected step.
    predicted = np.zeros(len(masters))
    predicted[0] = masters[0]
    for i in range(1, len(masters)):
        predicted[i] = (predicted[i - 1] + direction * expected_step) % raw_res
    modular_error = np.abs((masters - predicted + raw_res / 2) % raw_res - raw_res / 2)
    corrupt_mask = modular_error > 3 * expected_step
    n_corrupt = np.sum(corrupt_mask)

    # ===================== PLOTTING =====================
    fig, axes = plt.subplots(4, 2, figsize=(18, 16))
    fig.suptitle(f"Encoder Raw Data Analysis\n{title_suffix}", fontsize=13, fontweight='bold')

    # --- 1a: Raw master values (14-bit, 0..16383) ---
    ax = axes[0, 0]
    ax.plot(ts, masters, 'b.-', markersize=3, linewidth=0.5, label='Raw master')
    ax.scatter(ts[corrupt_mask], masters[corrupt_mask], c='red', s=30, zorder=5,
               label=f'Likely corrupt ({n_corrupt}/{len(masters)})')
    ax.set_ylabel('Master count (14-bit)')
    ax.set_xlabel('Time (s)')
    ax.set_title('Raw Master Track (0x2704 bits[13:0])')
    ax.set_ylim(-500, raw_res + 500)
    ax.axhline(0, color='gray', linewidth=0.5)
    ax.axhline(raw_res, color='gray', linewidth=0.5)
    ax.legend(fontsize=8)

    # --- 1b: Raw nonius values ---
    ax = axes[0, 1]
    ax.plot(ts, noniuses, 'g.-', markersize=3, linewidth=0.5, label='Raw nonius')
    ax.set_ylabel('Nonius count (14-bit)')
    ax.set_xlabel('Time (s)')
    ax.set_title('Raw Nonius Track (0x2704 bits[27:14])')
    ax.set_ylim(-500, raw_res + 500)
    ax.legend(fontsize=8)

    # --- 2a: Unwrapped master with linear fit ---
    ax = axes[1, 0]
    r = np.corrcoef(ts, master_unwrapped)[0, 1]
    slope, intercept = np.polyfit(ts, master_unwrapped, 1)
    ax.plot(ts, master_unwrapped, 'b.-', markersize=3, linewidth=0.5, label='Unwrapped master')
    ax.plot(ts, slope * ts + intercept, 'r--', linewidth=1.5,
            label=f'Linear fit (R²={r**2:.4f})')
    ax.set_ylabel('Master (unwrapped)')
    ax.set_xlabel('Time (s)')
    ax.set_title(f'Master After Unwrap — R²={r**2:.4f}')
    ax.legend(fontsize=8)

    # --- 2b: Position (0x6064) — should be clean ---
    ax = axes[1, 1]
    rp = np.corrcoef(ts, pos)[0, 1]
    ax.plot(ts, pos, 'k.-', markersize=3, linewidth=0.5)
    ax.set_ylabel('Position (0x6064)')
    ax.set_xlabel('Time (s)')
    ax.set_title(f'Position from Firmware — R²={rp**2:.6f} (should be ~1.0)')

    # --- 3a: Master raw diff (sample-to-sample) ---
    ax = axes[2, 0]
    ax.bar(ts[1:], master_diffs, width=dt * 0.6, color='steelblue', alpha=0.7)
    ax.axhline(expected_step, color='green', linewidth=1.5, linestyle='--',
               label=f'Expected step ≈{expected_step:.0f}')
    ax.axhline(-expected_step, color='green', linewidth=1.5, linestyle='--')
    ax.axhline(raw_res / 2, color='red', linewidth=1, linestyle=':',
               label=f'Unwrap threshold ±{raw_res // 2}')
    ax.axhline(-raw_res / 2, color='red', linewidth=1, linestyle=':')
    ax.set_ylabel('Δ Master (raw)')
    ax.set_xlabel('Time (s)')
    ax.set_title('Consecutive Master Diffs — Should Cluster Near Expected Step')
    ax.legend(fontsize=8)

    # --- 3b: Position diff (should be clean & monotonic) ---
    ax = axes[2, 1]
    ax.bar(ts[1:], pos_diffs, width=dt * 0.6, color='gray', alpha=0.7)
    ax.set_ylabel('Δ Position (0x6064)')
    ax.set_xlabel('Time (s)')
    ax.set_title('Consecutive Position Diffs — Confirms Motor Runs Smoothly')

    # --- 4a: Modular error from predicted position ---
    ax = axes[3, 0]
    ax.plot(ts, modular_error, 'r.-', markersize=3, linewidth=0.5)
    ax.axhline(3 * expected_step, color='orange', linestyle='--',
               label=f'Corruption threshold (3× step = {3 * expected_step:.0f})')
    ax.set_ylabel('|Modular error| (counts)')
    ax.set_xlabel('Time (s)')
    ax.set_title(f'Distance from Predicted Master Position — {n_corrupt} Corrupted Samples')
    ax.legend(fontsize=8)

    # --- 4b: Histogram of raw diffs ---
    ax = axes[3, 1]
    ax.hist(master_diffs, bins=60, color='steelblue', edgecolor='black', alpha=0.7)
    ax.axvline(expected_step, color='green', linewidth=2, linestyle='--',
               label=f'Expected ≈{expected_step:.0f}')
    ax.axvline(-expected_step, color='green', linewidth=2, linestyle='--')
    ax.axvline(raw_res / 2, color='red', linewidth=1.5, linestyle=':',
               label=f'±{raw_res // 2} (wrap threshold)')
    ax.axvline(-raw_res / 2, color='red', linewidth=1.5, linestyle=':')
    ax.set_xlabel('Δ Master (raw)')
    ax.set_ylabel('Count')
    ax.set_title('Histogram of Master Diffs — If Clean, One Peak Near Expected')
    ax.legend(fontsize=8)

    plt.tight_layout()
    out_path = os.path.join(data_dir, "analysis_plot.png")
    fig.savefig(out_path, dpi=150)
    print(f"Saved plot to: {out_path}")
    plt.show()


if __name__ == "__main__":
    base = Path(__file__).parent / "encoder_test_data"
    if len(sys.argv) > 1:
        data_dir = sys.argv[1]
    else:
        # Use most recent directory
        dirs = sorted(base.iterdir())
        data_dir = str(dirs[-1]) if dirs else None
        if not data_dir:
            print("No data directories found in encoder_test_data/")
            sys.exit(1)
    print(f"Analyzing: {data_dir}")
    plot(data_dir)
