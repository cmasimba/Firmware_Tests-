# Bumpless Transfer Test — Detailed Manual Procedure

> **Document version**: 1.0 — 23 March 2026
> **Source code reference**: `test_dynamic_opmode.py → TestBumplessTransferRegression::test_bumpless_transfer`
> **Applicable hardware**: SOMANET Circulo 7 (CR7-48-24-ECNN), Circulo 7 Safe Motion (CR7-48-24-ECANSM), Integro, Actilink

---

## Table of Contents

1. [Overview](#1-overview)
2. [Prerequisites](#2-prerequisites)
3. [The 8 Dynamic Modes](#3-the-8-dynamic-modes)
4. [Complete Test Matrix (56 Pairs → 30 for Circulo)](#4-complete-test-matrix)
5. [Detailed Step-by-Step Procedure (Per Transition)](#5-detailed-step-by-step-procedure)
6. [Pass/Fail Criteria](#6-passfail-criteria)
7. [Mode-Specific Target Setup Details](#7-mode-specific-target-setup-details)
8. [Example Walkthrough: PV→CST](#8-example-walkthrough)
9. [Interpreting Results](#9-interpreting-results)
10. [Troubleshooting](#10-troubleshooting)

---

## 1. Overview

### What is Bumpless Transfer?

Bumpless transfer means the firmware switches from one operational mode to another **without causing a discontinuity (spike, dip, or drift) in the torque demand**. The motor should continue producing the same torque it was producing before the switch — the transition should be invisible to the mechanical load.

### What Does This Test Validate?

For every ordered pair of dynamic modes (e.g., PV→CST, PT→PP, CSP→CSV), the test:

1. Gets the motor running at steady state in the **source** mode
2. Records the steady-state torque level (the **Pre-Avg** baseline)
3. Switches to the **target** mode without stopping the drive
4. Records the post-switch torque level (the **Post-Avg**)
5. Checks that the torque didn't spike, saturate, or drift

### Why 56 Pairs?

There are **8 dynamic modes**. Each can switch to any of the other 7. That's $8 \times 7 = 56$ ordered pairs. On **Circulo** devices (no torque sensor), JT and IMP are skipped, leaving $6 \times 5 = 30$ pairs, with 26 skipped.

---

## 2. Prerequisites

### Hardware

| Item | Requirement |
|---|---|
| **SOMANET device** | Circulo 7, Circulo 7 Safe Motion, Integro, or Actilink |
| **Motor** | Connected, commissioned, and able to rotate freely |
| **Encoder** | Configured and calibrated (motor-shaft encoder must be enabled) |
| **Network** | EtherCAT connection to the device (IP reachable) |
| **Safety** | Motor free to rotate ≥ 50 revolutions in either direction |

### Software

| Item | Version |
|---|---|
| **Motion Master** | v5.1.0 or later |
| **Python** | 3.10+ |
| **pytest** | With `pytest-html` for report generation |
| **Test script** | `test_dynamic_opmode.py` in the CurlTest directory |

### Device Configuration (read automatically by the test)

The test reads these Object Dictionary (OD) entries during setup:

| OD Index | Subindex | Name | Purpose |
|---|---|---|---|
| `0x6081` | 0 | Profile Velocity | Cruise speed for position/velocity modes |
| `0x6083` | 0 | Profile Acceleration | Acceleration ramp rate |
| `0x6084` | 0 | Profile Deceleration | Deceleration ramp rate |
| `0x6072` | 0 | Max Torque | Upper torque limit (permil) |
| `0x608F` | 1,2 | Encoder Resolution | Ticks per revolution + gear ratio |
| `0x2150` | 1 | Torque Sensor Type | 0=None, 1=Analog, 2=VTS, 3=BiSS |
| `0x607E` | 0 | Polarity | Set to 0 (positive direction) |

---

## 3. The 8 Dynamic Modes

These are the CiA-402 operational modes that support **on-the-fly switching** while the drive is in Operation Enabled state:

| # | Mode | OD Value | CiA-402 Name | What it Controls | Torque is... |
|---|---|---|---|---|---|
| 1 | **PP** | 1 | Profile Position | Target position via internal profiler | *Derived* — output of position+velocity PID |
| 2 | **PV** | 3 | Profile Velocity | Target velocity via profiler | *Derived* — output of velocity PID |
| 3 | **PT** | 4 | Profile Torque | Target torque with torque slope ramp | *Commanded* — directly from OD `0x6071` |
| 4 | **CSP** | 8 | Cyclic Sync Position | Target position every cycle (external) | *Derived* — output of position+velocity PID |
| 5 | **CSV** | 9 | Cyclic Sync Velocity | Target velocity every cycle (external) | *Derived* — output of velocity PID |
| 6 | **CST** | 10 | Cyclic Sync Torque | Target torque every cycle (external) | *Commanded* — directly from OD `0x6071` |
| 7 | **JT** | -5 | Joint Torque | Target joint torque (OD `0x2051`) | *Commanded* — from joint torque controller |
| 8 | **IMP** | -6 | Impedance | Target velocity + joint torque offset | *Hybrid* — velocity PID + impedance |

> **Note**: JT and IMP require a torque sensor. Circulo devices (no torque sensor) skip all transitions involving JT or IMP (26 tests skipped).

---

## 4. Complete Test Matrix

### For Circulo devices (no torque sensor): 30 tests run, 26 skipped

The 6 applicable modes are: **PP, PV, PT, CSP, CSV, CST**

| Source ↓ / Target → | PP | PV | PT | CSP | CSV | CST |
|---|---|---|---|---|---|---|
| **PP** | — | PP→PV | PP→PT | PP→CSP | PP→CSV | PP→CST |
| **PV** | PV→PP | — | PV→PT | PV→CSP | PV→CSV | PV→CST |
| **PT** | PT→PP | PT→PV | — | PT→CSP | PT→CSV | PT→CST |
| **CSP** | CSP→PP | CSP→PV | CSP→PT | — | CSP→CSV | CSP→CST |
| **CSV** | CSV→PP | CSV→PV | CSV→PT | CSV→CSP | — | CSV→CST |
| **CST** | CST→PP | CST→PV | CST→PT | CST→CSP | CST→CSV | — |

**Total: 6 × 5 = 30 tests**

### For Integro/Actilink (with torque sensor): all 56 tests

Add rows/columns for JT and IMP → 8 × 7 = 56 transitions.

---

## 5. Detailed Step-by-Step Procedure

### What happens for EACH of the 30 (or 56) transitions:

---

### STEP 0: Device Initialization
**Duration**: ~1 second
**Purpose**: Create a clean starting state for the device

| Action | OD / API Call | Details |
|---|---|---|
| Connect to device | `mmw` API | Via EtherCAT at the device's IP address |
| Read device parameters | `_Dev.setup()` | Reads encoder resolution, gear ratio, profile velocity/acceleration/deceleration, max torque, SI velocity factor |
| Disable feed constant | `OD 0x2030:1 = 0xFFFFFFFF` | Prevents the feed-constant mechanism from interfering with position-based modes |
| Set polarity to positive | `OD 0x607E:0 = 0` | Ensures consistent rotation direction |

**What you'd see**: Nothing visible yet. The motor is idle.

---

### STEP 1: PV Pre-Cruise — Establish Steady-State Motion
**Duration**: ~20 seconds (settle) + 2 seconds (integrator wait)
**Purpose**: Get the motor spinning at a known, stable velocity with flat torque

This is the **universal starting point** for ALL 56 tests, regardless of source mode. The motor always starts in PV mode at low speed first.

| Sub-step | Action | Details |
|---|---|---|
| 1a | **Calculate cruise velocity** | `cruise_vel = profile_velocity × 0.30` (30% of configured profile velocity). Low speed = less encoder noise = flatter torque signal |
| 1b | **Clamp minimum velocity** | Ensure at least 10 RPM so the motor actually moves |
| 1c | **Write profile acceleration** | `OD 0x6083:0 = profile_acceleration` |
| 1d | **Write target velocity** | `OD 0x60FF:0 = cruise_vel` |
| 1e | **Set mode to PV** | `OD 0x6060:0 = 3` (Profile Velocity) |
| 1f | **Reload drive config** | `mmw.reload_drive_configuration()` |
| 1g | **Enable drive** | Transition CiA-402 state machine to Operation Enabled |
| 1h | **Wait for steady state** | Poll `OD 0x606C` (velocity actual) and `OD 0x6074` (torque demand) every 20 ms. Declare "settled" when 20 consecutive readings are within ±15 RPM velocity tolerance and ±30 permil torque tolerance. Timeout: 20 seconds. |
| 1i | **Extra integrator wait** | Sleep 2.0 seconds. The velocity PI controller's integrator needs extra time to wind up to the exact friction-compensation value. |
| 1j | **Verify torque stability** | Take 20 torque readings (median → `dc_a`), wait 500 ms, take 20 more (median → `dc_b`). If `|dc_b − dc_a| > 8 permil`, the integrator hasn't settled — wait 2 more seconds and re-sample. |

**What you'd see**: Motor starts spinning, accelerates smoothly, reaches a steady low speed. Torque settles to a constant friction-compensation level (typically 20–60 permil for an unloaded motor).

**Key outputs from this step**:
- `settled_tq` = median torque demand at steady state (permil) — this represents the **friction torque**
- `settled_vel` = cruise velocity in native units

---

### STEP 2: Switch to Source Mode (if source ≠ PV)
**Duration**: 1–3 seconds
**Purpose**: Transition from PV to the actual source mode while maintaining the same operating point

If the source mode IS PV, this step is skipped (we're already there).

For all other source modes, the test performs a **bumpless switch from PV → source mode**:

| Source Mode | What Gets Written Before the Switch | Post-Switch Action |
|---|---|---|
| **PP** | `OD 0x6081 = profile_velocity`, `OD 0x6083 = profile_accel`, `OD 0x6084 = profile_decel`, `OD 0x607A = actual_pos + ramp_distance` | `pp_start_next_position_now()` — triggers the PP profiler |
| **PV** | *(already in PV — no switch needed)* | — |
| **PT** | `OD 0x6071 = settled_tq × 2.0` (2× friction so motor keeps moving), `OD 0x6087 = torque_slope` | Wait 2s for velocity build-up |
| **CSP** | Start a **predictive ramp thread** that continuously writes `OD 0x607A` with computed position targets at cruise velocity | Thread runs in background |
| **CSV** | `OD 0x6083 = profile_accel`, `OD 0x60FF = cruise_vel` | — |
| **CST** | `OD 0x6071 = settled_tq × 2.0` (same as PT) | Wait 2s for velocity build-up |
| **JT** | `OD 0x2051 = settled_tq × 2.0` (joint torque) | Wait 2s for velocity build-up |
| **IMP** | `OD 0x6083 = profile_accel`, `OD 0x60FF = cruise_vel`, `OD 0x2051 = settled_tq` | — |

Then: `OD 0x6060 = source_mode_value` (bumpless switch, NO reload, NO re-enable)

**Why 2× friction for torque modes?** Setting target torque = friction torque produces zero net force and the motor decelerates to standstill. Using 2× friction means half compensates friction and the other half accelerates the motor, maintaining a meaningful non-zero velocity.

**Post-switch settle**: For torque modes, wait 2s then re-sample torque and velocity. For all other modes, call `wait_for_steady_state()` again (8s timeout).

**What you'd see**: Motor smoothly transitions to the source mode. If switching to a torque mode (PT/CST), the motor may accelerate slightly due to the 2× margin.

---

### STEP 3: Start Data Collection
**Duration**: Instantaneous
**Purpose**: Begin recording torque demand and velocity actual at high frequency

| Action | Details |
|---|---|
| Start PDO collection | Record `OD 0x6074:0` (torque demand) and `OD 0x606C:0` (velocity actual) at 1 kHz (1000 µs period) |
| Record start timestamp | `t0 = time.time()` — all subsequent times are relative to this |

**What you'd see**: Nothing visible. Data is being captured in the background.

---

### STEP 4: Pre-Switch Baseline Recording
**Duration**: 3.0 seconds (`BT_PRE_SWITCH_BASELINE_SEC`)
**Purpose**: Capture 200+ samples of steady-state torque to establish the baseline

| Action | Details |
|---|---|
| Sleep 3.0 seconds | Motor continues running in source mode at steady state |
| Data accumulates | ~300 samples at 100 Hz (collection rate) or ~3000 at 1 kHz |

**What you'd see**: Motor running steadily. No changes.

**Why 3 seconds?** Provides enough samples to:
- Compute a robust median-of-medians (Pre-Avg)
- Measure the peak-to-peak ripple amplitude
- Ensure the moving-average filter has clean edge data
- Confirm the torque DC level is genuinely flat

---

### STEP 5: Read Fresh Pre-Switch Values
**Duration**: ~0.2 seconds
**Purpose**: Get the exact torque and velocity RIGHT before the switch

| Action | Details |
|---|---|
| Read 10 samples of velocity (`OD 0x606C`) and torque (`OD 0x6074`) | Rapid sequential SDO reads |
| Compute `fresh_vel` = median of 10 velocity readings | Filters ±8 RPM sensor noise |
| Compute `fresh_tq` = median of 10 torque readings | Filters torque ripple |

**Why median of 10?** A single SDO read can land on a noise spike. The median of 10 readings gives the true operating point.

---

### STEP 6: Stop Source Motion (if CSP)
**Duration**: ~10 ms
**Purpose**: Prevent conflicting position writes during the mode switch

| Condition | Action |
|---|---|
| If source = CSP | Stop the CSP ramp thread (it continuously writes `OD 0x607A`). If left running, it would conflict with the new mode's demand generation. |
| All other modes | No action needed |

---

### STEP 7: Prepare Target Mode Demands
**Duration**: ~50 ms
**Purpose**: Write the target mode's demands BEFORE switching, so the firmware has matching commands ready

This is **critical for bumpless transfer**. The target mode must "continue where the source left off":

| Target Mode | What Gets Written | Why |
|---|---|---|
| **PP** | `OD 0x6081 = current_velocity` (not full profile velocity!), `OD 0x6083 = accel`, `OD 0x6084 = decel`, `OD 0x607A = actual_pos + 10s_of_travel` | Using full profile velocity would cause the PP profiler to see a huge position error, saturating the PID to ±3000 permil. Instead, use the current cruise velocity for a smooth ramp. |
| **PV** | `OD 0x6083 = accel`, `OD 0x60FF = settled_vel` | Continue at the same velocity |
| **PT** | `OD 0x6071 = fresh_tq` (the exact torque the source was producing), `OD 0x6087 = torque_slope` | Match the operating point exactly |
| **CSP** | Start a **predictive ramp thread** at current cruise velocity BEFORE the switch | The thread writes `OD 0x607A` with position targets matching the current trajectory |
| **CSV** | `OD 0x6083 = accel`, `OD 0x60FF = settled_vel` | Continue at the same velocity |
| **CST** | `OD 0x6071 = fresh_tq` | Match the operating point exactly |
| **JT** | `OD 0x2051 = fresh_tq` | Joint torque = current torque |
| **IMP** | `OD 0x6083 = accel`, `OD 0x60FF = settled_vel`, `OD 0x2051 = fresh_tq` | Match both velocity and torque |

**What you'd see**: Nothing visible yet. The motor is still in the source mode.

---

### STEP 8: Execute the Mode Switch
**Duration**: ~1 ms (firmware-side), ~10 ms (SDO round-trip)
**Purpose**: This is THE moment — switch from source mode to target mode

| Action | Details |
|---|---|
| Write `OD 0x6060:0 = target_mode_value` | Single SDO write. The firmware performs the internal mode switch. |
| Record switch timestamp | `sw_sec = time.time() - t0` — marks the exact switch moment in the collected data |
| **NO reload, NO re-enable** | The drive stays in Operation Enabled throughout. This is what "dynamic" (on-the-fly) switching means. |

**What you'd see**: If bumpless transfer works correctly, **nothing visible changes**. The motor continues at the same speed and torque. If there's a firmware bug, you might see/hear a brief jerk or vibration.

---

### STEP 9: Post-Switch Motion Trigger (if needed)
**Duration**: ~10 ms
**Purpose**: Some modes need an explicit "go" command after the switch

| Target Mode | Action |
|---|---|
| **PP** | `pp_start_next_position_now()` — tells the PP profiler to start ramping toward the target position |
| **CSP** | Predictive ramp thread is already running (started in Step 7) |
| All others | No action needed |

---

### STEP 10: Post-Switch Data Capture
**Duration**: 3.0 seconds (`BT_POST_SWITCH_CAPTURE_SEC`)
**Purpose**: Capture enough post-switch data to detect transients and measure the new steady state

| Action | Details |
|---|---|
| Sleep 3.0 seconds | Motor continues running in the target mode |
| Data accumulates | ~300 more samples at 100 Hz |

**Why 3 seconds?**
- Long enough for any transient to fully decay
- Enough samples for the median-of-medians Post-Avg calculation
- Allows the post-switch average torque level to stabilise

---

### STEP 11: Check Drive State
**Duration**: ~10 ms
**Purpose**: Verify the drive didn't fault during the switch

| Action | Details |
|---|---|
| Read `OD 0x6041` (statusword) | Check bits [5:0] match `0b00110111` (Operation Enabled) |
| Store `enabled = True/False` | Used in the assertion later |

---

### STEP 12: Stop Data Collection and Retrieve Data
**Duration**: ~100 ms
**Purpose**: Get all the recorded time-series data

| Action | Details |
|---|---|
| Stop collection | `mmw.stop_collection()` |
| Retrieve data | Returns dict: `{'time': [...], '6074:0': [...], '606c:0': [...]}` |
| Clear collection buffer | `mmw.clear_collection()` |

**Key arrays**:
- `t` = time array (seconds since collection start)
- `tq_raw` = raw torque demand (permil) — every sample
- `va` = velocity actual (native units) — every sample

---

### STEP 13: Find the Switch Index
**Duration**: Instantaneous (computation)
**Purpose**: Locate which sample in the data corresponds to the mode switch

| Action | Details |
|---|---|
| `si = first index where t >= sw_sec` | Binary search in the time array |

Everything before index `si` is **pre-switch data**. Everything from `si` onward is **post-switch data**.

---

### STEP 14: Smooth the Torque Signal
**Duration**: Instantaneous (computation)
**Purpose**: Remove encoder noise ripple to reveal the true torque level

| Action | Details |
|---|---|
| Apply 21-sample centered moving average | `tq_filt = moving_avg(tq_raw, window=21)` |
| Window ≈ 200 ms at 100 Hz | Collapses ±10 permil ripple to a flat line |
| Edge correction | First and last 10 samples use raw data (no zero-padding artifacts) |

**Result**: `tq_filt` is a smoothed torque signal where:
- Real spikes (100+ permil, multi-sample) are preserved
- Normal encoder-noise ripple (±5–10 permil) is removed

---

### STEP 15: Boundary Spike Check (Primary Check)
**Duration**: Instantaneous (computation)
**Purpose**: Detect a single-step torque discontinuity at the exact switch point

| What it checks | Details |
|---|---|
| Compute `jump = |tq_filt[si] − tq_filt[si−1]|` | The one-sample step right at the switch boundary |
| Compute pre-switch noise baseline | `max(|diff(tq_filt)|)` over the 30 samples before the switch |
| Effective threshold = `max(100, noise × 3.0)` | 100 permil fixed floor, OR 3× the normal noise, whichever is larger |
| **PASS**: `jump ≤ threshold` | The boundary step was within normal noise |
| **FAIL**: `jump > threshold` | Genuine spike — the firmware caused a discontinuity |

---

### STEP 16: Steady-State Shift Check (Secondary Check)
**Duration**: Instantaneous (computation)
**Purpose**: Detect if the average torque operating point drifted after the switch

This is the **Pre-Avg / Post-Avg** comparison:

| Sub-step | Details |
|---|---|
| **Pre-switch window** | 200 samples before the switch (index `si−200` to `si`) |
| **Split into 5 segments** | ~40 samples each |
| **Compute median of each segment** | 5 median values |
| **Pre-Avg = median of the 5 medians** | Robust against spikes, ripple, and noise |
| **Pre-ripple = peak-to-peak of the raw pre-window** | Measures the amplitude of normal torque ripple |
| **Post-switch window** | 200 samples after switch+5 (skip first 5 to exclude boundary transient) |
| **Same median-of-medians → Post-Avg** | |
| **avg_shift = |Post-Avg − Pre-Avg|** | How much the operating point moved |
| **allowed_shift = max(10.0, pre_ripple × 0.5)** | Floor of 10 permil, or half the ripple |
| **PASS**: `avg_shift ≤ allowed_shift` | Operating point preserved |
| **FAIL**: `avg_shift > allowed_shift` | Firmware settled at a different torque level |

---

### STEP 17: Saturation Check
**Duration**: Instantaneous (computation)
**Purpose**: Detect catastrophic torque values (integrator windup, clamping)

| What it checks | Details |
|---|---|
| Window: first 50 **raw** samples after the switch | Raw, not filtered — actual peaks matter |
| `max_abs_tq = max(|tq_raw[si:si+50]|)` | The peak absolute torque in the transition window |
| **PASS**: `max_abs_tq < 1000 permil` | Torque stayed within safe bounds |
| **FAIL**: `max_abs_tq ≥ 1000 permil` | Motor hit ±1000 permil — likely firmware fault |

---

### STEP 18: Generate the Plot
**Duration**: ~100 ms
**Purpose**: Create a two-panel diagnostic graph for post-mortem analysis

**Top panel**: Velocity Actual vs time
- Orange dashed line = velocity actual
- Green dashed vertical = switch time marker

**Bottom panel**: Torque Demand vs time
- Steel blue line = Torque Raw (every sample, with noise)
- Black bold line = Torque Smoothed (21-sample moving average)
- Blue horizontal line = **Pre-Avg** (pre-switch average torque level)
- Red dashed horizontal line = **Post-Avg** (post-switch average torque level)
- Green dashed vertical = switch time marker

**Title format**: `Bumpless PV→CST – DeviceName | pre_avg=45.2 post_avg=46.1 shift=0.9/10.0`

---

### STEP 19: Log Results
**Duration**: Instantaneous
**Purpose**: Record all numerical results for debugging

Example log line:
```
PV→CST: pre_avg=45.2, post_avg=46.1, avg_shift=0.9, pre_ripple=12.3, allowed=10.0, avg_ok=True, boundary_jump=3, max_abs_tq=52, enabled=True
```

---

### STEP 20: Assert Pass/Fail (4 checks in order)
**Duration**: Instantaneous
**Purpose**: Declare the test result

The test runs **4 assertions in sequence**. If any fails, the test stops immediately with an error message:

| # | Assertion | Failure Message |
|---|---|---|
| 1 | `assert enabled` | `"Drive fell out of Op Enabled during PV→CST for DeviceName."` |
| 2 | `assert saturation_ok` | `"Torque saturation during PV→CST for DeviceName. Max |torque|=3000 permil (threshold=1000)."` |
| 3 | `assert tok` (boundary) | `"Bumpless transfer BOUNDARY SPIKE during PV→CST for DeviceName. Single-step jump=450 permil (threshold=100). Pre-Avg=45.2 permil."` |
| 4 | `assert avg_ok` (shift) | `"Bumpless transfer STEADY-STATE SHIFT during PV→CST for DeviceName. Torque avg shifted 12.0 permil (allowed=10.0). pre_avg=45.2 → post_avg=57.2 permil. pre_ripple=8.0 permil. The firmware did not preserve the torque operating point across the mode switch."` |

---

### STEP 21: Cleanup (Always Runs)
**Duration**: ~0.5 seconds
**Purpose**: Return the drive to a safe state regardless of pass/fail

| Action | Details |
|---|---|
| Stop all motion threads | Kill any CSP ramp threads |
| Write `OD 0x6040 = 0x00` | Clear controlword |
| Wait 200 ms | — |
| Set state to `SWITCH_ON_DISABLED` | CiA-402 state machine back to idle |
| Wait 200 ms | — |
| Reset any fault | `mmw.reset_fault()` |
| Restore VTS config | If VTS was enabled for JT/IMP, restore original torque sensor settings |

**What you'd see**: Motor stops. Drive is idle. Ready for the next test.

---

## 6. Pass/Fail Criteria Summary

| Check | Threshold | What Triggers a Failure |
|---|---|---|
| **Drive Enabled** | Statusword = Op Enabled | Drive faulted or left Op Enabled during the switch |
| **Saturation** | `|torque| < 1000 permil` | Torque hit ±1000+ permil (integrator windup, clamping to ±3000) |
| **Boundary Spike** | `jump < max(100, 3×noise) permil` | Single-sample torque discontinuity at the switch point |
| **Steady-State Shift** | `shift < max(10, 0.5×ripple) permil` | Average torque level changed permanently after the switch |

### Constants

| Name | Value | Meaning |
|---|---|---|
| `TORQUE_BOUNDARY_JUMP_THRESHOLD_PERMIL` | 100 | Fixed floor for boundary spike check |
| `TORQUE_SATURATION_THRESHOLD_PERMIL` | 1000 | Absolute torque safety limit |
| `BT_DC_FLOOR_PERMIL` | 10.0 | Minimum allowed steady-state shift |
| `BT_DC_RIPPLE_SCALE` | 0.5 | Shift allowed = 50% of pre-switch ripple |
| `BT_SEGMENT_COUNT` | 5 | Segments for median-of-medians |
| `BT_PRE_SWITCH_BASELINE_SEC` | 3.0 | Pre-switch recording duration |
| `BT_POST_SWITCH_CAPTURE_SEC` | 3.0 | Post-switch recording duration |
| `BT_CRUISE_VELOCITY_FRACTION` | 0.30 | Cruise at 30% of profile velocity |
| `BT_TORQUE_SOURCE_MARGIN_FACTOR` | 2.0 | Torque modes use 2× friction torque |

---

## 7. Mode-Specific Target Setup Details

### When Target = PP (Profile Position)

**Problem**: PP uses an internal position profiler. If you set a target far ahead and use full profile velocity, the profiler sees a huge error on the first cycle and saturates the position PID to ±3000 permil.

**Solution**: Set `profile_velocity = current_cruise_velocity` (not the full configured value) and set target = `actual_pos + 10_seconds_of_travel`. This gives the PP profiler a smooth, achievable ramp.

After the switch, call `pp_start_next_position_now()` to trigger the profiler.

### When Target = CSP (Cyclic Synchronous Position)

**Problem**: CSP requires the external controller (test script) to continuously write target positions via SDO. If positions aren't updated, the motor jerks.

**Solution**: Start a **predictive ramp thread** BEFORE the switch. This thread:
1. Reads `actual_position` once
2. Computes target positions purely from `time × velocity` (no SDO reads in the loop)
3. Writes `OD 0x607A` every ~5 ms

This eliminates SDO read latency that would cause position-error spikes.

### When Target = PT or CST (Torque Modes)

**Solution**: Set `target_torque = fresh_tq` (the exact torque the source mode was producing). This enables strict bumpless verification — the firmware should maintain exactly this torque level.

### When Target = PV or CSV (Velocity Modes)

**Solution**: Set `target_velocity = settled_vel` (the velocity the motor was at). The velocity controller will maintain this speed, and its torque output should match what was needed for friction compensation.

---

## 8. Example Walkthrough: PV→CST

Here is a concrete example for one specific transition:

| Step | What Happens | Duration |
|---|---|---|
| **Init** | Connect to device, read resolution=16384, gear=1.0, profile_vel=100 RPM | ~1s |
| **PV cruise** | Set target_vel = 30 RPM (30% of 100), enable in PV mode | ~20s |
| **Settle** | Velocity stabilises at 30 RPM, torque settles at 45 permil (friction) | included above |
| **Integrator** | Wait 2s extra, verify torque drift < 8 permil | 2s |
| **Source = PV** | Already in PV — no mode switch needed | 0s |
| **Start collection** | Record torque + velocity at 1 kHz | instant |
| **Pre-baseline** | Sleep 3s — captures ~3000 samples of steady 45 ±5 permil torque | 3s |
| **Fresh read** | Median of 10 reads: fresh_tq=45.2, fresh_vel=30 RPM | 0.2s |
| **Prepare CST** | Write `OD 0x6071 = 45` (target torque = fresh torque) | instant |
| **SWITCH** | Write `OD 0x6060 = 10` (CST). Record sw_sec=3.2. | instant |
| **Post-capture** | Sleep 3s — captures ~3000 more samples | 3s |
| **Analysis** | Pre-Avg=45.2, Post-Avg=46.1, shift=0.9, ripple=12.3, allowed=10.0 | instant |
| **Result** | `avg_ok=True`, `tok=True`, `saturation_ok=True`, `enabled=True` → **PASS** | — |
| **Cleanup** | Stop motor, set SWITCH_ON_DISABLED, reset fault | 0.5s |

**Total time per transition**: ~30 seconds

**Total time for all 30 tests**: ~15 minutes (with overhead)

---

## 9. Interpreting Results

### Reading the Plot

```
┌─────────────────────────────────────────────────────────────┐
│  Velocity Actual                                            │
│  ──── Orange dashed: velocity in RPM                        │
│  │    Green dashed:  switch time                            │
│  │                                                          │
│  30 ─────────────────────┼─────────────────────────── RPM   │
│                          │                                  │
├─────────────────────────────────────────────────────────────┤
│  Torque Demand                                              │
│                                                             │
│  ── Blue solid:   Pre-Avg = 45.2 (pre-switch average)       │
│  -- Red dashed:   Post-Avg = 46.1 (post-switch average)     │
│  ── Black bold:   Torque Smoothed (21-sample moving avg)     │
│  ── Steel blue:   Torque Raw (every sample)                  │
│                          │                                  │
│  50 ┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄│┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄  permil   │
│  45 ═════════════════════╪═══════════════════════  ← good   │
│  40 ┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄│┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄           │
│                          │                                  │
│                     switch time                             │
└─────────────────────────────────────────────────────────────┘
```

**Good result**: Blue and red horizontal lines are close together (shift < 10 permil). Black line is flat across the switch.

**Bad result**: Blue and red lines are far apart. Black line shows a step at the switch point.

### Common Failure Patterns

| Pattern | Likely Cause |
|---|---|
| `avg_shift = 12.0, allowed = 10.0` | Firmware settled at wrong torque level. Operating point drift. |
| `max_abs_tq = 3000` (saturation) | Position PID saturated due to position-demand discontinuity. Check PP/CSP target setup. |
| `boundary_jump = 450 permil` | Single-sample spike at switch. Firmware bumpless-transfer bug. |
| `enabled = False` | Drive faulted during the switch. Check error register `OD 0x203F`. |

---

## 10. Troubleshooting

| Problem | Solution |
|---|---|
| All tests timeout at "waiting for steady state" | Check motor is free to rotate. Check encoder is configured. |
| All PP-target tests fail with saturation | The `profile_velocity` written before the switch is too high. Should be = current cruise velocity, not the full configured value. |
| All CSP tests fail | CSP ramp thread may not be running. Check that the predictive ramp starts before the switch. |
| Torque modes show huge avg_shift | `target_torque` was not set to `fresh_tq`. Check the OD write in Step 7. |
| JT/IMP tests are skipped | Device has no torque sensor (Circulo). Expected on Circulo hardware. |
| Random sporadic failures | Could be EtherCAT communication jitter. Re-run the single failing test. |

---

## Appendix: Running the Tests

### Full test suite (all 56 pairs, device at 172.20.1.44, position 1):
```bash
pytest test_dynamic_opmode.py::TestBumplessTransferRegression::test_bumpless_transfer \
    --address 172.20.1.44 --include 1 \
    --html=Test_Logs/Bumpless_Transfer_Report.html
```

### Single transition (e.g., PV→CST only):
```bash
pytest test_dynamic_opmode.py::TestBumplessTransferRegression::test_bumpless_transfer[PV→CST] \
    --address 172.20.1.44 --include 1 \
    --html=Test_Logs/BT_PV_to_CST.html
```

### Verbose output with live logging:
```bash
pytest test_dynamic_opmode.py::TestBumplessTransferRegression::test_bumpless_transfer \
    --address 172.20.1.44 --include 1 \
    --html=Test_Logs/Bumpless_Transfer_Report.html \
    --log-cli-level=INFO -v
```
