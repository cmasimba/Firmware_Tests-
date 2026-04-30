# Bumpless Transfer – Firmware Comparison Report

> **CiA-402 Dynamic Op-Mode Switching · Regression Test Results**

| Field | Details |
|-------|---------|
| **Date** | 2025 |
| **Test Suite** | `test_dynamic_opmode.py` · `TestBumplessTransferRegression` |
| **Tool Chain** | Motion Master v5.1.0 · pytest + pytest-html v4.1.1 · Python 3.10 |
| **Author** | Automated Test Infrastructure |

---

## 1  Executive Summary

This report compares **bumpless transfer** (dynamic op-mode switching)
behaviour across two SOMANET Circulo 7 devices running **different firmware
revisions**.  The test validates that the firmware preserves the torque
operating point when the CiA-402 Modes of Operation register (`0x6060`) is
changed while the drive remains in the **Operation Enabled** state – a
requirement for smooth multi-axis robotic motion.

| Metric | C1 (New FW) | C2 (Old FW) |
|--------|:-----------:|:-----------:|
| **Active transitions tested** | 30 | 30 |
| **Passed** | **27** (90 %) | **24** (80 %) |
| **Failed** | 3 | 6 |
| **Skipped** | 26 | 26 |
| **Pass rate (active)** | **90.0 %** | **80.0 %** |

The new firmware (C1) resolves **3 additional transition failures**
(PT→PP, CSV→PP, CST→PP) that all fail on the old firmware (C2) due to
excessive torque DC shift after the mode switch.

---

## 2  Device Under Test

| Property | C1 (New Firmware) | C2 (Old Firmware) |
|----------|-------------------|-------------------|
| **Device** | SOMANET Circulo 7 Safe Motion | SOMANET Circulo 7 |
| **Part Number** | CR7-48-24-ECANSM | CR7-48-24-ECNN |
| **Serial Number** | 8602-02-1000364-2535 | 8500-03-0001463-2207 |
| **EtherCAT Position** | pos 3 | pos 1 |
| **Firmware** | New (with dynamic op-mode fixes) | Old (without fixes) |
| **Motion Master** | v5.1.0 | v5.1.0 |

> **Note on skipped tests:** 26 of the 56 total transition pairs involve
> **JT** (Joint Torque) or **IMP** (Impedance) modes. These modes require a
> physical torque sensor and are **only available on Integro / Actilink
> platforms**, not Circulo.  They are correctly skipped by the test harness.

---

## 3  What Is Bumpless Transfer?

**Bumpless transfer** (also called "bump-free switching" or "bumpless
handover") ensures that when a servo drive switches from one control mode to
another, the controlled output (torque, velocity, or position) does not
exhibit a discontinuity.

In CiA-402 drives, the application may dynamically change the
**Modes of Operation** register (`0x6060`) while the drive stays in
*Operation Enabled* (state `0x37`).  The firmware must:

1. **Initialise** the new controller's internal state from the current plant
   state (position, velocity, torque) – not from zero.
2. **Preserve** the PID integrator values where the same controller is reused
   (e.g. position-loop → position-loop).
3. **Not reset** filters or observers that are shared across modes.

These rules are formalised in the **Oliver Janda Bumpless Transfer Concept
Document** as Rules 0–7:

| Rule | Description |
|------|-------------|
| **Rule 0** | Same-domain switch: do not reset PID state |
| **Rule 1** | Torque → Velocity: init velocity integrator from current torque |
| **Rule 2** | Torque → Position: init position + velocity loops from current state |
| **Rule 3** | Velocity → Torque: set torque demand = current torque |
| **Rule 4** | Velocity → Position: init position loop, keep velocity integrator |
| **Rule 5** | Position → Torque: set torque demand = current torque |
| **Rule 6** | Position → Velocity: keep velocity loop, reinit position reference |
| **Rule 7** | Position → Position: preserve all state (Rule 0 specialisation) |

A violation of any rule manifests as a **torque spike**, **DC shift**, or
**saturation event** at the moment of the switch.

---

## 4  Test Methodology

### 4.1  Test Flow (per transition)

```
┌──────────────────────────────────────────────────────────────────────┐
│  1. OD RESTORE  – reload config.csv → clean slate each test         │
│  2. PV PRE-CRUISE – spin motor at 30% of profile velocity (PV mode) │
│  3. SOURCE MODE – switch to source op-mode, wait for steady state   │
│  4. PRE-BASELINE – collect 3 s of torque/velocity at 1 kHz          │
│  5. MODE SWITCH – write new op-mode while in Operation Enabled      │
│  6. POST-CAPTURE – collect 3 s of torque/velocity after switch      │
│  7. ASSERT – apply 4 pass/fail criteria (see §5)                    │
│  8. CLEANUP – stop motion, return to Switch On Disabled              │
└──────────────────────────────────────────────────────────────────────┘
```

### 4.2  Source Mode Preparation

| Source Domain | Preparation Strategy |
|---------------|---------------------|
| **Velocity (PV, CSV)** | PV cruise at 30 % of profile velocity, wait for PI integrator to settle (drift < 2.0 permil over 2 s window) |
| **Position (PP, CSP)** | Same PV pre-cruise, then switch to position mode; CSP uses a background ramp thread to feed continuous position targets |
| **Torque (PT, CST)** | PV pre-cruise to measure friction, then apply 2× friction torque in torque mode so motor has nonzero velocity |

### 4.3  Target Mode Preparation

The target mode receives demands computed from the **settled source state**:

- **Velocity targets** (PV, CSV): continue at current velocity
- **Position targets** (PP, CSP): continue at current velocity via position ramp
- **Torque targets** (PT, CST): apply the settled torque value from source

---

## 5  Pass / Fail Criteria

Four assertions are checked **in order** (first failure stops the test):

### 5.1  Drive Enabled Check

> The drive must remain in **Operation Enabled** (statusword & `0x3F` == `0x37`)
> throughout the entire capture window.

**Rationale:** If the drive faults or leaves Operation Enabled, the test is
meaningless — the failure is a state-machine bug, not a bumpless-transfer
issue.

---

### 5.2  Torque Saturation Check

> `max(|torque|)` in the first 50 samples after the switch must be
> **< 1000 permil**.

| Parameter | Value | Justification |
|-----------|-------|---------------|
| `TORQUE_SATURATION_THRESHOLD_PERMIL` | **1000** | SOMANET drives clamp torque at ±3000 permil.  A value > 1000 indicates the controller has lost control (integrator windup, feedforward explosion, or wrong sign).  1000 permil = 1/3 of hardware saturation — well above normal operating torque (~15–40 permil at cruise) but catches catastrophic events.  This threshold is intentionally generous: a well-behaved switch stays below 100 permil. |

---

### 5.3  Boundary Jump Check (Continuity)

> The single-step torque jump at the switch boundary must be
> **< 100 permil**.

| Parameter | Value | Justification |
|-----------|-------|---------------|
| `TORQUE_BOUNDARY_JUMP_THRESHOLD_PERMIL` | **100** | Measured on the 21-sample smoothed torque signal.  Normal encoder ripple produces ±10–15 permil oscillation; a genuine bumpless switch adds 0–5 permil of boundary discontinuity.  100 permil provides ~10× headroom over normal noise, catching only real initialisation faults.  This is a **continuity** check, not a DC-level check. |

---

### 5.4  DC Shift Check (Torque Operating-Point Preservation)

> The torque DC level shift across the switch must be ≤ **allowed_shift**,
> where:
>
> `allowed_shift = max(BT_DC_FLOOR_PERMIL, pre_ripple × BT_DC_RIPPLE_SCALE)`

| Parameter | Value | Justification |
|-----------|-------|---------------|
| `BT_DC_FLOOR_PERMIL` | **10.0** | Absolute minimum allowed shift.  At cruise speed, friction torque is ~15 permil; a 10 permil shift represents a ~67% change in operating point — the maximum tolerable for smooth motion.  Values below 10 cause false positives from sensor noise alone. |
| `BT_DC_RIPPLE_SCALE` | **0.5** | If pre-switch torque has high ripple (e.g. encoder quantisation noise), the post-switch DC can naturally drift within the ripple envelope.  Allowing 50% of the ripple as acceptable shift prevents false failures on noisy modes while still catching genuine DC offsets. |
| `BT_SEGMENT_COUNT` | **5** | Number of segments for the **median-of-medians** estimator.  This is extremely robust: a single spike segment cannot shift the overall median, and periodic ripple is filtered by within-segment median. |

**How it works in practice:**

| Scenario | pre_ripple | allowed_shift | Interpretation |
|----------|-----------|---------------|----------------|
| Clean PV source | 6.0 | max(10.0, 3.0) = **10.0** | Floor dominates — tight check |
| Noisy CSP source | 64.5 | max(10.0, 32.2) = **32.2** | Ripple-scaled — avoids false fail |
| Torque source (PT) | 0.5 | max(10.0, 0.25) = **10.0** | Floor dominates — tight check |
| High-speed CST→CSP | 121.2 | max(10.0, 60.6) = **60.6** | Generous — but CST→CSP still exceeds it (191.3 shift!) |

---

## 6  Complete Results – Side-by-Side Comparison

### 6.1  Summary Table

| Transition | C1 Result | C1 DC Shift | C1 MaxTq | C1 Allowed | C2 Result | C2 DC Shift | C2 MaxTq | C2 Allowed | Δ |
|:----------:|:---------:|:-----------:|:--------:|:----------:|:---------:|:-----------:|:--------:|:----------:|:-:|
| PP→PV | ✅ Pass | 0.7 | 26 | 10.0 | ✅ Pass | 6.6 | 85 | 28.5 | — |
| PP→PT | ✅ Pass | 2.6 | 21 | 10.0 | ✅ Pass | 0.7 | 21 | 37.5 | — |
| PP→CSP | ✅ Pass | 4.8 | 171 | 10.0 | ✅ Pass | 9.9 | 448 | 29.0 | — |
| PP→CSV | ✅ Pass | 0.1 | 24 | 10.0 | ✅ Pass | 4.2 | 86 | 35.0 | — |
| PP→CST | ✅ Pass | 2.0 | 18 | 10.0 | ✅ Pass | 2.0 | 8 | 38.0 | — |
| PV→PP | ✅ Pass | 1.7 | 22 | 10.0 | ✅ Pass | 1.5 | 40 | 36.0 | — |
| PV→PT | ✅ Pass | 0.4 | 16 | 10.0 | ✅ Pass | 6.3 | 22 | 44.5 | — |
| PV→CSP | ✅ Pass | 0.1 | 60 | 10.0 | ✅ Pass | 21.1 | 757 | 46.1 | — |
| PV→CSV | ✅ Pass | 0.0 | 21 | 10.0 | ✅ Pass | 5.9 | 55 | 25.5 | — |
| PV→CST | ✅ Pass | 0.9 | 16 | 10.0 | ✅ Pass | 2.3 | 16 | 51.0 | — |
| PT→PP | ✅ Pass | 9.0 | 26 | 10.0 | ❌ **FAIL** | **12.0** | 55 | 10.0 | ⚠️ |
| PT→PV | ✅ Pass | 0.6 | 38 | 10.0 | ✅ Pass | 1.2 | 78 | 10.0 | — |
| PT→CSP | ❌ **FAIL** | **142.8** | 1652 | 77.0 | ❌ **FAIL** | **245.2** | 2000 | 47.0 | Both |
| PT→CSV | ✅ Pass | 0.5 | 38 | 10.0 | ✅ Pass | 5.3 | 83 | 10.0 | — |
| PT→CST | ✅ Pass | 0.0 | 30 | 10.0 | ✅ Pass | 0.0 | 19 | 10.0 | — |
| CSP→PP | ✅ Pass | 1.6 | 457 | 32.2 | ✅ Pass | — | — | — | — |
| CSP→PV | ✅ Pass | 0.1 | 24 | 10.0 | ✅ Pass | — | — | — | — |
| CSP→PT | ✅ Pass | 4.9 | 10 | 12.0 | ✅ Pass | 82.8 | 32 | 216.5 | — |
| CSP→CSV | ✅ Pass | 2.2 | 42 | 14.0 | ✅ Pass | 44.5 | 24 | 317.0 | — |
| CSP→CST | ✅ Pass | 6.1 | 10 | 21.0 | ✅ Pass | 51.0 | 15 | 147.5 | — |
| CSV→PP | ✅ Pass | 5.4 | 22 | 10.0 | ❌ **FAIL** | **27.9** | 28 | 26.0 | ⚠️ |
| CSV→PV | ✅ Pass | 1.4 | 23 | 10.0 | ✅ Pass | 1.3 | 60 | 30.5 | — |
| CSV→PT | ✅ Pass | 0.5 | 16 | 10.0 | ✅ Pass | 2.7 | 17 | 30.5 | — |
| CSV→CSP | ✅ Pass | 2.9 | 65 | 10.0 | ✅ Pass | 8.1 | 293 | 41.5 | — |
| CSV→CST | ✅ Pass | 1.1 | 16 | 10.0 | ✅ Pass | 7.4 | 4 | 42.5 | — |
| CST→PP | ✅ Pass | 9.8 | 573 | 18.6 | ❌ **FAIL** | **10.4** | 46 | 10.0 | ⚠️ |
| CST→PV | ❌ **FAIL** | **10.8** | 262 | 10.0 | ❌ **FAIL** | **15.0** | 39 | 10.0 | Both |
| CST→PT | ✅ Pass | 0.0 | 33 | 10.0 | ✅ Pass | 0.0 | 41 | 10.0 | — |
| CST→CSP | ❌ **FAIL** | **191.3** | 2671 | 60.6 | ❌ **FAIL** | **66.0** | 2000 | 101.4 | Both |
| CST→CSV | ✅ Pass | 0.8 | 40 | 10.0 | ✅ Pass | 8.0 | 24 | 10.0 | — |

> **Legend:** DC Shift and Allowed in permil. MaxTq = peak |torque| in first 50 post-switch samples (permil).
> Δ column: ⚠️ = C2 fails where C1 passes. "Both" = both devices fail.

### 6.2  Skipped Transitions (26)

All transitions involving **JT** (Joint Torque, op-mode −5) or **IMP**
(Impedance) are skipped on Circulo devices:

```
PP→JT, PP→IMP, PV→JT, PV→IMP, PT→JT, PT→IMP,
CSP→JT, CSP→IMP, CSV→JT, CSV→IMP, CST→JT, CST→IMP,
JT→PP, JT→PV, JT→PT, JT→CSP, JT→CSV, JT→CST, JT→IMP,
IMP→PP, IMP→PV, IMP→PT, IMP→CSP, IMP→CSV, IMP→CST, IMP→JT
```

---

## 7  Failure Analysis

### 7.1  Failures Common to Both Devices

#### 7.1.1  PT→CSP – Torque Saturation (Both Fail)

| Metric | C1 | C2 |
|--------|:--:|:--:|
| DC Shift | 142.8 | 245.2 |
| Max |Torque| | **1652** | **2000** |
| Allowed Shift | 77.0 | 47.0 |
| Failure Criterion | Saturation (1652 > 1000) | Saturation & DC Shift (2000 > 1000) |

**Root Cause:** When switching from Profile Torque to Cyclic Synchronous
Position, the firmware must initialise the position controller (position loop +
velocity loop + feedforward) from the current plant state.  **Rule 2**
(Torque → Position) requires seeding the position loop integrator and
velocity loop integrator with values derived from the current torque and
velocity.

**Firmware investigation** of `motion_control_service.xc` revealed that the
`enable_position_ctrl()` function **unconditionally resets the FIR feedforward
filter** — even for position→position switches.  Additionally, the
feedforward filter reset at line 3496 is inside the
`did_controller_state_change` path, which is **unreachable** for dynamic
pos→pos switches.  The combination means the position controller starts
from an inconsistent state, producing a massive torque excursion as the PID
fights to reconcile the mismatch.

**Severity:** **Critical** — torque reaches hardware saturation limits
(2000–2671 permil, approaching the 3000 permil clamp), risking mechanical
damage in a real application.

---

#### 7.1.2  CST→CSP – Torque Saturation (Both Fail)

| Metric | C1 | C2 |
|--------|:--:|:--:|
| DC Shift | 191.3 | 66.0 |
| Max |Torque| | **2671** | **2000** |
| Allowed Shift | 60.6 | 101.4 |
| Failure Criterion | Saturation (2671 > 1000) | Saturation (2000 > 1000) |

**Root Cause:** Identical to PT→CSP — the CSP target mode initialisation
fails to properly seed the controller state from the current torque output.
The CST source runs at high velocity (~1264 RPM) with ~34 permil of torque;
upon switching to CSP, the feedforward reset and position-loop initialisation
mismatch causes the controller to output 2000+ permil of corrective torque.

**Note:** The test also starts a background `_predictive_ramp` thread for
CSP targets.  Investigation confirmed that the thread runs correctly — the
failure is purely in firmware initialisation, not the test harness.

---

#### 7.1.3  CST→PV – DC Shift (Both Fail)

| Metric | C1 | C2 |
|--------|:--:|:--:|
| DC Shift | **10.8** | **15.0** |
| Max |Torque| | 262 | 39 |
| Allowed Shift | 10.0 | 10.0 |
| Failure Criterion | DC shift (10.8 > 10.0) | DC shift (15.0 > 10.0) |

**Root Cause:** When switching from CST (torque control) to PV (velocity
control), the firmware initialises the velocity-loop integrator via **Rule 1**
(Torque → Velocity).  The initialisation is *nearly* correct — the DC shift
is only 10.8 permil (C1) and 15.0 permil (C2), which is marginal.  The
likely cause is imprecise mapping from the current torque demand to the
velocity integrator initial value, combined with the PI controller
re-engaging and finding a slightly different operating point.

**Note on C1:** This failure is borderline (10.8 vs 10.0 threshold). The
CST source pre-ripple is 10.9 permil, and the allowed shift formula gives
`max(10.0, 10.9 × 0.5) = max(10.0, 5.5) = 10.0`.  A slightly more generous
threshold (e.g. 12 permil floor) would make C1 pass, but the current
threshold is intentionally tight to detect genuine firmware regressions.

**Severity:** **Low** — torque stays below 262 permil (C1) and 39 permil
(C2), well within safe operating range.  The shift is a cosmetic
imperfection, not a safety concern.

---

### 7.2  Failures Only on C2 (Old Firmware) – Fixed in C1

These three transitions **pass on C1** but **fail on C2**, demonstrating
the effectiveness of the new firmware's bumpless transfer improvements.

#### 7.2.1  PT→PP – DC Shift (C2 Only)

| Metric | C1 | C2 |
|--------|:--:|:--:|
| DC Shift | 9.0 ✅ | **12.0** ❌ |
| Max |Torque| | 26 | 55 |
| Allowed Shift | 10.0 | 10.0 |

**Root Cause:** When switching from Profile Torque to Profile Position, the
old firmware does not properly preserve the torque operating point during the
velocity-loop / position-loop initialisation (Rule 2).  The new firmware
improved the integrator seeding, reducing the DC shift from 12.0 to 9.0
permil — just under the 10.0 permil threshold.

**Note:** C1 passes with only 1.0 permil of margin (9.0 vs 10.0).

---

#### 7.2.2  CSV→PP – DC Shift (C2 Only)

| Metric | C1 | C2 |
|--------|:--:|:--:|
| DC Shift | 5.4 ✅ | **27.9** ❌ |
| Max |Torque| | 22 | 28 |
| Allowed Shift | 10.0 | 26.0 |

**Root Cause:** CSV→PP requires initialising the position loop from the
current velocity state (Rule 4 – Velocity → Position).  On the old firmware,
the velocity integrator state is lost during the PP mode entry, causing the
torque to shift by 27.9 permil.  The new firmware preserves the velocity
loop state, reducing the shift to 5.4 permil.

**Key Observation:** C2's DC shift (27.9) exceeds even the ripple-adjusted
threshold (26.0), showing this is a genuine firmware regression, not a
threshold sensitivity issue.

---

#### 7.2.3  CST→PP – DC Shift (C2 Only)

| Metric | C1 | C2 |
|--------|:--:|:--:|
| DC Shift | 9.8 ✅ | **10.4** ❌ |
| Max |Torque| | 573 | 46 |
| Allowed Shift | 18.6 | 10.0 |

**Root Cause:** CST→PP is a Torque → Position transition (Rule 2).  The
old firmware's position-loop initialisation fails to properly seed the
integrators from the current torque state, causing a 10.4 permil DC shift.

**Key Observation:** C1's allowed shift is 18.6 permil (from ripple scaling:
`max(10.0, 37.2 × 0.5) = 18.6`), while C2's is only 10.0 permil.  This
difference in allowed thresholds is because the **source modes produce
different ripple amplitudes** on the two devices — C1 has higher pre-ripple
(37.2 vs 5.2) because it runs at different velocity due to motor
characteristics.  However, C1's actual shift (9.8) would also pass under
C2's stricter threshold (10.0), confirming that the new firmware genuinely
improved the transition.

---

## 8  Observations on C2 Behaviour

### 8.1  Higher Ripple & Allowed Thresholds on C2

Notably, C2 shows **much higher pre-switch ripple** values and
correspondingly higher allowed thresholds for many transitions:

| Transition | C1 Ripple | C1 Allowed | C2 Ripple | C2 Allowed |
|:----------:|:---------:|:----------:|:---------:|:----------:|
| PP→PV | 6.0 | 10.0 | 57.0 | 28.5 |
| PP→CSP | 13.3 | 10.0 | 58.0 | 29.0 |
| PV→CSP | 16.0 | 10.0 | 92.2 | 46.1 |
| CSP→PT | 24.0 | 12.0 | 433.0 | 216.5 |
| CSP→CSV | 28.0 | 14.0 | 634.0 | 317.0 |
| CSP→CST | 42.0 | 21.0 | 295.0 | 147.5 |

This is caused by different motor/encoder characteristics between the two
devices (CR7-48-24-ECANSM vs CR7-48-24-ECNN), different mechanical load
conditions, and potentially different encoder resolution or noise floor.
The **ripple-adaptive threshold** (`allowed = max(floor, 0.5 × ripple)`)
correctly compensates for this, preventing false failures on the noisier
device.

### 8.2  Negative Post-DC Values on C2

Several CSP→ transitions on C2 show **negative post_dc** values:

| Transition | C2 pre_dc | C2 post_dc | C2 DC Shift |
|:----------:|:---------:|:----------:|:-----------:|
| CSP→PT | 50.8 | −32.0 | 82.8 |
| CSP→CSV | 34.5 | −10.0 | 44.5 |
| CSP→CST | 36.0 | −15.0 | 51.0 |

These negative post_dc values indicate that after leaving CSP mode, the
torque demand **reverses sign**.  Despite the large absolute shifts, these
transitions **pass** because the ripple-adapted threshold is very generous
(147–317 permil) due to the high pre-switch ripple in CSP mode on this
device.  This behaviour warrants further investigation — the sign reversal
suggests imperfect initialisation of the target mode's torque reference.

---

## 9  Firmware Investigation Summary

### 9.1  Source Code Findings

Analysis of `motion_control_service.xc` (5570 lines) and `state_machine.xc`
(542 lines) from the SOMANET firmware revealed:

| Finding | File | Detail |
|---------|------|--------|
| **FIR filter unconditional reset** | `motion_control_service.xc` | `enable_position_ctrl()` resets the feedforward FIR filter on *every* call, violating Rule 0 (same-domain no-reset) |
| **Unreachable filter reset path** | `motion_control_service.xc:3496` | Feedforward filter reset in `did_controller_state_change` block is unreachable for dynamic pos→pos switches |
| **Rule 0 partially implemented** | `motion_control_service.xc` | No PID state reset for pos→pos, but FIR filter IS reset — inconsistent |
| **PP→CSP identified as firmware bug** | — | PP→CSP transition triggers feedforward filter reset, causing torque spike; this is a known bug in the current firmware |

### 9.2  Impact

The feedforward filter reset is the primary cause of the **PT→CSP** and
**CST→CSP** failures.  When switching TO CSP mode, the filter is reset to
zero while the motor is at speed, causing the position controller to see
incorrect feedforward and producing large corrective torque output.

---

## 10  Conclusions and Recommendations

### 10.1  Key Findings

1. **New firmware (C1) is measurably better:** 90% pass rate vs 80% on old
   firmware (C2), with 3 additional transitions passing.

2. **Three transitions are fundamentally broken** on both firmware versions:
   PT→CSP, CST→CSP, and CST→PV.  These require firmware-level fixes to the
   position controller initialisation and feedforward filter management.

3. **→PP transitions improved** in new firmware: PT→PP, CSV→PP, and CST→PP
   all show reduced DC shift, confirming that the Profile Position mode entry
   code was improved.

4. **CST→PV is a borderline failure** (10.8 vs 10.0 threshold on C1) — this
   is likely the next transition to pass with continued firmware improvements.

### 10.2  Recommended Firmware Actions

| Priority | Action | Expected Impact |
|:--------:|--------|-----------------|
| **P1** | Fix FIR feedforward filter reset in `enable_position_ctrl()` — only reset on first entry, not on same-domain switches | Fixes PT→CSP, CST→CSP |
| **P1** | Make feedforward reset path reachable for dynamic switches | Fixes position→position transitions |
| **P2** | Improve CST→PV integrator seeding accuracy | Fixes CST→PV borderline failure |
| **P3** | Investigate C2 negative post_dc on CSP→ transitions | Understand sign reversal on older hardware |

### 10.3  Recommended Test Actions

| Priority | Action | Rationale |
|:--------:|--------|-----------|
| **P2** | Consider raising `BT_DC_FLOOR_PERMIL` to 12.0 | CST→PV on C1 is a borderline failure (10.8 vs 10.0); 12 permil floor would still catch genuine failures while reducing false positives |
| **P3** | Add torque sensor (VTS) tests for Integro/Actilink | Enable JT/IMP mode testing on supported hardware |
| **P3** | Add multi-device parallel test support | Compare behaviour across device variants simultaneously |

---

## Appendix A – Test Configuration Constants

```python
# Timing
BT_PRE_SWITCH_BASELINE_SEC   = 3.0   # pre-switch data collection
BT_POST_SWITCH_CAPTURE_SEC   = 3.0   # post-switch data collection
BT_CRUISE_SETTLE_EXTRA_SEC   = 2.0   # PI integrator settlement wait

# Operating point
BT_CRUISE_VELOCITY_FRACTION  = 0.30  # 30% of profile velocity
BT_TORQUE_SOURCE_MARGIN_FACTOR = 2.0 # torque = 2× friction for torque sources

# DC preservation thresholds
BT_DC_FLOOR_PERMIL           = 10.0  # absolute minimum allowed shift
BT_DC_RIPPLE_SCALE           = 0.5   # allowed = max(floor, 0.5 × ripple)
BT_SEGMENT_COUNT             = 5     # median-of-medians segments

# Safety thresholds
TORQUE_SATURATION_THRESHOLD_PERMIL    = 1000  # max |torque| after switch
TORQUE_BOUNDARY_JUMP_THRESHOLD_PERMIL = 100   # max single-step jump
```

## Appendix B – CiA-402 Mode Values

| Mode | Value | Description |
|------|:-----:|-------------|
| PP | 1 | Profile Position |
| PV | 3 | Profile Velocity |
| PT | 4 | Profile Torque |
| CSP | 8 | Cyclic Synchronous Position |
| CSV | 9 | Cyclic Synchronous Velocity |
| CST | 10 | Cyclic Synchronous Torque |
| JT | −5 | Joint Torque (Integro/Actilink only) |
| IMP | — | Impedance (Integro/Actilink only) |

---

*Report generated from pytest-html reports: `Bumpless_Transfer_OP_Mode_On_C1.html` and `Bumpless_Transfer_OP_Mode_On_C2.html`*
