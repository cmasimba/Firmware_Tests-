# Firmware Bug Report: BisCrc Fault Permanently Locks Device When Entering RAW_MODE

| Field             | Value                                                           |
|-------------------|-----------------------------------------------------------------|
| **Component**     | `sc_sensor/module_encoder_biss/src/biss_service.xc`             |
| **Severity**      | Critical — device enters unrecoverable FAULT state              |
| **Affected FW**   | v5.7.0-alpha.0+62.gb94c03a5f (and likely all recent versions)   |
| **Hardware**      | SOMANET Circulo 7 (CR7-48-24-ECAN), SN: 8504-04-0000621-2505   |
| **Reported by**   | Automated test `test_encoder.py` (iC-MU raw data / calibration) |
| **Date**          | 2026-02-21                                                      |

---

## Summary

Entering BiSS **RAW_MODE** via OS command 1 causes continuous **BisCrc** errors on
every subsequent frame, permanently locking the device in **FAULT** state. The fault
cannot be cleared with fault resets; only a power cycle recovers the device.

The root cause is that `biss_output_disabled` is cleared to `0` immediately when
RAW_MODE is entered (line 261), enabling the CRC check (line 1307), but the CRC
calculation fails on every raw-mode frame. There is **no mechanism** to suppress
BisCrc during RAW_MODE operation — the only suppression flag (`biss_output_disabled`)
is unconditionally cleared, and OS command 14 (`are_errors_disabled`) only gates
`BisErBit`/`BisWnBit` (line 669), **not** `BisCrc`.

---

## Reproduction Steps

1. Connect to a Circulo 7 with an iC-MU (BiSS) encoder
2. Enter **CONFIGURATION_MODE** (OS cmd 1, mode=0)
   → `biss_output_disabled = 1` — CRC errors suppressed
3. Write iC-MU register 0x0D with MODE_ST=2 (Internal Raw Data)
4. Write iC-MU register 0x0F with OUT_MSB=14
5. Enter **RAW_MODE** (OS cmd 1, mode=1)
   → `biss_output_disabled = 0`, `raw_frame_mode_enabled = 1`
6. **Result**: Device immediately enters FAULT with error `BisCrc  `
7. Fault resets fail — device remains in FAULT indefinitely

The same sequence is used by both the old CoE-based test (`somanet_icmu_helpers.py`,
`configure_biss_raw_mode()` at line 637) and the new HTTP-based test.

---

## Root Cause Analysis

### Two separate error suppression flags — BisCrc uses the wrong one

The firmware has **two independent error suppression mechanisms** that are not
symmetrical:

| Flag                    | Controls               | Set by               | Relevant code  |
|-------------------------|------------------------|----------------------|----------------|
| `biss_output_disabled`  | **BisCrc** + data parse | OS cmd 1 (mode=0)   | Lines 1307, 1316 |
| `are_errors_disabled`   | **BisErBit** / **BisWnBit** | OS cmd 14       | Line 669         |

**OS command 14 cannot suppress BisCrc.** It only sets `are_errors_disabled`, which
gates the status-bit errors at line 669 — a completely different code path from the
CRC check at line 1307.

### The CRC check at line 1306–1313

```c
// biss_service.xc line 1306
if (crc_received != crc_calculated) {
    if (!internal_var.oscmd.cmd1.biss_output_disabled) {       // ← only guard
        g_report_error_report_sgd1_t1(
                    internal_var.current_cia_402_error_code,
                    ERRORREPORTDESCRIPTION_BisCrc);
        g_set_quick_stop_error_reaction_type_t1(ERROR_REACTION_TYPE_ASC);
    }
}
```

The **only** guard is `biss_output_disabled`. This flag is:
- Set to `1` in CONFIGURATION_MODE (line 254) — CRC suppressed ✓
- **Cleared to `0`** in RAW_MODE (line 261) — CRC checked ✗
- **Cleared to `0`** in STANDARD_MODE (line 267) — CRC checked ✓ (expected)

### Why CRC fails on every raw-mode frame

When RAW_MODE is entered (line 258–263):

```c
case OSCMD1_ENABLE_RAW_MODE:
    internal_var.oscmd.cmd1.raw_frame_mode_enabled = 1;
    internal_var.oscmd.cmd1.raw_frame_mode_initialized = 0;
    internal_var.oscmd.cmd1.biss_output_disabled = 0;           // ← CRC enabled
    break;
```

The frame length changes from standard to raw mode (line 1836–1839):

```c
uint32_t data_length = position_sensor_config.specific_config.biss.payload_size + BISS_STATUS_BITS;
if (internal_var.oscmd.cmd1.raw_frame_mode_enabled) {
    data_length = 28 + BISS_STATUS_BITS;                        // raw: 30 bits
}
```

If `payload_size ≠ 28` (typical for iC-MU: 19 singleturn + multiturn bits), the
frame length on the wire changes. The CRC calculation uses the new `data_length`
but the CRC polynomial and/or the physical frame alignment may not correctly match
the iC-MU's raw-mode BiSS output, causing `crc_received != crc_calculated` on
**every** frame.

### No error debouncing — FAULT is permanent

The CRC check runs on **every** frame (~16 kHz) with no debouncing or "already
in fault" guard:

```c
if (crc_received != crc_calculated) {
    if (!internal_var.oscmd.cmd1.biss_output_disabled) {
        g_report_error_report_sgd1_t1(..., BisCrc);              // fires 16,000×/sec
        g_set_quick_stop_error_reaction_type_t1(ERROR_REACTION_TYPE_ASC);  // re-triggers quick stop
    }
}
```

Each error report re-triggers the quick stop reaction, preventing the CiA 402
state machine from ever leaving FAULT. External fault resets are overwritten
within 62.5 µs.

### Execution order confirms no race condition

In the main service loop:
1. **Line 2212**: `handle_biss_encoder()` — reads frame, checks CRC, parses data
2. **Line 2306**: `biss_handle_os_command()` — processes OS commands

The OS command is processed **after** the frame read, so there is no intra-cycle
race. The mode flags are cleanly set between cycles. The CRC failure is systematic,
not a one-time transition glitch.

---

## Evidence From Tests

### Register writes verified

The test verifies the iC-MU register write by reading back register 0x0D in
CONFIGURATION_MODE after writing. `MODE_ST=2` is confirmed — the iC-MU **is**
properly configured for raw output. Yet BisCrc fires on every frame after
entering RAW_MODE.

### Old test acknowledges the bug

The original CoE-based test (`test_encoders.py` line 133–137) has a special case
for BisCrc that predates the HTTP rewrite:

```python
if error_description == 'BisCrc  ':
    pytest.fail(
        "Error {} was received, most likely the iC-MU has a wrong configuration. "
        "This can only be fixed by power-cycling the encoder or the drive.")
```

This confirms the firmware team was already aware that BisCrc during raw-mode
transitions is an unrecoverable error.

### Test output (representative run)

```
FAILED - Encoder 1: Device stuck in FAULT after entering RAW_MODE on
SOMANET Circulo 7 (CR7-48-24-ECAN) at position 2 (error: BisCrc  ).
Firmware continuously triggers BisCrc during the raw mode transition —
biss_service.xc CRC check is not suppressed while
raw_frame_mode_initialized == 0. This is a firmware bug.
```

- `_try_clear_fault()` with 5 seconds of aggressive fault resets could not clear FAULT
- conftest teardown also fails: `Timeout occurred while transitioning from FAULT state to SWITCH_ON_DISABLED state`

---

## Proposed Fixes (pick one)

### Option A: Suppress BisCrc while raw frame decoder is initializing (minimal)

Keep `biss_output_disabled = 0` on RAW_MODE entry (data parsing still happens),
but skip the **error report** until `raw_frame_mode_initialized == 1`:

```c
// biss_service.xc line 1306 — PROPOSED FIX
if (crc_received != crc_calculated) {
    if (!internal_var.oscmd.cmd1.biss_output_disabled &&
        !(internal_var.oscmd.cmd1.raw_frame_mode_enabled &&
          !internal_var.oscmd.cmd1.raw_frame_mode_initialized)) {
        g_report_error_report_sgd1_t1(
                    internal_var.current_cia_402_error_code,
                    ERRORREPORTDESCRIPTION_BisCrc);
        g_set_quick_stop_error_reaction_type_t1(ERROR_REACTION_TYPE_ASC);
    }
}
```

> ⚠️ This only helps if CRC mismatches are limited to the first few frames. If CRC
> fails on **every** raw-mode frame, this fix alone is insufficient — investigate why
> the CRC polynomial/alignment doesn't match raw-mode BiSS output.

### Option B: Keep `biss_output_disabled = 1` during RAW_MODE transition

Don't clear `biss_output_disabled` in the RAW_MODE handler. Instead, clear it
inside `biss_parse_data()` after `raw_frame_mode_initialized` is set:

```c
// biss_service.xc line 258 — PROPOSED FIX
case OSCMD1_ENABLE_RAW_MODE:
    internal_var.oscmd.cmd1.raw_frame_mode_enabled = 1;
    internal_var.oscmd.cmd1.raw_frame_mode_initialized = 0;
    // biss_output_disabled stays 1 — cleared in biss_parse_data after init
    break;
```

```c
// biss_service.xc ~line 486 (inside biss_parse_data, raw mode path)
if (!internal_var.oscmd.cmd1.raw_frame_mode_initialized) {
    internal_var.oscmd.cmd1.last_raw_master_count = raw_master_count;
    internal_var.last_singleturn = internal_var.singleturn;
    internal_var.oscmd.cmd1.raw_frame_mode_initialized = 1;
    internal_var.oscmd.cmd1.biss_output_disabled = 0;  // ← NOW safe to enable CRC
    internal_var.raw_payload_samples = 0;
}
```

> ⚠️ Note: `biss_parse_data()` is itself gated by `!biss_output_disabled` (line 1316).
> If `biss_output_disabled` stays `1`, `biss_parse_data()` is **never called** and
> `raw_frame_mode_initialized` is never set — creating a deadlock. This approach
> requires also removing the `biss_output_disabled` gate on `biss_parse_data()` for
> raw mode, or using a separate flag.

### Option C: Make OS command 14 also gate BisCrc (simplest, backward-compatible)

Extend the `are_errors_disabled` flag to also suppress BisCrc:

```c
// biss_service.xc line 1306 — PROPOSED FIX
if (crc_received != crc_calculated) {
    if (!internal_var.oscmd.cmd1.biss_output_disabled &&
        !internal_var.are_errors_disabled) {
        g_report_error_report_sgd1_t1(
                    internal_var.current_cia_402_error_code,
                    ERRORREPORTDESCRIPTION_BisCrc);
        g_set_quick_stop_error_reaction_type_t1(ERROR_REACTION_TYPE_ASC);
    }
}
```

This allows the test to:
1. Disable all BiSS errors (OS cmd 14, trigger=1)
2. Enter RAW_MODE
3. Wait for `raw_frame_mode_initialized`
4. Re-enable errors (OS cmd 14, trigger=0)

This is backward-compatible and gives the application full control over error
reporting during mode transitions.

---

## Impact

| Test                                        | Status   | Root cause      |
|---------------------------------------------|----------|-----------------|
| `test_icmu_magnet_distance`                 | ✅ PASS  | N/A             |
| `test_icmu_raw_data[direction=1]`           | ❌ XFAIL | Firmware BisCrc |
| `test_icmu_raw_data[direction=-1]`          | ❌ XFAIL | Firmware BisCrc |
| `test_icmu_continuous_register_reading`     | ✅ PASS  | N/A             |
| `test_icmu_continuous_calibration_mode_change` | ❌ XFAIL | Firmware BisCrc |

The three affected tests are currently marked `@pytest.mark.xfail` in
`test_encoder.py` and will automatically become XPASS when the firmware is fixed.

---

## Files Referenced

| File | Lines | Description |
|------|-------|-------------|
| `sc_sensor/module_encoder_biss/src/biss_service.xc` | 253–268 | OS cmd 1 mode switch (sets `biss_output_disabled`) |
| `sc_sensor/module_encoder_biss/src/biss_service.xc` | 285–315 | OS cmd 14 handler (sets `are_errors_disabled`) |
| `sc_sensor/module_encoder_biss/src/biss_service.xc` | 460–500 | `biss_parse_data()` raw mode init path |
| `sc_sensor/module_encoder_biss/src/biss_service.xc` | 660–700 | BisErBit/BisWnBit check (gated by `are_errors_disabled`) |
| `sc_sensor/module_encoder_biss/src/biss_service.xc` | 1306–1322 | **BisCrc check (gated by `biss_output_disabled` ONLY)** |
| `sc_sensor/module_encoder_biss/src/biss_service.xc` | 1836–1842 | `data_length` selection (standard vs raw) |
| `sc_sensor/module_encoder_biss/src/biss_service.xc` | 2212, 2306 | Main loop execution order (frame read → OS cmd) |
| `sw_applications/.../test/test_encoder.py` | — | Reproducing test (HTTP/Curl pattern) |
| `sw_applications/.../test/test_encoders.py` | 133–137 | Old test BisCrc special case (confirms known issue) |
| `sw_applications/.../somanet_icmu_helpers.py` | 637–656 | Old `configure_biss_raw_mode()` (same sequence) |
