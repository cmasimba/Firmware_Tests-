#!/usr/bin/env python3
"""Parse pytest-html v4.1.1 bumpless transfer reports and compare C1 vs C2."""

import json
import re
import html
from pathlib import Path

FILES = {
    "C1": Path(__file__).parent / "Test_Logs/Bumpless_Transfer_OP_Mode_On_C1.html",
    "C2": Path(__file__).parent / "Test_Logs/Bumpless_Transfer_OP_Mode_On_C2.html",
}

# The arrow character → can appear as literal Unicode or as \u2192 escape
ARROW = '\u2192'  # →

# Regex to extract the transition label from test keys/testId
# Keys use literal \u2192 (the string), testId may use the unicode char
TRANSITION_RE = re.compile(r'-([A-Z]{2,3}(?:' + ARROW + r'|\\u2192)[A-Z]{2,3})\]')
# Regex to extract metrics from the log line (supports negative values)
METRICS_RE = re.compile(
    r'pre_dc=(-?[\d.]+),\s*post_dc=(-?[\d.]+),\s*dc_shift=(-?[\d.]+),\s*'
    r'pre_ripple=(-?[\d.]+),\s*allowed=(-?[\d.]+),\s*dc_ok=(\w+),\s*'
    r'boundary_jump=(\d+),\s*max_abs_tq=(\d+),\s*enabled=(\w+)'
)
# Regex to extract device info from the log
DEVICE_RE = re.compile(r'Setting up (SOMANET .+?) at pos (\d+)')
FIRMWARE_RE = re.compile(r'OD restored for device (\S+)')
# Regex for assertion error messages
ASSERT_DC_RE = re.compile(r'Torque DC shifted ([\d.]+) permil \(allowed=([\d.]+)\)')
ASSERT_SAT_RE = re.compile(r'Max \|torque\|=(\d+) permil \(threshold=(\d+)\)')


def extract_json_from_html(filepath):
    """Extract the JSON blob from data-container's data-jsonblob attribute."""
    text = filepath.read_text(encoding='utf-8')
    # Find data-jsonblob="..."
    m = re.search(r'data-jsonblob="(.*?)">\s*<', text, re.DOTALL)
    if not m:
        raise ValueError(f"Could not find data-jsonblob in {filepath}")
    raw = m.group(1)
    # Unescape HTML entities
    raw = html.unescape(raw)
    return json.loads(raw)


def normalize_transition(s):
    """Normalize transition: replace \\u2192 literal with →."""
    return s.replace('\\u2192', ARROW)


def parse_file(filepath):
    """Parse one HTML report and return a dict of transition -> test_info."""
    data = extract_json_from_html(filepath)
    tests = data.get("tests", {})

    results = {}
    device_name = None
    device_pos = None
    device_fw = None

    for test_key, test_list in tests.items():
        for test in test_list:
            result = test.get("result", "Unknown")
            test_id = test.get("testId", "")
            duration = test.get("duration", "")
            log = test.get("log", "")

            # Try extracting transition from the dict key first, then testId
            tm = TRANSITION_RE.search(test_key)
            if not tm:
                tm = TRANSITION_RE.search(test_id)
            if not tm:
                continue
            transition = normalize_transition(tm.group(1))

            # Extract device info (from first occurrence)
            dm = DEVICE_RE.search(log)
            if dm and device_name is None:
                device_name = dm.group(1)
                device_pos = dm.group(2)

            fm = FIRMWARE_RE.search(log)
            if fm and device_fw is None:
                device_fw = fm.group(1)

            info = {
                "result": result,
                "duration": duration,
                "transition": transition,
            }

            # Extract metrics from log
            mm = METRICS_RE.search(log)
            if mm:
                info["pre_dc"] = float(mm.group(1))
                info["post_dc"] = float(mm.group(2))
                info["dc_shift"] = float(mm.group(3))
                info["pre_ripple"] = float(mm.group(4))
                info["allowed"] = float(mm.group(5))
                info["dc_ok"] = mm.group(6)
                info["boundary_jump"] = int(mm.group(7))
                info["max_abs_tq"] = int(mm.group(8))
                info["enabled"] = mm.group(9)

            # Extract failure reason
            if result == "Failed":
                adc = ASSERT_DC_RE.search(log)
                asat = ASSERT_SAT_RE.search(log)
                if asat:
                    info["failure"] = f"SATURATION: max|tq|={asat.group(1)} (threshold={asat.group(2)})"
                elif adc:
                    info["failure"] = f"DC SHIFT: {adc.group(1)} permil (allowed={adc.group(2)})"
                else:
                    # Try to get the E line
                    elines = [l for l in log.split('\\n') if l.strip().startswith('E ')]
                    if elines:
                        info["failure"] = elines[0].strip()[:120]
                    else:
                        info["failure"] = "Unknown assertion"
            elif result == "Skipped":
                skip_m = re.search(r"Skipped: (.+?)['\"]", log)
                if skip_m:
                    info["failure"] = f"SKIP: {skip_m.group(1)}"
                else:
                    info["failure"] = "SKIP: (reason in log)"

            results[transition] = info

    return results, device_name, device_pos, device_fw


def main():
    all_results = {}
    device_info = {}

    for label, fpath in FILES.items():
        results, dev_name, dev_pos, dev_fw = parse_file(fpath)
        all_results[label] = results
        device_info[label] = (dev_name, dev_pos, dev_fw)

    # Print device info
    print("=" * 120)
    print("DEVICE INFORMATION")
    print("=" * 120)
    for label in ["C1", "C2"]:
        name, pos, fw = device_info[label]
        print(f"  {label}: {name}  |  Position: {pos}  |  Firmware/ID: {fw}")
    print()

    # Collect all transitions (preserve order from C1, add any C2-only)
    transitions = list(all_results.get("C1", {}).keys())
    for t in all_results.get("C2", {}).keys():
        if t not in transitions:
            transitions.append(t)

    # Separate non-skipped and skipped
    active = [t for t in transitions
              if all_results.get("C1", {}).get(t, {}).get("result") not in (None, "Skipped")
              or all_results.get("C2", {}).get(t, {}).get("result") not in (None, "Skipped")]
    skipped = [t for t in transitions if t not in active]

    # Print active tests comparison table
    print("=" * 120)
    print("BUMPLESS TRANSFER RESULTS — ACTIVE TESTS (C1 vs C2)")
    print("=" * 120)
    hdr = f"{'TRANSITION':<12} | {'C1':^8} | {'C2':^8} | {'C1 dc_shift':>11} | {'C2 dc_shift':>11} | {'allowed':>8} | {'C1 max_tq':>9} | {'C2 max_tq':>9} | FAILURE DETAILS"
    print(hdr)
    print("-" * 120)

    for t in active:
        c1 = all_results.get("C1", {}).get(t, {})
        c2 = all_results.get("C2", {}).get(t, {})

        c1r = c1.get("result", "—")
        c2r = c2.get("result", "—")
        c1_shift = f"{c1.get('dc_shift', '—')}" if 'dc_shift' in c1 else "—"
        c2_shift = f"{c2.get('dc_shift', '—')}" if 'dc_shift' in c2 else "—"
        allowed = f"{c1.get('allowed', c2.get('allowed', '—'))}"
        c1_maxtq = f"{c1.get('max_abs_tq', '—')}" if 'max_abs_tq' in c1 else "—"
        c2_maxtq = f"{c2.get('max_abs_tq', '—')}" if 'max_abs_tq' in c2 else "—"

        failures = []
        if c1.get("failure") and "SKIP" not in c1.get("failure", ""):
            failures.append(f"C1: {c1['failure']}")
        if c2.get("failure") and "SKIP" not in c2.get("failure", ""):
            failures.append(f"C2: {c2['failure']}")
        fail_str = " | ".join(failures) if failures else ""

        print(f"{t:<12} | {c1r:^8} | {c2r:^8} | {c1_shift:>11} | {c2_shift:>11} | {allowed:>8} | {c1_maxtq:>9} | {c2_maxtq:>9} | {fail_str}")

    # Print detailed view for each active test
    print()
    print("=" * 120)
    print("DETAILED METRICS PER TRANSITION")
    print("=" * 120)
    for t in active:
        c1 = all_results.get("C1", {}).get(t, {})
        c2 = all_results.get("C2", {}).get(t, {})
        print(f"\n  ▸ {t}")
        for label, d in [("C1", c1), ("C2", c2)]:
            r = d.get("result", "—")
            marker = "✅" if r == "Passed" else ("❌" if r == "Failed" else "⏭")
            line = f"    {label} [{marker} {r:>7}]"
            if "pre_dc" in d:
                line += (f"  pre_dc={d['pre_dc']:<6}  post_dc={d['post_dc']:<6}  "
                         f"dc_shift={d['dc_shift']:<6}  allowed={d['allowed']:<6}  "
                         f"pre_ripple={d['pre_ripple']:<6}  max_abs_tq={d['max_abs_tq']:<5}  "
                         f"dc_ok={d['dc_ok']}  bj={d['boundary_jump']}  enabled={d['enabled']}")
            if "failure" in d and "SKIP" not in d.get("failure", ""):
                line += f"\n         ↳ {d['failure']}"
            print(line)

    # Print skipped summary
    if skipped:
        print()
        print("=" * 120)
        print(f"SKIPPED TRANSITIONS ({len(skipped)} tests)")
        print("=" * 120)
        skip_names = ", ".join(skipped)
        print(f"  {skip_names}")
        # Get skip reason from first skipped test
        for t in skipped:
            c1 = all_results.get("C1", {}).get(t, {})
            if "failure" in c1:
                print(f"  Reason: {c1['failure']}")
                break

    # Summary counts
    print()
    print("=" * 120)
    print("SUMMARY")
    print("=" * 120)
    for label in ["C1", "C2"]:
        r = all_results.get(label, {})
        passed = sum(1 for v in r.values() if v.get("result") == "Passed")
        failed = sum(1 for v in r.values() if v.get("result") == "Failed")
        skp = sum(1 for v in r.values() if v.get("result") == "Skipped")
        total = len(r)
        print(f"  {label}: {passed} Passed, {failed} Failed, {skp} Skipped  (total {total})")


if __name__ == "__main__":
    main()
