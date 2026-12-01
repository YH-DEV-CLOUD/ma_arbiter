#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
check_config.py

Parameter self-check tool. Run it after editing config/*.yaml; that is cheaper
than only discovering at runtime that slip_low_min is smaller than
slip_high_max.

Usage:
    python3 tools/check_config.py src/ma_arbiter_core/config/arbiter.yaml
    # exit code 0 = everything passed, 1 = problems found

Why this exists: on 2026-10-30 asr_low_max was mistyped as 0.86, larger than
asr_high_min. The state machine's configure() rejected it outright, but the
error was buried in the launch output and went unseen, costing two hours of
debugging.
"""
import os
import sys

try:
    import yaml
except ImportError:
    print("pyyaml is required: pip3 install pyyaml")
    sys.exit(2)


REQUIRED = {
    "slip_high_max": (0.0, 1.0),
    "slip_low_min": (0.0, 1.0),
    "asr_high_min": (0.0, 1.0),
    "asr_low_max": (0.0, 1.0),
    "hyst_band": (0.0, 0.5),
    "sensor_fail_thr": (0.0, 1.0),
}


def check_node(node_name, params):
    errs = []
    warns = []

    # Only enforce the mandatory threshold check for nodes that really are the
    # arbitration core. Audio-side nodes legitimately lack these parameters, so
    # do not emit spurious warnings: a wall of noise stops people from reading
    # the output carefully (learned the hard way).
    is_arbiter = "arbiter" in node_name and "io" not in node_name

    if is_arbiter:
        for key, (lo, hi) in REQUIRED.items():
            if key not in params:
                errs.append("%s is missing required parameter %s" % (node_name, key))
                continue
            v = params[key]
            if not isinstance(v, (int, float)):
                errs.append("%s.%s is not a number: %r" % (node_name, key, v))
                continue
            if not (lo <= v <= hi):
                errs.append("%s.%s=%s is outside [%s, %s]" % (node_name, key, v, lo, hi))

    # Cross-checks: these are the ones most easily swapped by mistake
    if "slip_high_max" in params and "slip_low_min" in params:
        if params["slip_low_min"] <= params["slip_high_max"]:
            errs.append(
                "%s: slip_low_min(%.3f) must be greater than slip_high_max(%.3f); "
                "as configured now the state machine's configure() rejects it outright"
                % (node_name, params["slip_low_min"], params["slip_high_max"]))

    if "asr_low_max" in params and "asr_high_min" in params:
        if params["asr_low_max"] >= params["asr_high_min"]:
            errs.append(
                "%s: asr_low_max(%.3f) must be less than asr_high_min(%.3f)"
                % (node_name, params["asr_low_max"], params["asr_high_min"]))

    # A hysteresis band that is too wide is no hysteresis at all; too narrow and
    # it oscillates.
    band = params.get("hyst_band")
    if isinstance(band, (int, float)):
        if band > 0.35:
            warns.append("%s: hyst_band=%.2f is too wide, level changes will lag noticeably" % (node_name, band))
        if band < 0.02:
            warns.append("%s: hyst_band=%.2f is too narrow, which is no hysteresis; "
                         "it will oscillate around the threshold" % (node_name, band))

    # Going up must be slower than going down, otherwise debouncing is pointless
    up = params.get("up_confirm_cycles")
    down = params.get("down_confirm_cycles")
    if isinstance(up, int) and isinstance(down, int):
        if up <= down:
            errs.append("%s: up_confirm_cycles(%d) should be greater than down_confirm_cycles(%d); "
                        "slow up, fast down is the principle" % (node_name, up, down))

    # A sliding window that is too small oscillates
    win = params.get("slip_window_frames")
    if isinstance(win, int) and win < 5:
        warns.append("%s: slip_window_frames=%d is on the small side, variance will be large, "
                     "suggest >= 10" % (node_name, win))

    return errs, warns


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 2

    path = argv[1]
    if not os.path.exists(path):
        print("file not found: %s" % path)
        return 2

    with open(path, "r", encoding="utf-8") as fp:
        try:
            doc = yaml.safe_load(fp)
        except yaml.YAMLError as exc:
            print("YAML parse failed: %s" % exc)
            return 1

    if not isinstance(doc, dict):
        print("the top level should be a dict")
        return 1

    all_err, all_warn = [], []

    for node_name, body in doc.items():
        if not isinstance(body, dict):
            continue
        params = body.get("ros__parameters", {})
        if not isinstance(params, dict):
            continue
        e, w = check_node(node_name, params)
        all_err.extend(e)
        all_warn.extend(w)

    for w in all_warn:
        print("[warn] %s" % w)
    for e in all_err:
        print("[ERROR] %s" % e)

    if all_err:
        print("\n%d errors, fix them and run again" % len(all_err))
        return 1

    print("\nconfig check passed (%d notices)" % len(all_warn))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
