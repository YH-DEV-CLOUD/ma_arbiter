#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
replay_log.py

Turns the runtime degrade log (degrade_*.jsonl) back into a readable timeline.

Why:
1. When a user complains "it stopped for no reason just now", replay it and see
   what actually happened.
2. When tuning thresholds, run them against historical data first instead of
   testing on the real robot every time.

Usage:
    python3 replay_log.py ~/.ma_arbiter/logs/degrade_20261108_143022.jsonl
    python3 replay_log.py xxx.jsonl --levels 1,2      # mid and low only
    python3 replay_log.py xxx.jsonl --summary         # statistics only
"""
import argparse
import json
import os
import sys
from collections import Counter


LEVEL_NAME = {0: "HIGH", 1: "MID", 2: "LOW"}
REASON_NAME = {
    0: "none", 1: "slip", 2: "asr_low", 3: "sensor",
    4: "out_of_odom", 5: "need_human",
}


def load(path):
    """Read the jsonl. Skip bad lines; a single dirty record must not fail the
    whole run."""
    recs = []
    bad = 0
    with open(path, "r", encoding="utf-8") as fp:
        for lineno, line in enumerate(fp, 1):
            line = line.strip()
            if not line:
                continue
            try:
                r = json.loads(line)
            except ValueError:
                bad += 1
                continue
            if not isinstance(r, dict):
                bad += 1
                continue
            recs.append(r)
    if bad:
        print("[warn] %d lines failed to parse and were skipped" % bad)
    return recs


def fmt_time(ts):
    import datetime
    try:
        return datetime.datetime.fromtimestamp(float(ts)).strftime("%H:%M:%S.%f")[:-3]
    except (TypeError, ValueError, OSError):
        return "??:??:??"


def render(recs, levels=None, summary=False):
    if not recs:
        print("the log is empty")
        return 0

    if levels is not None:
        recs = [r for r in recs if int(r.get("level", -1)) in levels]
        if not recs:
            print("no records after filtering")
            return 0

    if summary:
        cnt_lv = Counter(int(r.get("level", -1)) for r in recs)
        cnt_rs = Counter(int(r.get("reason", -1)) for r in recs)
        t0 = float(recs[0].get("ts", 0))
        t1 = float(recs[-1].get("ts", 0))

        print("=== statistics ===")
        print("records: %d" % len(recs))
        print("span:    %.1f s" % max(0.0, t1 - t0))
        print("level distribution:")
        for lv in sorted(cnt_lv):
            print("  %-5s %d" % (LEVEL_NAME.get(lv, str(lv)), cnt_lv[lv]))
        print("reason distribution:")
        for rs in sorted(cnt_rs):
            print("  %-12s %d" % (REASON_NAME.get(rs, str(rs)), cnt_rs[rs]))
        return 0

    prev = None
    for r in recs:
        lv = int(r.get("level", -1))
        rs = int(r.get("reason", -1))
        mark = "  " if prev is None or lv == prev else "* "
        line = "%s %s %-4s %-12s %s" % (
            fmt_time(r.get("ts")),
            mark,
            LEVEL_NAME.get(lv, "?"),
            REASON_NAME.get(rs, "?"),
            r.get("text", ""),
        )
        # Print the metrics alongside; they are what matters when diagnosing
        extras = []
        for k, short in (("slip_prob", "slip"),
                         ("asr_cfdc", "asr"),
                         ("sensor_health", "sen"),
                         ("fused_kappa", "k")):
            v = r.get(k)
            if isinstance(v, (int, float)):
                extras.append("%s=%.2f" % (short, v))
        if extras:
            line += "   [" + " ".join(extras) + "]"
        print(line)
        prev = lv
    return 0


def main(argv):
    ap = argparse.ArgumentParser(description="replay the degrade log")
    ap.add_argument("path", help="path to the jsonl log")
    ap.add_argument("--levels", default="",
                    help="only these levels, comma separated, e.g. 1,2")
    ap.add_argument("--summary", action="store_true", help="print statistics only")
    args = ap.parse_args(argv[1:])

    path = os.path.expanduser(args.path)
    if not os.path.exists(path):
        print("not found: %s" % path)
        return 2

    levels = None
    if args.levels:
        try:
            levels = set(int(x) for x in args.levels.split(",") if x.strip())
        except ValueError:
            print("--levels is malformed, expected something like 1,2")
            return 2

    recs = load(path)
    return render(recs, levels, args.summary)


if __name__ == "__main__":
    sys.exit(main(sys.argv))
