"""Send-interval check from `candump -x` (R4.4 CTRL, R4.5 HB 20 ms +/-10%). Only TX frames are used.

On the Pi:   candump -x -ta canA > ~/tx.log        (let it run >= 1 min, ctrl-C)
Here:        python analysis/candump_check.py tx.log [--tol 0.10]

Timestamps of TX frames are the loopback echo, so they include driver queueing: this is the interval seen at the
Pi's CAN driver, not on the wire. Prints min/mean/max interval per CAN ID and flags HB (0x100) outside +/-tol.
"""
import argparse
import re
import statistics
import sys
from collections import defaultdict

LINE = re.compile(r"\(?\s*(\d+\.\d+)\)?\s+\S+\s+(RX|TX)\s+\S+\s+\S+\s+([0-9A-Fa-f]+)\s+\[")

ap = argparse.ArgumentParser()
ap.add_argument("log", nargs="?")
ap.add_argument("--tol", type=float, default=0.10)
ap.add_argument("--hb-id", default="100")
ap.add_argument("--hb-ms", type=float, default=20.0)
a = ap.parse_args()
src = open(a.log, errors="replace") if a.log else sys.stdin
ts = defaultdict(list)
skipped = 0
for ln in src:
    m = LINE.search(ln)
    if not m:
        skipped += 1
        continue
    if m.group(2) == "TX":
        ts[m.group(3).upper().lstrip("0") or "0"].append(float(m.group(1)))
print("%-5s %7s %9s %9s %9s %9s" % ("ID", "n", "min ms", "mean ms", "p99 ms", "max ms"))
bad = False
for cid, t in sorted(ts.items()):
    d = sorted((b - x) * 1000 for x, b in zip(t, t[1:]))
    if not d:
        continue
    p99 = d[min(len(d) - 1, int(0.99 * len(d)))]
    print("%-5s %7d %9.2f %9.2f %9.2f %9.2f" % (cid, len(t), d[0], statistics.mean(d), p99, d[-1]))
    if cid == a.hb_id.upper().lstrip("0"):
        lo, hi = a.hb_ms * (1 - a.tol), a.hb_ms * (1 + a.tol)
        out = sum(1 for x in d if x < lo or x > hi)
        bad = out > 0
        print("   HB window %.1f-%.1f ms: %d of %d intervals outside -> %s" % (lo, hi, out, len(d), "FAIL" if bad else "PASS"))
if not ts:
    print("no TX lines parsed (%d lines skipped); was candump run with -x?" % skipped)
