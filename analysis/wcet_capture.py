"""Capture/parse the -DWCET=1 report printed by the STM32 over the ST-LINK serial port.

    python analysis/wcet_capture.py COM5 --seconds 60 --out wcet_n3.json     # live (needs pyserial)
    python analysis/wcet_capture.py --file log.txt --out wcet_n3.json         # parse a saved log

The firmware reports cumulative maxima every 5 s (WCET-BEGIN ... WCET <name> n= pure_max= wall_max= ... WCET-END),
so the result keeps the largest value seen per task over all reports, in microseconds.
pure_max = execution time of the task only; wall_max = start to end including preemption.
Software numbers: a cross-check for the scope measurements, not a replacement.
"""
import argparse
import json
import re
import sys
import time

BEGIN = re.compile(r"WCET-BEGIN N(\d+) clock=(\d+) Hz overhead=(\d+)")
ROW = re.compile(r"WCET (\S+) n=(\d+) pure_max=(\d+)\.(\d) wall_max=(\d+)\.(\d)")


def parse(lines):
    node, res, reports = None, {}, 0
    for ln in lines:
        m = BEGIN.search(ln)
        if m:
            node, reports = int(m.group(1)), reports + 1
            continue
        m = ROW.search(ln)
        if m:
            name, n = m.group(1), int(m.group(2))
            p = int(m.group(3)) + int(m.group(4)) / 10
            w = int(m.group(5)) + int(m.group(6)) / 10
            r = res.setdefault(name, {"n": 0, "pure_max_us": 0.0, "wall_max_us": 0.0})
            r["n"] = max(r["n"], n)
            r["pure_max_us"] = max(r["pure_max_us"], p)
            r["wall_max_us"] = max(r["wall_max_us"], w)
    return {"node": node, "reports": reports, "tasks": res}


def live(port, baud, seconds):
    try:
        import serial
    except ImportError:
        sys.exit("pyserial missing: pip install pyserial (or capture with another terminal and use --file)")
    out, end = [], time.time() + seconds
    with serial.Serial(port, baud, timeout=0.5) as s:
        while time.time() < end:
            ln = s.readline().decode("ascii", "replace").rstrip()
            if ln:
                print(ln)
                out.append(ln)
    return out


ap = argparse.ArgumentParser()
ap.add_argument("port", nargs="?")
ap.add_argument("--baud", type=int, default=115200)
ap.add_argument("--seconds", type=float, default=60.0)
ap.add_argument("--file")
ap.add_argument("--out")
a = ap.parse_args()
if a.file:
    lines = open(a.file, errors="replace").read().splitlines()
elif a.port:
    lines = live(a.port, a.baud, a.seconds)
else:
    ap.error("give a serial port or --file")
r = parse(lines)
print("\nN%s, %d reports" % (r["node"], r["reports"]))
print("%-10s %8s %14s %14s" % ("task", "n", "pure_max us", "wall_max us"))
for k, v in r["tasks"].items():
    print("%-10s %8d %14.1f %14.1f" % (k, v["n"], v["pure_max_us"], v["wall_max_us"]))
if a.out:
    json.dump(r, open(a.out, "w"), indent=1)
