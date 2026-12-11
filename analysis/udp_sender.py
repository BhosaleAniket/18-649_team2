"""Steady UDP source for the Lab 3 Pi-stage measurement (#1).

Sends the wheel-proxy packet format that cockpit.py expects:
    4-byte counter | 12 x int32 axes (lX lY lZ lRx lRy lRz slider0 slider1 POV x4) | 128 button bytes
at a fixed period, so each packet produces exactly one CTRL frame on the Pi.

    python analysis/udp_sender.py 172.26.86.52 --period-ms 20 --seconds 90

--pattern alternate (for #3 DRIVE): throttle pressed for --hold packets, then brake pressed
for --hold packets, repeating. DIR_A only falls on a throttle->brake transition, so with
--hold 1 every second frame is a brake frame that produces a DIR_A falling edge; with a
larger hold only the first brake frame of each run does.
Axes follow cockpit.py: lY = throttle, lRz = brake, released +32767, pressed -32767.
"""
import argparse
import socket
import struct
import time

ap = argparse.ArgumentParser()
ap.add_argument("host")
ap.add_argument("--port", type=int, default=8000)
ap.add_argument("--period-ms", type=float, default=20.0)
ap.add_argument("--seconds", type=float, default=90.0)
ap.add_argument("--pattern", choices=["idle", "alternate"], default="idle")
ap.add_argument("--hold", type=int, default=1, help="packets per throttle/brake phase (alternate)")
args = ap.parse_args()
REL, PRS = 32767, -32767

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
period = args.period_ms / 1000.0
buttons = bytes(128)
n = 0
t0 = time.perf_counter()
next_t = t0
while time.perf_counter() - t0 < args.seconds:
    # small steering sweep so the CTRL payload changes; throttle and brake released
    lx = int(2000 * ((n % 100) - 50) / 50)
    ly, lrz = REL, REL
    if args.pattern == "alternate":
        if (n // args.hold) % 2 == 0:
            ly = PRS                          # throttle phase
        else:
            lrz = PRS                         # brake phase
    axes = struct.pack("<12i", lx, ly, 0, 0, 0, lrz, 0, 0, 0, 0, 0, 0)
    sock.sendto(struct.pack("<I", n) + axes + buttons, (args.host, args.port))
    n += 1
    next_t += period
    while time.perf_counter() < next_t:      # busy-wait: Windows sleep() is too coarse for 20 ms
        pass
print("sent %d packets in %.1f s" % (n, time.perf_counter() - t0))
