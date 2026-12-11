"""Lab 3 real-time analysis, laid out like the 'Student clarification' template.

Part 3 (single bus): node RTA for N2 and N3, CTRL message RTA, five end-to-end chains.
Part 4 (relay case: N1 off bus B, N3 off bus A, N2 relays): N2 re-analysis with RELAY,
bus utilization, relayed CTRL row, and the five chains again.

Only six numbers are measured (MEAS below). Everything else is a placeholder from the
Part 2 task table. Replace the value and the basis string as you measure, then run:

    python analysis/lab3_rta.py            # prints markdown
    python analysis/lab3_rta.py --write    # also writes docs/lab3_part3_tables.md

All times are in microseconds. Priority 0 is highest.
"""
import math
import sys

TAU_BIT = 2.0                      # 500 kbit/s
DLC = 8


def frame_time(s=DLC):
    return (47 + 8 * s + (34 + 8 * s - 1) // 4) * TAU_BIT


C_FRAME = frame_time()             # 270 us

# =============================================================================
# THE SIX MEASUREMENTS (max over at least a minute of normal traffic)
# =============================================================================
MEAS = {
    1: ["Pi stage (UDP_RX to CMD_TX), N1", 502.0,
        "measured (re-measured, supersedes earlier 1.45 ms run): scope Delay max, UDP_RX rise to CMD_TX rise (first CAN write), "
        "steady 20 ms UDP, demo configuration cockpit.py --rt (SCHED_FIFO 50, CPU 3): max 502 us; "
        "same setup without --rt: max 1.25 ms (not used)"],
    2: ["CAN_RX C, N3", 389.0,
        "measured: scope Delay max, INT_A (PA10) fall to CAN_RX_A (PB10) pulse rise on N3, car_can_app_meas, "
        "steady 20 ms UDP, cockpit.py --rt; re-run with screenshot, supersedes 281.5 us and the invalid 400 us from the toggle build; "
        "reported by user, not cross-checked with -DWCET=1 RX_PATH"],
    3: ["DRIVE C, N3", 861.0,
        "measured: scope Delay max, CAN_RX_A (PB10) rise to DIR_A (PC0) fall on a brake frame, N3, car_can_app_meas, "
        "steady 20 ms UDP alternating throttle/brake, cockpit.py --rt; re-measured on the meas build, same 861 us as the earlier "
        "toggle-build run (user-reported); not cross-checked with -DWCET=1 DRIVE"],
    4: ["SPI frame load (B)", 77.8,
        "measured: scope negative Width max of CS (PB6, module A) low window, normal traffic at 20 ms, cockpit.py --rt; reported by user"],
    5: ["CAN_RX C, N2", 284.5,
        "measured: scope Delay max, INT_A (PA10) fall to CAN_RX_A (PB10) pulse rise on N2, car_can_app_meas, 50 us/div, "
        "steady 20 ms UDP, cockpit.py --rt; reported by user, not cross-checked with -DWCET=1 RX_PATH"],
    6: ["RELAY C, N2", 655.0,
        "measured: scope Delay max, CAN_RX_A (PB10) rise to RELAY_TX (PC0) rise on N2 (send on bus B returned), car_can_app_meas, "
        "N1 off bus B, N3 off bus A, steady 20 ms UDP, cockpit.py --rt, 500 us/div; reported by user (re-run with a wider window; "
        "earlier 589 us at a narrower window, 24 ms was a mispair); not cross-checked with -DWCET=1 RELAY"],
}
M = {k: v[1] for k, v in MEAS.items()}

# B = one frame load; use 2 if your send helper holds the SPI lock across both buses.
SPI_LOCK_FACTOR = 1
B_SPI = M[4] * SPI_LOCK_FACTOR

# Single-bus Part 3: the node receives the 7 catalog messages from one bus per 20 ms.
# Part 4: N2 listens to both buses (14 per 20 ms).
RX_COUNT_SINGLE = 7
RX_COUNT_DUAL = 14

# Frames N2 relays (case: N1 off B, N3 off A). Event frames count at their minimum interval.
RELAY_A_TO_B = [("0x010 CTRL", 20000), ("0x200 BLINK", 20000), ("0x100 HB_N1", 20000)]
RELAY_B_TO_A = [("0x102 HB_N3", 20000), ("0x020 FAULT", 20000)]

# Task rows: name, priority, C, T, D (None = chain deadline), count per period
def n3_tasks():
    return [
        ("CAN_RX", 0, M[2], 20000, 300, RX_COUNT_SINGLE),
        ("DRIVE", 1, M[3], 20000, 500, 1),
        ("BLINK_R", 2, 20, 20000, 500, 1),
        ("TEST_BTN", 3, 20, 50000, 10000, 1),
        ("PID", 4, 200, 10000, 10000, 1),
        ("HB_TX", 5, 120, 20000, 20000, 1),
        ("HB_MON", 6, 30, 20000, 20000, 1),
    ]


def n2_tasks(relay=False):
    if not relay:
        return [
            ("CAN_RX", 0, M[5], 20000, 300, RX_COUNT_SINGLE),
            ("BLINK_F", 1, 20, 20000, 500, 1),
            ("STEER", 2, 50, 20000, 1000, 1),
            ("TEST_BTN", 3, 20, 50000, 10000, 1),
            ("HB_TX", 4, 120, 20000, 20000, 1),
            ("HB_MON", 5, 30, 20000, 20000, 1),
            ("FORCE_TX", 6, 120, 50000, 50000, 1),
        ]
    n_relay = len(RELAY_A_TO_B) + len(RELAY_B_TO_A)
    return [
        ("CAN_RX", 0, M[5], 20000, 300, RX_COUNT_DUAL),
        ("RELAY", 1, M[6], 20000, None, n_relay),
        ("BLINK_F", 2, 20, 20000, 500, 1),
        ("STEER", 3, 50, 20000, 1000, 1),
        ("TEST_BTN", 4, 20, 50000, 10000, 1),
        ("HB_TX", 5, 120, 20000, 20000, 1),
        ("HB_MON", 6, 30, 20000, 20000, 1),
        ("FORCE_TX", 7, 120, 50000, 50000, 1),
    ]


SERVO_PERIOD = 20000.0
MISSED_HB_US = 66000.0       # 3 missed heartbeats (template)
HB_MON_PERIOD = 20000.0

# Messages: id, name, T, jitter source
MESSAGES = [
    (0x010, "CTRL", 20000, "pi"),
    (0x020, "FAULT", 20000, "fault"),
    (0x100, "HB_N1", 20000, "pi"),
    (0x101, "HB_N2", 20000, ("N2", "HB_TX")),
    (0x102, "HB_N3", 20000, ("N3", "HB_TX")),
    (0x200, "BLINK", 20000, "pi"),
    (0x300, "FORCE", 50000, ("N2", "FORCE_TX")),
]


# =============================================================================
# Core formulas
# =============================================================================
def node_rta(tasks):
    """R = C + B + sum over higher-priority j of ceil(R / T_j) * C_j (count copies per period)."""
    tasks = sorted(tasks, key=lambda t: t[1])
    res, rows = {}, []
    for i, (name, prio, C, T, D, cnt) in enumerate(tasks):
        B = B_SPI if i < len(tasks) - 1 else 0.0
        R = C + B
        for _ in range(1000):
            new = C + B + sum(h[5] * math.ceil(R / h[3]) * h[2] for h in tasks[:i])
            if abs(new - R) < 1e-9:
                break
            R = new
        res[name] = R
        rows.append((name, prio, C, T, D, cnt, B, R))
    return rows, res


def message_rta(jit):
    msgs = sorted(MESSAGES, key=lambda m: m[0])
    rows = {}
    for i, (mid, name, T, _) in enumerate(msgs):
        hp = msgs[:i]
        B = C_FRAME if i < len(msgs) - 1 else 0.0
        w = B
        for _ in range(1000):
            new = B + sum(math.ceil((w + jit[h[1]] + TAU_BIT) / h[2]) * C_FRAME for h in hp)
            if abs(new - w) < 1e-9:
                break
            w = new
        rows[name] = dict(id=mid, J=jit[name], C=C_FRAME, B=B, w=w, R=jit[name] + w + C_FRAME)
    return rows


def fmt(x):
    return "%.2f ms" % (x / 1000.0) if abs(x) >= 1000 else "%.0f us" % x


def table(header, rows):
    out = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return out


def ok(v):
    return "yes" if v else "NO"


def chain_rows(stages):
    return [(s, fmt(v)) for s, v in stages]


# =============================================================================
# Report
# =============================================================================
def build():
    o = []
    n3_rows, n3 = node_rta(n3_tasks())
    n2_rows, n2 = node_rta(n2_tasks())

    fault_j = max(n2["TEST_BTN"], n3["TEST_BTN"]) + 120.0
    jit = {"CTRL": M[1], "BLINK": M[1], "HB_N1": M[1], "HB_N2": n2["HB_TX"], "HB_N3": n3["HB_TX"],
           "FORCE": n2["FORCE_TX"], "FAULT": fault_j}
    msg = message_rta(jit)
    ctrl = msg["CTRL"]
    ctrl_bus = ctrl["w"] + C_FRAME

    # ---------------- inputs
    o.append("## Measurements (max over >= 1 minute of normal traffic)\n")
    o += table(["#", "Number", "Your max (us)", "Basis"],
               [(k, v[0], "%.0f" % v[1], v[2]) for k, v in MEAS.items()])
    o.append("\nB = %s per task (SPI lock factor %d), 0 for the lowest-priority task. "
             "Frame time C = %.0f us (DLC 8, worst-case stuffing, tau = %.0f us)." % (fmt(B_SPI), SPI_LOCK_FACTOR, C_FRAME, TAU_BIT))

    # ---------------- Part 3
    o.append("\n# Part 3: single bus\n")
    for name, rows in (("N3", n3_rows), ("N2", n2_rows)):
        o.append("## Node RTA table: %s\n" % name)
        o += table(["Task", "Priority", "C (us)", "T", "D", "B (us)", "R (us)", "R <= D?"],
                   [(t, p, "%.0f" % C, ("%s x%d" % (fmt(T), cnt)) if cnt > 1 else fmt(T), fmt(D),
                     "%.0f" % B, "%.0f" % R, ok(R <= D)) for (t, p, C, T, D, cnt, B, R) in rows])
        o.append("")

    o.append("## Message RTA table\n")
    o += table(["Message", "J (us)", "C (us)", "B (us)", "w (us)", "R (us)"],
               [("0x010 CTRL", "%.0f" % ctrl["J"], "%.0f" % ctrl["C"], "%.0f" % ctrl["B"], "%.0f" % ctrl["w"], "%.0f" % ctrl["R"])])
    o.append("\nw = B + sum over higher-priority messages of ceil((w + J_j + tau) / T_j) x C_j; CTRL is the highest-priority ID, "
             "so w = B = %.0f us. R = J + w + C. CTRL on the bus alone (w + C) = %.0f us.\n" % (ctrl["w"], ctrl_bus))

    def part3_chains():
        c = []
        c.append(("Brake / throttle", "Pi + CTRL on bus + CAN_RX (N3) + DRIVE", 2000.0,
                  [("Pi stage (#1)", M[1]), ("CTRL on bus (w + C)", ctrl_bus), ("CAN_RX N3 R", n3["CAN_RX"]), ("DRIVE N3 R", n3["DRIVE"])]))
        c.append(("Steering", "Pi + CTRL on bus + CAN_RX (N2) + STEER + one servo period", 50000.0,
                  [("Pi stage (#1)", M[1]), ("CTRL on bus (w + C)", ctrl_bus), ("CAN_RX N2 R", n2["CAN_RX"]),
                   ("STEER R", n2["STEER"]), ("servo period", SERVO_PERIOD)]))
        c.append(("Blinker start", "Pi + BLINK on bus + CAN_RX + BLINK_R", 100000.0,
                  [("Pi stage (#1)", M[1]), ("BLINK on bus (w + C)", msg["BLINK"]["w"] + C_FRAME),
                   ("CAN_RX N3 R", n3["CAN_RX"]), ("BLINK_R R", n3["BLINK_R"])]))
        n3_path_worst = n3["CAN_RX"] + n3["BLINK_R"]
        n2_path_best = M[5] + 20
        n2_path_worst = n2["CAN_RX"] + n2["BLINK_F"]
        n3_path_best = M[2] + 20
        skew = max(n3_path_worst - n2_path_best, n2_path_worst - n3_path_best)
        c.append(("Blinker sync", "N3 receive path minus N2 receive path, worst case", 1000.0,
                  [("N3 worst (CAN_RX R + BLINK_R R)", n3_path_worst), ("N2 best (CAN_RX C + BLINK_F C)", -n2_path_best)]))
        c.append(("Error propagation", "TEST_BTN + 3 missed heartbeats (66 ms) + one HB_MON period (20 ms) + HB_MON", 100000.0,
                  [("TEST_BTN R", n2["TEST_BTN"]), ("3 missed heartbeats", MISSED_HB_US), ("one HB_MON period", HB_MON_PERIOD),
                   ("HB_MON N3 R", n3["HB_MON"])]))
        return c, skew

    chains, skew = part3_chains()
    o.append("## End-to-end chain table\n")
    o += table(["Chain", "Stages to add up", "Total", "Deadline", "Met?"],
               [(n, s, fmt(sum(v for _, v in st)), fmt(d), ok(sum(v for _, v in st) <= d)) for n, s, d, st in chains])
    o.append("")
    for n, s, d, st in chains:
        o.append("**%s:** " % n + " + ".join("%s %s" % (a, fmt(v)) for a, v in st) + " = **%s** (deadline %s)\n"
                 % (fmt(sum(v for _, v in st)), fmt(d)))

    # ---------------- Part 4
    o.append("\n# Part 4: relay case (N1 off bus B, N3 off bus A, N2 relays)\n")
    r_rows, r = node_rta(n2_tasks(relay=True))
    o.append("## Re-analysis table: N2 with RELAY\n")
    o += table(["Task", "Priority", "C (us)", "T", "D", "B (us)", "R (us)", "R <= D?"],
               [(t, p, "%.0f" % C, ("%s x%d" % (fmt(T), cnt)) if cnt > 1 else fmt(T), fmt(D) if D else "on the brake chain",
                 "%.0f" % B, "%.0f" % R, ok(D is None or R <= D)) for (t, p, C, T, D, cnt, B, R) in r_rows])
    o.append("\nCAN_RX now receives from both buses (%d frames per 20 ms); RELAY is activated by %d forwarded frames per 20 ms "
             "(A to B: %s; B to A: %s).\n" % (RX_COUNT_DUAL, len(RELAY_A_TO_B) + len(RELAY_B_TO_A),
                                              ", ".join(a for a, _ in RELAY_A_TO_B), ", ".join(a for a, _ in RELAY_B_TO_A)))

    base = sum(C_FRAME / m[2] for m in MESSAGES)
    add_a = sum(C_FRAME / t for _, t in RELAY_B_TO_A)
    add_b = sum(C_FRAME / t for _, t in RELAY_A_TO_B)
    o.append("## Bus utilization for the relay design\n")
    o.append("Base catalog load: %.2f%%. Each relayed frame adds %.0f us / 20 ms = %.2f%%.\n" % (base * 100, C_FRAME, C_FRAME / 20000 * 100))
    o += table(["Bus", "Relayed frames added", "New utilization", "<= 50%?"],
               [("A", ", ".join(a for a, _ in RELAY_B_TO_A), "%.2f%%" % ((base + add_a) * 100), ok(base + add_a <= 0.5)),
                ("B", ", ".join(a for a, _ in RELAY_A_TO_B), "%.2f%%" % ((base + add_b) * 100), ok(base + add_b <= 0.5))])
    o.append("")

    j_rel = M[1] + ctrl_bus + r["CAN_RX"] + r["RELAY"]
    jit_b = dict(jit)
    jit_b["CTRL"] = jit_b["BLINK"] = jit_b["HB_N1"] = j_rel      # relayed frames start late on bus B
    jit_b["HB_N2"] = r["HB_TX"]
    jit_b["FORCE"] = r["FORCE_TX"]
    msg_b = message_rta(jit_b)
    cb = msg_b["CTRL"]
    o.append("## Relayed CTRL on bus B\n")
    o += table(["Message", "J (us)", "C (us)", "B (us)", "w (us)", "R (us)"],
               [("0x010 CTRL, relayed", "%.0f" % cb["J"], "%.0f" % cb["C"], "%.0f" % cb["B"], "%.0f" % cb["w"], "%.0f" % cb["R"])])
    o.append("\nJ = Pi %.0f + CTRL on A %.0f + CAN_RX R (N2) %.0f + RELAY R (N2) %.0f = **%.0f us**. "
             "The relayed brake chain is this R + CAN_RX (N3) + DRIVE.\n" % (M[1], ctrl_bus, r["CAN_RX"], r["RELAY"], j_rel))

    blink_b = msg_b["BLINK"]
    brake = [("Pi + CTRL A", M[1] + ctrl_bus), ("CAN_RX N2", r["CAN_RX"]), ("RELAY", r["RELAY"]),
             ("CTRL on B (w + C)", cb["w"] + C_FRAME), ("CAN_RX N3", n3["CAN_RX"]), ("DRIVE", n3["DRIVE"])]
    steer = [("Pi + CTRL A", M[1] + ctrl_bus), ("CAN_RX N2", r["CAN_RX"]), ("STEER", r["STEER"]), ("servo period", SERVO_PERIOD)]
    blink = [("Pi + BLINK A", M[1] + msg["BLINK"]["w"] + C_FRAME), ("CAN_RX N2", r["CAN_RX"]), ("RELAY", r["RELAY"]),
             ("BLINK on B (w + C)", blink_b["w"] + C_FRAME), ("CAN_RX N3", n3["CAN_RX"]), ("BLINK_R", n3["BLINK_R"])]
    n3_path = (r["CAN_RX"] + r["RELAY"] + blink_b["w"] + C_FRAME + n3["CAN_RX"] + n3["BLINK_R"])
    n2_best = M[5] + 20
    sync = [("N3 path after the A transmission", n3_path), ("N2 best path (CAN_RX C + BLINK_F C)", -n2_best)]
    err = [("TEST_BTN R", r["TEST_BTN"]), ("3 missed heartbeats", MISSED_HB_US), ("one HB_MON period", HB_MON_PERIOD),
           ("HB_MON N3 R", n3["HB_MON"])]
    sc = [("Brake / throttle", "Pi + CTRL on A + CAN_RX (N2) + RELAY + CTRL on B + CAN_RX (N3) + DRIVE", 2000.0, brake,
           "adds the relay hop: CAN_RX N2 + RELAY + a second CTRL frame on B"),
          ("Steering", "Pi + CTRL on A + CAN_RX (N2) + STEER + one servo period", 50000.0, steer,
           "N2 hears CTRL on A directly; only N2's own R grows (RELAY interference)"),
          ("Blinker start", "Pi + BLINK on A + CAN_RX (N2) + RELAY + BLINK on B + CAN_RX (N3) + BLINK_R", 100000.0, blink,
           "N3's blinker now waits for the relay hop"),
          ("Blinker sync", "N3 receive path minus N2 receive path, worst case", 1000.0, sync,
           "N3 sees BLINK one relay hop after N2"),
          ("Error propagation", "TEST_BTN + 3 missed heartbeats (66 ms) + one HB_MON period (20 ms) + HB_MON", 100000.0, err,
           "same formula; N2's R values grew slightly")]
    o.append("## Chains in scenario (c): verdict and what changed\n")
    o += table(["Chain", "Stages to add up", "Total", "Deadline", "Met?", "What changed"],
               [(n, s, fmt(sum(v for _, v in st)), fmt(d), ok(sum(v for _, v in st) <= d), w) for n, s, d, st, w in sc])
    o.append("")
    for n, s, d, st, w in sc:
        o.append("**%s:** " % n + " + ".join("%s %s" % (a, fmt(v)) for a, v in st) + " = **%s** (deadline %s)\n"
                 % (fmt(sum(v for _, v in st)), fmt(d)))
    return "\n".join(o)


if __name__ == "__main__":
    text = build()
    print(text)
    if "--write" in sys.argv:
        path = "docs/lab3_part3_tables.md"
        with open(path, "w", encoding="utf-8") as f:
            f.write("# Lab 3 RTA tables (generated by analysis/lab3_rta.py)\n\n")
            f.write("Values marked 'assumed' are placeholders; replace them with the six measurements and rerun.\n\n")
            f.write(text + "\n")
        print("\nwrote " + path)
