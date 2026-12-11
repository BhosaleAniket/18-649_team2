from PIL import Image, ImageDraw, ImageFont
import math

W, H = 3000, 2880
img = Image.new("RGB", (W, H), "white")
d = ImageDraw.Draw(img)
F, FB = "C:/Windows/Fonts/arial.ttf", "C:/Windows/Fonts/arialbd.ttf"
f_title = ImageFont.truetype(FB, 40)
f_h = ImageFont.truetype(FB, 25)
f_b = ImageFont.truetype(F, 23)
f_s = ImageFont.truetype(F, 21)
f_sb = ImageFont.truetype(FB, 22)

DARK = "#1F2937"
GRAY = "#8A9099"
RED, BLUE, GREEN, PURPLE = "#C62828", "#1565C0", "#2E7D32", "#6A1B9A"
FILL = {"N1": "#DCE9F7", "N2": "#E2F0D9", "N3": "#FCE4D6"}
X = {"N1": 520, "N2": 1500, "N3": 2480}
BW, BH = 600, 84
boxes = {}


def tb(key, node, y, lines, fill=None, w=BW, h=BH, dx=0, border=DARK):
    cx = X[node] + dx
    x1, y1, x2, y2 = cx - w // 2, y - h // 2, cx + w // 2, y + h // 2
    d.rounded_rectangle((x1, y1, x2, y2), radius=14, fill=fill or FILL[node], outline=border, width=3)
    n = len(lines)
    lh = [30 if i == 0 else 27 for i in range(n)]
    ty = y - sum(lh) / 2
    for i, ln in enumerate(lines):
        fnt = f_sb if i == 0 else f_s
        bb = d.textbbox((0, 0), ln, font=fnt)
        d.text((cx - (bb[2] - bb[0]) / 2, ty), ln, font=fnt, fill=DARK)
        ty += lh[i]
    boxes[key] = (cx, y, w, h)


def pt(key, side, off=0):
    cx, cy, w, h = boxes[key]
    if side == "top":
        return (cx + off, cy - h // 2)
    if side == "bottom":
        return (cx + off, cy + h // 2)
    if side == "left":
        return (cx - w // 2, cy + off)
    return (cx + w // 2, cy + off)


def dashed(p1, p2, color, width, dash=18, gap=12):
    dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    ux, uy = (p2[0] - p1[0]) / dist, (p2[1] - p1[1]) / dist
    t = 0
    while t < dist:
        a = (p1[0] + ux * t, p1[1] + uy * t)
        b = (p1[0] + ux * min(t + dash, dist), p1[1] + uy * min(t + dash, dist))
        d.line((a, b), fill=color, width=width)
        t += dash + gap


def head(p1, p2, color, size=26):
    ang = math.atan2(p2[1] - p1[1], p2[0] - p1[0])
    pts = [p2, (p2[0] - size * math.cos(ang - 0.42), p2[1] - size * math.sin(ang - 0.42)),
           (p2[0] - size * math.cos(ang + 0.42), p2[1] - size * math.sin(ang + 0.42))]
    d.polygon(pts, fill=color)


def edge(p1, p2, color=GRAY, width=4, dash=False):
    if dash:
        dashed(p1, p2, color, width)
    else:
        d.line((p1, p2), fill=color, width=width)
    head(p1, p2, color, size=18 + width)


def label(x, y, lines, color=DARK, anchor="la", font=None):
    font = font or f_s
    for i, ln in enumerate(lines):
        d.text((x, y + i * 26), ln, font=font, fill=color, anchor=anchor)


def arrow_label(p1, p2, t, text, color):
    x, y = p1[0] + (p2[0] - p1[0]) * t, p1[1] + (p2[1] - p1[1]) * t
    bb = d.textbbox((x, y), text, font=f_sb, anchor="mm")
    d.rounded_rectangle((bb[0] - 6, bb[1] - 3, bb[2] + 6, bb[3] + 3), radius=8, fill="white", outline=color, width=2)
    d.text((x, y), text, font=f_sb, fill=color, anchor="mm")


def poly_edge(pts, color, width, dash=False):
    for a, b in zip(pts[:-2], pts[1:-1]):
        if dash:
            dashed(a, b, color, width)
        else:
            d.line((a, b), fill=color, width=width)
    edge(pts[-2], pts[-1], color, width, dash)


# ----------------------------------------------------------- title + lifelines
d.text((60, 20), "Lab 3 task communication graph: template task set, one 20 ms cycle (order matters, time is not to scale)",
       font=f_title, fill=DARK)
for n, title in (("N1", ["N1 cockpit (Raspberry Pi 4)", "SocketCAN can0 + can1"]),
                 ("N2", ["N2 steering (STM32 #1)", "Zephyr, MCP2515 A + B"]),
                 ("N3", ["N3 drivetrain (STM32 #2)", "Zephyr, MCP2515 A + B"])):
    tb(n + "_hdr", n, 150, title, fill="white", w=620, h=96)
    dashed((X[n], 200), (X[n], H - 70), "#C7CBD1", 3, dash=10, gap=14)

# ----------------------------------------------------------- S1 CTRL: brake/throttle + steering
tb("udp", "N1", 290, ["UDP_RX", "event (socket), 20 ms"])
tb("ctrl", "N1", 430, ["CTRL_TX", "event, 20 ms, budget <= 0.5 ms"])
tb("rx2", "N2", 580, ["CAN_RX_A / CAN_RX_B", "ISR + driver thread, deadline 0.3 ms"])
tb("rx3", "N3", 580, ["CAN_RX_A / CAN_RX_B", "ISR + driver thread, deadline 0.3 ms"])
tb("steer", "N2", 730, ["STEER", "on CTRL, 20 ms, 50 ms end to end, local 1 ms"])
tb("drive", "N3", 730, ["DRIVE", "on CTRL, 20 ms, 2 ms end to end, local 0.5 ms"])
tb("pid", "N3", 880, ["PID", "timer, 10 ms, deadline 10 ms"])

# UDP_RX -> CTRL_TX (shared by brake and steering chains)
a, b = pt("udp", "bottom"), pt("ctrl", "top")
d.line((a, b), fill=RED, width=14)
d.line((a[0] + 4, a[1], b[0] + 4, b[1]), fill=BLUE, width=6)
head(a, b, RED, 30)
# CTRL_TX -> CAN_RX (0x010)
edge(pt("ctrl", "bottom", -170), pt("rx2", "top", -170), BLUE, 12)
edge(pt("ctrl", "bottom", 170), pt("rx3", "top", -170), RED, 12)
label(470, 528, ["0x010 CTRL (to N2)", "20 ms, sent on bus A and B"], BLUE, font=f_sb)
label(1880, 548, ["0x010 CTRL (to N3)", "20 ms, sent on bus A and B"], RED, font=f_sb)
# in-node dispatch
edge(pt("rx2", "bottom"), pt("steer", "top"), BLUE, 12)
edge(pt("rx3", "bottom"), pt("drive", "top"), RED, 12)
edge(pt("drive", "bottom"), pt("pid", "top"), GRAY, 4)
label(2500, 810, ["shared target"], GRAY, font=f_s)
label(1500, 790, ["servo PWM (SRV) within 50 ms (R2.3)"], BLUE, anchor="ma", font=f_sb)
label(2480, 940, ["DRIVE output: PWM_SET / PWM_OUT / DIR_A within 2 ms of UDP_RX (R2.1, R2.2)"], RED, anchor="ma", font=f_sb)

# Part 4: RELAY thread on N2 (case: N1 off bus B, N3 off bus A)
tb("relay", "N2", 735, ["RELAY (Part 4)", "own thread on N2, after CAN_RX"], w=340, h=100, dx=490, border=RED)
edge((1740, pt("rx2", "bottom")[1]), (1860, pt("relay", "top")[1]), RED, 6, dash=True)
edge((2000, pt("relay", "top")[1]), (2260, pt("rx3", "bottom")[1]), RED, 6, dash=True)
label(1990, 800, ["Part 4 relay, A to B: 0x010, 0x200, 0x100", "B to A: 0x102, 0x020",
                  "flagged copies are not re-relayed"], RED, anchor="ma", font=f_s)
label(1990, 598, ["0x010 relayed onto B"], RED, anchor="ma", font=f_s)

# ----------------------------------------------------------- S2 BLINK
tb("btx", "N1", 1080, ["BLINK_TX", "event + 500 ms timer, min 20 ms"])
tb("brx2", "N2", 1230, ["CAN_RX_A / CAN_RX_B", "ISR + driver thread, deadline 0.3 ms"])
tb("brx3", "N3", 1230, ["CAN_RX_A / CAN_RX_B", "ISR + driver thread, deadline 0.3 ms"])
tb("bf", "N2", 1380, ["BLINK_F", "on BLINK, within 0.5 ms of reception"])
tb("br", "N3", 1380, ["BLINK_R", "on BLINK, within 0.5 ms of reception"])
ul, bl = pt("udp", "left"), pt("btx", "left")
poly_edge([ul, (150, ul[1]), (150, bl[1]), bl], GREEN, 12)
label(170, 700, ["latest button +", "wheel state", "(shared variable)"], GREEN, font=f_s)
edge(pt("btx", "bottom", -170), pt("brx2", "top", -170), GREEN, 12)
edge(pt("btx", "bottom", 170), pt("brx3", "top", -170), GREEN, 12)
label(430, 1178, ["0x200 BLINK (to N2 and N3)", "on change + every 500 ms, min 20 ms"], GREEN, font=f_sb)
edge(pt("brx2", "bottom"), pt("bf", "top"), GREEN, 12)
edge(pt("brx3", "bottom"), pt("br", "top"), GREEN, 12)
label(1500, 1440, ["FL edge"], GREEN, anchor="ma", font=f_sb)
label(2480, 1440, ["RL edge"], GREEN, anchor="ma", font=f_sb)
label(1990, 1470, ["FL and RL edges within 1 ms of each other (R2.4);", "first edge within 100 ms of UDP_RX"],
      GREEN, anchor="ma", font=f_sb)

# ----------------------------------------------------------- S3 heartbeats
tb("hb1", "N1", 1610, ["HB_TX", "timer, 20 ms"], w=380)
tb("hb2", "N2", 1610, ["HB_TX", "timer, 20 ms"], w=480)
tb("hb3", "N3", 1610, ["HB_TX", "timer, 20 ms"], w=480)
tb("hrx1", "N1", 1770, ["HB_MON / FORCE_RX", "socket + timer, 20 ms"], w=500)
tb("hrx2", "N2", 1770, ["CAN_RX_A / CAN_RX_B  then HB_MON", "timer, 20 ms, drives DEG LEDs"], w=620)
tb("hrx3", "N3", 1770, ["CAN_RX_A / CAN_RX_B  then HB_MON", "timer, 20 ms, drives DEG LEDs"], w=620)
# 0x100 from N1 to N2 and N3
HB1, HB2, HB3 = "#2F5F9E", "#3C8A2E", "#C2571A"
hb_edges = [
    (pt("hb1", "bottom", -80), pt("hrx2", "top", -260), HB1, 0.30, "0x100"),
    (pt("hb1", "bottom", 80), pt("hrx3", "top", -260), HB1, 0.80, "0x100"),
    (pt("hb2", "bottom", -120), pt("hrx1", "top", 120), HB2, 0.35, "0x101"),
    (pt("hb2", "bottom", 120), pt("hrx3", "top", -110), HB2, 0.85, "0x101"),
    (pt("hb3", "bottom", -150), pt("hrx1", "top", 200), HB3, 0.62, "0x102"),
    (pt("hb3", "bottom", -60), pt("hrx2", "top", 150), HB3, 0.15, "0x102"),
]
for p1, p2, c, t, txt in hb_edges:
    edge(p1, p2, c, 5)
for p1, p2, c, t, txt in hb_edges:
    arrow_label(p1, p2, t, txt, c)
label(520, 1518, ["HB_N1, 20 ms, to N2 and N3"], HB1, anchor="ma", font=f_sb)
label(1500, 1518, ["HB_N2, 20 ms, to N1 and N3"], HB2, anchor="ma", font=f_sb)
label(2480, 1518, ["HB_N3, 20 ms, to N1 and N2"], HB3, anchor="ma", font=f_sb)
label(2480, 1830, ["three missed heartbeats on both buses = failed zone;", "missed on one bus only = that bus degraded"],
      GRAY, anchor="ma", font=f_s)

# ----------------------------------------------------------- S4 FORCE
tb("ftx", "N2", 1960, ["FORCE_TX", "timer, 50 ms"], w=520)
tb("frx", "N1", 2090, ["FORCE_RX", "socket + timer, 50 ms (FORCE period)"], w=520)
edge(pt("ftx", "left", 0), pt("frx", "top", 150), GRAY, 4)
label(620, 1935, ["0x300 FORCE, 50 ms"], DARK, font=f_sb)
label(520, 2150, ["UDP force byte to proxy"], GRAY, anchor="ma", font=f_s)

# ----------------------------------------------------------- S5 error propagation
ER_Y = 2720
tb("tb2", "N2", 2240, ["TEST_BTN", "GPIO ISR + debounce, 50 ms, 10 ms local"], w=600)
tb("tb3", "N3", 2240, ["TEST_BTN", "GPIO ISR + debounce, 50 ms, 10 ms local"], w=600)
tb("cb1", "N1", 2240, ["COCKPIT_BTN (optional)", "UDP_RX button byte -> system error"], w=560)
tb("hm1", "N1", 2400, ["HB_MON: 3 missed", "timer, 20 ms"], w=500)
tb("hm3", "N3", 2400, ["CAN_RX_A / CAN_RX_B  then HB_MON", "3 missed, timer, 20 ms"], w=620)
tb("ft2", "N2", 2400, ["local fail: ERR high", "HB_TX N2 stops, FAULT_TX"], w=520)
tb("frx3", "N3", 2550, ["CAN_RX_A / CAN_RX_B", "ISR + driver thread, deadline 0.3 ms"])
tb("er1", "N1", ER_Y, ["system error state"], w=420, h=70)
tb("er2", "N2", ER_Y, ["ERR: hazards + brake"], w=420, h=70)
tb("er3", "N3", ER_Y, ["ERR: DRIVE brake, BLINK_R hazard"], w=560, h=70)
# test button -> local fail
edge(pt("tb2", "bottom"), pt("ft2", "top"), PURPLE, 10)
# cockpit button -> system error (optional, R2.5 step 9)
cl, el = pt("cb1", "left"), pt("er1", "left")
poly_edge([cl, (110, cl[1]), (110, el[1]), el], PURPLE, 6, dash=True)
# HB_N2 stops: dashed edges to the monitors (backup path)
edge(pt("ft2", "left", 0), pt("hm1", "right", 0), PURPLE, 8, dash=True)
edge(pt("ft2", "right", 0), pt("hm3", "left", 0), PURPLE, 8, dash=True)
label(1000, 2308, ["0x101 HB_N2 stops", "backup: 3 misses, 60-80 ms"], PURPLE, anchor="ma", font=f_sb)
label(1990, 2308, ["0x101 HB_N2 stops", "backup: 3 misses, 60-80 ms"], PURPLE, anchor="ma", font=f_sb)
# monitors -> error
edge(pt("hm1", "bottom"), pt("er1", "top"), PURPLE, 10)
edge(pt("hm3", "bottom"), pt("frx3", "top", 0), PURPLE, 10)
edge(pt("frx3", "bottom"), pt("er3", "top"), PURPLE, 10)
edge(pt("ft2", "bottom"), pt("er2", "top"), PURPLE, 10)
# FAULT (primary path): N2 -> N1 (socket read, no CAN_RX on the Pi), N2 -> N3 through CAN_RX
edge((1300, 2444), (680, ER_Y - 35), PURPLE, 6)
edge((1700, 2444), (2330, pt("frx3", "top")[1]), PURPLE, 6)
arrow_label((1300, 2444), (680, ER_Y - 35), 0.55, "0x020", PURPLE)
arrow_label((1700, 2444), (2330, pt("frx3", "top")[1]), 0.5, "0x020", PURPLE)
label(1540, 2490, ["FAULT: primary path, a few ms,", "min interval 20 ms"], PURPLE, anchor="la", font=f_sb)
label(2480, 2300, ["same chain with N3 as the failing node"], GRAY, anchor="ma", font=f_s)
label(1500, 2790, ["error chain: local fail within 10 ms; zones in error within 100 ms of the press (R2.5).",
                   "FAULT normally meets the 100 ms deadline; three missed heartbeats are the backup if FAULT is lost."],
      PURPLE, anchor="ma", font=f_sb)

# ----------------------------------------------------------- legend
lx = 1900
d.rounded_rectangle((lx, 215, 2960, 525), radius=14, fill="white", outline=DARK, width=3)
items = [(RED, "brake / throttle: UDP_RX to DIR_A / PWM_SET, 2 ms"),
         (BLUE, "steering: UDP_RX to servo PWM, 50 ms"),
         (GREEN, "blinker: start 100 ms, FL / RL edges within 1 ms"),
         (PURPLE, "error propagation: press to hazards + brake, 100 ms")]
for i, (c, t) in enumerate(items):
    cy = 230 + i * 30
    d.line((lx + 15, cy + 12, lx + 65, cy + 12), fill=c, width=10)
    d.text((lx + 80, cy), t, font=f_s, fill=DARK)
d.text((lx + 15, 355), "Labeled 0x... = CAN frame, sent on bus A and bus B; the receiver", font=f_s, fill=DARK)
d.text((lx + 15, 382), "keeps the first copy by (ID, seq). Unlabeled arrow = in-node", font=f_s, fill=DARK)
d.text((lx + 15, 409), "semaphore, queue or shared variable. FAULT (0x020) is event-driven.", font=f_s, fill=DARK)
d.text((lx + 15, 436), "Repeated boxes are the same task at a later point in the cycle.", font=f_s, fill=DARK)
d.text((lx + 15, 463), "HB arrows (0x100 / 0x101 / 0x102) take the colour of the sending node.", font=f_s, fill=DARK)
d.text((lx + 15, 490), "Every arrow into an STM32 passes through its CAN_RX; the Pi reads sockets.", font=f_s, fill=DARK)

img.save("task_graph_new.png")
print("saved", img.size)
