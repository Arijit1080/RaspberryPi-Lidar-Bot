#!/usr/bin/env python3
"""
bot_nav.py  —  Fast obstacle avoidance for a 17 × 17 cm robot
               with live Pygame radar GUI.

KEY DIFFERENCE from a per-rotation FSM:
    Every incoming LiDAR point is screened against the front cone.  A
    short sliding-window counter (FAST_WINDOW_S) confirms a real obstacle
    within milliseconds — not the ~100 ms gap between rotations.  This is
    the single biggest fix for "the bot keeps hitting things".

States
------
CRUISE    : full speed forward (path clear)
SWERVE    : arc past an approaching obstacle (still moving forward)
PIVOT     : spin in place when fully blocked
BACKUP    : reverse on critical close obstacle (per-point trigger)

Hardware
--------
Raspberry Pi 4  +  RPLIDAR C1  +  L298N H-bridge (lgpio)
"""

import math
import time
import signal
import collections
import lgpio
import pygame
from pyrplidar import PyRPlidar

# ══════════════════════════════════════════════════════════
#   HARDWARE  (BCM pin numbers)
# ══════════════════════════════════════════════════════════
LPN_PIN              = 23
LEFT_IN1, LEFT_IN2   = 17, 27
RIGHT_IN3, RIGHT_IN4 = 22, 24
LEFT_ENA, RIGHT_ENB  = 18, 19

# ══════════════════════════════════════════════════════════
#   LIDAR
# ══════════════════════════════════════════════════════════
LIDAR_PORT   = "/dev/ttyUSB0"
LIDAR_BAUD   = 460800
LIDAR_PWM    = 660
LIDAR_WARMUP = 2.0

# ══════════════════════════════════════════════════════════
#   ROBOT GEOMETRY  (mm)  —  17 × 17 cm
# ══════════════════════════════════════════════════════════
ROBOT_HALF_W  = 85
SAFETY_PAD    = 80
LATERAL_LIMIT = ROBOT_HALF_W + SAFETY_PAD   # 165 mm

# ══════════════════════════════════════════════════════════
#   DISTANCE THRESHOLDS  (mm)
# ══════════════════════════════════════════════════════════
CRITICAL_MM = 220    # immediate reverse
STOP_MM     = 420    # stop and pivot
WARN_MM     = 750    # start swerving
MIN_DIST    = 120
MAX_DIST    = 3000

# ══════════════════════════════════════════════════════════
#   ANGULAR ZONES  (0° = forward, 90° = left, 270° = right)
# ══════════════════════════════════════════════════════════
FRONT_HALF = 25
SIDE_INNER = 25
SIDE_OUTER = 100
REAR_DEAD  = 90

# ══════════════════════════════════════════════════════════
#   SPEED  (% PWM)  —  lowered for more reaction margin
# ══════════════════════════════════════════════════════════
FULL_SPEED      = 62
BACKUP_SPEED    = 55
PIVOT_SPEED     = 60
ARC_INNER_RATIO = 0.30    # sharper arc than before (was 0.38)
SWERVE_HYSTERESIS = 1.35

# ══════════════════════════════════════════════════════════
#   FAST PER-POINT DETECTION
# ══════════════════════════════════════════════════════════
# Each individual LiDAR point in the front cone is checked.  We keep a
# sliding-time-window deque of close hits; a single noisy beam alone
# won't trigger the emergency — we require N hits within the window.
FAST_WINDOW_S       = 0.025    # 25 ms ≈ 1/4 of a rotation
FAST_CRITICAL_HITS  = 3        # 3 hits < CRITICAL_MM  → reverse NOW
FAST_STOP_HITS      = 6        # 6 hits < STOP_MM      → kick PIVOT next cycle

# ══════════════════════════════════════════════════════════
#   TIMING
# ══════════════════════════════════════════════════════════
BACKUP_SECS = 0.55

# ══════════════════════════════════════════════════════════
#   GUI
# ══════════════════════════════════════════════════════════
GUI_ENABLED  = True
GUI_W, GUI_H = 720, 720
GUI_CENTER   = (GUI_W // 2, GUI_H // 2)
GUI_MAX_MM   = 2500
GUI_SCALE    = (min(GUI_W, GUI_H) // 2 - 40) / GUI_MAX_MM

# Colors
C_BG       = (12, 14, 18)
C_GRID     = (28, 42, 32)
C_GRID_LBL = (60, 100, 60)
C_CRIT     = (255,  70,  70)
C_STOP     = (255, 170,  60)
C_WARN     = (255, 230,  80)
C_OK       = ( 80, 220,  80)
C_ROBOT    = ( 80, 160, 255)
C_WHITE    = (235, 235, 235)
C_DIM      = (160, 160, 160)
C_FRONT    = (255, 100, 100)

# ══════════════════════════════════════════════════════════
#   GPIO INIT
# ══════════════════════════════════════════════════════════
running = True
h = lgpio.gpiochip_open(0)

def _on_exit(sig, frame):
    global running
    running = False

signal.signal(signal.SIGINT,  _on_exit)
signal.signal(signal.SIGTERM, _on_exit)

for pin in [LEFT_IN1, LEFT_IN2, RIGHT_IN3, RIGHT_IN4,
            LEFT_ENA, RIGHT_ENB, LPN_PIN]:
    lgpio.gpio_claim_output(h, pin)

lgpio.gpio_write(h, LPN_PIN, 1)
time.sleep(0.1)

# ══════════════════════════════════════════════════════════
#   MOTOR PRIMITIVES
# ══════════════════════════════════════════════════════════
def _drive(l_spd, r_spd, in1, in2, in3, in4):
    lgpio.tx_pwm(h, LEFT_ENA,  1000, max(0, min(100, int(l_spd))))
    lgpio.tx_pwm(h, RIGHT_ENB, 1000, max(0, min(100, int(r_spd))))
    lgpio.gpio_write(h, LEFT_IN1,  in1)
    lgpio.gpio_write(h, LEFT_IN2,  in2)
    lgpio.gpio_write(h, RIGHT_IN3, in3)
    lgpio.gpio_write(h, RIGHT_IN4, in4)

def go_forward(spd=FULL_SPEED):    _drive(spd, spd, 1, 0, 1, 0)
def go_backward(spd=BACKUP_SPEED): _drive(spd, spd, 0, 1, 0, 1)
def pivot_left(spd=PIVOT_SPEED):   _drive(spd, spd, 0, 1, 1, 0)
def pivot_right(spd=PIVOT_SPEED):  _drive(spd, spd, 1, 0, 0, 1)
def arc_left():
    _drive(int(FULL_SPEED * ARC_INNER_RATIO), FULL_SPEED, 1, 0, 1, 0)
def arc_right():
    _drive(FULL_SPEED, int(FULL_SPEED * ARC_INNER_RATIO), 1, 0, 1, 0)
def motors_stop(): _drive(0, 0, 0, 0, 0, 0)

# ══════════════════════════════════════════════════════════
#   LIDAR INIT
# ══════════════════════════════════════════════════════════
print("[LIDAR] Connecting …")
lidar = PyRPlidar()
lidar.connect(port=LIDAR_PORT, baudrate=LIDAR_BAUD, timeout=3)
print("[LIDAR] Connected.")
lidar.set_motor_pwm(LIDAR_PWM)
time.sleep(LIDAR_WARMUP)
lidar.stop()
time.sleep(0.5)
scan_gen = lidar.start_scan()
print("[LIDAR] Streaming.")

# ══════════════════════════════════════════════════════════
#   ANGULAR HELPERS
# ══════════════════════════════════════════════════════════
def _in_front(a):  return a <= FRONT_HALF or a >= (360 - FRONT_HALF)
def _in_left(a):   return SIDE_INNER < a <= SIDE_OUTER
def _in_right(a):  return (360 - SIDE_OUTER) <= a < (360 - SIDE_INNER)
def _in_rear(a):   return (180 - REAR_DEAD) <= a <= (180 + REAR_DEAD)

# ══════════════════════════════════════════════════════════
#   PERCEPTION  — classify one 360° sweep (for direction decisions)
# ══════════════════════════════════════════════════════════
def classify(sweep):
    crit = stop = warn = 0
    L = R = 0.0
    for a, d in sweep:
        if d < MIN_DIST or d > MAX_DIST: continue
        if _in_rear(a): continue
        if _in_front(a):
            ang_fwd = min(a, 360 - a)
            lateral = d * math.sin(math.radians(ang_fwd))
            if lateral < LATERAL_LIMIT or d < STOP_MM:
                if d < CRITICAL_MM: crit += 1
                if d < STOP_MM:     stop += 1
                if d < WARN_MM:     warn += 1
        elif _in_left(a):  L += d
        elif _in_right(a): R += d
    return {"critical": crit, "stop": stop, "warn": warn, "left": L, "right": R}

# ══════════════════════════════════════════════════════════
#   GUI  — Pygame radar
# ══════════════════════════════════════════════════════════
screen = None
font_sm = font_md = font_lg = None
if GUI_ENABLED:
    try:
        pygame.init()
        screen = pygame.display.set_mode((GUI_W, GUI_H))
        pygame.display.set_caption("17 × 17 NavBot — Radar")
        font_sm = pygame.font.SysFont("Arial", 14)
        font_md = pygame.font.SysFont("Arial", 18, bold=True)
        font_lg = pygame.font.SysFont("Arial", 26, bold=True)
    except Exception as exc:
        print(f"[GUI] disabled — pygame init failed: {exc}")
        screen = None

def _polar_to_screen(angle_deg, dist_mm):
    """0° forward = up; 90° = left of screen; 270° = right of screen."""
    rad = math.radians(angle_deg)
    x = GUI_CENTER[0] - int(dist_mm * GUI_SCALE * math.sin(rad))
    y = GUI_CENTER[1] - int(dist_mm * GUI_SCALE * math.cos(rad))
    return x, y

def render(sweep, state, sc, swerve_dir, pivot_dir, fast_crit_n, fast_stop_n):
    if not screen:
        return True
    for e in pygame.event.get():
        if e.type == pygame.QUIT:
            return False
        if e.type == pygame.KEYDOWN and e.key == pygame.K_ESCAPE:
            return False

    screen.fill(C_BG)

    # Distance rings
    for r_mm in (500, 1000, 1500, 2000):
        r = int(r_mm * GUI_SCALE)
        pygame.draw.circle(screen, C_GRID, GUI_CENTER, r, 1)
        screen.blit(font_sm.render(f"{r_mm}mm", True, C_GRID_LBL),
                    (GUI_CENTER[0] + r + 4, GUI_CENTER[1] - 8))

    # Threshold rings (colored)
    for r_mm, color in ((WARN_MM, C_WARN), (STOP_MM, C_STOP), (CRITICAL_MM, C_CRIT)):
        r = int(r_mm * GUI_SCALE)
        pygame.draw.circle(screen, color, GUI_CENTER, r, 1)

    # Front cone arc
    cone_r = int(WARN_MM * GUI_SCALE)
    rect = pygame.Rect(GUI_CENTER[0] - cone_r, GUI_CENTER[1] - cone_r,
                       cone_r * 2, cone_r * 2)
    # pygame arc: 0 rad = +x axis, CCW positive
    # our forward = -y axis = pi/2 rad; cone is ±FRONT_HALF around that
    pygame.draw.arc(screen, C_FRONT, rect,
                    math.radians(90 - FRONT_HALF),
                    math.radians(90 + FRONT_HALF), 2)

    # Points
    for a, d in sweep:
        if d < MIN_DIST or d > GUI_MAX_MM:
            continue
        x, y = _polar_to_screen(a, d)
        if d < CRITICAL_MM:   col = C_CRIT
        elif d < STOP_MM:     col = C_STOP
        elif d < WARN_MM:     col = C_WARN
        else:                 col = C_OK
        pygame.draw.circle(screen, col, (x, y), 2)

    # Robot box
    hw_px = max(6, int(ROBOT_HALF_W * GUI_SCALE))
    pygame.draw.rect(screen, C_ROBOT,
                     (GUI_CENTER[0] - hw_px, GUI_CENTER[1] - hw_px,
                      hw_px * 2, hw_px * 2), border_radius=3)
    # Forward arrow
    pygame.draw.polygon(screen, C_WHITE,
                        [(GUI_CENTER[0], GUI_CENTER[1] - hw_px - 10),
                         (GUI_CENTER[0] - 6, GUI_CENTER[1] - hw_px),
                         (GUI_CENTER[0] + 6, GUI_CENTER[1] - hw_px)])

    # State badge (color-coded)
    state_col = {
        "CRUISE": C_OK, "SWERVE": C_WARN,
        "PIVOT ": C_STOP, "BACKUP": C_CRIT,
    }.get(state, C_WHITE)
    screen.blit(font_lg.render(state, True, state_col), (12, 10))

    dir_str = (f"  ◀ L" if swerve_dir == "L" or pivot_dir == "L"
               else f"  ▶ R" if swerve_dir == "R" or pivot_dir == "R"
               else "")
    if dir_str:
        screen.blit(font_md.render(dir_str, True, state_col), (130, 16))

    # Stats
    lines = [
        f"crit={sc['critical']:2d}  stop={sc['stop']:2d}  warn={sc['warn']:2d}",
        f"L={sc['left']:7.0f} mm   R={sc['right']:7.0f} mm",
        f"fast: crit-hits={fast_crit_n} stop-hits={fast_stop_n}",
    ]
    for i, line in enumerate(lines):
        screen.blit(font_sm.render(line, True, C_DIM),
                    (12, GUI_H - 56 + i * 16))

    # Legend in top-right
    legend = [
        ("< CRIT (220mm)", C_CRIT),
        ("< STOP (420mm)", C_STOP),
        ("< WARN (750mm)", C_WARN),
        ("> WARN",         C_OK),
    ]
    for i, (lbl, c) in enumerate(legend):
        y = 12 + i * 18
        pygame.draw.circle(screen, c, (GUI_W - 138, y + 7), 4)
        screen.blit(font_sm.render(lbl, True, C_DIM), (GUI_W - 128, y))

    pygame.display.flip()
    return True

# ══════════════════════════════════════════════════════════
#   NAVIGATION  —  per-point fast detection + per-rotation FSM
# ══════════════════════════════════════════════════════════
CRUISE, SWERVE, PIVOT, BACKUP = "CRUISE", "SWERVE", "PIVOT ", "BACKUP"

state         = CRUISE
swerve_dir    = None
pivot_dir     = None
backup_until  = 0.0
force_pivot   = False                 # set by fast STOP-hit threshold

# Fast-detection sliding windows
fast_crit = collections.deque()
fast_stop = collections.deque()

go_forward()
print("─" * 58)
print("  17 × 17 cm NavBot  —  fast per-point detection + GUI")
print("─" * 58)
print(f"  CRITICAL < {CRITICAL_MM}mm  STOP < {STOP_MM}mm  WARN < {WARN_MM}mm")
print(f"  FRONT ±{FRONT_HALF}°   speed={FULL_SPEED}%   fast-window={FAST_WINDOW_S*1000:.0f}ms")
print("─" * 58)

sweep    = []
prev_ang = None

try:
    for scan in scan_gen():
        if not running:
            break

        d = scan.distance
        a = scan.angle
        now = time.time()

        # ── PER-POINT FAST EMERGENCY CHECK ─────────────────────────────
        # Every measurement is screened against the front cone.  No
        # waiting for a rotation boundary.  ~1 ms reaction vs ~100 ms.
        if d > MIN_DIST and _in_front(a):
            if d < CRITICAL_MM:
                fast_crit.append(now)
            if d < STOP_MM:
                fast_stop.append(now)

        # Prune both windows
        cutoff = now - FAST_WINDOW_S
        while fast_crit and fast_crit[0] < cutoff:
            fast_crit.popleft()
        while fast_stop and fast_stop[0] < cutoff:
            fast_stop.popleft()

        fast_crit_n = len(fast_crit)
        fast_stop_n = len(fast_stop)

        # Immediate emergency reverse — runs every single point
        if fast_crit_n >= FAST_CRITICAL_HITS:
            if state != BACKUP:
                print(f"\n[BACKUP-FAST] {fast_crit_n} hits < {CRITICAL_MM}mm "
                      f"within {FAST_WINDOW_S*1000:.0f}ms — reversing")
                state        = BACKUP
                backup_until = now + BACKUP_SECS
            go_backward()
            # don't continue — we still need to accumulate the point and
            # potentially detect rotation boundary for GUI refresh

        # Fast hint: many sub-STOP hits even without critical → pivot
        if fast_stop_n >= FAST_STOP_HITS and state not in (BACKUP, PIVOT):
            force_pivot = True

        # ── accumulate for full-rotation analysis ──────────────────────
        if MIN_DIST < d < MAX_DIST:
            sweep.append((a % 360, d))

        # ── rotation boundary → run full FSM + render ──────────────────
        if prev_ang is not None and a < prev_ang:
            sc = classify(sweep)
            L, R = sc["left"], sc["right"]

            # ── BACKUP timer (fast or slow trigger) ────────────────────
            if state == BACKUP and now < backup_until:
                go_backward()
            elif state == BACKUP and now >= backup_until:
                state = CRUISE
                fast_crit.clear()
                # falls through to re-evaluate

            # ── PIVOT (full block OR fast stop-hit kick) ───────────────
            if state != BACKUP and (sc["stop"] > 0 or force_pivot):
                if state != PIVOT:
                    pivot_dir = "L" if L >= R else "R"
                    why = "fast" if force_pivot and sc["stop"] == 0 else "blocked"
                    print(f"\n[PIVOT {pivot_dir}] {why}  stop_pts={sc['stop']}  "
                          f"L={L:.0f}  R={R:.0f}")
                    state = PIVOT
                force_pivot = False
                if pivot_dir == "L": pivot_left()
                else:                pivot_right()

            # ── SWERVE (approaching) ───────────────────────────────────
            elif state != BACKUP and sc["warn"] > 0:
                if state != SWERVE:
                    chosen = "L" if L >= R else "R"
                else:
                    if swerve_dir == "L" and R > L * SWERVE_HYSTERESIS:
                        chosen = "R"
                    elif swerve_dir == "R" and L > R * SWERVE_HYSTERESIS:
                        chosen = "L"
                    else:
                        chosen = swerve_dir
                if state != SWERVE or swerve_dir != chosen:
                    print(f"\n[SWERVE {chosen}] warn_pts={sc['warn']}  "
                          f"L={L:.0f}  R={R:.0f}")
                    state      = SWERVE
                    swerve_dir = chosen
                if swerve_dir == "L": arc_left()
                else:                 arc_right()

            # ── CRUISE ─────────────────────────────────────────────────
            elif state != BACKUP:
                if state != CRUISE:
                    print(f"\n[CRUISE] clear  L={L:.0f}  R={R:.0f}")
                    state      = CRUISE
                    swerve_dir = None
                    pivot_dir  = None
                go_forward()

            # ── GUI refresh once per rotation ──────────────────────────
            if not render(sweep, state, sc, swerve_dir, pivot_dir,
                          fast_crit_n, fast_stop_n):
                running = False

            sweep.clear()

            # ── tiny console heartbeat (one line, overwrites) ─────────
            tag = (f"CRIT={sc['critical']}" if sc["critical"] else
                   f"STOP={sc['stop']}"     if sc["stop"]     else
                   f"WARN={sc['warn']}"     if sc["warn"]     else "CLEAR     ")
            print(f"  {state} │ {tag:<12}│ "
                  f"fc={fast_crit_n} fs={fast_stop_n} │ "
                  f"L={L:6.0f}  R={R:6.0f}", end="\r", flush=True)

        prev_ang = a

except Exception as exc:
    print(f"\n[NAV] Exception: {exc}")
    import traceback
    traceback.print_exc()

finally:
    motors_stop()
    try:
        lidar.stop()
        lidar.set_motor_pwm(0)
        lidar.disconnect()
    except Exception:
        pass
    lgpio.gpiochip_close(h)
    if screen:
        pygame.quit()
    print("\n[NAV] Shutdown complete.")
