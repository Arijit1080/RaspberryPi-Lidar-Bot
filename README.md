# RaspberryPi-Lidar-Bot

![banner](docs/banner.png)

A small (17 × 17 cm) autonomous obstacle-avoidance robot built on a Raspberry Pi 5 with an RPLIDAR C1 360° scanner and an L298N motor driver. Every single LiDAR point is screened against a front cone, so reaction time is on the order of a millisecond instead of waiting for a full rotation (~100 ms) — the bot doesn't keep bumping into things.

A live Pygame radar GUI shows points, threshold rings, and the current navigation state in real time.

## Overview

The control loop runs four states:

| State    | Behavior                                              |
| -------- | ----------------------------------------------------- |
| `CRUISE` | Full speed forward — path is clear                    |
| `SWERVE` | Arc past an approaching obstacle while still moving  |
| `PIVOT`  | Spin in place when fully blocked                      |
| `BACKUP` | Reverse on a critically close obstacle                |

Two detection layers run in parallel:

- **Per-point fast check** — every incoming LiDAR sample inside the front cone is screened. A short sliding-window deque counts close hits; `FAST_CRITICAL_HITS` hits inside `FAST_WINDOW_S` trigger an immediate reverse.
- **Per-rotation FSM** — once per 360° sweep, points are classified into critical / stop / warn buckets and into left/right openness, which picks the swerve or pivot direction.

## Hardware

- Raspberry Pi 5
- RPLIDAR C1 DTOF (USB, 460800 baud)
- L298N H-bridge motor driver
- 4 × 200 rpm 12 V DC motors
- 12 V Li-ion battery pack (3S)
- 30 W 10 A DC-DC buck converter — **calibrate to 5.0 V output before connecting to the Pi**
- DPDT power switch
- USB-C cable (battery → Pi power input)

## Wiring

![wiring](docs/wiring.png)

Two notes from the diagram that bite if you skip them:

1. **Calibrate the buck converter to 5.0 V before plugging it into the Pi.** Higher voltages will damage the Pi 5.
2. **Remove the ENA and ENB jumpers on the L298N.** The code drives PWM on `GPIO 18` (ENA) and `GPIO 19` (ENB); leaving the jumpers in place forces full speed and disables speed control.

### GPIO pin map (BCM)

| Function          | Pin (BCM) |
| ----------------- | --------- |
| LIDAR motor `LPN` | 23        |
| Left motor IN1    | 17        |
| Left motor IN2    | 27        |
| Right motor IN3   | 22        |
| Right motor IN4   | 24        |
| Left ENA (PWM)    | 18        |
| Right ENB (PWM)   | 19        |

The RPLIDAR connects over USB and is expected at `/dev/ttyUSB0`.

## Install

On a fresh Raspberry Pi OS (Bookworm) image:

```bash
sudo apt update
sudo apt install -y python3-pip python3-pygame python3-lgpio
pip3 install pyrplidar --break-system-packages
```

Add your user to the `dialout` group so the LIDAR USB port is accessible without sudo, then log out and back in:

```bash
sudo usermod -aG dialout $USER
```

## Run

```bash
git clone https://github.com/<your-username>/RaspberryPi-Lidar-Bot.git
cd RaspberryPi-Lidar-Bot
python3 rpiLidarBot.py
```

The Pygame radar window opens once the LIDAR finishes its warm-up (~2 s). Press `Esc` or close the window to stop the bot cleanly — the script restores motor and LIDAR state in its `finally` block.

If you're running headless, set `GUI_ENABLED = False` near the top of `rpiLidarBot.py`.

## Tuning

The most useful knobs are grouped at the top of `rpiLidarBot.py`:

| Constant             | Default | What it controls                                             |
| -------------------- | ------- | ------------------------------------------------------------ |
| `CRITICAL_MM`        | 220     | Trigger an immediate reverse below this distance             |
| `STOP_MM`            | 420     | Stop and pivot below this distance                           |
| `WARN_MM`            | 750     | Start swerving below this distance                           |
| `FRONT_HALF`         | 25°     | Half-angle of the front cone used for obstacle detection     |
| `FULL_SPEED`         | 62      | Forward PWM duty (%)                                         |
| `PIVOT_SPEED`        | 60      | In-place spin PWM duty (%)                                   |
| `ARC_INNER_RATIO`    | 0.30    | Inner-wheel slowdown during a swerve (lower = sharper arc)   |
| `FAST_WINDOW_S`      | 0.025   | Sliding-window length for per-point detection (seconds)      |
| `FAST_CRITICAL_HITS` | 3       | Close hits inside the window that force an immediate reverse |
| `FAST_STOP_HITS`     | 6       | Sub-`STOP_MM` hits inside the window that kick a pivot       |

If the bot is too twitchy in cluttered rooms, raise `FAST_CRITICAL_HITS` or shrink `FRONT_HALF`. If it cuts corners and clips obstacles, drop `FULL_SPEED` or raise `SAFETY_PAD`.
