<div align="center">

# 🚁 Autonomous Medical Delivery Drone

**An X-frame quadcopter that autonomously picks up, transports, and drops medical payloads — planning its own obstacle-free route along the way.**

Built for the **SAEISS Autonomous Drone Development Challenge (ADDC) 2025**
Team GSRACERS · ID `ADDC2025058` · Shri G.S. Institute of Technology and Science, Indore

![Python](https://img.shields.io/badge/python-3.10+-blue)
![Platform](https://img.shields.io/badge/flight--controller-Pixhawk%202.4.8-orange)
![Framework](https://img.shields.io/badge/firmware-PX4%20%2F%20ArduPilot-lightgrey)
![License](https://img.shields.io/badge/license-MIT-green)
![Tests](https://img.shields.io/badge/tests-passing-brightgreen)

</div>

---

## Overview

This repository is the **software half** of the drone project — the flight
report itself covers the mechanical and electrical design, and this codebase
implements what runs on top of it:

- 🧠 **Companion-computer software** for the Raspberry Pi — camera trigger, QR
  decoding, telemetry relay, and the servo payload-drop.
- 🗺️ **APF-RRT path planner** — obstacle-avoiding navigation combining a
  Rapidly-Exploring Random Tree with an Artificial Potential Field.
- 📊 **Performance model** — reproduces the report's thrust, power, and
  endurance calculations exactly.
- ⚙️ **Flight-controller configuration** — PID gains, geofence, and a ready-to-import mission.

> **Provenance & disclaimer.** The Pi camera-trigger and servo-drop code are
> taken directly from the design report. The APF-RRT planner is implemented from
> the report's pseudocode. The PID gains and a few config values are sensible
> defaults where the report names a parameter but doesn't publish a tuned value.
> Everything hardware-facing is a **flash-and-tune starting point, not
> flight-certified code.** Test on the bench before you fly.

---

## The drone at a glance

| Subsystem | Selection | Why |
|-----------|-----------|-----|
| Configuration | Quadcopter | Best balance of lift, efficiency, and cost |
| Frame | X-frame, carbon-fiber arms | Lowest drag constant (Kd ≈ 0.1033 kg/m in X/Y) |
| Flight controller | Pixhawk 2.4.8 (PX4/ArduPilot) | Integrated IMU · GPS · telemetry |
| Companion computer | Raspberry Pi 4B (8 GB) | Onboard vision + mission logic |
| Motors ×4 | DYS 2200 KV BLDC | 1130 gf max thrust each |
| Propeller | APC 6×4.2 triblade | Best thrust/efficiency on the bench |
| Battery | 3S 4500 mAh 35C LiPo | ≈ 8.6 min hover / 6.2 min full-throttle |
| End effector | 3-jaw TPU fin-ray soft gripper | Grips unsymmetrical objects gently |

**All-up weight ≈ 1700 g · target thrust-to-weight 2:1 · wheelbase 670 mm**

---

## Mission flow

```
        ┌─────────┐
        │  START  │
        └────┬────┘
             ▼
   power-on & system check
             ▼
     takeoff & stabilize
             ▼
  ┌──────────────────────────┐        ArduPilot flies the GPS waypoints
  │  navigate GPS waypoints  │◄──────  from missions/delivery_mission.waypoints
  └────────────┬─────────────┘
               ▼
       search for QR code  ◄─────┐
               ▼                  │ not found:
        QR detected? ──── no ─────┘ lower altitude & hover
               │ yes
               ▼
   ┌──────────────────────────┐        the Raspberry Pi takes over here
   │  decode QR on the Pi     │◄──────  (src/companion.py)
   │  relay data via MAVLink  │
   │  actuate servo → DROP    │
   └────────────┬─────────────┘
                ▼
          return to home
                ▼
         land & shutdown
                ▼
            ┌───────┐
            │  END  │
            └───────┘
```

The **Pixhawk** handles stabilization and waypoint navigation; the **Raspberry
Pi** handles vision and the payload logic. They talk over MAVLink on
`/dev/serial0` at 57600 baud.

---

## Repository layout

```
drone-lean/
├── src/
│   ├── companion.py       # Pi: MAVLink link · camera · QR scan · servo drop · mission loop
│   ├── path_planning.py   # APF-RRT planner (RRT + potential field)
│   └── performance.py     # thrust / power / flight-time model  (report §12)
├── config/
│   ├── pid_params.yaml    # PX4 PID gains  (rate · attitude · position)
│   └── pixhawk.param      # importable ArduPilot parameter file
├── missions/
│   └── delivery_mission.waypoints   # Mission Planner waypoint file
├── tests.py
├── requirements.txt
├── LICENSE
└── README.md
```

| Module | What it does |
|--------|--------------|
| `src/companion.py` | Owns the Pixhawk link; starts the camera on hover, decodes the QR code, relays it to the ground station, and fires the drop servo. Run with `python -m src.companion` on the drone. |
| `src/path_planning.py` | `apf_rrt(world, start, goal)` returns an obstacle-free list of waypoints. Field-biased so the tree grows toward the goal instead of purely at random. |
| `src/performance.py` | `evaluate_modes(DroneSpec())` gives power/current/endurance per throttle mode — matching Table 12.1 of the report. |

---

## Quick start

```bash
# 1. clone & set up
git clone <your-fork-url> drone
cd drone
python -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt

# 2. run the things that need no hardware
python -m src.performance      # endurance table
python -m src.path_planning    # plan a route around obstacles
pytest tests.py -q             # run the test suite
```

Run the **full mission loop on the drone's Pi** (needs a Pixhawk on
`/dev/serial0`, the Pi camera, and a servo on GPIO 18):

```bash
python -m src.companion
```

> The Pi-only libraries (`pymavlink`, `picamera2`, `pyzbar`, `RPi.GPIO`) are
> imported lazily, so `path_planning`, `performance`, and the tests all run on a
> plain laptop without them installed.

---

## Example output

**Performance model** (`python -m src.performance`) — reproduces report Table 12.1:

```
Total weight        : 1700 g (1.70 kg)
Required thrust     : 33.32 N (T/W = 2.0:1)
Thrust per motor    : 8.33 N
──────────────────────────────────────────────────
Mode                 Power (W)   Current (A)   Time (min)
──────────────────────────────────────────────────
Maximum throttle       462.315         41.65         5.19
Average mode           369.852         33.32         6.48
Hover mode             277.389         24.99         8.64
```

**Path planner** (`python -m src.path_planning`):

```
Path: 36 waypoints, length 69.6 m
   0: (  2.00,   2.00)
   1: (  2.87,   3.80)
   ...
  35: ( 46.00,  46.00)
```

Use it from your own code:

```python
from src.path_planning import Map2D, Obstacle, apf_rrt

world = Map2D(50, 50, [Obstacle(20, 20, 6), Obstacle(30, 35, 5)])
path = apf_rrt(world, start=(2, 2), goal=(46, 46), seed=42)
```

---

## Configuration & tuning

- **PID gains** live in `config/pid_params.yaml` (PX4 names) and
  `config/pixhawk.param` (ArduPilot names). Tune from the inside out:
  rate → attitude → position. `AUTOTUNE` gets you a solid baseline; hand-refine
  position hold afterward for a rock-steady QR-scan hover.
- **Safety** — the parameter file enables a geofence (50 m max altitude, 150 m
  radius). Keep it on, and check motor/ESC temperatures between flights.
- **Mission** — load `missions/delivery_mission.waypoints` in Mission Planner
  via *PLAN → Load File*.

---

## Deploying to GitHub

```bash
git init
git add .
git commit -m "Initial commit: medical delivery drone software"
git branch -M main
git remote add origin <your-repo-url>
git push -u origin main
```

---

## Team

Ashutosh Sharma · Dipanshu Deshmukh · Hansraj Gupta · Pinki Kumari ·
Samyak Jain · Sarvshresth Sharma · Shiva Khanna · Vanisha Pathak
**Mentor:** Mr. Anil Mulewa

## License

Released under the [MIT License](LICENSE).
