# Social Navigation Robot

A socially-aware guidance robot implemented in Webots, built for assistive care environments. The robot navigates to a person, plans a path to a destination while respecting their personal space, and guides them there — all running on a real-time perception–planning–control loop built from scratch.

**University of Birmingham · Intelligent Robotics (06-30227) · 2025–26**  
*Co-authored with Yousef Aldali*

---

## Demo

📹 **[Watch the 5-minute demo on YouTube](YOUR_YOUTUBE_LINK_HERE)**

📄 **[Read the full report](report.pdf)**

---

## What it does

The robot operates in a simulated care-home environment with a stationary human placed along the geometric shortest path to the goal. It must reach the destination while keeping a socially appropriate distance — trading off efficiency for comfort depending on the configured profile.

Three **proxemic profiles** control how aggressively the robot avoids the human's personal space:

| Profile | Cost amplitude (A) | Spread (σ) | Behaviour |
|---|---|---|---|
| Conservative | 20 | 15 cells | Wide detour, highest clearance, smoothest path |
| Neutral | 15 | 10 cells | Balanced |
| Open | 10 | 8 cells | Stays near geometric route, more corrections near human |

A baseline mode (standard A*, no social cost) is included for comparison.

**Key finding from 48 trials (12 per condition):** the conservative profile achieved both the highest average human clearance (4.26 m) *and* the shortest executed path (34.6 m) — outperforming the open profile, which accumulated longer paths due to late-stage avoidance and replanning. The intuitive assumption that weaker constraints = more efficient routes doesn't hold under real closed-loop execution.

---

## System overview

```
LiDAR + Wheel Encoders + IMU
          ↓
  Complementary Filter Fusion
          ↓
    RMHC-SLAM (BreezySLAM)
  → Occupancy grid (800×800, 20m×20m)
          ↓
  Proxemics Costmap Construction
  → Gaussian social cost field around human
          ↓
    Social A* Path Planner
  → Waypoints respecting personal space
          ↓
  Waypoint-Following Controller
  + Safety override (emergency stop/backup)
  + Stuck detection & replanning
```

### Social A* cost function

Standard A* is extended with a social cost field centred on the human:

```
Cost(nc → nnext) = dist_weight × d(nc, nnext) + Cobs(nnext) + Csocial(nnext)

Csocial(n) = A × exp( −((xn−xh)² + (yn−yh)²) / 2σ² )
```

This treats the human as a soft "hill" in the cost landscape rather than a hard obstacle — the planner can still pass through personal space if no other path exists, but at increasing cost. This avoids the freezing robot problem common in hard-constraint approaches.

---

## Results summary

N=12 independent trials per condition:

| Profile | Min dist (m) | Avg dist (m) | Path length (m) | Smoothness ↓ | % time < 1.2m |
|---|---|---|---|---|---|
| Baseline | 0.36 ± 0.13 | 3.47 | 42.0 | 0.0059 | 10.0% |
| Conservative | 0.32 ± 0.09 | **4.26** | **34.6** | **0.0032** | 10.3% |
| Neutral | 0.36 ± 0.21 | 3.75 | 36.0 | 0.0043 | 8.6% |
| Open | 0.27 ± 0.05 | 3.57 | 37.5 | 0.0044 | 8.6% |

Lower smoothness = smoother, more predictable motion. Full analysis and plots are in [`report.pdf`](report.pdf).

---

## Repository structure

```
social-navigation-robot/
├── controllers/
│   ├── social_robot/
│   │   ├── social_robot.py          # Main control loop & state machine
│   │   ├── lidar_module.py          # SLAM integration (BreezySLAM wrapper)
│   │   ├── movement_module.py       # Social A*, frontier detection, kinematics
│   │   ├── measure_map.py           # Map measurement utility
│   │   └── testing/
│   │       ├── compare_profiles.py
│   │       └── final_tradeoff_analysis.py
│   └── pedestrian/
│       └── pedestrian.py            # Walking animation (passive mode)
├── worlds/
│   └── dementia_care_world.wbt      # Custom care-home layout
├── report.pdf
├── requirements.txt
└── README.md
```

All planning, SLAM integration, control, proxemics cost construction, and analysis code is original. The only external algorithm is BreezySLAM's RMHC_SLAM core — everything on top is implemented by the authors.

---

## Installation

### 1. Webots R2023b or later
Download from [cyberbotics.com](https://cyberbotics.com/)

### 2. Python dependencies
```bash
pip install numpy matplotlib opencv-python
```

### 3. BreezySLAM (requires compilation)
```bash
git clone https://github.com/simondlevy/BreezySLAM
cd BreezySLAM/python
sudo python3 setup.py install
```

> macOS: may need `xcode-select --install` · Linux: may need `build-essential`

### 4. Verify
```bash
python3 -c "from breezyslam.algorithms import RMHC_SLAM; print('BreezySLAM OK')"
```

---

## Running the simulation

```bash
# macOS / Linux
webots worlds/dementia_care_world.wbt

# Windows
"C:\Program Files\Webots\msys64\mingw64\bin\webots.exe" worlds\dementia_care_world.wbt
```

### ⚠️ Enable supervisor mode (required)

The robot needs supervisor privileges to control the pedestrian agent:

1. In Webots Scene Tree, find the robot node (e.g. `TiagoIron`)
2. Set the `supervisor` field to `TRUE`
3. Save the world (Ctrl+S / Cmd+S) and restart the simulation

If you see `getRoot() failed` in the console, this is the fix.

### Keyboard controls

| Key | Mode | Behaviour |
|---|---|---|
| `E` | Explore | Autonomous frontier-based mapping |
| `G` | Guide | Navigate to human, lead them to kitchen via Social A* |
| `M` | Manual | Teleoperation — WASD to drive, X to stop |

---

## Configuration

Key settings in `controllers/social_robot/social_robot.py`:

```python
NAV_CONDITION = "SOCIAL"      # or "BASELINE" — line 118
current_profile = "Neutral"   # or "Conservative", "Open" — line 122
MAX_EXPLORATION_TIME = 1000   # timesteps — line 35
SAVE_VIDEO_FRAMES = False     # set True to generate video frames — line 32
```

Profile parameters (sigma, amplitude) can be tuned in `movement_module.py` around line 131.

---

## Running the profile comparison experiment

Run the simulation four times, changing `NAV_CONDITION` and `current_profile` each time. Each run saves `experiment_data_<profile>.csv`, then:

```bash
cd controllers/social_robot/testing
python3 compare_profiles.py
python3 final_tradeoff_analysis.py
```

---

## Dependencies & credits

| Dependency | Purpose | License |
|---|---|---|
| [Webots](https://cyberbotics.com/) | Simulation platform | Apache 2.0 |
| [BreezySLAM](https://github.com/simondlevy/BreezySLAM) — Simon D. Levy | Core SLAM algorithm | LGPL v3.0 |
| numpy, matplotlib, opencv-python | Scientific computing & vision | Various |

---

## License

MIT — see [LICENSE](LICENSE)
