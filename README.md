# G1 Autonomous Navigation with Obstacle Detection

Autonomous indoor navigation for the **Unitree G1 EDU** humanoid, built on the robot's own SLAM and
walking controller. The robot localizes in a saved 3D map, plans a path with Nav2, walks it at up to
0.4 m/s, and stops or slows for obstacles seen by its head LiDAR and depth camera. A browser
dashboard shows the live 3D view, tracks people, and lets you send goals with a click.

<p align="center">
  <img src="docs/images/g1_robot.jpg" alt="Unitree G1 EDU between two stools during the narrow-gap test" width="38%">
  &nbsp;
  <img src="docs/images/live_dashboard_image.png" alt="Live dashboard on the robot" width="58%">
</p>

*Left: the Unitree G1 EDU during the 0.9 m gap test. Right: the dashboard on the real robot after
reaching a goal (top view): saved 3D map and live LiDAR coloured by height, the walked trail in
amber, objects that are not in the map, and the front camera.*

> **Design rule:** nothing on the robot is modified. This package only *uses* Unitree's existing
> functions (SLAM service, walking API, video service) through their public interfaces. No Unitree
> files are edited, no system packages are upgraded, and the only robot-side change is switching the
> `lidar_driver` and `unitree_slam` services on (reversible with `svc_switch.py off`).

---

## Contents

- [What it does](#what-it-does)
- [How it works](#how-it-works)
- [Tested results](#tested-results)
- [Requirements](#requirements)
- [Install and build](#install-and-build)
- [One-time setup](#one-time-setup)
- [Running](#running)
- [The dashboard](#the-dashboard)
- [Configuration](#configuration)
- [Safety](#safety)
- [Tools](#tools)
- [Repository layout](#repository-layout)
- [Troubleshooting](#troubleshooting)
- [Known limitations and next steps](#known-limitations-and-next-steps)

---

## What it does

| Capability | How |
| --- | --- |
| Mapping and localization | Unitree's own SLAM service (`unitree_slam`), driven over its RPC API |
| Path planning | Nav2 (Foxy): NavFn global planner, Regulated Pure Pursuit controller |
| Walking | Unitree `LocoClient.Move(vx, vy, vyaw)` in a separate process, fed over local UDP |
| Obstacle stop / slow-down | Own guard on the raw head LiDAR plus the head depth camera, with a speed-dependent stop distance |
| Low obstacles | RealSense depth camera, floor plane re-fitted every frame, obstacles from 6 cm high |
| Narrow gaps | Footprint and inflation sized to the measured robot (45 cm wide); passes 0.9 m gaps |
| Recovery | On a failure Nav2 clears its costmaps and re-plans, up to 3 times |
| People tracking | Clusters not in the saved map, tracked over time; labelled "person" once they walk |
| Dashboard | Browser page served by the robot: 3D map, live LiDAR, path, trail, people, camera, goals, STOP |
| One-command demo | `tools/g1_demo.sh` checks services, relocalizes, starts everything |

## How it works

```mermaid
flowchart LR
  subgraph Unitree["Unitree robot functions (used, not modified)"]
    LIDAR["Livox MID-360<br/>lidar_driver"]
    SLAM["unitree_slam<br/>(map + relocalization)"]
    LOCO["Loco service<br/>(walking)"]
    VHUB["videohub<br/>(colour camera)"]
  end
  RS["RealSense D435i<br/>depth stream"]

  subgraph Ours["This package (ROS 2 Foxy + Python)"]
    ADAPT["slam_adapter<br/>pose -> TF, odom<br/>raw LiDAR -> base frame"]
    DEPTH["depth_obstacles<br/>floor fit, low obstacles"]
    NAV["Nav2<br/>planner + RPP controller"]
    GUARD["obstacle_guard<br/>slow / stop"]
    BRIDGE["cmd_vel_bridge<br/>arm, limits, ramps"]
    SENDER["loco_sender<br/>(no ROS)"]
    CAM["camera_sender<br/>(no ROS)"]
    DASH["dashboard<br/>web page :8080"]
  end

  LIDAR --> ADAPT
  SLAM --> ADAPT
  RS --> DEPTH
  ADAPT -->|/g1/points_base, TF| NAV
  DEPTH -->|/g1/depth_points_base| NAV
  ADAPT --> GUARD
  DEPTH --> GUARD
  NAV -->|/cmd_vel| GUARD
  GUARD -->|/cmd_vel_guarded| BRIDGE
  BRIDGE -->|UDP 127.0.0.1:47011| SENDER
  SENDER -->|LocoClient.Move| LOCO
  VHUB -->|GetImageSample| CAM
  CAM -->|/dev/shm jpeg| DASH
  ADAPT --> DASH
  NAV --> DASH
```

**Why two processes for the Unitree SDK?** ROS 2 Foxy and `unitree_sdk2py` both load CycloneDDS and
cannot run in the same Python process (both start orders were tested and crash). So everything that
talks to Unitree's SDK (`loco_sender`, `camera_sender`, the service and SLAM tools) runs without ROS,
and `cmd_vel_bridge` sends it velocity commands over a local UDP socket. If the bridge goes quiet for
0.3 s, `loco_sender` stops the robot.

**Why our own obstacle guard as well as Nav2?** Nav2 plans around what it has seen, but a guard
between Nav2 and the robot is the last line: it looks along the arc the robot is about to walk,
slows down from about 1.8 m, and forces translation to zero inside the stop distance. The stop
distance grows with speed (`base + speed x 0.8 s`), so a faster robot starts braking earlier.

**Why the depth camera?** The head LiDAR is 1.2 m up and mounted upside down; it cannot see low
things near the feet. The depth camera, tilted about 50° down, covers the floor from 0.43 m to
1.7 m ahead and reports anything 6 cm or taller.

**Coordinate frames.** `map` is Unitree's SLAM map frame (origin = where mapping started).
`base_link` sits on the floor under the robot, level, x forward. Unitree's pose is re-stamped with
the Jetson's clock, because the robot's internal computer runs a different clock.

## Tested results

All on a real G1 EDU indoors, 17 Nov to 2 Dec 2026.

| Test | Result |
| --- | --- |
| Guard stop at 0.3 m/s toward a chair | Stopped with ~0.5 m between toes and chair |
| Guard stop at 0.4 m/s toward a chair | Stopped at 0.91 m from the robot centre (target 0.92 m), ~0.5 m toe gap, held while the chair stayed |
| 4 m goal in open space | ~13 s at 0.4 m/s (before the speed fix: 35 to 40 s) |
| 1.0 m gap between two chairs | Walked through at near full speed, goal reached |
| 0.9 m gap between two bar stools | Walked through, goal reached (hesitates ~15 s turning before the gap) |
| Goal behind the robot | Turns round on the spot, then walks |
| Around a chair in the straight path | Re-planned round it, goal reached |
| Dashboard | Live map, LiDAR, camera obstacles, camera view and goals working on the robot |

## Requirements

**Robot:** Unitree G1 EDU with the onboard Jetson (tested on L4T R35.3.1), head Livox MID-360 LiDAR,
head RealSense D435i, Unitree's `lidar_driver`, `unitree_slam` and `videohub` services.

**Software on the Jetson** (already present on the tested robot):

| Item | Version / note |
| --- | --- |
| Ubuntu | 20.04 |
| ROS 2 | Foxy (`/opt/ros/foxy`) |
| Python | 3.8 |
| Nav2 (Foxy) | `nav2_controller`, `nav2_planner`, `nav2_bt_navigator`, `nav2_lifecycle_manager`, `nav2_map_server`, `nav2_regulated_pure_pursuit_controller`, `nav2_navfn_planner` |
| `unitree_sdk2py` | Unitree's Python SDK (CycloneDDS) |
| `pyrealsense2` | for the depth camera |
| numpy, PyYAML | |
| OpenCV (`cv2`) or Pillow | optional, shrinks camera pictures for the dashboard |

If Nav2 is missing: `sudo apt install ros-foxy-navigation2` (install only; never `apt upgrade` on the
robot).

**Laptop:** any machine on the same network with a modern browser. No ROS needed on the laptop.

## Install and build

On the robot (log in with `ssh unitree@<robot-ip>`; on the tested robot choose `1` at the prompt
for ROS 2 Foxy):

```bash
mkdir -p ~/g1_ws/src && cd ~/g1_ws/src
git clone https://github.com/vedsom/G1_Autonomous_Navigation_With_Obstacles_Detection.git
cd ~/g1_ws
source /opt/ros/foxy/setup.bash
colcon build --packages-select g1_autonomy
source install/setup.bash
python3 -I src/G1_Autonomous_Navigation_with_Obstacles_Detection/tests/test_core.py   # expect "30 tests passed"
```

The ROS 2 package is called `g1_autonomy`; the folder name does not matter to colcon.

## One-time setup

### 1. Turn on the LiDAR and SLAM services

```bash
cd ~/g1_ws/src/G1_Autonomous_Navigation_with_Obstacles_Detection
python3 tools/svc_list.py | grep -E "lidar_driver|unitree_slam"   # status = 0 means running
python3 tools/svc_switch.py on                                     # off = undo
```

### 2. Make a map

Stand the robot where the map should start (that spot becomes the origin), then:

```bash
source /opt/ros/foxy/setup.bash && python3 tools/map_recorder.py   # terminal 1: records a viewable copy to ~/maps
python3 tools/slam_tool.py start                                    # terminal 2
# walk the robot slowly round the whole area with the remote
python3 tools/slam_tool.py save /home/unitree/test1.pcd             # saved on the robot's internal computer
python3 tools/slam_tool.py close
# Ctrl-C the recorder; ~/maps/mapping_points.pcd now holds the map
```

Make the 2D map Nav2 uses (floor is 1.248 m below the map origin on the tested robot):

```bash
python3 tools/pcd_tool.py to2d ~/maps/mapping_points.pcd ~/maps/room --z-offset 1.248 --crop 25 --min-hits 3
```

To look at a map on the laptop, open `tools/pcd_viewer.html` in a browser and drop the `.pcd` on it.

### 3. Calibrate the head LiDAR

With the robot standing still and SLAM relocalized (see [Running](#running)):

```bash
python3 tools/calibrate_lidar.py
```

This writes `~/.g1_autonomy/lidar_calibration.yaml`, which bringup loads automatically. On the
tested robot the LiDAR is 1.20 m up, about 9.5 cm behind the robot centre, upside down (roll 178.9°)
and tilted about 4° forward.

### 4. Check the depth camera

```bash
python3 tools/depth_probe.py      # robot standing, floor visible in front
```

Put the reported height and tilt into `config/g1_safety.yaml` under `depth_obstacles`
(`cam_height`, `cam_tilt_down_deg`, `cam_roll_deg`), then rebuild.

## Running

Stand the robot up and put it in walking mode with the remote first. Keep the remote in hand.

### One command

```bash
cp ~/g1_ws/src/G1_Autonomous_Navigation_with_Obstacles_Detection/tools/g1_demo.sh ~/ && chmod +x ~/g1_demo.sh

~/g1_demo.sh                # robot at the mapping start spot
~/g1_demo.sh -5 0.8 0       # robot elsewhere: rough X Y (m) and YAW (deg) in the map
~/g1_demo.sh --no-reloc     # SLAM already localized
~/g1_demo.sh --dry-run      # everything except walking
```

It stops leftovers from an earlier run (only this package's and Nav2's processes), turns the
services on, relocalizes, then starts bringup, the dashboard and Nav2 (6 s later). Ctrl-C stops
everything. Set `SLAM_MAP=/path/on/internal/computer.pcd` to use another saved map.

Then open `http://<robot-ip>:8080` on the laptop, press **Arm**, click the floor, press **Go there**.

### Step by step (four terminals)

```bash
# C: relocalize (guess = rough X Y YAW of the robot in the map; omit at the start spot)
python3 tools/slam_tool.py reloc /home/unitree/test1.pcd -5 0.8 0

# A: bringup (starts DISARMED)
ros2 launch g1_autonomy bringup.launch.py backend:=unitree network_interface:=eth0 use_depth:=true camera_view:=true

# B: Nav2 with the 2D map
ros2 launch g1_autonomy nav.launch.py map:=~/maps/room.yaml

# D: dashboard
ros2 launch g1_autonomy dashboard.launch.py map_pcd:=~/maps/mapping_points.pcd

# C: arm and send a goal 4 m ahead (or use the dashboard)
ros2 service call /cmd_vel_bridge/arm std_srvs/srv/Trigger
python3 tools/goal_ahead.py 4 0
```

Leave out `backend:=unitree` for a dry run: everything runs, commands are only logged.
The full command list is in [docs/RUNBOOK.md](docs/RUNBOOK.md).

## The dashboard

![Dashboard layout](docs/images/dashboard_layout.jpg)

*Dashboard layout, rendered with test data.*

- **3D view:** saved map and live LiDAR coloured by height (green, yellow, orange, red), depth-camera
  obstacles in magenta, the robot as a walking figure with its heading, trail (amber), planned path
  and goal (green).
- **People:** clusters that are not in the saved map get a box: "Person N" with distance and speed
  once they have walked about 0.6 m, otherwise "Object".
- **Status:** localization, armed state, navigation state, safety guard (CLEAR / SLOWING / STOP),
  speed, distance to goal, events.
- **Controls:** click the floor to pick a goal (with a clearance check), Go there, Cancel goal,
  Arm (with confirmation), and STOP (cancels navigation and disarms).
- **Front camera:** pictures from Unitree's video service, about 10 per second.

Views: Follow, Top, Free. Drag to rotate, right-drag to pan, scroll to zoom.
Start it with `allow_control:=false` for a view-only page.

## Configuration

Main settings, in `config/g1_safety.yaml` and `config/nav2_params.yaml`:

| Setting | Value | Meaning |
| --- | --- | --- |
| `cmd_vel_bridge.max_vx` | 0.40 m/s | Top walking speed |
| `cmd_vel_bridge.max_wz` | 0.50 rad/s | Top turning speed |
| `loco_link.LIMIT_VX/VY/WZ` | 0.6 / 0.3 / 0.8 | Hard ceiling in the walking process |
| `obstacle_guard.stop_dist` | 1.00 m | Stop distance with LiDAR only (plus speed x 0.8 s) |
| `obstacle_guard.stop_dist_near` | 0.60 m | Stop distance when the depth camera is active |
| `obstacle_guard.slow_dist` | 1.80 m | Start slowing (plus speed x 0.8 s) |
| `obstacle_guard.half_width` | 0.30 m | Half-width of the checked corridor |
| `obstacle_guard.min_move_speed` | 0.12 m/s | Slowest commanded speed (the G1 steps in place below ~0.1) |
| Costmaps `robot_radius` | 0.25 m | Robot 45 cm wide with arms |
| Costmaps `inflation_radius` | 0.55 m | Keeps paths off walls but lets 0.9 m gaps through |
| RPP `desired_linear_vel` | 0.40 m/s | Nav2 cruise speed |
| RPP `max_linear_accel` | 20 | Effectively off: see the note below |
| Goal tolerance | 0.5 m, any heading | Stops overshoot-and-turn-back |

**Note on Foxy's RPP speed cap.** Foxy's Regulated Pure Pursuit limits speed to the odometry speed
plus `max_linear_accel x 0.05 s`. The SLAM odometry carries no velocity, so the default 2.5 capped
every command at 0.125 m/s. The cap is effectively disabled here; `cmd_vel_bridge` does the real
acceleration limiting.

**Note on Foxy behaviour-tree timeouts.** Foxy ignores `default_server_timeout` and waits only 10 ms
for the planner to accept a request, which aborted goals with "send_goal failed". The default tree
`behavior_trees/g1_nav_retry.xml` sets `server_timeout="2000"` on each action. Use `bt:=simple` for
the plain tree.

## Safety

- The robot starts **disarmed** on every bringup and only walks after an explicit arm.
- Ways to stop, fastest first: the Unitree remote; STOP on the dashboard; `ros2 service call
  /cmd_vel_bridge/disarm std_srvs/srv/Trigger`; Ctrl-C in the bringup terminal (sends a final stop).
- `loco_sender` stops the robot if the bridge is silent for 0.3 s; the bridge disarms if the walking
  process stops answering for 1 s.
- The guard blocks forward motion if its LiDAR data is older than 1 s.
- The 6 cm depth threshold means very low items (cables, a small ball) are not detected.
- Test first with `--dry-run`, then at low speed, in a clear area, with someone at the remote.

## Tools

| Tool | Purpose |
| --- | --- |
| `tools/g1_demo.sh` | One-command start |
| `tools/svc_list.py`, `tools/svc_switch.py` | Check and switch the LiDAR and SLAM services |
| `tools/slam_tool.py` | SLAM start, save, relocalize, close |
| `tools/map_recorder.py` | Record the SLAM map into `~/maps` as PCD |
| `tools/pcd_tool.py` | PCD info, downsample, level, 2D map (`to2d`), snapshot |
| `tools/pcd_viewer.html` | View a PCD in the browser |
| `tools/map_picker.html` | Load `room.pgm` + `room.yaml`, click a goal, get the command |
| `tools/goal_ahead.py` | Goal relative to the robot (`4 0`) or in the map (`--map X Y`) |
| `tools/calibrate_lidar.py` | Head LiDAR calibration against SLAM |
| `tools/depth_probe.py` | Depth camera height and tilt |
| `tools/costmap_peek.py` | Text view of what the planner sees ahead |
| `tools/plan_watch.py` | Prints each new plan, to spot route flipping |
| `tools/make_test_pcd.py` | Synthetic room PCD for testing |

## Repository layout

```
g1_autonomy/            ROS 2 nodes and pure-Python logic
  slam_adapter.py         Unitree pose -> TF/odom, raw LiDAR -> base frame
  obstacle_guard.py       slow/stop filter between Nav2 and the robot
  depth_obstacles.py      RealSense depth -> obstacle points
  cmd_vel_bridge.py       arming, limits, ramps -> UDP
  loco_sender.py          Unitree LocoClient (no ROS)
  camera_sender.py        Unitree video service -> JPEG (no ROS)
  dashboard.py            web dashboard node
  *_logic.py, geometry.py, pcd_io.py, velocity_limiter.py   testable helpers
launch/                 bringup, nav, dashboard, demo
config/                 g1_safety.yaml, nav2_params.yaml
behavior_trees/         retry (default) and simple Nav2 trees
web/dashboard.html      the dashboard page (plain WebGL, works offline)
tools/                  setup, mapping, calibration and debug tools
tests/test_core.py      unit tests (no ROS needed)
docs/                   runbook, development log, images
```

## Troubleshooting

| Symptom | Fix |
| --- | --- |
| Robot doesn't move after a goal | Not armed; each bringup starts disarmed |
| `reloc` returns errorCode 509 | Position guess too far off (needs ~1.5 m, ~30°) |
| `last 5 s: 0 poses` in bringup | SLAM not relocalized, or services off |
| Nav2 "Failed to change state ... Aborting bringup" | Leftover processes: stop them and start again (the demo script does this) |
| Goal aborted straight away | Goal too close to an obstacle; pick open floor |
| Robot stops and waits | Guard STOP: something within the stop distance; it waits 3 to 8 s after it clears |
| Camera "Device or resource busy" | Unitree's videohub owns the colour camera; use `camera_view:=true`, which asks videohub instead |
| Live points don't line up with the map | Relocalize with a better guess |

More detail in [docs/DEVELOPMENT_LOG.md](docs/DEVELOPMENT_LOG.md).

## Known limitations and next steps

- Hesitates (turns on the spot ~15 s) before very tight gaps: the planner likely flips between two
  routes; `tools/plan_watch.py` is there to confirm.
- People are only labelled once they walk; someone standing still shows as "Object".
- No dynamic re-planning around a person standing in a corridor beyond the guard stop and retries.
- Tested in one office floor on one robot; numbers in `config/` are for that robot.
- Next: low-box test with the depth camera, a person crossing the path, a gap off to one side,
  goals near walls, longer multi-room routes.
