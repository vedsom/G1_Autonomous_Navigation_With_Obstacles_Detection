# Development log

State as of 18 Nov 2026. Goal: Unitree G1 EDU walks autonomously using SLAM and obstacle
detection, with 3D maps (PCD) that can be viewed.

## The robot

| Item | Value |
|---|---|
| Robot | Unitree G1 EDU |
| Computer we log into | Jetson (L4T R35.3.1), Ubuntu 20.04, 8 cores, 15 GB RAM |
| ROS | ROS 2 Foxy (choose `1` at login), Python 3.8 |
| Login | `ssh unitree@192.168.1.22` (Wi-Fi) |
| Robot network | Jetson `eth0` 192.168.123.164, head LiDAR 192.168.123.120 |
| Unitree SDK | `unitree_sdk2py` in `~/.local/lib/python3.8/site-packages` |

Rules we follow: no `apt upgrade`, no edits to Unitree files or services, our code lives
only in `~/g1_ws` and our own scripts in the home folder.

## Unitree services we use

`lidar_driver` (raw LiDAR) and `unitree_slam` (mapping and localization). They were off
at first; in `svc_list.py` output `status = 0` means running, `1` means off.

```bash
python3 ~/svc_list.py | grep -E "lidar_driver|unitree_slam"   # check
python3 ~/svc_switch.py on                                      # turn on (off = undo)
```

## Map

- Made with Unitree's SLAM: `slam_tool.py start`, walk the robot, `slam_tool.py save`.
- The saved map `/home/unitree/test1.pcd` is on the robot's INTERNAL computer, not on the
  Jetson. A copy for viewing is recorded by `map_recorder.py` into `~/maps/`
  (`mapping_points.pcd`, about 230,000 points).
- Map origin = where the sensor was when mapping started. Floor is 1.248 m below it.
- View on the laptop with `pcd_viewer.html` (open in a browser, drop the .pcd in).

## Localization (every session, or after the robot is restarted or moved)

```bash
python3 ~/slam_tool.py reloc /home/unitree/test1.pcd X Y YAW
```

X = metres forward (+) / back (-) of the map start spot, Y = metres left (+) / right (-),
YAW = degrees turned left (+) / right (-). The guess must be roughly right: 2.5 m off was
refused ("matching degree is low"), 1.6 m off was accepted.

Known good guess used on 18 Nov: `-3.0 0.7 21` (robot about 3 m behind the start spot).

Check the result against reality:
```bash
timeout 10 ros2 topic echo --qos-reliability best_effort /unitree/slam_relocation/odom | grep -A7 "position:" | head -8
```

Tip: mark the map start spot on the floor with tape.

## LiDAR calibration

Measured by `tools/calibrate_lidar.py`, saved in `~/.g1_autonomy/lidar_calibration.yaml`
and picked up automatically by the launch file:

- LiDAR 1.20 m above the floor, about 9.5 cm behind the robot's centre
- Mounted upside down (roll 178.9 deg), tilted about 4 deg forward

Redo it only if the head or LiDAR is changed, or a new map is made from a different height.

## Software (package `g1_autonomy`, version 9)

```
Unitree SLAM -> slam_adapter -> robot position (map) + obstacle points from the raw LiDAR
Nav2 (planning) -> /cmd_vel -> obstacle_guard -> cmd_vel_bridge -> loco_sender -> robot
```

- `slam_adapter`: position from Unitree SLAM, obstacle points from the raw head LiDAR.
- `obstacle_guard`: corridor 80 cm wide along the commanded path (straight or curved). Full speed beyond 1.8 m, slows between
  1.8 m and 1.0 m, stops inside 1.0 m and holds the stop 8 s after the obstacle was last
  seen. Ignores points below 12 cm and above 1.5 m.
- `cmd_vel_bridge`: starts DISARMED every launch; speed limits 0.20 m/s forward,
  0.30 rad/s turning; ramps speed; stops if commands stop.
- `loco_sender`: separate program without ROS that calls `LocoClient.Move()`. ROS 2 Foxy
  and the Unitree SDK cannot run in one program (their DDS libraries clash; both orders
  tested and failed). Stops the robot if the bridge goes quiet for 0.3 s and on exit.
  `Move()` itself keeps a command for at most 1 s.

## Daily start

```bash
# terminal B
python3 ~/svc_list.py | grep -E "lidar_driver|unitree_slam"
python3 ~/slam_tool.py reloc /home/unitree/test1.pcd X Y YAW
# terminal A
source /opt/ros/foxy/setup.bash && source ~/g1_ws/install/setup.bash
ros2 launch g1_autonomy bringup.launch.py backend:=unitree     # leave out backend for dry run
# terminal B
ros2 service call /cmd_vel_bridge/arm std_srvs/srv/Trigger
ros2 service call /cmd_vel_bridge/disarm std_srvs/srv/Trigger
```

Stop the robot: remote, the disarm call, or Ctrl-C in terminal A.

## Test results so far

| Date | Test | Result |
|---|---|---|
| 17 Nov | Map with Unitree SLAM | Clean map, level floor |
| 17 Nov | Obstacle points from SLAM cloud | Too sparse (~770 points/frame); switched to raw LiDAR (~9,000) |
| 17 Nov | Person detection, raw LiDAR | Seen feet to 1.17 m height at 1 to 1.6 m |
| 18 Nov | Guard, dry run, person approaching | Slows from 1.8 m, stops at 0.97 m, holds, releases 8.7 s after |
| 18 Nov | `walk_test.py` | Robot walks; confirms `LocoClient.Move` works |
| 18 Nov | Real walk toward a chair (25 s command) | Slowed from about 1.3 m, stood, resumed when chair removed |
| 18 Nov | Chair visibility | Seen in ~80% of frames at 1.1 m, ~35% at 0.85 m |

| 18 Nov | Nav2 dry run, goals ahead and left | Forward vx 0.125; left goal turns left (wz +0.3) |
| 18 Nov | Nav2 real walk, 1.5 m ahead | SUCCEEDED, but stopped near the goal and turned on the spot back and forth (about a full turn) |
| 18 Nov | Turning check with walk_test `a`/`d` | Signs correct (a = left, heading rises). Robot turns ~16-18 deg for a 1.5 s, 0.3 rad/s command (about 65%), with ~0.5 s lag. Position sways about 8 cm while turning |
| 2 Dec | Depth node on the robot, static | 15 fps, floor fit every frame, height 1.215 m; empty floor clean; person seen at 0.97 m and 0.70 m with thousands of points; small ball (under 6 cm) not detected |
| 2 Dec | Depth node, first walk | Guard stopped at once: own arms seen at 0.10-0.16 m (just outside the ignored body box). Body box widened to 0.5 x +-0.5 m |
| 2 Dec | Depth camera check (depth_probe.py) | D435i free, USB 3.2, 83% valid depth; 1.181 m up, 49.9 deg down, roll 0.6 deg; floor seen 0.43 to 1.72 m ahead |
| 2 Dec | First goal by map position (goal_ahead.py --map -3.25 0.45, picked in map_picker.html) | SUCCEEDED: 2.53 m walked, stopped 0.50 m from the goal |
| 1 Dec | Nav2 with the 2D wall map (map:=room.yaml), goal 2 m ahead | SUCCEEDED (1.58 m, 0.46 m short). An earlier try stopped 1 m from a real object near the goal: goals closer than about 1.5 m to an obstacle are unreachable by design |
| 1 Dec | Chair test repeated, goal tolerance 0.5 m | SUCCEEDED: passed the chair on the other side, 3.39 m walked, stopped 0.49 m from the goal while curving back to the line; no turn-around |
| 1 Dec | Same chair test, curved guard corridor, 0.9 m inflation | SUCCEEDED: walked round the chair, 3.77 m in total. Overshot the goal about 0.4 m to the side, then turned about 135 deg back to finish within 0.35 m. Goal tolerance raised to 0.5 m |
| 1 Dec | Goal 3.5 m ahead, chair 1.5 m ahead | Nav2 curved left around it, but the guard checked a straight strip, stopped at 0.93 m and held; leftover turn (wz 0.07-0.09) too small for the G1 to act on; ABORTED. Fix: guard corridor follows the commanded curve; Nav2 inflation 0.6 to 0.9 m |
| 1 Dec | Same side goal, min speed 0.15 m/s | SUCCEEDED: turned 32 deg, walked 1.48 m, stopped 0.33 m short |
| 1 Dec | Nav2 goal 1.5 m ahead, 1 m left | Turned 33 deg and walked 1.40 m, then stood 0.40 m short for 28 s with ~0.09 m/s commanded: the G1 does not move forward that slowly. ABORTED. Minimum Nav2 speed raised to 0.15 m/s |
| 1 Dec | Nav2 goal 2 m behind, 30 s progress allowance | SUCCEEDED: turned left about 170 deg in one direction (13 s), walked 1.71 m, stopped 0.32 m short |
| 1 Dec | Nav2 goal 2 m behind | Turned on the spot in one direction, no reversals (about 155 deg in 12 s), then ABORTED by the progress checker (15 s without 0.3 m of movement); allowance raised to 30 s |
| 1 Dec | Nav2 real walk with v10 settings, goal 2 m ahead (goal_ahead.py) | SUCCEEDED: walked 1.68 m, stopped 0.35 m short (the tolerance), no turning on the spot; drifted left, corrected right (heading -19.5 deg) |

## Known limits

- Close range: objects closer than about 0.9 m from the robot's centre are seen only now and
  then; thin or low objects (stools, low boxes, table edges) may only be seen further away.
- Nothing below 12 cm is detected (cables, steps down). The floor itself is not seen, so
  drops and stairs are not detected: flat floors only, away from edges.
- Localization needs a rough starting guess.

## Do not

- `apt upgrade` the robot.
- Run `~/walk_test.py` (author unknown; it did work) or the example scripts that use
  `continous_move=True` (the robot keeps walking up to 10 days if they crash).
- Unidentified: a Docker container running `python main.py` starts with the robot.
  Not checked whether it sends walking commands.

## Next

1. Walls from the saved map in Nav2's global costmap (pcd_tool.py to2d + a static layer).
2. Goals clicked in RViz on the laptop, then several goals in a row (patrol).
3. Depth camera for low obstacles; raise the 0.20 m/s speed cap step by step.

## v18 (2 Dec) speed-up
- Found the hidden cap: Foxy RPP limits speed to odom speed + max_linear_accel x 0.05 s; /g1/odom has no speed, so 2.5 gave 0.125 m/s. Now 20 (bridge does the real ramp).
- Nav2 desired 0.40 m/s, turn 0.4 rad/s. Bridge max_vx 0.40, max_vy 0.20, max_wz 0.50. loco_link hard limits 0.60 / 0.30 / 0.80.
- Guard: stop and slow distances grow with speed (+ speed x reaction_time 0.8 s). At 0.4 m/s: stop 1.32 m (LiDAR) / 0.92 m (depth), slow from 1.82 m.
- To test: stopping gap at 0.3 then 0.4 m/s toward a chair.

## v19 (2 Dec) narrow paths
- v18 results: guard stop at 0.3 and 0.4 m/s both left ~0.5 m toe gap (stop held at 0.91 m from centre at 0.4). Nav2 4 m goal in ~13 s (was ~35-40 s), SUCCEEDED 0.49 m short.
- Robot measured: 45 cm wide incl. arms, 20 cm deep.
- robot_radius 0.28, inflation 0.55 (was 0.9), cost_scaling 5.0 (was 2.0), guard half_width 0.30 (was 0.40). map_picker warnings updated.

## v20 (2 Dec) doorway test 1 fix
- 1.0 m chair gap, goal 5 m: ABORTED after 2.2 m with bt_navigator "send_goal failed" (Foxy 20 ms server timeout); controller kept walking ~7 s after the abort.
- bt_navigator default_server_timeout 500 ms; goal_ahead cancels FollowPath/ComputePathToPose after any non-success; new tools/costmap_peek.py (text view of the costmap ahead).

## v21 (2 Dec) 0.9 m gap
- 1.0 m gap: SUCCEEDED, 4.53 m in ~15 s (v20).
- 0.9 m gap: ABORTED after 2.2 m: "RegulatedPurePursuitController detected collision ahead!" (1.5 s look-ahead clipped the inflated chairs).
- v21: robot_radius 0.25, max_allowed_time_to_collision 0.8, cost-regulated slow-down on, new default BT g1_nav_retry.xml (clear costmaps + retry 3x; bt:=simple for the old one).

## v22 (2 Dec)
- v21 0.9 m stool gap: went THROUGH (4.0 m). RPP "collision ahead" in the gap -> retry tree cleared costmaps and continued (worked).
  Then guard STOP held at 0.76 m past the gap, and bt_navigator "send_goal failed" again: Foxy ignores default_server_timeout (hard-coded 10 ms).
- v22: server_timeout="2000" on ComputePathToPose/FollowPath in g1_nav_retry.xml. bt:=simple stays the untouched old tree.

## v23 (2 Dec)
- v22 0.9 m stool gap: SUCCEEDED (3.6 m, ~28 s). B clean (no collision/abort). Hesitated ~15 s 1.2 m before the gap:
  vx 0, wz flipping +-0.08 (bridge ramp of +-0.4 commands) = RPP rotate-to-heading flipping sides. Suspect planner route flip (gap vs around).
- New tools/plan_watch.py (read-only) to see plan length/direction each replan. No behaviour change.

## v24 (2 Dec) demo dashboard
- Base = v22 behaviour (+ plan_watch tool from v23). New: dashboard node + web page (web/dashboard.html, plain WebGL, no internet needed).
  ros2 launch g1_autonomy dashboard.launch.py map_pcd:=<pcd>  -> http://192.168.1.22:8080
- Shows 3D map (floor auto-detected, ceiling hidden), live LiDAR, depth obstacles (red), robot + trail, plan, goal,
  people/new objects (people_logic.py: not-in-map clusters, tracked; "person" once it moves >0.4 m or is >1.4 m tall).
- Controls: click floor -> goal (clearance check), Cancel, Arm (confirm), STOP (cancel all + disarm). allow_control:=false for view only.
- cmd_vel_bridge now also publishes latched /cmd_vel_bridge/armed (std_msgs/Bool). Nothing else changed.
- Tested here with a fake robot server + headless Chrome; 30 unit tests pass.

## v25 (2 Dec) dashboard tidy-up after first real run
- First real run worked: 3D map 77,875 pts, floor at map z -1.281, 2D map 598x851 (6072 occupied).
- Live LiDAR shown only 0.08-2.0 m high (floor/ceiling hits hid the scene); map points smaller;
  tracker gate 1.0 m, confirm 5 hits, drop 1.5 s, person after 0.5 m moved; "Person detected" once per track;
  speed shows 0.00 when standing (pose jitter).

## v26 (2 Dec) dashboard: colours, people fix, camera view
- Map + live LiDAR coloured by height green -> yellow -> orange -> red; camera obstacles magenta.
- Person = smoothed track moved >= 0.6 m (and size <= 0.8 m, top >= 1.0 m), sticky. Height alone no
  longer makes a person (tall static furniture was all "Person").
- depth_obstacles: optional colour stream (bringup camera_view:=true) -> /g1/camera/color/compressed
  (JPEG 10 Hz, cv2 or PIL). If the colour stream fails it falls back to depth only; colour errors never
  stop the depth guard. Dashboard shows it bottom-right (/api/camera.jpg).

## v27 (2 Dec) camera view via Unitree videohub
- RealSense colour (/dev/video4) is held by Unitree's /unitree/module/video_hub_pc4/videohub_pc4
  ("Device or resource busy"); depth (/dev/video0-3) is ours. Do NOT stop videohub.
- camera_sender (no ROS): unitree_sdk2py VideoClient.GetImageSample() at 10 Hz -> /dev/shm/g1_camera.jpg;
  dashboard reads the file. bringup camera_view:=true starts camera_sender (depth node colour stays off).
- /frontvideostream is unitree_go/Go2FrontVideoData (msg package not installed for ROS here).

## v28 (2 Dec)
- v27 camera view works (videohub sample was 339 KB). camera_sender now shrinks to 640 px wide, JPEG q75.
- Dashboard robot drawn as a shaded humanoid (G1 size, generic shape, legs/arms swing when moving).

## v29 (2 Dec) one-command demo
- tools/g1_demo.sh (copy to ~/g1_demo.sh): kills only our leftovers (user unitree, /lib/g1_autonomy/,
  /opt/ros/foxy/lib/nav2_*), svc_switch on, reloc (optional X Y YAW guess, --no-reloc), then
  launch/demo.launch.py = bringup (unitree, depth, camera view) + dashboard + Nav2 6 s later.
