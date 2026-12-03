# Runbook: every command

All commands run on the robot unless marked **laptop**. `REPO` below means
`~/g1_ws/src/G1_Autonomous_Navigation_with_Obstacles_Detection`. Robot address on the tested setup:
`192.168.1.22`.

## Terminals

```bash
ssh unitree@<robot-ip>          # on the tested robot choose 1 (ROS 2 Foxy) at the prompt
cd ~/g1_ws && source install/setup.bash
```

| Terminal | Runs | Stays running |
| --- | --- | --- |
| A | Bringup: SLAM adapter, guard, depth camera, walking link, camera view | yes |
| B | Nav2 | yes |
| C | One-off commands: services, relocalize, arm, goals, checks | no |
| D | Dashboard | yes |

Stand the robot up and put it in walking mode with the remote before anything else.

## Quick start: one command

```bash
cp REPO/tools/g1_demo.sh ~/ && chmod +x ~/g1_demo.sh    # once
~/g1_demo.sh                 # at the mapping start spot
~/g1_demo.sh -5 0.8 0        # elsewhere: rough X Y YAW
~/g1_demo.sh --no-reloc      # already localized
~/g1_demo.sh --dry-run       # no walking
```

Open `http://<robot-ip>:8080` on the laptop, press Arm, click the floor, Go there.

## After a robot restart (terminal C)

```bash
python3 REPO/tools/svc_list.py | grep -E "lidar_driver|unitree_slam"   # status = 0 running
python3 REPO/tools/svc_switch.py on
python3 REPO/tools/slam_tool.py reloc /home/unitree/test1.pcd            # at the start spot
python3 REPO/tools/slam_tool.py reloc /home/unitree/test1.pcd -5 0.8 0   # elsewhere (X Y YAW)
```

`errorCode 509` = guess too far off (needs about 1.5 m and 30°).

## Start the system

```bash
# A
ros2 launch g1_autonomy bringup.launch.py backend:=unitree network_interface:=eth0 use_depth:=true camera_view:=true
# B (after A prints "last 5 s: 50 poses")
ros2 launch g1_autonomy nav.launch.py map:=~/maps/room.yaml        # add bt:=simple for the plain tree
# D
ros2 launch g1_autonomy dashboard.launch.py map_pcd:=~/maps/mapping_points.pcd   # allow_control:=false = view only
```

## Drive

```bash
ros2 service call /cmd_vel_bridge/arm std_srvs/srv/Trigger
ros2 service call /cmd_vel_bridge/disarm std_srvs/srv/Trigger
python3 REPO/tools/goal_ahead.py 4 0            # 4 m ahead (second number = metres left)
python3 REPO/tools/goal_ahead.py --map -3.25 0.45
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"   # guard test, Nav2 not needed; Ctrl-C when stopped
```

Stop: remote, STOP on the dashboard, disarm, or Ctrl-C in A.

## Update to a new version

```bash
cd REPO && git pull
cd ~/g1_ws && colcon build --packages-select g1_autonomy && source install/setup.bash
python3 -I REPO/tests/test_core.py
```

Restart A, B and D; reload the dashboard with Ctrl+Shift+R.

## Checks (read-only)

| Check | Command |
| --- | --- |
| Robot pose | `ros2 topic echo --once /g1/odom` |
| Planner's view ahead | `python3 REPO/tools/costmap_peek.py local 3 2` |
| With the saved map | `python3 REPO/tools/costmap_peek.py global 4 2` |
| Route flipping | `python3 REPO/tools/plan_watch.py` |
| One camera picture | `ros2 run g1_autonomy camera_sender --once` |
| Depth camera mount | `python3 REPO/tools/depth_probe.py` |
| Who holds the cameras | `sudo fuser -v /dev/video*` |
| Leftover processes | `ps aux \| grep -E "g1_autonomy\|nav2" \| grep -v grep` |

## Backup

```bash
D=~/g1_auto_nav/$(date +%F_%H%M) && mkdir -p $D
cp -r REPO $D/ && cp -r ~/maps $D/ 2>/dev/null
tar czf $D.tar.gz -C ~/g1_auto_nav $(basename $D)
```

## New map

```bash
source /opt/ros/foxy/setup.bash && python3 REPO/tools/map_recorder.py   # terminal 1, Ctrl-C at the end
python3 REPO/tools/slam_tool.py start                                    # terminal 2
# walk the area with the remote
python3 REPO/tools/slam_tool.py save /home/unitree/test1.pcd
python3 REPO/tools/slam_tool.py close
python3 REPO/tools/pcd_tool.py to2d ~/maps/mapping_points.pcd ~/maps/room --z-offset 1.248 --crop 25 --min-hits 3
```

Saving to `test1.pcd` replaces the old map; use a new name to keep it.

## Shut down

1. STOP on the dashboard (or disarm).
2. Ctrl-C in D, B, A.
3. Put the robot in its resting mode with the remote.
4. Optional: `python3 REPO/tools/svc_switch.py off`.
