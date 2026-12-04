# philup

## With UI

Use the UI to walk through the bring-up sequence below.

## Without UI: Manual Bring-Up

# Philup Robot Bring-Up

Instructions for mapping an area, generating coverage waypoints, and running autonomous cleaning with Nav2.

## 1. Connect to the robot

```bash
ssh philup@philup.wifi.local.cmu.edu
```

In each new terminal connected to the robot, source the workspace:

```bash
cd ~/ros2_ws
source install/setup.bash
```

Keep long-running commands in separate terminals.

## 2. Close the servo

```bash
ros2 run philup_clean servo_close
```

## 3. Start the robot hardware

Keep this running during mapping and navigation.

```bash
ros2 launch philup_teleop bringup.launch.py
```

## 4. Start keyboard control

In a new terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Keep this terminal focused when driving.

## 5. Start SLAM

In a new terminal:

```bash
ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
  --params-file ~/ros2_ws/src/philup_teleop/config/mapper_params_online_async.yaml \
  -p use_sim_time:=false
```

Drive the robot around the area to build the map.

## 6. Record the ramp position

With SLAM still running, place the robot at the ramp in the position and orientation it should return to, then save the pose:

```bash
ros2 run philup_clean record_ramp save \
  "$HOME/ros2_ws/src/philup_clean/map/ramp_pose.json"
```

## 7. Save the map

With SLAM still running:

```bash
ros2 run nav2_map_server map_saver_cli \
  -f ~/ros2_ws/src/philup_clean/map/map \
  --ros-args -p free_thresh_default:=0.196
```

This saves `map.pgm` and `map.yaml`.

After saving, stop **SLAM** and **keyboard teleoperation** with `Ctrl+C` in their terminals. Leave hardware bring-up running.

## 8. Generate coverage waypoints

```bash
ros2 run philup_clean coverage_planner --ros-args \
  -p map_path:="$HOME/ros2_ws/src/philup_clean/map/map.pgm" \
  -p output_path:="$HOME/ros2_ws/src/philup_clean/map/waypoints.json" \
  -p robot_width:=0.254 \
  -p obstacle_clearance:=0.3 \
  -p ramp_file:="$HOME/ros2_ws/src/philup_clean/map/ramp_pose.json"
```

### Optional: preview the waypoints on your laptop

Run these commands on your **laptop**, outside the SSH session. These instructions assume `plot_waypoints.py` is in `~/waypoint_test`.

```bash
mkdir -p ~/waypoint_test

scp philup@philup.wifi.local.cmu.edu:~/ros2_ws/src/philup_clean/map/map.pgm \
  ~/waypoint_test/map.pgm

scp philup@philup.wifi.local.cmu.edu:~/ros2_ws/src/philup_clean/map/map.yaml \
  ~/waypoint_test/map.yaml

scp philup@philup.wifi.local.cmu.edu:~/ros2_ws/src/philup_clean/map/waypoints.json \
  ~/waypoint_test/waypoints.json

cd ~/waypoint_test

python3 plot_waypoints.py \
  --map map.yaml \
  --waypoints waypoints.json \
  --output waypoints_plot.png

xdg-open waypoints_plot.png
```

## 9. Start navigation and initialize the robot pose

On the **robot**, start Nav2:

```bash
ros2 launch philup_clean nav.launch.py
```

Keep this running. Once Nav2 is ready, ensure the robot is at the saved ramp position and orientation, then initialize its pose from another terminal:

```bash
ros2 run philup_clean record_ramp initialize \
  "$HOME/ros2_ws/src/philup_clean/map/ramp_pose.json"
```

### Optional: start the indicator lights

Run in a separate terminal:

```bash
sudo bash -c 'source /opt/ros/humble/setup.bash && source /home/philup/ros2_ws/install/setup.bash && PYTHONPATH=/home/philup/.local/lib/python3.10/site-packages:$PYTHONPATH ros2 run philup_clean eyes_node'
```

## 10. Start autonomous cleaning

This command starts waypoint execution. Make sure the robot is ready to move.

```bash
ros2 run philup_clean waypoint_adapter \
  /home/philup/ros2_ws/src/philup_clean/map/waypoints.json
```

The robot follows the generated coverage waypoints and returns to the saved ramp pose.
