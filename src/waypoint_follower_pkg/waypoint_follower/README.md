# waypoint_follower

Constant-speed lightweight waypoint follower for A-to-B wheelchair demo.

This is not full Nav2. It only:
1. Receives a single goal or a waypoint list.
2. Reads robot pose from TF.
3. Rotates toward the waypoint.
4. Moves forward at fixed command.
5. Stops when it reaches each waypoint.

## Required TF

For map-based demo with localization:

```txt
map -> odom -> base_link
```

If you do not have localization yet, you can change `global_frame` in the YAML from `map` to `odom`, but that becomes odom-only and will drift.

## Build

```bash
cd ~/ros2_ws
colcon build --packages-select waypoint_follower
source install/setup.bash
```

## Run

```bash
ros2 launch waypoint_follower waypoint_follower.launch.py
```

## Send one goal

```bash
ros2 topic pub --once /waypoint_follower/goal geometry_msgs/PoseStamped "
header:
  frame_id: 'map'
pose:
  position:
    x: 1.0
    y: 0.0
    z: 0.0
  orientation:
    w: 1.0
"
```

## Send multiple waypoints

```bash
ros2 topic pub --once /waypoint_follower/waypoints geometry_msgs/PoseArray "
header:
  frame_id: 'map'
poses:
- position:
    x: 1.0
    y: 0.0
    z: 0.0
  orientation:
    w: 1.0
- position:
    x: 1.0
    y: 1.0
    z: 0.0
  orientation:
    w: 1.0
- position:
    x: 2.0
    y: 1.0
    z: 0.0
  orientation:
    w: 1.0
"
```

## Cancel

```bash
ros2 topic pub --once /waypoint_follower/cancel std_msgs/Bool "{data: true}"
```

## twist_mux topic

Recommended output:

```txt
/waypoint_follower/cmd_vel
```

Add this to your twist_mux YAML:

```yaml
waypoint_follower:
  topic: /waypoint_follower/cmd_vel
  timeout: 0.5
  priority: 50
```

Then twist_mux should output the final `/cmd_vel` to your serial bridge / ESP32 pipeline.
