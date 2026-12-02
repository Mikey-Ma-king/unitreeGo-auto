# Go2 circular and S-route automation

This guide covers the four route launchers. The legacy version uses RealSense
depth and an ONNX policy; the `auto` version follows robot pose and does not
use a camera or detect obstacles. Both use the same route tracking, controller
buttons, mode checks, and stop behavior.

## Choose and start a route

Run one launcher at a time from the repository root. If the file is not
executable, use `bash ./script.sh` instead of `./script.sh`.

| Version | Circle | S route | Camera/model |
|---|---|---|---|
| Legacy | `./run_dp_circle.sh` | `./run_dp_s_route.sh` | Required |
| Pose-following | `./run_dp_circle_auto.sh` | `./run_dp_s_route_auto.sh` | Not used |

Examples:

```bash
cd ~/unitree_ros2
./run_dp_circle_auto.sh --direction clockwise --radius 8
./run_dp_s_route_auto.sh --first-turn right --bend-radius 1 \
  --turnaround-radius 1 --outbound-distance 20
```

The legacy launchers accept the same route options. To validate arguments and
configuration without starting the controller, add `--check-config`.
`--config path/to/file.json` selects another configuration file. Explicit
command-line options override values in the JSON file.

Default settings are in [`route_configs/circle.json`](./route_configs/circle.json)
and [`route_configs/s_route.json`](./route_configs/s_route.json):

| Route | Options | Default |
|---|---|---|
| Circle | `--direction {clockwise,counterclockwise}`, `--radius METERS` | counterclockwise, 10 m |
| S route | `--first-turn {left,right}`, `--bend-radius METERS`, `--turnaround-radius METERS`, `--outbound-distance METERS` | left, 1 m, 1 m, 20 m |

Both routes repeat until stopped. The circle radius and S-route dimensions
describe the reference path, not a guarantee of the robot's actual trajectory.

## Controller and safety

The launchers start the UDP receiver and sender for you. The receiver sends a
`StandDown` request during initialization, so expect the robot to lie down;
restore it to `balanceStand` using your normal safe procedure before starting
the route. The sender forwards `/wirelesscontroller` to UDP port 37021. By
default it uses the `wlan0` IPv4 broadcast address; override this with
`ROUTE_CONTROLLER_INTERFACE` or `ROUTE_CONTROLLER_DESTINATION_IP`.
Do not start a second controller sender or another program that commands the
robot at the same time.

| Button | Action |
|---|---|
| **L2** | Start when the robot is in `balanceStand` (mode 1). |
| **L1** | Stop the route and send `StopMove`. |
| **R1** | Stop an active route, then request `RecoveryStand`. |
| **R2** | Stop an active route, then request `StandDown`. |

Button presses are edge-triggered: release before pressing again. The route
may run in modes 1 (`balanceStand`) and 3 (`locomotion`); entering another mode
stops it. State timeouts and route-tracking failures also stop the route.

**L1 and automatic failure handling are software stop requests, not a hardware
emergency stop.** There is no confirmation that the robot received `StopMove`
or has fully stopped. Keep an independent emergency-stop method ready, supervise
the robot, and test at low speed in a clear, level area. Do not rely on either
version for collision protection:

- The legacy version uses depth input and a learned ONNX policy, but this does
  not guarantee obstacle avoidance.
- The pose-following version has no camera or obstacle detection at all. It
  tracks the generated path from robot position and orientation only.

The route is generated in memory from the robot pose when L2 is pressed; it is
not published as a stream of target points. `/planner/v_cmd` contains velocity
commands, not route targets.

## Setup

The launchers default to ROS 2 Foxy, load the repository's
`cyclonedds_ws/install/setup.bash` (or `$HOME/cyclonedds_ws/install/setup.bash`),
and use the repository `.env` if present. To build the Unitree ROS messages
the first time:

```bash
cd ~/unitree_ros2
source /opt/ros/foxy/setup.bash
cd cyclonedds_ws
colcon build --packages-select unitree_api unitree_go
```

Legacy launchers additionally require the ONNX model at
`diffphysics_inference/nav_large_v_20d_smooth_lag.onnx` and the Python packages
in [`requirements.txt`](./requirements.txt), including `onnxruntime` and
`pyrealsense2`. The pose-following launchers do not require those packages or
the camera. All versions still require the ROS/Unitree messages and the
dependencies listed by their launcher checks.

Set `ROS_DISTRO` if using a distribution other than Foxy. Set
`ROUTE_TOPIC_DISCOVERY_TIMEOUT` to change the launcher's wait for robot topics
(default 20 seconds). The robot state topics and `/wirelesscontroller` must be
visible in the ROS graph before the launcher starts the control processes.

## Troubleshooting

- **No RealSense device:** This affects only the legacy launchers. Close other
  camera applications, then run `lsusb`, `rs-enumerate-devices`, and
  `realsense-viewer` directly in a desktop terminal. Do not prefix these
  commands with `bash`. In Viewer, enable Color or Depth to inspect the view;
  close Viewer before starting a route. If Ubuntu is in a VM/container, check
  USB passthrough. If `lsusb` sees the camera but the RealSense tools do not,
  check device permissions and librealsense/Python installation.
- **L2 does not start the route:** Confirm the robot reports mode 1,
  `/lf/sportmodestate` and `/lf/lowstate` are updating, and `/udp_controller`
  receives button messages. For example:
  `ros2 topic echo /udp_controller`.
- **Controller sender cannot start:** Check that the selected network interface
  has an IPv4 broadcast address with `ip -4 addr show dev wlan0`. Set
  `ROUTE_CONTROLLER_INTERFACE` for another interface, or set
  `ROUTE_CONTROLLER_DESTINATION_IP` to the receiver's address.
- **Route stops with a tracking error:** Stop and inspect the robot's position
  and orientation state, the route dimensions, and the available clear space.
  Do not increase speed to work around tracking errors.
- **Missing Unitree modules:** Build the `unitree_api` and `unitree_go` ROS
  packages above and source the workspace setup in the same environment.

`run.sh` and `run_dp.sh` are separate legacy workflows, not route launchers.
They run `git reset --hard` and `git pull`; inspect them and protect local
changes before using them.
