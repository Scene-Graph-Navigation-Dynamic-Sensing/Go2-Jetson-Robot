# Go2 Jetson robot

Code for the Jetson on our Unitree Go2 Air. The Jetson drives the robot, reads the
ZED 2i camera, and links the robot to the lab server, which builds and updates the
scene graph.

Status: plan only. Nothing here has run on the robot yet.

## What runs on the Jetson

- `go2_ros2_sdk` driver, connected to the Go2 over WebRTC
- ZED 2i through `zed-ros2-wrapper`: colour, depth and camera pose
- Nav2, so the robot avoids obstacles and stops if the server link drops
- A link to the server over Tailscale (planned: `zenoh-bridge-ros2dds`, which carries
  only the topics we list)

## Runs

**First run, offline.** The robot explores while the Jetson records colour, depth,
odometry and TF to an MCAP rosbag on its own disk. No network needed. Afterwards
one command copies the bag to the server, which builds the first scene graph.

**Later runs, online.** The server sends goals and receives a reduced camera and
depth stream, and updates the scene graph during the task. The Jetson's Nav2
carries out the goals.

## Planned contents

- `setup.sh`: installs everything and is safe to run again. Detects the JetPack
  version and picks the matching ZED SDK.
- Launch files: `robot`, `record`, `online`
- `upload_run.sh`: copies a recorded run to the server
- `update.sh` and systemd services, for remote updates

## Before work can start

- Jetson online on Tailscale, with SSH access, to read its JetPack version
- Lab server on Tailscale

## Safety

Motion commands from the server are checked on the Jetson. While the enclosure is
attached, moves that could damage it are refused, as in
[Go2-Control-Dashboard](https://github.com/Scene-Graph-Navigation-Dynamic-Sensing/Go2-Control-Dashboard).
