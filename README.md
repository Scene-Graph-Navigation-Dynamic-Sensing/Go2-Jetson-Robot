# Go2 Jetson robot

Code for the Jetson on our Unitree Go2 Air. The Jetson drives the robot, reads the
ZED 2 camera, and links the robot to the lab server, which builds and updates the
scene graph.

**Status:** the full dashboard setup builds on the Jetson under ROS 2 Jazzy.
Control policy, simulated dashboard behavior, and the ROS gate have automated
checks. Robot connectivity, sensor feeds and physical movement still need hardware
validation. The full navigation/ZED/server stack below remains a prototype.

## Dashboard first (current hardware milestone)

Use [the dashboard setup guide](docs/dashboard_setup.md) for the Jazzy/Orin setup:

```bash
scripts/setup_dashboard.sh
scripts/start.sh dashboard
```

This reuses `~/ros2_ws` and `~/go2/ros_venv`, builds only the small hardware
overlay, and leaves the robot disconnected until Connect is pressed. Robot IP
is entered at runtime and can change with the phone hotspot. ZED and the server link are not required; mapping and Nav2 are optional. The complete dashboard uses its original action catalog and enclosure guards.
The shared gate enforces 0.2 m/s and 0.5 rad/s limits and explicit Resume.
The mapping and Nav2 checkboxes start optional local ROS components through
that same gate; autonomous movement still needs physical validation.
Hardware movement remains to be validated with the real robot.

Camera and recording from the dashboard (branch `feat/zed-camera`, needs the
ZED wrapper built in `ZED_WS`): tick **ZED camera** to start the camera with its
mount TF (`ZED_MOUNT`), and type a **Record** run name to write an MCAP bag of
`record_topics.txt` to `~/go2_runs/<date>_<time>_<name>`. With **Build map** on,
**Save map** stores the map in `~/go2_maps` and in the run folder.
Recording stops on Disconnect. Convert a run for the scene graph pipeline with
`scripts/prepare_go2_bag.py` in the main repository.

Maps and the robot's position come from the ZED SDK by default (`MAP_SOURCE=zed`
in `robot.env`, `go2_jetson/zed_mapping.py`): its positional tracking (GEN_3, IMU,
Go2 leg odometry as the motion prior, area memory for loop closure) gives the
pose, `zed_localization` turns it into `map -> odom` (the Go2 driver keeps
`odom -> base_link`), and `depth_grid` builds `/map` from ZED depth. Build map and
Use saved map start the ZED by themselves. A saved map is `<name>.area` (the ZED
relocalizes in it) plus `<name>.pgm/.yaml` (the grid). Set `BASE_HEIGHT` so the
map's floor is at z = 0. The health panel shows the tracking state; while the
ZED is lost, `map -> odom` stops and Nav2 stops with it. `MAP_SOURCE=lidar` keeps
slam_toolbox on the Go2 lidar.

**Use saved map** localizes on a map saved earlier. With **Navigation** on, the Map tab
takes a click (and a drag to aim) as a Nav2 goal. The dashboard also lists and
deletes runs and maps, edits `ZED_MOUNT` in `robot.env`, and shows topic rates
and Jetson load. `dashboard_driver.sh` takes named arguments
(`slam= nav2= zed= record= map=`) and still accepts the older positional form.

**Ask the robot** (the command box) publishes the text on `/task/command` and
shows what the planner reports on `/task/status`; see
[docs/task_topics.md](docs/task_topics.md).

The full-stack setup below is for subsequent milestones.

## What runs on the Jetson

- `go2_ros2_sdk` driver, connected to the Go2 over WebRTC (Wi-Fi)
- ZED 2 through `zed-ros2-wrapper`: colour and depth at 640x360, 10 Hz
- ZED SDK tracking and a depth grid: builds a map on the first run, localizes on it later
- Nav2, so the robot avoids obstacles and stops if the server link drops
- A safety gate: the only way the server can make the robot do anything besides
  driving to a goal
- `zenoh-bridge-ros2dds`: carries the listed topics to the server over Tailscale

## Install

Needs a Jetson with JetPack 6 (Ubuntu 22.04, ROS 2 Humble) or JetPack 7 (Ubuntu 24.04,
ROS 2 Jazzy), and internet for this step only.

```bash
git clone https://github.com/Scene-Graph-Navigation-Dynamic-Sensing/Go2-Jetson-Robot.git
cd Go2-Jetson-Robot
./setup.sh
```

`setup.sh` reads the JetPack version and installs the matching ROS 2, the ZED SDK
(5.6 by default), Nav2, slam_toolbox, the Zenoh bridge and the ZED ROS wrapper, then
builds everything in `~/robot_ws`. It reuses a `go2_ros2_sdk` build it finds in your
home folder. It is safe to run again. `scripts/check.sh` shows what is installed and
reachable.

Then edit `robot.env`: `ROBOT_IP`, `SERVER`, `SERVER_SSH`, `SERVER_RUNS_DIR`, and
`ZED_MOUNT` (measure where the camera sits on the robot).

## Use

```bash
scripts/start.sh robot              # driver, camera and gate: check that it all works
scripts/start.sh record kitchen     # first run, offline: drive with the remote
scripts/save_map.sh kitchen         # before stopping the recording
scripts/upload_run.sh               # later, when online: copy the run to the server
scripts/start.sh online kitchen     # later runs: Nav2 and the server link
```

**First run, offline.** `record` maps the place with slam_toolbox and records colour,
depth, lidar, odometry and TF to an MCAP rosbag in `~/go2_runs/`. No network needed.
`save_map.sh` keeps the map for later runs in `~/go2_maps/`. `upload_run.sh` copies
the run to the server, where the scene graph is built from it.

**Later runs, online.** The robot localizes on the saved map and connects to the
server. The server sends Nav2 goals in the map frame and a heartbeat. If the heartbeat
stops for 3 seconds, the robot cancels its goals and stops.

**Updates.** `scripts/update.sh` pulls this repo and rebuilds. `scripts/install_service.sh`
starts `scripts/start.sh robot` at boot.

## Server side

On the lab server (also on Tailscale):

```bash
zenoh-bridge-ros2dds -c server/zenoh_server.json5 -d <domain>   # robot topics appear here
python3 server/heartbeat.py                                     # keeps the robot's link alive
python3 server/heartbeat.py --goal 1.0 0.0 0.0                  # test: one Nav2 goal
```

Use a ROS domain other than the Isaac sim's (100), so robot and sim never mix.

The server can send these actions on `/server/action` (`std_msgs/String`, e.g.
`{"action": "stand_up"}`): `stop`, `stand_up`, `balance_stand`, `lie_down`,
`rise_sit`, and with the enclosure off also `sit` and `hello`. Everything else is
refused. Raw velocity and `webrtc_req` do not cross the link at all.

## Files

- `setup.sh`, `robot.env.example`
- `scripts/`: start, save_map, upload_run, update, check, install_service, env
- `go2_jetson/`: ROS package
  - `launch/robot|record|online.launch.py`
  - `go2_jetson/gate_node.py`, `safety.py`: the safety gate (tests in `test/`)
  - `config/nav2_params.yaml` (Humble, from go2_ros2_sdk, slowed to 0.4 m/s),
    `nav2_params_jazzy.yaml` (made by `tools/make_nav2_jazzy.py`),
    `slam_localization.yaml`, `zed_override.yaml`, `record_topics.txt`,
    `zenoh_robot.json5`
- `server/`: Zenoh config and heartbeat for the server

## Known risks for the first run

- **Jazzy (JetPack 7):** `go2_ros2_sdk` is only tested on Ubuntu 22.04. Its build or
  `twist_mux` may need changes on Jazzy.
- **ZED topics:** checked on the Jetson with the wrapper built from `master` on
  2026-12-17: colour is `/zed/zed_node/rgb/color/rect/image` (and `/compressed`),
  depth is `/zed/zed_node/depth/depth_registered`. A newer wrapper may rename them
  again: compare `ros2 topic list` with `record_topics.txt` and the Zenoh configs.
- **Camera mount:** `ZED_MOUNT` defaults to placeholder values.
- **Speeds:** Nav2 tops out at 0.4 m/s and 0.8 rad/s because of the enclosure.

## Safety

The enclosure on the robot's back limits what is allowed, as in
[Go2-Control-Dashboard](https://github.com/Scene-Graph-Navigation-Dynamic-Sensing/Go2-Control-Dashboard):
`ENCLOSURE_ATTACHED=true` in `robot.env` refuses tilting moves, and flips, jumps and
dances are never allowed from the server. The Unitree remote and app are not limited
by this code. Keep the remote in hand on every run.
