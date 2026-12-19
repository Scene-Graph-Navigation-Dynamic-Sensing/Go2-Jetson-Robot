# Go2 Jetson robot

Code for the Jetson on our Unitree Go2 Air. The Jetson drives the robot, reads the
ZED 2 camera, and links the robot to the lab server, which builds and updates the
scene graph.

**Status (December 2026):** runs on a Jetson Orin Nano Super (L4T R39.2.1, ROS 2
Jazzy). Driving from the web dashboard, ZED mapping and localization, Nav2 and
autonomous frontier exploration have run on the real Go2. The server link and the
planner's task goals are tested end to end, but not yet with the robot driving to them.

```mermaid
flowchart LR
    subgraph server["Lab server (Tailscale)"]
        SG["Scene graph<br/>+ LLM planner"]
    end
    subgraph jetson["Jetson Orin Nano (on the robot)"]
        ZED["ZED 2<br/>RGB-D 640x360, 10 Hz"] -->|USB 3| ZT["ZED SDK tracking<br/>+ depth_grid"]
        ZT -->|"/map, map→odom"| NAV["Nav2"]
        LID["Go2 lidar /scan"] --> SBF["scan_body_filter"] --> NAV
        EXP["explorer<br/>(frontier planner)"] -->|NavigateToPose| NAV
        TG["task_goals"] -->|NavigateToPose| NAV
        NAV -->|cmd_vel| GATE["Safety gate<br/>0.2 m/s, 0.5 rad/s"]
        DASH["Web dashboard :8090"] --> GATE
        DASH -->|"/go2_jetson/explore"| EXP
        GATE --> DRV["go2_ros2_sdk driver"]
        REC["MCAP recorder<br/>~/go2_runs"]
    end
    DRV -->|"WebRTC, robot hotspot"| GO2["Unitree Go2 Air"]
    GO2 -->|odom, lidar| DRV
    SG <-->|"Zenoh: /task/goal, /task/status, heartbeat"| TG
```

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

## Autonomous exploration

The robot maps a room it has never seen, for the first scene graph. Tick **ZED
camera**, **Build map** and **Navigation**, press **Resume**, then **Explore**. The
button publishes `start` / `stop` on `/go2_jetson/explore`. Progress is on
`/go2_jetson/exploration` (latched JSON), and each goal is one JSON line in
`~/go2_runs/explore_logs/`.

`go2_jetson/explorer.py` runs the planner from the Isaac sim unchanged
(`frontier.py` = `navigation/exploration.py` in the main repo, FUEL-style). Each round
it reads `/map`, picks the next viewpoint, sends it to Nav2, and plans again with the
new depth (receding horizon).

```mermaid
stateDiagram-v2
    direction LR
    [*] --> Look: Explore
    Look: Look around<br/>(3 x 120° turns)
    Frontier: Frontier viewpoints<br/>(reveal unknown floor)
    Closer: Closer looks<br/>(surfaces within 1.5 m)
    Home: Walk back to start
    Look --> Frontier
    Frontier --> Frontier: goal done or skipped
    Frontier --> Closer: no frontier left, or<br/>3 views added < 0.5 m²
    Closer --> Closer: next surface
    Closer --> Home: 85% seen close,<br/>or nothing reachable
    Frontier --> Home: 15 min, or 4 failures in a row
    Home --> [*]
```

The planner in the sim (Replica room_0). The same code runs on the robot: unknown is
grey, free white, obstacles blue. The red line is the path to the next viewpoint; the
dashed line is the tour through the closer-look viewpoints.

![Frontier planner in the Isaac sim, room_0](docs/images/explore_planner_sim_room_0.png)

Robustness steps taken over from the sim (details in the module docstring):

| Step | What it does |
|---|---|
| Step out | Closer than 0.25 m to an obstacle, the robot first walks straight to 0.32 m clearance (Nav2 cannot plan from there) |
| Stuck cancel | Less than 0.25 m (or 30°) progress in 40 s cancels the goal |
| Reach check | A viewpoint counts only if the robot ends within 0.5 m of it |
| Own timeouts | Frontier 180 s, closer look 90 s, look 45 s, home 240 s |
| Area bound | Only the area within 6 m of the start counts |
| Behaviour tree | `config/bt_go2_navigate.xml`: back-up at 0.2 m/s (the gate's limit), 30 s for back-up and spin |

**Lidar hits on the body.** In explore_11 (2026-12-18), most `/scan` messages
had points inside the robot's own footprint. Nav2 saw an obstacle under the robot
and every goal failed. `scan_body_filter` now removes ranges inside the footprint
plus 5 cm before the costmaps see them.

```mermaid
xychart-beta
    title "Scans with points inside the footprint"
    x-axis ["explore_9", "explore_11"]
    y-axis "share of /scan messages (%)" 0 --> 60
    bar [2, 53]
```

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
  - `go2_jetson/explorer.py`, `frontier.py`: autonomous exploration
  - `go2_jetson/zed_mapping.py`, `zed_localization.py`, `depth_grid.py`: map and
    position from the ZED
  - `go2_jetson/scan_body_filter.py`: removes the lidar's hits on the robot
  - `go2_jetson/task_goals.py`: drives to the server planner's targets
  - `config/nav2_zed.yaml`, `bt_go2_navigate.xml`: Nav2 on the ZED map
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
- **Speeds:** Nav2 with the ZED map (`nav2_zed.yaml`) tops out at 0.2 m/s and
  0.5 rad/s, the gate's limits, because of the enclosure.

## Safety

The enclosure on the robot's back limits what is allowed, as in
[Go2-Control-Dashboard](https://github.com/Scene-Graph-Navigation-Dynamic-Sensing/Go2-Control-Dashboard):
`ENCLOSURE_ATTACHED=true` in `robot.env` refuses tilting moves, and flips, jumps and
dances are never allowed from the server. The Unitree remote and app are not limited
by this code. Keep the remote in hand on every run.
