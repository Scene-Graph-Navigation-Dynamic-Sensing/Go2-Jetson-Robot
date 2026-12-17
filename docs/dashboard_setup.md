# Jetson dashboard setup

This setup runs the full original dashboard: Go2 camera/lidar/telemetry, driving,
postures, tricks, gaits, acrobatics, body tilt, obstacle avoidance, light/sound,
custom commands and optional mapping/Nav2. The original enclosure guards and
confirmations remain. Robot IP is supplied on Connect; installation needs no robot.
ZED, server streaming and scene graph processing remain separate stages.

## Layout

- `~/Go2-Jetson-Robot`: maintained hardware scripts and ROS package.
- `~/Go2-Control-Dashboard`: browser UI/backend.
- `~/ros2_ws`: existing Go2 SDK workspace (leave its source unchanged).
- `~/go2/ros_venv`: existing Python 3.12 driver dependencies.
- `~/robot_ws`: small overlay containing this repository's ROS package.
- `~/.local/state/go2/dashboard-environment.txt`: recorded versions and paths.

Observed platform: Orin Nano Super, Ubuntu 24.04, ROS Jazzy, L4T 39.2.1,
Go2 driver commit b440609. ZED SDK 5.6.1 is present but unused here.

## First setup

Clone both repositories beside each other, then:

```bash
cd ~/Go2-Jetson-Robot
scripts/setup_dashboard.sh
```

This reuses installed dependencies, creates a private ignored `robot.env` if
missing, builds only `go2_jetson`, and checks readiness. It does not run the full
`setup.sh`, install ZED, change system packages, connect a robot, or install a boot
service. Inspect `robot.env` if your workspace or Python paths differ. Existing
configuration is preserved. Domain 42 is the default; reserve 100 for simulation.

## Start and open

On the Jetson:

```bash
cd ~/Go2-Jetson-Robot
scripts/start.sh dashboard
```

On the laptop, leave this command running:

```bash
ssh -N -L 8090:127.0.0.1:8090 jetson
```

Open http://localhost:8090. The web server binds only to Jetson loopback by default.
No password is built in: retain the SSH tunnel for access.

Put the robot and Jetson on the phone hotspot, find the robot's current IPv4 in
the Unitree app, close that app, and enter the address in the dashboard. The last
entered address is remembered by that browser; edit it whenever DHCP changes it.
If firmware needs a key, put `ROBOT_AES_KEY` in private `robot.env`, or use the
existing private `~/go2/aes_key` file. Never commit keys.

Connect launches `scripts/dashboard_driver.sh <IP> <slam> <nav2>`. It owns exactly one driver
process group and a control gate. The dashboard refuses to start another visible
driver; an exclusive file lock also prevents duplicate managed launches. If an
external driver is running, stop it before using this dashboard profile.

Wait for live telemetry, then press Resume. Resume only enables fresh input;
it does not stand up or replay old driving. All original action panels are
available, with enclosure guards and acrobatics unlock enforced in both the
backend and ROS gate. The gate imports the same dashboard `commands.py` catalog;
it has no separate reduced action list. Driving is capped at 0.2 m/s in the horizontal
plane and 0.5 rad/s. Release the drive input to halt. Stop latches until Resume.
Everyone can Stop; only the active browser operator can issue other commands.
The lease ends on page closure or after two seconds without an operator heartbeat.
Driving commands expire after 0.4 seconds. The ROS gate independently watches
command expiry and one-second telemetry freshness. Custom sport/obstacle-avoidance
velocity requests are capped and expire too. The driver's direct joystick input
is disabled so it cannot bypass the gate.

Build map starts slam_toolbox with the installed Go2 mapping configuration.
Navigation starts Nav2 using this repository's distro-specific parameters.
Nav2 velocity goes through the smoother into `/go2/input/navigation`, then the
same gate. Stop cancels NavigateToPose and NavigateThroughPoses goals; manual
input preempts navigation. A new map needs Build map; navigation without mapping
requires an existing source of `/map` and `map -> odom` localization TF.
No autonomous goal is sent simply by enabling these checkboxes. Hardware mapping,
localization quality and autonomous driving still need physical validation.

Disconnect stops the driver processes owned by the dashboard. Ctrl+C also cleans
up those processes. The supplied user service can start the dashboard at boot.

For a persistent terminal-independent dashboard, install the supplied user unit:

```bash
mkdir -p ~/.config/systemd/user
cp systemd/go2-dashboard.service ~/.config/systemd/user/
systemctl --user daemon-reload
loginctl enable-linger "$USER"
systemctl --user enable --now go2-dashboard
```

Do not run the terminal launcher at the same time. Manage it with:

```bash
systemctl --user status go2-dashboard
journalctl --user -u go2-dashboard -n 50
systemctl --user restart go2-dashboard
systemctl --user stop go2-dashboard
```

Enable plus lingering starts the dashboard at boot without a login. The driver
still starts only when Connect is pressed. The deployed Jetson has both enabled.

The software Stop still requires a working robot link. Physical stopping and
posture behavior must be verified with the Unitree remote available before a run.
The new gate applies to the dashboard profile. Older `robot`, `record`, and
`online` modes retain their original gate and need integration before autonomy.

## Checks without a robot

```bash
cd ~/Go2-Jetson-Robot
scripts/check_dashboard.sh
source scripts/env.sh
python3 -m unittest discover -s go2_jetson/test -v
cd ~/Go2-Control-Dashboard
~/go2/ros_venv/bin/python test_server.py
~/go2/ros_venv/bin/python test_managed.py
~/go2/ros_venv/bin/python test_commands.py
~/go2/ros_venv/bin/python test_images.py
```

Wire-level gate verification uses simulated telemetry and must run in a separate,
local-only ROS domain, without a robot driver:

```bash
cd ~/Go2-Jetson-Robot
source scripts/env.sh
ROS_DOMAIN_ID=43 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GO2_GATE_TEST_ISOLATED=1 \
  python3 -m unittest discover -s go2_jetson/test -p test_dashboard_gate_ros.py -v
```

Optional Nav2 configuration can be checked without a driver or robot using a
synthetic map, scan and transforms. This sends no goal:

```bash
ROS_DOMAIN_ID=43 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GO2_GATE_TEST_ISOLATED=1 \
  python3 tools/check_dashboard_navigation.py
```

To preview the dashboard with simulated sensors, use a different port:

```bash
cd ~/Go2-Control-Dashboard
DASHBOARD_PYTHON=~/go2/ros_venv/bin/python ./run.sh --demo --port 8091
```

Tunnel port 8091 separately if needed. Demo mode does not connect to ROS or run a driver.

## Updating

Keep both Git checkouts under version control. After reviewing and applying a
hardware change, run `scripts/setup_dashboard.sh` to rebuild the overlay, then
restart the dashboard. Do not run `git pull` over uncommitted deployment changes.
