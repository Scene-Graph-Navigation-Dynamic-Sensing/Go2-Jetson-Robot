# Command topics between the dashboard and the planner

The dashboard's **Ask the robot** box does not plan anything itself. It
publishes the text, and a planner answers. The planner is the scene graph
planner on the lab server (`scripts/robot_planner.py` in the main repository).
It sends the chosen target on `/task/goal`, and `scripts/task_goals.sh` on the
Jetson drives there with Nav2. Without the server, `scripts/task_stub.sh` runs a
test planner on the Jetson that understands only `go to X Y`. Run one planner
at a time.

All three topics are `std_msgs/String` holding JSON, so they cross the Zenoh
bridge without custom message packages.

## The link

The Jetson runs `scripts/zenoh_link.sh`: zenoh-bridge-ros2dds (1.10.2, in
`~/.local/bin`) as a client that dials `SERVER:ZENOH_PORT` from `robot.env`
(the lab server elgin, `100.110.199.98:7447`, over Tailscale). Only the topics
in `config/zenoh_robot.json5` cross. The server needs no ROS: `robot_link` in
the main repository listens on its Tailscale address and reads and writes the
CDR payloads with rosbags. Check the link with
`python scripts/robot_link_test.py` on the server: the dashboard then shows
"Planner online (server link test)" and echoes commands back.

## /task/command (dashboard -> planner)

```json
{"id": 7, "text": "find the white vase", "time": 1797510000.5}
```

`id` counts up per dashboard start. `text` is at most 200 characters, with
runs of spaces folded. Only the window that controls the robot can send.

## /task/cancel (dashboard -> planner)

```json
{"id": 7}
```

The planner stops that command. The dashboard also cancels its own Nav2 goal.

## /task/status (planner -> dashboard)

```json
{"id": 7, "state": "walking", "text": "Going to table_0", "planner": "scene graph planner"}
```

| state | meaning |
|---|---|
| `idle` | heartbeat, at least every 2 s; not shown. Without it the dashboard reports the planner offline and refuses commands |
| `planning` | reading the command, choosing a place |
| `walking` | Nav2 is driving to a place |
| `looking` | turning or waiting at a place to check for the target |
| `found` | the target was seen; `text` says where |
| `not_found` | a place had no target; planning the next one follows |
| `done` | the command finished |
| `failed` | the command cannot be done; `text` says why |
| `canceled` | stopped on request |

## /task/goal (server planner -> Jetson)

```json
{"id": 7, "x": 2.41, "y": -0.83, "z": 0.45, "stop_distance": 1.0,
 "node": "table_0", "label": "table", "planner": "scene graph planner"}
```

The target object's centre in the map frame, so the scene graph must come
from a run recorded on the same saved map the robot localizes in.
`task_goals` picks where to stand: a free cell of `/map` about `stop_distance`
from the target, at least 0.4 m from obstacles (0.3 m if nothing else fits),
nearest the robot, facing the target. It reports `walking`, then `done` or
`failed`, on `/task/status`, and cancels the Nav2 goal on `/task/cancel`.

`text` is shown as is (at most 300 characters). Motion always goes through
Nav2 and the dashboard gate, so Stop and the speed limits hold whatever the
planner does.
