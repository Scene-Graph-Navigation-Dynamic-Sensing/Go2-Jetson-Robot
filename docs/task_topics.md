# Command topics between the dashboard and the planner

The dashboard's **Ask the robot** box does not plan anything itself. It
publishes the text, and a planner answers. The planner is the scene graph
task node on the lab server (not written yet). Until then, `scripts/task_stub.sh`
runs a test planner on the Jetson that understands only `go to X Y`.

All three topics are `std_msgs/String` holding JSON, so they cross the Zenoh
bridge without custom message packages.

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

`text` is shown as is (at most 300 characters). Motion always goes through
Nav2 and the dashboard gate, so Stop and the speed limits hold whatever the
planner does.
