"""Which robot actions the server may ask for. Plain Python, so it is easy to test.

The server moves the robot only through Nav2 goals and these named actions. It never
sends raw velocity or webrtc_req (see config/zenoh_robot.json5).
"""

import json

SPORT = "rt/api/sport/request"
STOP_MOVE = 1003
BALANCE_STAND = 1002

# name: (api id, harmful with the enclosure attached, follow-up api id)
# Same ratings as commands.py in Go2-Control-Dashboard. Flips, jumps, dances and
# rearing moves are not listed at all, so they are always refused.
ACTIONS = {
    "stop": (STOP_MOVE, False, None),
    "balance_stand": (BALANCE_STAND, False, None),
    "stand_up": (1004, False, BALANCE_STAND),
    "lie_down": (1005, False, None),
    "rise_sit": (1010, False, None),
    "sit": (1009, True, None),
    "hello": (1016, True, None),
}


class Refused(Exception):
    pass


def parse(text):
    """Server message to an action name. Accepts "stop" or {"action": "stop"}."""
    text = text.strip()
    if text.startswith("{"):
        try:
            data = json.loads(text)
        except ValueError:
            raise Refused("message is not valid JSON")
        name = data.get("action") if isinstance(data, dict) else None
    else:
        name = text
    if not isinstance(name, str) or not name:
        raise Refused('expected {"action": "<name>"}')
    return name


def check(name, enclosure_attached):
    """Return (api id, follow-up api id or None), or raise Refused with the reason."""
    if name not in ACTIONS:
        raise Refused(f"'{name}' is not an allowed action. Allowed: {', '.join(ACTIONS)}")
    api, harmful, then = ACTIONS[name]
    if harmful and enclosure_attached:
        raise Refused(f"'{name}' tilts the body and is blocked while the enclosure is attached")
    return api, then
