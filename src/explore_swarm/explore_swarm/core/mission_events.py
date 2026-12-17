"""
Mission events for the demo video: who found or cleared which target.

/detected_pins and /target_confirmed carry only the pin (position + class);
which robot found it is not in them. aerial_scout_node and rover_vision_node
also publish one std_msgs/String line per event on MISSION_EVENTS_TOPIC:

    found <class> <finder> <x> <y>      finder: drone | TB3_1 | TB3_2 | TB3_3
    cleared <class> <rover> <x> <y>

The bag records it (bringup record:=true) and camera_wall draws a banner on
that robot's camera tile. Nothing in the mission logic reads it.
"""

from typing import NamedTuple, Optional

MISSION_EVENTS_TOPIC = "/mission_events"
KINDS = ("found", "cleared")


class MissionEvent(NamedTuple):
    kind: str  # found | cleared
    cls: str  # enemy | medical
    robot: str  # drone | TB3_X
    x: float
    y: float


def format_event(kind: str, cls: str, robot: str, x: float, y: float) -> str:
    if kind not in KINDS:
        raise ValueError(f"unknown mission event kind {kind!r}")
    return f"{kind} {cls} {robot} {x:.2f} {y:.2f}"


def parse_event(text: str) -> Optional[MissionEvent]:
    """Parse one event line; None if it is not one."""
    parts = text.split()
    if len(parts) != 5 or parts[0] not in KINDS:
        return None
    try:
        return MissionEvent(parts[0], parts[1], parts[2], float(parts[3]), float(parts[4]))
    except ValueError:
        return None
