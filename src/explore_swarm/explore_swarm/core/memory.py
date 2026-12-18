"""
Frontier memory: timed blacklist and visit counts (pattern 3).

Distinguishes a transient failure (hold for a while) from an unreachable
obstacle shadow (reached twice without clearing -> long hold).
"""

import math

BLACKLIST_RADIUS = 0.6  # meters, bigger than the goal-to-frontier offset

# Nav2 NavigateToPose result status codes
STATUS_SUCCEEDED = 4
STATUS_CANCELED = 5
STATUS_ABORTED = 6

HOLD_ABORTED_S = 60.0  # Nav2 aborted
HOLD_CANCELLED_S = 90.0  # cancelled (mostly the stuck watchdog)
HOLD_FIRST_VISIT_S = 60.0  # reached once: let it clear before anyone returns
HOLD_SHADOW_S = 600.0  # reached twice and still a frontier: unreachable shadow
VISIT_MATCH_M = 0.8
SHADOW_VISITS = 2


class Blacklist:
    """Points no robot should be sent to until their hold expires."""

    def __init__(self, radius_m: float = BLACKLIST_RADIUS):
        self.radius_m = radius_m
        self._entries = []  # (x, y, expires_at)

    def add(self, x: float, y: float, expires_at: float):
        self._entries.append((x, y, expires_at))

    def contains(self, x: float, y: float, now: float) -> bool:
        self._entries = [e for e in self._entries if e[2] > now]
        return any(math.hypot(x - bx, y - by) < self.radius_m for bx, by, _ in self._entries)

    def __len__(self):
        return len(self._entries)


class VisitCounter:
    """How many times a robot has arrived at (roughly) the same frontier."""

    def __init__(self, match_m: float = VISIT_MATCH_M):
        self.match_m = match_m
        self._counts = {}  # (x, y) of first visit -> count

    def record(self, x: float, y: float) -> int:
        """Count one more arrival near (x, y) and return the new total."""
        for (vx, vy), count in self._counts.items():
            if math.hypot(x - vx, y - vy) < self.match_m:
                self._counts[(vx, vy)] = count + 1
                return count + 1
        self._counts[(x, y)] = 1
        return 1


def arrival_hold_s(visit_count: int) -> float:
    """Blacklist hold after a robot reaches a frontier goal."""
    return HOLD_SHADOW_S if visit_count >= SHADOW_VISITS else HOLD_FIRST_VISIT_S


def failure_hold_s(status: int) -> float:
    """Blacklist hold after a frontier goal fails or is cancelled."""
    return HOLD_ABORTED_S if status == STATUS_ABORTED else HOLD_CANCELLED_S
