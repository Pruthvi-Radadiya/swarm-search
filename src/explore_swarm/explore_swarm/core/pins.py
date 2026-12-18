"""Detected-pin queue: dedupe, per-rover claims and clearing."""

import math
from typing import Optional

PIN_MATCH_M = 1.5  # detections closer than this are the same target

Pin = tuple[float, float, str]  # (x, y, class)


class PinBook:
    """
    Pins waiting for a rover, which rover claimed which pin, and cleared pins.

    A cleared pin is remembered so later detections of the same target are
    ignored.
    """

    def __init__(self, match_m: float = PIN_MATCH_M):
        self.match_m = match_m
        self.detected: list[Pin] = []
        self.cleared: set[tuple[float, float]] = set()
        self.claims: dict[str, Pin] = {}  # rover ns -> pin it is handling

    def add(self, x: float, y: float, cls: str) -> Optional[Pin]:
        """Queue a detection; return the new pin, or None if known or cleared."""
        xy = (round(x, 2), round(y, 2))
        if xy in self.cleared:
            return None
        if any(math.hypot(xy[0] - px, xy[1] - py) < self.match_m for px, py, _ in self.detected):
            return None
        pin = (xy[0], xy[1], cls)
        self.detected.append(pin)
        return pin

    def clear_near(self, x: float, y: float, default_cls: str = 'enemy') -> Pin:
        """Mark the pin near (x, y) as handled; drop it from the queue and claims."""
        match = next(
            (p for p in self.detected if math.hypot(x - p[0], y - p[1]) < self.match_m),
            (round(x, 2), round(y, 2), default_cls),
        )
        mx, my = match[0], match[1]
        self.cleared.add((round(mx, 2), round(my, 2)))
        self.detected = [
            p for p in self.detected if math.hypot(p[0] - mx, p[1] - my) >= self.match_m
        ]
        for ns, claim in list(self.claims.items()):
            if math.hypot(claim[0] - mx, claim[1] - my) < self.match_m:
                del self.claims[ns]
        return match

    def unclaimed(self) -> list[Pin]:
        claimed = set(self.claims.values())
        return [p for p in self.detected if p not in claimed]


class ArrivalTimer:
    """
    How long each rover has stayed near its claimed pin.

    Used for the confirm fallback: the pin is cleared without a vision confirm
    only after the role rover has waited near it for a while, so the camera
    gets time to face/spin and confirm first.
    """

    def __init__(self, near_m: float):
        self.near_m = near_m
        self._since: dict[str, tuple[Pin, float]] = {}  # ns -> (pin, first time near)

    def waited(self, ns: str, pin: Optional[Pin], dist: float, now: float) -> float:
        """Return seconds ns has been within near_m of pin (0 if not near)."""
        if pin is None or dist > self.near_m:
            self._since.pop(ns, None)
            return 0.0
        held = self._since.get(ns)
        if held is None or held[0] != pin:
            self._since[ns] = (pin, now)
            return 0.0
        return now - held[1]
