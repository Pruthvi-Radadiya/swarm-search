"""Load the scenario config (world, spawn poses, roles, targets) shared by all nodes."""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
import os
from typing import Optional

import yaml

DEFAULT_SCENARIO = "house_garden"
# Set to a YAML path to run a different scenario without rebuilding.
SCENARIO_ENV = "SWARM_SCENARIO_FILE"


@dataclass(frozen=True)
class SpawnPose:
    """Spawn pose in Gazebo ENU / shared_map."""

    x: float
    y: float
    z: float = 0.0


@dataclass(frozen=True)
class Rover:
    """A ground rover: namespace, spawn pose and pin role."""

    name: str
    spawn: SpawnPose
    role: Optional[str]  # "enemy", "medical" or None (frontiers only)


@dataclass(frozen=True)
class Target:
    """A target marker placed in the Gazebo world."""

    name: str
    x: float
    y: float
    cls: str


@dataclass(frozen=True)
class Geofence:
    """Drone software geofence in Gazebo ENU."""

    x_min: float
    x_max: float
    y_min: float
    y_max: float
    max_alt_m: float


@dataclass(frozen=True)
class Drone:
    """The aerial scout: model, spawn, flight envelope and tour."""

    model_name: str
    px4_sim_model: str  # PX4 airframe for SITL (PX4_SIM_MODEL)
    spawn: SpawnPose
    cruise_altitude_m: float
    takeoff_clearance_m: float  # climb this high before flying horizontally
    geofence: Geofence
    waypoints: tuple[tuple[float, float], ...]


@dataclass(frozen=True)
class Scenario:
    """Everything that must agree between Gazebo, launch files and nodes."""

    world: str
    drone: Drone
    rovers: tuple[Rover, ...]
    targets: tuple[Target, ...]

    @property
    def rover_names(self) -> list[str]:
        return [r.name for r in self.rovers]

    def rover(self, name: str) -> Rover:
        for r in self.rovers:
            if r.name == name:
                return r
        raise KeyError(f"unknown rover {name!r}")


def default_scenario_path() -> str:
    """Installed config path, or the SWARM_SCENARIO_FILE override."""
    override = os.environ.get(SCENARIO_ENV)
    if override:
        return override
    from ament_index_python.packages import get_package_share_directory

    return os.path.join(
        get_package_share_directory("explore_swarm"),
        "config",
        f"{DEFAULT_SCENARIO}.yaml",
    )


def _pose(d: dict) -> SpawnPose:
    return SpawnPose(float(d["x"]), float(d["y"]), float(d.get("z", 0.0)))


def parse_scenario(data: dict) -> Scenario:
    """Build a Scenario from the parsed YAML dict."""
    d = data["drone"]
    drone = Drone(
        model_name=d["model_name"],
        px4_sim_model=d["px4_sim_model"],
        spawn=_pose(d["spawn"]),
        cruise_altitude_m=float(d["cruise_altitude_m"]),
        takeoff_clearance_m=float(d["takeoff_clearance_m"]),
        geofence=Geofence(**{k: float(v) for k, v in d["geofence"].items()}),
        waypoints=tuple((float(x), float(y)) for x, y in d["waypoints"]),
    )
    rovers = tuple(
        Rover(name=name, spawn=_pose(r["spawn"]), role=r.get("role"))
        for name, r in data["rovers"].items()
    )
    targets = tuple(
        Target(t["name"], float(t["x"]), float(t["y"]), t["class"])
        for t in data["targets"]
    )
    return Scenario(world=data["world"], drone=drone, rovers=rovers, targets=targets)


def load_scenario_file(path: str) -> Scenario:
    with open(path, encoding="utf-8") as f:
        return parse_scenario(yaml.safe_load(f))


@lru_cache(maxsize=1)
def load_scenario() -> Scenario:
    """Load the active scenario once per process."""
    return load_scenario_file(default_scenario_path())
