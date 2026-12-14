# #!/usr/bin/env python
"""
@file   interface/ports.py
@author  Tim Barker
@date    14/12/2026

The simulation port (pattern: Ports & Adapters / hexagonal architecture).

Controllers and the engine depend only on ``SimulationPort`` and the
immutable ``StepSnapshot`` it returns - never on traci directly. Adapters:

  - interface.traci_adapter.TraciAdapter   live SUMO via TraCI subscriptions
  - interface.fake.FakeSimulation          pure-python point-queue network
  - interface.fake.RecordingAdapter        decorator that logs snapshots
  - interface.fake.ReplayAdapter           replays a recorded run

This is the backtest-vs-live-broker split: the same controller code runs
against any of them.
"""
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Protocol, runtime_checkable


@dataclass(frozen=True)
class StepSnapshot:
    """Immutable view of the network after one simulation step."""
    time: float
    lane_vehicle_counts: Mapping[str, int]
    arrived: int = 0  # vehicles that left the network during this step

    def __post_init__(self) -> None:
        if not isinstance(self.lane_vehicle_counts, MappingProxyType):
            object.__setattr__(self, "lane_vehicle_counts", MappingProxyType(dict(self.lane_vehicle_counts)))

    def count(self, lane: str) -> int:
        return self.lane_vehicle_counts.get(lane, 0)

    @property
    def total_vehicles(self) -> int:
        return sum(self.lane_vehicle_counts.values())

    def to_dict(self) -> dict:
        return {"time": self.time, "arrived": self.arrived, "lanes": dict(self.lane_vehicle_counts)}

    @classmethod
    def from_dict(cls, d: Mapping) -> "StepSnapshot":
        return cls(time=d["time"], lane_vehicle_counts=d["lanes"], arrived=d.get("arrived", 0))


@runtime_checkable
class SimulationPort(Protocol):
    """What sumoctrl needs from a simulator."""

    step_length: float

    def watch_lanes(self, lanes: Iterable[str]) -> None:
        """Declare the lanes snapshots must cover (subscribe once, up front)."""

    def step(self) -> StepSnapshot:
        """Advance one step and return the resulting snapshot."""

    def is_running(self) -> bool:
        """False once the simulation has nothing left to do."""

    def set_signal_state(self, tls_id: str, state: str) -> None:
        """Apply a SUMO red/yellow/green state string to a traffic light."""

    def close(self) -> None:
        """Release the simulator."""
