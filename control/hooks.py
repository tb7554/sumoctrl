# #!/usr/bin/env python
"""
@file   control/hooks.py
@author  Tim Barker
@date    14/12/2026

Step-lifecycle hooks (patterns: Observer + pipeline hooks).

Every engine step runs observe -> decide -> actuate. ``HookBus`` publishes
each stage to any number of subscribers; a hook implements only the
callbacks it cares about:

    on_start(engine)
    on_observe(snapshot)                 after the simulator stepped
    on_decide(time, {tls_id: stage})     decisions taken this step
    on_actuate(time, {tls_id: state})    signal states actually changed
    on_end(engine)

Metrics, logging and plotting live in hooks, so controllers stay pure.
"""
import csv
from collections.abc import Callable, Iterable
from pathlib import Path
from typing import Any

from interface.ports import StepSnapshot

EVENTS = ("on_start", "on_observe", "on_decide", "on_actuate", "on_end")


class HookBus:
    def __init__(self, hooks: Iterable[Any] = ()) -> None:
        self._subscribers: dict[str, list[Callable[..., None]]] = {e: [] for e in EVENTS}
        for hook in hooks:
            self.subscribe(hook)

    def subscribe(self, hook: Any) -> None:
        handlers = [e for e in EVENTS if callable(getattr(hook, e, None))]
        if not handlers:
            raise TypeError(f"{hook!r} implements none of {EVENTS}")
        for event in handlers:
            self._subscribers[event].append(getattr(hook, event))

    def emit(self, event: str, *args: Any) -> None:
        for handler in self._subscribers[event]:
            handler(*args)


class MetricsRecorder:
    """Network-level summary metrics for comparing controllers."""

    def __init__(self) -> None:
        self.queue_series: list[tuple[float, int]] = []
        self.throughput = 0
        self.stage_switches = 0

    def on_observe(self, snapshot: StepSnapshot) -> None:
        self.queue_series.append((snapshot.time, snapshot.total_vehicles))
        self.throughput += snapshot.arrived

    def on_actuate(self, time: float, states: dict[str, str]) -> None:
        self.stage_switches += sum("y" in s for s in states.values())

    def summary(self) -> dict[str, float]:
        queues = [q for _, q in self.queue_series]
        return {
            "steps": len(queues),
            "mean_vehicles": sum(queues) / len(queues) if queues else 0.0,
            "max_vehicles": max(queues, default=0),
            "throughput": self.throughput,
            "stage_switches": self.stage_switches,
        }

    def to_csv(self, path: str | Path) -> None:
        with open(path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["time", "vehicles_in_network"])
            writer.writerows(self.queue_series)


class DecisionLog:
    """Keeps every (time, tls_id, stage) decision - handy for regression tests."""

    def __init__(self) -> None:
        self.entries: list[tuple[float, str, int]] = []

    def on_decide(self, time: float, decisions: dict[str, int]) -> None:
        self.entries.extend((time, tls, stage) for tls, stage in sorted(decisions.items()))
