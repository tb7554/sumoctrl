# #!/usr/bin/env python
"""
@file   interface/fake.py
@author  Tim Barker
@date    14/12/2026

SUMO-free adapters for ``interface.ports.SimulationPort``:

FakeSimulation
    A seeded point-queue network built from a ``NetworkSpec``. Each lane
    is a FIFO of vehicles, each tagged with the link (movement) it wants.
    The head vehicle discharges at a saturation flow only when its link
    is green and the receiving lane has space (head-of-line blocking and
    spillback, like a single-lane SUMO approach). Vehicles leaving onto a
    lane that is not controlled by any modelled intersection exit the
    network. Deterministic for a given seed.

RecordingAdapter
    Decorator: wraps any port and records every snapshot and signal
    command; ``save(path)`` writes JSON lines.

ReplayAdapter
    Replays a recording (open-loop): snapshots come from the file and
    signal commands are captured for comparison rather than applied.
"""
import json
import math
import random
from collections import deque
from collections.abc import Iterable, Mapping
from pathlib import Path

from interface.ports import StepSnapshot
from intersections.link_index_map import GREEN_CHARS, NetworkSpec


class FakeSimulation:

    def __init__(
        self,
        network: NetworkSpec,
        demand: Mapping[str, float] | float = 0.1,
        duration: float = 3600.0,
        step_length: float = 1.0,
        saturation_flow: float = 0.5,
        lane_capacity: int = 40,
        seed: int = 0,
    ) -> None:
        """``demand`` is arrivals per second, either one rate for every
        entry lane (a lane nothing in the network feeds) or a per-lane
        mapping. ``saturation_flow`` is discharge vehicles/s per lane."""
        self.step_length = step_length
        self._network = network
        self._duration = duration
        self._saturation_flow = saturation_flow
        self._lane_capacity = lane_capacity
        self._rng = random.Random(seed)
        self._time = 0.0

        self._links_by_lane: dict[str, tuple[tuple[str, int], ...]] = {}
        for spec in network:
            for lane, indices in spec.link_map.link_indices_by_in_lane.items():
                self._links_by_lane[lane] = tuple((spec.tls_id, i) for i in indices)

        entry_lanes = [lane for lane in self._links_by_lane if lane not in network.upstream_lanes]
        if isinstance(demand, Mapping):
            self._demand = dict(demand)
        else:
            self._demand = {lane: float(demand) for lane in entry_lanes}

        self._queues: dict[str, deque[int]] = {lane: deque() for lane in network.all_lanes}
        self._credit: dict[str, float] = dict.fromkeys(self._links_by_lane, 0.0)
        self._signal: dict[str, str] = {spec.tls_id: spec.stages[0] for spec in network}
        self._watched: tuple[str, ...] = network.all_lanes

    # -- SimulationPort -------------------------------------------------
    def watch_lanes(self, lanes: Iterable[str]) -> None:
        self._watched = tuple(lanes)

    def is_running(self) -> bool:
        return self._time < self._duration

    def set_signal_state(self, tls_id: str, state: str) -> None:
        self._signal[tls_id] = state

    def close(self) -> None:
        pass

    def step(self) -> StepSnapshot:
        dt = self.step_length
        for lane, rate in self._demand.items():
            for _ in range(self._poisson(rate * dt)):
                self._enqueue(lane)

        arrived = 0
        moves: list[tuple[str, str]] = []
        occupancy = {lane: len(q) for lane, q in self._queues.items()}
        for lane, links in self._links_by_lane.items():
            queue = self._queues[lane]
            if not queue:
                self._credit[lane] = 0.0
                continue
            self._credit[lane] = min(self._credit[lane] + self._saturation_flow * dt, 1.0 + self._saturation_flow * dt)
            position = 0
            while self._credit[lane] >= 1.0 and position < len(queue):
                tls_id, link_index = links[queue[position]]
                if self._signal[tls_id][link_index] not in GREEN_CHARS:
                    break
                out_lane = self._network[tls_id].link_map.links[link_index].out_lane
                if out_lane in self._links_by_lane and occupancy[out_lane] >= self._lane_capacity:
                    break
                occupancy[out_lane] = occupancy.get(out_lane, 0) + 1
                moves.append((lane, out_lane))
                self._credit[lane] -= 1.0
                position += 1

        for lane, out_lane in moves:
            self._queues[lane].popleft()
            if out_lane in self._links_by_lane:
                self._enqueue(out_lane)
            else:
                arrived += 1

        self._time += dt
        counts = {lane: len(self._queues.get(lane, ())) for lane in self._watched}
        return StepSnapshot(self._time, counts, arrived)

    # -- internals --------------------------------------------------------
    def _enqueue(self, lane: str) -> None:
        links = self._links_by_lane.get(lane)
        if links:
            self._queues[lane].append(self._rng.randrange(len(links)))

    def _poisson(self, lam: float) -> int:
        if lam <= 0:
            return 0
        threshold, k, p = math.exp(-lam), 0, 1.0
        while True:
            p *= self._rng.random()
            if p <= threshold:
                return k
            k += 1


class RecordingAdapter:
    """Wraps a port and records each snapshot together with the signal
    commands issued in response to it (``records[i]["signals"]``).
    Commands issued before the first step go to ``initial_signals``."""

    def __init__(self, inner) -> None:
        self._inner = inner
        self.step_length = inner.step_length
        self.records: list[dict] = []
        self.initial_signals: dict[str, str] = {}

    def watch_lanes(self, lanes: Iterable[str]) -> None:
        self._inner.watch_lanes(lanes)

    def is_running(self) -> bool:
        return self._inner.is_running()

    def set_signal_state(self, tls_id: str, state: str) -> None:
        target = self.records[-1]["signals"] if self.records else self.initial_signals
        target[tls_id] = state
        self._inner.set_signal_state(tls_id, state)

    def step(self) -> StepSnapshot:
        snapshot = self._inner.step()
        self.records.append({**snapshot.to_dict(), "signals": {}})
        return snapshot

    def close(self) -> None:
        self._inner.close()

    def save(self, path: str | Path) -> None:
        with open(path, "w") as f:
            for record in self.records:
                f.write(json.dumps(record) + "\n")


class ReplayAdapter:
    """Open-loop replay of a recording made by ``RecordingAdapter``."""

    def __init__(self, path_or_records: str | Path | list[dict], step_length: float = 1.0) -> None:
        if isinstance(path_or_records, list):
            records = path_or_records
        else:
            with open(path_or_records) as f:
                records = [json.loads(line) for line in f if line.strip()]
        self._records = records
        self._cursor = 0
        self.step_length = step_length
        # signal_log[0] holds commands issued before the first step;
        # signal_log[i] those issued in response to snapshot i (1-based).
        self.signal_log: list[dict[str, str]] = [{}]

    @property
    def recorded_signals(self) -> list[dict[str, str]]:
        return [r.get("signals", {}) for r in self._records]

    def watch_lanes(self, lanes: Iterable[str]) -> None:
        pass

    def is_running(self) -> bool:
        return self._cursor < len(self._records)

    def set_signal_state(self, tls_id: str, state: str) -> None:
        self.signal_log[-1][tls_id] = state

    def step(self) -> StepSnapshot:
        snapshot = StepSnapshot.from_dict(self._records[self._cursor])
        self._cursor += 1
        self.signal_log.append({})
        return snapshot

    def close(self) -> None:
        pass
