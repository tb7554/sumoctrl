# #!/usr/bin/env python
"""
@file   control/strategies.py
@author  Tim Barker
@date    14/12/2026

Traffic-light control policies (pattern: Strategy).

A controller is anything with ``decide(ctx) -> stage_index``. It sees an
immutable ``DecisionContext`` (the intersection's spec, the network spec
and the latest ``StepSnapshot``) and never talks to traci, so every
policy is unit-testable without SUMO and interchangeable by name via
``control.registry``.
"""
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Protocol, runtime_checkable

from control.registry import register_controller
from interface.ports import StepSnapshot
from intersections.link_index_map import IntersectionSpec, NetworkSpec


@dataclass(frozen=True)
class DecisionContext:
    spec: IntersectionSpec
    network: NetworkSpec
    snapshot: StepSnapshot
    current_stage: int
    time_in_stage: float


@runtime_checkable
class TrafficController(Protocol):
    def decide(self, ctx: DecisionContext) -> int: ...


def _argmax_prefer_current(scores: list[float], current: int) -> int:
    """Highest score; ties keep the current stage (avoids needless amber)."""
    best = max(scores)
    if scores[current] >= best:
        return current
    return scores.index(best)


@register_controller("fixed_time")
class FixedTimeController:
    """Cycles through the stages in order, one stage per decision."""

    def decide(self, ctx: DecisionContext) -> int:
        return (ctx.current_stage + 1) % len(ctx.spec.stages)


@register_controller("longest_queue")
class LongestQueueController:
    """Serves the stage whose green links have the most queued vehicles."""

    def decide(self, ctx: DecisionContext) -> int:
        scores = []
        for stage in range(len(ctx.spec.stages)):
            lanes = {ctx.spec.link_map.links[i].in_lane for i in ctx.spec.green_links(stage)}
            scores.append(float(sum(ctx.snapshot.count(lane) for lane in lanes)))
        return _argmax_prefer_current(scores, ctx.current_stage)


class _PressureBase:
    """Max-pressure scaffolding: stage score = sum over its green links of
    weight(link) * (q_in(in_lane) - q_out(out_lane)), weight 1 for 'G' and
    ``giveway_value`` for 'g'. Subclasses choose how the upstream queue
    q_in is measured; q_out is always the raw downstream count."""

    def __init__(self, giveway_value: float = 1.0) -> None:
        self.giveway_value = giveway_value

    def queues(self, ctx: DecisionContext) -> Mapping[str, float]:
        return ctx.snapshot.lane_vehicle_counts

    def decide(self, ctx: DecisionContext) -> int:
        q = self.queues(ctx)
        raw = ctx.snapshot.lane_vehicle_counts
        links = ctx.spec.link_map.links
        scores = []
        for stage in ctx.spec.stages:
            score = 0.0
            for i, char in enumerate(stage):
                if char in "gG":
                    weight = 1.0 if char == "G" else self.giveway_value
                    score += weight * (q.get(links[i].in_lane, 0) - raw.get(links[i].out_lane, 0))
            scores.append(score)
        return _argmax_prefer_current(scores, ctx.current_stage)


@register_controller("max_pressure")
class MaxPressureController(_PressureBase):
    """Classic lane-count max-pressure (Varaiya 2013, lane-aggregated)."""


@register_controller("propagating_pressure")
class PropagatingPressureController(_PressureBase):
    """Max-pressure on queues inflated by upstream demand: a lane's
    effective queue is its own count plus ``decay`` times the effective
    queues of the lanes that feed it, to ``depth`` hops. This is the idea
    behind intersections/propogating_pressure_intersection_simulation.py
    (queues push 'force' forward through the network), expressed on the
    lane graph so it needs no per-vehicle route lookups."""

    def __init__(self, decay: float = 0.5, depth: int = 2, giveway_value: float = 1.0) -> None:
        super().__init__(giveway_value)
        self.decay = decay
        self.depth = depth
        self._cache_key: tuple[int, float] | None = None
        self._cache: dict[str, float] = {}

    def queues(self, ctx: DecisionContext) -> Mapping[str, float]:
        key = (id(ctx.snapshot), ctx.snapshot.time)
        if key != self._cache_key:
            self._cache_key, self._cache = key, self._effective_queues(ctx.network, ctx.snapshot)
        return self._cache

    def _effective_queues(self, network: NetworkSpec, snapshot: StepSnapshot) -> dict[str, float]:
        effective = {lane: float(n) for lane, n in snapshot.lane_vehicle_counts.items()}
        upstream = network.upstream_lanes
        for _ in range(self.depth):
            effective = {
                lane: snapshot.count(lane) + self.decay * sum(effective.get(u, 0.0) for u in upstream.get(lane, ()))
                for lane in effective
            }
        return effective
