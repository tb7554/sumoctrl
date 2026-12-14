# #!/usr/bin/env python
"""
@file   intersections/link_index_map.py
@author  Tim Barker
@date    14/12/2026

Immutable value objects for signalised-intersection topology (pattern:
Value Object).

The legacy topology classes keep several parallel dicts/lists that must
stay index-aligned (in-lane by link index, out-lane by link index,
out-edge by link index, plus inverse maps). Here a single frozen
``Link`` record holds every attribute of a movement, so alignment
cannot drift, and ``LinkIndexMap`` derives every lookup from that one
tuple.

Pure Python: sumolib is only imported inside ``load_network_spec`` so the
module (and everything that consumes it) imports without SUMO installed.
"""
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from functools import cached_property
from types import MappingProxyType


GREEN_CHARS = frozenset("Gg")


@dataclass(frozen=True, slots=True)
class Link:
    """One controlled movement (link index) at a signalised intersection."""
    index: int
    in_lane: str
    out_lane: str
    out_edge: str


@dataclass(frozen=True)
class LinkIndexMap:
    """All link-index lookups for one intersection, derived from ``links``.

    ``links`` must be ordered by, and dense in, link index (0..n-1) - this
    is checked at construction."""
    links: tuple[Link, ...]

    def __post_init__(self) -> None:
        for expected, link in enumerate(self.links):
            if link.index != expected:
                raise ValueError(f"links must be dense and ordered by index; got {link.index} at {expected}")

    def __len__(self) -> int:
        return len(self.links)

    @cached_property
    def in_lanes_by_link_index(self) -> tuple[str, ...]:
        return tuple(link.in_lane for link in self.links)

    @cached_property
    def out_lanes_by_link_index(self) -> tuple[str, ...]:
        return tuple(link.out_lane for link in self.links)

    @cached_property
    def out_edges_by_link_index(self) -> tuple[str, ...]:
        return tuple(link.out_edge for link in self.links)

    @cached_property
    def incoming_lanes(self) -> tuple[str, ...]:
        """Deduplicated incoming lanes, in first-seen link order."""
        return tuple(dict.fromkeys(self.in_lanes_by_link_index))

    @cached_property
    def outgoing_lanes(self) -> tuple[str, ...]:
        return tuple(dict.fromkeys(self.out_lanes_by_link_index))

    @cached_property
    def in_lane_and_out_edge_to_link_index(self) -> Mapping[str, Mapping[str, int]]:
        nested: dict[str, dict[str, int]] = {}
        for link in self.links:
            nested.setdefault(link.in_lane, {})[link.out_edge] = link.index
        return MappingProxyType({lane: MappingProxyType(d) for lane, d in nested.items()})

    @cached_property
    def link_indices_by_in_lane(self) -> Mapping[str, tuple[int, ...]]:
        grouped: dict[str, list[int]] = {}
        for link in self.links:
            grouped.setdefault(link.in_lane, []).append(link.index)
        return MappingProxyType({lane: tuple(ix) for lane, ix in grouped.items()})

    def link_index(self, in_lane: str, out_edge: str) -> int | None:
        return self.in_lane_and_out_edge_to_link_index.get(in_lane, {}).get(out_edge)


@dataclass(frozen=True)
class IntersectionSpec:
    """Static description of one traffic-light-controlled intersection:
    its movements plus its green stages (SUMO state strings, one char per
    link index; amber/all-red phases removed)."""
    tls_id: str
    link_map: LinkIndexMap
    stages: tuple[str, ...]

    def __post_init__(self) -> None:
        if not self.stages:
            raise ValueError(f"{self.tls_id}: an intersection needs at least one green stage")
        for stage in self.stages:
            if len(stage) != len(self.link_map):
                raise ValueError(f"{self.tls_id}: stage {stage!r} length != {len(self.link_map)} links")

    def green_links(self, stage_index: int) -> tuple[int, ...]:
        return tuple(i for i, c in enumerate(self.stages[stage_index]) if c in GREEN_CHARS)


@dataclass(frozen=True)
class NetworkSpec:
    """All signalised intersections in a network, plus the lane graph
    implied by their links (which lanes feed which)."""
    intersections: tuple[IntersectionSpec, ...]
    _by_id: Mapping[str, IntersectionSpec] = field(init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        object.__setattr__(self, "_by_id", MappingProxyType({i.tls_id: i for i in self.intersections}))

    def __getitem__(self, tls_id: str) -> IntersectionSpec:
        return self._by_id[tls_id]

    def __iter__(self):
        return iter(self.intersections)

    def __len__(self) -> int:
        return len(self.intersections)

    @property
    def tls_ids(self) -> tuple[str, ...]:
        return tuple(self._by_id)

    @cached_property
    def all_lanes(self) -> tuple[str, ...]:
        lanes: dict[str, None] = {}
        for spec in self.intersections:
            lanes.update(dict.fromkeys(spec.link_map.incoming_lanes))
            lanes.update(dict.fromkeys(spec.link_map.outgoing_lanes))
        return tuple(lanes)

    @cached_property
    def upstream_lanes(self) -> Mapping[str, tuple[str, ...]]:
        """lane -> lanes that discharge directly into it through some link."""
        feeders: dict[str, dict[str, None]] = {}
        for spec in self.intersections:
            for link in spec.link_map.links:
                feeders.setdefault(link.out_lane, {})[link.in_lane] = None
        return MappingProxyType({lane: tuple(f) for lane, f in feeders.items()})


def clean_green_stages(phase_states: Iterable[str]) -> tuple[str, ...]:
    """Keep only phases that contain green, map every non-green character
    to 'r', and deduplicate preserving order (mirrors the legacy
    ``stages_as_dict(clean_stages=True)`` semantics)."""
    stages: dict[str, None] = {}
    for state in phase_states:
        if GREEN_CHARS & set(state):
            stages["".join(c if c in GREEN_CHARS else "r" for c in state)] = None
    return tuple(stages)


def load_network_spec(net_file: str) -> NetworkSpec:
    """Build a ``NetworkSpec`` from a SUMO .net.xml via sumolib."""
    from utils import add_sumo_tools_to_path
    add_sumo_tools_to_path()
    from sumolib import net

    net_obj = net.readNet(net_file, withPrograms=True, withConnections=True)
    specs = []
    for tls in net_obj.getTrafficLights():
        by_index: dict[int, Link] = {}
        for in_lane, out_lane, link_index in tls.getConnections():
            by_index.setdefault(link_index, Link(link_index, in_lane.getID(), out_lane.getID(),
                                                 out_lane.getEdge().getID()))
        links = tuple(by_index[i] for i in sorted(by_index))
        states = [phase.state for program in tls.getPrograms().values() for phase in program.getPhases()]
        specs.append(IntersectionSpec(tls.getID(), LinkIndexMap(links), clean_green_stages(states)))
    return NetworkSpec(tuple(specs))
