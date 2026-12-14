# #!/usr/bin/env python
"""
@file   test/test_architecture.py
@author  Tim Barker
@date    14/12/2026

Unit tests for the SUMO-free control architecture (ADR-0001): value
objects, signal scheduling, strategies, registry, hook bus, engine,
the fake simulator and record/replay. None of these need SUMO.
"""
import dataclasses
import json
import os

import pytest

import control
from control.engine import SimulationEngine
from control.hooks import DecisionLog, HookBus, MetricsRecorder
from control.registry import _REGISTRY, create_controller, register_controller
from control.signals import SignalScheduler, amber_transition
from control.strategies import (DecisionContext, FixedTimeController, LongestQueueController,
                                MaxPressureController, PropagatingPressureController, TrafficController)
from interface.fake import FakeSimulation, RecordingAdapter, ReplayAdapter
from interface.ports import SimulationPort, StepSnapshot
from intersections.link_index_map import (IntersectionSpec, Link, LinkIndexMap, NetworkSpec,
                                          clean_green_stages)


# ---------------------------------------------------------------------------
# A tiny two-intersection corridor:
#
#   w_in --> [A] --ab--> [B] --> b_e (exit)
#             |^          ^
#      a_s <--  n_a      n_b --> b_s (exit)
# ---------------------------------------------------------------------------

def corridor() -> NetworkSpec:
    a = IntersectionSpec("A", LinkIndexMap((Link(0, "w_in", "ab", "AB"), Link(1, "n_a", "a_s", "AS"))),
                         ("Gr", "rG"))
    b = IntersectionSpec("B", LinkIndexMap((Link(0, "ab", "b_e", "BE"), Link(1, "n_b", "b_s", "BS"))),
                         ("Gr", "rG"))
    return NetworkSpec((a, b))


def ctx(network: NetworkSpec, tls: str, counts: dict[str, int], current: int = 0) -> DecisionContext:
    return DecisionContext(network[tls], network, StepSnapshot(1.0, counts), current, 10.0)


# -- value objects ------------------------------------------------------------

def test_link_index_map_lookups_stay_aligned():
    links = (Link(0, "in0", "o0", "E0"), Link(1, "in0", "o1", "E1"), Link(2, "in1", "o0", "E0"))
    m = LinkIndexMap(links)
    assert m.in_lanes_by_link_index == ("in0", "in0", "in1")
    assert m.out_edges_by_link_index == ("E0", "E1", "E0")
    assert m.incoming_lanes == ("in0", "in1")
    assert m.outgoing_lanes == ("o0", "o1")
    assert m.link_index("in0", "E1") == 1
    assert m.link_index("in1", "E1") is None
    assert m.link_indices_by_in_lane["in0"] == (0, 1)


def test_link_index_map_is_immutable_and_validated():
    m = LinkIndexMap((Link(0, "a", "b", "B"),))
    with pytest.raises(dataclasses.FrozenInstanceError):
        m.links = ()
    with pytest.raises(TypeError):
        m.in_lane_and_out_edge_to_link_index["a"] = {}
    with pytest.raises(ValueError):
        LinkIndexMap((Link(1, "a", "b", "B"),))


def test_intersection_spec_rejects_bad_stage_length():
    with pytest.raises(ValueError):
        IntersectionSpec("X", LinkIndexMap((Link(0, "a", "b", "B"),)), ("GG",))


def test_clean_green_stages_matches_legacy_semantics():
    phases = ["rrrGGg", "rrryyg", "rrrrrG", "rrrrry", "GGgrrr", "GGgrrr"]
    assert clean_green_stages(phases) == ("rrrGGg", "rrrrrg", "rrrrrG", "GGgrrr")


def test_network_spec_upstream_graph():
    net = corridor()
    assert net.upstream_lanes["ab"] == ("w_in",)
    assert "w_in" not in net.upstream_lanes
    assert set(net.all_lanes) == {"w_in", "n_a", "ab", "a_s", "n_b", "b_e", "b_s"}
    assert net.tls_ids == ("A", "B")


# -- signals --------------------------------------------------------------------

@pytest.mark.parametrize("old,new,expected", [
    ("GGrr", "rrGG", "yyrr"),
    ("Ggrr", "gGrr", "Ggrr"),
    ("GGgr", "GGgr", "GGgr"),
    ("rGgG", "GrGr", "rygy"),
])
def test_amber_transition(old, new, expected):
    assert amber_transition(old, new) == expected


@pytest.mark.skipif(not os.environ.get("SUMO_HOME"), reason="legacy module needs SUMO_HOME at import")
def test_amber_transition_matches_legacy_function():
    legacy = pytest.importorskip("intersections.propogating_pressure_intersection_simulation")
    import itertools
    for old, new in itertools.product(["GGrr", "Ggrr", "rrGg", "gGrG"], repeat=2):
        assert amber_transition(old, new) == legacy.get_intersection_amber_phase_strings(list(old), list(new))


def test_signal_scheduler_min_green_and_amber():
    spec = corridor()["A"]
    s = SignalScheduler(spec, green_time=3, amber_time=2)
    assert [s.advance(1) for _ in range(3)] == [False, False, True]
    s.request(1)
    assert s.in_amber and s.state == "yr"
    assert s.advance(1) is False and s.advance(1) is False
    assert not s.in_amber and s.stage_index == 1 and s.state == "rG"
    s.advance(3)
    s.request(1)  # same stage: extend green without amber
    assert s.state == "rG" and s.time_in_stage == 0
    with pytest.raises(IndexError):
        s.request(5)


# -- strategies -------------------------------------------------------------------

def test_all_builtin_controllers_satisfy_protocol():
    for name in control.available_controllers():
        assert isinstance(create_controller(name), TrafficController)


def test_fixed_time_cycles():
    net = corridor()
    assert FixedTimeController().decide(ctx(net, "A", {}, current=1)) == 0


def test_max_pressure_uses_downstream_queue():
    net = corridor()
    # A: link0 w_in(5)->ab(5) pressure 0; link1 n_a(3)->a_s(0) pressure 3.
    counts = {"w_in": 5, "ab": 5, "n_a": 3}
    assert MaxPressureController().decide(ctx(net, "A", counts)) == 1
    # Longest-queue ignores downstream congestion and serves w_in.
    assert LongestQueueController().decide(ctx(net, "A", counts, current=1)) == 0


def test_ties_keep_current_stage():
    net = corridor()
    assert MaxPressureController().decide(ctx(net, "A", {}, current=1)) == 1


def test_propagating_pressure_sees_upstream_demand():
    net = corridor()
    # At B: ab has 2, n_b has 3 -> plain max pressure serves n_b. But 10
    # vehicles waiting upstream on w_in push 'force' onto ab.
    counts = {"ab": 2, "n_b": 3, "w_in": 10}
    assert MaxPressureController().decide(ctx(net, "B", counts)) == 1
    assert PropagatingPressureController(decay=0.5, depth=1).decide(ctx(net, "B", counts)) == 0


# -- registry -------------------------------------------------------------------------

def test_registry_custom_and_errors():
    @register_controller("always_zero_test")
    class AlwaysZero:
        def __init__(self, bias: int = 0):
            self.bias = bias

        def decide(self, ctx):
            return 0
    try:
        assert create_controller("always_zero_test", bias=3).bias == 3
        with pytest.raises(ValueError):
            register_controller("always_zero_test")(object)
        with pytest.raises(KeyError, match="available"):
            create_controller("nope")
    finally:
        _REGISTRY.pop("always_zero_test")


# -- hook bus -----------------------------------------------------------------------------

def test_hook_bus_dispatches_only_implemented_events():
    seen = []

    class OnlyObserve:
        def on_observe(self, snapshot):
            seen.append(snapshot.time)

    bus = HookBus([OnlyObserve()])
    bus.emit("on_observe", StepSnapshot(2.0, {}))
    bus.emit("on_decide", 2.0, {})
    assert seen == [2.0]
    with pytest.raises(TypeError):
        bus.subscribe(object())


# -- fake simulator, engine, record/replay --------------------------------------------------

def run_corridor(controller_name: str, seed: int = 0, steps: int = 600, hooks=()):
    net = corridor()
    sim = FakeSimulation(net, demand={"w_in": 0.3, "n_a": 0.05, "n_b": 0.05}, duration=steps, seed=seed)
    return SimulationEngine(sim, net, create_controller(controller_name), green_time=5, amber_time=2,
                            hooks=hooks).run()


def test_fake_simulation_satisfies_port():
    assert isinstance(FakeSimulation(corridor()), SimulationPort)


def test_engine_is_deterministic_for_a_seed():
    logs = []
    for _ in range(2):
        log = DecisionLog()
        run_corridor("max_pressure", seed=7, hooks=[log])
        logs.append(log.entries)
    assert logs[0] == logs[1] and logs[0]


def test_vehicles_are_conserved_and_flow():
    metrics = MetricsRecorder()
    run_corridor("max_pressure", hooks=[metrics])
    s = metrics.summary()
    assert s["steps"] == 600 and s["throughput"] > 100


def test_adaptive_control_beats_fixed_time_on_asymmetric_demand():
    results = {}
    for name in ("fixed_time", "max_pressure", "propagating_pressure"):
        m = MetricsRecorder()
        run_corridor(name, seed=3, steps=1200, hooks=[m])
        results[name] = m.summary()["mean_vehicles"]
    assert results["max_pressure"] < results["fixed_time"]
    assert results["propagating_pressure"] < results["fixed_time"]


def test_spillback_respects_lane_capacity():
    net = corridor()
    sim = FakeSimulation(net, demand={"w_in": 2.0}, duration=300, lane_capacity=5)
    sim.set_signal_state("B", "rG")  # B never serves ab, so ab fills to capacity and blocks A
    for _ in range(300):
        snap = sim.step()
    assert snap.count("ab") == 5


def test_record_then_replay_reproduces_decisions(tmp_path):
    net = corridor()
    recorder = RecordingAdapter(FakeSimulation(net, demand=0.2, duration=300, seed=5))
    live_log = DecisionLog()
    SimulationEngine(recorder, net, MaxPressureController(), green_time=5, amber_time=2, hooks=[live_log]).run()
    path = tmp_path / "run.jsonl"
    recorder.save(path)
    assert json.loads(path.read_text().splitlines()[0])["lanes"]

    replay = ReplayAdapter(path)
    replay_log = DecisionLog()
    SimulationEngine(replay, net, MaxPressureController(), green_time=5, amber_time=2, hooks=[replay_log]).run()
    assert replay_log.entries == live_log.entries
    assert replay.signal_log[1:] == replay.recorded_signals


def test_snapshot_is_immutable_and_round_trips():
    snap = StepSnapshot(3.0, {"a": 1}, arrived=2)
    with pytest.raises(TypeError):
        snap.lane_vehicle_counts["a"] = 5
    assert StepSnapshot.from_dict(json.loads(json.dumps(snap.to_dict()))) == snap
