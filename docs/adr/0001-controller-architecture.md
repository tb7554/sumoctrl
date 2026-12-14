# ADR-0001: Strategy controllers behind a simulation port

**Status:** Accepted
**Date:** 2026-12-14
**Deciders:** Tim Barker

## Context

sumoctrl's control code (e.g. `intersections/propogating_pressure_intersection_simulation.py`)
mixes four concerns in one loop: reading SUMO state through per-lane `traci.*` calls,
the decision policy (max-pressure and its propagating variant), signal timing (amber
insertion, minimum green) and ad-hoc metrics. As a result:

- No policy can run, or be unit-tested, without a live SUMO process.
- Comparing algorithms means copying and editing the main loop.
- Topology lives in parallel dicts and lists that must stay index-aligned by hand
  (`*_to_indices` vs `*_to_indices_dict`), which has already caused the
  duplicate-ID bug in `IntersectionTopology`.
- `create/` and the experiment workflow were empty.

The problem has the same shape as a trading backtester: simulator ≈ market,
controller ≈ strategy, TraCI ≈ broker API. The same architecture should apply.

## Decision

Split the system into a pure core and adapters (hexagonal architecture), using these patterns:

| # | Pattern | Where | Role |
|---|---------|-------|------|
| 1 | **Strategy** | `control/strategies.py` | `TrafficController.decide(DecisionContext) -> stage_index`. Built in: `fixed_time`, `longest_queue`, `max_pressure`, `propagating_pressure`. |
| 2 | **Ports & Adapters** | `interface/ports.py`, `traci_adapter.py`, `fake.py` | `SimulationPort` protocol. Adapters: `TraciAdapter` (live SUMO), `FakeSimulation` (seeded point-queue network), `RecordingAdapter` (decorator) and `ReplayAdapter`. |
| 3 | **Observer + immutable snapshot** | `control/hooks.py`, `StepSnapshot` | One subscription refresh per step produces a frozen `StepSnapshot`. `HookBus` publishes it. |
| 4 | **Value Object** | `intersections/link_index_map.py` | Frozen `Link` / `LinkIndexMap` / `IntersectionSpec` / `NetworkSpec`. Every lookup is derived from one tuple of links, so nothing can drift out of alignment. |
| 5 | **Registry + config-driven runner** | `control/registry.py`, `experiments/runner.py` | `@register_controller("name")`. A YAML file sweeps scenarios × controllers × seeds into `results.csv`. |
| 6 | **Lifecycle hooks** | `control/engine.py`, `control/hooks.py` | `on_start / on_observe / on_decide / on_actuate / on_end`. Metrics and logging are hooks, never controller code. |
| 7 | **Builder** | `create/__init__.py` | `ScenarioBuilder(...).grid(...).random_trips(...).build(dir)` wraps `netgenerate` and `randomTrips.py`. |

Signal timing is a separate state machine (`control/signals.SignalScheduler`). A controller
only says *which* stage it wants. The scheduler owns *when* a decision is due, minimum
green and amber insertion.

## Options considered

### A: Keep the procedural loop and parameterise it
| Dimension | Assessment |
|---|---|
| Complexity | Low |
| Testability | Poor: still needs SUMO |
| Extensibility | Each new algorithm forks the loop |

### B: Strategy + port, pure core (chosen)
| Dimension | Assessment |
|---|---|
| Complexity | Medium: about 1,300 new lines, all small modules |
| Testability | High: 24 tests need no SUMO and run in under a second |
| Extensibility | A new policy is one class plus one decorator |

### C: Adopt an RL-style environment API (Gym/PettingZoo, e.g. sumo-rl)
| Dimension | Assessment |
|---|---|
| Complexity | Medium–High; adds dependencies |
| Fit | Built for learned per-agent policies. Network-aware heuristics such as propagating pressure need the whole-network view, which this API hides. |

A `SimulationPort` can be wrapped in a Gym env later, so B does not rule out C.

## Trade-off analysis

B adds indirection: a Protocol, a context object and an engine instead of a single
script. In return, the expensive part of research (comparing algorithms fairly across
seeds and scenarios) becomes a config file. `FakeSimulation` is deliberately crude:
point queues, no travel time, uniform turning. It suits fast iteration and tests, and
does not replace SUMO for results. The runner treats both as interchangeable backends.

## Evidence (first runs, 2026-12-14)

Live SUMO 1.29, 1 s step, green 10 s / amber 3 s, seed 1
(`experiments/configs/sumo_compare.yaml`). Mean trip travel time (s):

| scenario | fixed_time | max_pressure | propagating_pressure |
|---|---|---|---|
| bundled 10×10 lattice (7000 veh) | 232.6 | 168.5 | **153.5** |
| generated 4×4 grid (900 veh) | 109.3 | **90.8** | 115.8 |

Fake backend, 10×10 lattice, 3 seeds (`experiments/configs/smoke.yaml`). Mean vehicles in network:

| demand | fixed | longest_queue | max_pressure | propagating (0.5, depth 2) | propagating (0.8, depth 3) |
|---|---|---|---|---|---|
| 0.05 veh/s | 451.5 | 132.8 | 170.9 | 141.6 | 1259.1 |
| 0.12 veh/s | 2185.8 | 389.0 | 568.3 | 429.9 | 3609.9 |

Propagating pressure helps on the large lattice but hurts on the small grid. With high
decay and depth it gridlocks. Its parameters need tuning, which the runner now makes cheap.

## Consequences

- **Easier:** writing and testing new policies; parameter sweeps; reproducible runs
  (seeded fake simulator; record/replay of live runs); generating new scenarios.
- **Harder:** the legacy procedural modules now sit beside the new core. Until they are
  retired, two topology representations exist.
- **Revisit:**
  - Port `get_veh_link_index`-style per-vehicle movement queues into a
    `VehicleSubscription`-backed snapshot field, for movement-level (not lane-level) pressure.
  - Retire `IntersectionTopology` / `network_tls_logic` once nothing depends on them.
    The new `load_network_spec` is tested to agree with the legacy lane ordering on every TLS.
  - Add a Gym wrapper over `SimulationPort` if learned controllers are wanted.

## Action items
1. [x] Core: value objects, port, adapters, strategies, scheduler, hook bus, engine.
2. [x] Registry, experiment runner and example configs; `ScenarioBuilder`.
3. [x] Tests: `test/test_architecture.py` (no SUMO) and `test/test_sumo_integration.py`.
4. [ ] Multi-seed SUMO sweep with tuned propagating-pressure decay and depth.
5. [ ] Movement-level queues via vehicle subscriptions.
