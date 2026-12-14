# CLAUDE.md

Guidance for AI assistants working on `sumoctrl`. Read this first before making
changes or answering questions about the codebase.

## What this is

`sumoctrl` is a Python library that extends **SUMO** (Simulation of Urban
Mobility) with higher-level control logic for research. It was originally built
to study decentralised algorithms but is designed to accommodate centralised
control and macroscopic-flow calculations as well. Two problem domains drive
the design:

1. Vehicle routing algorithms (`routes/`)
2. Intersection / traffic-light control algorithms (`intersections/`)

The high-level data flow is:

```
.net.xml  -> sumolib.net.readNet   -> road_network_object
road_network_object + traci subscriptions -> sumoctrl controllers
controllers  <->  traci  <->  sumo / sumo-gui
```

`sumolib` parses the network file into Python objects; `traci` is the live
control API. `sumoctrl` sits on top and orchestrates both.

### Control architecture (ADR-0001, 2026-12)

New control code follows `docs/adr/0001-controller-architecture.md`:
a pure core that never imports traci, plus adapters.

```
NetworkSpec (frozen value objects)  <- intersections/link_index_map.load_network_spec(net.xml)
SimulationPort  -> StepSnapshot     <- TraciAdapter | FakeSimulation | Recording/ReplayAdapter
SimulationEngine: observe -> decide (TrafficController strategy) -> actuate (SignalScheduler)
HookBus: on_start/on_observe/on_decide/on_actuate/on_end -> MetricsRecorder, DecisionLog, ...
control.registry: @register_controller("name") -> experiments/runner.py YAML sweeps
create.ScenarioBuilder: netgenerate + randomTrips -> new scenario dirs
```

Prefer this path for new algorithms: write a class with
`decide(ctx: DecisionContext) -> stage_index`, decorate it with
`@register_controller("my_policy")`, test it against `FakeSimulation`,
then add it to an experiment config.

## Repository layout

```
sumoctrl/
├── README.txt                    # Original short design notes (see header here first)
├── __init__.py                   # Empty; repo root doubles as the top-level package
├── control/                      # SUMO-free control core (ADR-0001)
│   ├── strategies.py             # TrafficController protocol + DecisionContext;
│   │                             #   fixed_time, longest_queue, max_pressure,
│   │                             #   propagating_pressure
│   ├── registry.py               # @register_controller / create_controller
│   ├── signals.py                # SignalScheduler (min green, amber) + amber_transition
│   ├── hooks.py                  # HookBus, MetricsRecorder, DecisionLog
│   └── engine.py                 # SimulationEngine: observe -> decide -> actuate loop
├── create/
│   └── ScenarioBuilder           # Builder over netgenerate + randomTrips.py -> .sumocfg
├── docs/adr/                     # Architecture decision records
├── experiments/
│   ├── runner.py                 # python -m experiments.runner <config.yaml>
│   └── configs/                  # smoke.yaml (fake backend), sumo_compare.yaml (live)
├── interface/
│   ├── getdata.py                # TraCI subscription wrappers:
│   │                             #   SumoSubscription, LaneSubscription, VehSubscription
│   ├── ports.py                  # SimulationPort protocol + frozen StepSnapshot
│   ├── traci_adapter.py          # TraciAdapter (live SUMO, one shared LaneSubscription)
│   └── fake.py                   # FakeSimulation (seeded point-queue network),
│                                 #   RecordingAdapter, ReplayAdapter
├── intersections/                # Core of the project (most working code lives here)
│   ├── controlled_intersection_container.py
│   │   └── BasicIntersectionContainer — owns a shared LaneSubscription
│   │     and dispatches per-step updates to member intersections.
│   ├── sumo_intersection_interface.py
│   │   └── IntersectionControllerInterface — per-intersection state:
│   │     incoming/outgoing lanes, link_index <-> lane maps, stage matrix,
│   │     current stage, queue lengths.
│   ├── extract_intersection_topology.py
│   │   └── IntersectionTopology — reads a .net.xml (with programs +
│   │     connections) and builds lane/edge/link-index lookup dicts for
│   │     every node in the network (TLS and non-TLS).
│   ├── link_index_map.py
│   │   └── Link / LinkIndexMap / IntersectionSpec / NetworkSpec — frozen
│   │     value objects; load_network_spec(net_file). Preferred over the
│   │     parallel-dict topology classes for new code.
│   ├── extract_tls_logic.py
│   │   └── network_tls_logic — dict- and numpy-matrix representations
│   │     of stages + compatible-phase matrices for TLS nodes only.
│   └── propogating_pressure_intersection_simulation.py
│       └── End-to-end example: runs sumo-gui, applies a propagating-
│         pressure max-pressure-style TLS controller each green cycle.
├── plot/                         # Matplotlib helpers for formatted publication plots
│   └── (functions live in plot/__init__.py: get_formatted_plot, format_plot_axis)
├── routes/                       # Placeholder for vehicle-routing algorithms.
├── runsim/
│   └── launch_sumo_process()     # Spawn sumo/sumo-gui via subprocess and init TraCI.
├── utils/
│   └── save_obj / load_obj       # pickle helpers
│       get_open_port             # free TCP port for TraCI
│       add_sumo_tools_to_path    # append $SUMO_HOME/tools to sys.path
└── test/
    ├── conftest.py               # pytest config: puts repo root + $SUMO_HOME/tools on sys.path.
    ├── test_units.py             # pytest unit tests: utils, plot, mocked interface.getdata,
    │                             # and the pure-python stages_to_compatible_phases_matrix.
    ├── test_architecture.py      # control core, value objects, fake sim, record/replay (no SUMO)
    ├── test_sumo_integration.py  # live SUMO: builder, TraciAdapter, runner (skips w/o SUMO)
    ├── test_interface.py         # Runnable smoke script (not pytest-style; excluded
    │                             # from collection via conftest.collect_ignore).
    └── test_scenario/            # Small self-contained SUMO scenario
                                  # (test.sumocfg + net + routes) used by test_interface.py
                                  # and the regression harness on the
                                  # pre-conversion-baseline branch.
```

Most subpackages have a docstring-style module header with author (Tim Barker)
and date — preserve that style when adding new files.

## Conventions

- **Python 3.10+.** `pyproject.toml` pins `requires-python = ">=3.10"`.
  Use primitive generics in type hints (`list[str]`, `dict[str, int]`,
  `X | None`) — no `from __future__ import annotations` or `typing.List`.
  Do not reintroduce `from __future__ import print_function, division`;
  the Py2 compat layer was removed in the 2026-04 port. The tag
  `python-2` pins the last Py2-compatible revision.
- **Absolute imports rooted at the repo.** Modules import siblings as
  `from interface import getdata`, `from utils import ...`, `from runsim
  import launch_sumo_process`, `from intersections.extract_intersection_topology
  import IntersectionTopology`. Scripts must therefore be run with the repo
  root on `PYTHONPATH` (usually by running from that directory). Do not
  convert these to relative `from .x import y` imports without reason — it
  breaks the `if __name__ == "__main__"` entry points.
- **SUMO_HOME discovery.** The canonical pattern is
  `utils.add_sumo_tools_to_path()`, which appends `$SUMO_HOME/tools` to
  `sys.path` (or exits if `SUMO_HOME` is unset). Call it *before* `import
  traci` or `from sumolib import net`. All in-tree modules that talk to
  SUMO now use this helper; do not hard-code `SUMO_HOME`.
- **Naming.** Long, descriptive, snake_case names that encode semantics
  (e.g. `network_intersection_input_lane_to_output_edge_to_link_index_dict`).
  Matching `_dict` / non-suffixed variants often coexist: dict keyed by
  id *and* an ordered list aligned with `self._network_intersection_ids`.
  Preserve both when extending.
- **Link indices.** A "link index" identifies a specific movement
  (in-lane, out-edge) at an intersection and is the primary key for
  queues, phases, and TLS stage strings. Keep `in_lane_and_out_edge_to
  _link_index` and inverse mappings in sync.
- **TLS stage strings.** Characters follow SUMO convention: `G` (priority
  green), `g` (permissive green / give-way), `r` (red), `y` (amber).
  `stages_to_compatible_phases_matrix` maps `r→0`, `g→giveway_value`
  (default 1), `G→1`. `get_intersection_amber_phase_strings` builds the
  transitional amber string between two green stages.
- **TraCI subscriptions.** Prefer subscribing through
  `interface.getdata.LaneSubscription` / `VehSubscription` over direct
  per-step `traci.lane.getXxx` calls — the container pattern in
  `BasicIntersectionContainer` assumes a single shared subscription that
  is refreshed once per step.
- **Pickle for caching.** Expensive topology objects are typically saved
  with `utils.save_obj` / `load_obj` (name is given without `.pkl`).

## Running simulations

Dependencies are declared in `pyproject.toml` (`requires-python = ">=3.10"`,
with `numpy` and `matplotlib` as runtime deps and `pytest` as a dev
optional-dependency). The library is not currently published; install
from the repo root with `pip install -e .[dev]` (packages are listed
explicitly under `[tool.setuptools]`; add new top-level packages there).
Also required:

- A working SUMO install with `$SUMO_HOME` exported so `sumolib` and
  `traci` are importable from `$SUMO_HOME/tools` (these are NOT listed
  as deps — they ship with SUMO itself).
- `sumo` / `sumo-gui` on `$PATH`

SUMO can also come from PyPI, which is how the cloud sandbox gets it:
`pip install eclipse-sumo` then
`export SUMO_HOME=$(python -c "import sumo; print(sumo.SUMO_HOME)")`.

Typical entry-point pattern (see `test/test_interface.py`):

```python
from utils import get_open_port, add_sumo_tools_to_path
from runsim import launch_sumo_process
from interface import getdata

add_sumo_tools_to_path()
import traci

port = get_open_port()
proc = launch_sumo_process("path/to/scenario.sumocfg", port,
                           sumo_binary="sumo-gui", gui_on=False)

lane_sub = getdata.LaneSubscription()
lane_sub.activate_subscription()           # defaults to all lanes, LAST_STEP_VEHICLE_ID_LIST

while traci.simulation.getMinExpectedNumber() > 0:
    traci.simulationStep()
    lane_sub.update_subscription_with_sumo()
    results = lane_sub.retrieve_subscription_results()

traci.close()
proc.wait()
```

Run from the repository root so the top-level package imports resolve:

```
cd /path/to/sumoctrl
python test/test_interface.py
```

The `test/` directory holds both pytest unit tests (`test_units.py`) and
a runnable SUMO smoke script (`test_interface.py`). Run the unit tests
with:

```
SUMO_HOME=/path/to/sumo pytest            # everything (testpaths = test/)
pytest test/test_architecture.py          # core only, no SUMO needed
```

Run controller comparisons with the experiment runner (writes
`results/<name>/results.csv` + per-run time series and SUMO outputs;
`results/` is gitignored):

```
python -m experiments.runner experiments/configs/smoke.yaml
python -m experiments.runner experiments/configs/sumo_compare.yaml --metric mean_travel_time
```

A pre-conversion regression harness (`test/test_regression_baseline.py`
+ `test/baseline_golden.pkl`) lives on the `pre-conversion-baseline`
branch and pins the `IntersectionTopology` output on
`test/test_scenario/test.net.xml` from before the Py3.10+ port. Rerun
it against new changes to detect unintended behaviour shifts in the
topology extraction path.

## Known rough edges (do not silently "fix" — confirm with user first)

Fixed during the 2026-04 Py3.10+ port:

- ~~missing colon in `controlled_intersection_container.py`~~ — fixed.
- ~~`sumo_intersection_interface.py` __init__ read-before-assign and
  missing `import traci`~~ — fixed; it is now an importable scaffold,
  but its `update_data` body is still research-grade and not tested.
- ~~`os.environ['SUMO_HOME'] = '/sumo'` hardcode~~ — removed everywhere
  in favour of `utils.add_sumo_tools_to_path()`.
- ~~`traci.trafficlights` deprecated alias~~ — updated to
  `traci.trafficlight`.

Fixed during the 2026-12 architecture work (ADR-0001):

- ~~`interface/getdata.py` `self.subscription_function` typo~~ — fixed;
  `activate_subscription` now works. Also fixed: a tuple of variable
  ids was double-wrapped, and `getSubscriptionResults` (which needs an
  object id in modern traci) is replaced by `getAllSubscriptionResults`.
- ~~`BasicIntersectionContainer.create_intersection` referenced an
  undefined name; `enable_lanes_subscription` put lists in a set~~ — fixed.
  `controlled_intersections_step` still calls `.step()`, which
  `IntersectionControllerInterface` does not define; prefer
  `control.engine.SimulationEngine` for new work.
- ~~`pip install -e .` failed (flat layout, multiple top-level packages)~~
  — packages are now listed in `pyproject.toml`.

Still outstanding (handle when the relevant code is next touched):

- `intersections/propogating_pressure_intersection_simulation.py` — the
  `__main__` block references an external `tls_logic` module that is
  not in the repo and hard-codes `/Users/tb7554/...` paths from the
  author's machine. It is currently gated with a `sys.exit(...)` +
  `# FIXME` at the top of the `if __name__ == "__main__":` branch so
  the module itself imports clean. Reinstating the demo means
  supplying a `tls_logic` module and parameterising the scenario paths.
- `intersections/extract_intersection_topology.py` —
  `set_intersection_in_and_out_lanes_and_ids` appends the last
  non-TLS `intersec_id` once per TLS instead of the current `tls_id`
  (see the loop near `for tls in net_obj._tlss`). This produces long
  runs of duplicate IDs in `_network_intersection_ids`. The regression
  golden file captures this as-is to keep comparisons honest.
- `intersections/extract_tls_logic.py` — `stages_as_dict` does
  `for stage_settings, _ in TLS._programs[program]._phases`, but
  modern sumolib yields `Phase` objects (not tuples). `network_tls_logic`
  therefore raises `TypeError` at construction time. The
  regression harness asserts this failure mode so fixes can be made
  intentionally and consistently.
- Filename typo: `propogating_pressure_intersection_simulation.py`
  (should be "propagating"). Keep the existing spelling unless the user
  asks for a rename; other files/commits reference it.
- `routes/__init__.py` and `intersections/__init__.py` remain empty
  placeholders.

## Git workflow

- Default branch: `master`.
- Tag `python-2` (if pushed) pins the last Python-2-compatible revision
  before the 2026-04 port. A `pre-conversion-baseline` branch on the
  remote carries the regression harness and the baseline
  `IntersectionTopology` pickle.
- Commit style observed in history is a single descriptive sentence or
  paragraph — no conventional-commits prefixes. Match the existing tone
  ("Added X and ...", "Updated to ...", "Created X ...").
- Do not create pull requests unless explicitly asked.

## When editing

- Read the target file first; many modules share long parallel dict/list
  data structures that must stay aligned.
- Preserve the module header docstring block (`@file`, `@author`,
  `@date`). Update the date when doing substantive edits.
- Do not re-add `from __future__` imports; the codebase is Python 3.10+
  only.
- If you add a new module that talks to SUMO, call
  `utils.add_sumo_tools_to_path()` before `import traci` / `from sumolib
  import net`, and do not hard-code `SUMO_HOME`.
- Prefer extending the subscription classes in `interface/getdata.py`
  over adding ad-hoc `traci.*.getXxx` loops inside controllers.
- Controllers in `control/` must stay traci-free: anything they need
  from the simulator goes through `SimulationPort` / `StepSnapshot`
  (extend both, plus `TraciAdapter` and `FakeSimulation`, together).
- Before making non-trivial changes to `extract_intersection_topology.py`,
  rerun the baseline regression test
  (`pytest test/test_regression_baseline.py`) from the
  `pre-conversion-baseline` branch — any diff in the golden pickle is
  a behaviour change you should be aware of.
