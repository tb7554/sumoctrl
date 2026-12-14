# #!/usr/bin/env python
"""
@file   test/test_sumo_integration.py
@author  Tim Barker
@date    14/12/2026

Integration tests that need a SUMO install ($SUMO_HOME with tools/, and
the sumo / netgenerate binaries). Skipped otherwise. With SUMO from PyPI:

    pip install eclipse-sumo
    export SUMO_HOME=$(python -c "import sumo; print(sumo.SUMO_HOME)")
"""
import os
import shutil
from pathlib import Path

import pytest

SUMO_HOME = os.environ.get("SUMO_HOME")
HAS_SUMO = bool(SUMO_HOME) and (shutil.which("sumo") or Path(SUMO_HOME, "bin", "sumo").exists())
pytestmark = pytest.mark.skipif(not HAS_SUMO, reason="needs SUMO_HOME and the sumo binary")

TEST_NET = Path(__file__).parent / "test_scenario" / "test.net.xml"


@pytest.fixture(scope="module")
def lattice():
    from intersections.link_index_map import load_network_spec
    return load_network_spec(str(TEST_NET))


def test_load_network_spec_on_lattice(lattice):
    assert len(lattice) == 100
    spec = lattice["1/1"]
    assert len(spec.link_map) == 12
    assert spec.stages[0] == "rrrGGgrrrGGg"
    assert all(set(stage) <= set("Ggr") for s in lattice for stage in s.stages)


def test_link_index_map_agrees_with_legacy_topology(lattice):
    """For TLS nodes the legacy IntersectionTopology stores the same
    link-index-ordered in/out lanes; the new value objects must agree."""
    from intersections.extract_intersection_topology import IntersectionTopology
    legacy = IntersectionTopology(str(TEST_NET))
    for spec in lattice:
        assert list(spec.link_map.in_lanes_by_link_index) == legacy._network_intersection_input_lanes_to_indices_dict[spec.tls_id]
        assert list(spec.link_map.out_lanes_by_link_index) == legacy._network_intersection_output_lanes_to_indices_dict[spec.tls_id]


def test_scenario_builder_and_live_engine(tmp_path):
    import control
    from control.engine import SimulationEngine
    from control.hooks import MetricsRecorder
    from create import ScenarioBuilder
    from interface.traci_adapter import TraciAdapter
    from intersections.link_index_map import load_network_spec

    paths = ScenarioBuilder("g2").grid(2, length=120).random_trips(period=2.0, end=200, seed=1).build(tmp_path)
    assert paths.net.exists() and paths.routes.exists() and paths.sumocfg.exists()
    network = load_network_spec(str(paths.net))
    assert len(network) == 4

    metrics = MetricsRecorder()
    port = TraciAdapter(str(paths.sumocfg), extra_args=("--no-step-log", "true", "--no-warnings", "true"),
                        end_time=300)
    SimulationEngine(port, network, control.create_controller("max_pressure"), green_time=8, amber_time=3,
                     hooks=[metrics]).run()
    summary = metrics.summary()
    assert summary["steps"] > 100
    assert summary["throughput"] > 20
    assert summary["stage_switches"] > 0


def test_experiment_runner_mixed_backends(tmp_path):
    from experiments.runner import ExperimentConfig, ExperimentRunner, summarise
    config = ExperimentConfig.from_mapping({
        "name": "t",
        "output": str(tmp_path),
        "seeds": [1],
        "scenarios": [
            {"name": "lattice_fake", "backend": "fake", "net": str(TEST_NET), "demand": 0.05, "duration": 300},
            {"name": "g2", "backend": "sumo", "end_time": 200,
             "build": {"grid": {"nx": 2, "length": 120}, "random_trips": {"period": 2.0, "end": 150}}},
        ],
        "controllers": ["fixed_time", {"name": "propagating_pressure", "label": "pp", "params": {"decay": 0.3}}],
    })
    rows = ExperimentRunner(config).run()
    assert len(rows) == 4
    assert (tmp_path / "results.csv").exists()
    sumo_rows = [r for r in rows if r["backend"] == "sumo"]
    assert all(r["mean_travel_time"] > 0 for r in sumo_rows)
    assert "lattice_fake" in summarise(rows)
