# #!/usr/bin/env python
"""
@file   experiments/runner.py
@author  Tim Barker
@date    14/12/2026

Run a sweep of scenarios x controllers x seeds from one config file and
write a tidy results table (one row per run) plus per-run time series.

    python -m experiments.runner experiments/configs/smoke.yaml

Config keys (YAML or JSON; paths are relative to the config file):

    name: smoke
    output: ../../results/smoke   # default: results/<name> under cwd
    max_steps: 1800               # optional cap per run
    green_time: 10
    amber_time: 3
    seeds: [1, 2]
    scenarios:
      - name: lattice_fake        # pure-python, no SUMO binary needed
        backend: fake
        net: ../../test/test_scenario/test.net.xml
        demand: 0.08              # veh/s per entry lane
        duration: 1800
      - name: lattice_sumo        # live SUMO via TraCI
        backend: sumo
        sumocfg: ../../test/test_scenario/test.sumocfg
        sumo_args: ["--step-length", "1"]
        end_time: 1200
      - name: grid3               # generated with create.ScenarioBuilder
        backend: sumo
        build: {grid: {nx: 3, length: 150}, random_trips: {period: 1.5, end: 600}}
    controllers:
      - fixed_time
      - name: propagating_pressure
        label: pp_decay_0.3
        params: {decay: 0.3}

Controllers are resolved by name through control.registry, so a new
strategy only needs ``@register_controller("my_policy")`` to be usable.
"""
import argparse
import csv
import itertools
import json
import statistics
import sys
import time
import xml.etree.ElementTree as ET
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import control
from control.engine import SimulationEngine
from control.hooks import MetricsRecorder


@dataclass(frozen=True)
class ControllerConfig:
    name: str
    params: Mapping[str, Any] = field(default_factory=dict)
    label: str = ""

    @property
    def display(self) -> str:
        return self.label or self.name

    @classmethod
    def parse(cls, raw: str | Mapping[str, Any]) -> "ControllerConfig":
        if isinstance(raw, str):
            return cls(raw)
        return cls(raw["name"], dict(raw.get("params", {})), raw.get("label", ""))


@dataclass(frozen=True)
class ExperimentConfig:
    name: str
    scenarios: tuple[Mapping[str, Any], ...]
    controllers: tuple[ControllerConfig, ...]
    seeds: tuple[int, ...] = (0,)
    output: Path = Path("results")
    max_steps: int | None = None
    green_time: float = 10.0
    amber_time: float = 3.0

    @classmethod
    def from_mapping(cls, raw: Mapping[str, Any], base_dir: Path = Path(".")) -> "ExperimentConfig":
        name = raw.get("name", "experiment")
        scenarios = []
        for scenario in raw["scenarios"]:
            scenario = dict(scenario)
            for key in ("net", "sumocfg"):
                if key in scenario:
                    scenario[key] = str((base_dir / scenario[key]).resolve())
            scenarios.append(scenario)
        output = Path(raw["output"]) if "output" in raw else Path("results") / name
        if "output" in raw and not output.is_absolute():
            output = (base_dir / output).resolve()
        controllers = tuple(ControllerConfig.parse(c) for c in raw["controllers"])
        for c in controllers:
            if c.name not in control.available_controllers():
                raise KeyError(f"unknown controller {c.name!r}; available: {control.available_controllers()}")
        return cls(name, tuple(scenarios), controllers, tuple(raw.get("seeds", (0,))), output,
                   raw.get("max_steps"), raw.get("green_time", 10.0), raw.get("amber_time", 3.0))

    @classmethod
    def load(cls, path: str | Path) -> "ExperimentConfig":
        path = Path(path)
        text = path.read_text()
        if path.suffix in (".yaml", ".yml"):
            import yaml  # optional dependency: pip install sumoctrl[experiments]
            raw = yaml.safe_load(text)
        else:
            raw = json.loads(text)
        return cls.from_mapping(raw, path.parent)


def _tripinfo_metrics(path: Path) -> dict[str, float]:
    durations, waits = [], []
    if path.exists():
        for _, elem in ET.iterparse(path):
            if elem.tag == "tripinfo":
                durations.append(float(elem.get("duration")))
                waits.append(float(elem.get("waitingTime")))
                elem.clear()
    return {"mean_travel_time": statistics.fmean(durations) if durations else float("nan"),
            "mean_waiting_time": statistics.fmean(waits) if waits else float("nan")}


class ExperimentRunner:

    def __init__(self, config: ExperimentConfig) -> None:
        self.config = config
        self._built: dict[str, dict[str, Any]] = {}

    def _resolve_scenario(self, scenario: Mapping[str, Any]) -> dict[str, Any]:
        """Builds generated scenarios once (Builder) and fills in paths."""
        name = scenario["name"]
        if name in self._built:
            return self._built[name]
        resolved = dict(scenario)
        if "build" in scenario:
            from create import ScenarioBuilder
            builder = ScenarioBuilder(name)
            for method, kwargs in scenario["build"].items():
                getattr(builder, method)(**(kwargs or {}))
            paths = builder.build(self.config.output / "scenarios")
            resolved.update(net=str(paths.net), sumocfg=str(paths.sumocfg))
        if "net" not in resolved and "sumocfg" in resolved:
            resolved["net"] = self._net_from_sumocfg(Path(resolved["sumocfg"]))
        from intersections.link_index_map import load_network_spec
        resolved["_network"] = load_network_spec(resolved["net"])
        self._built[name] = resolved
        return resolved

    @staticmethod
    def _net_from_sumocfg(sumocfg: Path) -> str:
        net_file = ET.parse(sumocfg).getroot().find("./input/net-file").get("value")
        return str((sumocfg.parent / net_file).resolve())

    def _port(self, scenario: Mapping[str, Any], seed: int, run_dir: Path):
        backend = scenario.get("backend", "fake")
        if backend == "fake":
            from interface.fake import FakeSimulation
            return FakeSimulation(scenario["_network"], demand=scenario.get("demand", 0.1),
                                  duration=scenario.get("duration", 1800), seed=seed,
                                  saturation_flow=scenario.get("saturation_flow", 0.5))
        if backend == "sumo":
            from interface.traci_adapter import TraciAdapter
            outputs = ["--tripinfo-output", str(run_dir / "tripinfo.xml"),
                       "--summary-output", str(run_dir / "summary.xml"),
                       "--vehroute-output", str(run_dir / "vehroutes.xml")]
            args = ["--no-step-log", "true", "--no-warnings", "true", "--verbose", "false",
                    *outputs, *scenario.get("sumo_args", [])]
            return TraciAdapter(scenario["sumocfg"], sumo_binary=scenario.get("sumo_binary", "sumo"),
                                extra_args=args, seed=seed, end_time=scenario.get("end_time"))
        raise ValueError(f"unknown backend {backend!r}")

    def run(self) -> list[dict[str, Any]]:
        cfg = self.config
        cfg.output.mkdir(parents=True, exist_ok=True)
        rows = []
        runs = list(itertools.product(cfg.scenarios, cfg.controllers, cfg.seeds))
        for i, (raw_scenario, controller_cfg, seed) in enumerate(runs, 1):
            scenario = self._resolve_scenario(raw_scenario)
            run_id = f"{scenario['name']}__{controller_cfg.display}__seed{seed}"
            run_dir = cfg.output / "runs" / run_id
            run_dir.mkdir(parents=True, exist_ok=True)
            metrics = MetricsRecorder()
            started = time.perf_counter()
            SimulationEngine(self._port(scenario, seed, run_dir), scenario["_network"],
                             lambda _tls: control.create_controller(controller_cfg.name, **controller_cfg.params),
                             green_time=cfg.green_time, amber_time=cfg.amber_time,
                             hooks=[metrics]).run(cfg.max_steps)
            metrics.to_csv(run_dir / "timeseries.csv")
            row = {"scenario": scenario["name"], "backend": scenario.get("backend", "fake"),
                   "controller": controller_cfg.display, "seed": seed, **metrics.summary(),
                   "wall_seconds": round(time.perf_counter() - started, 2)}
            if row["backend"] == "sumo":
                row.update(_tripinfo_metrics(run_dir / "tripinfo.xml"))
            rows.append(row)
            print(f"[{i}/{len(runs)}] {run_id}: mean_vehicles={row['mean_vehicles']:.1f} "
                  f"throughput={row['throughput']}", file=sys.stderr)
        self._write(rows)
        return rows

    def _write(self, rows: list[dict[str, Any]]) -> None:
        fields = list(dict.fromkeys(k for row in rows for k in row))
        with open(self.config.output / "results.csv", "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)


def summarise(rows: list[dict[str, Any]], metric: str = "mean_vehicles") -> str:
    """Mean of ``metric`` over seeds, as a scenario x controller text table."""
    groups: dict[tuple[str, str], list[float]] = {}
    for row in rows:
        if metric in row:
            groups.setdefault((row["scenario"], row["controller"]), []).append(float(row[metric]))
    scenarios = list(dict.fromkeys(s for s, _ in groups))
    controllers = list(dict.fromkeys(c for _, c in groups))
    width = max([len(c) for c in controllers] + [12])
    lines = [f"{metric} (mean over seeds)", " " * 20 + "".join(f"{c:>{width + 2}}" for c in controllers)]
    for s in scenarios:
        cells = "".join(f"{statistics.fmean(groups[(s, c)]):>{width + 2}.1f}" if (s, c) in groups
                        else " " * (width + 2) for c in controllers)
        lines.append(f"{s:<20}{cells}")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("config")
    parser.add_argument("--metric", default="mean_vehicles")
    args = parser.parse_args(argv)
    config = ExperimentConfig.load(args.config)
    rows = ExperimentRunner(config).run()
    print(summarise(rows, args.metric))
    print(f"\nresults: {config.output / 'results.csv'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
