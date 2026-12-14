# #!/usr/bin/env python
"""
@file   create/__init__.py
@author  Tim Barker
@date    14/12/2026

Scaffold new simulation directories from scratch (pattern: Builder).

    paths = (ScenarioBuilder("grid3")
             .grid(3, 3, length=200, lanes=1)
             .random_trips(period=2.0, end=900, seed=7)
             .build("/tmp/scenarios"))
    paths.sumocfg  # ready for TraciAdapter / launch_sumo_process

Wraps SUMO's ``netgenerate`` and ``tools/randomTrips.py`` (which calls
``duarouter``), and writes a matching .sumocfg. Needs SUMO_HOME.
"""
import os
import shutil
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class ScenarioPaths:
    directory: Path
    net: Path
    routes: Path
    sumocfg: Path


def _sumo_home() -> Path:
    home = os.environ.get("SUMO_HOME")
    if not home:
        raise RuntimeError("SUMO_HOME is not set")
    return Path(home)


def _binary(name: str) -> str:
    candidate = _sumo_home() / "bin" / name
    if candidate.exists():
        return str(candidate)
    found = shutil.which(name)
    if not found:
        raise RuntimeError(f"cannot find SUMO binary {name!r}")
    return found


class ScenarioBuilder:

    def __init__(self, name: str) -> None:
        self.name = name
        self._net_args: list[str] | None = None
        self._has_fringe = False
        self._fringe_only: bool | None = None
        self._trip_args: list[str] = ["--period", "2.0", "--end", "900", "--seed", "42"]
        self._begin, self._end = 0.0, 900.0
        self._step_length = 1.0

    def grid(self, nx: int, ny: int | None = None, length: float = 200.0, lanes: int = 1,
             tls: bool = True) -> "ScenarioBuilder":
        ny = nx if ny is None else ny
        self._net_args = [
            "--grid", "--grid.x-number", str(nx), "--grid.y-number", str(ny),
            "--grid.length", str(length), "--default.lanenumber", str(lanes),
            "--no-turnarounds", "true",
        ]
        if tls:
            self._net_args += ["--default-junction-type", "traffic_light"]
        self._net_args += ["--grid.attach-length", str(length)]
        self._has_fringe = True
        return self

    def spider(self, arms: int = 6, circles: int = 3, space_radius: float = 150.0,
               tls: bool = True) -> "ScenarioBuilder":
        self._net_args = [
            "--spider", "--spider.arm-number", str(arms), "--spider.circle-number", str(circles),
            "--spider.space-radius", str(space_radius), "--no-turnarounds", "true",
        ]
        if tls:
            self._net_args += ["--default-junction-type", "traffic_light"]
        self._has_fringe = False
        return self

    def random_trips(self, period: float = 2.0, end: float = 900.0, seed: int = 42,
                     fringe_only: bool | None = None) -> "ScenarioBuilder":
        """``fringe_only`` (default: True for grids) makes trips start and end
        on the network boundary, so every vehicle crosses the interior."""
        self._trip_args = ["--period", str(period), "--end", str(end), "--seed", str(seed)]
        self._fringe_only = fringe_only
        self._end = end
        return self

    def step_length(self, seconds: float) -> "ScenarioBuilder":
        self._step_length = seconds
        return self

    def build(self, out_dir: str | Path) -> ScenarioPaths:
        if self._net_args is None:
            raise ValueError("choose a network first, e.g. .grid(3, 3)")
        directory = Path(out_dir) / self.name
        directory.mkdir(parents=True, exist_ok=True)
        paths = ScenarioPaths(directory, directory / f"{self.name}.net.xml",
                              directory / f"{self.name}.rou.xml", directory / f"{self.name}.sumocfg")

        self._run([_binary("netgenerate"), *self._net_args, "-o", str(paths.net)])
        trip_args = list(self._trip_args)
        if self._has_fringe if self._fringe_only is None else self._fringe_only:
            trip_args += ["--fringe-factor", "max"]
        trips = directory / f"{self.name}.trips.xml"
        env = {**os.environ, "PATH": f"{_sumo_home() / 'bin'}{os.pathsep}{os.environ.get('PATH', '')}"}
        self._run([sys.executable, str(_sumo_home() / "tools" / "randomTrips.py"), "-n", str(paths.net),
                   "-o", str(trips), "-r", str(paths.routes), "--validate", *trip_args], env=env)

        paths.sumocfg.write_text(
            "<configuration>\n"
            f'    <input>\n        <net-file value="{paths.net.name}"/>\n'
            f'        <route-files value="{paths.routes.name}"/>\n    </input>\n'
            f'    <time>\n        <begin value="{self._begin}"/>\n'
            f'        <step-length value="{self._step_length}"/>\n    </time>\n'
            "</configuration>\n"
        )
        return paths

    @staticmethod
    def _run(cmd: list[str], env: dict[str, str] | None = None) -> None:
        result = subprocess.run(cmd, capture_output=True, text=True, env=env)
        if result.returncode != 0:
            raise RuntimeError(f"{' '.join(cmd)} failed:\n{result.stderr or result.stdout}")
