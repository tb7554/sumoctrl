# #!/usr/bin/env python
"""
@file   interface/traci_adapter.py
@author  Tim Barker
@date    14/12/2026

Live-SUMO adapter for ``interface.ports.SimulationPort``. Lane counts come
from one shared ``getdata.LaneSubscription`` refreshed once per step (the
convention the rest of the codebase assumes), not from per-lane
``traci.lane.getXxx`` calls.

traci is imported lazily so importing this module does not require SUMO.
"""
from collections.abc import Iterable, Sequence

from interface.ports import StepSnapshot


class TraciAdapter:

    def __init__(
        self,
        sumo_config: str,
        sumo_binary: str = "sumo",
        extra_args: Sequence[str] = ("--no-step-log", "true", "--no-warnings", "true"),
        seed: int | None = None,
        end_time: float | None = None,
    ) -> None:
        from utils import add_sumo_tools_to_path
        add_sumo_tools_to_path()
        import traci
        import traci.constants as tc
        from interface import getdata

        self._traci = traci
        self._var = tc.LAST_STEP_VEHICLE_NUMBER
        self._end_time = end_time
        cmd = [sumo_binary, "-c", sumo_config, *extra_args]
        if seed is not None:
            cmd += ["--seed", str(seed)]
        traci.start(cmd)
        self.step_length: float = traci.simulation.getDeltaT()
        self._lane_sub = getdata.LaneSubscription()
        self._lanes: tuple[str, ...] = ()

    def watch_lanes(self, lanes: Iterable[str]) -> None:
        self._lanes = tuple(lanes)
        self._lane_sub.activate_subscription(list(self._lanes), self._var)

    def is_running(self) -> bool:
        simulation = self._traci.simulation
        if self._end_time is not None and simulation.getTime() >= self._end_time:
            return False
        return simulation.getMinExpectedNumber() > 0

    def set_signal_state(self, tls_id: str, state: str) -> None:
        self._traci.trafficlight.setRedYellowGreenState(tls_id, state)

    def step(self) -> StepSnapshot:
        traci = self._traci
        traci.simulationStep()
        self._lane_sub.update_subscription_with_sumo()
        results = self._lane_sub.retrieve_subscription_results() or {}
        counts = {lane: results.get(lane, {}).get(self._var, 0) for lane in self._lanes}
        return StepSnapshot(traci.simulation.getTime(), counts, traci.simulation.getArrivedNumber())

    def close(self) -> None:
        self._traci.close()
