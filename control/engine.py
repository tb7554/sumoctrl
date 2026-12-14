# #!/usr/bin/env python
"""
@file   control/engine.py
@author  Tim Barker
@date    14/12/2026

The control loop. Composes a ``SimulationPort`` (any adapter), a
``NetworkSpec``, one controller strategy (shared, or per intersection),
a ``SignalScheduler`` per intersection and a ``HookBus``:

    snapshot = port.step()                      observe  -> on_observe
    for due intersections: controller.decide()  decide   -> on_decide
    port.set_signal_state() for changed states  actuate  -> on_actuate
"""
from collections.abc import Callable, Iterable, Mapping
from typing import Any

from control.hooks import HookBus
from control.signals import SignalScheduler
from control.strategies import DecisionContext, TrafficController
from intersections.link_index_map import NetworkSpec


class SimulationEngine:

    def __init__(
        self,
        port: Any,
        network: NetworkSpec,
        controller: TrafficController | Mapping[str, TrafficController] | Callable[[str], TrafficController],
        green_time: float = 10.0,
        amber_time: float = 3.0,
        hooks: Iterable[Any] = (),
    ) -> None:
        self.port = port
        self.network = network
        self.bus = HookBus(hooks)
        self.schedulers = {
            spec.tls_id: SignalScheduler(spec, green_time=green_time, amber_time=amber_time) for spec in network
        }
        if isinstance(controller, Mapping):
            self.controllers = dict(controller)
        elif hasattr(controller, "decide"):
            self.controllers = {tls: controller for tls in network.tls_ids}
        else:
            self.controllers = {tls: controller(tls) for tls in network.tls_ids}
        missing = set(network.tls_ids) - set(self.controllers)
        if missing:
            raise ValueError(f"no controller for {sorted(missing)}")
        self._applied: dict[str, str] = {}
        self.steps = 0

    def _actuate(self, time: float) -> None:
        changed = {}
        for tls, scheduler in self.schedulers.items():
            state = scheduler.state
            if self._applied.get(tls) != state:
                self.port.set_signal_state(tls, state)
                self._applied[tls] = changed[tls] = state
        if changed:
            self.bus.emit("on_actuate", time, changed)

    def run(self, max_steps: int | None = None) -> "SimulationEngine":
        self.port.watch_lanes(self.network.all_lanes)
        self.bus.emit("on_start", self)
        self._actuate(0.0)
        dt = self.port.step_length
        try:
            while self.port.is_running() and (max_steps is None or self.steps < max_steps):
                snapshot = self.port.step()
                self.steps += 1
                self.bus.emit("on_observe", snapshot)

                decisions = {}
                for tls, scheduler in self.schedulers.items():
                    if scheduler.advance(dt):
                        ctx = DecisionContext(scheduler.spec, self.network, snapshot,
                                              scheduler.stage_index, scheduler.time_in_stage)
                        decisions[tls] = stage = self.controllers[tls].decide(ctx)
                        scheduler.request(stage)
                if decisions:
                    self.bus.emit("on_decide", snapshot.time, decisions)
                self._actuate(snapshot.time)
        finally:
            self.bus.emit("on_end", self)
            self.port.close()
        return self
