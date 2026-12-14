# #!/usr/bin/env python
"""
@file   control/signals.py
@author  Tim Barker
@date    14/12/2026

Signal timing as a small state machine, kept separate from the decision
policy: controllers only choose *which* green stage; ``SignalScheduler``
owns *when* a decision is due, minimum green and the amber transition.
"""
from dataclasses import dataclass

from intersections.link_index_map import IntersectionSpec


def amber_transition(old: str, new: str) -> str:
    """Intermediate state between two green stages (same rules as the legacy
    ``get_intersection_amber_phase_strings``): a movement losing green goes
    'y'; one staying green keeps its old character; everything else is 'r'."""
    if len(old) != len(new):
        raise ValueError(f"stage lengths differ: {old!r} vs {new!r}")
    if old == new:
        return new
    out = []
    for o, n in zip(old, new):
        if o in "gG" and n == "r":
            out.append("y")
        elif o in "gG" and n in "gG":
            out.append(o)
        else:
            out.append("r")
    return "".join(out)


@dataclass
class SignalScheduler:
    """Per-intersection timing state.

    Each green lasts at least ``green_time`` seconds; then a decision is
    due. Choosing a different stage inserts ``amber_time`` seconds of the
    amber transition state first."""
    spec: IntersectionSpec
    green_time: float = 10.0
    amber_time: float = 3.0
    stage_index: int = 0
    _elapsed: float = 0.0
    _amber_remaining: float = 0.0
    _target: int | None = None

    @property
    def in_amber(self) -> bool:
        return self._target is not None

    @property
    def time_in_stage(self) -> float:
        return self._elapsed

    @property
    def state(self) -> str:
        current = self.spec.stages[self.stage_index]
        if self._target is None:
            return current
        return amber_transition(current, self.spec.stages[self._target])

    def advance(self, dt: float) -> bool:
        """Advance the clock; return True when a stage decision is due."""
        if self._target is not None:
            self._amber_remaining -= dt
            if self._amber_remaining <= 1e-9:
                self.stage_index, self._target, self._elapsed = self._target, None, 0.0
            return False
        self._elapsed += dt
        return self._elapsed >= self.green_time - 1e-9

    def request(self, stage_index: int) -> None:
        """Act on a controller decision (call only when ``advance`` was True)."""
        if not 0 <= stage_index < len(self.spec.stages):
            raise IndexError(f"{self.spec.tls_id}: stage {stage_index} out of range")
        if stage_index == self.stage_index:
            self._elapsed = 0.0  # extend the current green by another interval
        elif self.amber_time <= 0:
            self.stage_index, self._elapsed = stage_index, 0.0
        else:
            self._target, self._amber_remaining = stage_index, self.amber_time
