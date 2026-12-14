# #!/usr/bin/env python
"""
@file   control/registry.py
@author  Tim Barker
@date    14/12/2026

Controller registry (pattern: Registry / plugin factory). Strategies
register themselves by name with ``@register_controller("name")`` so an
experiment config can say ``controller: max_pressure`` and pass
parameters, without the runner importing concrete classes.
"""
from collections.abc import Callable
from typing import Any, TypeVar

T = TypeVar("T")

_REGISTRY: dict[str, Callable[..., Any]] = {}


def register_controller(name: str) -> Callable[[T], T]:
    def decorator(factory: T) -> T:
        if name in _REGISTRY and _REGISTRY[name] is not factory:
            raise ValueError(f"controller {name!r} is already registered to {_REGISTRY[name]!r}")
        _REGISTRY[name] = factory  # type: ignore[assignment]
        return factory
    return decorator


def create_controller(name: str, **params: Any) -> Any:
    try:
        factory = _REGISTRY[name]
    except KeyError:
        raise KeyError(f"unknown controller {name!r}; available: {available_controllers()}") from None
    return factory(**params)


def available_controllers() -> list[str]:
    return sorted(_REGISTRY)
