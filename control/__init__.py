# #!/usr/bin/env python
"""
@file   control/__init__.py
@author  Tim Barker
@date    14/12/2026

SUMO-free control layer: strategies, registry, signal scheduling, hooks
and the engine. Importing the package registers the built-in strategies.
See docs/adr/0001-controller-architecture.md.
"""
from control import strategies  # noqa: F401  (registers built-in controllers)
from control.registry import available_controllers, create_controller, register_controller

__all__ = ["available_controllers", "create_controller", "register_controller"]
