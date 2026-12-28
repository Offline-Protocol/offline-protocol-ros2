# SPDX-License-Identifier: AGPL-3.0-only
"""Checks a bridge configuration before the node is started.

The launch files run :func:`preflight` first, so a mistake that would make
the node exit at once (a wrong key in the YAML, a message package that is not
installed, a missing store key) stops the launch with a clear message
instead of being respawned every two seconds. Problems that can only show
up at run time still lead to a respawn.
"""

from __future__ import annotations

from typing import Any, Optional

import yaml

from .config import BridgeConfig, ConfigError, load_config
from .mesh import read_store_key


def preflight(config_file: str, *, check_types: bool = True) -> BridgeConfig:
    """Raises :class:`ConfigError` or :class:`RuntimeError` naming the problem."""
    if not config_file:
        raise ConfigError("config_file is required")
    try:
        cfg = load_config(config_file)
    except OSError as exc:
        raise ConfigError(f"cannot read {config_file}: {exc.strerror or exc}") from None
    read_store_key(cfg)
    if check_types:
        try:
            from rosidl_runtime_py.utilities import get_message
        except ImportError:  # outside a ROS environment
            get_message = None
        if get_message is not None:
            for t in cfg.topics:
                try:
                    get_message(t.type)
                except (AttributeError, ModuleNotFoundError, ValueError) as exc:
                    raise ConfigError(
                        f"topic {t.topic}: cannot load message type {t.type}: {exc}"
                    ) from None
    return cfg


def config_file_from_params(params_file: str) -> Optional[str]:
    """The ``config_file`` value in a ROS 2 parameter file, if there is one."""
    try:
        with open(params_file, "r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh)
    except (OSError, yaml.YAMLError) as exc:
        raise ConfigError(f"cannot read parameter file {params_file}: {exc}") from None

    def find(node: Any) -> Optional[str]:
        if isinstance(node, dict):
            params = node.get("ros__parameters")
            if isinstance(params, dict) and isinstance(params.get("config_file"), str):
                return params["config_file"]
            for value in node.values():
                found = find(value)
                if found:
                    return found
        return None

    return find(data)
