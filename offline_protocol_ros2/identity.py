# SPDX-License-Identifier: AGPL-3.0-only
"""``identity``: create or read a bridge's mesh identity and print its address.

Run it once on each machine before writing the peers section of the other
machines' configuration::

    export OFFLINE_PROTOCOL_STORE_KEY=$(openssl rand -hex 32)   # keep this
    ros2 run offline_protocol_ros2 identity --config robot1.yaml

The identity is created on the first run, sealed under the store key in
``bridge.state_dir``, and is the same on every later run. Run it while the
bridge is stopped: the engine holds its state directory exclusively.
"""

from __future__ import annotations

import argparse
import asyncio
import copy
import json
import secrets
import sys
from pathlib import Path

from .config import ConfigError, load_config
from .mesh import _sdk, protocol_config, read_store_key


async def _address(cfg) -> str:
    ProtocolManager, *_ = _sdk()
    quiet = copy.deepcopy(cfg)
    # The engine needs one transport enabled, but none is started here (the
    # peer-stream manager starts only when asked): this only opens the stores.
    quiet.transport.lan.enabled = True
    quiet.transport.ble = False
    quiet.transport.relay_url = None
    state = Path(cfg.state_dir)
    (state / "mls").mkdir(parents=True, exist_ok=True)
    (state / "state").mkdir(parents=True, exist_ok=True)
    pm = ProtocolManager(
        protocol_config(quiet),
        store_key_env=cfg.store_key_env,
        mls_root=state / "mls",
        state_root=state / "state",
    )
    try:
        await pm.start()
        return pm.local_address
    finally:
        await pm.close()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        prog="identity",
        description="Create or read this bridge's Offline Protocol identity and print its address.",
    )
    parser.add_argument("--config", help="bridge configuration file (YAML)")
    parser.add_argument(
        "--new-store-key",
        action="store_true",
        help="print a new random store key (64 hex digits) and exit",
    )
    parser.add_argument("--json", action="store_true", help="print JSON instead of plain text")
    # ros2 run appends --ros-args; ignore everything after it.
    if argv is None:
        argv = sys.argv[1:]
    if "--ros-args" in argv:
        argv = argv[: argv.index("--ros-args")]
    args = parser.parse_args(argv)
    if args.new_store_key:
        print(secrets.token_hex(32))
        return 0
    if not args.config:
        parser.error("--config is required")
    try:
        cfg = load_config(args.config)
        read_store_key(cfg)
    except (ConfigError, RuntimeError, OSError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    try:
        address = asyncio.run(_address(cfg))
    except PermissionError as exc:
        print(
            f"error: cannot create or open the state directory {cfg.state_dir}: {exc.strerror}.\n"
            "Create it for the user that runs the bridge, for example:\n"
            f"  sudo install -d -m 700 -o \"$USER\" {cfg.state_dir}\n"
            "or run this command as the bridge's service user "
            "(sudo -u ros -E ros2 run offline_protocol_ros2 identity ...).",
            file=sys.stderr,
        )
        return 2
    except OSError as exc:
        print(f"error: cannot use the state directory {cfg.state_dir}: {exc}", file=sys.stderr)
        return 2
    except Exception as exc:  # the SDK refusing the store (wrong key, held lock)
        print(
            f"error: could not open the identity in {cfg.state_dir}: {exc}\n"
            "If the directory was created with another store key, use that key. "
            "If a bridge is running with this state directory, stop it first.",
            file=sys.stderr,
        )
        return 2
    if args.json:
        print(json.dumps({"name": cfg.name, "address": address}))
    else:
        print(address)
    return 0


if __name__ == "__main__":
    sys.exit(main())
