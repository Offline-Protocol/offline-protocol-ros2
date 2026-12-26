# Contributing

## Layout

| Path | What |
|---|---|
| `offline_protocol_ros2/` | The package. `config`, `envelope`, `policy` and `core` have no ROS imports; `mesh` wraps the SDK; `bridge_node` is the rclpy node |
| `test/unit/` | Pure tests, no ROS, no network |
| `test/sdk/` | Two bridge cores over a real SDK link on loopback, no ROS |
| `test/integration/` | Two ROS 2 graphs in different domains bridged by two bridge nodes |
| `launch/`, `config/` | Launch files and example configurations (every example is loaded by a unit test) |
| `docker/` | The image CI tests in, and a compose example |
| `deploy/systemd/` | A service unit and its environment file |
| `docs/` | Guides |

## Running the tests

Without ROS (any Linux or an Apple Silicon Mac with Python 3.10 to 3.13):

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install pyyaml pytest ruff offline-protocol-sdk==0.36.0
ruff check .
pytest test/unit test/sdk
```

Everything, inside ROS 2 (needs Docker):

```bash
docker build -f docker/Dockerfile --build-arg ROS_DISTRO=jazzy -t opros2:jazzy .
docker run --rm opros2:jazzy bash -c \
  "cd /ws/src/offline_protocol_ros2 && python3 -m pytest -v -s test/unit test/sdk test/integration"
```

Use `ROS_DISTRO=humble` for Humble. CI runs both on x86_64 and aarch64.

## Rules for changes

- Every capability the README claims must be covered by a test in CI, or be
  listed under "Not yet tested".
- Keep the rules in `core.py` and `policy.py` and out of the ROS node, so
  they stay testable without ROS.
- Use only the public API of `offline-protocol-sdk`. If the SDK is missing
  something, work around it here and add an entry to `docs/SDK-ASKS.md`.
- Nothing may grow without bound: every queue, table and cache has a cap.
- Update `CHANGELOG.md` under an "Unreleased" heading.
- Open a pull request; it merges when CI is green on a branch that is up to
  date with `main`.

## License of contributions

The project is licensed under AGPL-3.0-only, and Offline Protocol also offers
it under a commercial license. By contributing you agree that Offline
Protocol may distribute your contribution under both. If that does not work
for you, say so in the pull request before it is merged.
