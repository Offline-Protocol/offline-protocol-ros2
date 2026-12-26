# offline_protocol_ros2

Share selected ROS 2 topics between robots, or between a robot and an
operator station, when they have no shared network to run DDS over, or when
the link they have is too slow and unreliable for DDS discovery traffic.

The bridge is a ROS 2 node. On each machine it subscribes to the topics you
list, sends them over the Offline Protocol mesh (end-to-end encrypted, store
and forward, LAN peer streams, Bluetooth LE or an internet relay when one is
available), and republishes them on the other side. Your robots keep their
own DDS or Zenoh setup; only what you allow crosses, at the rate and size you
allow.

It is for robotics and field teams who need, for example:

- an operator laptop to see a robot's pose, battery and events, and send it
  velocity commands, over a radio link that cannot carry DDS;
- a few robots to share a small coordination topic with no infrastructure;
- a robot that leaves and returns to a base station to deliver its event
  log when it gets back, without a backlog of stale positions.

Supports ROS 2 Humble (Ubuntu 22.04) and Jazzy (Ubuntu 24.04) on x86_64 and
arm64. Built on `offline-protocol-sdk` 0.36.0 (Python).

## How it works

```mermaid
flowchart LR
  subgraph A["Robot A: its own ROS graph"]
    a1["your nodes"] -->|"/pose, /events"| ba["bridge node"]
    ba -->|"/cmd_vel"| a1
  end
  subgraph B["Operator station: its own ROS graph"]
    bb["bridge node"] -->|"/robot_a/pose, /robot_a/events"| b1["your nodes"]
    b1 -->|"/cmd_vel"| bb
  end
  ba <-->|"Offline Protocol: MLS-encrypted messages<br/>LAN peer stream, Bluetooth LE or relay"| bb
```

1. The bridge subscribes to each `out` topic as serialized bytes (no
   deserialization, works with any message type, including your own).
2. Each message is checked against the topic's size limit and rate limit.
   `latest` topics keep only the newest unsent value; `reliable` topics keep a
   short bounded queue.
3. The message goes to each configured peer as an Offline Protocol message
   with its topic and type. The SDK encrypts it in an MLS session between the
   two bridges.
4. The receiving bridge checks the sender is a configured peer, the topic is
   on its own allowlist as `in`, the type matches, and its own size and rate
   limits hold, then publishes the bytes on the local topic (optionally under
   the peer's namespace).

Details, including deduplication, loop prevention and failure handling, are
in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Quickstart (about 10 minutes, one machine)

This runs two isolated ROS graphs on one machine (domains 11 and 22, discovery
limited to localhost) and joins them only through two bridges.

You need ROS 2 Humble or Jazzy installed and sourced. The repository is
private for now: cloning it needs a GitHub account with access to the
Offline-Protocol organization. Without access, use a release tarball from
someone who has it (see Install).

```bash
# 1. The SDK and colcon (Ubuntu 24.04 needs the first line; it is harmless
#    on 22.04). colcon ships in the ros-base images but not with a plain
#    apt install of ros-<distro>-desktop.
export PIP_BREAK_SYSTEM_PACKAGES=1
sudo apt install -y python3-pip python3-colcon-common-extensions
pip3 install offline-protocol-sdk==0.36.0

# 2. This package
mkdir -p ~/opros2_ws/src && cd ~/opros2_ws/src
git clone https://github.com/Offline-Protocol/offline-protocol-ros2.git offline_protocol_ros2
cd ~/opros2_ws && colcon build --packages-select offline_protocol_ros2
source install/setup.bash

# 3. Two demo bridges: keys, identities and configurations
ros2 run offline_protocol_ros2 quickstart --dir ~/opros2-demo
```

The last command prints the two addresses and the commands below. Open five
terminals, and in each one run
`source /opt/ros/$ROS_DISTRO/setup.bash && source ~/opros2_ws/install/setup.bash && source ~/opros2-demo/env.sh`.
Then:

```bash
# Terminal 1: robot A's bridge, in domain 11
ROS_DOMAIN_ID=11 ros2 run offline_protocol_ros2 bridge --ros-args -p config_file:=$HOME/opros2-demo/robot_a.yaml

# Terminal 2: robot B's bridge, in domain 22
ROS_DOMAIN_ID=22 ros2 run offline_protocol_ros2 bridge --ros-args -p config_file:=$HOME/opros2-demo/robot_b.yaml

# Terminal 3: publish on robot A
ROS_DOMAIN_ID=11 ros2 topic pub -r 1 /chatter std_msgs/msg/String "{data: hello from A}"

# Terminal 4: receive on robot B, under robot A's namespace
ROS_DOMAIN_ID=22 ros2 topic echo /robot_a/chatter

# Terminal 5: drive robot A from robot B. Then stop the publisher
# (`kill %1`) or terminal 2, and watch robot A's /cmd_vel drop to zero
# about a second later
ROS_DOMAIN_ID=22 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" &
ROS_DOMAIN_ID=11 ros2 topic echo /cmd_vel
```

`ROS_DOMAIN_ID=11 ros2 topic echo /offline_protocol_bridge/status --field data`
shows the link state and every counter. CI runs this quickstart with the
`ros2` command line on every change (`test/quickstart_smoke.sh`).

### On two machines

1. Install the SDK and the package on both (see Install).
2. On each machine create the state directory named in the configuration
   (the examples use `/var/lib/offline-protocol-ros2/<name>`, which a normal
   user cannot create), a store key and an identity:

   ```bash
   sudo install -d -m 700 -o "$USER" /var/lib/offline-protocol-ros2/robot1
   export OFFLINE_PROTOCOL_STORE_KEY=$(openssl rand -hex 32)   # keep this safe
   ros2 run offline_protocol_ros2 identity --config robot.yaml  # prints off1...
   ```

   If the bridge will run as a service user (the systemd unit uses `ros`),
   give the directory to that user instead and run `identity` as it:
   `sudo -u ros -E ros2 run offline_protocol_ros2 identity --config robot.yaml`.

3. Put each machine's address in the other's `peers` list, with an
   `endpoint` (`ip:7878`) on at least one side, and start both bridges.
   `config/robot.yaml` and `config/operator_station.yaml` are a matching pair
   to start from.

[docs/INTEGRATION.md](docs/INTEGRATION.md) walks through provisioning,
launch files, systemd, containers and several deployment recipes.

## Install

| Option | How | Notes |
|---|---|---|
| From source | `colcon build` in your workspace, as in the quickstart | Tested on Humble and Jazzy only. Other distros on a platform the SDK has wheels for may work but are not tested |
| Release tarball | Unpack `offline-protocol-ros2-<version>-<distro>-linux-<arch>.tar.gz` into `/opt/offline_protocol_ros2` and `source /opt/offline_protocol_ros2/install/setup.bash` | Built in CI for Humble and Jazzy on x86_64 and aarch64, and installed into a clean ROS image as a check |
| Container | `docker build -f docker/Dockerfile --build-arg ROS_DISTRO=jazzy .`; see `docker/compose.example.yaml` | CI runs the whole test suite inside this image |

The SDK always comes from PyPI: `pip3 install offline-protocol-sdk==0.36.0`
(Linux x86_64 and aarch64 with glibc 2.34 or newer, macOS arm64). Add the
`lan` extra (`'offline-protocol-sdk[lan]'`) for DNS-SD discovery.

## Configuration summary

One YAML file per bridge, passed as the `config_file` parameter:

```yaml
bridge:
  name: robot1
  state_dir: /var/lib/offline-protocol-ros2/robot1   # identity, sealed under the store key
transport:
  lan: {listen_host: 0.0.0.0, listen_port: 7878}
peers:
  - name: operator
    address: off1q...                 # from `identity` on the operator machine
    endpoint: 192.168.50.10:7878      # optional: dial it
topics:
  - {topic: /robot1/pose, type: geometry_msgs/msg/PoseStamped, direction: out, max_rate_hz: 5, max_message_bytes: 512}
  - {topic: /robot1/events, type: std_msgs/msg/String, direction: out, delivery: reliable, ttl_ms: 600000}
  - {topic: /robot1/cmd_vel, type: geometry_msgs/msg/Twist, direction: in, peers: [operator], on_link_loss: publish_zero, stale_after_ms: 500}
```

| Per-topic option | What it does |
|---|---|
| `direction` | `out`, `in` or `both` |
| `delivery` | `latest` (default): newest value only, nothing queued while the link is down. `reliable`: queued by the SDK until the peer is back or `ttl_ms` passes |
| `max_rate_hz`, `max_message_bytes` | Enforced by the sender and again by the receiver |
| `peers`, `remap`, peer `namespace` | Who a topic goes to or comes from, and the local name it lands on |
| `stale_after_ms` | Publish one zero message (a zero Twist) when nothing has arrived from a peer for this long, even if the link still looks up |
| `on_link_loss: publish_zero` | Publish one zero message when the bridge sees the link drop. A closed stream is seen at once; a radio that goes silent is seen only after about 30 s on Linux (TCP keepalive in the SDK), so use `stale_after_ms` for anything that moves |
| `qos`, `priority`, `queue_depth`, `validate` | Local QoS, SDK priority, outbound queue, deserialization check |

Every option, default and range is in
[docs/CONFIGURATION.md](docs/CONFIGURATION.md). The node refuses an invalid
file at start-up and names the key that is wrong.

## Limits

- **Bandwidth.** Over Bluetooth LE expect kilobytes per second, and less for
  each extra hop. Over a LAN or IP radio, the radio sets the limit. Size your
  topics for the slowest link you will meet.
- **Latency.** On loopback in CI, publish to receive through both bridges
  for a reliable `String` is usually in the single-digit milliseconds at the
  median, with p95 under about 20 ms, across the Humble and Jazzy jobs. On
  shared CI runners an occasional job is much slower: one of 24 jobs in the
  0.1.1 runs measured a 79 ms median and a 267 ms p95. The latency test
  prints its numbers in each CI log and only fails above a 500 ms median.
  That is the bridge and SDK overhead with no radio. Over radios and multiple hops
  expect hundreds of milliseconds to seconds.
- **Noticing a dead link.** A peer whose process stops or whose stream
  closes is seen as down within about a second. A radio that silently stops
  passing traffic is seen as down only when TCP keepalive in the SDK gives
  up: about 30 s on Linux (15 s idle, then three probes 5 s apart, and a
  30 s limit on unacknowledged data), and possibly longer on macOS. Use
  `stale_after_ms` on command topics so a robot stops in well under a
  second instead.
- **Message size.** At most 190000 bytes of serialized message per message
  (the SDK's 256 KiB text limit after base64). The default per-topic limit is
  64 KiB; keep real topics much smaller.
- **Do not send** camera images, point clouds, full-rate scans, `/tf` as a
  whole, or anything a control loop needs at a fixed high rate. Send a
  throttled or summarised topic instead (`topic_tools throttle`).
- **Fan-out.** Each message is sent once per peer, so traffic grows with the
  number of peers on a topic.
- **Not in 0.1.x:** ROS services and actions, parameters, `/tf` aggregation,
  and bridging between different ROS distros (Humble and Jazzy use the same
  serialization for unchanged message definitions, but this is not tested).
- `latest` topics use the SDK's ephemeral sends, which go over a live direct
  link only; to reach a peer through relays, use `reliable`.

## Security model

- **Encryption.** The SDK encrypts every message end to end in an MLS
  (RFC 9420) session between the two bridges. The bridge sets the SDK's
  `require_encryption` option and drops any message the SDK reports as not
  encrypted (`inbound.in_unencrypted`). CI checks that every message
  delivered in its SDK tests was reported encrypted; it does not capture and
  inspect the bytes on the wire.
- **Identity.** Each bridge has its own key pair, generated on first start.
  Its address (`off1...`) is derived from the public key. The identity is
  stored in `bridge.state_dir`, sealed with ChaCha20-Poly1305 under a 32-byte
  store key from an environment variable. Without the key the identity
  cannot be opened, and a wrong key is refused rather than replaced.
- **Who is trusted.** A bridge only publishes messages from addresses in its
  own `peers` list, only for topics it lists as `in` or `both`, only with the
  configured type, size and rate. Messages from any other identity are
  dropped before the bridge's rules see them and counted as
  `inbound.in_unknown_peer`. A stream the bridge dials is pinned to the
  configured address: if another identity answers at that endpoint, the
  stream is closed. CI tests both with real SDK links.
- **What is exposed on the local network.** One TCP port
  (`transport.lan.listen_port`, 7878 by default) on `listen_host`. Any device
  can connect and prove an Offline Protocol identity, but messages from
  unlisted identities are dropped. DNS-SD advertising is off by default. Set
  `listen_host` to the mesh or radio interface to keep the port off other
  networks.
- **Relaying.** Like any Offline Protocol node, the bridge's SDK engine
  relays other participants' sealed messages it receives toward their
  recipients (it cannot read them), within the SDK's default relay rate
  limits.
- **What it does not protect.** Anything already on the robot's own DDS
  graph is outside the bridge's control; secure that with SROS2 or your
  middleware's own controls. Topic names, types and sizes are visible to the
  two bridges, and traffic timing is visible to anyone who can watch the
  link.

## What is tested

All of it runs in GitHub Actions, workflow **CI** (`.github/workflows/ci.yml`),
on every pull request and on `main`.

| Job | What it verifies |
|---|---|
| `Unit and SDK tests` (Python 3.10, 3.12) | `ruff` lint; configuration validation (every key, every error path, every shipped example file); envelope encoding and rejection of malformed input, including deeply nested JSON; token buckets, latest-value slot, bounded queue, inbound ordering per sender run, echo filter; every inbound drop rule of the core with a fake mesh, including senders refused by the mesh layer; the staleness watchdog with a fake clock; the launch preflight check. Over real SDK links on loopback: identity creation and reuse, a wrong store key and an unwritable state directory reported without a traceback (this one runs in these jobs only: the ROS jobs run as root, which ignores directory modes, and skip it), MLS session, reliable delivery in order, latest coalescing at 5 Hz, sender size limit, type mismatch refused, direction, no echo on a `both` topic, a zero after 300 ms of silence with the link still up, every delivered message reported encrypted, zero Twist on link loss, latest values dropped while the link is down, an engine that stops after start-up is detected; three bridges in a full mesh sharing a `both` topic (each message arrives once at each other bridge, no loops, also with one shared local name); an identity not in `peers` that connects and sends is dropped and counted; a dialled endpoint that answers with another identity is refused; the compose example parses |
| `ROS 2 humble x86_64`, `ROS 2 humble aarch64`, `ROS 2 jazzy x86_64`, `ROS 2 jazzy aarch64` | Builds `docker/Dockerfile` (SDK from PyPI, package built with colcon) and runs all of the above inside it, plus `test/integration/test_two_graphs.py`: two ROS graphs in domains 11 and 22 with discovery limited to localhost, proven unable to see each other, joined only by two bridge nodes (`ros2 run`) over an SDK peer stream. It checks that `std_msgs/String` (reliable, complete and in order), `geometry_msgs/PoseStamped` (latest, rate-limited to 5 Hz, newest wins, never backwards), `sensor_msgs/LaserScan` (360 ranges intact) and `geometry_msgs/Twist` cross in the configured direction and not the other; unlisted topics do not cross; sender and receiver size limits; sender and receiver rate limits; type mismatch refused; a `both` topic does not loop; latency is reported; when the operator's bridge is paused (SIGSTOP, so its stream stays open and nothing is sent) robot A publishes a zero Twist about a second later from `stale_after_ms` while the link still reads as up; when one bridge is stopped the other publishes a zero Twist, drops latest values instead of queueing them, and delivers reliable messages queued during the outage once the bridge is restarted |
| same jobs | Runs the README quickstart with the `ros2` CLI (`test/quickstart_smoke.sh`), including `bridge.launch.py` and `bridge_with_params.launch.py` starting a bridge from a good configuration, and `bridge.launch.py` ending, without starting the node, on a broken configuration or a missing store key; packages the install space and installs that tarball into a clean `ros:<distro>-ros-base` image as a smoke test |
| `GitHub Release` (tags only) | Attaches the four tarballs, a source tarball and SHA-256 files, only if every job above passed |

## Not yet tested

- Bluetooth LE between machines (`transport.ble: true`), and any real radio
  or IP mesh hardware. CI uses TCP peer streams on loopback only.
- The internet relay (`transport.relay_url`) and DNS-SD discovery
  (`transport.lan.discover` / `advertise`).
- Multi-hop delivery through a third device. More than two bridges inside
  ROS: three bridges are tested at the SDK level (no ROS), the ROS test uses
  two.
- A radio that silently drops out, on real hardware. The roughly 30 s it
  takes to notice comes from the SDK's TCP keepalive settings, not from a
  measurement; the `stale_after_ms` path that covers it is tested with a
  paused process.
- The bridge node exiting after its engine stops: the detection is tested at
  the SDK level, the process exit and the respawn that follows are not.
- Throughput limits and long-running soak behaviour.
- Bridging between Humble and Jazzy, or between different message package
  versions.
- RMW implementations other than each distro's default (Fast DDS), including
  Cyclone DDS and Zenoh.
- The systemd unit in `deploy/systemd/`.
- ROS 2 distributions other than Humble and Jazzy.
- Phones or other Offline Protocol apps on the same mesh.
- Running on macOS (the SDK has a macOS arm64 wheel; only the non-ROS tests
  have been run there, by hand).

## License

AGPL-3.0-only (see [LICENSE](LICENSE)), the same as the Offline Protocol SDK
it builds on. If you cannot meet the AGPL-3.0 obligations, for example in a
closed-source product, a commercial license is available from Offline
Protocol: https://offlineprotocol.com (legal@offlineprotocol.com).

The SDK contains encryption software; check the export and import rules that
apply to you before shipping it in a product.

## Documentation

- [docs/INTEGRATION.md](docs/INTEGRATION.md): step by step into a real robot, with deployment recipes
- [docs/CONFIGURATION.md](docs/CONFIGURATION.md): every option, the status topic
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md): message flow, dedup, rate limiting, failure handling, why Python
- [docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md): symptoms, causes and fixes
- [docs/SDK-ASKS.md](docs/SDK-ASKS.md): gaps in the SDK the adapter works around
- [CHANGELOG.md](CHANGELOG.md), [CONTRIBUTING.md](CONTRIBUTING.md)
