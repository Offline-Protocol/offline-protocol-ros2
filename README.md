<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/Offline-Protocol/offline-protocol-sdk/0f8df3f605ef7780cda600639d70e7d3983f92fc/docs/assets/logo-white.png">
    <img src="https://raw.githubusercontent.com/Offline-Protocol/offline-protocol-sdk/0f8df3f605ef7780cda600639d70e7d3983f92fc/docs/assets/logo-black.png" width="120" alt="Offline Protocol logo">
  </picture>
</p>

# Offline Protocol ROS 2 Bridge

> Share selected ROS 2 topics between robots and operator stations while keeping DDS discovery local.

[![CI](https://github.com/Offline-Protocol/offline-protocol-ros2/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/Offline-Protocol/offline-protocol-ros2/actions/workflows/ci.yml?query=branch%3Amain)
[![release v0.1.2](https://img.shields.io/badge/release-v0.1.2-orange.svg?logo=github)](https://github.com/Offline-Protocol/offline-protocol-ros2/releases/tag/v0.1.2)
[![Python SDK v0.36.0](https://img.shields.io/badge/Python%20SDK-v0.36.0-orange.svg?logo=pypi)](https://pypi.org/project/offline-protocol-sdk/0.36.0/)
[![License](https://img.shields.io/badge/license-AGPL--3.0--only%20or%20Commercial-blue.svg)](#license)
[![Platforms](https://img.shields.io/badge/platforms-ROS%202%20Humble%20%7C%20Jazzy-lightgrey.svg)](#install)

Each ROS graph runs a bridge node. A fleet operator can receive each robot’s pose under a separate namespace and share selected events across the fleet. Per-topic policies restrict message size, publication rate and permitted peers.

**Licensing** — [AGPL-3.0-only](LICENSE) or a [commercial agreement](#license) with Offline Protocol, Inc.

## Features

- **Independent ROS Graphs** — Exchange selected topics across ROS domains while keeping DDS discovery local to each network.
- **Topic Selection** — Choose which peers can send or receive each topic and set its direction in YAML ([robot configuration](config/robot.yaml)).
- **Message Types** — Forward serialized ROS messages, including custom types. Install matching definitions on both sides.
- **Remapping and Namespaces** — Publish each robot’s data under its own namespace or combine several robots on one topic ([fleet example](config/fleet_shared_topic.yaml)).
- **Latest Values** — Keep only the newest unsent pose or sensor reading and discard old samples during outages.
- **Reliable Events** — Queue events during a disconnection and retry until delivery or expiry ([delivery modes](docs/CONFIGURATION.md#delivery)).
- **Rate and Size Limits** — Check message size and publication rate at both ends of the link.
- **End-to-End Encryption** — The [Offline Protocol SDK](https://github.com/Offline-Protocol/offline-protocol-sdk) encrypts messages between bridges with MLS.
- **Link Watchdog** — Configure a zero Twist on link loss or after a period without fresh messages ([topic options](docs/CONFIGURATION.md#topics)).
- **Diagnostics** — Read peer state and message counters from the [status topic](docs/CONFIGURATION.md#the-status-topic).
- **Humble and Jazzy** — Run on Ubuntu 22.04 or 24.04, including x86_64 and arm64. See [cross-distribution limits](#limits).

> **Before deployment**, restrict the peer-stream listener to trusted peers. See the [firewall guidance](#security-model) for the SDK 0.36.0 connection stall. The bridge carries topics only. Services, actions and parameters stay local.

## Integration assessment

The bridge forwards configured topic data between ROS graphs. Review the [topic policies](docs/CONFIGURATION.md#topics) and validate message definitions on both peers before deploying a custom interface.

Verify topic access, message definitions, rate limits and watchdog behavior on each target platform. CI covers isolated Humble and Jazzy graphs and simulated network faults. Physical robots and radio links require separate validation.

[Integration guide](docs/INTEGRATION.md) · [Security model](#security-model) · [Test coverage](#what-is-tested) · [Validation gaps](#not-yet-tested)

## Install

| Option | How | Notes |
|---|---|---|
| From source | `colcon build` in your workspace, as in the [quick start](#quick-start) | Tested on Humble and Jazzy only. Other distros on a platform the SDK has wheels for may work but are not tested |
| [Release tarball](https://github.com/Offline-Protocol/offline-protocol-ros2/releases/tag/v0.1.2) | Unpack `offline-protocol-ros2-<version>-<distro>-linux-<arch>.tar.gz` into `/opt/offline_protocol_ros2` and `source /opt/offline_protocol_ros2/install/setup.bash` | Built in CI for Humble and Jazzy on x86_64 and aarch64, and installed into a clean ROS image as a check |
| Container | `docker build -f docker/Dockerfile --build-arg ROS_DISTRO=jazzy .`; see [Compose example](docker/compose.example.yaml) | CI runs the whole test suite inside this image |

Install the SDK from PyPI with `pip3 install offline-protocol-sdk==0.36.0`
(Linux x86_64 and aarch64 with glibc 2.34 or newer, macOS arm64). Add the
`lan` extra (`'offline-protocol-sdk[lan]==0.36.0'`) for DNS-SD discovery.

## Quick Start

**Local evaluation · 10 minutes.** Run two ROS graphs in domains 11 and 22 on one host with discovery limited to localhost. Verify that a selected topic crosses the bridge and that the watchdog publishes a zero Twist when updates stop.

Start with ROS 2 Humble or Jazzy installed and sourced. Cloning this
repository or downloading [release archives](https://github.com/Offline-Protocol/offline-protocol-ros2/releases/tag/v0.1.2)
requires a GitHub account with repository access. For a prebuilt package,
see [Install](#install).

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

## Building the Bridge

With ROS 2 sourced, the SDK installed and this package in your workspace’s `src` directory, build and load the package from the workspace root.

```bash
colcon build --packages-select offline_protocol_ros2
source install/setup.bash
ros2 pkg executables offline_protocol_ros2
```

The executable list includes `bridge`, `identity` and `quickstart`. See the [integration guide](docs/INTEGRATION.md) for launch files, services and containers.

## Architecture

```mermaid
flowchart LR
  subgraph A["Robot A: its own ROS graph"]
    a1["Robot nodes"] -->|"/pose, /events"| ba["bridge node"]
    ba -->|"/cmd_vel"| a1
  end
  subgraph B["Operator station: its own ROS graph"]
    bb["bridge node"] -->|"/robot_a/pose, /robot_a/events"| b1["Operator nodes"]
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
  networks. A side that only dials out can set `listen_port: null` and
  disable its listener.
- **Peer-stream listener exposure.** Invalid input,
  malformed frames, idle connections and connection churn do not disturb
  it (tested). But a device that sends complete first frames of tens of KiB
  to 1 MiB makes the SDK spend about 1.3 s of CPU on each 1 MiB frame on its
  event loop, and the bridge slows to about one message a second while it
  keeps doing so (CI records this as an expected failure). Until the SDK
  limits this, accept the port only from your peers. With `iptables`:

  ```bash
  sudo iptables -A INPUT -p tcp --dport 7878 -s 192.168.50.10 -j ACCEPT   # each peer
  sudo iptables -A INPUT -p tcp --dport 7878 -j DROP
  ```

  CI tests that these two rules keep the same attack, from other addresses,
  from slowing the link. A device that can send from a peer's own address
  is not stopped by them.
- **Relaying.** Like any Offline Protocol node, the bridge's SDK engine
  relays other participants' sealed messages it receives toward their
  recipients (it cannot read them), within the SDK's default relay rate
  limits.
- **What it does not protect.** Anything already on the robot's own DDS
  graph is outside the bridge's control; secure that with SROS2 or your
  middleware's own controls. Topic names, types and sizes are visible to the
  two bridges, and traffic timing is visible to anyone who can watch the
  link.

## Limits

- **Bandwidth.** Over Bluetooth LE expect kilobytes per second, and less for
  each extra hop. Over a LAN or IP radio, the radio sets the limit. Size your
  topics for the slowest link you will meet.
- **Latency.** On loopback in CI, publish to receive through both bridges
  for a reliable `String` is usually in the single-digit milliseconds at the
  median, with p95 under about 20 ms, across the Humble and Jazzy jobs. On
  shared CI runners an occasional job is much slower: during 0.1.1 testing
  one job measured a 79 ms median and a 267 ms p95. The latency test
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
- **Reliable throughput per peer.** On loopback the SDK carried about 40 to
  80 `reliable` messages a second to one peer in our measurements. Offered
  faster for long, they wait in the SDK's outbox, which drops the overflow
  (counted as `failed_undelivered`). Keep `reliable` topics to events, not
  streams.
- **Under impairment** (CI, `test/netem`, at least two runs on each distro): with
  20 % packet loss all 200 reliable events arrived in 20 to 22 s, the time
  it took to publish them; with 50 % loss the link went down and up, and
  everything arrived once the loss stopped. With 300 ms delay, 100 ms
  jitter, reordering and duplication, reliable latency was 320 to 400 ms at
  the median and 410 to 610 ms at p95 in most runs; one slow runner in
  0.1.2 testing measured 544 ms and 854 ms. After a 30 s outage the robot got its
  zero Twist 1.1 to 1.4 s after the link went quiet (`stale_after_ms:
  1000`), and every reliable event sent during the outage arrived within
  about 25 s of the link coming back. Over a 2 Mbit/s link, images and point
  clouds near the size limit arrived intact, the image topic (`latest`)
  never held more than one waiting, and the payload that arrived came to
  about 1.4 Mbit/s of the 2 Mbit/s link.
- **Large messages slow everything else on that bridge.** The SDK handles
  a received message on the event loop that also sends, so while a large
  message is being received nothing else moves: about 175 ms for 100 KB on
  an Apple M-series laptop, longer on small boards and CI runners. In CI,
  of 100 Twist commands sent at 10 Hz while 100 KB images arrived at 2 Hz,
  37 to 80 got through (the rest were replaced by newer ones), with gaps of
  up to 0.2 to 0.5 s; without the images all 100 arrived, at a median of
  5 to 10 ms. Keep images and point clouds off a link that carries
  commands, or send them small and slow.
- **Storage speed.** The SDK flushes its state to `state_dir` durably, on
  the thread that also moves every message, so slow storage holds up
  traffic in both directions while a flush waits. Measured with the
  Offline Protocol MAVLink bridge on CI runners: single SDK calls of up to
  about 1 s on the runner's disk, none with the state on tmpfs. Put
  `state_dir` on an SSD, eMMC or a high-endurance SD card, not a slow SD
  card, USB stick or network file system (and not tmpfs: it holds the
  identity).
- **Order.** `latest` values never go backwards. `reliable` messages all
  arrive once, but after loss, an outage or a restart some arrive after
  newer ones; add a sequence number if your consumer needs order.
- **Not in 0.1.x:** ROS services and actions, parameters, `/tf` aggregation.
- **Different distros.** A Humble robot and a Jazzy operator station are
  tested with `std_msgs`, `geometry_msgs` and `sensor_msgs` types, whose
  definitions are the same in both. A message whose definition differs
  between the two sides is refused only if its type name differs; the bridge
  does not compare definitions.
- `latest` topics use the SDK's ephemeral sends, which go over a live direct
  link only; to reach a peer through relays, use `reliable`.

## What is tested

[![Soak on main](https://github.com/Offline-Protocol/offline-protocol-ros2/actions/workflows/soak.yml/badge.svg?branch=main)](https://github.com/Offline-Protocol/offline-protocol-ros2/actions/workflows/soak.yml?query=branch%3Amain)

CI builds Humble and Jazzy on x86_64 and arm64, runs two isolated ROS graphs, checks the release quick start and measures delivery under network impairment.

<details>
<summary>Test scenarios, measurements and pass criteria</summary>

All of it runs in GitHub Actions, workflow **CI** (`.github/workflows/ci.yml`),
on every pull request and on `main`.

| Job | What it verifies |
|---|---|
| `Unit and SDK tests` (Python 3.10, 3.12) | `ruff` lint; seeded fuzz and property tests with tens of thousands of generated and mutated cases for the envelope decoder, the core's inbound path, the configuration loader and the parameter file reader, and 1000 mutated, random and hostile messages from a listed peer through a real SDK link (every well-formed one published once and intact, nothing else, everything counted); the restart wait for local subscribers, the clock offset estimate across a step of our own clock, the inbound wait at the receiving rate, transient-local replay and one log line a minute for a peer sending the wrong type, with a fake mesh; configuration validation (every key, every error path, every shipped example file); envelope encoding and rejection of malformed input, including deeply nested JSON; token buckets, latest-value slot, bounded queue, inbound ordering per sender run, echo filter; every inbound drop rule of the core with a fake mesh, including senders refused by the mesh layer; the staleness watchdog with a fake clock; the launch preflight check. Over real SDK links on loopback: identity creation and reuse, a wrong store key and an unwritable state directory reported without a traceback (this one runs in these jobs only: the ROS jobs run as root, which ignores directory modes, and skip it), MLS session, reliable delivery in order, latest coalescing at 5 Hz, sender size limit, type mismatch refused, direction, no echo on a `both` topic, a zero after 300 ms of silence with the link still up, every delivered message reported encrypted, zero Twist on link loss, latest values dropped while the link is down, an engine that stops after start-up is detected; three bridges in a full mesh sharing a `both` topic (each message arrives once at each other bridge, no loops, also with one shared local name); an identity not in `peers` that connects and sends is dropped and counted; a dialled endpoint that answers with another identity is refused; the compose example parses |
| `ROS 2 humble x86_64`, `ROS 2 humble aarch64`, `ROS 2 jazzy x86_64`, `ROS 2 jazzy aarch64` | Builds `docker/Dockerfile` (SDK from PyPI, package built with colcon) and runs all of the above inside it, plus `test/integration/test_two_graphs.py`: two ROS graphs in domains 11 and 22 with discovery limited to localhost, proven unable to see each other, joined only by two bridge nodes (`ros2 run`) over an SDK peer stream. It checks that `std_msgs/String` (reliable, complete and in order), `geometry_msgs/PoseStamped` (latest, rate-limited to 5 Hz, newest wins, never backwards), `sensor_msgs/LaserScan` (360 ranges intact) and `geometry_msgs/Twist` cross in the configured direction and not the other; unlisted topics do not cross; sender and receiver size limits; sender and receiver rate limits; type mismatch refused; a `both` topic does not loop; latency is reported; when the operator's bridge is paused (SIGSTOP, so its stream stays open and nothing is sent) robot A publishes a zero Twist about a second later from `stale_after_ms` while the link still reads as up; when one bridge is stopped the other publishes a zero Twist, drops latest values instead of queueing them, and delivers reliable messages queued during the outage once the bridge is restarted |
| same jobs | Runs the README quickstart with the `ros2` CLI (`test/quickstart_smoke.sh`), including `bridge.launch.py` and `bridge_with_params.launch.py` starting a bridge from a good configuration, and `bridge.launch.py` ending, without starting the node, on a broken configuration or a missing store key; packages the install space and installs that tarball into a clean `ros:<distro>-ros-base` image as a smoke test |
| `Impairment ROS 2 humble`, `Impairment ROS 2 jazzy` (`test/netem`) | Each machine is a Linux network namespace with its own ROS graph, joined to the others only by the bridge nodes over a veth link shaped with `tc netem`. 5, 20 and 50 % packet loss both ways (all reliable events arrive once, `latest` never goes backwards, the link recovers, memory bounded); 300 ms delay with 100 ms jitter, 25 % reordering and 10 % duplication; a 30 s outage, silent and with the interface down (zero Twist from `stale_after_ms` within 3 s, `latest` queues at most one, every reliable event arrives afterwards); SIGKILL and restart of each bridge mid-traffic (newer run accepted, every event queued while the operator's bridge was dead delivered once, zero Twist when it died); transient-local data published before the link existed, then each bridge restarted; one bridge's clock 60 s behind and then the other's stepped back an hour (status keeps coming, reliable messages with and without `ttl_ms` and `latest` values still arrive); two robots and an operator under 10 % loss (each robot takes commands only from the operator, a `both` topic reaches every other machine once with no loops, one robot dying does not disturb the other); `sensor_msgs/Image` and `PointCloud2` up to and one byte past the 190000-byte limit over a 2 Mbit/s link (intact, oversize dropped and counted on each side); 50 topics at once, a 20000-message flood on a `latest` and a `reliable` topic (coalesced or dropped, never queued) and 20 publishers and 20 subscribers on one topic; best effort, reliable and transient-local QoS with a late joiner; a hostile client on the listen port sending garbage, malformed frames, connection churn and held idle connections (link and memory unaffected, a restarted peer still links); large first frames from a hostile client, recorded as an expected failure (see Security model), and the same attack kept out by the firewall rules in Security model; a 3-minute soak with an outage every 2 minutes that fails on lost or repeated events, a queue over its bound, or memory that keeps growing; bad configurations, an unset or wrong store key, a busy listen port and a read-only or full state directory (the node ends within a second with the documented exit code and a message naming the problem, a wrong key never replaces the identity); the state disk filling up while the bridge runs (it says the disk is full, keeps the refused reliable events and delivers all of them once there is space, without a restart). RSS and queue sizes are sampled throughout |
| `Humble robot to Jazzy operator station` (`test/crossdistro`) | A Humble container and a Jazzy container, each with its own ROS graph, bridged over the peer stream on a Docker network: `std_msgs/String` (reliable, complete and in order), `geometry_msgs/PoseStamped`, `sensor_msgs/LaserScan` and a 100 KB `sensor_msgs/Image` (bytes intact) from Humble to Jazzy, `geometry_msgs/Twist` from Jazzy to Humble, an unlisted topic does not cross, and neither graph can see the other |
| `GitHub Release` (tags only) | Attaches the four tarballs, a source tarball and SHA-256 files, only if every job above passed |

The **Soak** workflow (`.github/workflows/soak.yml`, weekly and on demand)
runs the soak for 25 minutes (or as long as asked) on both distros, with the
same pass rules and `soak.csv` of RSS and queue sizes every 5 s as an
artifact, and the fuzz tests at 20 times their case count.

</details>

## Not yet tested

- Bluetooth LE between machines (`transport.ble: true`), and any real radio
  or IP mesh hardware. CI uses TCP peer streams over loopback, veth links
  shaped with `tc netem`, and a Docker network.
- The internet relay (`transport.relay_url`) and DNS-SD discovery
  (`transport.lan.discover` / `advertise`).
- Multi-hop delivery through a third device (three bridges are tested, but
  each pair is linked directly).
- A radio that silently drops out, on real hardware. It is simulated with
  `tc netem` dropping every packet for 30 s: the link was not yet reported
  down when the 30 s ended, as the SDK's keepalive timings predict, and the
  `stale_after_ms` zero came 1.1 to 1.4 s after the link went quiet.
- The bridge node exiting after its engine stops: the detection is tested at
  the SDK level, the process exit and the respawn that follows are not.
- Soak runs longer than the Soak workflow's 25 minutes, and throughput
  beyond the loads above.
- Bridging Jazzy to Humble with the robot on Jazzy (the cross-distro test
  puts the robot on Humble; both directions of traffic are covered), and
  messages whose definitions differ between the two sides.
- RMW implementations other than each distro's default (Fast DDS), including
  Cyclone DDS and Zenoh.
- The systemd unit in `deploy/systemd/`.
- ROS 2 distributions other than Humble and Jazzy.
- Phones or other Offline Protocol apps on the same mesh.
- Running on macOS (the SDK has a macOS arm64 wheel; only the non-ROS tests,
  the SDK fuzz test and the `quickstart` setup command have been run there,
  by hand; the bridge node needs ROS 2, which was not installed).
- Services, actions and parameters: not supported in 0.1.x.

## Documentation

| Guide | What it covers |
|---|---|
| [Integration](docs/INTEGRATION.md) | Robot and operator setups, launch files and containers |
| [Configuration](docs/CONFIGURATION.md) | Topic rules, QoS, watchdogs and status counters |
| [Architecture](docs/ARCHITECTURE.md) | Message flow, loop prevention and restart behavior |
| [Troubleshooting](docs/TROUBLESHOOTING.md) | Symptoms, diagnostics and fixes |
| [SDK limitations](docs/SDK-ASKS.md) | Known constraints and workarounds |
| [Example configurations](config) | Reference configurations for evaluation and deployment |
| [Security model](#security-model) | Peer identity, trust and network exposure |
| [Test results](#what-is-tested) | CI coverage, [limits](#limits) and [untested scenarios](#not-yet-tested) |
| [Changelog](CHANGELOG.md) | Changes by version and [release downloads](https://github.com/Offline-Protocol/offline-protocol-ros2/releases) |

## Integration and support

- **Deployment planning** — Review the [integration guide](docs/INTEGRATION.md), [security model](#security-model) and [operating limits](#limits).
- **Technical issues** — Use [GitHub Issues](https://github.com/Offline-Protocol/offline-protocol-ros2/issues) to report a reproducible problem. Include the adapter version, platform and sanitized configuration.
- **Security reports** — Request a private reporting channel through [Offline Protocol](https://offlineprotocol.com). Keep credentials, network details and operational logs out of issue reports.
- **Commercial licensing** — Contact [legal@offlineprotocol.com](mailto:legal@offlineprotocol.com) with the intended deployment and distribution model.

## Support and trade compliance

The public repository provides software **as is**. It includes no dedicated technical support, custom integration or hosted services. Offline Protocol does not provide those services to restricted parties, in restricted jurisdictions or for restricted end uses where applicable sanctions or export controls prohibit them.

Use GitHub Issues for reproducible software defects and feature proposals. Share only synthetic examples. For U.S. guidance, consult [OFAC sanctions programs](https://ofac.treasury.gov/sanctions-programs-and-country-information) and [EAR Part 746](https://www.bis.gov/regulations/ear/746).

## Development

Run these checks from the repository root. The unit and SDK tests run without ROS 2.

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install pyyaml pytest ruff offline-protocol-sdk==0.36.0
ruff check .
pytest test/unit test/sdk
```

See [CONTRIBUTING.md](CONTRIBUTING.md) for the full test setup and pull request guidelines.

## License

Copyright © Offline Protocol, Inc.

The bridge is **dual-licensed**.

- **GNU Affero General Public License v3.0 only** — See [LICENSE](LICENSE) for the AGPL-3.0-only terms.
- **Commercial license** — Contact [Offline Protocol, Inc.](mailto:legal@offlineprotocol.com) for terms covering this bridge.

The [Offline Protocol SDK](https://github.com/Offline-Protocol/offline-protocol-sdk#license) has its own licensing and
[trademark guidance](https://github.com/Offline-Protocol/offline-protocol-sdk/blob/main/TRADEMARKS.md).

The SDK includes encryption software. Review applicable export and import requirements before distributing a product that includes the SDK.
