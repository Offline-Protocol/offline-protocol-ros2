# Integration guide

This guide takes you from "two machines with ROS 2" to a bridge running as
part of your robot's normal start-up. It assumes you have read the
quickstart in the README.

Contents:

1. [Plan what crosses](#1-plan-what-crosses)
2. [Install on each machine](#2-install-on-each-machine)
3. [Provision identities and exchange addresses](#3-provision-identities-and-exchange-addresses)
4. [Write the configuration](#4-write-the-configuration)
5. [Add the bridge to your launch](#5-add-the-bridge-to-your-launch)
6. [Run it as a service](#6-run-it-as-a-service)
7. [Monitor it](#7-monitor-it)
8. [Deployment recipes](#8-deployment-recipes)
9. [Before you rely on it in the field](#9-before-you-rely-on-it-in-the-field)

## 1. Plan what crosses

The bridge carries what you list and nothing else. Start from the question
"what does the other side need to make a decision?" and keep each topic as
small and slow as that allows.

| Usually worth bridging | Rate to start with | Delivery |
|---|---|---|
| `geometry_msgs/msg/PoseStamped` or a `NavSatFix` | 1 to 5 Hz | `latest` |
| `nav_msgs/msg/Odometry` | 1 to 2 Hz | `latest` |
| `sensor_msgs/msg/BatteryState` | 0.2 to 1 Hz | `latest` |
| Velocity commands (`geometry_msgs/msg/Twist`) from an operator | 10 to 20 Hz | `latest` with `stale_after_ms` (for example 500) and `on_link_loss: publish_zero` |
| Mission or task commands, alarms, short status text | as needed | `reliable` with a `ttl_ms` |
| A downsampled scan (`sensor_msgs/msg/LaserScan`, a few hundred ranges) | 0.5 to 1 Hz | `latest` |

| Do not bridge | Why |
|---|---|
| Camera images, point clouds, raw scans at sensor rate | Megabytes per second; a mesh link carries kilobytes to low megabytes per second, and much less over Bluetooth LE |
| `/tf` and `/tf_static` as a whole | High rate and many frames; publish the one or two poses the other side needs instead |
| Anything a controller needs at a fixed high rate | Mesh latency is tens of milliseconds on a LAN and can be seconds over multiple radio hops |
| Services and actions | Not supported in 0.1.x (see the README) |

To make a slow copy of a fast topic on the robot, use `topic_tools`:

```bash
sudo apt install ros-$ROS_DISTRO-topic-tools
ros2 run topic_tools throttle messages /scan 1.0 /scan_low_rate
```

Then bridge `/scan_low_rate`.

## 2. Install on each machine

Every machine that runs a bridge needs ROS 2 Humble or Jazzy, the Offline
Protocol Python SDK and this package.

### The SDK

```bash
sudo apt install python3-pip
# Ubuntu 24.04 (Jazzy) marks the system Python as externally managed:
export PIP_BREAK_SYSTEM_PACKAGES=1
pip3 install offline-protocol-sdk==0.36.0
# Optional, for DNS-SD discovery on the LAN:
pip3 install 'offline-protocol-sdk[lan]==0.36.0'
```

The SDK ships wheels for Linux x86_64 and aarch64 with glibc 2.34 or newer
(Ubuntu 22.04 and 24.04 qualify) and macOS arm64.

If you prefer not to install into the system Python, create a virtual
environment that can still see ROS's packages and run the bridge from it:

```bash
python3 -m venv --system-site-packages ~/opros2-venv
~/opros2-venv/bin/pip install offline-protocol-sdk==0.36.0
source /opt/ros/$ROS_DISTRO/setup.bash
source ~/opros2-venv/bin/activate
```

### The package

Pick one.

From the release tarball (built and tested in CI for each distro and
architecture):

```bash
sudo mkdir -p /opt/offline_protocol_ros2
sudo tar -C /opt/offline_protocol_ros2 -xzf offline-protocol-ros2-0.1.2-jazzy-linux-aarch64.tar.gz
source /opt/ros/jazzy/setup.bash
source /opt/offline_protocol_ros2/install/setup.bash
```

From source in your workspace. You need `colcon`, which a plain apt install
of `ros-<distro>-desktop` does not include, and, while the repository is
private, a GitHub account with access to the Offline-Protocol organization:

```bash
sudo apt install python3-colcon-common-extensions
cd ~/ros2_ws/src
git clone https://github.com/Offline-Protocol/offline-protocol-ros2.git offline_protocol_ros2
cd ~/ros2_ws
colcon build --packages-select offline_protocol_ros2
source install/setup.bash
```

In a container: `docker/Dockerfile` builds an image on `ros:<distro>-ros-base`
with the SDK and the package installed; `docker/compose.example.yaml` runs it
with host networking next to your other containers.

Check the install:

```bash
ros2 run offline_protocol_ros2 identity --new-store-key   # prints 64 hex digits
```

## 3. Provision identities and exchange addresses

Each bridge has its own identity. Its address (`off1...`) is what the other
bridges put in their `peers` list. Do this once per machine.

```bash
# 1. A store key. Keep it with the machine's other secrets; without it the
#    identity cannot be opened and the bridge would need a new address.
sudo mkdir -p /etc/offline-protocol-ros2
openssl rand -hex 32 | sudo tee /etc/offline-protocol-ros2/store.key >/dev/null
sudo chmod 600 /etc/offline-protocol-ros2/store.key
export OFFLINE_PROTOCOL_STORE_KEY=$(sudo cat /etc/offline-protocol-ros2/store.key)

# 2. The state directory named in bridge.state_dir, owned by the user that
#    will run the bridge. /var/lib needs root to create; the systemd unit
#    runs the bridge as user "ros" (change to your service account).
sudo install -d -m 700 -o ros -g ros /var/lib/offline-protocol-ros2/robot1

# 3. A first configuration with just the bridge section and your topics
#    (peers can be empty for now).
# 4. Create the identity and print the address, as the bridge's user:
sudo -u ros -E ros2 run offline_protocol_ros2 identity --config /etc/offline-protocol-ros2/robot1.yaml
off1q...
```

For a quick trial as yourself, use `-o "$USER"` in step 2 and run step 4
without `sudo -u ros -E`. If the directory is missing or not writable,
`identity` says so and prints the `install -d` command to run.

Collect the addresses from all machines and add them to each machine's
`peers` list. The address is not secret, but it is how the bridge decides
whom to trust, so copy it over a channel you trust (your provisioning
system, a configuration repository), not from a message someone sent you.

Run `identity` while the bridge is stopped; the engine opens its state
directory exclusively.

Back up `bridge.state_dir` together with the store key if you want to keep
an address when a machine is rebuilt. Restoring one without the other does
not work.

## 4. Write the configuration

Start from one of the files in `config/`:

| File | Shape |
|---|---|
| `config/robot.yaml` | A robot that reports pose, odometry, battery, a slow scan and events, and takes `cmd_vel` from an operator |
| `config/operator_station.yaml` | The matching operator laptop, watching two robots |
| `config/fleet_shared_topic.yaml` | Several robots sharing one topic in both directions, each copy under the sender's namespace |
| `config/bridge_params.yaml` | A ROS parameter file pointing at a bridge YAML |

Rules of thumb:

- One side of each pair needs the other's `endpoint` so it can dial. The
  robot that moves the most is a good one to dial out, since the operator's
  address rarely changes.
- Give each peer a `namespace` unless you want its topics merged into your
  own names. With namespaces nothing can loop.
- Set `max_message_bytes` close to the real size of each message type
  (`ros2 topic bw` on the source shows it). A bad publisher then cannot
  flood the link with something unexpected.
- For `reliable` inbound topics, consider `qos.durability: transient_local`
  so that a subscriber that starts, or rediscovers the bridge after a
  restart, still gets the last few messages.

Check a file without starting anything:

```bash
python3 -c "from offline_protocol_ros2.config import load_config; load_config('/etc/offline-protocol-ros2/robot1.yaml'); print('ok')"
```

All the options are in [CONFIGURATION.md](CONFIGURATION.md).

## 5. Add the bridge to your launch

Include the bridge launch file from your robot's bringup:

```python
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os


def generate_launch_description():
    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("offline_protocol_ros2"), "launch", "bridge.launch.py")
        ),
        launch_arguments={"config_file": "/etc/offline-protocol-ros2/robot1.yaml"}.items(),
    )
    return LaunchDescription([bridge])
```

Or run the node directly:

```bash
ros2 run offline_protocol_ros2 bridge --ros-args -p config_file:=/etc/offline-protocol-ros2/robot1.yaml
```

Before the node starts, the launch files check the configuration file, that
every message type is installed, and that the store key variable is set. A
problem there ends the launch with `configuration error: ...` instead of
starting the node. After a successful start the node is respawned with a
two-second delay whenever it exits, including when its Offline Protocol
engine stops; pass `respawn:=false` to turn that off. The store key must be
in the environment of the launch process.

The bridge is an ordinary ROS 2 node. It uses whatever RMW and discovery
settings the rest of your robot uses, so it sits next to Fast DDS, Cyclone
DDS or Zenoh without changing them. CI runs it on the default RMW of each
distro (Fast DDS).

## 6. Run it as a service

`deploy/systemd/offline-protocol-ros2.service` runs the bridge under systemd
with a restricted filesystem view, restart on failure and the store key from
an environment file:

```bash
sudo cp deploy/systemd/offline-protocol-ros2.service /etc/systemd/system/
sudo cp deploy/systemd/offline-protocol-ros2.env /etc/offline-protocol-ros2/bridge.env
sudo chmod 600 /etc/offline-protocol-ros2/bridge.env
sudoedit /etc/offline-protocol-ros2/bridge.env      # ROS_DISTRO, config path, store key
sudo systemctl daemon-reload
sudo systemctl enable --now offline-protocol-ros2
journalctl -u offline-protocol-ros2 -f
```

Set `bridge.state_dir` to `/var/lib/offline-protocol-ros2/<name>` to match the
unit's `StateDirectory`. The unit runs as user `ros`; change `User=` and
`Group=` to your robot's service account.

On the side that listens, accept the mesh port only from your peers'
addresses. Any device that can reach the port can otherwise slow the bridge
by sending large first frames (README, Security model):

```bash
sudo iptables -A INPUT -p tcp --dport 7878 -s <peer address> -j ACCEPT   # one line per peer
sudo iptables -A INPUT -p tcp --dport 7878 -j DROP
sudo apt install -y iptables-persistent && sudo netfilter-persistent save
```

With `ufw` the equivalent is `sudo ufw allow from <peer address> to any port
7878 proto tcp` for each peer and `sudo ufw deny 7878/tcp`. CI tests the
`iptables` form. A side that only dials out can set
`transport.lan.listen_port: null` and expose nothing.

## 7. Monitor it

The bridge publishes its state as JSON on `/offline_protocol_bridge/status`
(`std_msgs/msg/String`) every second:

```bash
ros2 topic echo /offline_protocol_bridge/status --field data
```

What to watch:

| Field | Healthy | Investigate when |
|---|---|---|
| `peers[].link_up` | `true` for the peers you expect | `false` for longer than your link normally drops |
| `mesh.no_link_drops` | Grows only while a link is down | Grows while `link_up` is `true` |
| `mesh.send_errors` | 0 | Any |
| `topics.<t>.out_dropped_rate`, `out_replaced_latest` | Non-zero is normal for fast sources | You expected every message to cross: lower the source rate or raise `max_rate_hz` |
| `topics.<t>.in_type_mismatch`, `in_oversize`, `in_rate` | 0 | The two sides' configurations disagree, or a sender misbehaves |
| `inbound.in_unknown_peer` (also `mesh.unknown_sender`) | 0 | Something with an identity you did not list is sending to you |
| `inbound.in_unencrypted` (also `mesh.unencrypted_dropped`) | 0 | The SDK delivered a message it reports as not encrypted; it was dropped |
| `topics.<t>.stale_zero_published` | Grows only when the operator stops sending | Grows while the operator is still driving: the link is too slow or lossy for the rate, or `stale_after_ms` is shorter than the gap between commands |
| `inbound.in_unlisted_topic` | 0 | A peer sends a topic you did not list |

A small health check for a watchdog or a fleet dashboard:

```python
import json, rclpy
from std_msgs.msg import String

rclpy.init()
node = rclpy.create_node("bridge_health")
def on_status(msg):
    s = json.loads(msg.data)
    down = [p["name"] for p in s["peers"] if not p["link_up"]]
    node.get_logger().info(f"links down: {down or 'none'}")
node.create_subscription(String, "/offline_protocol_bridge/status", on_status, 10)
rclpy.spin(node)
```

## 8. Deployment recipes

### Operator laptop and one robot on an IP radio link

The robot and the laptop share an IP network (point-to-point or mesh radios,
a Wi-Fi access point on the robot) but their DDS traffic must not cross it:
the radio is slow and multicast discovery floods it.

1. Run each side's DDS on its own machine only: `ROS_LOCALHOST_ONLY=1`
   (Humble) or `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (Jazzy), or keep
   them on different `ROS_DOMAIN_ID`s.
2. Bridge only what the operator needs (`config/robot.yaml` and
   `config/operator_station.yaml`). The robot dials the laptop's radio
   address; set `transport.lan.listen_host` on the laptop to its radio
   interface address so port 7878 is not exposed elsewhere.
3. On `cmd_vel` set `stale_after_ms` (for example 500, a few times the
   gap between commands) and `on_link_loss: publish_zero`, and keep your
   robot's own command timeout as well; the bridge's zero is an extra stop,
   not the only one. `stale_after_ms` is what stops the robot quickly when
   the radio goes quiet: link-loss detection alone takes about 30 s on Linux
   in that case.

This is the setup CI exercises: two graphs that cannot see each other,
joined only by two bridges over a TCP peer stream, also with the link
shaped by `tc netem` (loss up to 50 %, 300 ms delay with jitter, 30 s
outages) between Linux network namespaces.

### Several robots sharing a topic

Three bridges in a full mesh sharing a `both` topic are tested at the SDK
level (`test/sdk/test_trust_and_fleet.py`) and in ROS with two robots and an
operator, each its own graph, under 10 % loss and 50 ms delay
(`test/netem/test_netem.py::test_three_graphs_under_impairment`). Fleets
larger than three are not tested.

Each robot lists the others as peers with a namespace, and lists the shared
topic with `direction: both` (`config/fleet_shared_topic.yaml`). Robot 3
publishes on `/team/claims`; robots 1 and 2 receive it as `/robot3/team/claims`
and send their own back the same way. Every message is sent once to each
peer, so traffic grows with the number of robots: keep the topic slow and
small, and keep teams to a handful of robots per topic.

### Robot and a ground station that comes and goes

A robot works out of range and comes back periodically. Bridge its event
log as `reliable` with a long `ttl_ms` (for example ten minutes) and a
`queue_depth` that covers a mission's worth of events. While the station is
away the SDK holds the messages (bounded by `max_pending_per_peer`); when the
link returns they are delivered. Pose and battery stay `latest`, so the
station sees the current values, not a backlog.

CI tests the delivery of messages queued while the receiving bridge was
down, after it restarts, and of events sent during a 30 s outage. Give the
station's bridge a few seconds after it starts: `reliable` messages wait up
to `bridge.startup_hold_s` (5 s) for your nodes' subscriptions to match, so
the backlog is not published before anyone listens.

### Bridge in a container

Build `docker/Dockerfile` for your distro and run it with `network_mode:
host` (see `docker/compose.example.yaml`) so the bridge joins the robot's
DDS graph and can listen on the mesh port. Mount the configuration
read-only and the state directory as a named volume, and pass the store key
as an environment variable from your secret store.

### Over Bluetooth LE (not yet tested)

The SDK's Python package drives Bluetooth LE through BlueZ, so two Linux
machines with Bluetooth adapters can link with no IP network at all. Set
`transport.ble: true` on both sides. This path is not covered by this
repository's CI; test it on your hardware first, and expect kilobytes per
second, so bridge only the smallest topics at low rates.

## 9. Before you rely on it in the field

- Measure your link: run the bridge with your real configuration and watch
  `out_replaced_latest`, `no_link_drops` and the receive side's counters for
  an hour on the real radios.
- Firewall the listen port to your peers (section 6).
- Sync clocks between the machines (chrony, or GPS time). The bridge
  corrects `reliable` expiry for a peer whose clock is ahead, but only as
  well as its last minute of samples.
- Keep your robot's own safety behaviour (command timeouts, e-stop) in place.
  The bridge is a communication path, not a safety system.
- Decide your license: the bridge and the SDK are AGPL-3.0-only. If you ship them
  inside a closed-source product, contact Offline Protocol for a commercial
  license (README, License section).
