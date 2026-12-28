# Configuration

The bridge reads one YAML file, named by the node's `config_file` parameter.
The file is checked completely at start-up: an unknown key, a wrong type or a
value out of range stops the node with a message that names the key, for
example `topics[2].max_rate_hz: must be between 0.01 and 1000.0`.

```bash
ros2 run offline_protocol_ros2 bridge --ros-args -p config_file:=/etc/offline-protocol-ros2/robot1.yaml
```

The file has four sections: `bridge`, `transport`, `peers` and `topics`.

## ROS parameters

| Parameter | Type | Default | Meaning |
|---|---|---|---|
| `config_file` | string | (required) | Path to the bridge YAML |
| `log_level` | string | `info` | Level for the adapter's Python loggers (`debug`, `info`, `warning`, `error`). At `debug` the SDK's engine events are logged too |

`config/bridge_params.yaml` is a parameter file you can pass with
`--params-file` or to `bridge_with_params.launch.py`.

## Launch arguments

| Launch file | Argument | Default | Meaning |
|---|---|---|---|
| `bridge.launch.py` | `config_file` | (required) | Path to the bridge YAML |
| | `node_name` | `offline_protocol_bridge` | Node name |
| | `namespace` | empty | Node namespace |
| | `log_level` | `info` | As the `log_level` parameter |
| | `respawn` | `true` | Restart the node 2 s after it exits |
| `bridge_with_params.launch.py` | `params_file` | (required) | ROS 2 parameter file that sets `config_file` |
| | `respawn` | `true` | As above |

Both launch files check the configuration, the message types and the store
key before starting the node and end the launch on a problem, so a broken
file is not respawned forever.

## Environment

| Variable | Meaning |
|---|---|
| `OFFLINE_PROTOCOL_STORE_KEY` (or the name in `bridge.store_key_env`) | 32-byte key that seals the identity on disk, as 64 hex digits or base64. Required. Create it once with `openssl rand -hex 32` or `ros2 run offline_protocol_ros2 identity --new-store-key` and keep it with the machine's other secrets. Losing it, or `bridge.state_dir`, gives the bridge a new address |
| `ROS_DOMAIN_ID`, `ROS_LOCALHOST_ONLY`, `ROS_AUTOMATIC_DISCOVERY_RANGE` | Standard ROS 2 settings for the local graph; the bridge does not change them |

## `bridge`

| Key | Type | Default | Meaning |
|---|---|---|---|
| `name` | string | (required) | This bridge's name. Letters, digits, `_`, `.`, `-`, up to 64. Carried in every envelope and used as the SDK profile |
| `state_dir` | path | (required) | Where the sealed identity (`mls/`), the SDK's delivery state (`state/`), the bridge's run counter (`bridge_boot_counter`) and its record of published reliable messages (`delivered`, bounded) live. `~` and `$VARS` are expanded. Must persist across restarts and be writable only by the bridge's user. Create it for that user before the first run (`sudo install -d -m 700 -o <user> <dir>`) when its parent is not writable, as with `/var/lib` |
| `store_key_env` | string | `OFFLINE_PROTOCOL_STORE_KEY` | Name of the environment variable that holds the store key |
| `app_label` | string | `offline-protocol-ros2` | SDK application label. Leave it unless you run several unrelated meshes |
| `status_topic` | topic | `/offline_protocol_bridge/status` | Where the bridge publishes its status (`std_msgs/msg/String`, JSON) |
| `status_period_s` | number | `1.0` | Status publish period, 0.1 to 3600 |
| `link_check_period_s` | number | `0.5` | How often link state is checked, 0.05 to 60 |
| `max_pending_per_peer` | integer | `64` | Most `reliable` messages the SDK holds for one unreachable peer (oldest dropped first) |
| `max_pending_global` | integer | `1024` | Most `reliable` messages the SDK holds in total |
| `startup_hold_s` | number | `5.0` | 0 to 60. For this long after start, an inbound `reliable` message waits until its local publisher has at least one subscriber. A restarted bridge gets the SDK's backlog within a second, before DDS has matched its new publishers with your nodes; published then, the backlog would be lost. `0` turns the wait off. Messages that wait count as `in_held_for_subscribers` |

## `transport`

| Key | Type | Default | Meaning |
|---|---|---|---|
| `lan.enabled` | bool | `true` | TCP peer streams on the local network (the SDK's `PeerStreamManager`) |
| `lan.listen_host` | string | `0.0.0.0` | Address to listen on. Use the radio or mesh interface's address to keep the port off other networks |
| `lan.listen_port` | integer or null | `7878` | TCP port. `0` picks a free port; `null` listens on nothing and only dials out |
| `lan.discover` | bool | `false` | Find peers on the LAN with DNS-SD. Needs `pip install 'offline-protocol-sdk[lan]'`. Not covered by CI |
| `lan.advertise` | bool | `false` | Announce this bridge on the LAN with DNS-SD. Same requirement. Not covered by CI |
| `ble` | bool | `false` | Bluetooth LE through BlueZ (central and peripheral). Not covered by CI; see the README |
| `relay_url` | string | none | `ws://` or `wss://` URL of an Offline Protocol internet relay, used when the internet is available. Not covered by CI |

At least one transport must be enabled.

## `peers`

A list. Every remote bridge this one talks to must be listed; messages from
any other address are dropped.

| Key | Type | Default | Meaning |
|---|---|---|---|
| `name` | string | (required) | Your name for the peer, used in `topics[].peers` and the status topic |
| `address` | string | (required) | The peer's `off1...` address, printed by `ros2 run offline_protocol_ros2 identity --config <its config>` on that machine |
| `endpoint` | `host:port` | none | Where to dial the peer. When set, the stream is pinned to `address`. Leave it out on the side that only listens; at least one side of each pair needs it (or DNS-SD) |
| `namespace` | string | none | Prefix for inbound topics from this peer: `/robot2` turns `/pose` into `/robot2/pose` |

## `topics`

A list. Only topics listed here cross, in the listed direction.

| Key | Type | Default | Meaning |
|---|---|---|---|
| `topic` | topic | (required) | Absolute topic name. On the sender this is the local topic subscribed to; on the wire and at the receiver it identifies the stream |
| `type` | string | (required) | ROS type, `package/msg/Name`. The package must be installed. Must match on both sides or the receiver drops the message |
| `direction` | `in`, `out`, `both` | (required) | `out`: send local messages. `in`: publish messages from peers. `both`: both |
| `peers` | list of names | all peers | Which peers this entry applies to, for sending and for accepting |
| `remap` | topic | none | Local name for inbound messages; overrides the peer's `namespace` |
| `delivery` | `latest`, `reliable` | `latest` | See below |
| `max_rate_hz` | number | `10` | Outbound: most messages per second sent (token bucket, burst 1). Inbound: most accepted per second per peer (with 20 % slack and a burst of 3). 0.01 to 1000 |
| `max_message_bytes` | integer | `65536` | Largest serialized message, checked on both sides. 1 to 190000 |
| `ttl_ms` | integer | `5000` | `reliable` only: the expiry runs from the first send attempt. Time waiting to retry a refused send counts toward this limit. `0` sets no per-message expiry; the SDK's pending limit then applies, which the bridge sets to the largest `ttl_ms` of any reliable topic and at least 60 s |
| `queue_depth` | integer | `10` | `reliable` only: outbound messages held while waiting for the rate limit, oldest dropped when full. `0` means no queue: over-rate messages are dropped |
| `priority` | `low`, `medium`, `high`, `critical` | `medium` | SDK message priority |
| `validate` | bool | `true` | Inbound: check the bytes deserialize as `type` before publishing |
| `on_link_loss` | `none`, `publish_zero` | `none` | Inbound only: when the bridge sees a peer feeding this topic go down, publish one default-constructed message (a zero Twist for `cmd_vel`) on each local name it feeds. A closed stream is seen within `link_check_period_s`; a radio that goes silent is seen only when the SDK's TCP keepalive gives up, about 30 s on Linux. Pair it with `stale_after_ms` for anything that moves |
| `stale_after_ms` | integer | `0` (off) | Inbound only: when nothing has been published from a peer on this topic for this many milliseconds, publish one default-constructed message on that peer's local name. Armed by each message, so one silence gives one zero, and nothing is published before the first message. Works while the link still looks up. 0, or 50 to 3600000. Pick a few times the sender's normal gap (500 for a 10 to 20 Hz `cmd_vel`). Checked every fifth of the shortest `stale_after_ms`, between 20 and 250 ms |
| `qos` | mapping | see below | Local QoS for the bridge's subscription and publisher |

### `delivery`

| | `latest` | `reliable` |
|---|---|---|
| Use for | State that the next message replaces: poses, odometry, battery, velocity commands, low-rate scans | Events that must all arrive: mission commands, alarms, task claims, map diffs |
| Sender keeps | One message per topic; a newer one replaces an unsent older one | A FIFO of `queue_depth` messages |
| Link down | Dropped at once and counted | Held by the SDK (bounded) until the peer is back or `ttl_ms` passes |
| Receiver drops | Anything older than what it already published | Exact repeats only |
| Over the receiver's rate | Dropped and counted (`in_rate`) | Waits, bounded, and is published at the receiver's rate (`in_held_for_rate`) |
| Order | Never goes backwards | Every message arrives once, but not always in send order: after loss, an outage or a restart, CI sees messages from the retried backlog arrive after newer ones. Put a sequence number or stamp in the message if order matters |
| SDK call | `send_message_rich` with `ephemeral=True` | `send_message_rich` with `expires_at_ms` |

### `qos`

| Key | Values | Meaning |
|---|---|---|
| `reliability` | `reliable`, `best_effort` | |
| `durability` | `volatile`, `transient_local` | |
| `depth` | 1 to 1000 | History depth (keep last) |

Without a `qos` block the bridge picks defaults that match most endpoints:
its subscription is best effort with depth 1 for `latest` topics and
reliable with depth `queue_depth` for `reliable` topics, and its publisher is
reliable with depth 10. A best-effort subscription matches both reliable and
best-effort publishers, and a reliable publisher matches both kinds of
subscriber. A `qos` block applies to both the subscription and the publisher.

With `durability: transient_local` on an outbound topic the bridge keeps the
last `depth` messages it sent and sends them again to a peer whose link
comes up, so a latched value (a map, a mission) reaches a peer that
restarted or was not linked when it was published. Set the same durability
on the receiving side, so its publisher keeps the value for late local
subscribers. CI tests both bridges restarting with latched data.

## A complete example

```yaml
bridge:
  name: robot1
  state_dir: /var/lib/offline-protocol-ros2/robot1

transport:
  lan:
    listen_host: 0.0.0.0
    listen_port: 7878

peers:
  - name: operator
    address: off1q...           # from `identity` on the operator machine
    endpoint: 192.168.50.10:7878

topics:
  - topic: /robot1/pose
    type: geometry_msgs/msg/PoseStamped
    direction: out
    max_rate_hz: 5
    max_message_bytes: 512
  - topic: /robot1/events
    type: std_msgs/msg/String
    direction: out
    delivery: reliable
    queue_depth: 50
    ttl_ms: 600000
    priority: high
  - topic: /robot1/cmd_vel
    type: geometry_msgs/msg/Twist
    direction: in
    peers: [operator]
    max_rate_hz: 20
    max_message_bytes: 256
    on_link_loss: publish_zero
    stale_after_ms: 500
```

More in `config/`: `robot.yaml`, `operator_station.yaml`,
`fleet_shared_topic.yaml` and `bridge_params.yaml`. CI loads every one of
them through the validator.

## The status topic

Every `status_period_s` the bridge publishes one JSON document on
`status_topic`:

```json
{
  "bridge": "robot1",
  "address": "off1q...",
  "boot": "7.5c50628a16e8",
  "peers": [{"name": "operator", "address": "off1q...", "link_up": true, "connected": true, "session": true,
             "clock_offset_ms": -12}],
  "mesh": {"sent": 120, "send_errors": 0, "no_link_drops": 3, "received": 40, "events_failed": 0,
           "unknown_sender": 0, "unencrypted_dropped": 0, "expired": 0,
           "sdk_pending_acks": 0, "sdk_retry_queue": 0},
  "inbound": {"in_unlisted_topic": 0, "link_up_events": 1, "clock_beacons_sent": 12, "clock_beacons_received": 12},
  "topics": {
    "/robot1/pose": {"sent": 60, "out_offered": 300, "out_sent": 60, "out_replaced_latest": 240,
                     "out_dropped_oversize": 0, "out_dropped_rate": 0, "out_dropped_queue_full": 0,
                     "out_pending": 0},
    "/robot1/cmd_vel": {"published": 40, "in_rate": 2, "stale_zero_published": 2,
                        "link_loss_zero_published": 1}
  }
}
```

```bash
ros2 topic echo /offline_protocol_bridge/status --field data
```

Counters only appear once they are non-zero (outbound counters and the
`mesh` counters always appear). `boot` is this run's id: the run counter,
a dot, and random hex. Every inbound drop reason is listed in
[ARCHITECTURE.md](ARCHITECTURE.md#message-flow-inbound). Messages refused by
the mesh layer before the bridge's rules (an identity not in `peers`, or a
message the SDK reports as not encrypted) are counted twice: in `mesh`
(`unknown_sender`, `unencrypted_dropped`) and in `inbound`
(`in_unknown_peer`, `in_unencrypted`).

Counters added in 0.1.2:

| Where | Counter | Meaning |
|---|---|---|
| `peers[]` | `clock_offset_ms` | How far that peer's wall clock is ahead of ours (negative: behind), from the clock beacons and message stamps; `null` before the first message. Expiry of `reliable` messages is moved by it when the peer is ahead |
| `mesh` | `sdk_pending_acks`, `sdk_retry_queue` | The SDK's own queue sizes, sampled at each link check |
| `mesh` | `expired` | Messages the SDK reported as expired undelivered |
| `inbound` | `clock_beacons_sent`, `clock_beacons_received` | The small beacon each bridge sends a linked peer on link up and every 10 s (topic `/_opros2/clock`, never published to ROS) |
| topic | `in_held_for_rate` | `reliable` messages that arrived faster than this bridge's `max_rate_hz` (a backlog after an outage) and waited instead of being dropped |
| topic | `in_held_for_subscribers` | `reliable` messages that waited for a local subscriber after start (`startup_hold_s`) |
| topic | `zero_publish_errors` | Failed attempts to publish a zero. An armed `stale_after_ms` watchdog retries on subsequent checks while the topic remains stale. Link loss alone triggers one attempt |
| topic | `in_held_now` | Messages waiting right now |
| topic | `replayed_on_link_up` | Transient-local envelopes sent again to a peer whose link came up |
| topic | `ttl_moved_for_peer_clock` | Sends whose expiry was moved because the peer's clock is ahead |
| topic | `send_failed_kept`, `send_failed_waiting`, `resent`, `send_failed_dropped` | `reliable` messages the SDK refused to take (for example, its store is on a full disk): kept to try again every second, kept now, accepted on a later try, and dropped because more than `queue_depth` (64 when `queue_depth` is zero) were kept or their `ttl_ms` passed |
| `mesh` | `last_send_error` | The SDK's message for the last refused send, with the likely cause when the state directory is full or not writable; `null` if none |
| topic | `expired_undelivered`, `failed_undelivered` | `reliable` messages the SDK gave up on (expired, or another reason such as its outbox being full) |
