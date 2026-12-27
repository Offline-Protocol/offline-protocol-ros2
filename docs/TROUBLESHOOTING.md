# Troubleshooting

Start with the status topic. Almost every problem shows up there as a
counter or a `false`:

```bash
ros2 topic echo /offline_protocol_bridge/status --field data
```

For more detail, run the node with `-p log_level:=debug`, which also turns on
the SDK's own event log.

## `identity` fails

| Message | Cause and fix |
|---|---|
| `cannot create or open the state directory /var/lib/...: Permission denied` | A normal user cannot create directories under `/var/lib`. Create it for the user that runs the bridge (`sudo install -d -m 700 -o "$USER" <dir>`, or `-o ros` for the systemd unit's user) and run `identity` as that user (`sudo -u ros -E ...`) |
| `could not open the identity in <dir>: ...` | The state directory was created with a different store key, or a bridge is running with it. Use the original key, or stop the bridge first. Do not delete the directory unless you accept a new address |
| `environment variable ... is not set` | Export the store key first |

## `ros2 launch` ends with `configuration error`

The launch files check the configuration file, the message types and the
store key before starting the node. The message after `configuration error:`
names the problem; the table below applies to it as well. Nothing is started
or respawned until it is fixed.

## The node exits at start-up

| Message | Cause and fix |
|---|---|
| `configuration error: <file>: topics[3].type: must look like geometry_msgs/msg/Twist` | The YAML is wrong at the named key. [CONFIGURATION.md](CONFIGURATION.md) lists every key |
| `configuration error: topic /x: cannot load message type ...` | The message package is not installed or not sourced on this machine. Install it (`apt install ros-$ROS_DISTRO-<pkg>`) or source the workspace that builds it |
| `environment variable OFFLINE_PROTOCOL_STORE_KEY is not set` | Export the store key before starting, or set it in the service's environment file |
| `... must hold a 32-byte store key as 64 hex digits or as base64` | The key is malformed. Use `openssl rand -hex 32` |
| An SDK error while opening the store (the key was refused, or the directory is held) | The state directory was created with a different key, or another process (a second bridge, the `identity` tool) has it open. Stop the other process, or use the original key. Do not delete the directory unless you accept a new address |
| `ModuleNotFoundError: No module named 'offline_protocol_sdk'` | Install the SDK into the Python that ROS uses: `pip3 install offline-protocol-sdk==0.36.0` (with `PIP_BREAK_SYSTEM_PACKAGES=1` on Ubuntu 24.04) |
| `pip` finds no matching distribution | The SDK has wheels for glibc 2.34+ on x86_64 and aarch64 and for macOS arm64. Older distributions, 32-bit ARM and musl (Alpine) are not supported |
| `OSError: [Errno 98] Address already in use` | Another process listens on `transport.lan.listen_port`. Change the port or stop the other process |

## `link_up` stays `false`

Check in this order:

1. **Both bridges are running** and each prints `bridge <name> up as off1...`.
2. **Addresses match.** Each side's `peers[].address` must be exactly what
   `identity` printed on the other machine. A rebuilt machine with a new
   state directory has a new address.
3. **Someone dials.** At least one side needs the other's `endpoint`
   (`host:port`), or both need `transport.lan.discover: true` with the `lan`
   extra installed.
4. **The port is reachable.** From the dialling machine:
   `nc -vz <host> 7878`. Open the port in the firewall
   (`sudo ufw allow 7878/tcp`) and check `listen_host` is not `127.0.0.1` on
   the listening side.
5. **`connected: true` but `session: false`.** The stream is up but the
   encrypted session has not formed yet. It normally takes under a second on
   a LAN and a few seconds over slow radios. If it never forms, check both
   sides use the same `bridge.app_label` and SDK version 0.36.0.

## Messages do not arrive

Look at the sender's `topics.<topic>` counters, then the receiver's.

| Counter | Meaning | Fix |
|---|---|---|
| Sender has no `out_offered` for the topic | The bridge's subscription hears nothing | The topic name or type differs from what your node publishes (`ros2 topic info -v <topic>`), or the QoS is incompatible: set `qos.reliability: best_effort` if your publisher is best effort and you overrode the defaults |
| `out_dropped_oversize` | Messages are larger than `max_message_bytes` | Raise the limit or send a smaller message |
| `out_dropped_rate`, `out_replaced_latest` | The source is faster than `max_rate_hz` | Expected for `latest`. For `reliable`, raise `max_rate_hz` or `queue_depth`, or slow the source |
| `not_sent_no_link_or_error` with `mesh.no_link_drops` | `latest` messages while the link is down | Expected; they are not queued by design |
| Receiver `in_unlisted_topic` | The receiver does not list the topic as `in` or `both` | Add it to the receiver's `topics` |
| `in_type_mismatch` | The two sides configured different types | Use the same `type` on both sides |
| `in_oversize`, `in_rate` | The receiver's own limits are lower than the sender's | Align the two configurations |
| `in_peer_not_allowed` | The topic's `peers` list on the receiver excludes this sender | Add the peer name |
| `in_unknown_peer` (and `mesh.unknown_sender`) | The sender's address is not in the receiver's `peers`. These are dropped before any other check | Add it, with the right address, if it is a bridge you want to hear from |
| `in_unencrypted` (and `mesh.unencrypted_dropped`) | The SDK delivered a message it reports as not encrypted | Should not happen between two bridges; check both run SDK 0.36.0 with the bridge's own configuration |
| `in_stale` | A `latest` message older than one already published | Normal after reordering; no action |
| `in_invalid_payload` | The bytes do not deserialize as the type | The sender's message definition differs (different package version) |
| Receiver `published` grows but your node sees nothing | Local QoS or discovery | Check `ros2 topic info -v` on the receiving side. After a bridge restart its publishers must be discovered again: `reliable` messages wait up to `bridge.startup_hold_s` (5 s) for a subscriber (`in_held_for_subscribers`). If your node takes longer to appear, raise it, or use `qos.durability: transient_local` on inbound `reliable` topics so late subscribers get the last messages |
| `expired_undelivered` | The SDK gave up on `reliable` messages after `ttl_ms` | The link was down longer than `ttl_ms`, or the peer's clock is far ahead (see `peers[].clock_offset_ms`); raise `ttl_ms` or sync clocks |
| `failed_undelivered` | The SDK gave up for another reason, usually its outbox being full | The topic offers more `reliable` messages than the link drains (on loopback the SDK carried about 40 to 80 a second to one peer). Lower `max_rate_hz` or send fewer, larger messages |
| `in_held_now` stays above 0 | `reliable` messages are waiting for this bridge's rate limit after a backlog | Normal for a few seconds after an outage. If it stays, the sender is faster than this bridge's `max_rate_hz`; align them |

## The robot keeps moving when the operator disconnects

`on_link_loss: publish_zero` publishes one zero message when the bridge
notices the link is down. That is within `link_check_period_s` (0.5 s) when
the stream closes, but when a radio silently stops passing traffic it takes
until TCP gives up on the stream: about 30 s on Linux (the SDK's keepalive
of 15 s idle plus 3 probes 5 s apart, and a 30 s limit on unacknowledged
data), and possibly longer on macOS. During that time the last `latest`
command stays applied.

Set `stale_after_ms` on the command topic (for example 500 for commands at
10 to 20 Hz). The bridge then publishes a zero when no command has arrived
for that long, whatever the link state says. `topics./cmd_vel.stale_zero_published`
counts them. Always keep a command timeout in your base controller as well.

## The robot stops while the operator is still driving

`stale_zero_published` grows during normal driving: commands arrive with
gaps longer than `stale_after_ms`. Check the sender's `out_replaced_latest`
and the receiver's `in_rate` and `in_stale`; lower the command rate to what
the link carries, or raise `stale_after_ms` to a few times the real gap.

## `sending to ... failed` in the log

The SDK refused to take a message. With `(the file system of the state
directory ... is full)` the disk is full: the SDK cannot write its store
and reports it as `EncryptFailed: ... Malformed plaintext`. Free space on
that file system; the bridge keeps the refused `reliable` messages
(`send_failed_waiting` per topic) and sends them once the SDK accepts them,
without a restart. `latest` messages are not kept. Give the state directory
a file system that does not fill with logs or recordings.

## Reliable messages arrive out of order

Expected after loss, an outage or a restart: every message arrives once,
but the SDK's retries can deliver older ones after newer ones. Put a
sequence number or a stamp in the message if the consumer needs order.
`latest` topics never go backwards.

## The bridge slows to a crawl while nothing seems wrong

Look for connections to the listen port from addresses that are not your
peers (`ss -tn sport = :7878`). A device that sends large first frames makes
the SDK spend about 1.3 s of CPU on each 1 MiB frame, and the bridge slows
to about one message a second while it keeps doing so. Accept the port only
from your peers' addresses (README, Security model, has the two `iptables`
rules), or set `listen_host` to an interface that only your peers can reach.

## A peer's clock is far off

`peers[].clock_offset_ms` in the status topic shows how far each peer's
clock is from this machine's, and the log warns once a minute when it is
more than 2 s. The bridge moves the expiry of `reliable` messages by how far
the peer is ahead (`ttl_moved_for_peer_clock`), so they are not dropped on
arrival, but sync the clocks (chrony between the machines, or GPS time).

## The bridge exits with `the Offline Protocol engine stopped`

The SDK's event loop ended while the node was running. The node exits with
code 1 on purpose, so launch respawn or systemd `Restart=on-failure` starts a
fresh one. If it repeats, run with `-p log_level:=debug` and include the log
in a report.

## High latency or bursts

- Lower `max_rate_hz` and `max_message_bytes` on every topic until the total
  fits your link. A full link queues in the SDK and the radio and adds
  latency to everything.
- Give urgent topics `priority: high` (or `critical`).
- Do not bridge `/tf`, images or point clouds.

## Two bridges on one machine

Each needs its own `bridge.name`, `state_dir`, store key variable (or key)
and `listen_port`. They can share one ROS graph or use different domains; in
one graph, also give each its own `bridge.status_topic` and node name
(`node_name:=` in the launch file).

## Collecting a report

When asking for help, include: the output of `ros2 topic echo --once
/offline_protocol_bridge/status --field data` on both sides, both
configuration files with addresses shortened, `pip3 show
offline-protocol-sdk`, `echo $ROS_DISTRO`, and the bridge log at
`log_level:=debug` covering the problem. Never include the store key.
