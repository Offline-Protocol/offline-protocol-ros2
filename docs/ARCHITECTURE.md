# Architecture

This document explains how a ROS 2 message gets from one robot to another
through the bridge, what the bridge does to keep a weak link usable, and what
happens when things go wrong.

## Pieces

```mermaid
flowchart LR
  subgraph RobotA["Robot A (ROS_DOMAIN_ID any)"]
    PA[Your nodes] -- DDS / Zenoh --> SA[raw subscription]
    SA --> CA[BridgeCore A]
    CA --> MA[MeshLink A<br/>Offline Protocol SDK]
  end
  subgraph RobotB["Robot B"]
    MB[MeshLink B<br/>Offline Protocol SDK] --> CB[BridgeCore B]
    CB --> PB[publisher] -- DDS / Zenoh --> NB[Your nodes]
  end
  MA <-- "MLS-encrypted SDK messages<br/>LAN peer stream / BLE / relay" --> MB
```

| Module | Job | Imports ROS? | Imports the SDK? |
|---|---|---|---|
| `config.py` | Load and validate the YAML, compute local topic names and QoS | no | no |
| `envelope.py` | The wire format (JSON header plus base64 payload) | no | no |
| `policy.py` | Token buckets, the latest-value slot, bounded FIFO, inbound ordering, echo filter | no | no |
| `mesh.py` | One SDK `ProtocolManager` on its own asyncio thread; link watching; send | no | yes |
| `core.py` | Every allow, drop and publish decision | no | through `mesh.py` |
| `bridge_node.py` | The rclpy node: raw subscriptions, publishers, status topic | yes | through `core.py` |
| `identity.py` | Create or read the identity and print the address | no | yes |
| `preflight.py` | The checks the launch files run before starting the node | optional | no |

Keeping the rules out of the ROS node means they are tested without ROS
(`test/unit`) and over a real SDK link without ROS (`test/sdk`), and then the
whole thing is tested again inside ROS 2 Humble and Jazzy (`test/integration`).

## Why Python on rclpy

- The SDK's Python package (`offline-protocol-sdk`) ships the transports a
  robot computer needs (TCP peer streams with optional DNS-SD discovery,
  Bluetooth LE through BlueZ, the internet relay) and the sealed file stores
  for hosts without a keyring. The C API exposes the engine but leaves the
  transports to the host, so a C++ node would have to reimplement them.
- rclpy can subscribe with `raw=True` and publish serialized bytes, so the
  bridge never deserializes on the hot path and works for any message type,
  including your own packages, without generated code.
- Message rates over a mesh are low (a few to a few tens of messages per
  second per topic), well within what Python handles.

## Message flow, outbound

1. A raw subscription on each `out` or `both` topic hands the serialized CDR
   bytes to `BridgeCore.on_local` on the ROS executor thread.
2. The echo filter checks whether these exact bytes were just published by
   this bridge on this topic (see loop prevention). If so they are dropped.
3. `OutboundTopic.offer` applies the size limit (`max_message_bytes`) and
   stores the message:
   - `delivery: latest`: a single slot. A newer message replaces an unsent
     one (`out_replaced_latest`).
   - `delivery: reliable`: a FIFO of at most `queue_depth` messages, oldest
     dropped when full (`out_dropped_queue_full`). With `queue_depth: 0`
     there is no queue and anything over the rate is dropped
     (`out_dropped_rate`).
4. The mesh thread is woken. `_flush` takes what each topic's token bucket
   (`max_rate_hz`, burst of one) allows and schedules itself for the next
   time a token is free, so there is no busy loop.
5. Each message is wrapped in an envelope (below) and sent once to every
   peer the topic applies to:
   - `latest`: `send_message_rich(..., SendMessageOptions(ephemeral=True))`
     only if the link to that peer is up. The SDK sends it once over a live
     direct link and stores nothing. With no link it is counted in
     `no_link_drops` and dropped.
   - `reliable`: `send_message_rich(..., SendMessageOptions(expires_at_ms=now+ttl_ms))`.
     The SDK queues it until the peer is reachable (store and forward,
     bounded by `max_pending_per_peer` with drop-oldest), and stops trying
     when `ttl_ms` passes.

## Message flow, inbound

The SDK delivers a `message_received` event on the mesh thread. The bridge
then checks, in this order, and counts every drop under `in_<reason>` in the
status topic's `inbound` section (and, from `unlisted_topic` on, under the
topic too):

| Check | Drop reason |
|---|---|
| Sender address is one of the configured `peers` (checked first in `mesh.py`, so nothing else sees the message) | `unknown_peer`, also `mesh.unknown_sender` |
| The SDK reports the message was encrypted (also checked in `mesh.py`) | `unencrypted`, also `mesh.unencrypted_dropped` |
| Text is an adapter envelope and parses | `not_an_envelope`, `malformed` |
| The topic is on this bridge's list with direction `in` or `both` | `unlisted_topic` |
| The envelope's origin is not this bridge's own name | `own_origin` |
| The sending peer is allowed for this topic (`peers:`) | `peer_not_allowed` |
| The ROS type in the envelope equals the configured type | `type_mismatch` |
| Payload is within this bridge's `max_message_bytes` | `oversize` |
| Not a repeat, and for `latest` not older than what was published | `duplicate`, `stale` |
| Within this bridge's `max_rate_hz` for that peer and topic (20 % slack, burst 3) | `rate` |
| The bytes deserialize as the configured type (`validate: true`) | `invalid_payload` |

A message that passes is published on the local name (see Naming) as raw
bytes, so it is bit-for-bit what the sender's publisher produced.

Both bridges enforce their own limits. A sender that is misconfigured or
compromised cannot push more, larger or different messages into your graph
than your own configuration allows.

## The envelope

The SDK's message API carries text (up to 262144 bytes), so each ROS message
travels as one compact JSON object:

```json
{"opros2":1,"o":"robot1","b":"3f2a9c...","s":42,"t":"/cmd_vel","y":"geometry_msgs/msg/Twist","ts":1766760000000000000,"d":"AAEAAA..."}
```

| Field | Meaning |
|---|---|
| `opros2` | Envelope version (1) |
| `o` | Sending bridge's `bridge.name` |
| `b` | This run of the sending bridge: `<run counter>.<random hex>`. The counter is kept in `state_dir/bridge_boot_counter` and grows by one at every start. A bridge that cannot write the file, and every 0.1.0 bridge, sends random hex only |
| `s` | Per-topic sequence number, restarting with `b` |
| `t` | Topic name on the wire (the `topic` key, before any remap) |
| `y` | ROS type, `package/msg/Name` |
| `ts` | Sender wall clock in nanoseconds; for diagnostics, never used for decisions |
| `d` | Serialized message (CDR), base64 |

Base64 adds a third, so the largest serialized message is 190000 bytes
(`HARD_MAX_MESSAGE_BYTES`). Keep real topics far below that on a mesh.

## Naming

On the wire a topic is always its `topic` value. On the receiving side the
local name is, in order of precedence:

1. `remap` on the topic entry, if set;
2. the peer's `namespace` followed by the topic (`/robot2` + `/pose` =
   `/robot2/pose`);
3. the topic name unchanged.

The configuration loader refuses a setup where two entries would publish
different types on one local name.

## Deduplication and ordering

- The SDK already deduplicates at the message layer.
- On top of that each (peer, topic) keeps a small table per sender run
  (boot id): the highest sequence seen and a window of the last 256
  sequence numbers, for the last 8 runs. A repeat within a run is dropped.
  For `latest` topics anything older than the newest published value of
  that run is dropped too, so a late arrival never moves a robot backwards.
- A sender's sequence numbers start again when it restarts. Its SDK can
  still hold messages from the previous run (reliable sends are persisted
  in `state_dir`) and deliver them after messages from the new run. Because
  the boot id carries a run counter, the receiver knows which run is newer:
  for `latest` topics a message from an older run than the current one is
  `stale`; for `reliable` topics it is checked against that run's own table,
  so it is published once and a repeat of it is a `duplicate`.
- With boot ids that carry no counter (0.1.0 senders), the run that spoke
  last is treated as the current one. Per-run tables still catch repeats,
  but a `latest` value from an older run can be published after a newer
  one in that case.

## Loop prevention

A loop can only form when a bridge both publishes and subscribes on the same
local topic (`direction: both` without a namespace or remap, or an `in` entry
remapped onto an `out` topic). Three rules prevent it:

1. Each inbound publication's bytes are recorded in the echo filter for that
   local topic (a 16-byte BLAKE2b digest, five-second lifetime, 4096 entries
   at most). When the bridge's own subscription hears those bytes, they are
   dropped once per publication (`echo_suppressed`).
2. A bridge never forwards an inbound message to other peers. Multi-hop
   delivery is the SDK's job (its mesh relays sealed messages), not the
   adapter's, so the adapter cannot create a forwarding cycle.
3. An envelope that carries this bridge's own name as origin is dropped.

The echo filter matches bytes, not identities, so it has one known false
positive: on a `both` topic whose inbound copies land on the same local name,
a genuinely local message with exactly the same bytes as one just received
is suppressed once if it is heard before the bridge's own publication is, or
if the bridge's subscription never hears its own publication (a QoS
mismatch, or a depth-1 best-effort subscription under load). The entry
expires after five seconds, so the effect is bounded to one message per
received message.

The simplest setup is still to give each peer a `namespace`, so inbound
copies never share a name with outbound topics.

## Link state

`MeshLink` checks every `link_check_period_s` (0.5 s by default) whether each
configured peer has a live stream (`PeerStreamManager.connected_peers()`, or a
Bluetooth LE link) and a confirmed MLS session
(`get_establishment_state(...) == SESSION_CONFIRMED`). A peer is "up" when
both hold. The status topic reports `connected`, `session` and `link_up` for
each peer.

When a peer goes down:

- `latest` sends to it are dropped at once and counted (`no_link_drops`);
  the outbound slot holds at most one message, so memory does not grow.
- `reliable` sends go into the SDK's store, bounded by
  `max_pending_per_peer` and `max_pending_global` (drop-oldest), and each
  expires after the topic's `ttl_ms`. When the peer comes back they are
  delivered.
- Inbound topics with `on_link_loss: publish_zero` publish one
  default-constructed message (for `geometry_msgs/msg/Twist`, all zeros) on
  every local name that peer feeds.

When the peer comes back, the SDK re-forms the session if needed and the
bridge wakes its outbound queues.

How fast "down" is noticed depends on how the link fails:

| Failure | Noticed after |
|---|---|
| The peer's bridge stops, or its host closes the stream | About `link_check_period_s` (0.5 s) |
| The radio stops passing traffic, or the peer loses power, with no stream close | When TCP gives up on the stream. The SDK sets keepalive on every peer stream (15 s idle, then 3 probes 5 s apart) and, on Linux, a 30 s limit on unacknowledged data, so about 30 s on Linux. On macOS only keepalive and the SDK's 30 s write deadline apply, so it can take longer |
| The peer's process hangs but its kernel keeps the stream open | Under light traffic, not at all: the kernel answers keepalive, and the SDK's 30 s write deadline only starts once about a megabyte is buffered toward the peer |

So link state alone can leave a stale `latest` command applied for about
30 s, or for as long as the hang lasts. That is what the staleness watchdog is for.

## Staleness watchdog

An inbound topic with `stale_after_ms` remembers, per peer, when it last
published a message from that peer. A timer on the mesh thread (every fifth
of the shortest `stale_after_ms`, between 20 and 250 ms) publishes one
default-constructed message on the peer's local name once the silence is
longer than `stale_after_ms`, and counts it as `stale_zero_published`. The
next message arms it again, so one silence gives one zero, and nothing is
published before the first message has arrived. It does not look at link
state, so it covers all three failures above. A link-loss zero also counts
as that silence's zero. CI tests it with a real SDK link and, in ROS, with
the operator's bridge process paused (SIGSTOP), where the stream stays open
and the link still reads as up.

For velocity commands use both: `stale_after_ms` (a few times the normal gap
between commands) to stop quickly, and `on_link_loss: publish_zero` as a
second signal. Keep the base controller's own command timeout too.

## Threads

- The ROS executor thread runs subscription callbacks and the status timer.
  A callback only appends to a bounded structure and wakes the mesh thread.
  A one-second timer checks that the mesh thread is still running.
- The mesh thread runs the SDK's asyncio loop: its 100 ms processing loop,
  the transports, the link watcher, the flush scheduler and the staleness
  timer. Inbound
  publication happens here; rclpy publishers can be used from any thread.
- Shared state between the two (outbound slots and queues, the echo filter)
  is guarded by locks.

## Failure handling

| Failure | Behaviour |
|---|---|
| Configuration error | The node exits with code 2 and a message naming the key, before opening any socket. The launch files run the same check first and end the launch instead of starting (and respawning) the node |
| Store key missing | The node exits with code 1 and says how to create one |
| Wrong store key for an existing state directory | The SDK refuses to open the store; the node exits with code 1 instead of starting with a new identity |
| Message type not installed | The node exits with code 2 naming the topic and type; the launch files catch it before starting the node |
| State directory missing or not writable (`identity`) | Exits with code 2, says which directory and prints the `install -d` command to create it |
| Peer unreachable | See Link state; nothing grows without bound |
| Malformed or hostile inbound message | Dropped and counted; never published |
| SDK send error | Counted in `mesh.send_errors`; the message is dropped |
| The SDK engine's event loop ends after start-up | The node's one-second check sees it, logs the error and exits with code 1, so launch respawn or systemd `Restart=on-failure` starts a fresh process. A wake requested while the loop is not running is not left pending |
| Bridge process crash | The launch files respawn the node after a successful start (2 s delay, `respawn:=false` to turn off); the identity and any reliable messages already in the SDK's store survive the restart |

## Security model in one paragraph

Each bridge has its own Offline Protocol identity (an `off1...` address
derived from a key the SDK generates), stored under `bridge.state_dir` and
sealed with ChaCha20-Poly1305 under the 32-byte store key. A stream the
bridge dials is pinned to the address in the peer entry, so a different
device at that endpoint is refused. The listening port accepts a stream from
any device that proves an Offline Protocol identity, but the bridge hands
only messages from configured addresses to ROS and drops the rest
(`unknown_peer`). Both the pin and the drop are tested over real SDK links
(`test/sdk/test_trust_and_fleet.py`). Like any Offline Protocol node, the
bridge's engine also relays other participants' sealed messages toward their
recipients, within the SDK's default relay limits; it cannot read them. Every message is end-to-end encrypted in an MLS
(RFC 9420) session between the two bridges; the SDK's `require_encryption`
option is on, and the bridge drops anything the SDK reports as not
encrypted. What crosses the mesh is exactly the
topics on the allowlist. On the local network the bridge listens on one TCP
port (`transport.lan.listen_port`, 7878 by default); DNS-SD advertising is
off unless you turn it on.
