# Requests for the Offline Protocol SDK team

Things the bridge had to work around, or could not do, with the public API
of `offline-protocol-sdk` 0.36.0 (Python). None of these are implemented in
the SDK by this repository; each one says what the adapter does instead.

## 1. Binary message payloads

**Need:** send bytes (a serialized ROS message) as a message.

**Today:** `send_message` / `send_message_rich` take `content: str`, so the
adapter base64-encodes the CDR payload inside a JSON envelope. That costs a
third more bytes on every hop, which matters on Bluetooth LE, and lowers the
largest message from the 262144-byte content cap to about 190000 bytes of
payload. `send_file` and `send_media` take bytes but are built for files
(chunking, progress, names), not for many small messages.

**Ask:** a `send_bytes(recipient, data: bytes, options)` (and a group
equivalent) with a `message_received` event that carries bytes, or a
`content_type` that marks the content as binary and lets it travel without
text encoding.

## 2. Topic or channel addressing with fan-out

**Need:** publish once to "every peer that wants topic X".

**Today:** the adapter sends one 1:1 message per configured peer. Traffic
grows with the number of peers, and the adapter keeps its own allowlist of
who gets what. MLS groups (`create_group`, `send_group_message`) fan out, but
group membership has to be managed by hand and does not map to per-topic
subscriptions. Service subscriptions (`Services.subscribe`, mode `latest`)
are close to pub/sub, but a provider must accept each subscriber, bodies are
capped at 64 KiB and the model is provider and consumer rather than peers
publishing to each other.

**Ask:** a lightweight publish/subscribe primitive on top of sessions: a
named channel, a per-channel allowlist of addresses, one send that the
engine fans out (and relays) to every subscribed peer, with `latest` and
`reliable` modes per channel.

## 3. Link state as an event, per peer

**Need:** know quickly and reliably when a peer becomes reachable or
unreachable, on any transport.

**Today:** the adapter polls `PeerStreamManager.connected_peers()`,
`get_known_ble_peers()` and `get_establishment_state()` every 0.5 s and
combines them. `neighbor_discovered` / `neighbor_lost` events exist but fire
often (dozens per minute on a quiet loopback link) and are per transport.

**Ask:** one `peer_reachability_changed {peer, reachable, transports}` event,
debounced, covering every transport and the session state, plus a
`peer_reachability(address)` query.

## 4. A bounded latest-value slot in the engine

**Need:** for state topics, "deliver the newest value when possible, never a
backlog".

**Today:** `SendMessageOptions(ephemeral=True)` sends once over a live
direct link and stores nothing, which is right for the link-up case. With no
link it fails, so the adapter keeps its own one-message slot and drops while
the link is down. Over a multi-hop mesh an ephemeral send does not use relays
at all, so `latest` topics only reach direct neighbours.

**Ask:** a `replace_key` option on sends: the engine keeps at most one
pending message per (recipient, key), replacing older ones, and relays it
like a normal message. This gives "latest value" semantics across hops and
through store and forward.

## 5. Delivery ordering guarantee for reliable messages

**Need:** know whether reliable messages to one peer arrive in send order.

**Today:** they did in every test while the link was up. Across a
receiver restart, messages queued while it was down are delivered, and the
adapter's tests compare them as a set because no ordering is documented.

**Ask:** document the ordering guarantee (or its absence) for 1:1 messages,
and offer an `ordered=True` option if it is not already the default.

## 6. Throughput and latency figures per transport

**Need:** tell users how much they can bridge over Bluetooth LE and over
each extra hop.

**Today:** the SDK documentation does not publish measured throughput or
latency for Bluetooth LE or multi-hop paths, so this repository states only
"kilobytes per second" for Bluetooth LE and the loopback numbers its own CI
measures.

**Ask:** published, reproducible numbers (and the scripts) for Bluetooth LE
between two Linux hosts, LAN peer streams, and one and two relay hops.

## 7. Identity provisioning without starting the engine

**Need:** print a device's address during provisioning.

**Today:** the adapter's `identity` command constructs a full
`ProtocolManager`, starts it with a transport enabled but not started, reads
`local_address` and closes it. It works, but it takes the state directory's
lock and needs a transport flag set even though nothing is sent.

**Ask:** a small call such as
`offline_protocol_sdk.provision_identity(mls_root, store_key) -> address`
that creates or opens the sealed identity and returns its address without an
engine.

## 8. Peer liveness faster than TCP keepalive

**Need:** know within a second or two that a peer has gone silent, so a
robot can stop acting on its last command.

**Today:** a peer stream that stops passing traffic without closing is
reported lost only when TCP gives up: `KEEPALIVE_IDLE` 15 s plus
`KEEPALIVE_COUNT` 3 probes `KEEPALIVE_INTERVAL` 5 s apart, and on Linux a
`TCP_USER_TIMEOUT` of 30 s, so about 30 s; longer on macOS. A peer whose
process hangs while its kernel keeps the stream open is not reported at all
under light traffic. These are constants in `peer_stream_manager.py`, not
options. The adapter adds its own per-topic watchdog (`stale_after_ms`) that
publishes a zero when messages stop, which works but only for topics that
carry a steady stream.

**Ask:** an optional application-level heartbeat per peer stream (or per
session), with a configurable interval and miss count, that marks the peer
unreachable and emits the reachability event from ask 3 when it is missed;
and expose the keepalive timings as configuration.

## 9. A documented run identifier for redelivery after restart

**Need:** tell messages a sender wrote before a restart from ones written
after it, when the SDK delivers both.

**Today:** reliable messages persist in the sender's pending store across a
restart and can arrive after messages from the new run. The adapter keeps a
run counter in its state directory and puts it in its own envelope so the
receiver can order runs.

**Ask:** include a monotonic per-identity session or run number in the
`message_received` event (or document the ordering of persisted messages
relative to new ones), so applications do not each need their own counter.
