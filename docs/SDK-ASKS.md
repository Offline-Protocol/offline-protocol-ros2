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

## 10. A small ceiling on the first frame of a peer stream

**Need:** a device on the LAN that is not a peer must not be able to slow
the bridge.

**Today:** `PeerStreamManager._run_stream` accepts a first frame (the
identity preamble) of up to `MAX_FRAME_BYTES` (1 MiB) from any connection,
reads it, and calls `verify_identity_assertion(list(body))` on the event
loop. Measured on an Apple M-series laptop with 0.36.0: 2.6 ms for a 96-byte
random body, 82 ms for 64 KiB, 1.3 s for 1 MiB. Building the list takes
2 ms of that; the rest is the verifier call, which takes the body as a list
of integers across UniFFI. In CI, a client sending
complete 64 KiB to 1 MiB first frames from addresses that are not peers cut
the bridge's 10 Hz pose stream to about 1 Hz for as long as it ran
(`test/netem/test_netem_load.py::test_large_unauthenticated_preambles_stall_the_bridge`,
an expected failure until this is fixed). The same SDK loop carries every
other message, so all traffic slows. Garbage, malformed short frames, idle
connections and connection churn were handled without effect.

**What the adapter does:** documents a firewall rule that accepts the port only
from peers' addresses, and tests that it keeps the attack out.

**Ask:** refuse a first frame above a small ceiling (a few KiB covers any
identity assertion) before reading its body, pass `bytes` rather than a
list to the verifier, and run verification off the event loop.

## 11. Outbox capacity and throughput of reliable sends

**Need:** know how many `reliable` messages a second one peer can take, and
what happens beyond that.

**Today:** on loopback, two engines carried about 40 to 80 reliable
messages a second (paced sends, measured with this repository's MeshLink).
Sends faster than that for a few seconds back up in the outbox; once it is
full the SDK reports `message_failed` with `Outbox capacity exceeded`. In
one measurement, 800 messages offered at about 90 a second gave 754
delivered, 46 failed, and delivery slowed to about 11 a second while the
outbox was full. The outbox size is not in `ProtocolConfig`, not in the
status the SDK exposes (`get_pending_ack_count()` stayed near 0 throughout),
and not documented.

**Ask:** document the outbox size and expected throughput per transport,
expose the outbox depth as a metric, and make the overflow behaviour (drop
oldest or refuse new) configurable like `overflow_policy` is for the pending
store.

## 12. Ordering of reliable messages after loss or a restart

**Need:** know whether a consumer can rely on send order.

**Today:** with a clean link reliable messages to one peer arrived in send
order in every test. Under 5 to 50 % loss, after a 30 s outage and across
restarts, CI counted tens to hundreds of messages arriving after a newer
one (every message still arrived exactly once). Ask 5 asks for the ordering
guarantee to be documented; these measurements show it is not total order
under retries.

**Ask:** as in 5, plus, if ordering is not offered, say so in the
`send_message` documentation.

## 13. Store write failures reported as what they are

**Need:** a bridge whose state directory fills up must be able to tell
its operator why nothing is being sent.

**Today:** with the store on a full file system, `send_message_rich`
raises `EncryptFailed: Failed to encrypt message: encryption operation
failed: Encryption failed: InternalLibraryError: Error description:
Malformed plaintext` for some or all sends (Humble and Jazzy CI, SDK
0.36.0), and nothing says the disk is the cause. At start, the same
condition gives a clear `store directory ... is unusable: No space left on
device (os error 28)`.

**What the adapter does:** checks the state directory's free space when a
send fails and says so in its warning, and keeps refused `reliable`
messages to try again.

**Ask:** pass the storage error through (or wrap it in a storage error
type) instead of an encryption error, and document which send errors are
worth retrying.

## 14. Large messages hold the event loop

**Need:** an operator's commands must keep flowing while camera frames
arrive on the same link.

**Today:** the SDK handles each received message on its event loop, which
also does every send. Measured on loopback with 0.36.0 on an Apple M-series
laptop, the longest the receiving loop went without running anything else
was about 150 ms for a 30 KB message, 175 ms for 100 KB and 280 ms for
180 KB (sender side: 60 to 90 ms). On CI runners it is slower: of 100
commands sent at 10 Hz while 100 KB images arrived at 2 Hz, 37 to 80 got
through (all 100 without the images), and the longest gap between them
was 0.2 to 0.5 s.

**What the adapter does:** documents it, and measures it in
`test/netem/test_netem_load.py::test_commands_while_large_messages_arrive`.

**Ask:** do the per-byte work of a received message (decryption, the copy
into Python) off the event loop, or in a way that lets other sends run
between large messages, and pass `bytes` instead of lists across the
bindings.
