# Changelog

All notable changes to this project are listed here. Versions follow
semantic versioning.

## [Unreleased]

### Changed

- Identify first-party source files with the AGPL-3.0-only SPDX header.
- Clarify the scope of support and trade restrictions in the README and issue templates.

### Fixed

- Include the license text in the installed ROS 2 package and verify it in each new release archive.

- Cancel pending engine startup on timeout. Close the SDK manager on
  startup errors so the bridge and identity command can reuse the stores.
- Hold reliable messages for subscriber discovery even when the mesh
  delivers them before startup finishes.
- Keep the staleness watchdog armed if publishing a zero fails. The next
  check retries it and `zero_publish_errors` counts failures.
- Retry refused sends with only the remaining lifetime. Reuse the pending
  timer when a burst of messages arrives before the next send is due.
- Bound the echo filter by total publications and expire each copy
  independently. Remove the echo entry when a publication fails so it
  cannot suppress a later local message.
- Take snapshots of retry queues and clock samples for status reporting
  while the mesh thread is updating them.

## [0.1.2] - 2026-12-27

Fixes from a test-and-debug pass with network impairment, restarts, clock
skew, hostile clients, fuzzing and a soak. Private release.

### Fixed

- A reliable message could be published twice after the receiving bridge
  was killed and started again: it had been published, but the SDK had not
  yet recorded it as handled and handed it over again, and the repeat
  filter had started empty (`K2:5` twice in one CI run of the kill-restart
  test). Published reliable messages are now recorded in
  `state_dir/delivered` and read back at start (not for transient-local
  topics, whose replay after a restart is wanted). Found with a unit test
  first, which also found that a record line cut short by the kill would
  have swallowed the next one.
- Reliable messages were lost when the receiving bridge restarted: the
  SDK's backlog arrived within a second, before DDS had matched the new
  publishers with the local subscribers (39 of 50 events lost in one CI
  run). Inbound `reliable` messages now wait, for at most the new
  `bridge.startup_hold_s` (5 s), until the publisher has a subscriber.
- Reliable messages were lost after an outage, a restart or heavy loss: the
  returning backlog arrives in a burst and the receiver's rate limit dropped
  it. Over-rate `reliable` messages now wait (bounded: the larger of
  `max_pending_per_peer` and five seconds at the topic's rate, and 16 MiB)
  and are published at the receiving rate, in order. Over-rate `latest`
  messages are still dropped.
- Transient-local topics did not reach a late subscriber after the
  receiving bridge restarted, or when the value was published before the
  link first came up. The last `depth` envelopes are now sent again to a
  peer whose link comes up, with their run and sequence numbers unchanged,
  so a receiver that has them drops them as repeats.
- The status topic and the engine check ran on the system clock and stopped
  for an hour when the wall clock went back an hour. They now run on the
  steady clock.
- Reliable messages with `ttl_ms` were dropped by a receiver whose clock is
  ahead of the sender's by more than `ttl_ms` (the SDK judges expiry by the
  receiver's clock). Bridges now exchange a small clock beacon, estimate
  each peer's clock offset, and move the expiry by how far the peer is
  ahead. After this machine's own clock is stepped, the estimate follows at
  once instead of at the peer's next message (one ack in 20 was lost to
  that in CI).
- A peer sending the wrong message type logged one warning per message (50
  lines a second at 50 Hz). Now one line per peer and topic a minute, with
  the count since the last line.
- A configuration file with a key that is not a name (for example `1:`,
  `2.5:` or `null:` next to ordinary keys, which YAML allows) crashed the
  loader with a `TypeError` traceback instead of a `configuration error`
  naming the key.
- `latest` topics from a sender whose run counter went back (its state
  directory restored from a backup, or the counter file removed) were
  refused as `stale` by every receiver until the receiver restarted. An
  older run is now accepted once the run last heard has been quiet for 5 s.
- `queue_depth: 0` on a `reliable` topic could hold an unbounded number of
  messages if the mesh thread stalled; it now holds at most 16 and counts
  the rest as `out_dropped_queue_full`.
- A rate limiter whose clock went backwards stayed empty until the clock
  caught up with its old reading.
- Reliable messages the SDK refused to send were dropped. With the state
  directory on a full disk the SDK refuses some or all sends, and 33 to 100
  of 100 reliable events were lost for good in CI even after the disk had
  space again. They are now kept per topic, in order, bounded by
  `queue_depth` (at least 64) and `ttl_ms`, and tried again every second.
- Failed sends were logged at debug level only, so a bridge whose store
  could not be written said nothing while nothing reached its peer. The
  first failure is now a warning with the SDK's message, then one a minute
  with a count; when the state directory's file system is full the
  warning says so (the SDK reports it as `EncryptFailed: ... Malformed
  plaintext`). The last error is in the status as
  `mesh.last_send_error`.
- A missing or unreadable configuration file made the node exit with code
  1 and a bare `FileNotFoundError` when started with `ros2 run` (as the
  systemd unit does); it is now a configuration error (code 2, `cannot
  read <path>`), like every other.

### Added

- `bridge.startup_hold_s` (see above).
- Status: `send_failed_kept`, `send_failed_waiting`, `resent` and
  `send_failed_dropped` per `reliable` topic, and `mesh.last_send_error`.
- Status: `in_held_for_rate`, `in_held_for_subscribers` and `in_held_now`
  per topic; `replayed_on_link_up`, `ttl_moved_for_peer_clock`,
  `expired_undelivered` and `failed_undelivered` per topic;
  `clock_offset_ms` per peer; `sdk_pending_acks` and `sdk_retry_queue` in
  `mesh`; `clock_beacons_sent` and `clock_beacons_received` in `inbound`.
- Topic names under `/_opros2` are reserved for the bridge (the clock
  beacon) and refused in configurations.
- `test/netem`: two and three machines, each a Linux network namespace with
  its own ROS graph, bridged only over a veth link with `tc netem`: 5, 20
  and 50 % loss; 300 ms delay with 100 ms jitter, 25 % reordering and 10 %
  duplication; 30 s outages (silent and interface down); SIGKILL and
  restart of each side mid-traffic; transient-local data across restarts;
  a 60 s clock skew and a clock that jumps back an hour; three graphs;
  images and point clouds up to and past the size limit over a 2 Mbit/s
  link; 50 topics, 20000-message floods, and 20 local publishers and 20
  local subscribers on one topic; QoS profiles; a hostile
  client on the listen port, with and without the firewall rule from the
  README; a 3-minute soak on every pull request. RSS and queue sizes are
  sampled throughout and bounded. `test/netem/test_netem_faults.py`: bad
  configurations, unset and wrong store keys, a busy listen port, a
  read-only and a full state directory, each ending the node within a
  second with the documented exit code and a message naming the problem,
  and a state disk that fills up while the bridge runs.
- `test/crossdistro`: a Humble robot and a Jazzy operator station, each in
  its own container, bridged over the peer stream.
- `test/unit/test_fuzz.py` and `test/sdk/test_fuzz_over_sdk.py`: seeded
  generated and mutated input (tens of thousands of cases per run) for the
  envelope decoder, the core's inbound path, the configuration loader and
  the parameter file reader, and mutated content from a listed peer through
  a real SDK link.
- `.github/workflows/soak.yml`: the long soak (25 minutes by default) and
  the fuzz tests at 20 times the case count, weekly and on demand.

### Known issues

- While a large message is being received, the SDK sends nothing else from
  that bridge (about 175 ms for 100 KB on an Apple M-series laptop, longer
  on CI runners), so commands sent at the same time are delayed or
  replaced. Measured in CI and in docs/SDK-ASKS.md (ask 14).
- Anyone who can reach the listen port can stall the bridge by sending
  large first frames: the SDK verifies an unauthenticated first frame of up
  to 1 MiB on its event loop, about 1.3 s of CPU per 1 MiB frame. Poses
  fell from 10 Hz to about 1 Hz during such an attack in CI. Accept the port
  only from your peers' addresses (README, Security model); CI tests that
  this keeps the attack out. Reported to the SDK team (docs/SDK-ASKS.md).

## [0.1.1] - 2026-12-26

Fixes from an independent review of 0.1.0. Private release.

### Added

- `stale_after_ms` per inbound topic: publishes one zero message (a zero
  Twist for `cmd_vel`) when a peer has sent nothing on the topic for that
  long, even while the link still reads as up. Covers a radio that goes
  silent without closing the stream, which link-loss detection only notices
  after about 30 s on Linux. `config/robot.yaml` and the quickstart use it.
- Launch files check the configuration, message types and store key before
  starting the node, so a broken file ends the launch with
  `configuration error` instead of respawning every 2 s. New `respawn`
  launch argument.
- Status: `mesh.unknown_sender` and `mesh.unencrypted_dropped` are always
  present, and messages the mesh layer refuses are also counted as
  `inbound.in_unknown_peer` and `inbound.in_unencrypted`.
- Tests: three bridges sharing a `both` topic over real SDK links; an
  identity not in `peers` connecting and sending; a dialled endpoint that
  answers with another identity; every delivered message reported
  encrypted; the staleness watchdog over a real link and, in ROS, with the
  operator's bridge paused; an engine that stops after start-up; `identity`
  errors; both launch files starting a bridge and refusing bad input.

### Changed

- Boot ids are now `<run counter>.<random hex>`, with the counter kept in
  `state_dir/bridge_boot_counter`. Receivers keep a deduplication table per
  sender run, so late messages from a previous run are no longer accepted
  twice, and for `latest` topics a value from an older run never replaces a
  newer one. Boot ids from 0.1.0 bridges are still accepted.
- `inbound.in_unknown_peer` now counts unknown senders; in 0.1.0 they were
  only counted as `mesh.unknown_sender` and the documented counter stayed 0.
- `package.xml` declares `nav_msgs`, used by the example configurations.
- README: latency stated as a range that holds across runs; colcon install
  and repository access in the quickstart; state directory provisioning;
  link-loss timing; the relaying the SDK does; source installs tested on
  Humble and Jazzy only.

### Fixed

- A deeply nested JSON message from a configured peer raised
  `RecursionError` in the inbound handler; it is now counted as
  `in_malformed`.
- `identity` printed a Python traceback when the state directory could not
  be created or the store key was wrong; it now explains the fix and exits
  with code 2.
- The bridge node kept running with a dead mesh if the SDK engine's event
  loop ended after start-up; it now exits with code 1 so it is restarted.
  A wake requested while the mesh loop was not running could stay pending
  forever and stop outbound traffic; it is now cleared.

## [0.1.0] - 2026-12-26

First release, private.

### Added

- `bridge` node: bridges an allowlist of ROS 2 topics over the Offline
  Protocol mesh (SDK `offline-protocol-sdk` 0.36.0), configured by one YAML
  file. Per topic: direction (`in`, `out`, `both`), message type, delivery
  (`latest` or `reliable`), rate limit, size limit, queue depth, time to
  live, SDK priority, local QoS, payload validation, target peers, remapping
  and per-peer namespaces.
- Messages travel as serialized CDR with their type name; the receiver
  refuses a type mismatch, oversize or over-rate messages, unlisted topics
  and unknown senders, and counts each drop.
- Loop prevention for topics bridged in both directions, deduplication and
  stale-value suppression per peer and topic.
- Link watching per peer; `on_link_loss: publish_zero` publishes a zero
  message (for example a zero Twist) when a peer goes down.
- Status topic (`/offline_protocol_bridge/status`, JSON) with link state and
  counters.
- `identity` command: create or read a bridge's identity and print its
  address; `--new-store-key` prints a new key.
- `quickstart` command: two demo bridges on one machine.
- Launch files `bridge.launch.py` and `bridge_with_params.launch.py`, example
  configurations, a parameter file, a Dockerfile, a compose example and a
  systemd unit.
- CI on ROS 2 Humble and Jazzy, x86_64 and aarch64: unit tests, tests over a
  real SDK link, a two-graph end-to-end test, the README quickstart, and an
  install-from-tarball check.

### Not included

- ROS services, actions and parameters.
- Tested support for Bluetooth LE, the internet relay, DNS-SD discovery and
  multi-hop paths (the options exist; see "Not yet tested" in the README).
