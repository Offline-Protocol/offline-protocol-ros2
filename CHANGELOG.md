# Changelog

All notable changes to this project are listed here. Versions follow
semantic versioning.

## [Unreleased]

### Fixed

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

### Added

- `test/unit/test_fuzz.py`: seeded generated and mutated input (tens of
  thousands of cases per run) for the envelope decoder, the core's inbound
  path from known and unknown senders, the configuration loader (structures
  and raw YAML text), the parameter file reader, and bounds on the rate,
  queue, ordering and echo rules under random traffic and a jumping clock.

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
