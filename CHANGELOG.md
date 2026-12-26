# Changelog

All notable changes to this project are listed here. Versions follow
semantic versioning.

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
