# Release checklist (internal)

This repository is private. Versions 0.1.0 to 0.1.2 are released only as a tag and a
GitHub Release inside it. Nothing is published to a public registry until
every item under "Before public distribution" is done.

## Every release (private)

- [ ] `CHANGELOG.md` has a section for the version, with the date
- [ ] `package.xml`, `setup.py` and `offline_protocol_ros2/__init__.py` carry the same version
- [ ] `SDK_VERSION` in `.github/workflows/ci.yml`, the Dockerfile default and the README agree with the SDK release tested
- [ ] CI is green on `main` at the commit to be tagged (all `CI` jobs: unit on Python 3.10 and 3.12, ROS 2 Humble and Jazzy on x86_64 and aarch64, the impairment jobs on Humble and Jazzy, and the Humble to Jazzy job)
- [ ] The `Soak` workflow has passed on that commit (`gh workflow run soak.yml --ref main`), or on a commit with no changes to `offline_protocol_ros2/` since
- [ ] Measured numbers in the README still match the latest CI logs (`NETEM` and `CROSSDISTRO` lines)
- [ ] Tag `vX.Y.Z` on that commit and push the tag; the `release` job in `CI` builds the artifacts and creates the GitHub Release with the CHANGELOG section as notes
- [ ] Check the release lists four install tarballs, the source tarball and a `.sha256` for each
- [ ] Check that the README release badge, download links, package examples and SDK badge match this release.
- [ ] README "What is tested" still matches what CI runs

## Before public distribution

### Legal

- [ ] Export control review. The bridge contains no cryptography of its own, but it depends on and distributes alongside the Offline Protocol SDK, which implements end-to-end encryption (MLS, ChaCha20-Poly1305 and others) and falls under ECCN 5D002 (see the SDK's `EXPORT.md`). Confirm with counsel whether publishing this repository and its artifacts needs its own notification under 15 CFR 742.15(b) (to BIS at crypt@bis.doc.gov and the NSA ENC coordinator at enc@nsa.gov) before the source becomes public, and whether the defence and robotics positioning changes the classification
- [ ] Add an `EXPORT.md` to this repository once counsel has settled its text
- [ ] License review: the package is AGPL-3.0-only, matching the SDK; confirm the commercial license covers this adapter, and that the README's license section is accurate
- [ ] Third-party notices: the package itself bundles nothing; check the Docker image's notices (ROS base image, pip dependencies of the SDK)
- [ ] Contribution terms in CONTRIBUTING.md reviewed by counsel (a CLA or DCO may be needed for the dual license)
- [ ] Trademark check for "ROS" usage in the name and docs (Open Robotics guidelines)

### Product

- [ ] The listen-port issue in README, Security model (large first frames slow the bridge) is fixed in the SDK (docs/SDK-ASKS.md, ask 10) and the expected failure in `test/netem/test_netem_load.py` removed, or the public README keeps the firewall guidance prominent
- [ ] Bluetooth LE and at least one real IP radio tested on hardware, or still listed under "Not yet tested"

### Approval

- [ ] Founder approval to make the repository public and to publish
- [ ] Public copy reviewed (README and docs): no customer or prospect names, no internal status, plain claims backed by "What is tested"

### Publishing steps (only after the above)

- [ ] Make the GitHub repository public (or mirror it to a public repository) and re-run CI there
- [ ] ROS index: add the repository to `ros/rosdistro` for Humble and Jazzy (`distribution.yaml`, source and doc entries) and release with `bloom-release` into a `-release` repository. The SDK needs a rosdep key first: propose `python3-offline-protocol-sdk-pip` (pip key) in `rosdep/python.yaml`, then add it to `package.xml` as an `exec_depend`
- [ ] Container image: publish `ghcr.io/offline-protocol/offline-protocol-ros2:<version>-<distro>` for linux/amd64 and linux/arm64 with provenance and an SBOM, matching how the SDK publishes `offline-protocol-service`
- [ ] Optional: Debian packages built with `bloom-generate rosdebian` attached to the release, for apt installs without a ROS buildfarm
- [ ] Docs: link from the Offline Protocol documentation site and the CLI registry only after the steps above, in their own repositories' review process
