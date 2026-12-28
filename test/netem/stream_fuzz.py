# SPDX-License-Identifier: AGPL-3.0-only
"""Hostile client for a bridge's TCP listen port, run from an attacker
namespace. Prints one JSON line of counters when done.

    python3 stream_fuzz.py HOST PORT MODE SECONDS [SOURCE_IP ...]

Modes:

- ``garbage``: connect, write random bytes, close; again and again.
- ``frames``: length-prefixed frames (the SDK's u32 big-endian prefix) with
  random bodies and lengths at the edges: 0, 1, 95, 96, the 1 MiB ceiling
  and one above it, 0xFFFFFFFF, a prefix with no body. At most 4 KiB of
  body is sent, so a long length is a frame that never completes.
- ``bigpreamble``: complete first frames of 64 KiB to 1 MiB of random bytes,
  which the SDK reads and tries to verify as an identity preamble.
- ``slow``: hold as many idle connections as the target accepts, from every
  source address given, saying nothing.
- ``churn``: open and close connections as fast as possible.
"""

from __future__ import annotations

import json
import os
import random
import socket
import sys
import time

MAX_FRAME = 1024 * 1024


def connect(host, port, source=None, timeout=2.0):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(timeout)
    if source:
        s.bind((source, 0))
    s.connect((host, port))
    return s


def main() -> int:
    host, port, mode, seconds = sys.argv[1], int(sys.argv[2]), sys.argv[3], float(sys.argv[4])
    sources = sys.argv[5:] or [None]
    rng = random.Random(int(os.environ.get("OPROS2_FUZZ_SEED", "7")))
    end = time.monotonic() + seconds
    counts = {"connects": 0, "refused": 0, "errors": 0, "bytes": 0, "held_max": 0, "closed_by_peer": 0}
    held = []
    while time.monotonic() < end:
        try:
            if mode == "garbage":
                s = connect(host, port, rng.choice(sources))
                counts["connects"] += 1
                data = os.urandom(rng.choice([1, 3, 4, 5, 100, 4096, 70000]))
                s.sendall(data)
                counts["bytes"] += len(data)
                s.close()
            elif mode == "frames":
                s = connect(host, port, rng.choice(sources))
                counts["connects"] += 1
                length = rng.choice([0, 1, 95, 96, 97, 500, 65536, MAX_FRAME, MAX_FRAME + 1, 0xFFFFFFFF])
                body_len = min(length, rng.choice([0, length, 64, 4096]), 4096)
                data = length.to_bytes(4, "big") + os.urandom(body_len)
                if rng.random() < 0.3:
                    # A second frame after the first.
                    data += (32).to_bytes(4, "big") + os.urandom(32)
                try:
                    s.sendall(data)
                    counts["bytes"] += len(data)
                    s.recv(65536)
                except (socket.timeout, OSError):
                    pass
                s.close()
            elif mode == "bigpreamble":
                s = connect(host, port, rng.choice(sources))
                counts["connects"] += 1
                length = rng.choice([65536, 262144, MAX_FRAME])
                data = length.to_bytes(4, "big") + os.urandom(length)
                try:
                    s.sendall(data)
                    counts["bytes"] += len(data)
                    s.recv(65536)
                except (socket.timeout, OSError):
                    pass
                s.close()
            elif mode == "slow":
                for src in sources:
                    try:
                        s = connect(host, port, src)
                        s.setblocking(False)
                        held.append(s)
                        counts["connects"] += 1
                    except OSError:
                        counts["refused"] += 1
                # Say nothing: read and discard what the bridge sends (its
                # preamble), and notice when it closes the connection.
                alive = []
                for s in held:
                    try:
                        if s.recv(65536) == b"":
                            counts["closed_by_peer"] += 1
                            s.close()
                            continue
                        alive.append(s)
                    except (BlockingIOError, InterruptedError):
                        alive.append(s)
                    except OSError:
                        counts["closed_by_peer"] += 1
                        s.close()
                held = alive
                counts["held_max"] = max(counts["held_max"], len(held))
                time.sleep(0.5)
            elif mode == "churn":
                s = connect(host, port, rng.choice(sources))
                counts["connects"] += 1
                s.close()
            else:
                raise SystemExit(f"unknown mode {mode}")
        except ConnectionRefusedError:
            counts["refused"] += 1
            time.sleep(0.05)
        except OSError:
            counts["errors"] += 1
            time.sleep(0.01)
    for s in held:
        s.close()
    print(json.dumps(counts), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
