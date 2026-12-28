# SPDX-License-Identifier: AGPL-3.0-only
"""Which reliable messages this bridge has published, kept across restarts.

The SDK can hand a reliable message over again after the receiving bridge
restarts (it had been published, but the process was killed before the SDK
recorded it as handled). The in-memory repeat filter starts empty after a
restart, so without this record the message would be published twice.

Each published reliable message adds one line to ``state_dir/delivered``::

    <peer address> TAB <topic> TAB <sender boot id> TAB <sequence number>

The line is written right after the message is published, never before: a
kill between the two can repeat that one message, but cannot lose it.
Messages that were accepted but are still waiting (for a local subscriber
or for the receiving rate) are not recorded, so after a kill the SDK's copy
is published. Each line is flushed to the operating system, which survives
the process being killed; a power cut can lose the last lines.

When the file passes ``compact_lines`` lines it is rewritten from what the
record holds in memory: the newest ``window`` sequence numbers of the
newest ``runs`` sender runs per (peer, topic), the amount the repeat
filters keep. Lines that cannot be read (one cut short by a kill) are
skipped. A record that cannot be written never stops delivery: the failure
is counted and logged once, and writing is tried again a minute later.
"""

from __future__ import annotations

import logging
import os
import time
from collections import OrderedDict
from pathlib import Path
from typing import Callable, Dict, List, Optional, TextIO, Tuple

log = logging.getLogger("offline_protocol_ros2.delivered")

RECORD_FILE = "delivered"
#: Lines appended before the record is rewritten.
COMPACT_LINES = 20000
#: After a failed write, how long before writing is tried again.
RETRY_S = 60.0
#: Longest line read back; anything longer is damage.
_MAX_LINE = 512

Entry = Tuple[str, str, str, int]


def _clean(*fields: str) -> bool:
    return all(f and "\t" not in f and "\n" not in f and "\r" not in f for f in fields)


class DeliveredRecord:
    def __init__(
        self,
        state_dir: str,
        compact_lines: int = COMPACT_LINES,
        clock: Callable[[], float] = time.monotonic,
        window: int = 256,
        runs: int = 8,
    ) -> None:
        self.path = Path(state_dir) / RECORD_FILE
        self.compact_lines = max(1, compact_lines)
        self._clock = clock
        self._window = max(1, window)
        self._runs = max(1, runs)
        self._fh: Optional[TextIO] = None
        self._lines = 0
        self._failed_at: Optional[float] = None
        self._warned = False
        #: The file ends in a line cut short (by a kill): the next write
        #: starts a new line first.
        self._torn = False
        self.errors = 0
        #: (peer, topic) -> boot -> seqs, oldest first.
        self._kept: Dict[Tuple[str, str], "OrderedDict[str, OrderedDict[int, None]]"] = {}

    # -- memory --------------------------------------------------------------

    def _keep(self, peer: str, topic: str, boot: str, seq: int) -> None:
        by_run = self._kept.setdefault((peer, topic), OrderedDict())
        seqs = by_run.get(boot)
        if seqs is None:
            seqs = by_run[boot] = OrderedDict()
            while len(by_run) > self._runs:
                by_run.popitem(last=False)
        else:
            by_run.move_to_end(boot)
        seqs[seq] = None
        seqs.move_to_end(seq)
        while len(seqs) > self._window:
            seqs.popitem(last=False)

    def kept(self) -> List[Entry]:
        """What a rewrite keeps, oldest run and oldest seq first."""
        return [
            (peer, topic, boot, seq)
            for (peer, topic), by_run in self._kept.items()
            for boot, seqs in by_run.items()
            for seq in seqs
        ]

    # -- file ----------------------------------------------------------------

    def load(self) -> List[Entry]:
        """Reads the record. A missing file is an empty record."""
        try:
            with open(self.path, "r", encoding="utf-8", errors="replace") as fh:
                for line in fh:
                    self._lines += 1
                    self._torn = not line.endswith("\n")
                    if len(line) > _MAX_LINE or self._torn:
                        continue
                    parts = line[:-1].split("\t")
                    if len(parts) != 4 or not _clean(*parts[:3]):
                        continue
                    try:
                        seq = int(parts[3])
                    except ValueError:
                        continue
                    if seq >= 0:
                        self._keep(parts[0], parts[1], parts[2], seq)
        except FileNotFoundError:
            pass
        except OSError as exc:
            self._fail(f"cannot read {self.path}: {exc}")
        return self.kept()

    def _close_file(self) -> None:
        if self._fh is not None:
            try:
                self._fh.close()
            except OSError:
                pass
            self._fh = None

    def _fail(self, text: str) -> None:
        self.errors += 1
        self._failed_at = self._clock()
        self._close_file()
        if not self._warned:
            self._warned = True
            log.warning("%s; reliable messages may be published twice after a restart", text)

    def _open(self) -> Optional[TextIO]:
        if self._fh is not None:
            return self._fh
        if self._failed_at is not None and 0.0 <= self._clock() - self._failed_at < RETRY_S:
            return None
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self._fh = open(self.path, "a", encoding="utf-8")
        except OSError as exc:
            self._fail(f"cannot open {self.path}: {exc}")
            return None
        if self._failed_at is not None:
            log.info("writing %s again", self.path)
        self._failed_at = None
        self._warned = False
        return self._fh

    def reopen_now(self) -> None:
        """Closes the file so the next write opens it again at once."""
        self._close_file()
        self._failed_at = None

    def record(self, peer: str, topic: str, boot: str, seq: int) -> None:
        """Adds one published message."""
        if not _clean(peer, topic, boot):
            return
        self._keep(peer, topic, boot, seq)
        fh = self._open()
        if fh is None:
            return
        try:
            fh.write(("\n" if self._torn else "") + f"{peer}\t{topic}\t{boot}\t{int(seq)}\n")
            fh.flush()
            self._torn = False
        except (OSError, ValueError) as exc:
            self._fail(f"cannot write {self.path}: {exc}")
            return
        self._lines += 1
        if self._lines > self.compact_lines:
            self._compact()

    def _compact(self) -> None:
        tmp = self.path.with_name(RECORD_FILE + ".tmp")
        try:
            with open(tmp, "w", encoding="utf-8") as out:
                for peer, topic, boot, seq in self.kept():
                    out.write(f"{peer}\t{topic}\t{boot}\t{seq}\n")
                out.flush()
                os.fsync(out.fileno())
            self._close_file()
            os.replace(tmp, self.path)
            self._torn = False
        except OSError as exc:
            try:
                tmp.unlink()
            except OSError:
                pass
            self._fail(f"cannot rewrite {self.path}: {exc}")
            return
        # The next rewrite waits for compact_lines new lines, so the file
        # stays under the kept lines plus compact_lines.
        self._lines = 0

    def close(self) -> None:
        self._close_file()
