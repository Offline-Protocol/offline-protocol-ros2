# SPDX-License-Identifier: AGPL-3.0-only
"""Machines in Linux network namespaces, joined by a bridge, for the
impairment tests.

Each :class:`Machine` is one network namespace with its own loopback and one
veth interface (``10.77.0.<n>/24``) on a Linux bridge in the test's own
namespace. Inside it run one bridge node and one :mod:`probe` process, both
with ROS discovery limited to that namespace's loopback and a domain id of
their own, so the only path between two machines' ROS graphs is the two
bridge nodes' Offline Protocol stream over the veth link. ``tc netem`` on a
machine's veth impairs everything that machine sends.

Needs root (CAP_NET_ADMIN) and ``ip``/``tc`` from iproute2: CI runs it in a
``--privileged`` container. Set ``OPROS2_NETEM=1`` to run.
"""

from __future__ import annotations

import glob
import json
import os
import queue
import secrets
import shutil
import signal
import subprocess
import tempfile
import threading
import time
from typing import Any, Callable, Dict, List, Optional

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PROBE = os.path.join(HERE, "probe.py")
ARTIFACTS = os.environ.get("TEST_ARTIFACTS")
BRIDGE_DEV = "br-opros2"
SUBNET = "10.77.0"
PORT = 7878
STATUS = "/offline_protocol_bridge/status"


def enabled() -> Optional[str]:
    """None when the impairment tests can run here, else why not."""
    if os.environ.get("OPROS2_NETEM") != "1":
        return "set OPROS2_NETEM=1 (needs root and iproute2)"
    if os.geteuid() != 0:
        return "needs root"
    for tool in ("ip", "tc"):
        if shutil.which(tool) is None:
            return f"needs {tool}"
    return None


def sh(*args: str, check: bool = True) -> subprocess.CompletedProcess:
    out = subprocess.run(list(args), capture_output=True, text=True)
    if check and out.returncode != 0:
        raise RuntimeError(f"{' '.join(args)}: {out.stderr.strip() or out.stdout.strip()}")
    return out


def until(pred: Callable[[], Any], timeout: float, what: str,
          dump: Optional[Callable[[], str]] = None, period: float = 0.1):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = pred()
        if value:
            return value
        time.sleep(period)
    extra = ("\n" + dump()) if dump else ""
    raise AssertionError(f"{what}: not within {timeout:g} s{extra}")


def wait_keys(probe, topic: str, want, timeout: float, what: str, net=None, name=None) -> None:
    """Waits until every key in ``want`` has arrived on ``topic``; on
    failure names the missing ones and dumps both bridges' status."""
    want = set(want)

    def dump():
        got = set(probe.keys(topic, name=name))
        missing = sorted(want - got, key=lambda k: (len(k), k))
        text = f"missing {len(missing)} of {len(want)}: {missing[:40]}"
        return text + ("\n" + net.dump() if net is not None else "")

    until(lambda: want <= set(probe.keys(topic, name=name)), timeout, what, dump)


def isolation_env() -> Dict[str, str]:
    env = dict(os.environ)
    env.pop("ROS_DOMAIN_ID", None)
    if env.get("ROS_DISTRO", "") in ("humble", "iron"):
        env["ROS_LOCALHOST_ONLY"] = "1"
    else:
        env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
        env.pop("ROS_LOCALHOST_ONLY", None)
    env["PYTHONUNBUFFERED"] = "1"
    return env


def bridge_executable() -> str:
    from ament_index_python.packages import get_package_prefix

    return os.path.join(get_package_prefix("offline_protocol_ros2"), "lib", "offline_protocol_ros2", "bridge")


def faketime_library() -> Optional[str]:
    found = glob.glob("/usr/lib/*/faketime/libfaketime.so.1") + glob.glob("/usr/lib/faketime/libfaketime.so.1")
    return found[0] if found else None


def identity_address(cfg: Dict[str, Any], path: str, env: Dict[str, str]) -> str:
    with open(path, "w") as fh:
        yaml.safe_dump(cfg, fh, sort_keys=False)
    out = subprocess.run(
        ["ros2", "run", "offline_protocol_ros2", "identity", "--config", path, "--json"],
        env=env, capture_output=True, text=True, timeout=120,
    )
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout.strip().splitlines()[-1])["address"]


class Probe:
    """The test's end of one probe process."""

    def __init__(self, machine: "Machine") -> None:
        self.m = machine
        self._log = open(os.path.join(machine.net.tmp, f"probe_{machine.name}.log"), "a")
        self.proc = subprocess.Popen(
            ["ip", "netns", "exec", machine.ns, "python3", "-u", PROBE],
            env=machine.env(), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=self._log, text=True, bufsize=1,
        )
        self._replies: "queue.Queue[dict]" = queue.Queue()
        self._next = 1
        self._lock = threading.Lock()
        threading.Thread(target=self._read, daemon=True).start()
        first = self._replies.get(timeout=60)
        assert first.get("ready"), first

    def _read(self) -> None:
        for line in self.proc.stdout:
            try:
                self._replies.put(json.loads(line))
            except ValueError:
                pass

    def cmd(self, op: str, timeout: float = 60.0, **kw) -> Dict[str, Any]:
        with self._lock:
            rid = self._next
            self._next += 1
            self.proc.stdin.write(json.dumps(dict(kw, op=op, id=rid)) + "\n")
            self.proc.stdin.flush()
            deadline = time.monotonic() + timeout
            while True:
                reply = self._replies.get(timeout=max(0.1, deadline - time.monotonic()))
                if reply.get("id") == rid:
                    break
        if reply.get("error"):
            raise RuntimeError(f"probe {self.m.name} {op}: {reply['error']}\n{reply.get('trace', '')}")
        return reply

    # Shorthands.
    def sub(self, topic: str, type_: str, qos=None, name=None) -> None:
        self.cmd("sub", topic=topic, type=type_, qos=qos, name=name)

    def pub(self, topic: str, type_: str, *, count: int = 1, rate_hz: float = 0, size: int = 0,
            tag: str = "m", start: int = 0, qos=None, job=None, pub_id: int = 0) -> str:
        return self.cmd("pub", topic=topic, type=type_, count=count, rate_hz=rate_hz, size=size,
                        tag=tag, start=start, qos=qos, job=job, pub_id=pub_id)["job"]

    def wait_job(self, job: str, timeout: float = 120.0) -> Dict[str, Any]:
        return until(lambda: (lambda s: s if s.get("done") else None)(self.cmd("job", job=job)),
                     timeout, f"publishing job {job} on {self.m.name}")

    def keys(self, topic: str, name=None) -> List[str]:
        return self.cmd("got", topic=topic, name=name)["keys"]

    def got(self, topic: str, name=None) -> Dict[str, Any]:
        return self.cmd("got", topic=topic, name=name)

    def clear(self, topic: str, name=None) -> None:
        self.cmd("clear", topic=topic, name=name)

    def status(self) -> Dict[str, Any]:
        return self.cmd("status")["status"]

    def wait_subscribers(self, topic: str, type_: str, n: int = 1, qos=None, timeout: float = 30) -> None:
        ok = self.cmd("wait_subscribers", topic=topic, type=type_, n=n, qos=qos, timeout=timeout,
                      timeout_s=timeout)["ok"]
        assert ok, f"{self.m.name}: no subscriber on {topic}"

    def wait_publishers(self, topic: str, n: int = 1, timeout: float = 30) -> None:
        ok = self.cmd("wait_publishers", topic=topic, n=n, timeout=timeout + 5, timeout_s=timeout)["ok"]
        assert ok, f"{self.m.name}: no publisher on {topic}"

    def close(self) -> None:
        try:
            self.proc.stdin.write(json.dumps({"op": "quit"}) + "\n")
            self.proc.stdin.flush()
            self.proc.wait(10)
        except Exception:
            self.proc.kill()
        self._log.close()


class Machine:
    def __init__(self, net: "Net", idx: int, name: str) -> None:
        self.net = net
        self.idx = idx
        self.name = name
        self.ns = f"opm{idx}"
        self.dev = f"ope{idx}"
        self.ip = f"{SUBNET}.{idx + 1}"
        self.domain = 40 + idx
        self.key_env = f"OPROS2_NETEM_KEY_{idx}"
        self.state = os.path.join(net.tmp, f"state_{name}")
        self.config_path = os.path.join(net.tmp, f"{name}.yaml")
        self.log_path = os.path.join(net.tmp, f"bridge_{name}.log")
        self.cfg: Dict[str, Any] = {
            "bridge": {"name": name, "state_dir": self.state, "store_key_env": self.key_env,
                       "status_period_s": 0.5, "link_check_period_s": 0.2},
            "transport": {"lan": {"listen_host": "0.0.0.0", "listen_port": PORT}},
            "peers": [],
            "topics": [],
        }
        self.proc: Optional[subprocess.Popen] = None
        self.probe: Optional[Probe] = None
        self.faketime_file: Optional[str] = None
        self.starts = 0
        self._old_boot: Optional[str] = None
        self._setup_namespace()
        self.address = identity_address(self.cfg, os.path.join(net.tmp, f"{name}-id.yaml"), self.env())

    def _setup_namespace(self) -> None:
        sh("ip", "netns", "add", self.ns)
        sh("ip", "link", "add", f"opv{self.idx}", "type", "veth", "peer", "name", self.dev)
        sh("ip", "link", "set", f"opv{self.idx}", "master", BRIDGE_DEV, "up")
        sh("ip", "link", "set", self.dev, "netns", self.ns)
        self.exec("ip", "addr", "add", f"{self.ip}/24", "dev", self.dev)
        self.exec("ip", "link", "set", self.dev, "up")
        self.exec("ip", "link", "set", "lo", "up")

    def exec(self, *args: str, check: bool = True) -> subprocess.CompletedProcess:
        return sh("ip", "netns", "exec", self.ns, *args, check=check)

    def env(self) -> Dict[str, str]:
        env = dict(self.net.env)
        env["ROS_DOMAIN_ID"] = str(self.domain)
        return env

    # -- configuration --------------------------------------------------------

    def peer_entry(self, dial: bool, namespace: Optional[str] = None) -> Dict[str, Any]:
        entry: Dict[str, Any] = {"name": self.name, "address": self.address}
        if dial:
            entry["endpoint"] = f"{self.ip}:{PORT}"
        if namespace:
            entry["namespace"] = namespace
        return entry

    def write_config(self) -> None:
        with open(self.config_path, "w") as fh:
            yaml.safe_dump(self.cfg, fh, sort_keys=False)

    # -- processes ------------------------------------------------------------

    def set_clock_offset(self, seconds: float) -> None:
        """Wall-clock offset for this machine's bridge (libfaketime). Can be
        changed while the bridge runs; the monotonic clock is left alone."""
        if self.faketime_file is None:
            self.faketime_file = os.path.join(self.net.tmp, f"faketime_{self.name}")
        # Replaced in one step, so the bridge never reads a half-written file.
        tmp = self.faketime_file + ".tmp"
        with open(tmp, "w") as fh:
            fh.write(f"{int(seconds):+d}\n")
        os.replace(tmp, self.faketime_file)

    def start_bridge(self) -> None:
        assert self.proc is None or self.proc.poll() is not None
        # Until the new bridge publishes its own status, the probe still
        # holds the last one of the previous run (which may say link_up).
        # Forget it, and ignore any status that still carries that run's id,
        # so "linked" after a restart means the new run is linked.
        if self.probe is not None:
            try:
                self._old_boot = self.probe.status().get("boot")
                self.probe.cmd("clear_status")
            except Exception:
                pass
        self.write_config()
        cmd = ["ip", "netns", "exec", self.ns]
        if self.faketime_file:
            lib = faketime_library()
            assert lib, "libfaketime is not installed"
            # The offset file is re-read at most once a second. With
            # FAKETIME_NO_CACHE=1 libfaketime reads it on every clock call,
            # which in CI cost the bridge 25 to 75 % of a CPU and made it
            # miss most of its best-effort input (measured on both distros):
            # a fault of the simulation, not of the bridge.
            cmd += ["env", f"LD_PRELOAD={lib}", f"FAKETIME_TIMESTAMP_FILE={self.faketime_file}",
                    "FAKETIME_CACHE_DURATION=1", "FAKETIME_DONT_FAKE_MONOTONIC=1"]
        cmd += [bridge_executable(), "--ros-args", "-p", f"config_file:={self.config_path}"]
        log = open(self.log_path, "a")
        log.write(f"\n=== start {self.starts} at {time.time():.3f} ===\n")
        log.flush()
        self.starts += 1
        self.proc = subprocess.Popen(cmd, env=self.env(), stdout=log, stderr=subprocess.STDOUT,
                                     start_new_session=True)
        log.close()

    def stop_bridge(self, sig: int = signal.SIGINT, timeout: float = 20.0) -> Optional[int]:
        proc = self.proc
        if proc is None:
            return None
        if proc.poll() is None:
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(10)
        self.proc = None
        return proc.returncode

    def kill_bridge(self) -> None:
        self.stop_bridge(signal.SIGKILL)

    def alive(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def rss_kb(self) -> int:
        """Resident memory of the bridge process (0 if it is not running)."""
        if not self.alive():
            return 0
        try:
            with open(f"/proc/{self.proc.pid}/status") as fh:
                for line in fh:
                    if line.startswith("VmRSS:"):
                        return int(line.split()[1])
        except OSError:
            pass
        return 0

    def threads(self) -> int:
        try:
            return len(os.listdir(f"/proc/{self.proc.pid}/task"))
        except (OSError, AttributeError):
            return 0

    def start_probe(self) -> Probe:
        self.probe = Probe(self)
        return self.probe

    # -- the link -------------------------------------------------------------

    def netem(self, spec: Optional[str]) -> None:
        """Impairs everything this machine sends (``None`` clears it)."""
        if spec is None:
            self.exec("tc", "qdisc", "del", "dev", self.dev, "root", check=False)
        else:
            self.exec("tc", "qdisc", "replace", "dev", self.dev, "root", "netem", *spec.split())

    def link(self, up: bool) -> None:
        self.exec("ip", "link", "set", self.dev, "up" if up else "down")

    # -- status ---------------------------------------------------------------

    def status(self) -> Dict[str, Any]:
        st = self.probe.status() if self.probe else {}
        if self._old_boot is not None and st.get("boot") == self._old_boot:
            return {}
        return st

    def peer_up(self, name: str) -> bool:
        for p in self.status().get("peers") or []:
            if p.get("name") == name:
                return bool(p.get("link_up"))
        return False

    def topic(self, name: str) -> Dict[str, int]:
        return (self.status().get("topics") or {}).get(name, {})

    def log_tail(self, n: int = 80) -> str:
        try:
            with open(self.log_path) as fh:
                return "".join(fh.readlines()[-n:])
        except OSError:
            return ""


class Net:
    """A set of machines. Use as a context manager."""

    def __init__(self, names: List[str]) -> None:
        self.tmp = tempfile.mkdtemp(prefix="opros2-netem-")
        self.env = isolation_env()
        for i in range(len(names)):
            self.env[f"OPROS2_NETEM_KEY_{i}"] = secrets.token_hex(32)
        self._cleanup_leftovers()
        sh("ip", "link", "add", BRIDGE_DEV, "type", "bridge")
        sh("ip", "link", "set", BRIDGE_DEV, "up")
        self.machines: List[Machine] = []
        try:
            for i, name in enumerate(names):
                self.machines.append(Machine(self, i, name))
        except Exception:
            self.close()
            raise
        self.by_name = {m.name: m for m in self.machines}

    @staticmethod
    def _cleanup_leftovers() -> None:
        # Delete the root-side veth ends first: a namespace is torn down
        # asynchronously, and its veth pair can outlive "ip netns del".
        for line in sh("ip", "-o", "link", "show", check=False).stdout.splitlines():
            parts = line.split(":")
            if len(parts) > 1:
                dev = parts[1].strip().split("@")[0]
                if dev.startswith("opv"):
                    sh("ip", "link", "del", dev, check=False)
        for line in sh("ip", "netns", "list", check=False).stdout.splitlines():
            ns = line.split()[0] if line.split() else ""
            if ns.startswith("opm"):
                sh("ip", "netns", "del", ns, check=False)
        sh("ip", "link", "del", BRIDGE_DEV, check=False)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            links = sh("ip", "-o", "link", "show", check=False).stdout
            if "opv" not in links and BRIDGE_DEV not in links:
                break
            time.sleep(0.1)

    def __getitem__(self, name: str) -> Machine:
        return self.by_name[name]

    def __enter__(self) -> "Net":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def dump(self) -> str:
        parts = []
        for m in self.machines:
            parts.append(f"--- bridge {m.name} (alive={m.alive()}) log tail ---\n{m.log_tail(40)}")
            try:
                st = m.status() if m.probe else {}
                parts.append(f"--- bridge {m.name} status ---\n{json.dumps(st, sort_keys=True)}")
            except Exception as exc:
                parts.append(f"--- bridge {m.name} status unavailable: {exc!r}")
        return "\n".join(parts)

    def all_linked(self) -> bool:
        for m in self.machines:
            if not m.alive():
                raise AssertionError(f"bridge {m.name} exited with {m.proc.returncode if m.proc else None}\n"
                                     + self.dump())
            peers = m.status().get("peers") or []
            if not peers or not all(p.get("link_up") for p in peers):
                return False
        return True

    def wait_linked(self, timeout: float = 120.0) -> float:
        t0 = time.monotonic()
        until(self.all_linked, timeout, "every bridge linked to all its peers", self.dump)
        return time.monotonic() - t0

    def close(self) -> None:
        for m in getattr(self, "machines", []):
            try:
                if m.probe:
                    m.probe.close()
            except Exception:
                pass
            m.stop_bridge()
        if ARTIFACTS:
            os.makedirs(ARTIFACTS, exist_ok=True)
            for path in glob.glob(os.path.join(self.tmp, "*.log")) + glob.glob(os.path.join(self.tmp, "*.csv")):
                shutil.copy(path, os.path.join(ARTIFACTS, f"{os.path.basename(self.tmp)}-{os.path.basename(path)}"))
        self._cleanup_leftovers()
        shutil.rmtree(self.tmp, ignore_errors=True)


def pair(a_topics: List[Dict[str, Any]], b_topics: List[Dict[str, Any]],
         names=("robot", "operator"), b_namespace: Optional[str] = "/robot") -> Net:
    """Two machines; the second dials the first, and sees the first's topics
    under ``b_namespace``."""
    net = Net(list(names))
    a, b = net.machines
    a.cfg["peers"] = [b.peer_entry(dial=False)]
    b.cfg["peers"] = [a.peer_entry(dial=True, namespace=b_namespace)]
    a.cfg["topics"] = a_topics
    b.cfg["topics"] = b_topics
    return net


def no_duplicates(keys: List[str]) -> List[str]:
    seen, dups = set(), []
    for k in keys:
        if k in seen:
            dups.append(k)
        seen.add(k)
    return dups


def inversions(keys: List[str]) -> int:
    """How many arrivals came after one with a higher sequence number."""
    nums = []
    for k in keys:
        try:
            nums.append(int(k.rsplit(":", 1)[-1]))
        except ValueError:
            pass
    best, bad = -1, 0
    for n in nums:
        if n < best:
            bad += 1
        best = max(best, n)
    return bad


class RssWatch:
    """Samples each bridge's RSS and queue sizes in the background."""

    def __init__(self, net: Net, period: float = 1.0, csv_name: Optional[str] = None) -> None:
        self.net = net
        self.period = period
        self.samples: List[Dict[str, Any]] = []
        self._stop = threading.Event()
        self.csv = os.path.join(net.tmp, csv_name) if csv_name else None
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._t0 = time.monotonic()
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            row: Dict[str, Any] = {"t": round(time.monotonic() - self._t0, 2)}
            for m in self.net.machines:
                row[f"{m.name}_rss_kb"] = m.rss_kb()
                row[f"{m.name}_threads"] = m.threads() if m.alive() else 0
                try:
                    st = m.status() if m.probe else {}
                except Exception:
                    st = {}
                mesh = st.get("mesh") or {}
                pend = sum(int(t.get("out_pending", 0)) for t in (st.get("topics") or {}).values())
                row[f"{m.name}_out_pending"] = pend
                row[f"{m.name}_sdk_pending_acks"] = mesh.get("sdk_pending_acks", "")
                row[f"{m.name}_sdk_retry_queue"] = mesh.get("sdk_retry_queue", "")
            self.samples.append(row)
            self._stop.wait(self.period)

    def stop(self) -> List[Dict[str, Any]]:
        self._stop.set()
        self._thread.join(10)
        if self.csv and self.samples:
            keys = list(self.samples[0])
            with open(self.csv, "w") as fh:
                fh.write(",".join(keys) + "\n")
                for row in self.samples:
                    fh.write(",".join(str(row.get(k, "")) for k in keys) + "\n")
        return self.samples

    def peak_kb(self, name: str) -> int:
        return max((r.get(f"{name}_rss_kb", 0) for r in self.samples), default=0)
