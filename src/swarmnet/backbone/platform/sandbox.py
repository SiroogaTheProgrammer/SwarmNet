"""Process isolation for extensions: run one in a child process behind a proxy.

    runtime.load("small_uav_detector", isolated=True)

The parent keeps an ``IsolatedExtension`` proxy in the runtime, so the
supervisor, topic checks, timers and CPU budgets work exactly as for an
in-process extension. Every bus message the extension consumes is encoded with
the wire codec and sent down a pipe; the child runs the real extension and
answers with what it published, which the parent then checks against the
manifest and puts on the bus.

What isolation buys (beyond the in-process guarantees):

  * **crash containment**: a segfault in a native library, ``os._exit`` or an
    interpreter abort kills only the child; the extension is marked FAILED;
  * **hang containment**: every call has a wall-clock deadline
    (``call_timeout_s``); a child that misses it is killed and marked FAILED;
  * **memory cap**: the child's address space is limited (``memory_mb``,
    Linux ``RLIMIT_AS``, a Job Object commit limit on Windows), so a leak
    cannot take the companion computer down;
  * **no shared state**: the child cannot reach the bus, other extensions or
    the backbone's objects - only messages cross the boundary, and only types
    from ``swarmnet.contracts`` can be decoded.

Determinism is kept: calls are synchronous, and the child's ``ctx.now()`` is the
node clock value sent with each call.

Honest limits: this is containment, not a security sandbox. The child runs as
the same user and can still read files or open sockets; hostile extension code
needs OS-level confinement (containers, seccomp, a separate user). Each call
costs a pipe round trip (tens of microseconds), so very chatty extensions
should stay in-process.
"""

from __future__ import annotations

import contextlib
import json
import logging
import os
import select
import struct
import subprocess
import sys
import time
from typing import Any

from swarmnet.contracts import ALL_TOPICS, Extension, Health, Manifest

from ..comms import codec

_LEN = struct.Struct("!I")
MAX_MESSAGE = 32 * 1024 * 1024
_TOPICS = {t.name: t for t in ALL_TOPICS}
_log = logging.getLogger("swarmnet.sandbox")


class SandboxError(RuntimeError):
    pass


def _write(stream, obj: dict) -> None:
    data = json.dumps(obj, separators=(",", ":")).encode()
    stream.write(_LEN.pack(len(data)) + data)
    stream.flush()


def _readable(fd: int, timeout: float) -> bool:
    """True once ``fd`` (a pipe) has data or is closed, False after ``timeout`` seconds."""
    if os.name != "nt":
        return bool(select.select([fd], [], [], timeout)[0])
    # Windows: select() takes sockets only, so poll the pipe with PeekNamedPipe
    import ctypes
    import msvcrt
    from ctypes import wintypes

    handle = msvcrt.get_osfhandle(fd)
    avail = wintypes.DWORD()
    end = time.monotonic() + timeout
    while True:
        if not ctypes.windll.kernel32.PeekNamedPipe(handle, None, 0, None, ctypes.byref(avail), None):
            return True  # broken pipe: the read that follows sees EOF
        if avail.value:
            return True
        if time.monotonic() >= end:
            return False
        time.sleep(0.0005)


def _read_exact(fd: int, n: int, deadline: float | None) -> bytes:
    buf = b""
    while len(buf) < n:
        if deadline is not None:
            left = deadline - time.monotonic()
            if left <= 0 or not _readable(fd, left):
                raise TimeoutError
        chunk = os.read(fd, n - len(buf))
        if not chunk:
            raise EOFError
        buf += chunk
    return buf


def _read(fd: int, deadline: float | None = None) -> dict:
    (n,) = _LEN.unpack(_read_exact(fd, _LEN.size, deadline))
    if n > MAX_MESSAGE:
        raise SandboxError("message too large")
    return json.loads(_read_exact(fd, n, deadline))


def _manifest_to_json(m: Manifest) -> dict:
    return {
        "name": m.name,
        "version": m.version,
        "contract": m.contract,
        "description": m.description,
        "consumes": [t.name for t in m.consumes],
        "produces": [t.name for t in m.produces],
        "requires_sensors": list(m.requires_sensors),
        "capabilities": list(m.capabilities),
        "max_cpu_fraction": m.max_cpu_fraction,
        "config_schema": m.config_schema,
    }


def _manifest_from_json(d: dict) -> Manifest:
    def topics(names: list[str]) -> tuple:
        unknown = [n for n in names if n not in _TOPICS]
        if unknown:
            raise SandboxError(f"manifest names unknown topics {unknown}")
        return tuple(_TOPICS[n] for n in names)

    return Manifest(
        d["name"],
        d["version"],
        d["contract"],
        d.get("description", ""),
        topics(d["consumes"]),
        topics(d["produces"]),
        tuple(d["requires_sensors"]),
        tuple(d["capabilities"]),
        float(d["max_cpu_fraction"]),
        dict(d["config_schema"]),
    )


def _spec_string(spec: Any) -> str:
    if isinstance(spec, str):
        return spec
    return f"{spec.__module__}:{spec.__qualname__}"


def _cap_memory(limit_bytes: int) -> None:
    """Limit this process's memory: RLIMIT_AS on POSIX, a Job Object commit limit on Windows.
    Either way an allocation past the cap fails, which Python reports as MemoryError."""
    if os.name != "nt":
        import resource

        resource.setrlimit(resource.RLIMIT_AS, (limit_bytes, limit_bytes))
        return
    import ctypes
    from ctypes import wintypes

    class Basic(ctypes.Structure):
        _fields_ = [
            ("PerProcessUserTimeLimit", ctypes.c_int64),
            ("PerJobUserTimeLimit", ctypes.c_int64),
            ("LimitFlags", wintypes.DWORD),
            ("MinimumWorkingSetSize", ctypes.c_size_t),
            ("MaximumWorkingSetSize", ctypes.c_size_t),
            ("ActiveProcessLimit", wintypes.DWORD),
            ("Affinity", ctypes.c_size_t),
            ("PriorityClass", wintypes.DWORD),
            ("SchedulingClass", wintypes.DWORD),
        ]

    class Extended(ctypes.Structure):
        _fields_ = [
            ("BasicLimitInformation", Basic),
            ("IoInfo", ctypes.c_uint64 * 6),
            ("ProcessMemoryLimit", ctypes.c_size_t),
            ("JobMemoryLimit", ctypes.c_size_t),
            ("PeakProcessMemoryUsed", ctypes.c_size_t),
            ("PeakJobMemoryUsed", ctypes.c_size_t),
        ]

    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    k32.CreateJobObjectW.restype = wintypes.HANDLE
    k32.CreateJobObjectW.argtypes = (ctypes.c_void_p, wintypes.LPCWSTR)
    k32.SetInformationJobObject.argtypes = (wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p, wintypes.DWORD)
    k32.GetCurrentProcess.restype = wintypes.HANDLE
    k32.AssignProcessToJobObject.argtypes = (wintypes.HANDLE, wintypes.HANDLE)
    job = k32.CreateJobObjectW(None, None)
    info = Extended()
    info.BasicLimitInformation.LimitFlags = 0x100  # JOB_OBJECT_LIMIT_PROCESS_MEMORY
    info.ProcessMemoryLimit = limit_bytes
    extended = 9  # JobObjectExtendedLimitInformation
    if not (
        job
        and k32.SetInformationJobObject(job, extended, ctypes.byref(info), ctypes.sizeof(info))
        and k32.AssignProcessToJobObject(job, k32.GetCurrentProcess())
    ):
        raise OSError(ctypes.get_last_error(), "could not set a memory limit")


# ---------------------------------------------------------------------------------- parent side
class IsolatedExtension(Extension):
    """Parent-side proxy. Built by ``spawn``; the runtime treats it like any extension."""

    def __init__(self, proc: subprocess.Popen, call_timeout_s: float) -> None:
        super().__init__()
        self._proc = proc
        self._timeout = call_timeout_s
        self._subscribed: set[str] = set()
        self._timers = 0
        self.calls = 0

    # lifecycle hooks: forwarded
    def configure(self, ctx) -> None:
        super().configure(ctx)
        self._call({"op": "configure", "node_id": ctx.node_id, "config": ctx.config})

    def activate(self) -> None:
        self._call({"op": "activate"})

    def deactivate(self) -> None:
        self._call({"op": "deactivate"})

    def shutdown(self) -> None:
        try:
            self._call({"op": "shutdown"})
        finally:
            self.terminate()

    def health(self) -> Health:
        if self._proc.poll() is not None:
            return Health.FAILED
        return Health(self._call({"op": "health"})["health"])

    def terminate(self) -> None:
        """Stop the child (called by the runtime when the extension fails or shuts down)."""
        if self._proc.poll() is None:
            try:
                self._proc.stdin.close()  # EOF: a healthy child exits on its own
                self._proc.wait(timeout=1.0)
            except (OSError, subprocess.TimeoutExpired):
                self._proc.kill()
        self._proc.wait(timeout=5)
        for s in (self._proc.stdin, self._proc.stdout):
            if s and not s.closed:
                s.close()

    # traffic
    def _deliver(self, topic_name: str, msg: Any) -> None:
        topic = _TOPICS[topic_name]
        self._call(
            {
                "op": "msg",
                "topic": topic_name,
                "msg": codec.encode(topic, msg, max_bytes=MAX_MESSAGE).decode(),
            }
        )

    def _call(self, req: dict) -> dict:
        if self._proc.poll() is not None:
            raise SandboxError(f"extension process exited with code {self._proc.returncode}")
        if self.ctx is not None:
            req["now"] = self.ctx.now()
        self.calls += 1
        try:
            _write(self._proc.stdin, req)
            reply = _read(self._proc.stdout.fileno(), time.monotonic() + self._timeout)
        except TimeoutError:
            self._proc.kill()  # hung: no point waiting for a graceful exit
            self.terminate()
            raise SandboxError(f"no answer within {self._timeout} s: process killed") from None
        except (EOFError, BrokenPipeError, OSError):
            code = self._proc.wait(timeout=5)
            raise SandboxError(f"extension process died (exit code {code})") from None
        for name in reply.get("subs", []):
            if name not in self._subscribed:
                self._subscribed.add(name)
                self.ctx.subscribe(_TOPICS[name], lambda m, n=name: self._deliver(n, m))
        for interval in reply.get("timers", []):
            i = self._timers
            self._timers += 1
            self.ctx.every(float(interval), lambda i=i: self._call({"op": "timer", "i": i}))
        for raw in reply.get("out", []):
            topic, msg = codec.decode(raw.encode(), max_bytes=MAX_MESSAGE)
            self.ctx.publish(topic, msg)  # checked against the manifest by the parent's context
        if "error" in reply:
            raise SandboxError(reply["error"])
        return reply


def spawn(
    spec: Any, call_timeout_s: float = 2.0, memory_mb: int | None = 1024, startup_timeout_s: float = 30.0
) -> IsolatedExtension:
    """Start a child process for ``spec`` and return a proxy class instance with its manifest."""
    keep = {
        "PATH",
        "PYTHONPATH",
        "HOME",
        "LANG",
        "VIRTUAL_ENV",
        # Windows: Python cannot start without SYSTEMROOT (no random source); the rest are where
        # its standard library looks for the user's and temporary folders
        "SYSTEMROOT",
        "SYSTEMDRIVE",
        "WINDIR",
        "TEMP",
        "TMP",
        "USERPROFILE",
        "APPDATA",
        "LOCALAPPDATA",
    }
    env = {k: v for k, v in os.environ.items() if k.upper() in keep}
    src_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
    env["PYTHONPATH"] = os.pathsep.join(p for p in (src_root, env.get("PYTHONPATH", "")) if p)
    proc = subprocess.Popen(
        [sys.executable, "-m", "swarmnet.backbone.platform.sandbox"],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        env=env,
    )
    _write(proc.stdin, {"op": "load", "spec": _spec_string(spec), "memory_mb": memory_mb})
    try:
        reply = _read(proc.stdout.fileno(), time.monotonic() + startup_timeout_s)
    except (TimeoutError, EOFError) as exc:
        proc.kill()
        raise SandboxError(f"extension process for {spec!r} did not start ({type(exc).__name__})") from None
    if "error" in reply:
        proc.kill()
        raise SandboxError(f"could not load {spec!r} in a child process: {reply['error']}")
    manifest = _manifest_from_json(reply["manifest"])
    cls = type(f"Isolated[{manifest.name}]", (IsolatedExtension,), {"manifest": manifest})
    return cls(proc, call_timeout_s)


# ---------------------------------------------------------------------------------- child side
class _ChildContext:
    def __init__(self, ext: Extension, node_id: int, config: dict) -> None:
        self._ext, self._node_id, self._config = ext, node_id, config
        self.now_value = 0.0
        self.callbacks: dict[str, list] = {}
        self.timer_cbs: list = []
        self.new_subs: list[str] = []
        self.new_timers: list[float] = []
        self.out: list[str] = []
        self._log = logging.getLogger(f"swarmnet.ext.{ext.manifest.name}")

    @property
    def node_id(self) -> int:
        return self._node_id

    @property
    def config(self) -> dict:
        return self._config

    @property
    def log(self) -> logging.Logger:
        return self._log

    def now(self) -> float:
        return self.now_value

    def subscribe(self, topic, callback) -> None:
        if topic not in self._ext.manifest.consumes:
            raise PermissionError(f"subscribed to undeclared topic {topic.name}")
        if topic.name not in self.callbacks:
            self.new_subs.append(topic.name)
        self.callbacks.setdefault(topic.name, []).append(callback)

    def every(self, interval_s: float, callback) -> None:
        if interval_s <= 0:
            raise ValueError("timer interval must be positive")
        self.timer_cbs.append(callback)
        self.new_timers.append(interval_s)

    def publish(self, topic, msg) -> None:
        if topic not in self._ext.manifest.produces:
            raise PermissionError(f"published to undeclared topic {topic.name}")
        self.out.append(codec.encode(topic, msg, max_bytes=MAX_MESSAGE).decode())


def _child_main() -> int:
    proto_out = os.fdopen(os.dup(sys.stdout.fileno()), "wb")
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())  # stray prints must not corrupt the protocol
    fd_in = sys.stdin.fileno()
    if os.name == "nt":  # the protocol is binary: no newline translation on the pipes
        import msvcrt

        msvcrt.setmode(fd_in, os.O_BINARY)
        msvcrt.setmode(proto_out.fileno(), os.O_BINARY)
    logging.basicConfig(level=logging.WARNING, format="[ext %(name)s] %(levelname)s %(message)s")
    from .runtime import resolve

    ext: Extension | None = None
    ctx: _ChildContext | None = None
    while True:
        try:
            req = _read(fd_in)
        except EOFError:
            return 0
        reply: dict[str, Any] = {}
        try:
            op = req["op"]
            if ctx is not None and "now" in req:
                ctx.now_value = float(req["now"])
            if op == "load":
                if req.get("memory_mb"):
                    with contextlib.suppress(ImportError, ValueError, OSError):
                        _cap_memory(int(req["memory_mb"]) * 1024 * 1024)
                ext = resolve(req["spec"])()
                reply["manifest"] = _manifest_to_json(ext.manifest)
            elif op == "configure":
                ctx = _ChildContext(ext, int(req["node_id"]), dict(req["config"]))
                ctx.now_value = float(req.get("now", 0.0))
                ext.configure(ctx)
            elif op in ("activate", "deactivate", "shutdown"):
                getattr(ext, op)()
            elif op == "health":
                reply["health"] = ext.health().value
            elif op == "msg":
                topic, msg = codec.decode(req["msg"].encode(), max_bytes=MAX_MESSAGE)
                for cb in ctx.callbacks.get(topic.name, []):
                    cb(msg)
            elif op == "timer":
                ctx.timer_cbs[int(req["i"])]()
            else:
                reply["error"] = f"unknown op {op!r}"
        except Exception as exc:  # reported to the parent, which marks the extension FAILED
            reply["error"] = repr(exc)
        if ctx is not None:
            reply["subs"], ctx.new_subs = ctx.new_subs, []
            reply["timers"], ctx.new_timers = ctx.new_timers, []
            reply["out"], ctx.out = ctx.out, []
        _write(proto_out, reply)
        if req.get("op") == "shutdown":
            return 0


if __name__ == "__main__":
    sys.exit(_child_main())
