"""Forward Gazebo camera frames and ground-truth odometry to SwarmNet over UDP.

Runs inside the PX4 simulation container (Python 3.10, standard library only):
the image has Gazebo's command-line tools but no Python transport bindings, so
it parses ``gz topic -e`` text output. Fine at the rates used here
(48x48 camera at 2 Hz, odometry at 20 Hz).

    python3 gz_forward.py --camera /swarmnet/down_cam --odom /swarmnet/odometry --to 127.0.0.1:14600

Each UDP datagram is one JSON object:
  {"kind": "odom", "t": s, "p": [x, y, z], "q": [x, y, z, w]}          (ENU, metres)
  {"kind": "image", "t": s, "w": W, "h": H, "data": "<base64 L8, top row first>"}
"""

from __future__ import annotations

import argparse
import base64
import codecs
import json
import re
import socket
import subprocess
import sys
import threading

_NUM = re.compile(r"^\s*(\w+):\s*(-?[\d.eE+-]+)\s*$")


def _blocks(proc: subprocess.Popen):
    """Yield one message (list of lines) at a time from `gz topic -e` output."""
    buf: list[str] = []
    depth = 0
    for line in proc.stdout:
        line = line.rstrip("\n")
        if not line.strip():
            if buf and depth == 0:
                yield buf
                buf = []
            continue
        if depth == 0 and buf and line.startswith("header {"):
            yield buf
            buf = []
        buf.append(line)
        s = line.strip()
        # structural lines only: string fields (raw image bytes!) may contain any braces
        if s.endswith("{") and not s.startswith("data: \""):
            depth += 1
        elif s == "}":
            depth -= 1
    if buf:
        yield buf


def _stamp(lines: list[str]) -> float:
    sec = nsec = 0
    for ln in lines[:8]:
        m = _NUM.match(ln)
        if m and m.group(1) == "sec":
            sec = int(float(m.group(2)))
        elif m and m.group(1) == "nsec":
            nsec = int(float(m.group(2)))
    return sec + nsec * 1e-9


def _vector(lines: list[str], block: str, keys: str) -> list[float]:
    vals = dict.fromkeys(keys, 0.0)
    if block == "orientation":
        vals["w"] = 1.0
    inside = False
    for ln in lines:
        s = ln.strip()
        if s.startswith(block + " {"):
            inside = True
            continue
        if inside:
            if s.startswith("}"):
                break
            m = _NUM.match(ln)
            if m and m.group(1) in vals:
                vals[m.group(1)] = float(m.group(2))
    return [vals[k] for k in keys]


def odom_loop(topic: str, sock: socket.socket, dest) -> None:
    proc = subprocess.Popen(["gz", "topic", "-e", "-t", topic], stdout=subprocess.PIPE, text=True)
    for lines in _blocks(proc):
        msg = {"kind": "odom", "t": _stamp(lines), "p": _vector(lines, "position", "xyz"),
               "q": _vector(lines, "orientation", "xyzw")}
        sock.sendto(json.dumps(msg).encode(), dest)


def image_loop(topic: str, sock: socket.socket, dest) -> None:
    """Send each frame as soon as its pixel data is parsed (waiting for the next message to
    start would add a whole frame period of latency)."""
    proc = subprocess.Popen(["gz", "topic", "-e", "-t", topic], stdout=subprocess.PIPE, text=True)
    head: list[str] = []
    w = h = 0
    for line in proc.stdout:
        s = line.strip()
        if s.startswith("data: \"") and w and h:
            data = codecs.escape_decode(s[7:-1].encode("latin-1"))[0]
            if len(data) >= w * h:
                msg = {"kind": "image", "t": _stamp(head), "w": w, "h": h,
                       "data": base64.b64encode(data[:w * h]).decode()}
                sock.sendto(json.dumps(msg).encode(), dest)
            head, w, h = [], 0, 0
            continue
        if s.startswith("width:"):
            w = int(s.split(":")[1])
        elif s.startswith("height:"):
            h = int(s.split(":")[1])
        elif len(head) < 12:
            head.append(line)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--camera", default="/swarmnet/down_cam")
    ap.add_argument("--odom", default="/swarmnet/odometry")
    ap.add_argument("--to", default="127.0.0.1:14600")
    a = ap.parse_args()
    host, _, port = a.to.rpartition(":")
    dest = (host, int(port))
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    threads = [threading.Thread(target=odom_loop, args=(a.odom, sock, dest), daemon=True),
               threading.Thread(target=image_loop, args=(a.camera, sock, dest), daemon=True)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    return 0


if __name__ == "__main__":
    sys.exit(main())
