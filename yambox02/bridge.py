"""Single read-only SSH feed shared by the local workbench and observation tools."""

from __future__ import annotations

import json
import math
import os
import select
import shlex
import struct
import subprocess
import threading
import time

from .station import HERE, ROLES, SSH, check, current, sha

LIMIT = 6_000_000
TYPE = "application/vnd.agent-rua.rgbd"


def reader_command():
    script = (HERE / "reader.py").read_text(encoding="utf8")
    # All remote arguments come from installed code, never from a URL or task.
    return (
        "exec env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 "
        '"$HOME/.local/share/yam-abc-reproduce/venv/bin/python" -I -B -u -c ' + shlex.quote(script)
    )


def profiles():
    """Station-local calibration check. Does not acquire any streams."""
    folder = current()
    config = check(folder)
    data = subprocess.check_output(
        [*SSH, reader_command() + " --profiles"],
        input=(sha(folder / "calibration.json") + "\n").encode(),
        timeout=18,
    )
    result = json.loads(data)
    if config["calibration_id"] != result["calibration"] or set(result["cameras"]) != set(ROLES):
        raise ValueError("Missing camera or calibration mismatch")
    return result


def unpack(packet):
    """One frame set. Network-order JSON length, JSON, then JPEG and deflated Z16 per role."""
    if not 4 < len(packet) <= LIMIT:
        raise ValueError("Invalid packet size")
    size = int.from_bytes(packet[:4], "big")
    if not 1 <= size <= min(len(packet) - 4, 16384):
        raise ValueError("Invalid metadata length")
    meta = json.loads(packet[4 : 4 + size])
    if "error" in meta:
        if meta["error"] in ("calibration", "station"):
            raise RuntimeError("工位或标定已变化，请重新核对 yambox02.station")
        raise RuntimeError("真机采集未就绪，请检查相机和现场服务")
    if meta["source"] not in ("preview", "rgbd") or set(meta["cameras"]) != set(ROLES):
        raise ValueError("Invalid camera roster")
    pos = 4 + size
    blocks = {}
    for role in ROLES:
        c = meta["cameras"][role]
        n, m = c["jpeg"], c["z16"]
        if (
            type(n) is not int
            or type(m) is not int
            or not (0 <= n <= 1_000_000 and 0 <= m <= 1_000_000)
        ):
            raise ValueError("Invalid image size")
        if pos + n + m > len(packet):
            raise ValueError("Truncated images")
        jpg, depth = packet[pos : pos + n], packet[pos + n : pos + n + m]
        pos += n + m
        if "error" in c:
            if n or m:
                raise ValueError("Unexpected image after failure")
        else:
            if not jpg.startswith(b"\xff\xd8") or not jpg.endswith(b"\xff\xd9"):
                raise ValueError("Bad camera JPEG")
            if meta["source"] == "rgbd":
                if (
                    not m
                    or c["aligned"] is not True
                    or not 0 < c["scale"] <= 0.01
                    or (c["width"], c["height"]) != (640, 480)
                    or not 0 <= c["valid"] <= 640 * 480
                    or not math.isfinite(c["rgb_ms"] - c["depth_ms"])
                    or abs(c["rgb_ms"] - c["depth_ms"]) > 1000 / 30
                ):
                    raise ValueError("Unpaired depth")
            elif m:
                raise ValueError("Preview must not claim depth")
        blocks[role] = jpg, depth
    if pos != len(packet):
        raise ValueError("Excess image bytes")
    return meta, blocks


def read_exact(stream, count, deadline):
    data = bytearray()
    while len(data) < count:
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not select.select([stream], [], [], remaining)[0]:
            raise TimeoutError("yambox02 timed out")
        chunk = os.read(stream.fileno(), count - len(data))
        if not chunk:
            raise EOFError("Camera feed closed")
        data.extend(chunk)
    return bytes(data)


class Feed:
    """On-demand capture only. Without a viewer the remote camera reader exits in four seconds."""

    def __init__(self):
        folder = current()
        config = check(folder)
        self.ident = config["calibration_id"]
        self.digest = sha(folder / "calibration.json")
        self.lock = threading.Lock()
        self.process = None
        self.packet = None
        self.until = 0
        self.closed = False

    def _start(self):
        self.process = subprocess.Popen(
            [*SSH, reader_command()],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            bufsize=0,
        )
        self.process.stdin.write(self.digest.encode() + b"\n")

    def _stop(self):
        p, self.process = self.process, None
        self.packet, self.until = None, 0
        if p is not None:
            p.stdin.close()
            p.stdout.close()
            try:
                p.wait(timeout=2)
            except subprocess.TimeoutExpired:
                p.terminate()
                try:
                    p.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()

    def close(self):
        with self.lock:
            self.closed = True
            self._stop()

    def frame(self):
        with self.lock:
            if self.closed:
                raise RuntimeError("已断开")
            if self.packet and time.monotonic() < self.until:
                return self.packet
            try:
                start = time.monotonic()
                if not self.process or self.process.poll() is not None:
                    self._stop()
                    self._start()
                self.process.stdin.write(b"F")
                out = self.process.stdout
                size = struct.unpack("!I", read_exact(out, 4, start + 18))[0]
                if not 4 < size <= LIMIT:
                    raise ValueError("Bad camera packet size")
                packet = read_exact(out, size, start + 18)
                info, _ = unpack(packet)
                if info["calibration"] != self.ident:
                    raise RuntimeError("标定不匹配，请重新同步")
                self.packet = packet
                self.until = start + (1 / 6 if info["source"] == "preview" else 1 / 15)
                return packet
            except (OSError, EOFError) as exc:
                self._stop()
                raise RuntimeError("yambox02 连接中断，请检查 SSH 和相机状态") from exc
            except Exception:
                self._stop()
                raise
