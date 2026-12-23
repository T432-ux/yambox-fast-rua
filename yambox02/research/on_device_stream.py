"""Camera-only reader run in memory on yambox02. No robot SDK, writes or listeners."""

from __future__ import annotations

import contextlib
import hashlib
import http.client
import json
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import sys
import time
import zlib
from concurrent.futures import ThreadPoolExecutor

ROLES = ("top", "left", "right")
ACTIVE = Path.home() / ".local/share/yam-abc-reproduce/calibrations/active"
WIDTH, HEIGHT, FPS = 640, 480, 30


def intrinsics(profile):
    i = profile.as_video_stream_profile().get_intrinsics()
    return {
        "width": i.width,
        "height": i.height,
        "K": [[i.fx, 0, i.ppx], [0, i.fy, i.ppy], [0, 0, 1]],
        "distortion": list(i.coeffs),
        "model": str(i.model).split(".")[-1],
    }


def inventory(rs, context, roster):
    """Read factory profiles without starting, stopping or reconfiguring any sensor."""
    devices = {
        d.get_info(rs.camera_info.serial_number): d
        for d in context.query_devices()
        if "405" in d.get_info(rs.camera_info.name)
    }
    result = {}
    for role, spec in roster.items():
        device = devices.get(spec["serial"])
        if device is None:
            continue
        profiles = {}
        for sensor in device.query_sensors():
            for p in sensor.get_stream_profiles():
                if p.fps() != FPS or p.format() not in (rs.format.bgr8, rs.format.z16):
                    continue
                v = p.as_video_stream_profile()
                profiles[p.stream_type(), v.width(), v.height()] = p
        reference = intrinsics(profiles[rs.stream.color, *spec["image_size"]])
        errors = [
            abs(a - b)
            for r1, r2 in zip(reference["K"], spec["K"], strict=True)
            for a, b in zip(r1, r2, strict=True)
        ]
        errors.extend(
            abs(a - b) for a, b in zip(reference["distortion"], spec["distortion"], strict=True)
        )
        if max(errors) > 1e-4 or spec["distortion_model"] != reference["model"]:
            raise ValueError("Camera profile differs from the active calibration")
        color, depth = (
            profiles[stream, WIDTH, HEIGHT] for stream in (rs.stream.color, rs.stream.depth)
        )
        extrinsic = depth.get_extrinsics_to(color)
        result[role] = {
            "rgb": intrinsics(color),
            "depth": intrinsics(depth),
            "reference_error": max(errors),
            "scale": device.first_depth_sensor().get_depth_scale(),
            "depth_to_color": {
                "column_major_rotation": list(extrinsic.rotation),
                "translation_m": list(extrinsic.translation),
            },
            "firmware": device.get_info(rs.camera_info.firmware_version),
            "usb": device.get_info(rs.camera_info.usb_type_descriptor),
        }
    return result


def get(path):
    """The station's existing GUI is only read locally. Never follow redirects."""
    conn = http.client.HTTPConnection("127.0.0.1", 8042, timeout=1.5)
    try:
        conn.request("GET", "/api/" + path)
        response = conn.getresponse()
        if response.status != 200:
            raise OSError("preview unavailable")
        return response.read(1_000_000)
    finally:
        conn.close()


def busy(status):
    if status.get("recording") or status.get("deploy_recording") or status.get("recording_busy"):
        return "recording"
    if status.get("teleop_running"):
        return "teleop"
    if status.get("deploying"):
        return "deploying"
    if any(
        status.get(key) is not False
        for key in ("live", "hardware_transition", "cameras_connected", "hardware_connected")
    ) or status.get("hardware_error"):
        return "occupied"
    return ""


def station_state():
    try:
        health = json.loads(get("health"))
    except ConnectionRefusedError:
        # A powered-down GUI may leave the USB devices available.
        health = None
    if health is not None:
        if health.get("mock") is not False:
            raise ValueError("unexpected station service")
        status = json.loads(get("collect/status"))
        reason = busy(status)
        if reason:
            names = {c["name"] for c in status.get("cameras", []) if c.get("type") == "realsense"}
            return reason, names if status.get("cameras_connected") else set()
    return "", set()


def occupied():
    devices = sorted(Path("/dev").glob("video[0-9]*"))
    if not devices:
        return True
    # Do not open another pipeline over an unrelated capture process.
    result = subprocess.run(["/usr/bin/fuser", *devices], capture_output=True, timeout=2)
    return result.returncode != 1 or bool(result.stdout.strip())


def preview(camera):
    try:
        data = get("cameras/" + camera["source_name"] + "/preview.jpg")
        if data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9"):
            return {"width": 320, "height": 240}, data, b""
    except (OSError, http.client.HTTPException):
        pass
    return {"error": "no_preview"}, b"", b""


class Camera:
    def __init__(self, rs, context, serial):
        self.pipe = rs.pipeline(context)
        cfg = rs.config()
        cfg.enable_device(serial)
        cfg.enable_stream(rs.stream.color, WIDTH, HEIGHT, rs.format.bgr8, FPS)
        cfg.enable_stream(rs.stream.depth, WIDTH, HEIGHT, rs.format.z16, FPS)
        self.align = rs.align(rs.stream.color)
        self.last = None
        profile = self.pipe.start(cfg)
        try:
            dev = profile.get_device()
            if dev.get_info(rs.camera_info.serial_number) != serial:
                raise ValueError("camera identity changed")
            self.scale = dev.first_depth_sensor().get_depth_scale()
            self.geometry = dict(
                intrinsics(profile.get_stream(rs.stream.color)), scale=self.scale, aligned=True
            )
        except Exception:
            self.pipe.stop()
            raise

    def read(self):
        import cv2
        import numpy as np

        frames = self.pipe.wait_for_frames(1400)
        received = time.monotonic_ns()
        color, depth = frames.get_color_frame(), frames.get_depth_frame()
        if not color or not depth:
            raise RuntimeError("missing stream")
        numbers = (color.get_frame_number(), depth.get_frame_number())
        if self.last and any(a <= b for a, b in zip(numbers, self.last)):
            raise RuntimeError("stale frameset")
        self.last = numbers
        times = (color.get_timestamp(), depth.get_timestamp())
        if (
            color.get_frame_timestamp_domain() != depth.get_frame_timestamp_domain()
            or abs(times[0] - times[1]) > 1000 / FPS
        ):
            raise RuntimeError("unpaired frames")
        aligned = self.align.process(frames)
        metric = np.asanyarray(aligned.get_depth_frame().get_data())
        bgr = np.asanyarray(color.get_data())
        if (
            metric.shape != (HEIGHT, WIDTH)
            or metric.dtype != np.uint16
            or bgr.shape != (HEIGHT, WIDTH, 3)
        ):
            raise RuntimeError("wrong stream profile")
        ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if not ok:
            raise RuntimeError("JPEG failure")
        meta = dict(
            self.geometry,
            rgb_n=numbers[0],
            depth_n=numbers[1],
            rgb_ms=times[0],
            depth_ms=times[1],
            received_ns=received,
            valid=int(np.count_nonzero(metric)),
            clock=str(color.get_frame_timestamp_domain()).split(".")[-1],
        )
        return meta, jpg.tobytes(), zlib.compress(metric.astype("<u2", copy=False).tobytes(), 1)


class Source:
    def __init__(self, roster, pool):
        self.roster = roster
        self.pool = pool
        self.direct = {}
        self.next_check = 0
        self.reason, self.names = "checking", set()
        self.context = None
        self.preview_times = {}
        self.misses = dict.fromkeys(ROLES, 0)

    def close(self):
        for camera in self.direct.values():
            with contextlib.suppress(RuntimeError):
                camera.pipe.stop()
        self.direct.clear()
        self.context = None
        self.misses = dict.fromkeys(ROLES, 0)

    def update(self):
        self.reason, self.names = station_state()
        self.next_check = time.monotonic() + 2.0
        if self.reason:
            self.close()
            return
        if self.direct:
            return
        self.preview_times.clear()
        if occupied():
            self.reason = "other_owner"
            return
        import cv2
        import pyrealsense2 as rs

        cv2.setNumThreads(1)
        self.context = rs.context()
        if len(inventory(rs, self.context, self.roster)) != 3:
            self.reason = "camera_missing"
            return
        try:
            for role in ROLES:
                self.direct[role] = Camera(rs, self.context, self.roster[role]["serial"])
        except Exception:
            self.close()
            raise

    def capture(self, role):
        if role in self.direct:
            try:
                return self.direct[role].read()
            except RuntimeError:
                return {"error": "frame_lost"}, b"", b""
        camera = self.roster[role]
        if camera["source_name"] in self.names:
            return preview(camera)
        return {"error": "unavailable"}, b"", b""

    def pull(self):
        if time.monotonic() >= self.next_check:
            self.update()
        meta = {
            "source": "rgbd" if self.direct else "preview",
            "reason": self.reason,
            "cameras": {},
        }
        blocks = []
        for role, (camera, jpg, depth) in zip(ROLES, self.pool.map(self.capture, ROLES)):
            if self.direct:
                self.misses[role] = 0 if depth else self.misses[role] + 1
            elif jpg:
                # The shared preview endpoint has no frame number. Don't keep
                # presenting a frozen worker's last JPEG as live indefinitely.
                digest = hashlib.sha256(jpg).digest()
                previous, changed = self.preview_times.get(role, (None, 0))
                if previous != digest:
                    self.preview_times[role] = (digest, time.monotonic())
                elif time.monotonic() - changed > 2.5:
                    camera, jpg = {"error": "stale_preview"}, b""
            meta["cameras"][role] = dict(camera, jpeg=len(jpg), z16=len(depth))
            blocks.extend((jpg, depth))
        if max(self.misses.values()) >= 3:
            self.close()
            self.next_check = 0
        meta["time_ns"] = time.time_ns()
        return meta, blocks


def write(meta, blocks=()):
    head = json.dumps(meta, separators=(",", ":"), allow_nan=False).encode()
    size = 4 + len(head) + sum(map(len, blocks))
    sys.stdout.buffer.write(struct.pack("!II", size, len(head)) + head + b"".join(blocks))
    sys.stdout.buffer.flush()


def main():
    if socket.gethostname().split(".")[0] != "yambox02":
        write({"error": "station"})
        return
    calibration = (ACTIVE / "calibration.json").read_bytes()
    digest = hashlib.sha256(calibration).hexdigest()
    if sys.stdin.buffer.raw.readline(66).strip() != digest.encode():
        write({"error": "calibration"})
        return
    config = json.loads(calibration)
    roster = {c["role"]: c for c in config["cameras"]}
    if config["station_id"] != "yambox02" or set(roster) != set(ROLES):
        write({"error": "station"})
        return
    if sys.argv[1:] == ["--profiles"]:
        import pyrealsense2 as rs

        print(
            json.dumps(
                {
                    "calibration": config["calibration_id"],
                    "cameras": inventory(rs, rs.context(), roster),
                },
                allow_nan=False,
            )
        )
        return
    with ThreadPoolExecutor(max_workers=3) as pool:
        source = Source(roster, pool)
        try:
            while (
                select.select([sys.stdin.buffer.raw], [], [], 4.0)[0]
                and sys.stdin.buffer.raw.read(1) == b"F"
            ):
                signal.alarm(16)
                if (
                    source.next_check <= time.monotonic()
                    and (ACTIVE / "calibration.json").read_bytes() != calibration
                ):
                    write({"error": "calibration"})
                    return
                meta, blocks = source.pull()
                meta["calibration"] = config["calibration_id"]
                write(meta, blocks)
                signal.alarm(0)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as exc:
            write({"error": "camera", "kind": type(exc).__name__})
            raise
        finally:
            source.close()


# Only for this supervised session: the robot and operator share the live frame in volatile RAM.
def onsite():
 import os
 d=Path(__file__).resolve().parent
 os.umask(0o077)
 cal=(ACTIVE/'calibration.json').read_bytes()
 expected=(d/'cal.sha').read_text().strip()
 if hashlib.sha256(cal).hexdigest()!=expected or socket.gethostname().split('.')[0]!='yambox02':raise ValueError('station')
 cfg=json.loads(cal)
 roster={s['role']:s for s in cfg['cameras']}
 now=time.monotonic()
 with ThreadPoolExecutor(max_workers=3) as pool:
  source=Source(roster,pool)
  try:
   while not (d/'camera.stop').exists() and time.monotonic()-now<3600:
    t=time.monotonic()
    if source.next_check<=t and (ACTIVE/'calibration.json').read_bytes()!=cal:raise RuntimeError('calibration')
    meta,blocks=source.pull()
    if meta.get('source')!='rgbd':raise RuntimeError('non-exclusive source')
    meta['calibration']=cfg['calibration_id']
    head=json.dumps(meta,separators=(',',':'),allow_nan=False).encode()
    tmp=d/'camera.tmp'
    with tmp.open('wb') as out:
     out.write(struct.pack('!I',len(head)))
     out.write(head)
     for blob in blocks:out.write(blob)
    tmp.replace(d/'frame')
    time.sleep(max(0,.053-(time.monotonic()-t)))
  finally:
   source.close()
   (d/'frame').unlink(missing_ok=True)
onsite()
