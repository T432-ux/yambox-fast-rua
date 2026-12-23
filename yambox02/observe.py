"""Inspect the same camera packets as the operator, on localhost or from a saved packet."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import hashlib
import http.client
import json
from pathlib import Path
import time
import zlib

import cv2
import numpy as np

from .bridge import LIMIT, TYPE, profiles, unpack
from .station import HERE, ROLES, check, for_packet


def fetch(port=18749):
    if not 1 <= port <= 65535:
        raise ValueError("Invalid local port")
    origin = f"http://127.0.0.1:{port}"
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=22)
    try:
        conn.request(
            "POST",
            "/work/yambox02/frame",
            b"{}",
            {"Content-Type": "application/json", "Origin": origin},
        )
        response = conn.getresponse()
        if response.status != 200 or response.getheader("Content-Type") != TYPE:
            raise RuntimeError(
                f"Camera feed unavailable (HTTP {response.status}). Start with --yambox02."
            )
        return response.read(LIMIT + 1)
    finally:
        conn.close()


def inflate(blob, width, height):
    codec = zlib.decompressobj()
    size = width * height * 2
    data = codec.decompress(blob, size + 1)
    if len(data) != size or not codec.eof or codec.unused_data or codec.unconsumed_tail:
        raise ValueError("Invalid Z16 payload")
    return np.frombuffer(data, dtype="<u2").reshape(height, width)


def fresh(port, previous=None):
    """Multiple viewers share one stream. Do not score a cached packet twice."""
    for attempt in range(12):
        packet = fetch(port)
        if packet != previous:
            return packet, attempt
        time.sleep(0.025)
    raise RuntimeError("No new camera packet")


@dataclass(frozen=True)
class Observation:
    rgb: np.ndarray
    z16: np.ndarray | None
    info: dict
    frame_id: str

    def depth(self):
        if self.z16 is None:
            raise ValueError("RGB preview has no depth")
        return self.z16.astype(np.float32) * self.info["scale"]

    def at(self, x, y):
        if self.z16 is None:
            raise ValueError("RGB preview has no depth")
        if (
            type(x) is not int
            or type(y) is not int
            or not (0 <= x < self.rgb.shape[1] and 0 <= y < self.rgb.shape[0])
        ):
            raise ValueError("Select a pixel in the original image")
        raw = int(self.z16[y, x])
        return raw * self.info["scale"] if raw else None


def decode(packet, calibration):
    meta, blocks = unpack(packet)
    if meta["calibration"] != calibration:
        raise ValueError("Camera calibration ID changed")
    frames = {}
    batch = hashlib.sha256(packet).hexdigest()
    for role, (jpg, depth) in blocks.items():
        if not jpg:
            continue
        c = meta["cameras"][role]
        width, height = c["width"], c["height"]
        bgr = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None or bgr.shape != (height, width, 3):
            raise ValueError("Unexpected RGB size")
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        rgb.flags.writeable = False
        z16 = None
        if depth:
            z16 = inflate(depth, width, height)
            if int(np.count_nonzero(z16)) != c["valid"]:
                raise ValueError("Invalid depth coverage")
        frames[role] = Observation(rgb, z16, c, f"{batch}:{role}")
    return meta, frames


def describe(frame):
    info = {"size": list(frame.rgb.shape[1::-1]), "id": frame.frame_id}
    if frame.z16 is not None:
        valid = frame.z16[frame.z16 != 0]
        info.update(
            valid_pct=round(100 * len(valid) / frame.z16.size, 2),
            median_m=round(float(np.median(valid) * frame.info["scale"]), 5)
            if len(valid)
            else None,
            scale_m=frame.info["scale"],
            color_n=frame.info["rgb_n"],
            depth_n=frame.info["depth_n"],
            pair_delta_ms=round(abs(frame.info["rgb_ms"] - frame.info["depth_ms"]), 3),
        )
    return info


def save(packet):
    """A private, exact wire capture. No periodic recorder and no public URL."""
    dest = HERE / "local" / "observations"
    dest.mkdir(mode=0o700, parents=True, exist_ok=True)
    name = dest / (hashlib.sha256(packet).hexdigest() + ".rgbd")
    if not name.exists():
        with name.open("xb") as out:
            out.write(packet)
    return name


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=18749)
    parser.add_argument("--frames", type=int, default=1)
    parser.add_argument("--save", action="store_true", help="Keep only the final packet locally")
    parser.add_argument("--require-depth", action="store_true")
    source = parser.add_mutually_exclusive_group()
    source.add_argument(
        "--profiles",
        action="store_true",
        help="Check factory profiles over SSH without opening streams",
    )
    source.add_argument(
        "--packet", type=Path, help="Use a local .rgbd packet without network access"
    )
    args = parser.parse_args()
    if args.profiles:
        print(json.dumps(profiles(), indent=2))
        return
    if not 1 <= args.frames <= 600 or args.packet and args.frames != 1:
        parser.error("Supply 1 to 600 live frame sets, or one offline packet")
    ident = check(for_packet(args.packet))["calibration_id"]
    elapsed, deltas, seen = [], [], {}
    complete = cached = 0
    packet = None
    cameras = {role: [] for role in ROLES}
    skew = []
    for index in range(args.frames):
        start = time.monotonic()
        if args.packet:
            packet = args.packet.read_bytes()
        else:
            packet, retries = fresh(args.port, packet)
            cached += retries
        elapsed.append((time.monotonic() - start) * 1e3)
        meta, frames = decode(packet, ident)
        if args.frames > 1 and meta["source"] == "rgbd":
            for role, obs in frames.items():
                stamp = obs.info["rgb_n"], obs.info["depth_n"]
                if role in seen and any(a <= b for a, b in zip(stamp, seen[role])):
                    raise RuntimeError(f"Repeated or stale {role} frameset")
                seen[role] = stamp
        if len(frames) == 3 and all(f.z16 is not None and f.info["valid"] for f in frames.values()):
            complete += 1
            deltas.extend(abs(f.info["rgb_ms"] - f.info["depth_ms"]) for f in frames.values())
            if all(f.info.get("clock") == "global_time" for f in frames.values()):
                skew.append(np.ptp([f.info["rgb_ms"] for f in frames.values()]))
            for role, obs in frames.items():
                z = obs.depth()
                cameras[role].append(
                    (
                        obs.info["rgb_n"],
                        obs.info["rgb_ms"],
                        np.mean(z > 0) * 100,
                        np.mean((z >= 0.07) & (z <= 0.50)) * 100,
                    )
                )
        if index + 1 < args.frames:
            time.sleep(0.18 if meta["source"] == "preview" else 0.075)
    result = {
        "calibration": ident,
        "source": meta["source"],
        "reason": meta["reason"],
        "frames": args.frames,
        "complete_rgbd": complete,
        "last": {k: describe(frames[k]) for k in ROLES if k in frames},
    }
    if not args.packet:
        result["request_ms_p50_p95"] = np.percentile(elapsed, [50, 95]).round(2).tolist()
        result["cached_retries"] = cached
    if skew:
        result["cross_camera_ms_p50_p95"] = np.percentile(skew, [50, 95]).round(3).tolist()
    if complete > 1:
        result["summary"] = {}
        for role, samples in cameras.items():
            numbers, times, coverage, ideal = np.transpose(samples)
            result["summary"][role] = {
                "camera_fps": round(float(np.ptp(numbers) * 1000 / np.ptp(times)), 2),
                "nonzero_pct_median": round(float(np.median(coverage)), 2),
                "ideal_range_pct_median": round(float(np.median(ideal)), 2),
            }
    if deltas:
        result["max_pair_delta_ms"] = round(max(deltas), 3)
    if args.save:
        result["saved"] = str(save(packet))
    print(json.dumps(result, indent=2))
    if len(frames) != 3 or (args.require_depth and complete != args.frames):
        raise SystemExit(2)


if __name__ == "__main__":
    main()
