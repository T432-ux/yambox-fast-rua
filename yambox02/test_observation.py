"""Offline tests. No SSH alias, station files, USB cameras or model needed."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import hashlib
import http.client
from http.server import ThreadingHTTPServer
import json
import struct
import sys
import threading
import unittest
from unittest.mock import patch
import zlib

import cv2
import numpy as np

from . import bridge, observe, reader
from .station import HERE, ROLES

CALIBRATION = "yambox02_test"


def sample(*, preview=False, missing=None, change=None):
    """Known holes, distinct spatial depth ramps and counter values for each camera."""
    width, height = (320, 240) if preview else (640, 480)
    y, x = np.indices((height, width), dtype=np.uint16)
    payload = []
    info = {
        "calibration": CALIBRATION,
        "time_ns": 1234567890123000000,
        "source": "preview" if preview else "rgbd",
        "reason": "teleop" if preview else "",
        "cameras": {},
    }
    for i, role in enumerate(ROLES):
        if role == missing:
            info["cameras"][role] = {"error": "frame_lost", "jpeg": 0, "z16": 0}
            continue
        image = np.stack([x % 256, y % 256, np.full_like(x, 80 * i)], axis=-1).astype(np.uint8)
        ok, data = cv2.imencode(".jpg", image)
        assert ok
        meta = {"width": width, "height": height, "jpeg": data.size, "z16": 0}
        payload.append(data.tobytes())
        if not preview:
            depth = (1000 + 2800 * i + x + y).astype("<u2")
            depth[0:10, 0:10] = 0
            blob = zlib.compress(depth.tobytes(), 1)
            meta.update(
                scale=0.0001,
                z16=len(blob),
                aligned=True,
                valid=int(np.count_nonzero(depth)),
                rgb_ms=100.0,
                depth_ms=100.3,
                rgb_n=31 + i,
                depth_n=35 + i,
                K=[[390, 0, 320], [0, 390, 240], [0, 0, 1]],
                model="inverse_brown_conrady",
                distortion=[0] * 5,
            )
            payload.append(blob)
        info["cameras"][role] = meta
    if change:
        change(info)
    header = json.dumps(info).encode()
    return struct.pack("!I", len(header)) + header + b"".join(payload)


class Packets(unittest.TestCase):
    def test_shared_cache_not_counted_twice(self):
        with patch.object(observe, "fetch", side_effect=[b"first", b"first", b"second"]):
            self.assertEqual(observe.fresh(18749, b"first"), (b"second", 2))
        with (
            patch.object(observe, "fetch", return_value=b"first"),
            patch.object(observe.time, "sleep"),
        ):
            with self.assertRaises(RuntimeError):
                observe.fresh(18749, b"first")

    def test_role_depth_scale_and_identity(self):
        packet = sample()
        _, frames = observe.decode(packet, CALIBRATION)
        for i, role in enumerate(ROLES):
            f = frames[role]
            self.assertEqual(f.rgb.shape, (480, 640, 3))
            self.assertEqual(f.frame_id, hashlib.sha256(packet).hexdigest() + ":" + role)
            self.assertAlmostEqual(f.at(570, 438), (1000 + 2800 * i + 570 + 438) * 0.0001)
            self.assertIsNone(f.at(3, 5))
            self.assertEqual(f.depth().dtype, np.float32)
            for xy in ((-1, 4), (3, 480), (640, 20), (True, 0), (31.6, 30)):
                with self.assertRaises(ValueError):
                    f.at(*xy)
            with self.assertRaises(ValueError):
                f.z16[0, 0] = 1

    def test_missing_view_is_not_replaced(self):
        m, frames = observe.decode(sample(missing="left"), CALIBRATION)
        self.assertEqual(set(frames), {"top", "right"})
        self.assertEqual(m["cameras"]["left"]["error"], "frame_lost")

    def test_preview_never_offers_metric_depth(self):
        packet = sample(preview=True)
        m, frames = observe.decode(packet, CALIBRATION)
        self.assertEqual(m["reason"], "teleop")
        for f in frames.values():
            self.assertEqual(f.rgb.shape, (240, 320, 3))
            self.assertIsNone(f.z16)
            with self.assertRaises(ValueError):
                f.at(1, 2)
            with self.assertRaises(ValueError):
                f.depth()

    def test_corruption_and_mixed_profiles(self):
        packet = sample()
        for bad in (b"", packet[:-1], packet + b"x", b"\xff" * 4 + packet):
            with self.assertRaises(ValueError):
                bridge.unpack(bad)
        with self.assertRaises(ValueError):
            observe.decode(packet, CALIBRATION + "_changed")
        for invalid in (
            {"scale": 0},
            {"valid": 0},
            {"aligned": False},
            {"rgb_ms": 11},
            {"jpeg": -1},
            {"width": 320},
            {"z16": 0},
        ):
            bad = sample(change=lambda obj: obj["cameras"]["left"].update(invalid))
            with self.assertRaises(ValueError):
                observe.decode(bad, CALIBRATION)

    def test_depth_payload_rejects_trailing_data_and_bombs(self):
        raw = zlib.compress(b"\0" * 32)
        for invalid in (raw + raw, raw[:-1], zlib.compress(b"\0" * 4096)):
            with self.assertRaises(ValueError):
                observe.inflate(invalid, 4, 4)


class Ownership(unittest.TestCase):
    def test_conservative_station_states(self):
        free = dict(
            live=False,
            hardware_transition=False,
            cameras_connected=False,
            hardware_connected=False,
            recording=False,
            teleop_running=False,
            deploying=False,
            deploy_recording=False,
            recording_busy=False,
        )
        self.assertEqual(reader.busy(free), "")
        for key in free:
            self.assertTrue(reader.busy({**free, key: True}))
        self.assertTrue(reader.busy({}))
        self.assertTrue(reader.busy({**free, "hardware_error": "busy"}))

    def test_teleop_has_priority_over_depth_and_never_touches_usb(self):
        roster = {r: {"source_name": "camera_" + r} for r in ROLES}
        names = {"camera_top", "camera_right"}
        with (
            ThreadPoolExecutor(3) as pool,
            patch.object(reader, "station_state", return_value=("teleop", names)),
            patch.object(reader, "occupied", side_effect=AssertionError),
            patch.object(reader, "Camera", side_effect=AssertionError),
            patch.object(reader, "get", return_value=b"\xff\xd8\xff\xd9") as get,
        ):
            source = reader.Source(roster, pool)
            m, _ = source.pull()
            self.assertEqual(m["source"], "preview")
            self.assertEqual(m["cameras"]["left"]["jpeg"], 0)
            self.assertEqual(
                {c.args[0] for c in get.call_args_list},
                {f"cameras/{name}/preview.jpg" for name in names},
            )
            self.assertFalse(any(c["z16"] for c in m["cameras"].values()))

    def test_other_holder_is_not_preempted(self):
        with (
            ThreadPoolExecutor(3) as pool,
            patch.object(reader, "station_state", return_value=("", set())),
            patch.object(reader, "occupied", return_value=True),
            patch.object(reader, "Camera", side_effect=AssertionError),
        ):
            source = reader.Source({r: {"source_name": r} for r in ROLES}, pool)
            m, _ = source.pull()
            self.assertEqual(m["reason"], "other_owner")
            self.assertTrue(all(c["jpeg"] == 0 for c in m["cameras"].values()))

    def test_stale_shared_preview_is_removed_and_recovers(self):
        roster = {r: {"source_name": r} for r in ROLES}
        with (
            ThreadPoolExecutor(3) as pool,
            patch.object(reader, "station_state", return_value=("teleop", set(ROLES))),
            patch.object(reader, "get", return_value=b"\xff\xd8old\xff\xd9") as get,
            patch.object(reader.time, "monotonic", return_value=5.0) as clock,
        ):
            source = reader.Source(roster, pool)
            self.assertTrue(all(c["jpeg"] for c in source.pull()[0]["cameras"].values()))
            clock.return_value = 8.0
            stale = source.pull()[0]["cameras"].values()
            self.assertTrue(all(c["error"] == "stale_preview" and not c["jpeg"] for c in stale))
            get.return_value = b"\xff\xd8new\xff\xd9"
            self.assertTrue(all(c["jpeg"] for c in source.pull()[0]["cameras"].values()))

    def test_releases_camera_when_original_station_takes_priority(self):
        from unittest.mock import Mock

        with ThreadPoolExecutor(3) as pool, patch.object(
            reader, "station_state", return_value=("recording", set())
        ):
            source = reader.Source({}, pool)
            cameras = [Mock() for _ in ROLES]
            source.direct = dict(zip(ROLES, cameras))
            source.update()
            self.assertFalse(source.direct)
            self.assertEqual(source.reason, "recording")
            for camera in cameras:
                camera.pipe.stop.assert_called_once_with()


class FixtureFeed:
    ident = CALIBRATION

    def __init__(self, packet):
        self.packet, self.calls = packet, 0

    def frame(self):
        self.calls += 1
        return self.packet

    def close(self):
        pass


@contextmanager
def offline_server(feed):
    path = str(HERE.parent / "scripts/rua_board")
    sys.path.insert(0, path)
    try:
        from serve import Board, Handler

        board = Board()
    finally:
        sys.path.remove(path)
    board.feed = feed
    with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
        server.board = board
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            yield server
        finally:
            server.shutdown()
            thread.join()
            board.close()


class BoardAccess(unittest.TestCase):
    def test_fixed_read_only_endpoint(self):
        feed = FixtureFeed(sample())
        with offline_server(feed) as server:
            port = server.server_port
            url = "/work/yambox02/frame"
            origin = f"http://127.0.0.1:{port}"

            def request(method="POST", path=url, body=b"{}", base=origin):
                conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
                try:
                    conn.request(
                        method, path, body, {"Origin": base, "Content-Type": "application/json"}
                    )
                    response = conn.getresponse()
                    data = response.read()
                    return response.status, response.getheader("Cache-Control"), data
                finally:
                    conn.close()

            self.assertEqual(request("GET")[0], 404)
            self.assertEqual(request("HEAD")[0], 404)
            self.assertEqual(request(base="https://other.invalid")[0], 403)
            self.assertEqual(request(body=b'{"host":"other"}')[0], 400)
            self.assertEqual(request(path=url + "?host=other")[0], 400)
            for op in ("move", "home", "camera", "start-teleop", "reset"):
                self.assertEqual(request(path=f"/work/yambox02/{op}")[0], 404)
            self.assertEqual(feed.calls, 0)
            self.assertEqual(request(), (200, "no-store", feed.packet))
            self.assertEqual(observe.fetch(port), feed.packet)
            server.board.feed = None
            self.assertEqual(request()[0], 404)
            self.assertEqual(feed.calls, 2)


if __name__ == "__main__":
    unittest.main()
