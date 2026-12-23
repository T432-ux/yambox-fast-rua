"""Read-only Fast-RUA camera adapter. No host, motion controller or code execution."""

from __future__ import annotations

import argparse
from functools import lru_cache
import json
from pathlib import Path
import subprocess
import sys
from xml.etree import ElementTree as ET

import cv2
import numpy as np
import pyrealsense2 as rs
from scipy.spatial.transform import Rotation

from .bridge import profiles
from .observe import decode, fetch
from .station import HERE, check, current, for_packet

REVISION = "76cde4285fe89b47512dc12028fde914704b1dfa"
UPSTREAM = HERE.parent / "third_party/Fast-RUA"
if not (UPSTREAM / ".git").exists():
    UPSTREAM = HERE / "local/Fast-RUA"
CAMS = {"head": "top", "left_wrist": "left", "right_wrist": "right"}


@lru_cache(maxsize=1)
def harness():
    def git(*args):
        return subprocess.check_output(["git", "-C", str(UPSTREAM), *args], text=True).strip()

    if git("rev-parse", "HEAD") != REVISION or git(
        "status", "--porcelain", "--", "harness/src/rua_harness"
    ):
        raise ValueError("Prepare the pinned, unmodified Fast-RUA harness")
    src = UPSTREAM / "harness/src"
    sys.path.insert(0, str(src))
    try:
        from rua_harness.vision.cameras import Camera
        from rua_harness.vision.rgbd import DepthView, spot

        for item in (Camera, DepthView, spot):
            if not Path(sys.modules[item.__module__].__file__).resolve().is_relative_to(src):
                raise ValueError("Unexpected Fast-RUA installation")
    finally:
        sys.path.pop(0)
    return Camera, DepthView, spot


def transform(folder, info):
    """Cross-check fixed URDF joints against the calibration optimizer's matrices."""
    source = json.loads((folder / "source_calibration.json").read_bytes())
    top = next(c for c in info["cameras"] if c["role"] == "top")
    if (
        info["root_frame"] != "left_base"
        or top["extrinsics_status"] != "calibrated"
        or top["optical_frame"] != "top_camera"
        or top["serial"] != source["camera"]["serial"]
        or info["units"] != {"length": "m", "angle": "rad"}
    ):
        raise ValueError("No calibrated top optical frame")
    urdf = ET.parse(folder / "robot.urdf").getroot()

    def fixed(name, child):
        joint = urdf.find(f"joint[@name='{name}']")
        if (
            joint is None
            or joint.get("type") != "fixed"
            or joint.find("parent").get("link") != "left_base"
            or joint.find("child").get("link") != child
        ):
            raise ValueError("Wrong coordinate chain")
        origin = joint.find("origin")
        out = np.eye(4)
        out[:3, :3] = Rotation.from_euler(
            "xyz", list(map(float, origin.get("rpy").split()))
        ).as_matrix()
        out[:3, 3] = list(map(float, origin.get("xyz").split()))
        return out

    top_pose = fixed("top_camera_joint", "top_camera")
    base = fixed("right_base_joint", "right_base")
    for key, value in (
        ("T_left_base_camera", top_pose),
        ("T_left_base_right_base", base),
        ("T_right_base_camera", np.linalg.inv(base) @ top_pose),
    ):
        if not np.allclose(value, source["transforms"][key]["matrix"], atol=1e-8, rtol=0):
            raise ValueError("Mismatched URDF frame " + key)
    return top_pose


def sdk(info):
    intr = rs.intrinsics()
    intr.width, intr.height = info["width"], info["height"]
    k = np.asarray(info["K"], float)
    if (intr.width, intr.height) != (640, 480) or k.shape != (3, 3) or not np.isfinite(k).all():
        raise ValueError("Unexpected stream calibration")
    intr.fx, intr.fy = k[0, 0], k[1, 1]
    intr.ppx, intr.ppy = k[0, 2], k[1, 2]
    if not (
        intr.fx > 0
        and intr.fy > 0
        and info["model"] == "inverse_brown_conrady"
        and len(info["distortion"]) == 5
        and np.isfinite(info["distortion"]).all()
    ):
        raise ValueError("Unsupported D405 projection")
    intr.model = rs.distortion.inverse_brown_conrady
    intr.coeffs = info["distortion"]
    return intr


@lru_cache(maxsize=6)
def rectification(key):
    """Pinhole destination pixel -> distorted color pixel. Both images use this same map."""
    i = sdk(json.loads(key))
    xs = [(x - i.ppx) / i.fx for x in range(i.width)]
    ys = [(y - i.ppy) / i.fy for y in range(i.height)]
    project = rs.rs2_project_point_to_pixel
    return np.asarray([project(i, (x, y, 1.0)) for y in ys for x in xs], np.float32).reshape(
        i.height, i.width, 2
    )


def mapping(info):
    return rectification(
        json.dumps({k: info[k] for k in ("width", "height", "K", "model", "distortion")})
    )


class Observations:
    """A single immutable observation set. Wrist data never implies a base-frame pose."""

    def __init__(self, packet, *, folder=None):
        folder = current() if folder is None else folder
        config = check(folder)
        meta, raw = decode(packet, config["calibration_id"])
        if meta["source"] != "rgbd" or set(raw) != set(CAMS.values()):
            raise ValueError(
                "Three paired RGB-D streams are required. Shared RGB cannot provide geometry."
            )
        Camera, DepthView, self._spot = harness()
        self._head = transform(folder, config)
        self._views = {}
        self._intrinsics = {}
        for name, role in CAMS.items():
            obs = raw[role]
            if not obs.info["valid"]:
                raise ValueError(f"{role} has no valid depth")
            grid = mapping(obs.info)
            self._intrinsics[name] = sdk(obs.info)
            rgb = cv2.remap(obs.rgb, grid, None, cv2.INTER_LINEAR)
            # Never average depths across object boundaries or fill invalid zeros.
            z = cv2.remap(obs.depth(), grid, None, cv2.INTER_NEAREST)
            z[z == 0] = np.nan
            pose = self._head if name == "head" else np.eye(4)
            cam = Camera.from_cv(name, obs.info["K"], pose, z.shape[1], z.shape[0])
            self._views[name] = DepthView(
                name, rgb, z, cam, np.zeros_like(z, bool), frame_id=obs.frame_id
            )

    def image(self, cam="head"):
        return self._views[cam].image.copy()

    def depth(self, cam="head"):
        return self._views[cam].depth.copy()

    def look(self, cams="head"):
        names = list(CAMS) if cams == "all" else [cams] if isinstance(cams, str) else cams
        return {name: self.image(name) for name in names}

    def camera(self, cam="head"):
        view = self._views[cam]
        return {
            "K": view.camera.k.tolist(),
            "frame_id": view.frame_id,
            "rectified": True,
            "frame": "left_base" if cam == "head" else cam + "_optical",
            "T_base_camera_cv": self._head.tolist() if cam == "head" else None,
            "robot_mask_available": False,
            "motion_enabled": False,
        }

    def to_world(self, cam, xy):
        if cam != "head":
            raise ValueError("Wrist extrinsics and synchronized flange pose required")
        x, y = xy
        view = self._views[cam]
        if not (
            type(x) is int
            and type(y) is int
            and 0 <= x < view.camera.width
            and 0 <= y < view.camera.height
            and view.valid()[y, x]
        ):
            raise ValueError("Select a valid pixel on the rectified image")
        result = self._spot({cam: view}, cam, xy)
        distance = view.depth_at(xy)
        if distance is not None and not 70 <= round(distance * 1000, 1) <= 500:
            result.warning = "Outside the D405 ideal range (70–500 mm). Observation only."
        return result

    def from_raw(self, cam, xy):
        """Map an operator click on the source RGB to the harness's rectified image.

        Returned indices need not have valid depth. A different source pixel can
        also map to the same rectified sample, especially near the image edges.
        """
        x, y = xy
        i = self._intrinsics[cam]
        if not (type(x) is int and type(y) is int and 0 <= x < i.width and 0 <= y < i.height):
            raise ValueError("Pixel outside the source image")
        u, v, _ = rs.rs2_deproject_pixel_to_point(i, [x, y], 1.0)
        px, py = round(u * i.fx + i.ppx), round(v * i.fy + i.ppy)
        if not (0 <= px < i.width and 0 <= py < i.height):
            raise ValueError("Pixel outside the rectified image")
        return px, py

    def to_pixel(self, xyz, cam="head"):
        if cam != "head":
            raise ValueError("Wrist extrinsics and synchronized flange pose required")
        return self._views[cam].camera.pixel(xyz)


def check_geometry(factory):
    """Numerical convention check against the SDK. This is not a ruler test."""
    folder = current()
    config = check(folder)
    if factory["calibration"] != config["calibration_id"]:
        raise ValueError("Station changed")
    Camera, _, _ = harness()
    top = transform(folder, config)
    result = {}
    for name, role in CAMS.items():
        spec = factory["cameras"][role]["rgb"]
        sensor, grid = sdk(spec), mapping(spec)
        pose = top if role == "top" else np.eye(4)
        cam = Camera.from_cv(name, spec["K"], pose, sensor.width, sensor.height)
        samples = [(x, y) for y in range(0, 480, 20) for x in range(0, 640, 20)]
        rays = np.array(
            [rs.rs2_deproject_pixel_to_point(sensor, grid[y, x].tolist(), 1.0) for x, y in samples]
        )
        projected, _ = cam.project(rays @ pose[:3, :3].T + pose[:3, 3])
        error = np.linalg.norm(projected - samples, axis=1)
        if not np.isfinite(error).all() or error.max() > 0.01:
            raise ValueError("Projection mismatch: " + name)
        result[name] = {
            "pixels": len(samples),
            "roundtrip_max_px": float(error.max()),
            "frame": "left_base" if role == "top" else name + "_optical",
        }
    return result


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--port", type=int, default=18749)
    modes = cli.add_mutually_exclusive_group()
    modes.add_argument("--packet", type=Path, help="Local snapshot instead of a live board")
    modes.add_argument(
        "--profiles", action="store_true", help="Read factory profiles over SSH, no streaming"
    )
    args = cli.parse_args()
    if args.profiles:
        print(json.dumps(check_geometry(profiles()), indent=2))
        return
    robot = Observations(
        args.packet.read_bytes() if args.packet else fetch(args.port), folder=for_packet(args.packet)
    )
    summary = {
        name: {
            "valid": int(np.isfinite(robot.depth(name)).sum()),
            "frame_id": robot.camera(name)["frame_id"],
        }
        for name in CAMS
    }
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
