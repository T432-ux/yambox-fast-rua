"""Import only the active YAM Box 02 calibration, model and mesh dependencies."""

from __future__ import annotations

import hashlib
import io
import json
from pathlib import Path
import re
import subprocess
import tarfile
import tempfile
from xml.etree import ElementTree as ET

HERE = Path(__file__).resolve().parent
STATION = HERE / "station"
ROLES = ("top", "left", "right")
SSH = (
    "ssh",
    "-T",
    "-oBatchMode=yes",
    "-oStrictHostKeyChecking=yes",
    "-oForwardAgent=no",
    "-oClearAllForwardings=yes",
    "-oConnectTimeout=6",
    "-oServerAliveInterval=3",
    "-oServerAliveCountMax=2",
    "yambox02",
)
ASSETS = {
    *(
        "arm/yam/v1/assets/" + n + ".stl"
        for n in (
            "base",
            "link1",
            "link2",
            "link3",
            "link4",
            "link5",
            "gripper",
            "tip_left",
            "tip_right",
        )
    ),
    "station/assets/d405_wrist_linear_4310.stl",
    "station/assets/decxin_top.stl",
}
FILES = ASSETS | {
    "robot.urdf",
    "calibration.json",
    "yambox.urdf",
    "source_calibration.json",
    "i2rt-LICENSE",
}

# Executed in memory over the existing SSH alias. No remote files or settings are changed.
_EXPORT = """
import hashlib, io, json, re, socket, sys, tarfile
from pathlib import Path
if socket.gethostname().split('.')[0] != 'yambox02':
    raise ValueError('wrong station')
base = Path.home() / '.local/share/yam-abc-reproduce'
active = (base / 'calibrations/active').resolve(strict=True)
if active.parent != base / 'calibrations' or not re.fullmatch(r'yambox02_[a-zA-Z0-9_]+', active.name):
    raise ValueError('unexpected calibration path')
run = base / 'calibration-runs' / active.name
models = Path.home() / 'workspace/yam-abc-reproduce/third_party/i2rt'
files = {
    'robot.urdf': active / 'robot.urdf', 'calibration.json': active / 'calibration.json',
    'yambox.urdf': run / 'yambox.urdf', 'source_calibration.json': run / 'calibration.json',
    'i2rt-LICENSE': models / 'LICENSE',
}
for name in ASSETS:
    files[name] = models / 'i2rt/robot_models' / name
hashes = {}
with tarfile.open(mode='w|gz', fileobj=sys.stdout.buffer) as out:
    for name, path in sorted(files.items()):
        if not path.is_file() or path.is_symlink() or path.stat().st_size > 16_000_000:
            raise ValueError('missing or invalid station asset: '+name)
        blob = path.read_bytes()
        hashes[name] = hashlib.sha256(blob).hexdigest()
        info = tarfile.TarInfo(name)
        info.size = len(blob)
        out.addfile(info, io.BytesIO(blob))
    info = tarfile.TarInfo('sha256.json')
    blob = json.dumps(hashes, indent=2, sort_keys=True).encode()
    info.size = len(blob)
    out.addfile(info, io.BytesIO(blob))
"""


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check(root):
    hashes = json.loads((root / "sha256.json").read_bytes())
    if set(hashes) != FILES or any(sha(root / f) != hashes[f] for f in FILES):
        raise ValueError("Station content does not match manifest")
    info = json.loads((root / "calibration.json").read_bytes())
    if info.get("station_id") != "yambox02" or not re.fullmatch(
        r"yambox02_[A-Za-z0-9_]+", info["calibration_id"]
    ):
        raise ValueError("Wrong station")
    for key, name in (
        ("urdf_sha256", "robot.urdf"),
        ("source_urdf_sha256", "yambox.urdf"),
        ("source_calibration_sha256", "source_calibration.json"),
    ):
        if info[key] != hashes[name]:
            raise ValueError("Wrong calibration for " + name)
    cams = info["cameras"]
    if (
        sorted(c["role"] for c in cams) != sorted(ROLES)
        or len({c["serial"] for c in cams}) != 3
        or any(
            not re.fullmatch(r"[0-9]{12}", c["serial"])
            or c["source_name"] != "camera_" + c["serial"]
            for c in cams
        )
    ):
        raise ValueError("Incomplete camera roster")
    simple, full = [ET.parse(root / name).getroot() for name in ("robot.urdf", "yambox.urdf")]
    if {n.get("filename") for n in full.iter("mesh")} != ASSETS:
        raise ValueError("Unexpected mesh reference")

    def joints(xml):
        return {
            j.get("name"): (j.get("type"), [(n.tag, n.attrib) for n in j])
            for j in xml.findall("joint")
        }

    if joints(simple) != joints(full) or len(joints(simple)) != 20:
        raise ValueError("URDF joint chains differ")
    return info


def current():
    ident = (STATION / "CURRENT").read_text().strip()
    if not re.fullmatch(r"yambox02_[A-Za-z0-9_]+", ident):
        raise ValueError("Invalid station identifier")
    return STATION / ident


def for_packet(packet):
    """Only files in the offline examples tree may use the example calibration."""
    examples = HERE.parent / "examples"
    if packet is not None and packet.resolve().is_relative_to(examples.resolve()):
        return examples / "station"
    return current()


def install(raw):
    STATION.mkdir(mode=0o700, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=STATION) as tmp:
        folder = Path(tmp) / "assets"
        folder.mkdir()
        seen = set()
        with tarfile.open(fileobj=io.BytesIO(raw), mode="r:gz") as archive:
            for item in archive:
                if (
                    item.name not in FILES | {"sha256.json"}
                    or item.name in seen
                    or not item.isfile()
                    or not 0 < item.size <= 16_000_000
                ):
                    raise ValueError("Invalid station archive")
                seen.add(item.name)
                dest = folder / item.name
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.write_bytes(archive.extractfile(item).read())
        info = check(folder)
        ident = info["calibration_id"]
        target = STATION / ident
        if target.exists():
            check(target)
            if sha(target / "sha256.json") != sha(folder / "sha256.json"):
                raise ValueError("Different contents for the same calibration ID")
        else:
            folder.rename(target)
        pointer = Path(tmp) / "CURRENT"
        pointer.write_text(ident + "\n")
        pointer.replace(STATION / "CURRENT")
    return target


def sync():
    script = "ASSETS = " + repr(sorted(ASSETS)) + "\n" + _EXPORT
    raw = subprocess.check_output([*SSH, "python3 -I -B -"], input=script.encode(), timeout=90)
    return install(raw)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Offline verification only")
    directory = current() if parser.parse_args().check else sync()
    config = check(directory)
    print(directory, "verified", len(FILES), "files")
    for camera in config["cameras"]:
        print(camera["role"], camera["extrinsics_status"])
