"""Replay saved plans in a temporary offline workspace. No robot process is started."""

import argparse
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "examples"
SRC = ROOT / "yambox02" / "research"
CASES = "soft relax mismatch slip success empty look preclose grip proof high clear".split()
MOCK = ("steady_mock", "fast_control", "trajectory_session", "steady_pick")
PATHS = (
    "geometry_dev",
    "ik_dev",
    "clearance_dev",
    "scene_geometry",
    "target_dev",
    "survey2",
    "predict",
    "arc2",
    "dryplant",
    "moved_pick",
    "route9",
    "fast_fit",
    "fast_route_check",
)
TRIALS = {
    "right": ("right-rl3", "r1-feedback", "survey-1797849380.log"),
    "left": ("left-rl1", "left-plan-01", "survey-1797849830.log"),
}


def replay(where, arm, geometry):
    package = where / "yambox02"
    local = package / "local"
    local.mkdir(parents=True)
    plan, source, survey = TRIALS[arm]
    for module in PATHS if geometry else MOCK:
        shutil.copyfile(SRC / (module + ".py"), local / (module + ".py"))
    env = dict(
        os.environ,
        OPENBLAS_NUM_THREADS="1",
        OMP_NUM_THREADS="1",
        PYTHONPATH=str(where),
        PYTHONDONTWRITEBYTECODE="1",
        PYTHONOPTIMIZE="0",
    )
    if geometry:
        for module in ("__init__", "station", "bridge", "observe", "fast_rua", "decision"):
            name = module + ".py"
            shutil.copyfile(ROOT / "yambox02" / name, package / name)
        offline = package / "station"
        offline.mkdir()
        (offline / "yambox02_offline").symlink_to(DATA / "station", target_is_directory=True)
        (offline / "CURRENT").write_text("yambox02_offline\n")
        (local / "dynamic").symlink_to(DATA / "dynamic", target_is_directory=True)
        (local / "fast-trial").mkdir()
        (local / "fast-trial" / "session").write_text(str(DATA / "decisions"))
        shutil.copyfile(DATA / "station-client.json", local / "station-client.json")
        for name in ("survey-1797842130.log", "survey-1797846475.log", survey):
            shutil.copyfile(DATA / "surveys" / name, local / name)
        args = ["fast_route_check.py", source, survey]
    else:
        shutil.copyfile(DATA / "plans" / (plan + ".json"), local / (plan + ".json"))
        args = ["steady_mock.py", plan, *CASES]
    print(f"{plan} · {'geometry' if geometry else 'mock feedback'}", flush=True)
    subprocess.run([sys.executable, "-B", *args], cwd=local, env=env, check=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm", choices=["left", "right", "both"], default="both")
    parser.add_argument("--geometry", action="store_true", help="Run CAD and dynamics checks")
    args = parser.parse_args()
    for side in TRIALS if args.arm == "both" else [args.arm]:
        with tempfile.TemporaryDirectory(prefix="yam-replay-") as path:
            replay(Path(path), side, args.geometry)
