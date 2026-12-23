"""Verify saved proposals and feedback without contacting the station or inference server."""

import hashlib
import json
import unittest
from dataclasses import asdict
from pathlib import Path

from .decision import POLICIES, messages, parse_proposal
from .fast_rua import REVISION, UPSTREAM, Observations, transform
from .observe import decode
from .station import check, for_packet, sha

DATA = Path(__file__).resolve().parents[1] / "examples"


def read(path):
    return json.loads(path.read_bytes())


def call(code):
    return [{"function": {"name": "python", "arguments": json.dumps({"code": code})}}]


class Replay(unittest.TestCase):
    def test_literal_proposals_only(self):
        self.assertEqual(parse_proposal(call("robot.verify(2)")).count, 2)
        self.assertEqual(parse_proposal([{"function": {"name": "finish"}}]).action, "abstain")
        for code in (
            "robot.pickup_plan('right', (640,0), (20,20), True)",
            "robot.pickup_plan('left', (1,480), (20,20), True)",
            "robot.pickup_plan('left', (True,0), (20,20), True)",
            "robot.pickup_plan('left', (0,1), (20,20), False)",
            "robot.pickup_plan('left', (0,1), (20,20), True, arm='right')",
            "robot.verify(False)",
            "robot.verify(1 + 1)",
            "robot.move(1)",
            "robot.verify(__import__('sys').exit())",
            "open('test.txt', 'w')",
        ):
            with self.subTest(code=code), self.assertRaises(ValueError):
                parse_proposal(call(code))
        with self.assertRaises(ValueError):
            parse_proposal(call("robot.verify(2)") * 2)

    def test_assets_and_packets(self):
        info = check(DATA / "station")
        self.assertEqual(transform(DATA / "station", info).shape, (4, 4))
        files = list(DATA.rglob("*.rgbd"))
        self.assertGreaterEqual(len(files), 82)
        for path in files:
            with self.subTest(packet=path.relative_to(DATA)):
                _, frames = decode(path.read_bytes(), info["calibration_id"])
                self.assertEqual(set(frames), {"left", "right", "top"})
                self.assertTrue(all(obs.z16 is not None for obs in frames.values()))

    def test_model_inputs_and_replies(self):
        index = read(DATA / "inputs.json")
        self.assertEqual(len(index), 10)
        for key, rel in index.items():
            with self.subTest(key=key):
                record = read(DATA / "decisions" / (key + ".json"))
                self.assertEqual(sha(DATA / rel), record["packet_sha256"])
                self.assertEqual(record["model"], POLICIES["rl"][0])
                self.assertEqual(record["harness"], REVISION)
                self.assertIs(record["motion_sent"], False)
                proposal = parse_proposal(record["calls"])
                if "rejected" in record:
                    # One early reply used print(...). Keep the old rejection in the evidence.
                    self.assertEqual(key, "replay-original")
                    self.assertNotIn("proposal", record)
                else:
                    self.assertEqual(json.loads(json.dumps(asdict(proposal))), record["proposal"])

    @unittest.skipUnless((UPSTREAM / ".git").exists(), "Initialize the Fast-RUA submodule first")
    def test_original_model_views(self):
        for key, relative in read(DATA / "inputs.json").items():
            with self.subTest(key=key):
                packet = DATA / relative
                record = read(DATA / "decisions" / (key + ".json"))
                obs = Observations(packet.read_bytes(), folder=for_packet(packet))
                conv = messages(obs, record["task"], record["feedback"])
                regenerated = [
                    {"caption": pic.caption, "sha256": hashlib.sha256(pic.data).hexdigest()}
                    for pic in conv.pictures.values()
                ]
                self.assertEqual(regenerated, record["pictures"])

    def test_plan_and_motor_receipts(self):
        decisions = {sha(f): f for f in (DATA / "decisions").glob("*.json")}
        task = DATA / "task"
        for path in (DATA / "plans").glob("*.json"):
            plan = read(path)
            for history in plan["history"].values():
                self.assertEqual(sha(task / history["log"]), history["sha"])
            if "proposal_sha" not in plan:
                continue
            self.assertEqual(read(decisions[plan["proposal_sha"]])["proposal"], plan["proposal"])
            self.assertIn(plan["vision_goal"]["decision_sha"], decisions)
            if plan["name"] == "left-rl1":
                # No complete local execution log was recovered after the protective stop.
                continue
            rows = [
                json.loads(line[4:])
                for line in (task / path.with_suffix(".log").name).read_text().splitlines()
                if line.startswith("YAM ")
            ]
            events = {row["phase"]: row for row in rows}
            self.assertEqual(events["layout_checked"]["proposal"], plan["proposal_sha"])
            self.assertEqual(events["disabled"]["acknowledged"], 7)
            self.assertEqual(rows[-1]["phase"], "parked_disabled")
            held = plan["name"] == "right-rl3"
            self.assertEqual(events["transfer"]["with_evidence"], held)
            if held:
                self.assertTrue(events["small_lift"]["attached"])
                self.assertTrue(events["at_bowl"]["object_visible"])


if __name__ == "__main__":
    unittest.main()
