"""One Fast-RUA proposal on a saved observation. No actuator or generated-code runtime."""

from __future__ import annotations

import argparse
import ast
from dataclasses import dataclass, asdict
import hashlib
import json
import os
from pathlib import Path
import time

from .fast_rua import CAMS, REVISION, Observations, harness
from .station import for_packet

POLICIES = {
    "rl": ("Haodong082399/Fast-RUA-27B-RL", "rua-qwen38-27b", 18747),
    "real": ("Haodong082399/Fast-RUA-27B-Real", "fast-rua-27b-real", 18759),
}
INSTRUCTION = "先用右手把右边的面包放到碗里然后复位右手，再用左手把左边面包放到碗里然后复位左手。复位指回到各自本次开始时的关节位置和夹爪开度。"
SYSTEM = """You are Fast-RUA controlling a dual-arm YAM Box. Observe and decide the next single action.
You get a fresh set of three RGB cameras and a gridded detail of the head view. The head view
is 640x480. The grid uses the original head pixel coordinates, x right, y down. Each wrist
has a different viewpoint. Read the scene and the user's instruction. Use the python tool
with exactly one literal call to the local proposal API. No imports, assignments or commentary.
robot.pickup_plan(arm, object_xy, destination_xy, restore=True) proposes picking a visible
item using arm ('right' or 'left'), placing it at a destination and returning to the arm's
initial measured pose and opening. Use pixel tuples (x, y) of integers in the original head
view, inside the item and at the center of the destination receptacle. Do not use 0-1000
coordinates. The local skill fits depth and geometry, checks feasibility, and monitors
contact and lift. Do not pick something already in the destination. Propose only ONE arm.
If the whole task is already satisfied, call robot.verify(number_of_items_in_bowl).
If uncertain or there is no permitted move, use the finish tool with status stuck.
You cannot command joints. An accepted proposal needs independent validation before execution."""


@dataclass(frozen=True)
class Proposal:
    action: str
    arm: str | None = None
    object_xy: tuple[int, int] | None = None
    destination_xy: tuple[int, int] | None = None
    restore: bool | None = None
    count: int | None = None


def _pixel(value):
    if not isinstance(value, (tuple, list)) or len(value) != 2 or any(
        type(v) is not int or not 0 <= v < limit for v, limit in zip(value, (640, 480))
    ):
        raise ValueError("Expected two integer head pixels in range")
    return tuple(value)


def parse_proposal(calls):
    """Only read a literal declaration. No generated Python is ever evaluated."""
    if not isinstance(calls, list) or len(calls) != 1:
        raise ValueError("Expected exactly one tool call")
    fn = calls[0]["function"]
    if fn["name"] == "finish":
        return Proposal("abstain")
    if fn["name"] != "python" or not isinstance(fn["arguments"], str) or len(fn["arguments"]) > 2048:
        raise ValueError("Unexpected tool or argument length")
    params = json.loads(fn["arguments"])
    if not isinstance(params, dict) or set(params) != {"code"} or not isinstance(params["code"], str):
        raise ValueError("Expected a code string")
    node = ast.parse(params["code"].strip(), mode="eval").body
    # Upstream policies often echo the proposal. Strip one literal print wrapper.
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
            and node.func.id == "print" and len(node.args) == 1 and not node.keywords):
        node = node.args[0]
    if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
            and isinstance(node.func.value, ast.Name) and node.func.value.id == "robot"):
        raise ValueError("Only one direct robot proposal is allowed")

    def literal(v):
        if isinstance(v, ast.Constant) and type(v.value) in (int, str, bool):
            return v.value
        if isinstance(v, (ast.Tuple, ast.List)) and len(v.elts) == 2:
            return tuple(literal(e) for e in v.elts)
        raise ValueError("Only scalar and pair literals allowed")

    if node.func.attr == "verify" and len(node.args) == 1 and not node.keywords:
        count = literal(node.args[0])
        if type(count) is int and 0 <= count <= 32:
            return Proposal("verify", count=count)
        raise ValueError("Invalid count")
    fields = ("arm", "object_xy", "destination_xy", "restore")
    if node.func.attr != "pickup_plan" or len(node.args) > len(fields):
        raise ValueError("No such proposal")
    values = {key: literal(v) for key, v in zip(fields, node.args)}
    for kw in node.keywords:
        if kw.arg not in fields or kw.arg in values:
            raise ValueError("Unexpected or duplicate keyword")
        values[kw.arg] = literal(kw.value)
    if (set(values) != set(fields) or values["arm"] not in ("left", "right")
            or values["restore"] is not True):
        raise ValueError("Unspecified arm, target, destination or return")
    return Proposal("pickup_plan", values["arm"], _pixel(values["object_xy"]),
                    _pixel(values["destination_xy"]), True)


def messages(obs, task, feedback):
    harness()
    from rua_harness.runtime.conversation import Conversation
    from rua_harness.vision.overlay import render

    conv = Conversation(SYSTEM)
    pictures = [conv.picture(obs.image(c), f"{c}, 640 x 480") for c in CAMS]
    grid, _ = render(obs.image("head"), cam="head", grid=True, crop=(64, 208, 576, 368), zoom=2)
    pictures.append(conv.picture(grid, "head detail, grid in original head pixel coordinates"))
    conv.user(task + "\nMeasured history: " + feedback, pictures)
    return conv


def decide(packet, policy, task, feedback, save_to, *, folder=None):
    obs = Observations(packet, folder=folder)
    conv = messages(obs, task, feedback)
    from rua_harness.runtime.episode import TOOLS
    from rua_harness.runtime.llm import Gateway

    checkpoint, alias, port = POLICIES[policy]
    gate = Gateway(f"http://127.0.0.1:{port}/v1", "loopback", alias, reasoning_effort=None,
                   max_tokens=256, request_timeout_s=90, retries=0, stream=False)
    record = dict(harness=REVISION, model=checkpoint, inference=gate.settings(),
                  packet_sha256=hashlib.sha256(packet).hexdigest(), task=task, feedback=feedback,
                  started_ns=time.time_ns(), system=SYSTEM, motion_sent=False,
                  pictures=[dict(caption=v.caption, sha256=hashlib.sha256(v.data).hexdigest())
                            for v in conv.pictures.values()])
    answer = None
    save_to.parent.mkdir(parents=True, mode=0o700, exist_ok=True)
    try:
        wire = conv.wire()
        record["request_sha256"] = hashlib.sha256(
            json.dumps(gate.body(wire, TOOLS), ensure_ascii=False).encode()
        ).hexdigest()
        reply = gate.ask(wire, TOOLS, deadline=time.monotonic() + 95)
        record.update(seconds=reply.seconds, usage=reply.usage, finish=reply.finish_reason,
                      calls=reply.calls)
        if reply.finish_reason not in ("tool_calls", "stop"):
            raise ValueError("Incomplete reply")
        answer = parse_proposal(reply.calls)
        record["proposal"] = asdict(answer)
    except Exception as error:
        record["rejected"] = f"{type(error).__name__}: {str(error)[:400]}"
        raise
    finally:
        gate.close()
        record["finished_ns"] = time.time_ns()
        with open(save_to, "x", encoding="utf-8", opener=lambda path, flags: os.open(path, flags, 0o600)) as out:
            json.dump(record, out, ensure_ascii=False, indent=2, allow_nan=False)
    return answer


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--policy", choices=POLICIES, required=True)
    parser.add_argument("--packet", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--task", default=INSTRUCTION)
    parser.add_argument("--feedback", default="Both arms in starting position, no actions taken.")
    args = parser.parse_args()
    print(decide(args.packet.read_bytes(), args.policy, args.task, args.feedback,
                 args.out, folder=for_packet(args.packet)))


if __name__ == "__main__":
    main()
