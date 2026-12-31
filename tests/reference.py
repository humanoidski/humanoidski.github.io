"""Write temporary native sensor traces for the WebAssembly parity tests."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import torch
from skiing.control import TRICKS
from skiing.course import course_for
from skiing.episode import rollout
from skiing.policy import MODELS, DepthPolicy
from skiing.sim.rig import Rig


def record(output: Path, robot: str) -> None:
    checkpoint = MODELS / f"{robot}.pt"
    policy = DepthPolicy(checkpoint)
    digest = hashlib.sha256(checkpoint.read_bytes()).hexdigest()
    for course, trick, right in (
        *(("big-air", name, False) for name in TRICKS),
        ("halfpipe", None, False),
        ("halfpipe", None, True),
        ("carving", None, True),
        ("moguls", None, False),
        ("slalom", None, False),
        ("downhill", None, False),
        ("big-air", None, True),
    ):
        rig = Rig(robot, course_for(robot, course, complete=True))
        episode = rollout(rig, policy, trick=trick, right=right)
        data = episode.packets
        side = "right" if right else "left"
        file = output / f"{robot}-{course}-{trick or 'auto'}-{side}"
        rows = np.column_stack(
            (
                data["q"],
                data["dq"],
                data["gyro"],
                data["accel"],
                data["target"],
                episode.track.qpos[:, :7],
                episode.track.qvel[:, :6],
            )
        )
        rows.astype("<f4").tofile(str(file) + ".f32")
        data["depth"].astype("<f4").tofile(str(file) + ".depth")
        meta = {
            "robot": robot,
            "checkpoint": digest,
            "course": course,
            "right": right,
            "trick": trick,
            "steps": len(rows),
            "stride": rows.shape[1],
            "scores": episode.scores,
        }
        file.with_suffix(".json").write_text(json.dumps(meta))
        print(file.name, episode.scores["mode"], episode.scores["passed"], flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dest", type=Path)
    parser.add_argument("robots", nargs="*", default=["g1", "t2", "h2"])
    args = parser.parse_args()
    args.dest.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(1)
    for name in args.robots:
        record(args.dest, name)
