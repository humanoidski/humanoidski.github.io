"""Export the release checkpoints and physical rigs for browser simulation."""

import gzip
import hashlib
import io
import json
import sys
from dataclasses import asdict
from pathlib import Path

import mujoco
import numpy as np
from mjlab.scene import Scene
from skiing.course import COURSES, course_for
from skiing.policy import MODELS, load_policy
from skiing.sim.ankle import add_cranks, brace
from skiing.sim.depth import DepthCamera
from skiing.sim.model import scene_cfg, serial_model
from skiing.sim.rig import Rig
from skiing.skis import SKI_HALF_THICKNESS, running_edge, ski_layer

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "assets"


def compact_model(rig: Rig) -> bytes:
    """Discard graphics only. Keep collision meshes, inertia and sensors intact."""
    if rig.name == "g1":
        scene = Scene(scene_cfg(rig.course), device="cpu")
        original = scene.compile()
        spec = scene.spec
        add_cranks(spec, rig.pose)
    else:
        spec, original = serial_model(rig.name, rig.course)
    stance = original.qpos0.copy()
    for name, angle in zip(rig.body.names, rig.pose, strict=True):
        stance[original.joint("robot/" + name).qposadr] = angle
    # The visual height field is redrawn from the analytic surface in Three.js.
    if rig.course.bumps[0]:
        for geom in list(spec.geoms):
            if geom.type == mujoco.mjtGeom.mjGEOM_HFIELD:
                spec.delete(geom)
        for field in list(spec.hfields):
            spec.delete(field)
    spec.compiler.discardvisual = True
    model = brace(spec, original, stance)
    for field in (
        "body_mass",
        "body_inertia",
        "body_pos",
        "body_ipos",
        "body_quat",
        "body_iquat",
        "body_parentid",
        "dof_armature",
        "jnt_axis",
        "jnt_range",
        "qpos0",
        "actuator_gainprm",
        "actuator_biasprm",
        "actuator_trnid",
        "actuator_forcerange",
        "sensor_type",
        "cam_pos",
        "cam_quat",
    ):
        np.testing.assert_array_equal(getattr(model, field), getattr(rig.model, field))
    for field in ("geom_type", "geom_bodyid", "geom_size", "geom_pos", "geom_quat"):
        np.testing.assert_array_equal(
            getattr(model, field)[model.geom_contype != 0],
            getattr(rig.model, field)[rig.model.geom_contype != 0],
        )
    buf = np.empty(mujoco.mj_sizeModel(model), np.uint8)
    mujoco.mj_saveModel(model, buffer=buf)
    return buf.tobytes()


def weights(robot: str) -> tuple[dict, bytes]:
    policy = load_policy(MODELS / f"{robot}.pt")
    actor = policy.actor
    if (
        policy.runout is None
        or policy.wall_weights is None
        or actor.runout is None
        or actor.runout.joints.size(0) != 2
    ):
        raise ValueError(f"{robot} needs learned jump and halfpipe exits")
    # The actor already contains both routes in the order used at inference.
    # Only the landing detector, brake and inertial readout live outside it.
    runout = {
        key: policy.runout[key] for key in ("landing", "brake", "velocity", "threshold")
    }
    wall = {
        key: value
        for key, value in policy.wall_weights.items()
        if key not in policy.runout or key in runout
    }
    fields = {}
    for group, tensors in (
        ("", actor.state_dict()),
        ("", policy.net.state_dict()),
        ("run_", runout),
        ("wall_", wall),
    ):
        for name, value in tensors.items():
            fields[group + name.replace(".", "_")] = value.numpy()
    fields.update(
        flip_index=actor.flip_index.numpy(),
        flip_sign=actor.flip_sign.numpy(),
        shift=policy.body.shift.numpy(),
        offset=policy.body.offset.numpy(),
        sign=policy.body.sign.numpy(),
        mount=policy.body.hip_pitch,
        bounds=(policy.bounds if policy.bounds is not None else actor.limits).numpy(),
        reliance=actor.reliance,
        has_adaptive=float(actor.adaptive),
    )
    fields.setdefault("wall_brake", fields["run_brake"])
    for name, shape in (
        ("option_weight", (19, 1468)),
        ("runout_layers", (2, 9, 73)),
        ("runout_switch", (2, 9, 3)),
        ("runout_choice", (2, 36, 6)),
        ("run_brake", (1468,)),
        ("wall_brake", (1468,)),
        ("bounds", (31, 2)),
        ("wall_limits", (31, 2)),
    ):
        src = fields[name]
        fields[name] = np.zeros(shape, dtype=np.float32)
        if name == "runout_choice":
            # Mask unused edge choices exactly as RunoutHead does.
            fields[name][:, -1] = np.finfo(np.float32).min
        fields[name][tuple(slice(n) for n in src.shape)] = src
    return layout("Weights", fields)


def layout(name: str, fields: dict) -> tuple[dict, bytes]:
    data = io.BytesIO()
    lines = [f"struct {name} {{"]
    for key in sorted(fields):
        value = np.asarray(fields[key], dtype="<f4")
        dims = "".join(f"[{n}]" for n in value.shape)
        lines.append(f"    float {key}{dims};")
        data.write(value.tobytes())
    lines += ["};", f"static_assert(sizeof({name}) == {data.tell()});"]
    return {"type": name, "header": "\n".join(lines)}, data.getvalue()


def optics(rig: Rig) -> tuple[dict, bytes]:
    cam = DepthCamera(rig.model, rig.course)
    capsules = np.zeros((20, 9))
    capsules[: cam.ids.size] = np.column_stack(
        [v.numpy() for v in (cam.ids, cam.centers, cam.axes, cam.sizes)]
    )
    pieces = np.zeros((10, 4))
    pieces[: len(rig.course.pieces)] = rig.course.pieces
    vertices, faces = ski_layer(-SKI_HALF_THICKNESS, SKI_HALF_THICKNESS)
    return layout(
        "Terrain",
        {
            "capsules": capsules,
            "n_capsules": cam.ids.size,
            "camera": cam.torso,
            "offset": list(cam.offset),
            "rays": cam.rays.numpy(),
            "pieces": pieces,
            "n_pieces": len(rig.course.pieces),
            "pipe": list(cam.pipe),
            "bumps": rig.course.bumps,
            "sidecut": rig.course.sidecut,
            "material": rig.material,
            "rail": running_edge(),
            "ids": rig.snow.ids.numpy(),
            "triangles": vertices[faces[:, [0, 1, 2, 0, 2, 3]].reshape(-1, 3)],
            "pole_length": rig.course.pole_length,
        },
    )


def export(robot: str) -> list[str]:
    checkpoint, data = weights(robot)
    pack = io.BytesIO()
    pack.write(data)
    courses = {}
    for name in COURSES:
        rig = Rig(robot, course_for(robot, name, complete=True))
        if rig.model.nbody > 40:
            raise ValueError("Body buffer size exceeded")
        terrain, snow = optics(rig)
        mjb = compact_model(rig)
        courses[name] = {
            **asdict(rig.course),
            "initial": rig.initial.tolist(),
            "velocity": rig.velocity.tolist(),
            "rest": rig.rest.tolist(),
            "terrain": pack.tell(),
            "model": pack.tell() + len(snow),
            "size": len(mjb),
        }
        pack.write(snow)
        pack.write(mjb)
        print(robot, name, len(mjb), flush=True)
    metadata = {
        "name": robot,
        "checkpoint": hashlib.sha256((MODELS / f"{robot}.pt").read_bytes()).hexdigest(),
        "courses": courses,
        "weights": len(data),
        "skis": rig.skis.tolist(),
        "poles": rig.poles.tolist(),
        "torso": rig.torso,
        "pose": rig.pose.tolist(),
        "order": rig.order.tolist(),
        "q": rig.q.tolist(),
        "v": rig.v.tolist(),
        "active": rig.active.tolist(),
        "effort": rig.effort.tolist(),
        "rates": rig.rates.tolist(),
        "kp": rig.kp.tolist(),
        "kd": rig.kd.tolist(),
        "knee": rig.knee.tolist() if robot == "t2" else None,
    }
    (ASSETS / f"{robot}.json").write_text(json.dumps(metadata, separators=(",", ":")))
    (ASSETS / f"{robot}.bin").write_bytes(gzip.compress(pack.getvalue(), mtime=0))
    return [checkpoint["header"], terrain["header"]]


if __name__ == "__main__":
    headers = [export(name) for name in (sys.argv[1:] or ["g1", "t2", "h2"])]
    if any(item != headers[0] for item in headers):
        raise ValueError("Platform weight layouts differ")
    (ROOT / "engine" / "layout.h").write_text(
        "// Generated by tools/export.py\n#pragma once\n\n"
        + "\n\n".join(headers[0])
        + "\n"
    )
