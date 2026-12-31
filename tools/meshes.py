"""Prepare body-local display meshes. Physics uses the original colliders."""

import gzip
import io
import struct
import sys
from pathlib import Path

import fast_simplification
import numpy as np
from scipy.spatial.transform import Rotation
from skiing.course import course_for
from skiing.scenery import lighting
from skiing.sim.model import visual_meshes
from skiing.sim.rig import Rig
from skiing.skis import SKI_HALF_THICKNESS, boot_cuff, ski_layer

ROOT = Path(__file__).resolve().parents[1]
SHELL, GRAPHITE, METAL, VISOR, BLUE, ORANGE, BASE, PEARL = range(8)


TITANIUM, ALLOY, COLLAR, GRAPHITE_GLASS, FACE = range(8, 13)


def booster(name: str, points: np.ndarray, faces: np.ndarray) -> np.ndarray:
    """Material boundaries on the stock T2 STL shells, in link-local millimetres."""
    x, y, z = (points[faces].mean(1) * 1000).T
    y = np.abs(y)
    part = name.removeprefix("left_").removeprefix("right_")
    color = np.full(len(faces), TITANIUM)
    if part == "trunk":
        color[:] = ALLOY
        color[(z < -36) | ((z > 198) & ((x - 54) ** 2 + y**2 < 75**2))] = COLLAR
    elif part == "head_pitch_link":
        color[:] = COLLAR
        # The camera bar sits under the lip of the metal brow.
        rim = (x > 57) & ((y / 66) ** 4 + ((z - 34) / 69) ** 4 < 1)
        color[rim] = GRAPHITE_GLASS
        color[rim & (z < 64) & ((y / 56) ** 2 + ((z - 48) / 68) ** 2 < 1)] = FACE
        color[(x > 80) & ((y - 35) ** 2 + (z - 83) ** 2 < 5**2)] = METAL
    elif part in {"head_yaw_link", "waist_pitch_link", "waist_roll_link", "logo"}:
        color[:] = COLLAR
    elif part == "wrist_roll_link_with_hand":
        color[y > 46] = GRAPHITE_GLASS
        color[(y > 100) & (z < 8)] = TITANIUM
    elif part == "hip_yaw_link":
        color[(y > 46) & (z < -160)] = COLLAR
    elif part == "knee_pitch_link":
        color[(z < -322) | ((z > -35) & (y > 35))] = COLLAR
    elif part == "ankle_roll_link":
        color[:] = GRAPHITE_GLASS
    return color


def finish(
    name: str, points: np.ndarray, faces: np.ndarray, default: int
) -> np.ndarray:
    """Separate exposed hubs and optics from the light H2 shells."""
    x, y, z = (points[faces].mean(1) * 1000).T
    part = name.removeprefix("left_").removeprefix("right_")
    color = np.full(len(faces), default)
    if part == "head_yaw_link":
        dist = ((np.abs(y) - 30) / 10.8) ** 2 + ((z - 10) / 5.4) ** 2
        color[(x > 78) & (dist < 1.9)] = METAL
        color[(x > 78) & (dist < 1.08)] = VISOR
    elif part == "elbow_link":
        color[(x * x + z * z < 35**2) & (np.abs(y) > 14)] = GRAPHITE
    elif part == "shoulder_yaw_link":
        color[(z < -122) & (np.abs(y) > 16)] = METAL
        color[z > -13] = GRAPHITE
    elif part == "wrist_roll_link":
        color[x > 84] = GRAPHITE
        color[x < 12] = METAL
    elif part == "wrist_yaw_link":
        color[(x < 26) | ((x > 93) & (x < 103))] = METAL
    elif part == "knee_link":
        color[(z < -351) & (x < 0)] = METAL
        color[z < -456] = GRAPHITE
        color[(x * x + z * z < 42**2) & (np.abs(y) > 27)] = GRAPHITE
    elif part == "hip_yaw_link":
        color[(z < -302) & (np.abs(y) > 36)] = METAL
        color[z > -21] = GRAPHITE
    elif part == "torso_link":
        color[(z < 52) & (np.abs(y) < 89)] = GRAPHITE
        color[(z < 368) & (z > 79) & (x < -59) & (np.abs(y) > 44)] = METAL
    elif part == "ankle_pitch_link":
        color[z < -36] = GRAPHITE
    elif part == "head_pitch_link":
        color[(z < 57) & (z > 10)] = METAL
    return color


def write(
    buf: io.BytesIO, body: int, material: int, vertices: np.ndarray, faces: np.ndarray
) -> None:
    used, indices = np.unique(faces.ravel(), return_inverse=True)
    positions = np.rint(vertices[used] * 40000)
    if len(used) > 65535 or np.max(np.abs(positions)) > 32767:
        raise ValueError("Visual mesh exceeds the 16-bit format")
    buf.write(struct.pack("<4I", body, material, len(used), len(faces)))
    buf.write(positions.astype("<i2").tobytes())
    buf.write(indices.astype("<u2").tobytes())


def export(robot: str) -> None:
    rig = Rig(robot, course_for(robot, "downhill"))
    model = rig.model
    lighting(model, robot)
    buf = io.BytesIO()
    for g in visual_meshes(model):
        mesh, body = model.geom_dataid[g], model.geom_bodyid[g]
        name = model.mesh(mesh).name.removeprefix("robot/")
        start = model.mesh_vertadr[mesh]
        v = model.mesh_vert[start : start + model.mesh_vertnum[mesh]]
        start = model.mesh_faceadr[mesh]
        f = model.mesh_face[start : start + model.mesh_facenum[mesh]]
        rotation = Rotation.from_quat(model.geom_quat[g], scalar_first=True)
        vertices = rotation.apply(v) + model.geom_pos[g]
        target = 1800
        if "head" in name or "torso" in name or name == "trunk":
            target = 6700
        elif "hand" in name:
            target = 3200
        elif "wrist" in name or "ankle" in name:
            target = 1000
        if robot == "t2" and name in {"head_pitch_link", "trunk"}:
            target = 12000
        if len(f) > target:
            vertices, f = fast_simplification.simplify(
                vertices, f.copy(), target_count=target
            )
        rgb = (
            model.mat_rgba[model.geom_matid[g]]
            if model.geom_matid[g] >= 0
            else model.geom_rgba[g]
        )
        mat = GRAPHITE if rgb[0] < 0.35 else SHELL
        if robot == "t2":
            groups = booster(name, vertices, f)
        elif robot == "h2":
            groups = finish(name, vertices, f, PEARL if mat == SHELL else mat)
        else:
            write(buf, body, VISOR if "head" in name else mat, vertices, f)
            continue
        for group in np.unique(groups):
            write(buf, body, group, vertices, f[groups == group])

    for body in rig.skis:
        for mat, bottom, top, inset in (
            (BASE, -SKI_HALF_THICKNESS, SKI_HALF_THICKNESS, 0),
            (ORANGE, 0.010, 0.014, 0.004),
        ):
            v, quads = ski_layer(bottom, top, inset=inset)
            write(buf, body, mat, v, quads[:, [0, 1, 2, 0, 2, 3]].reshape(-1, 3))
        for mat in (GRAPHITE, BLUE):
            write(buf, body, mat, *boot_cuff(robot, strap=mat == BLUE))
    path = ROOT / "assets" / f"{robot}.mesh"
    path.write_bytes(gzip.compress(buf.getvalue(), mtime=0))
    print(path.name, path.stat().st_size, flush=True)


if __name__ == "__main__":
    for name in sys.argv[1:] or ("g1", "t2", "h2"):
        export(name)
