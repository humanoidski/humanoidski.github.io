import * as T from "../lib/three.js";
import { read, unpack } from "./assets.js";

const assets = new Map();
export async function displayMesh(name) {
  if (!assets.has(name)) {
    assets.set(
      name,
      read("assets/" + name + ".mesh")
        .then(unpack)
        .catch((error) => {
          assets.delete(name);
          throw error;
        }),
    );
  }
  return assets.get(name);
}

export function athlete(scene, rig, course, bytes) {
  const materials = [
    [0xd5dde3, 0.44, 0.32],
    [0x202c38, 0.39, 0.32],
    [0x81909e, 0.33, 0.52],
    [0x0b1929, 0.19, 0.54],
    [0x1960c6, 0.36, 0.25],
    [0xff5411, 0.34, 0.21],
    [0x122236, 0.32, 0.42],
    [0xf1efe9, 0.36, 0.26],
    // Booster T2: satin titanium limbs, silver chest, collar, visor and face insert.
    [0xb7aca3, 0.34, 0.48],
    [0xf8f4f6, 0.29, 0.29],
    [0x756e6a, 0.32, 0.54],
    [0x151316, 0.18, 0.38],
    [0x48474b, 0.4, 0.28],
  ].map(
    ([color, roughness, metalness]) => new T.MeshStandardMaterial({ color, roughness, metalness }),
  );
  const links = new Map();
  function add(index, geometry, mat, x = 0, y = 0, z = 0) {
    if (!links.has(index)) {
      const group = new T.Group();
      links.set(index, group);
      scene.add(group);
    }
    const mesh = new T.Mesh(geometry, materials[mat]);
    mesh.position.set(x, y, z);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    links.get(index).add(mesh);
    return mesh;
  }
  const data = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  let cursor = 0;
  const uint = () => {
    const value = data.getUint32(cursor, true);
    cursor += 4;
    return value;
  };
  while (cursor < data.byteLength) {
    const body = uint(),
      material = uint(),
      vertices = uint(),
      faces = uint();
    const geom = new T.BufferGeometry();
    const packed = new Int16Array(bytes.buffer, bytes.byteOffset + cursor, vertices * 3);
    cursor += vertices * 6;
    const index = new Uint16Array(bytes.buffer, bytes.byteOffset + cursor, faces * 3);
    cursor += faces * 6;
    geom.setAttribute(
      "position",
      new T.BufferAttribute(
        Float32Array.from(packed, (p) => p / 40000),
        3,
      ),
    );
    geom.setIndex(new T.BufferAttribute(index, 1));
    geom.computeVertexNormals();
    add(body, geom, material);
  }
  for (const b of rig.skis) {
    add(b, new T.BoxGeometry(0.236, 0.072, 0.02), 1, 0, 0, 0.022);
    for (const side of [-1, 1]) {
      add(b, new T.BoxGeometry(0.036, 0.076, 0.042), 4, side * 0.107, 0, 0.038);
      add(b, new T.BoxGeometry(0.18, 0.07, 0.002), 0, side * 0.34, 0, 0.014);
      add(b, new T.BoxGeometry(0.018, 0.073, 0.0025), 6, side * 0.454, 0, 0.014);
    }
  }
  const l = course.pole_length;
  const shafts = [],
    tips = [];
  for (const b of rig.poles) {
    for (const [z, r, h, m] of [
      [-l / 2 - 0.016, 0.007, l - 0.094, 6],
      [-0.14, 0.0075, 0.134, 5],
      [0, 0.017, 0.144, 1],
      [0.073, 0.019, 0.018, 5],
      [-l + 0.052, 0.032, 0.01, 5],
      [-l + 0.018, 0.004, 0.036, 6],
      [-0.215, 0.0076, 0.006, 0],
      [-0.226, 0.0076, 0.006, 0],
    ]) {
      const part = add(b, new T.CylinderGeometry(r, r, h, 16).rotateX(Math.PI / 2), m, 0, 0, z);
      if (h > 0.5) shafts.push(part);
      else if (z < -0.5) tips.push({ part, z });
    }
  }
  const next = new T.Quaternion();
  return (a, b, alpha, length) => {
    for (const shaft of shafts) {
      shaft.scale.z = (length - 0.094) / (l - 0.094);
      shaft.position.z = -length / 2 - 0.016;
    }
    for (const { part, z } of tips) part.position.z = z + l - length;
    for (const [id, link] of links) {
      const p = id * 3,
        q = id * 4;
      link.position.fromArray(a.pos, p);
      link.quaternion.set(a.quat[q + 1], a.quat[q + 2], a.quat[q + 3], a.quat[q]);
      if (b) {
        link.position.x += (b.pos[p] - a.pos[p]) * alpha;
        link.position.y += (b.pos[p + 1] - a.pos[p + 1]) * alpha;
        link.position.z += (b.pos[p + 2] - a.pos[p + 2]) * alpha;
        next.set(b.quat[q + 1], b.quat[q + 2], b.quat[q + 3], b.quat[q]);
        link.quaternion.slerp(next, alpha);
      }
    }
  };
}
