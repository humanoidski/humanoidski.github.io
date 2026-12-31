import * as T from "../lib/three.js";
import { height, margin, profile } from "./course.js";

import { linkHeight } from "./route.js";

function randomSequence(state = 1352761) {
  return () => (state = (Math.imul(1664525, state) + 1013904223) >>> 0) / 4294967296;
}

function grid(scene, rows, cols, point, material) {
  const vertices = new Float32Array(rows * cols * 3);
  const index = new Uint32Array((rows - 1) * (cols - 1) * 6);
  let k = 0;
  for (let i = 0; i < rows; ++i)
    for (let j = 0; j < cols; ++j) {
      const a = i * cols + j;
      vertices.set(point(i, j), a * 3);
      if (i + 1 < rows && j + 1 < cols) {
        index[k++] = a;
        index[k++] = a + cols;
        index[k++] = a + 1;
        index[k++] = a + 1;
        index[k++] = a + cols;
        index[k++] = a + cols + 1;
      }
    }
  const g = new T.BufferGeometry();
  g.setAttribute("position", new T.BufferAttribute(vertices, 3));
  g.setIndex(new T.BufferAttribute(index, 1));
  g.computeVertexNormals();
  const mesh = new T.Mesh(g, material);
  mesh.receiveShadow = true;
  scene.add(mesh);
  return mesh;
}

function mountains(scene, random) {
  for (let layer = 0; layer < 2; layer++) {
    const jagged = Array.from({ length: 384 }, () => random() - 0.5);
    const radius = 265 + 82 * layer;
    const mat = new T.MeshLambertMaterial({
      color: layer ? 0xe5f3ff : 0xd5e2f1,
      side: T.DoubleSide,
      flatShading: true,
    });
    grid(
      scene,
      19,
      385,
      (i, j) => {
        const t = i / 18,
          a = ((j % 384) * Math.PI) / 192 + 0.27 * layer;
        const ridge =
          43 +
          19 * Math.sin(a * 6) +
          12 * Math.cos(13 * a) +
          6 * Math.cos(31 * a) +
          4 * Math.sin(44 * a) +
          jagged[j % 384] * 8;
        const fold =
          Math.sin(17 * a + 0.1 * i) * 10 + 8 * Math.sin(8 * a) + 5 * Math.cos(41 * a + 0.07 * i);
        const r = radius - (1 - t) * 114 + fold + random() * 1.6;
        return [
          r * Math.cos(a),
          r * Math.sin(a),
          -71 + (ridge + 71 + layer * 47) * t + random() * 1.6,
        ];
      },
      mat,
    );
  }
}

function grove(scene, c, random, start) {
  const trunk = 0x293c47,
    green = 0x2b444a,
    light = 0xe4eef6;
  const vertices = [],
    colors = [];
  const face = (a, b, d, color) => {
    vertices.push(...a, ...b, ...d);
    const rgb = new T.Color(color);
    for (let i = 0; i < 3; ++i) colors.push(rgb.r, rgb.g, rgb.b);
  };
  function cone(z0, z1, r, color, phase, scatter = 0) {
    const ring = [];
    for (let i = 0; i < 12; ++i) {
      const a = phase + (i * Math.PI) / 6;
      const radius = r * (0.82 + (i % 2 ? 0.22 : -0.21) + random() * 0.16);
      ring.push([
        Math.cos(a) * radius,
        Math.sin(a) * radius,
        z0 + scatter * (random() - 0.5 + (i % 2 ? -0.31 : 0.31)),
      ]);
    }
    for (let i = 0; i < 12; ++i) face(ring[i], ring[(i + 1) % 12], [0, 0, z1], color);
  }
  cone(0, 0.94, 0.032, trunk, 0);
  for (let i = 0; i < 7; ++i) {
    const z = 0.1 + 0.109 * i,
      r = 0.196 - 0.02 * i,
      phi = i * 0.62;
    cone(z, z + 0.285, r, green, phi, 0.081);
    cone(z + 0.035, z + 0.301, r * 0.996, light, phi, 0.064);
  }
  const geometry = new T.BufferGeometry();
  geometry.setAttribute("position", new T.Float32BufferAttribute(vertices, 3));
  geometry.setAttribute("color", new T.Float32BufferAttribute(colors, 3));
  geometry.computeVertexNormals();
  const count = Math.ceil((c.finish - c.start + 96) * 1.1);
  const trees = new T.InstancedMesh(
    geometry,
    new T.MeshLambertMaterial({ vertexColors: true, side: T.DoubleSide }),
    count,
  );
  const dummy = new T.Object3D();
  const xs = Array.from(
    { length: count },
    () => c.start - 48 + random() * (c.finish - c.start + 97),
  )
    .filter((x) => x >= start)
    .sort((a, b) => a - b);
  for (const [i, x] of xs.entries()) {
    const edge = margin(c, x);
    const y =
      (i % 2 ? 1 : -1) * (edge + (c.name === "big-air" && x < 34 ? 13 : 4) + random() ** 2 * 47);
    const size = 2.6 + random() * 6.3;
    dummy.position.set(x, y, base(c, x, y) - 0.27);
    dummy.rotation.set(0, (random() - 0.5) * 0.06, random() * Math.PI);
    dummy.scale.set(size * 0.94, size * 0.94, size);
    dummy.updateMatrix();
    trees.setMatrixAt(i, dummy.matrix);
  }
  trees.receiveShadow = true;
  trees.count = xs.length;
  scene.add(trees);
  return (end) => {
    trees.count = xs.length;
    while (trees.count && xs[trees.count - 1] > end - 1) --trees.count;
  };
}

function base(c, x, y) {
  const excess = Math.max(0, Math.abs(y) - margin(c, x));
  const z = height(c, x, y);
  const soft = Math.min(1, excess / 9);
  const jump = c.name === "big-air" && x < 37;
  const graded = jump ? z + soft * (1 - 4.7 - 0.34 * x - z) : z;
  return (
    graded + excess ** 1.24 * 0.035 + soft * (0.47 * Math.cos(0.33 * y) + 0.29 * Math.sin(0.36 * x))
  );
}

function markers(scene, c, start) {
  const flags = [],
    rims = [];
  const blue = new T.MeshLambertMaterial({ color: 0x176ec4, side: T.DoubleSide });
  const red = new T.MeshLambertMaterial({ color: 0xf45724 });
  const ink = new T.MeshLambertMaterial({ color: 0x334b6c });
  const pole = new T.CylinderGeometry(0.012, 0.012, 1.54, 7).rotateX(Math.PI / 2);
  const flag = new T.BoxGeometry(0.02, 0.72, 0.38);
  const stripe = new T.BoxGeometry(0.024, 0.74, 0.036);
  const white = new T.MeshLambertMaterial({ color: 0xf4fbff });
  const place = (shape, material, x, y, z) => {
    const mesh = new T.Mesh(shape, material);
    mesh.position.set(x, y, z);
    scene.add(mesh);
    flags.push(mesh);
  };
  for (let i = 0, x = c.start - 5; x < c.finish + 25; x += c.name === "moguls" ? 7 : 13, ++i) {
    if (x < start) continue;
    for (const sign of [-1, 1]) {
      const y = sign * (margin(c, x) - 0.08);
      const z = height(c, x, y);
      const dye = (i % 2 === 0) === sign > 0 ? blue : red;
      for (const edge of [-1, 1]) place(pole, ink, x, y + 0.36 * edge, z + 0.71);
      place(flag, dye, x, y, z + 1.18);
      place(stripe, white, x, y, z + 1.27);
    }
  }
  if (c.pipe) {
    const p = c.pipe;
    const span = p.half_flat + Math.sqrt(p.height * (2 * p.radius - p.height));
    for (const sign of [-1, 1]) {
      rims.push(
        grid(
          scene,
          100,
          2,
          (i, j) => {
            const x = Math.max(-30, start) + i;
            const y = sign * (span + 0.01 + j * 0.19 + 0.05 * Math.max(x - p.exit, 0) ** 2);
            return [x, y, profile(c, x) + p.height + 0.008];
          },
          blue,
        ),
      );
    }
  }
  if (c.name === "big-air") {
    for (const start of [-0.27, 6, 13.94]) {
      grid(
        scene,
        2,
        2,
        (i, j) => {
          const x = start + i * 0.16;
          return [x, (j - 0.5) * 15, profile(c, x) + 0.008];
        },
        blue,
      );
    }
  }
  return (end) => {
    for (const flag of flags) flag.visible = flag.position.x < end - 0.5;
    for (const rim of rims)
      rim.geometry.setDrawRange(
        0,
        Math.max(0, Math.min(99, Math.floor(Math.min(69, end) - Math.max(-30, start)))) * 6,
      );
  };
}

export function landscape(scene) {
  scene.background = new T.Color(0xc9dfed);
  scene.fog = new T.FogExp2(0xd4e6f2, 0.0055);
  const sky = new T.Mesh(
    new T.SphereGeometry(590, 36, 18),
    new T.ShaderMaterial({
      side: T.BackSide,
      depthWrite: false,
      vertexShader: `varying vec3 direction;
        void main(){direction=position;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.0);}`,
      fragmentShader: `varying vec3 direction;
        void main(){
            vec3 d=normalize(direction);
            float fade=smoothstep(-0.12,0.55,d.z);
            vec3 c=mix(vec3(.88,.937,1.),vec3(.145,.45,.78),pow(fade,.68));
            float sun=pow(max(0.,dot(d,normalize(vec3(.45,-.76,.41)))),7.);
            gl_FragColor=vec4(c+sun*.27,1.);
            #include <colorspace_fragment>
        }`,
    }),
  );
  const backdrop = new T.Group();
  backdrop.add(sky);
  mountains(backdrop, randomSequence());
  scene.add(backdrop);
  return backdrop;
}

// Every section has the same number of columns so the last row of one patch
// is also the first row of the next, even across a change of piste width.
function columns(c) {
  const ys = [0];
  if (c.pipe) {
    const p = c.pipe;
    const angle = Math.acos(1 - p.height / p.radius);
    for (let i = 0; i <= 84; ++i) {
      const y = p.half_flat + p.radius * Math.sin((angle * i) / 84);
      ys.push(-y, y);
    }
    for (let i = 8; i <= 10; i++) ys.push(-i, i);
  } else {
    for (let i = 1; i <= 88; i++) ys.push(-i * 0.125, i * 0.125);
  }
  for (let i = 12; i <= 45; i++) ys.push(-i, i);
  for (let i = 50; i <= 190; i += 5) ys.push(-i, i);
  return ys.sort((a, b) => a - b);
}

function lateral(c, x, y) {
  if (!c.pipe || x <= c.pipe.exit) return y;
  const flare = 0.05 * Math.min(27, x - c.pipe.exit) ** 2;
  return y + flare * T.MathUtils.clamp(y / c.pipe.half_flat, -1, 1);
}

function snowMaterial() {
  const random = randomSequence();
  const grain = new Uint8Array(128 * 128 * 4);
  for (let i = 0; i < grain.length; i += 4) {
    const value = 237 + random() * 18;
    grain.set([value, value, value, 255], i);
  }
  const map = new T.DataTexture(grain, 128, 128, T.RGBAFormat);
  map.wrapS = map.wrapT = T.RepeatWrapping;
  map.magFilter = T.LinearFilter;
  map.minFilter = T.LinearMipmapLinearFilter;
  map.generateMipmaps = true;
  map.needsUpdate = true;
  return new T.MeshStandardMaterial({
    color: 0xe2efff,
    roughness: 0.97,
    map,
    vertexColors: true,
  });
}

function shade(c, x, y, nx, ny, nz) {
  if (c.bumps[0]) {
    const rise = (height(c, x, y) - profile(c, x)) / c.bumps[0];
    return T.MathUtils.lerp(
      0.025,
      0.28 - 0.59 * rise + 0.68 * (ny + 0.125 - nx),
      T.MathUtils.smoothstep(x, c.bumps[3] - 0.5, c.bumps[3] + 1.5),
    );
  }
  if (c.pipe) {
    const rise = (height(c, x, y) - profile(c, x)) / c.pipe.height;
    return 0.27 * (1 - rise) + 0.32 * (1 - nz) - 0.14 * rise + 0.25 * ny;
  }
  return 0.025;
}

function finishTerrain(mesh, leg, tintAt) {
  const { position, normal } = mesh.geometry.attributes;
  const uv = new Float32Array(position.count * 2);
  const tint = new Float32Array(position.count * 3);
  for (let i = 0; i < position.count; i++) {
    const x = position.getX(i),
      y = position.getY(i);
    uv[2 * i] = (x + leg.x) * 0.42;
    uv[2 * i + 1] = (y + leg.y) * 0.42;
    const value = T.MathUtils.clamp(
      tintAt(x, y, normal.getX(i), normal.getY(i), normal.getZ(i)),
      -0.32,
      0.54,
    );
    tint[3 * i] = 1 - value;
    tint[3 * i + 1] = 1 - value * 0.74;
    tint[3 * i + 2] = 1 - value * 0.38;
  }
  mesh.geometry.setAttribute("color", new T.BufferAttribute(tint, 3));
  mesh.geometry.setAttribute("uv", new T.BufferAttribute(uv, 2));
}

// Keep the original runout in memory. Removing a queued skill can reveal it again
// without moving a single flag, regenerating trees or resetting the camera.
export function piste(leg) {
  const scene = new T.Group();
  scene.position.set(leg.x, leg.y, leg.z);
  const c = leg.course;
  const start = leg.start - leg.x;
  const xs = [],
    ys = columns(c);
  function range(a, b, step) {
    for (let i = 0; a + i * step < b - 1e-6; i++) xs.push(a + i * step);
  }
  range(start, c.start, 4);
  if (c.bumps[0]) range(c.start, c.finish + 8, 0.125);
  else if (c.pipe) {
    range(c.start, c.pipe.exit, 1.5);
    range(c.pipe.exit, 88, 0.3);
    range(88, c.finish + 8, 2);
  } else if (c.name === "big-air") {
    range(c.start, 45, 0.4);
    range(45, c.finish + 8, 2);
    for (const [x] of c.pieces) if (xs.every((y) => Math.abs(x - y) > 0.001)) xs.push(x);
  } else range(c.start, c.finish + 8, 1.5);
  range(c.finish + 8, c.finish + 220, 5);
  xs.sort((a, b) => a - b);
  const terrain = grid(
    scene,
    xs.length,
    ys.length,
    (i, j) => {
      const x = xs[i],
        y = lateral(c, x, ys[j]);
      return [x, y, base(c, x, y)];
    },
    snowMaterial(),
  );
  finishTerrain(terrain, leg, (x, y, ...normal) => shade(c, x, y, ...normal));
  const trees = grove(scene, c, randomSequence(1352761 + Math.floor(100 * leg.x)), start);
  const gates = markers(scene, c, start);
  return {
    scene,
    trim(end = Infinity) {
      const local = end - leg.x;
      let last = xs.length - 1;
      while (xs[last] > local) last--;
      terrain.geometry.setDrawRange(0, last * (ys.length - 1) * 6);
      trees(local);
      gates(local);
      return xs[last] + leg.x;
    },
  };
}

export function connector(link, start) {
  const { from, to, x0, x1 } = link;
  const scene = new T.Group();
  scene.position.set(from.x, from.y, from.z);
  const a = columns(from.course),
    b = columns(to.course);
  const count = Math.ceil((x1 - start) / 0.19);
  const ratio = (x) => T.MathUtils.smoothstep(x, x0, x1);
  const shoulders = (leg, x, y) =>
    base(leg.course, x - leg.x, y - leg.y) - height(leg.course, x - leg.x, y - leg.y);
  const terrain = grid(
    scene,
    count + 1,
    a.length,
    (i, j) => {
      const x = i === count ? x1 : start + (x1 - start) * (i / count);
      const t = ratio(x);
      const left = from.y + lateral(from.course, Math.min(x, x0) - from.x, a[j]);
      const right = to.y + b[j];
      const y = T.MathUtils.lerp(left, right, t);
      if (x <= x0) return [x - from.x, y - from.y, base(from.course, x - from.x, y - from.y)];
      const dz = T.MathUtils.lerp(shoulders(from, x0, y), shoulders(to, x1, y), t);
      return [x - from.x, y - from.y, linkHeight(link, x, y) + dz - from.z];
    },
    snowMaterial(),
  );
  finishTerrain(terrain, from, (x, y, ...normal) => {
    const t = ratio(x + from.x);
    return T.MathUtils.lerp(
      shade(from.course, x, y, ...normal),
      shade(to.course, x + from.x - to.x, y + from.y - to.y, ...normal),
      t,
    );
  });
  return scene;
}
