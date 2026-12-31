import * as T from "../lib/three.js";
import { grade, height, profile } from "./course.js";

const mix = T.MathUtils.lerp;
const smooth = (u) => u * u * (3 - 2 * u);
// Integral of smoothstep. The horizontal velocity and snow grade are continuous at both ends.
const travel = (a, b, u) => u * (a + (b - a) * u * u * (1 - u * 0.5));

export function firstLeg(course) {
  return { course, x: 0, y: 0, z: 0, start: course.start - 180 };
}

export function worldFrame(leg, frame) {
  if (frame.joining || !leg.x) return frame;
  const pos = frame.pos.slice();
  for (let i = 3; i < pos.length; i += 3) {
    pos[i] += leg.x;
    pos[i + 1] += leg.y;
    pos[i + 2] += leg.z;
  }
  return {
    ...frame,
    pos,
    center: [frame.center[0] + leg.x, frame.center[1] + leg.y, frame.center[2] + leg.z],
  };
}

export function ground(leg, x, y) {
  return leg.z + height(leg.course, x - leg.x, y - leg.y);
}

// Each course keeps its own MuJoCo coordinates. Only the presentation uses a shared ski area.
export function connect(from, exit, course, entry) {
  const a = exit.velocity,
    b = entry.velocity;
  const length = Math.hypot(b[0] - a[0], b[1] - a[1]);
  const steps = Math.round(30 + Math.min(48, 3.4 * length));
  const x0 = from.x + exit.pos[3],
    y0 = from.y + exit.pos[4];
  const x1 = x0 + ((steps / 50) * (Math.max(0, a[0]) + b[0])) / 2;
  const y1 = y0 + ((steps / 50) * (a[1] + b[1])) / 2;
  const z0 = from.z + profile(from.course, exit.pos[3]);
  const g0 = grade(from.course, exit.pos[3]),
    g1 = grade(course, entry.pos[3]);
  const z1 = z0 + ((x1 - x0) * (g0 + g1)) / 2;
  const to = {
    course,
    x: x1 - entry.pos[3],
    y: y1 - entry.pos[4],
    z: z1 - profile(course, entry.pos[3]),
    start: x1,
  };
  return { from, to, x0, y0, z0, x1, g0, g1, steps, exit, entry };
}

export function linkProfile(link, x) {
  const { x0, x1, z0, g0, g1 } = link;
  return z0 + (x1 - x0) * travel(g0, g1, (x - x0) / (x1 - x0));
}

export function linkHeight(link, x, y) {
  const { from, to, x0, x1 } = link;
  const u = (x - x0) / (x1 - x0);
  let z = linkProfile(link, x);
  // Open the halfpipe mouth and taper the last row of bumps into the connecting snow.
  if (from.course.pipe || from.course.bumps[0]) {
    const localX = x - from.x;
    const dz = height(from.course, localX, y - from.y) - profile(from.course, localX);
    z += dz * (1 - smooth(Math.min(1, u * 2)));
  }
  if (to.course.pipe) {
    const mouth = Math.max(0, Math.abs(y - to.y) - 0.24 * (x1 - x) ** 2);
    const dz = height(to.course, 0, mouth) - profile(to.course, 0);
    z += dz * smooth(Math.max(0, 2 * u - 1));
  }
  return z;
}

export function routeHeight(links, current, x, y) {
  for (const link of links) {
    if (x <= link.x0) return ground(link.from, x, y);
    if (x < link.x1) return linkHeight(link, x, y);
  }
  return ground(links.at(-1)?.to ?? current, x, y);
}

function body(frame, id) {
  const i = id * 4,
    q = frame.quat;
  return {
    p: new T.Vector3().fromArray(frame.pos, id * 3),
    r: new T.Quaternion(q[i + 1], q[i + 2], q[i + 3], q[i]).normalize(),
  };
}

// Interpolate in the parent frame so rotating hips and shoulders cannot stretch the links.
function relativePose(frame, parents) {
  const world = Array.from(parents, (_, id) => body(frame, id));
  return world.map(({ p, r }, i) => {
    const parent = world[parents[i]];
    const inverse = parent.r.clone().invert();
    return { p: p.clone().sub(parent.p).applyQuaternion(inverse), r: inverse.multiply(r) };
  });
}

// Match the running surfaces to the local snow as the grade and heading change.
// Rotating the whole skier preserves the braced ankles and every joint angle.
function alignSkis(world, skis, velocity, snow, blend) {
  const root = world[1].p.clone();
  const heading = new T.Vector3(velocity[0], velocity[1], 0).normalize();
  const forward = new T.Vector3();
  let rise = 0;
  for (const id of skis) {
    const { p, r } = world[id];
    forward.add(new T.Vector3(1, 0, 0).applyQuaternion(r));
    const x = 0.57 * heading.x,
      y = 0.57 * heading.y;
    rise += snow(p.x + x, p.y + y) - snow(p.x - x, p.y - y);
  }
  heading.z = rise / (1.14 * skis.length);
  const rotation = new T.Quaternion().setFromUnitVectors(forward.normalize(), heading.normalize());
  const turn = new T.Quaternion().slerp(rotation, blend);
  for (let i = 1; i < world.length; ++i) {
    world[i].p.sub(root).applyQuaternion(turn).add(root);
    world[i].r.premultiply(turn);
  }
  return turn;
}

// Display-only interpolation between independently initialized simulations. No sensor readings,
// decisions or joint targets from this interval are supplied to either policy rollout.
export function glide(link, rig) {
  const { exit, entry, from, to, x0, y0, steps } = link;
  const { parents, skis } = rig;
  const start = relativePose(exit, parents),
    end = relativePose(entry, parents);
  const a = exit.velocity,
    b = entry.velocity;
  const begin = new T.Vector3().fromArray(exit.center).sub(body(exit, 1).p);
  const finish = new T.Vector3().fromArray(entry.center).sub(body(entry, 1).p);
  const frames = [];
  const snow = (x, y) => routeHeight([link], to, x, y);
  for (let step = 1; step < steps; ++step) {
    const u = step / steps,
      t = smooth(u);
    const x = x0 + (steps / 50) * travel(Math.max(0, a[0]), b[0], u);
    const y = y0 + (steps / 50) * travel(a[1], b[1], u);
    const positions = new Float32Array(exit.pos.length),
      quats = new Float32Array(exit.quat.length);
    const world = [];
    for (let i = 0; i < parents.length; ++i) {
      const p = start[i].p.clone().lerp(end[i].p, t);
      const r = start[i].r.clone().slerp(end[i].r, t);
      if (i === 1) p.set(x, y, 0);
      else if (i > 1) {
        const parent = world[parents[i]];
        p.applyQuaternion(parent.r).add(parent.p);
        r.premultiply(parent.r);
      }
      world.push({ p, r });
    }
    const velocity = a.map((v, i) => mix(v, b[i], t));
    const blend = smooth(Math.min(1, step / 8, (steps - step) / 8));
    const rotation = alignSkis(world, skis, velocity, snow, blend);
    let z = -Infinity;
    for (const ski of skis) {
      const { p, r } = world[ski];
      const k = 3 * ski;
      const offset = (f, leg) => f.pos[k + 2] - height(leg.course, f.pos[k], f.pos[k + 1]);
      const measured = snow(p.x, p.y) - p.z + mix(offset(exit, from), offset(entry, to), t);
      let support = -Infinity;
      for (const dx of [-0.57, 0, 0.57]) {
        for (const side of [-1, 1]) {
          const edge = new T.Vector3(dx, side * (dx === 0 ? 0.039 : 0.051), 0)
            .applyQuaternion(r)
            .add(p);
          support = Math.max(support, snow(edge.x, edge.y) - edge.z);
        }
      }
      z = Math.max(z, mix(measured, support, blend));
    }
    for (let i = 1; i < parents.length; ++i) {
      const { p, r } = world[i];
      p.z += z;
      p.toArray(positions, i * 3);
      quats.set([r.w, r.x, r.y, r.z], 4 * i);
    }
    const center = begin.clone().lerp(finish, t).applyQuaternion(rotation).add(world[1].p);
    quats[0] = 1;
    frames.push({
      joining: t,
      tick: step - steps,
      pos: positions,
      quat: quats,
      center: center.toArray(),
      velocity,
      speed: mix(exit.speed, entry.speed, t),
      loads: exit.loads.map((v, i) => mix(v, entry.loads[i], t)),
      poleLength: mix(from.course.pole_length, to.course.pole_length, t),
    });
  }
  return frames;
}
