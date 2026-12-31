import * as T from "../lib/three.js";
import { profile } from "./course.js";
import { tricks, wallTricks } from "./program.js";
import { routeHeight } from "./route.js";

const { clamp, lerp: mix, damp } = T.MathUtils;
const jumpViews = {
  // Azimuth, elevation, distance and angular travel through the apex.
  spread: [0, -0.63, 3.65, 0.44],
  tuck: [Math.PI / 2, -0.49, 4.04, -0.52],
  frontflip: [-1.43, 0.12, 3.95, 1.65],
  backflip: [-1.59, -0.29, 4.05, -1.62],
  shifty: [-1.71, 0.87, 4.12, 1.49],
  360: [-3.28, 1.07, 4.26, 1.84],
  720: [-3.1, 0.91, 4.15, -2.08],
};

const wallPitch = { spread: -0.49, tuck: -0.46, shifty: 1.01, daffy: -0.12 };

function sweep(t, start, peak, release, end) {
  return T.MathUtils.smoothstep(t, start, peak) * (1 - T.MathUtils.smoothstep(t, release, end));
}

function arc(a, b) {
  return Math.atan2(Math.sin(b - a), Math.cos(b - a));
}

// Bound the total angular speed, including simultaneous pan and tilt.
export function orbit(camera, yaw, pitch, dt) {
  const pan = arc(camera.yaw, yaw);
  const tilt = pitch - camera.pitch;
  const angle = Math.hypot(pan, tilt);
  if (!angle) return;
  const step = Math.min(1 - Math.exp(-6 * dt), (1.86 * dt) / angle);
  camera.yaw += pan * step;
  camera.pitch += tilt * step;
}

// Use the same world-space envelope on the approach, inside the pipe and on its exit.
function pipeWalls(leg, links, center) {
  let amount = 0,
    side = 0;
  for (let i = 0; i <= links.length; ++i) {
    const section = i === 0 ? (links[0]?.from ?? leg) : links[i - 1].to;
    if (!section.course.pipe) continue;
    const x = center.x - section.x;
    const end = section.course.pipe.exit;
    const u = T.MathUtils.smoothstep(x, -12, 1) * (1 - T.MathUtils.smoothstep(x, end - 8, end + 8));
    if (u > amount) {
      amount = u;
      side = clamp((center.y - section.y) / 6, -1, 1);
    }
  }
  return { amount, side };
}

export class SkiCamera extends T.PerspectiveCamera {
  constructor() {
    super(36, 1, 0.036, 900);
    this.up.set(0, 0, 1);
    this.target = new T.Vector3();
    this.center = new T.Vector3();
    this.next = new T.Vector3();
    this.body = new T.Quaternion();
    this.axis = new T.Vector3();
    this.ski = new T.Vector3();
    this.mode = "drone";
    this.skierScale = 1;
    this.reset();
  }
  start(rig, chain) {
    this.rig = rig;
    this.chain = chain;
    this.skierScale = { g1: 1, t2: 1.12, h2: 1.36 }[rig.name];
    this.reset();
  }
  reset(mode = this.mode) {
    this.mode = mode;
    this.first = true;
    this.manual = false;
    this.zoom = 1;
    this.pitch = 0.21;
    this.yaw = -0.64;
    this.heading = 0;
    this.lift = 0;
    this.range = 4.4 * this.skierScale;
  }
  // MuJoCo stores world rotations as wxyz. Pick the body axis that stays
  // meaningful through each move, e.g. the lateral axis during a somersault.
  viewAxis(frame, trick) {
    const rotation = (id) => {
      const q = frame.quat;
      const i = 4 * id;
      return this.body.set(q[i + 1], q[i + 2], q[i + 3], q[i]);
    };
    const axis = this.axis;
    if (trick === "360" || trick === "720") {
      axis.set(0, 0, 1).applyQuaternion(rotation(1));
    } else if (trick === "shifty" || trick === "tuck") {
      axis.set(0, 0, 0);
      for (const ski of this.rig.skis) {
        axis.add(this.ski.set(1, 0, 0).applyQuaternion(rotation(ski)));
      }
      axis.normalize();
    } else {
      axis.set(0, 1, 0).applyQuaternion(rotation(this.rig.torso));
      axis.set(axis.y, -axis.x, axis.z);
    }
    return axis;
  }
  follow(leg, links, a, b, alpha, delta) {
    const c = leg.course,
      scale = this.skierScale;
    const dt = this.first ? 1 : Math.min(0.08, delta * 0.001);
    this.center.fromArray(a.center);
    if (b) this.center.lerp(this.next.fromArray(b.center), alpha);
    if (this.first) this.target.copy(this.center);
    this.target.lerp(this.center, 1 - Math.exp(-28 * dt));
    // Keep the skier in frame without lag along the fast downhill axis.
    this.target.x = this.center.x;
    this.target.y = mix(this.target.y, this.center.y, 0.68);
    this.target.z = mix(this.target.z, this.center.z, 0.61);
    const t = Math.max(0, (a.tick + alpha) * 0.02);
    const phase = a.status;
    const jump = c.name === "big-air" && phase?.[5] < 0;
    const pipe = c.pipe && phase?.[5] < 0;
    if (a.speed > 1) {
      const heading = Math.atan2(a.velocity[1], a.velocity[0]);
      this.heading = damp(this.heading, clamp(heading, -1.42, 1.42), 2, dt);
    }
    let distance = (jump ? 4.4 : pipe ? 6.6 : c.bumps[0] ? 4.56 : 3.64) * scale;
    if (!this.manual) {
      let yaw = -0.56 + Math.sin(t * 0.52) * 0.55 + this.heading * 0.34;
      let pitch = 0.16 + 0.05 * Math.cos(t);
      const walls = pipeWalls(leg, links, this.center);
      if (this.chain) {
        // Keep one continuous baseline across the links between slopes.
        const x = this.center.x;
        const pan = 0.66 + 0.11 * Math.sin(x / 27);
        yaw = -Math.PI + mix(pan, walls.side * 0.29, walls.amount);
        pitch = 0.39 + 0.035 * Math.cos(x / 29);
        distance = (4.65 + 0.55 * walls.amount) * scale;
      } else if (jump) {
        const u = T.MathUtils.smoothstep(this.center.x - leg.x, c.start, 26);
        yaw = -2.65 + 0.5 * u;
        pitch = 0.4 - 0.18 * Math.sin(u * Math.PI) + u * 0.16;
      } else if (pipe) {
        // Track from the center of the pipe while the skier rides each wall.
        const side = clamp((this.center.y - leg.y) / 6.6, -1, 1);
        yaw = -Math.PI + 0.82 * side;
        pitch = 0.36 + 0.14 * Math.abs(side);
        distance = (7.1 - 2.34 * Math.abs(side)) * scale;
      } else if (phase?.[5] >= 0) {
        const elapsed = (a.tick - phase[5]) / 50;
        yaw = -2.15 + 1.7 * T.MathUtils.smoothstep(elapsed, 0, 4) + this.heading * 0.42;
        pitch = 0.32 + 0.07 * Math.sin(elapsed * 0.74);
        distance = 4.2 * scale;
      } else if (c.name === "moguls") {
        yaw = -2.8 + 0.43 * Math.sin(0.65 * t);
        pitch = 0.51;
      }
      if (this.mode === "drone" && jump) {
        const trick = tricks[phase[3]];
        const view = jumpViews[trick];
        if (view) {
          const [azimuth, elevation, range, travel] = view;
          // Follow progress across the lip and landing in metres. The camera
          // follows the observed pose and never needs future simulation frames.
          const x = this.center.x - leg.x;
          const u = sweep(x, -11.4, 3.5, 6.4, 25);
          const pass = T.MathUtils.smoothstep(x, -2, 12) - 0.5;
          const axis = this.viewAxis(a, trick);
          const spin = trick === "360" || trick === "720";
          const aim = spin ? this.heading : Math.atan2(axis.y, axis.x);
          const tilt = spin ? axis.x * Math.cos(yaw) + axis.y * Math.sin(yaw) : axis.z;
          yaw += (arc(yaw, azimuth) + clamp(aim, -0.74, 0.74) + travel * pass) * u;
          pitch = mix(pitch, elevation - 0.22 * tilt, sweep(x, -5.5, 3.4, 6.2, 15.4));
          if (trick === "tuck") pitch = mix(pitch, 0.82, sweep(x, 6, 14, 18, 25));
          distance = mix(distance, range * scale, u);
        }
      }
      if (this.mode === "drone" && pipe) {
        const wall = phase[9] >= 0 ? 1 : 0;
        const trick = wallTricks[wall][phase[8 + wall]];
        if (trick) {
          const deck = leg.z + profile(c, this.center.x - leg.x) + c.pipe.height;
          const u = T.MathUtils.smoothstep((this.center.z - deck) / scale, -1.35, 0.44);
          // Keep the shot inside the pipe as the torso rolls over the lip.
          const axis = this.viewAxis(a, trick);
          const angle = -Math.PI + walls.side * 0.97 + 0.26 * axis.y;
          yaw += arc(yaw, angle) * u;
          pitch = mix(pitch, wallPitch[trick] - 0.16 * axis.z, u);
        }
      }
      if (this.mode === "follow") {
        yaw = Math.PI + this.heading * 0.42;
        pitch = 0.43;
      }
      if (this.mode === "side") {
        yaw = -Math.PI / 2;
        pitch = 0.14 + 0.83 * walls.amount;
        if (this.chain) distance += 0.74 * walls.amount * scale;
      }
      if (this.mode === "overhead") {
        yaw = Math.PI;
        pitch = 1.21;
        distance = 10.6 * scale;
      }
      if (this.first) {
        this.yaw = yaw;
        this.pitch = pitch;
      } else {
        orbit(this, yaw, pitch, dt);
      }
      this.range = distance;
    }
    distance = this.range * this.zoom * Math.max(1, 1.21 / this.aspect);
    this.distance = this.first ? distance : damp(this.distance, distance, 4, dt);
    const horizontal = this.distance * Math.cos(this.pitch);
    this.position
      .set(
        horizontal * Math.cos(this.yaw),
        horizontal * Math.sin(this.yaw),
        this.distance * Math.sin(this.pitch),
      )
      .add(this.target);
    const cam = this.position;
    let floor = routeHeight(links, leg, cam.x, cam.y) + 0.27;
    for (let i = 2; i < 16; ++i) {
      const u = i / 16;
      const z = routeHeight(links, leg, mix(this.target.x, cam.x, u), mix(this.target.y, cam.y, u));
      floor = Math.max(floor, this.target.z + (z + 0.12 - this.target.z) / u);
    }
    this.lift = Math.max(0, floor - cam.z, this.lift * Math.exp(-6 * dt));
    cam.z += this.lift;
    this.lookAt(this.target);
    this.first = false;
  }
}
