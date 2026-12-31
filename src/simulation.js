import loadMuJoCo from "../lib/mujoco.js";

import { read, unpack } from "./assets.js";
import { hasRunout, robots, tricks, wallTricks } from "./program.js";

export async function loadRobot(robot, get = read) {
  if (!robots.includes(robot)) throw new Error("Unknown skier");
  const file = "assets/" + robot;
  const [meta, pack] = await Promise.all([get(file + ".json"), get(file + ".bin").then(unpack)]);
  return { meta: JSON.parse(new TextDecoder().decode(meta)), pack };
}

export async function engine(get = read) {
  const env = {
    sinf: Math.sin,
    cosf: Math.cos,
    asinf: Math.asin,
    atan2f: Math.atan2,
    tanhf: Math.tanh,
    expf: Math.exp,
  };
  const [mj, module] = await Promise.all([
    loadMuJoCo(),
    get("lib/skier.wasm").then((bytes) => WebAssembly.compile(bytes)),
  ]);
  // Share the compiled code, keeping the GRU state and snow forces local to each slope.
  return { mj, createController: () => new WebAssembly.Instance(module, { env }).exports };
}

// Binary MJCF retains all contact and drive parameters.
export class Simulation {
  constructor(
    { mj, createController },
    { meta, pack },
    { course, right = false, trick = null, walls = [], linkCarving = false, sample = true },
  ) {
    const run = meta.courses[course];
    if (linkCarving && !hasRunout(course))
      throw new Error("Only jumps and halfpipe runs have a linked carve");
    if (!run || (trick && (course !== "big-air" || !tricks.includes(trick))))
      throw new Error("Unknown course or trick");
    const api = createController();
    this.mj = mj;
    this.api = api;
    this.rig = meta;
    this.course = run;
    this.tick = 0;
    this.right = right;
    const local = new Uint8Array(api.memory.buffer);
    if (run.model - run.terrain !== api.terrain_size())
      throw new Error("Incompatible terrain data");
    local.set(pack.subarray(run.terrain, run.model), api.terrain_buffer());
    api.reset_snow();
    const vfs = new mj.MjVFS();
    try {
      vfs.addBuffer("ski.mjb", pack.slice(run.model, run.model + run.size));
      this.model = mj.MjModel.mj_loadModel("ski.mjb", vfs);
    } finally {
      vfs.delete();
    }
    const m = this.model;
    const d = (this.data = new mj.MjData(m));
    const view = (p, n) => new Float32Array(api.memory.buffer, p, n);
    const world = api.world_buffer();
    this.ipos = view(world, 3 * m.nbody);
    this.quat = view(world + 120 * 4, 4 * m.nbody);
    this.com = view(world + 280 * 4, 3 * m.nbody);
    this.vel = view(world + 400 * 4, 6 * m.nbody);
    this.pos = view(world + 640 * 4, 3 * m.nbody);
    this.force = view(world + 760 * 4, 6 * m.nbody);
    this.loads = view(world + 1000 * 4, 4);
    this.depth = view(api.depth_buffer(), 576);
    this.depth.fill(0);
    this.target = new Float64Array(meta.pose);
    this.rest = Float32Array.from(run.rest);
    d.qpos.set(run.initial);
    d.qvel.set(run.velocity);
    if (run.pipe && right) {
      d.qpos[4] *= -1;
      d.qpos[6] *= -1;
      d.qvel[1] *= -1;
      this.rest[1] *= -1;
    }
    this.forward();
    if (api.weights_size() !== meta.weights) throw new Error("Incompatible network weights");
    local.set(pack.subarray(0, meta.weights), api.weights_buffer());
    this.sensor = view(api.sensor_buffer(), 68);
    this.sensor.fill(0);
    this.sensor.set(meta.pose);
    this.command = view(api.command_buffer(), 31);
    this.status = view(api.status_buffer(), 32);
    const draw = view(api.draw_buffer(), 12);
    for (let i = 0; i < draw.length; ++i) {
      draw[i] = sample ? -Math.log(-Math.log(Math.max(Number.EPSILON, Math.random()))) : 0;
    }
    api.reset_policy(
      robots.indexOf(meta.name),
      ...this.rest,
      +right,
      tricks.indexOf(trick),
      wallTricks[0].indexOf(walls[0]),
      wallTricks[1].indexOf(walls[1]),
      +(course === "hockey-stop"),
    );
  }

  prepare() {
    const { mj, model: m, data: d, rig, api } = this;
    mj.mj_step1(m, d);
    this.ipos.set(d.xipos);
    this.quat.set(d.xquat);
    this.com.set(d.subtree_com);
    this.vel.set(d.cvel);
    api.apply_snow();
    d.xfrc_applied.set(this.force);
    const ctrl = d.ctrl;
    for (let i = 0; i < ctrl.length; i++) ctrl[i] = this.target[rig.order[i]];
    if (rig.name !== "t2") return;
    const q = d.qpos,
      v = d.qvel;
    for (let i = 0; i < ctrl.length; i++) {
      const speed = v[rig.v[i]],
        rate = rig.rates[rig.v[i] - 6];
      const limit =
        rig.effort[i] * Math.max(0, Math.min(1, (rate - Math.abs(speed)) / (rate - rig.knee[i])));
      const raw = rig.kp[i] * (ctrl[i] - q[rig.q[i]]) - rig.kd[i] * speed;
      ctrl[i] += (Math.max(-limit, Math.min(limit, raw)) - raw) / rig.kp[i];
    }
  }

  forward() {
    this.prepare();
    this.mj.mj_forward(this.model, this.data);
    this.pos.set(this.data.xpos);
    this.quat.set(this.data.xquat);
  }

  observe() {
    const { rig, data, api, sensor } = this;
    if (this.tick % 2 === 0) api.capture();
    const q = data.qpos,
      v = data.qvel;
    for (let i = 0; i < rig.active.length; i++) {
      sensor[rig.active[i]] = q[rig.q[i]];
      sensor[31 + rig.active[i]] = v[rig.v[i]];
    }
    sensor.set(data.sensordata, 62);
  }

  decide() {
    this.observe();
    if (this.course.name === "hockey-stop" && this.tick === 20) this.api.request_stop();
    this.api.control();
    this.target.set(this.command.subarray(0, this.target.length));
  }

  move() {
    for (let i = 0; i < 10; i++) {
      this.prepare();
      this.mj.mj_step2(this.model, this.data);
      if (this.audit) this.audit();
    }
    this.forward();
    this.tick++;
  }

  dispose() {
    this.data.delete();
    this.model.delete();
  }
}
