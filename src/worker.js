import { engine, loadRobot, Simulation } from "./simulation.js";

const cache = new Map();
const runs = new Map();
let ready;

async function start(id, options, count) {
  const run = { still: 0, finished: false };
  runs.set(id, run);
  ready ??= engine();
  if (!cache.has(options.robot)) cache.set(options.robot, loadRobot(options.robot));
  const [core, robot] = await Promise.all([ready, cache.get(options.robot)]);
  if (!runs.has(id)) return;
  const simulation = new Simulation(core, robot, options);
  run.simulation = simulation;
  const { name, torso, skis, poles } = robot.meta;
  const parents = simulation.model.body_parentid.slice();
  postMessage({
    id,
    kind: "rig",
    rig: { name, torso, skis, poles, parents },
    course: simulation.course,
  });
  advance(id, count);
}

function advance(id, count) {
  const run = runs.get(id);
  if (!run || run.finished) return;
  const { simulation } = run;
  const frames = [];
  const { data, api, course } = simulation;
  for (let i = 0; i < count; i++) {
    simulation.decide();
    const { tick, status, depth, loads, quat, pos } = simulation;
    const [x, y, z] = data.qpos;
    const speed = Math.hypot(...data.qvel.subarray(0, 3));
    const braking = status[6] >= 0;
    run.still = braking && speed < 0.23 ? run.still + 1 : 0;
    const stopped = run.still >= 78;
    const end = stopped || x >= course.finish || tick >= Math.round(course.duration * 50);
    const fall = z - api.height(x, y) < 0.22 || Math.abs(y) > course.width / 2 - 0.5;
    run.finished = end || fall;
    const frame = {
      tick,
      speed,
      pos: pos.slice(),
      quat: quat.slice(),
      center: Float32Array.from(data.subtree_com.subarray(3, 6)),
      velocity: Float32Array.from(data.qvel.subarray(0, 3)),
      depth: tick % 2 === 0 ? depth.slice() : null,
      loads: loads.slice(0, 2),
      status: status.slice(),
      stopped,
      finished: run.finished,
      fall,
    };
    frames.push(frame);
    if (run.finished) break;
    simulation.move();
  }
  postMessage({ id, kind: "frames", frames });
}
self.onmessage = async ({ data }) => {
  const { id, kind } = data;
  try {
    if (kind === "start") await start(id, data.options, data.count);
    if (kind === "advance") advance(id, data.count);
    if (kind === "dispose") {
      runs.get(id)?.simulation?.dispose();
      runs.delete(id);
    }
  } catch (error) {
    if (!runs.has(id)) return;
    cache.clear();
    ready = null;
    postMessage({ id, kind: "error", message: error.message || String(error) });
  }
};
