import assert from "node:assert/strict";
import { test } from "node:test";
import { Vector3 } from "../lib/three.js";
import { orbit, SkiCamera } from "../src/camera.js";
import { connector, piste } from "../src/landscape.js";
import { robots, shouldAdvance } from "../src/program.js";
import {
  connect,
  firstLeg,
  glide,
  ground,
  linkHeight,
  routeHeight,
  worldFrame,
} from "../src/route.js";
import { engine, loadRobot, Simulation } from "../src/simulation.js";
import { get } from "./node.mjs";

const core = await engine(get);
const choices = [
  { course: "big-air", trick: "backflip" },
  { course: "halfpipe", walls: ["daffy", "tuck"] },
  { course: "moguls" },
  { course: "slalom" },
  { course: "carving" },
  { course: "downhill" },
  { course: "big-air", trick: "720", linkCarving: true },
  { course: "halfpipe", linkCarving: true },
  { course: "big-air", trick: "spread" },
  { course: "halfpipe", walls: ["spread", "shifty"] },
  { course: "big-air", trick: "tuck" },
];

function run(robot, options) {
  const sim = new Simulation(core, robot, { ...options, sample: false });
  const { course, model, data } = sim;
  const rig = { ...sim.rig, parents: model.body_parentid.slice() };
  const plan = [options, { course: "downhill" }];
  const path = [];
  try {
    while (sim.tick <= course.duration * 50) {
      sim.decide();
      const velocity = Float32Array.from(data.qvel.subarray(0, 3));
      const frame = {
        tick: sim.tick,
        pos: sim.pos.slice(),
        quat: sim.quat.slice(),
        center: Float32Array.from(data.subtree_com.subarray(3, 6)),
        velocity,
        speed: Math.hypot(...velocity),
        loads: sim.loads.slice(0, 2),
        status: sim.status.slice(),
        finished: data.qpos[0] >= course.finish,
      };
      path.push(frame);
      if (shouldAdvance(plan, 0, frame)) {
        assert.equal(frame.status[6], -1, "the junction must precede braking");
        return { rig, course, path, entry: path[0], exit: frame };
      }
      sim.move();
    }
    assert.fail("did not reach the requested junction");
  } finally {
    sim.dispose();
  }
}

function lengths(frame, rig) {
  const p = new Vector3(),
    q = new Vector3();
  return Array.from(rig.parents, (id, i) =>
    p.fromArray(frame.pos, 3 * i).distanceTo(q.fromArray(frame.pos, 3 * id)),
  );
}

function checkJoin(link, rig) {
  const { from, to, x0, x1, entry, exit } = link;
  const epsilon = 1e-5;
  for (const y of [0, 3, -5, 9, -18]) {
    const a = from.y + y,
      b = to.y + y;
    const z0 = ground(from, x0, a),
      z1 = ground(to, x1, b);
    assert.ok(Math.abs(linkHeight(link, x0, a) - z0) < 1e-7);
    assert.ok(Math.abs(linkHeight(link, x1, b) - z1) < 1e-7);
    const start = ground(from, x0 - epsilon, a) + linkHeight(link, x0 + epsilon, a) - 2 * z0;
    const finish = linkHeight(link, x1 - epsilon, b) + ground(to, x1 + epsilon, b) - 2 * z1;
    assert.ok(Math.max(Math.abs(start), Math.abs(finish)) / epsilon < 1e-3, "snow grade jumps");
  }
  const pose = lengths(exit, rig);
  const original = structuredClone([exit, entry]);
  let previous = worldFrame(from, exit);
  const frames = glide(link, rig);
  assert.equal(frames.length, link.steps - 1);
  for (const f of [...frames, worldFrame(to, entry)]) {
    assert.ok(f.pos[3] > previous.pos[3], "downhill direction reversed");
    const distance = Math.hypot(...f.center.map((x, i) => x - previous.center[i]));
    assert.ok(distance < 0.42, "skier moved more than 42 cm in one 20 ms frame");
    if (f.joining) {
      assert.ok(!("depth" in f || "status" in f || "command" in f));
      assert.equal(shouldAdvance(choices, 0, f), false);
      const current = lengths(f, rig);
      for (let i = 2; i < pose.length; i++)
        assert.ok(Math.abs(current[i] - pose[i]) < 0.0001, "body length changed at a join");
    }
    previous = f;
  }
  assert.deepEqual([exit, entry], original);
}

// Match every vertex across the rendered seams, including the halfpipe rims and shoulders.
function checkSeam(left, right) {
  const a = left.children[0].geometry,
    b = right.children[0].geometry;
  const end = a.index.getX(Math.min(a.index.count, a.drawRange.count) - 1);
  const width = b.index.getX(1);
  assert.equal(width, a.index.getX(1));
  for (let i = 0; i < width; i++) {
    const p = new Vector3()
      .fromBufferAttribute(a.attributes.position, end + 1 - width + i)
      .add(left.position);
    const q = new Vector3().fromBufferAttribute(b.attributes.position, i).add(right.position);
    assert.ok(p.distanceTo(q) < 0.00005, "terrain patches split at a seam");
  }
}

function checkShot(runs) {
  const links = [],
    frames = [];
  let leg = firstLeg(runs[0].course);
  let mesh = piste(leg);
  for (const [i, run] of runs.entries()) {
    if (i) {
      const link = connect(leg, runs[i - 1].exit, run.course, run.entry);
      const next = piste(link.to);
      const strip = connector(link, mesh.trim(link.x0));
      checkSeam(mesh.scene, strip);
      checkSeam(strip, next.scene);
      mesh.trim();
      const terrain = mesh.scene.children[0].geometry;
      assert.equal(terrain.drawRange.count, terrain.index.count);
      links.push(link);
      mesh = next;
      leg = link.to;
      for (const frame of glide(link, run.rig)) frames.push({ leg, frame });
    }
    for (const f of run.path) frames.push({ leg, frame: worldFrame(leg, f) });
  }
  for (const mode of ["drone", "side", "follow", "overhead"]) {
    const camera = new SkiCamera();
    camera.aspect = 1.45;
    camera.start(runs[0].rig, true);
    camera.reset(mode);
    for (const { leg, frame } of frames) {
      const position = camera.position.clone(),
        rotation = camera.quaternion.clone();
      const first = camera.first;
      camera.follow(leg, links, frame, null, 0, 20);
      const { x, y, z } = camera.position;
      assert.ok(z > routeHeight(links, leg, x, y) + 0.25);
      if (first) continue;
      assert.ok(position.distanceTo(camera.position) < 0.55, mode + " camera jumped");
      assert.ok(rotation.angleTo(camera.quaternion) < 0.04, mode + " camera snapped");
    }
  }
}

test("orbit takes the short route across ±π", () => {
  const a = Math.PI - 0.01;
  const camera = { yaw: a, pitch: 0 };
  orbit(camera, -a, 0, 0.02);
  const { yaw } = camera;
  assert.ok(yaw > a && yaw < Math.PI + 0.01);
});

test("preparing and removing a slope preserves the active policy and snow state", async () => {
  const robot = await loadRobot("g1", get);
  const options = { course: "big-air", trick: "backflip", sample: false };
  const active = new Simulation(core, robot, options);
  const uninterrupted = new Simulation(core, robot, options);
  try {
    for (let tick = 0; tick <= 210; ++tick) {
      if (tick === 190) {
        const entry = new Simulation(core, robot, { course: "halfpipe", sample: false });
        entry.decide();
        entry.move();
        entry.dispose();
      }
      for (const sim of [active, uninterrupted]) {
        sim.decide();
        sim.move();
      }
      assert.deepEqual(active.target, uninterrupted.target);
      assert.deepEqual(active.data.qpos, uninterrupted.data.qpos);
    }
  } finally {
    active.dispose();
    uninterrupted.dispose();
  }
});

for (const name of robots) {
  test(name + " keeps one shot across three slopes and joins each terrain pair", async () => {
    const robot = await loadRobot(name, get);
    const runs = choices.map((options) => run(robot, options));
    for (const from of runs)
      for (const to of runs.slice(0, 6)) {
        checkJoin(connect(firstLeg(from.course), from.exit, to.course, to.entry), from.rig);
      }
    checkShot([runs[0], runs[1], runs[2]]);
    checkShot([runs[2], runs[3], runs[4]]);
    checkShot([runs[6], runs[7], runs[5]]);
    checkShot([runs[8], runs[9], runs[10]]);
    const spread = runs[8];
    const leg = firstLeg(spread.course);
    for (const chain of [true, false]) {
      const camera = new SkiCamera();
      camera.start(spread.rig, chain);
      for (const frame of spread.path) {
        camera.follow(leg, [], frame, null, 0, 20);
        if (frame.tick === 106) assert.ok(camera.position.z < camera.target.z - 0.75);
      }
      assert.ok(camera.position.z > camera.target.z);
    }
    const tuck = runs[10];
    const jump = firstLeg(tuck.course);
    const camera = new SkiCamera();
    camera.start(tuck.rig, true);
    for (const frame of tuck.path) {
      camera.follow(jump, [], frame, null, 0, 20);
      if (frame.tick !== 105) continue;
      const view = camera.position.clone().sub(camera.target).normalize();
      assert.ok(view.y > 0.84 && view.z < -0.3, "show the bases from the side");
    }
    assert.ok(camera.position.z > camera.target.z);
  });
}
