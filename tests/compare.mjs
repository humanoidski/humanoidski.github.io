// Run tests/reference.py first and pass the same temporary directory here.
import assert from "node:assert/strict";
import { readFile, readdir } from "node:fs/promises";
import { join } from "node:path";
import { tricks, wallTricks } from "../src/program.js";
import { engine, loadRobot, Simulation } from "../src/simulation.js";
import { get } from "./node.mjs";
const root = process.argv[2];
const core = await engine(get);
const floats = async (file) => new Float32Array(Uint8Array.from(await readFile(file)).buffer);
const cache = new Map();
const traces = (await readdir(root)).filter((p) => p.endsWith(".json")).sort();
assert.ok(traces.length, "No reference traces found");
for (const file of traces) {
  const meta = JSON.parse(await readFile(join(root, file), "utf8"));
  const name = file.replace(/\.json$/, "");
  const { robot, steps, stride, scores } = meta;
  if (!cache.has(robot)) cache.set(robot, await loadRobot(robot, get));
  assert.equal(cache.get(robot).meta.checkpoint, meta.checkpoint, name + " checkpoint");
  const sim = new Simulation(core, cache.get(robot), { ...meta, sample: false });
  const n = sim.rig.pose.length;
  const data = await floats(join(root, name + ".f32"));
  const depth = await floats(join(root, name + ".depth"));
  assert.equal(data.length, steps * stride, name + " sensors");
  assert.equal(depth.length, Math.ceil(steps / 2) * 576, name + " depth");
  let max = 0,
    peak = 0,
    total = 0;
  for (let i = 0; i < steps; i++) {
    const row = data.subarray(i * stride, (i + 1) * stride);
    sim.sensor.set(row.subarray(0, n));
    sim.sensor.set(row.subarray(n, 2 * n), 31);
    sim.sensor.set(row.subarray(2 * n, 2 * n + 6), 62);
    if (i % 2 === 0) sim.depth.set(depth.subarray(288 * i, 288 * i + 576));
    sim.api.control();
    for (let j = 0; j < n; j++) {
      const error = Math.abs(sim.command[j] - row[2 * n + 6 + j]);
      if (error > max) {
        max = error;
        peak = i;
      }
      total += error;
    }
  }
  const ticks = [
    scores.decision_tick,
    scores.recovery_tick,
    scores.carve_tick,
    scores.brake_tick,
    scores.first_decision_tick,
    scores.second_decision_tick,
  ].map((t) => t ?? -1);
  const actual = [2, 4, 5, 6, 10, 11].map((k) => sim.status[k]);
  if (meta.course === "big-air") assert.equal(tricks[sim.status[3]], scores.mode, name);
  if (meta.course === "halfpipe") {
    assert.equal(wallTricks[0][sim.status[8]], scores.first_choice, name);
    assert.equal(wallTricks[1][sim.status[9]], scores.second_choice, name);
  }
  const ok = ticks.every((t, i) => actual[i] === t) && max < 0.00001 && Number.isFinite(total);
  console.log(
    ok ? "PASS" : "FAIL",
    name,
    "peak",
    max.toExponential(3),
    "tick",
    peak,
    "mean",
    (total / n / steps).toExponential(3),
    actual.join(","),
    ok ? "" : ticks.join(","),
  );
  if (!ok) process.exitCode = 1;
  sim.dispose();
}
