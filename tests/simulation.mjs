import { engine, loadRobot, Simulation } from "../src/simulation.js";
import { robots, shouldAdvance, tricks, wallTricks } from "../src/program.js";
import { get } from "./node.mjs";

const core = await engine(get);
const cases = [
  ...["carving", "downhill", "slalom", "moguls", "hockey-stop"].map((course) => ({ course })),
  ...[null, ...tricks].map((trick) => ({ course: "big-air", trick })),
  { course: "halfpipe" },
  ...wallTricks[0].flatMap((a) =>
    wallTricks[1].map((b) => ({ course: "halfpipe", walls: [a, b] })),
  ),
];

function run(sim, runOptions) {
  const { rig, model: m, data: d, api, course } = sim;
  const linked = course.name === "big-air" || !!course.pipe;
  const stop = linked || course.name === "hockey-stop";
  const { geom_bodyid, geom_size, jnt_range } = m;
  const bodies = [];
  for (let i = 0; i < m.ngeom; ++i) {
    const b = geom_bodyid[i];
    if (b > 0 && !rig.poles.includes(b) && !rig.skis.includes(b)) bodies.push(i);
  }
  let margin = 100,
    rate = 0,
    effort = 0,
    gap = 100,
    contacts = 0;
  let holdSpeed = 0,
    travel = 0,
    posture = 1,
    support = 1e6;
  const q = d.qpos,
    v = d.qvel,
    force = d.actuator_force,
    pos = d.geom_xpos,
    mat = d.geom_xmat;
  const maxTicks = Math.round(course.duration * 50);
  sim.audit = () => {
    for (let i = 0; i < m.nu; ++i) {
      margin = Math.min(margin, q[i + 7] - jnt_range[2 * i + 2], jnt_range[2 * i + 3] - q[i + 7]);
      rate = Math.max(rate, Math.abs(v[i + 6]) / rig.rates[i]);
      effort = Math.max(effort, Math.abs(force[i]) / rig.effort[i]);
    }
    contacts += d.ncon;
    for (const i of bodies) {
      const k = i * 3,
        j = i * 9;
      for (let sign = -1; sign <= 1; sign++) {
        const h = geom_size[k + 1] * sign;
        gap = Math.min(
          gap,
          api.clearance(
            pos[k] + mat[j + 2] * h,
            pos[k + 1] + mat[j + 5] * h,
            pos[k + 2] + mat[j + 8] * h,
          ) - geom_size[k],
        );
      }
    }
  };
  let turnTicks = 0,
    previousBinding,
    minHeading = Infinity,
    maxHeading = -Infinity;
  const initial = [];
  const next = { course: "moguls" };
  const direct = [runOptions, next];
  const withCarve = [{ ...runOptions, linkCarving: true }, next];
  let landingExit = -1,
    carveExit = -1,
    exitSpeed = Infinity,
    exitLoad = Infinity;
  const grade = course.pieces.at(-1)[2];
  while (true) {
    sim.decide();
    if (linked) {
      // Measure both queue choices on the same trajectory, then keep running
      // to verify that a terminal landing still brakes and holds.
      if (landingExit < 0 && shouldAdvance(direct, 0, sim)) landingExit = sim.tick;
      if (carveExit < 0 && shouldAdvance(withCarve, 0, sim)) carveExit = sim.tick;
      if (sim.tick === landingExit || sim.tick === carveExit) {
        exitSpeed = Math.min(exitSpeed, Math.hypot(v[0], v[1], v[2]));
        exitLoad = Math.min(exitLoad, sim.loads[0] + sim.loads[1]);
      }
    }
    if (course.name === "slalom" || course.name === "carving") {
      const mode = course.name === "slalom" ? 4 : 2;
      if (sim.status[1] === mode + Number(sim.right)) turnTicks++;
      // Measure the ski track on the slope. The pelvis can lean into the next turn early.
      const binding = [0, 1, 2].map(
        (i) => (d.xipos[3 * rig.skis[0] + i] + d.xipos[3 * rig.skis[1] + i]) / 2,
      );
      if (previousBinding) {
        const [dx, dy, dz] = binding.map((value, i) => value - previousBinding[i]);
        const heading = Math.atan2(dy, (dx + grade * dz) / Math.hypot(1, grade));
        minHeading = Math.min(minHeading, heading);
        maxHeading = Math.max(maxHeading, heading);
      }
      previousBinding = binding;
    }
    if (stop && sim.tick >= maxTicks - 100) {
      holdSpeed = Math.max(holdSpeed, Math.hypot(v[0], v[1], v[2]));
      support = Math.min(support, sim.loads[0] + sim.loads[1]);
      posture = Math.min(posture, d.xmat[rig.torso * 9 + 8]);
      for (const id of rig.skis) {
        const x = (d.xipos[3 * id] + grade * d.xipos[3 * id + 2]) / Math.hypot(1, grade),
          y = d.xipos[3 * id + 1];
        initial[id] ??= [x, y];
        travel = Math.max(travel, Math.hypot(x - initial[id][0], y - initial[id][1]));
      }
    }
    if (
      sim.tick === maxTicks ||
      q[0] >= course.finish ||
      Math.abs(q[1]) > course.width / 2 - 0.5 ||
      q[2] - api.height(q[0], q[1]) < 0.22 ||
      (!stop && v[0] < 1.2)
    )
      break;
    sim.move();
  }
  const weight = m.body_mass.reduce((a, b) => a + b, 0) * 9.81;
  const physical = margin >= 0 && rate <= 1 && effort <= 1.00001 && contacts === 0 && gap > 0;
  const motion = stop
    ? sim.tick === maxTicks &&
      holdSpeed < 0.35 &&
      travel < 0.0025 &&
      posture > 0.85 &&
      support > 0.5 * weight &&
      sim.status[6] > 0 &&
      (!linked || sim.status[5] > 0)
    : q[0] >= course.finish;
  const wall = course.pipe ? sim.status[10] > 0 && sim.status[11] > sim.status[10] : true;
  const turns =
    (course.name !== "slalom" && course.name !== "carving") ||
    (turnTicks >= 100 &&
      turnTicks + sim.status[2] === sim.tick + 1 &&
      maxHeading - minHeading > 0.4);
  const handoff =
    !linked ||
    (sim.status[4] > 0 &&
      landingExit > sim.status[4] &&
      landingExit === sim.status[5] &&
      carveExit > landingExit &&
      carveExit < sim.status[6] &&
      exitSpeed > 5 &&
      exitLoad > 0);
  return {
    ok: physical && motion && wall && turns && handoff,
    landingExit,
    carveExit,
    exitSpeed,
    exitLoad,
    turns,
    turnTicks,
    minHeading,
    maxHeading,
    physical,
    motion,
    wall,
    margin,
    rate,
    effort,
    contacts,
    gap,
    travel,
    holdSpeed,
    posture,
    support,
    x: q[0],
    y: q[1],
    tick: sim.tick,
  };
}

let n = 0,
  failed = 0;
const filter = process.argv[2] || "";
for (const robot of robots) {
  const data = await loadRobot(robot, get);
  for (const opt of cases)
    for (const right of [false, true]) {
      const label = [
        robot,
        opt.course,
        opt.trick || opt.walls?.join("+") || "auto",
        right ? "right" : "left",
      ].join("/");
      if (!label.includes(filter)) continue;
      const sim = new Simulation(core, data, { ...opt, right, sample: false });
      const result = run(sim, opt);
      const request = opt.trick
        ? sim.status[3] === tricks.indexOf(opt.trick)
        : opt.walls
          ? opt.walls.every((v, i) => sim.status[i + 8] === wallTricks[i].indexOf(v))
          : true;
      const ok = result.ok && request;
      console.log(
        ok ? "PASS" : "FAIL",
        label,
        sim.status.slice(1, 12).join(","),
        ok ? result.travel.toExponential(2) : JSON.stringify(result),
      );
      if (!ok) ++failed;
      ++n;
      sim.dispose();
    }
}
console.log(n - failed, "/", n, "closed-loop WASM runs passed");
if (failed || !n) process.exitCode = 1;
