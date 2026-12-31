export const slots = 3;
export const robots = ["g1", "t2", "h2"];
export const tricks = [
  "straight",
  "tuck",
  "spread",
  "shifty",
  "frontflip",
  "backflip",
  "360",
  "720",
];
export const wallTricks = [
  ["spread", "daffy"],
  ["shifty", "tuck"],
];
export const courseNames = {
  "big-air": "Big air",
  halfpipe: "Halfpipe",
  moguls: "Moguls",
  carving: "Carving",
  slalom: "Short turns",
  downhill: "Downhill",
};
export const moves = {
  straight: "Straight air",
  tuck: "Cross tuck",
  spread: "Spread",
  shifty: "Shifty",
  frontflip: "Front flip",
  backflip: "Backflip",
  360: "360°",
  720: "720°",
  daffy: "Daffy",
};
export const wallMoves = { ...moves, tuck: "Tuck", "": "Auto" };
export const order = Object.keys(courseNames);
export const hasRunout = (course) => course === "big-air" || course === "halfpipe";

const skills = [...tricks, ...order.filter((course) => course !== "big-air")];
export function randomSkill(plan, draw = Math.random(), walls = []) {
  const excluded = new Set();
  for (const run of plan) {
    excluded.add(run.trick || run.course);
    if (run.linkCarving) excluded.add("carving");
    for (const trick of run.walls || []) if (trick) excluded.add(trick);
  }
  if (walls.some((trick) => excluded.has(trick))) excluded.add("halfpipe");
  // Only the explicit carving button can extend an existing slope.
  if (canLinkCarving(plan)) excluded.add("carving");
  const choices = skills.filter((skill) => !excluded.has(skill));
  return choices[Math.floor(draw * choices.length)];
}

export function fillRandom(plan, walls = [], draw = Math.random) {
  while (plan.length < slots) {
    enqueue(plan, randomSkill(plan, draw(), walls), walls[0], walls[1]);
  }
}

export function label({ course, trick, walls, linkCarving }) {
  let name = trick ? moves[trick] : courseNames[course];
  if (walls?.some(Boolean)) name += " · " + walls.map((t) => wallMoves[t]).join(" → ");
  return linkCarving ? name + " → Carving" : name;
}

export function pastCarve(frame) {
  // Glide and brake are separate, consecutive phases of the runout.
  return !frame.joining && (frame.finished || Boolean(frame.status[15]) || frame.status[6] >= 0);
}

// Read the current queue at playback time so live edits also change the finish.
export function shouldAdvance(plan, cursor, frame) {
  if (frame.joining || cursor + 1 >= plan.length) return false;
  // Hand off on landing recovery or after an explicitly requested carve.
  if (plan[cursor].linkCarving) return pastCarve(frame);
  return frame.finished || frame.status[5] >= 0;
}

// One tick is 20 ms. Refill the live buffer at 100 ms and cap it at 300 ms.
export function playbackRequest(plan, cursor, frame, frames) {
  if (plan?.[cursor + 1]) {
    const ready = (f) => shouldAdvance(plan, cursor, f);
    const exit = frame && ready(frame) ? frame : frames.find(ready);
    if (exit) return { exit };
  }
  if (frames.length > 5 || (frames.at(-1) ?? frame)?.finished) return null;
  return { count: 10 };
}

export function canLinkCarving(plan, firstEditable = 0) {
  const last = plan.at(-1);
  return plan.length > firstEditable && !last.linkCarving && hasRunout(last.course);
}

export function enqueue(plan, skill, first, second, firstEditable = 0) {
  if (skill === "carving" && canLinkCarving(plan, firstEditable)) {
    plan[plan.length - 1] = { ...plan.at(-1), linkCarving: true };
    return;
  }
  if (plan.length >= slots) return;
  if (skill === "halfpipe") plan.push({ course: skill, walls: [first, second] });
  else if (Object.hasOwn(courseNames, skill)) plan.push({ course: skill });
  else plan.push({ course: "big-air", trick: skill });
}

export function decisions(status, run) {
  const { course } = run;
  const [, mode, commit, jump, recovery, carve, stop, , first, second, , , , , , glide] = status;
  const stages = [];
  if (commit < 0) return { phase: "Reading the slope", stages };
  if (course === "halfpipe") {
    if (first >= 0) stages.push(wallMoves[wallTricks[0][first]]);
    if (second >= 0) stages.push(wallMoves[wallTricks[1][second]]);
    if (!stages.length) return { phase: "Approaching the wall", stages };
  } else if (jump >= 0) {
    stages.push(moves[tricks[jump]]);
  } else if (mode < 8) {
    const technique = ["downhill", "carving", "slalom", "moguls"][Math.floor(mode / 2)];
    stages.push(courseNames[technique]);
  }
  if (recovery >= 0 && carve < 0) return { phase: "Landing", stages };
  if (carve >= 0) stages.push("Carving");
  if (stop >= 0) stages.push("Hockey stop");
  return { phase: glide ? "Gliding" : stages.at(-1) || "Reading the slope", stages };
}
