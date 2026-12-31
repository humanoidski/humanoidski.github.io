import assert from "node:assert/strict";
import { test } from "node:test";
import {
  decisions,
  enqueue,
  fillRandom,
  label,
  playbackRequest,
  randomSkill,
  shouldAdvance,
} from "../src/program.js";

const samples = Array.from({ length: 130 }, (_, i) => i / 130);
const choices = (plan, walls) => new Set(samples.map((draw) => randomSkill(plan, draw, walls)));

test("Random can pick every concrete skill", () => {
  const all = choices([]);
  assert.deepEqual(
    all,
    new Set([
      "downhill",
      "carving",
      "slalom",
      "moguls",
      "halfpipe",
      "straight",
      "tuck",
      "shifty",
      "spread",
      "frontflip",
      "backflip",
      "360",
      "720",
    ]),
  );
  assert.notEqual(randomSkill([], 1 - Number.EPSILON), undefined);
});

test("every random three-slot sequence has three distinct skills", () => {
  for (const first of choices([])) {
    const plan = [];
    enqueue(plan, first);
    for (const second of choices(plan)) {
      assert.notEqual(second, first);
      const pair = plan.slice();
      enqueue(pair, second);
      for (const third of choices(pair)) {
        assert.equal(new Set([first, second, third]).size, 3, [first, second, third].join(", "));
      }
    }
  }
});

test("Random respects manual picks, linked carving and removals across the entire queue", () => {
  for (const first of ["720", "halfpipe"]) {
    const plan = [];
    enqueue(plan, first, "spread", "tuck");
    enqueue(plan, "carving");
    enqueue(plan, "moguls");
    const remaining = choices(plan);
    assert.ok(!remaining.has(first));
    assert.ok(!remaining.has("moguls"));
    assert.ok(!remaining.has("carving"));
    if (first === "halfpipe") {
      assert.ok(!remaining.has("spread"));
      assert.ok(!remaining.has("tuck"));
    }
    plan.shift();
    const restored = choices([]);
    restored.delete("moguls");
    assert.deepEqual(choices(plan), restored);
  }
});

test("Random skips halfpipe if a configured wall trick is already queued", () => {
  const plan = [];
  enqueue(plan, "tuck");
  enqueue(plan, "downhill");
  assert.ok(!choices(plan, ["daffy", "tuck"]).has("halfpipe"));
  assert.ok(choices(plan, ["", "shifty"]).has("halfpipe"));
});

test("one random tap fills all empty slots and keeps existing choices", () => {
  for (const first of [null, "slalom", "big-air", "backflip", "halfpipe", "carving", "downhill"]) {
    for (const draw of samples) {
      const plan = [];
      if (first) enqueue(plan, first);
      const saved = plan.slice();
      fillRandom(plan, [], () => draw);
      assert.deepEqual(plan.slice(0, saved.length), saved);
      assert.equal(plan.length, 3);
      assert.equal(new Set(plan.map(label)).size, 3);
      fillRandom(plan, [], () => assert.fail("a full plan needs no random draws"));
    }
  }
});

test("filling the last slot avoids a linked carve and selected wall tricks", () => {
  for (const draw of samples) {
    const plan = [];
    enqueue(plan, "720");
    enqueue(plan, "carving");
    enqueue(plan, "halfpipe", "spread", "tuck");
    fillRandom(plan, [], () => draw);
    assert.equal(plan.length, 3);
    assert.ok(!["720", "spread", "tuck"].includes(plan[2].trick));
    assert.ok(!["carving", "halfpipe"].includes(plan[2].course));
  }
});

test("short turns and carving use their own slopes in the same sequence", () => {
  const plan = [];
  enqueue(plan, "slalom");
  const playing = plan.slice();
  enqueue(plan, "carving");
  assert.deepEqual(plan, [{ course: "slalom" }, { course: "carving" }]);
  assert.deepEqual(plan.map(label), ["Short turns", "Carving"]);
  assert.equal(label(playing[0]), "Short turns");
  const status = new Float32Array(32);
  status.fill(-1, 3, 12);
  status[1] = 4;
  assert.deepEqual(decisions(status, plan[0]).stages, ["Short turns"]);
  status[1] = 2;
  assert.deepEqual(decisions(status, plan[1]).stages, ["Carving"]);
  assert.ok(!choices(plan).has("carving"));
  assert.ok(!choices(plan).has("slalom"));
});

test("big air distinguishes the spread from crossed skis and the halfpipe tuck", () => {
  const plan = [];
  enqueue(plan, "spread");
  enqueue(plan, "tuck");
  enqueue(plan, "halfpipe", "spread", "tuck");
  assert.deepEqual(plan.map(label), ["Spread", "Cross tuck", "Halfpipe · Spread → Tuck"]);
});

test("the timeline shows choices only after the policy makes them", () => {
  const plan = [];
  enqueue(plan, "big-air");
  enqueue(plan, "720");
  enqueue(plan, "halfpipe", "", "tuck");
  assert.deepEqual(plan, [
    { course: "big-air" },
    { course: "big-air", trick: "720" },
    { course: "halfpipe", walls: ["", "tuck"] },
  ]);
  assert.equal(label(plan[2]), "Halfpipe · Auto → Tuck");
  const status = new Float32Array(32);
  status.fill(-1, 2, 12);
  assert.deepEqual(decisions(status, plan[2]).stages, []);
  status[2] = 1;
  status[8] = 1;
  assert.deepEqual(decisions(status, plan[2]).stages, ["Daffy"]);
  status[9] = 1;
  status[5] = 290;
  status[6] = 560;
  assert.deepEqual(decisions(status, plan[2]).stages, ["Daffy", "Tuck", "Carving", "Hockey stop"]);
});

test("live edits leave past and current runs alone and can link upcoming turns", () => {
  const plan = [{ course: "big-air" }];
  enqueue(plan, "carving", "", "", 1);
  assert.deepEqual(plan, [{ course: "big-air" }, { course: "carving" }]);
  enqueue(plan, "backflip", "", "", 1);
  enqueue(plan, "carving", "", "", 1);
  assert.equal(label(plan.at(-1)), "Backflip → Carving");
});

test("a queued stunt hands off after recovery and the last one keeps its stop", () => {
  const plan = [];
  enqueue(plan, "backflip");
  enqueue(plan, "halfpipe", "daffy", "tuck");
  const status = new Float32Array(32);
  status.fill(-1, 2, 12);
  const frame = { status, finished: false };
  status[4] = 168;
  assert.equal(shouldAdvance(plan, 0, frame), false);
  status[5] = 193;
  assert.equal(shouldAdvance(plan, 0, frame), true);
  assert.equal(shouldAdvance(plan, 1, frame), false);
  plan.pop();
  assert.equal(shouldAdvance(plan, 0, frame), false);
  enqueue(plan, "moguls");
  assert.equal(shouldAdvance(plan, 0, frame), true);
  status[6] = 626;
  assert.equal(shouldAdvance(plan, 0, frame), true);
  assert.equal(shouldAdvance(plan, 1, { status, finished: true }), false);
});

test("an explicit carve stays with the landing through edge release", () => {
  const plan = [];
  enqueue(plan, "720");
  enqueue(plan, "carving");
  enqueue(plan, "halfpipe", "spread", "shifty");
  enqueue(plan, "carving");
  enqueue(plan, "carving");
  assert.deepEqual(plan.map(label), [
    "720° → Carving",
    "Halfpipe · Spread → Shifty → Carving",
    "Carving",
  ]);
  for (const i of [0, 1]) {
    const status = new Float32Array(32);
    status[5] = 195;
    status[6] = -1;
    assert.equal(shouldAdvance(plan, i, { status }), false);
    status[15] = 1;
    assert.equal(shouldAdvance(plan, i, { status }), true);
    status[15] = 0;
    status[6] = 630;
    assert.equal(shouldAdvance(plan, i, { status }), true);
  }
});

test("ground skills only advance at the course finish", () => {
  const plan = [];
  for (const skill of ["slalom", "carving", "downhill", "moguls"]) enqueue(plan, skill);
  const status = new Float32Array(32);
  status.fill(-1, 3, 12);
  for (const i of [0, 1]) {
    assert.equal(shouldAdvance(plan, i, { status, finished: false }), false);
    assert.equal(shouldAdvance(plan, i, { status, finished: true }), true);
  }
});

test("three slopes stream with the same bounded buffer as a single run", () => {
  const plan = [{ course: "big-air" }, { course: "halfpipe" }, { course: "moguls" }];
  const flying = { status: { 5: -1 }, finished: false };
  const landing = { status: { 5: 190 }, finished: false };
  for (const queue of [null, plan]) {
    for (let n = 0; n <= 15; n++) {
      const request = playbackRequest(queue, 0, flying, Array(n).fill(flying));
      assert.deepEqual(request, n <= 5 ? { count: 10 } : null);
    }
  }
  const frames = [flying, landing];
  assert.equal(playbackRequest(plan, 0, flying, frames).exit, landing);
  assert.equal(playbackRequest(plan, 0, landing, []).exit, landing);
  plan.length = 1;
  assert.deepEqual(playbackRequest(plan, 0, landing, []), { count: 10 });
  assert.equal(playbackRequest(plan, 0, { finished: true }, []), null);
});

test("the queue has three slots, with linked carves using the existing slope", () => {
  const plan = [];
  for (const skill of ["720", "720", "backflip", "moguls", "halfpipe", "downhill"])
    enqueue(plan, skill);
  assert.deepEqual(plan.map(label), ["720°", "720°", "Backflip"]);
  enqueue(plan, "carving");
  assert.deepEqual(plan.map(label), ["720°", "720°", "Backflip → Carving"]);
  enqueue(plan, "carving");
  assert.equal(plan.length, 3);
  plan.splice(1, 1);
  enqueue(plan, "moguls");
  assert.deepEqual(plan.map(label), ["720°", "Backflip → Carving", "Moguls"]);
});
