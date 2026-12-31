import {
  canLinkCarving,
  courseNames,
  decisions,
  enqueue,
  fillRandom,
  hasRunout,
  label,
  moves,
  order,
  pastCarve,
  playbackRequest,
  shouldAdvance,
  slots,
  wallMoves,
  wallTricks,
} from "./program.js";

const el = (id) => document.getElementById(id);
const select = (id, key, value) => {
  for (const button of el(id).querySelectorAll("button")) {
    button.setAttribute("aria-pressed", String(button.dataset[key] === value));
  }
};
function icon(button, name, description) {
  button.querySelector("use").setAttribute("href", "#" + name);
  button.setAttribute("aria-label", description);
  button.title = description;
}

const reduced = matchMedia("(prefers-reduced-motion: reduce)").matches;
function film() {
  const movie = el("hero"),
    toggle = el("film-toggle");
  if (matchMedia("(max-width: 700px)").matches) movie.poster = "assets/poster-mobile.webp";
  const starts = [0, 3.6, 6.8, 10, 13.2];
  const clips = ["G1 / Carving", "T2 / Backflip", "G1 / Moguls", "H2 / 720°"];
  const chapters = [...document.querySelectorAll(".chapters button")];
  let play = true,
    visible = true;
  const update = () => {
    const t = movie.currentTime;
    let scene = 0;
    chapters.forEach((chapter, i) => {
      if (t >= starts[i]) scene = i;
      const progress = (t - starts[i]) / (starts[i + 1] - starts[i]);
      chapter.style.setProperty("--progress", Math.max(0, Math.min(progress, 1)));
    });
    el("caption").textContent = clips[scene];
  };
  const sync = () => {
    if (visible && play && !document.hidden) {
      movie.play().catch((error) => {
        if (error.name === "AbortError") return;
        play = false;
        icon(toggle, "play", "Play film");
      });
    } else movie.pause();
    icon(toggle, play ? "pause" : "play", play ? "Pause film" : "Play film");
  };
  toggle.onclick = () => {
    play = !play;
    sync();
  };
  chapters.forEach(
    (button, index) =>
      (button.onclick = () => {
        movie.currentTime = starts[index] + 0.001;
        update();
        play = true;
        sync();
      }),
  );
  movie.addEventListener("timeupdate", update);
  document.addEventListener("visibilitychange", sync);
  new IntersectionObserver(([entry]) => {
    visible = entry.isIntersecting;
    sync();
  }).observe(movie);
  update();
}
film();

const paths = {
  "big-air": "M2 18q7 2 11-7v8h9M10 8q6-7 12 1m-4-.3L22 9l-.3-4",
  halfpipe: "M2 5q0 14 9 14h2q9 0 9-14M2 5h3m14 0h3",
  moguls: "M2 17q2-8 5-8t5 8m0 0q2-8 5-8t5 8M7 6q2-3 5-3t5 3",
  carving: "M16 3C4 4 3 9 12 12s8 8-4 9M19 5c-8 0-10 3-6 4",
  slalom: "M16 3C3 4 5 7 13 8s7 4-1 5-9 4-1 5 8 2 3 4M4 9h1m14 5h1",
  downhill: "M2 18 9 6l5 7 3-5 5 10M6.5 10l2.5 1.5L11 9",
};
const buttonIcon = (name, extra = "") =>
  '<svg class="icon ' + extra + '"><use href="#' + name + '"/></svg>';
const courses = el("courses");
for (const key of order) {
  const button = document.createElement("button");
  button.dataset.course = key;
  button.innerHTML =
    '<svg class="icon path" viewBox="0 0 24 24"><path d="' +
    paths[key] +
    '"/></svg>' +
    courseNames[key] +
    buttonIcon("check", "tick");
  button.onclick = () => {
    schedule = order.map((course) => ({ course }));
    start(order.indexOf(key));
  };
  courses.append(button);
}

for (const [group, choices] of [
  [
    "jumps",
    ["backflip", "frontflip", "360", "720", "tuck", "shifty", "spread", "straight", "big-air"],
  ],
  ["turns", ["slalom", "carving", "moguls", "downhill"]],
]) {
  for (const skill of choices) {
    const button = document.createElement("button");
    button.dataset.skill = skill;
    const text = skill === "big-air" ? "Auto trick" : courseNames[skill] || moves[skill];
    button.textContent = skill === "straight" ? "Straight" : text;
    button.setAttribute("aria-label", "Add " + text);
    button.title = "Add " + text;
    button.onclick = () => addSkill(skill, button);
    el(group).append(button);
  }
}
const walls = ["", ""];
wallTricks.forEach((choices, i) => {
  const id = i ? "wall-b" : "wall-a";
  for (const trick of ["", ...choices]) {
    const button = document.createElement("button");
    button.dataset.trick = trick;
    button.textContent = wallMoves[trick];
    button.onclick = () => {
      walls[i] = trick;
      select(id, "trick", trick);
    };
    el(id).append(button);
  }
  select(id, "trick", "");
});
el("add-pipe").onclick = (event) => addSkill("halfpipe", event.currentTarget);

let robot = "g1",
  mode = "auto",
  cursor = 0,
  runningChain = false;
let schedule = order.map((course) => ({ course }));
const plan = [];
el("random").onclick = (event) => addSkill("random", event.currentTarget);
let worker,
  viewer,
  modules,
  serial = 0,
  streams = [],
  active = false,
  loaded = false,
  visible = false;
let playing = !reduced,
  rate = 1,
  frame,
  clock = 0,
  then = 0,
  raf = 0;
let depthFrame,
  historyKey = null,
  doneAt = 0;

function courseLabel() {
  const run = schedule[cursor];
  el("course-label").textContent =
    robot.toUpperCase() +
    " / " +
    courseNames[run.course] +
    (runningChain ? " · " + (cursor + 1) + "/" + schedule.length : "");
}
function firstEditable() {
  if (!runningChain) return 0;
  // Aerial runs already contain a carve, so it can still be linked during flight.
  const canLink = hasRunout(schedule[cursor].course) && (!frame || !pastCarve(frame));
  return cursor + Number(!canLink);
}

const carve = el("turns").querySelector('[data-skill="carving"]');
function carvingButton() {
  const link = canLinkCarving(plan, firstEditable());
  carve.textContent = link ? "Link carving" : "Carving";
  carve.title = link ? "Link carving to slot " + plan.length : "Add Carving";
  carve.setAttribute("aria-label", carve.title);
  carve.disabled = plan.length >= slots && !link;
}

function queue() {
  const list = el("queue");
  list.replaceChildren();
  for (let i = 0; i < slots; ++i) {
    const item = document.createElement("li");
    const no = document.createElement("span");
    no.className = "mono";
    no.textContent = String(i + 1).padStart(2, "0");
    list.append(item);
    if (i >= plan.length) {
      item.className = "empty";
      item.setAttribute("aria-label", "Empty slot " + (i + 1));
      item.append(no);
      continue;
    }
    const name = label(plan[i]);
    const play = document.createElement("button");
    play.className = "play-item";
    play.title = "Play " + name;
    play.setAttribute("aria-label", "Play " + name + " at position " + (i + 1));
    play.onclick = () => playSequence(i);
    play.append(no, name);
    const remove = document.createElement("button");
    remove.className = "remove";
    remove.setAttribute("aria-label", "Remove " + name + " at position " + (i + 1));
    remove.title = "Remove";
    remove.innerHTML = buttonIcon("close");
    remove.onclick = () => {
      if (runningChain && i === cursor) leaveSequence();
      plan.splice(i, 1);
      if (runningChain && i < cursor) --cursor;
      queue();
    };
    if (runningChain && cursor === i) {
      item.setAttribute("aria-current", "step");
      item.classList.add("active");
      remove.hidden = playing || !frame?.finished;
    }
    item.append(play, remove);
  }
  el("count").textContent = "Sequence · " + plan.length + "/" + slots;
  for (const button of el("chain").querySelectorAll("button"))
    button.disabled = plan.length >= slots;
  carvingButton();
  el("start").disabled = el("clear").disabled = !plan.length;
  el("start").querySelector("span").textContent = !runningChain
    ? "Run sequence"
    : frame?.finished
      ? "Replay sequence"
      : "Restart sequence";
  if (runningChain && frame) courseLabel();
  if (loaded) {
    seekAhead();
    redraw();
  }
}
function addSkill(skill, button) {
  if (!reduced)
    button.animate([{ backgroundColor: "#ffdacb", color: "#932900", borderColor: "#ff9066" }, {}], {
      duration: 450,
      easing: "ease-out",
    });
  const extend = runningChain && !playing && frame?.finished && cursor === plan.length - 1;
  if (extend && frame.speed < 0.23) leaveSequence();
  if (skill === "random") fillRandom(plan, walls);
  else enqueue(plan, skill, walls[0], walls[1], firstEditable());
  queue();
  if (extend && runningChain) setPlaying(true);
}
function playSequence(i) {
  if (!plan.length) return;
  schedule = plan;
  runningChain = true;
  start(i);
  el("viewport").scrollIntoView({ block: innerWidth < 871 ? "start" : "nearest" });
}
function leaveSequence() {
  setPlaying(false);
  schedule = [plan[cursor]];
  runningChain = false;
  cursor = 0;
  courseLabel();
}
el("clear").onclick = () => {
  if (runningChain) leaveSequence();
  plan.length = 0;
  queue();
};
el("start").onclick = () => playSequence(0);
queue();
for (const button of el("modes").querySelectorAll("button"))
  button.onclick = () => {
    if (mode === button.dataset.mode) return;
    mode = button.dataset.mode;
    select("modes", "mode", mode);
    el("chain").hidden = el("sequence").hidden = mode !== "chain";
    el("auto").hidden = mode !== "auto";
    if (mode === "auto") {
      runningChain = false;
      schedule = order.map((course) => ({ course }));
      start(0);
    } else {
      queue();
      const view = el("viewport");
      const target = innerWidth < 871 ? el("sequence") : view.parentElement;
      target.scrollIntoView({ block: "nearest" });
    }
  };
for (const button of el("robots").querySelectorAll("button"))
  button.onclick = () => {
    if (robot === button.dataset.robot) return;
    robot = button.dataset.robot;
    select("robots", "robot", robot);
    start(cursor);
  };

const ctx = el("depth").getContext("2d", { alpha: false });
const pixels = ctx.createImageData(32, 18);
const colors = [
  [15, 28, 47],
  [34, 64, 129],
  [26, 134, 185],
  [42, 195, 179],
  [187, 229, 126],
  [255, 220, 94],
];
function depth(image) {
  if (!image) return;
  for (let i = 0; i < image.length; ++i) {
    const v =
      image[i] > 0 ? 1 + 4 * Math.min(0.9999, Math.max(0, (1 / image[i] - 0.167) / 1.15)) : 0;
    const lo = Math.floor(v),
      t = v - lo;
    for (let k = 0; k < 3; k++)
      pixels.data[i * 4 + k] = colors[lo][k] * (1 - t) + colors[lo + 1][k] * t;
    pixels.data[i * 4 + 3] = 255;
  }
  ctx.putImageData(pixels, 0, 0);
}
function telemetry() {
  el("hud").classList.toggle("linking", Boolean(frame.joining));
  if (frame.joining) {
    if (historyKey !== "joining") {
      historyKey = "joining";
      el("depth-rate").textContent = "Held";
      el("speed").textContent = "–";
      el("phase").textContent = "Linking runs";
      el("decisions").textContent = "Next · " + label(schedule[cursor]);
    }
    return;
  }
  if (el("depth-rate").textContent !== "25 Hz") el("depth-rate").textContent = "25 Hz";
  if (depthFrame) {
    depth(depthFrame);
    depthFrame = null;
  }
  const run = schedule[cursor];
  const course = run.course;
  const { phase, stages } = decisions(frame.status, run);
  const complete = !playing && frame.finished && runningChain && cursor === schedule.length - 1;
  const text = frame.fall
    ? "Run ended"
    : complete
      ? "Sequence complete"
      : frame.stopped
        ? "Stopped"
        : phase;
  if (el("phase").textContent !== text) el("phase").textContent = text;
  const speed = String(Math.round(frame.speed * 3.6));
  if (el("speed").textContent !== speed) el("speed").textContent = speed;
  const line = stages.length ? stages.join("|") : phase;
  if (line === historyKey) return;
  historyKey = line;
  el("decisions").replaceChildren();
  if (stages.length) {
    const badge = document.createElement("span");
    badge.className = "mono origin";
    const wall = frame.status[9] >= 0 ? 1 : 0;
    const requested = run.trick || run.walls?.[wall];
    const tick = course === "halfpipe" ? frame.status[10 + wall] : frame.status[2];
    badge.textContent =
      (requested ? "Requested" : "Auto") + " · " + (tick * 0.02).toFixed(2) + " s";
    badge.title = "Time of the latest skill choice in this run";
    el("decisions").append(badge);
  }
  for (const stage of stages.length ? stages : [phase]) {
    const item = document.createElement("span");
    item.textContent = stage;
    if (el("decisions").childElementCount > 1)
      el("decisions").insertAdjacentHTML("beforeend", buttonIcon("forward"));
    el("decisions").append(item);
  }
}

function redraw() {
  if (!raf && visible && !document.hidden) raf = requestAnimationFrame(render);
}
function seekAhead() {
  if (!loaded) return;
  const run = runningChain ? schedule[cursor + 1] : null;
  if (streams[1] && streams[1].run !== run) {
    worker.postMessage({ kind: "dispose", id: streams.pop().id });
    viewer.discard(0);
  }
  const current = streams[0];
  if (current.busy || streams[1]) return;
  const request = playbackRequest(runningChain ? schedule : null, cursor, frame, current.frames);
  if (!request) return;
  const { exit, count } = request;
  if (!exit) {
    current.busy = true;
    worker.postMessage({ kind: "advance", id: current.id, count });
    return;
  }
  // The connector needs only the entry pose. Keep the active simulation alive
  // until handoff so deleting the next slope can still restore a full runout.
  const right =
    run.course === "halfpipe" && Math.abs(exit.velocity[1]) > 1
      ? exit.velocity[1] < 0
      : Math.random() < 0.5;
  const id = ++serial;
  streams.push({ id, run, exit, frames: [], busy: true });
  worker.postMessage({ kind: "start", id, options: { ...run, robot, right }, count: 1 });
}

function render(time) {
  raf = 0;
  if (!visible || !loaded || document.hidden || (!frame && !streams[0].frames.length)) return;
  if (!frame) {
    el("load").hidden = true;
    courseLabel();
  }
  const elapsed = playing && then ? Math.max(0, Math.min(120, time - then)) * rate : 0;
  then = time;
  clock += elapsed;
  while (!frame || clock >= 20) {
    if (frame && runningChain && shouldAdvance(schedule, cursor, frame)) {
      if (!viewer.pending.length) break;
      worker.postMessage({ kind: "dispose", id: streams.shift().id });
      streams[0].frames.unshift(...viewer.advance());
      historyKey = null;
      doneAt = 0;
      ++cursor;
      // Mark the new item active after consuming its first display frame.
      courseLabel();
    }
    if (!streams[0].frames.length) break;
    if (frame) clock -= 20;
    const previous = frame;
    frame = streams[0].frames.shift();
    if (runningChain && previous && !pastCarve(previous) && pastCarve(frame)) carvingButton();
    viewer.record(frame);
    if (frame.joining && historyKey === null) {
      queue();
      historyKey = "";
    }
    if (frame.depth) depthFrame = frame.depth;
  }
  seekAhead();
  const atExit = runningChain && shouldAdvance(schedule, cursor, frame);
  const next = atExit ? viewer.pending[0]?.frames[0] : streams[0].frames[0];
  if (!next) clock = Math.min(20, clock);
  viewer.draw(frame, next, clock / 20, elapsed);
  if (!atExit) telemetry();
  if (frame.finished && playing && !atExit) {
    if (!doneAt) doneAt = time;
    if (time - doneAt > 800) {
      if (mode === "chain") {
        setPlaying(false);
        queue();
        return;
      }
      start((cursor + 1) % schedule.length);
      return;
    }
  }
  // A worker message wakes playback when the buffer or next link is ready.
  if (playing && (next || (frame.finished && !atExit))) redraw();
}
function setPlaying(on) {
  playing = on;
  then = 0;
  doneAt = 0;
  icon(el("toggle"), playing ? "pause" : "play", playing ? "Pause" : "Play");
  redraw();
}
function toggle() {
  if (!playing && mode === "chain" && !runningChain && plan.length) {
    playSequence(0);
    return;
  }
  if (!playing && frame?.finished && (!runningChain || cursor === schedule.length - 1)) {
    start(runningChain ? 0 : cursor);
    return;
  }
  setPlaying(!playing);
}
function errorMessage(error) {
  loaded = false;
  el("load").hidden = false;
  el("load-copy").textContent = "Couldn’t start the simulation. " + error.message;
  el("load").querySelector(".spinner").hidden = true;
  el("retry").hidden = false;
}

async function start(index, play = true) {
  active = true;
  const id = ++serial;
  cursor = index;
  const run = schedule[cursor];
  const options = { ...run, robot, right: Math.random() < 0.5 };
  historyKey = null;
  frame = depthFrame = null;
  el("phase").textContent = "Reading the slope";
  el("decisions").textContent = "Waiting for the first reading";
  for (const stream of streams) worker?.postMessage({ kind: "dispose", id: stream.id });
  streams = [{ id, run, frames: [], busy: true }];
  loaded = false;
  clock = 0;
  setPlaying(play);
  select("courses", "course", run.course);
  queue();
  el("load").hidden = !!viewer;
  el("load").querySelector(".spinner").hidden = false;
  el("load-copy").textContent = "Loading " + robot.toUpperCase() + " in MuJoCo";
  el("retry").hidden = true;
  const slow = setTimeout(() => {
    if (id === streams[0].id && !loaded) el("load").hidden = false;
  }, 350);
  try {
    if (!worker) {
      worker = new Worker(new URL("./worker.js", import.meta.url), { type: "module" });
      worker.onerror = (event) => {
        errorMessage(new Error(event.message || "The physics worker did not load."));
        worker.terminate();
        worker = null;
      };
    }
    modules ??= Promise.all([import("./viewer.js"), import("./athlete.js")]);
    const mesh = modules.then(([, module]) => module.displayMesh(robot));
    worker.onmessage = async ({ data }) => {
      const stream = streams.find((s) => s.id === data.id);
      if (!stream) return;
      if (data.kind === "error") {
        errorMessage(new Error(data.message));
        return;
      }
      if (data.kind === "rig" && stream.exit) {
        stream.course = data.course;
        return;
      }
      if (data.kind === "rig") {
        try {
          const [[{ Viewer }], bytes] = await Promise.all([modules, mesh]);
          if (id !== streams[0].id) return;
          if (!viewer) {
            viewer = new Viewer(el("world"), redraw);
            viewer.resetCamera(el("camera").value);
          }
          viewer.load(data.rig, data.course, bytes, runningChain);
          loaded = true;
          clearTimeout(slow);
        } catch (error) {
          if (id === streams[0].id) errorMessage(error);
          return;
        }
      }
      if (data.kind === "frames") {
        if (stream.exit) {
          viewer.preview(stream.exit, stream.course, data.frames[0]);
          stream.exit = null;
        }
        stream.busy = false;
        stream.frames.push(...data.frames);
      }
      seekAhead();
      redraw();
    };
    worker.postMessage({ kind: "start", id, options, count: 5 });
    await mesh;
  } catch (error) {
    if (id === streams[0].id) errorMessage(error);
  }
}

el("retry").onclick = () => start(cursor);
el("toggle").onclick = toggle;
el("replay").onclick = () => start(cursor);
el("skip").onclick = () => start((cursor + 1) % schedule.length);
el("rate").onclick = () => {
  rate = rate === 1 ? 0.5 : rate === 0.5 ? 0.25 : 1;
  el("rate").textContent = rate + "×";
};
el("camera").onchange = (event) => {
  const choice = event.target;
  el("camera-label").textContent = choice.selectedOptions[0].textContent;
  viewer?.resetCamera(choice.value);
};
el("depth-toggle").onclick = (event) => {
  const button = event.currentTarget;
  const enlarge = button.getAttribute("aria-pressed") !== "true";
  button.setAttribute("aria-pressed", String(enlarge));
  button.setAttribute("aria-label", enlarge ? "Shrink depth image" : "Enlarge depth image");
};
el("full").onclick = async () => {
  const view = el("viewport");
  if (document.fullscreenElement) {
    await document.exitFullscreen();
    return;
  }
  if (view.requestFullscreen) {
    try {
      await view.requestFullscreen();
      return;
    } catch (error) {
      if (error.name !== "TypeError" && error.name !== "NotAllowedError") throw error;
    }
  }
  view.classList.toggle("fullscreen");
};
document.addEventListener("keydown", (event) => {
  if (event.code === "Escape") el("viewport").classList.remove("fullscreen");
  if (!visible || !["BODY", "CANVAS"].includes(event.target.tagName)) return;
  if (event.code === "Space") {
    event.preventDefault();
    toggle();
  }
});
document.addEventListener("visibilitychange", () => {
  then = 0;
  redraw();
});
new IntersectionObserver(
  ([entry]) => {
    if (entry.isIntersecting && !active) start(0, !reduced);
  },
  { rootMargin: "250px" },
).observe(el("viewport"));
new IntersectionObserver(
  ([entry]) => {
    visible = entry.isIntersecting;
    then = 0;
    if (visible) redraw();
  },
  { threshold: 0.18 },
).observe(el("viewport"));
