import * as T from "../lib/three.js";
import { athlete } from "./athlete.js";
import { SkiCamera } from "./camera.js";
import { connect, firstLeg, glide, routeHeight, worldFrame } from "./route.js";
import { connector, landscape, piste } from "./landscape.js";

const clamp = T.MathUtils.clamp;

function trails(scene, rig, elevation) {
  const capacity = 2048;
  const ribbons = rig.skis.map(() => {
    const points = new Float32Array(6 * capacity),
      faces = new Uint16Array(6 * capacity);
    const geometry = new T.BufferGeometry();
    geometry.setAttribute(
      "position",
      new T.BufferAttribute(points, 3).setUsage(T.DynamicDrawUsage),
    );
    geometry.setIndex(new T.BufferAttribute(faces, 1).setUsage(T.DynamicDrawUsage));
    geometry.setDrawRange(0, 0);
    const line = new T.Mesh(
      geometry,
      new T.MeshBasicMaterial({
        color: 0x819bb0,
        side: T.DoubleSide,
        transparent: true,
        opacity: 0.52,
        polygonOffset: true,
        polygonOffsetFactor: -3,
        polygonOffsetUnits: -2,
        depthWrite: false,
      }),
    );
    line.frustumCulled = false;
    scene.add(line);
    return { geometry, points, faces, last: -3 };
  });
  // Short particles trace the loaded edges. They never feed back into the controller.
  const dots = new Float32Array(3 * 400);
  const powder = new T.BufferGeometry();
  powder.setAttribute("position", new T.BufferAttribute(dots, 3).setUsage(T.DynamicDrawUsage));
  const spray = new T.Points(
    powder,
    new T.PointsMaterial({
      color: 0xffffff,
      size: 0.023,
      transparent: true,
      opacity: 0.56,
      depthWrite: false,
    }),
  );
  spray.frustumCulled = false;
  scene.add(spray);
  let index = 0;
  const particles = [];
  let tick = -1;
  dots.fill(-1000);
  return (frame) => {
    const { pos, quat, loads, speed } = frame;
    ++tick;
    const slot = tick % capacity;
    const last = (tick + capacity - 1) % capacity;
    for (const particle of particles) {
      const age = (tick - particle.born) * 0.02;
      const k = particle.id * 3;
      if (age > 0.55) {
        dots[k + 2] = -1000;
        continue;
      }
      dots[k] = particle.x + age * particle.vx;
      dots[k + 1] = particle.y + age * particle.vy;
      dots[k + 2] = particle.z + age * (particle.vz - 4.9 * age);
    }
    for (let i = 0; i < 2; i++) {
      const ribbon = ribbons[i];
      // Expire the oldest edge pair without erasing the skier's recent tracks.
      ribbon.faces.fill(0, slot * 6, slot * 6 + 6);
      ribbon.geometry.index.needsUpdate = true;
      if (loads[i] < 8 || speed < 0.28) continue;
      const id = rig.skis[i],
        p = id * 3,
        q = id * 4;
      const r = new T.Quaternion(quat[q + 1], quat[q + 2], quat[q + 3], quat[q]);
      const side = new T.Vector3(0, 1, 0).applyQuaternion(r);
      const forward = new T.Vector3(1, 0, 0).applyQuaternion(r);
      const edge = -0.039 * Math.tanh(7 * side.z);
      const x = pos[p] + edge * side.x,
        y = pos[p + 1] + edge * side.y;
      for (const j of [0, 1]) {
        const shift = (j - 0.5) * 0.034;
        const a = x + side.x * shift,
          b = y + side.y * shift;
        ribbon.points.set([a, b, elevation(a, b) + 0.006], slot * 6 + j * 3);
      }
      if (ribbon.last === tick - 1) {
        const k = 2 * slot,
          p = 2 * last;
        ribbon.faces.set([p, k, p + 1, p + 1, k, k + 1], last * 6);
        ribbon.geometry.setDrawRange(0, Math.min(capacity, tick) * 6);
      }
      ribbon.geometry.attributes.position.needsUpdate = true;
      ribbon.last = tick;
      const intensity = Math.min(1, Math.abs(side.z) * 1.6 + Math.abs(frame.velocity[1]) * 0.025);
      const n = Math.floor(Math.min(7, speed * intensity * 0.7 + Math.random()));
      for (let j = 0; j < n; j++) {
        const length = 0.28 + Math.random() * 0.34;
        const a = x - forward.x * length,
          b = y - forward.y * length;
        const id = index++ % 400;
        particles[id] = {
          id,
          born: tick,
          x: a,
          y: b,
          z: elevation(a, b) + 0.012,
          vx: Math.random() * 1.6,
          vy: (Math.random() - 0.5) * 3.5,
          vz: Math.random() * (0.75 + intensity * 1.7),
        };
      }
    }
    powder.attributes.position.needsUpdate = true;
  };
}

function release(scene) {
  const resources = new Set();
  scene.traverse((obj) => {
    if (obj.geometry) resources.add(obj.geometry);
    if (obj.material) {
      resources.add(obj.material);
      if (obj.material.map) resources.add(obj.material.map);
    }
    if (obj.shadow) resources.add(obj.shadow);
    if (obj.isInstancedMesh) resources.add(obj);
  });
  for (const resource of resources) resource.dispose();
}

export class Viewer {
  constructor(canvas, refresh) {
    this.canvas = canvas;
    this.refresh = refresh;
    this.renderer = new T.WebGLRenderer({
      canvas,
      antialias: true,
      alpha: false,
      powerPreference: "high-performance",
    });
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = T.PCFShadowMap;
    this.renderer.setPixelRatio(Math.min(devicePixelRatio || 1, 1.75));
    const camera = (this.camera = new SkiCamera());
    this.lightOffset = new T.Vector3(5, -7, 10);
    this.resize = new ResizeObserver(() => {
      if (!canvas.clientWidth || !canvas.clientHeight) return;
      this.renderer.setSize(canvas.clientWidth, canvas.clientHeight, false);
      this.camera.aspect = canvas.clientWidth / canvas.clientHeight;
      this.camera.updateProjectionMatrix();
      refresh();
    });
    this.resize.observe(canvas);
    let orbit;
    canvas.addEventListener("pointerdown", (event) => {
      canvas.setPointerCapture(event.pointerId);
      orbit = { x: event.clientX, y: event.clientY, azimuth: camera.yaw, tilt: camera.pitch };
    });
    canvas.addEventListener("pointermove", (event) => {
      if (!orbit) return;
      camera.manual = true;
      camera.yaw = orbit.azimuth - (event.clientX - orbit.x) * 0.009;
      camera.pitch = clamp(orbit.tilt + (event.clientY - orbit.y) * 0.006, -0.28, 1.48);
      refresh();
    });
    canvas.addEventListener("lostpointercapture", () => {
      orbit = null;
    });
    canvas.addEventListener("dblclick", () => this.resetCamera());
    canvas.addEventListener(
      "wheel",
      (event) => {
        if (!event.ctrlKey && !event.shiftKey && !document.fullscreenElement) return;
        event.preventDefault();
        camera.zoom = clamp(camera.zoom * Math.exp(event.deltaY * 0.002), 0.65, 2.8);
        refresh();
      },
      { passive: false },
    );
  }
  resetCamera(mode) {
    this.camera.reset(mode);
    this.refresh();
  }
  load(rig, c, bytes, chain) {
    this.camera.start(rig, chain);
    if (this.scene) release(this.scene);
    this.rig = rig;
    const scene = (this.scene = new T.Scene());
    this.sky = landscape(scene);
    this.leg = firstLeg(c);
    this.slope = piste(this.leg);
    scene.add(this.slope.scene);
    this.history = [];
    this.links = [];
    this.pending = [];
    this.pose = athlete(scene, rig, c, bytes);
    this.track = trails(scene, rig, (x, y) => routeHeight(this.links, this.leg, x, y));
    scene.add(new T.HemisphereLight(0xeef8ff, 0xb9cede, 1.76));
    const sun = (this.sun = new T.DirectionalLight(0xfff5df, 1.87));
    sun.castShadow = true;
    sun.shadow.mapSize.set(1024, 1024);
    Object.assign(sun.shadow.camera, {
      near: 0.2,
      far: 40,
      left: -4.5,
      right: 4.5,
      top: 4.5,
      bottom: -4.5,
    });
    sun.shadow.bias = -0.00025;
    sun.shadow.normalBias = 0.008;
    sun.shadow.radius = 2;
    scene.add(sun, sun.target);
  }
  discard(keep) {
    if (keep >= this.pending.length) return;
    while (this.pending.length > keep) {
      const { slope, strip } = this.pending.pop();
      this.scene.remove(slope.scene, strip);
      release(slope.scene);
      release(strip);
      this.links.pop();
    }
    (this.pending.at(-1)?.slope ?? this.slope).trim();
  }
  preview(exit, course, entry) {
    const last = this.pending.at(-1);
    const link = connect(last?.link.to ?? this.leg, exit, course, entry);
    const slope = piste(link.to);
    const strip = connector(link, (last?.slope ?? this.slope).trim(link.x0));
    this.pending.push({ link, slope, strip, frames: glide(link, this.rig) });
    this.links.push(link);
    this.scene.add(strip, slope.scene);
  }
  advance() {
    const { link, slope, strip, frames } = this.pending.shift();
    this.history.push({ scene: this.slope.scene, strip });
    this.leg = link.to;
    this.slope = slope;
    // Past slots can be removed and refilled during playback.
    while (this.history.length > 1 && link.x0 - this.links[0].x1 > 180) {
      const old = this.history.shift();
      this.links.shift();
      this.scene.remove(old.scene, old.strip);
      release(old.scene);
      release(old.strip);
    }
    return frames;
  }
  record(frame) {
    this.track(worldFrame(this.leg, frame));
  }
  draw(frame, following, alpha, delta) {
    if (!this.scene || !frame) return;
    const { camera, sun } = this;
    const a = worldFrame(this.leg, frame);
    const b = following && worldFrame(this.leg, following);
    this.pose(a, b, alpha, a.poleLength ?? this.leg.course.pole_length);
    camera.follow(this.leg, this.links, a, b, alpha, delta);
    this.sky.position.copy(camera.position);
    sun.position.copy(camera.center).add(this.lightOffset);
    sun.target.position.copy(camera.center);
    this.renderer.render(this.scene, camera);
  }
}
