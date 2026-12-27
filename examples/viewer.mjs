import { Simulation } from "../dist/index.js";

const $ = (id) => document.getElementById(id);
const canvas = $("view"),
  graph = $("graph");
const models = {};
let sim,
  human = false,
  playing = false,
  heading = 0,
  lag = 0,
  previous = 0,
  trail = [];
const read = () => (human ? sim.data.body("torso").xpos[2] : sim.data.qpos[0]);
function play(on) {
  playing = on;
  lag = 0;
  $("play").textContent = on ? "Pause" : "Play";
  $("status").textContent = on ? "Running" : "Paused";
}
function fit(el) {
  const w = el.clientWidth,
    h = el.clientHeight,
    dpr = Math.min(devicePixelRatio, 2);
  if (el.width !== Math.round(w * dpr) || el.height !== Math.round(h * dpr)) {
    el.width = Math.round(w * dpr);
    el.height = Math.round(h * dpr);
  }
  const c = el.getContext("2d");
  c.setTransform(dpr, 0, 0, dpr, 0, 0);
  c.clearRect(0, 0, w, h);
  return { c, w, h };
}
function line(c, a, b, color, width = 1) {
  c.strokeStyle = color;
  c.lineWidth = width;
  c.beginPath();
  c.moveTo(a[0], a[1]);
  c.lineTo(b[0], b[1]);
  c.stroke();
}
function circle(c, p, r, color) {
  c.beginPath();
  c.arc(p[0], p[1], r, 0, Math.PI * 2);
  c.fillStyle = color;
  c.fill();
}
function draw() {
  const { c, w, h } = fit(canvas),
    { data: d, model: m } = sim;
  const co = Math.cos(heading),
    si = Math.sin(heading),
    tilt = human ? 0.25 : 0.13;
  const scale = Math.min(w / (human ? 2.5 : 1.95), h / (human ? 2.5 : 1.55));
  const center = human ? d.xpos[3] * 0.6 : 0;
  function screen([x, y, z]) {
    const depth = (x - center) * si + y * co;
    return [
      w * 0.5 + scale * ((x - center) * co - y * si),
      h * 0.82 - scale * (z * Math.cos(tilt) + depth * Math.sin(tilt)),
      depth,
    ];
  }
  for (let i = -20; i <= 20; i++) {
    const n = i * 0.25,
      color = i === 0 ? "#48616b" : "#263b43";
    line(c, screen([n, -5, 0]), screen([n, 5, 0]), color);
    line(c, screen([-5, n, 0]), screen([5, n, 0]), color);
  }
  if (!human) {
    c.setLineDash([3, 5]);
    line(c, screen([0, 0, 1]), screen([0, 0, 0]), "#95aab4");
    c.setLineDash([]);
    c.beginPath();
    for (let i = -160; i <= 160; i++) {
      const angle = i / 100,
        p = screen([-0.75 * Math.sin(angle), 0, 1 - 0.75 * Math.cos(angle)]);
      c.lineTo(p[0], p[1]);
    }
    c.strokeStyle = "#5c7982";
    c.stroke();
  }
  const shapes = [];
  for (const g of m.geoms) {
    if (g.type === "plane") continue;
    const i = g.id,
      r = g.size[0] * scale,
      half = g.type === "capsule" ? g.size[1] : 0;
    const p = d.geom_xpos.slice(3 * i, 3 * i + 3);
    const end = (sign) =>
      screen(p.map((v, k) => v + sign * half * d.geom_xmat[9 * i + 3 * k + 2]));
    const a = end(1),
      b = end(-1),
      mid = screen(p);
    const shadow = screen([p[0], p[1], 0]);
    c.fillStyle = "#04090d55";
    c.beginPath();
    c.ellipse(shadow[0], shadow[1], r * 1.25, r * 0.34, 0, 0, Math.PI * 2);
    c.fill();
    shapes.push({
      a,
      b,
      mid,
      r,
      color:
        g.type === "sphere" || g.name.includes("foot") ? "#bcf467" : "#99d9df",
    });
  }
  c.lineCap = "round";
  for (const { a, b, mid, r, color } of shapes.sort(
    (a, b) => b.mid[2] - a.mid[2],
  )) {
    if (a[0] === b[0] && a[1] === b[1]) {
      const [x, y] = mid,
        grad = c.createRadialGradient(
          x - r * 0.32,
          y - r * 0.4,
          r * 0.05,
          x,
          y,
          r,
        );
      grad.addColorStop(0, "#f0ffcb");
      grad.addColorStop(0.6, color);
      grad.addColorStop(1, "#5b8c38");
      circle(c, mid, r, grad);
    } else {
      const dx = b[0] - a[0],
        dy = b[1] - a[1],
        len = Math.hypot(dx, dy),
        nx = (-dy / len) * r,
        ny = (dx / len) * r;
      const grad = c.createLinearGradient(
        mid[0] - nx,
        mid[1] - ny,
        mid[0] + nx,
        mid[1] + ny,
      );
      grad.addColorStop(0, "#375564");
      grad.addColorStop(0.35, color);
      grad.addColorStop(0.58, "#d5f4ef");
      grad.addColorStop(1, "#548089");
      line(c, a, b, grad, 2 * r);
    }
  }
  if (!human) {
    const p = screen([0, 0, 1]);
    circle(c, p, 10, "#8fb0bb");
    circle(c, p, 6, "#15252b");
    circle(c, p, 3, "#bcf467");
  }
  for (const contact of d.contact) circle(c, screen(contact.pos), 3, "#ff9651");
  $("time").textContent = d.time.toFixed(3) + " s";
  $("value").textContent = read().toFixed(3) + (human ? " m" : " rad");
  const rows = human
    ? [
        ["Contacts", d.ncon],
        ["Root speed", Math.hypot(...d.qvel.slice(0, 3)).toFixed(2) + " m/s"],
      ]
    : [
        ["Angular speed", d.qvel[0].toFixed(2) + " rad/s"],
        ["Total energy", (d.energy[0] + d.energy[1]).toFixed(2) + " J"],
      ];
  rows.forEach(([label, value], i) => {
    const row = $("details").children[i];
    row.firstChild.textContent = label;
    row.lastChild.textContent = value;
  });
  plot();
}
function plot() {
  const { c, w, h } = fit(graph);
  for (let i = 1; i < 4; i++)
    line(c, [(i * w) / 4, 0], [(i * w) / 4, h], "#243940");
  line(c, [0, h / 2], [w, h / 2], "#35535e");
  const now = sim.data.time;
  const y = (v) => h * (human ? 1 - v / 1.65 : 0.5 - v / 3.6);
  c.strokeStyle = "#72dce2";
  c.lineWidth = 2;
  c.beginPath();
  for (const [t, value] of trail) c.lineTo(w * (1 - (now - t) / 4), y(value));
  c.stroke();
  circle(c, [w - 3, y(read())], 3, "#72dce2");
}
function sample() {
  sim.forward();
  trail.push([sim.data.time, read()]);
  while (trail[0][0] < sim.data.time - 4) trail.shift();
}
function reset() {
  sim.reset(human ? $("pose").value || undefined : "release");
  lag = 0;
  trail = [];
  sample();
  draw();
}
function select() {
  human = $("model").value === "humanoid";
  sim = models[$("model").value];
  heading = human ? 0.64 : 0;
  $("name").textContent = sim.model.name;
  $("info").textContent =
    sim.model.nv +
    " DOF · " +
    sim.model.opt.integrator +
    " · " +
    sim.model.opt.timestep * 1000 +
    " ms";
  $("measure").textContent = human ? "Torso height" : "Joint angle";
  $("motor").hidden = human;
  $("key").hidden = !human;
  play(false);
  reset();
}
function advance(n) {
  if (!human) sim.control([Number($("torque").value)]);
  sim.step(n);
  sample();
  draw();
}
function animate(t) {
  if (playing) {
    const dt = sim.model.opt.timestep;
    lag += Math.min((t - previous) / 1000, 0.08) * Number($("speed").value);
    const n = Math.floor(lag / dt);
    lag -= n * dt;
    if (n) advance(n);
  }
  previous = t;
  requestAnimationFrame(animate);
}
try {
  const embedded = document.getElementById("model-sources");
  const sources = embedded ? JSON.parse(embedded.textContent) : {};
  for (const key of ["pendulum", "humanoid"]) {
    if (!sources[key]) {
      const response = await fetch("./" + key + ".xml");
      if (!response.ok) throw new Error("Could not load " + key + ".xml");
      sources[key] = await response.text();
    }
    models[key] = new Simulation(sources[key]);
  }
  for (let i = 0; i < 2; i++) {
    const row = document.createElement("div");
    row.className = "reading";
    row.append(document.createElement("span"), document.createElement("b"));
    $("details").append(row);
  }
  $("play").onclick = () => play(!playing);
  $("step").onclick = () => {
    play(false);
    advance(1);
  };
  $("reset").onclick = () => {
    play(false);
    reset();
  };
  $("pose").onchange = $("reset").onclick;
  $("model").onchange = select;
  $("torque").oninput = () => {
    $("force").textContent = Number($("torque").value).toFixed(2) + " N·m";
  };
  let start = 0;
  canvas.onpointerdown = (e) => {
    start = e.clientX;
    canvas.setPointerCapture(e.pointerId);
  };
  canvas.onpointermove = (e) => {
    if (canvas.hasPointerCapture(e.pointerId)) {
      heading += (e.clientX - start) * 0.01;
      start = e.clientX;
      draw();
    }
  };
  select();
  new ResizeObserver(draw).observe(canvas);
  requestAnimationFrame(animate);
} catch (error) {
  $("error").hidden = false;
  $("error").textContent = error.message;
  $("status").textContent = "Load failed";
}
