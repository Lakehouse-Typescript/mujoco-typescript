import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import {
  Simulation,
  MjData,
  mj_kinematics,
  mj_step,
  mj_step1,
  mj_step2,
  mj_forward,
  mj_inverse,
  mj_applyFT,
  mj_fullM,
  mj_solveM,
  mj_jacSite,
  mj_contactForce,
  mj_differentiatePos,
  mj_integratePos,
  mj_normalizeQuat,
  mj_resetData,
  mj_resetDataKeyframe,
  mj_stateSize,
  mj_getState,
  mj_setState,
  mjtState,
  mjd_transitionFD,
  rollout,
  trajectoryColumns,
} from "mujoco-typescript";
import { reference } from "../reference/compare.mjs";

const pendulum = readFileSync(
  new URL("../examples/pendulum.xml", import.meta.url),
  "utf8",
);
const near = (v, x, tol = 1e-10) =>
  assert.ok(Math.abs(v - x) < tol, `${v} vs ${x}`);
const vector = (a, b, tol) => {
  assert.equal(a.length, b.length);
  b.forEach((v, i) => near(a[i], v, tol));
};
const fixture = (name) => reference.cases.find((f) => f.name === name);
const free =
  '<mujoco><worldbody><body name="ball" pos="0 0 2"><freejoint/><geom size=".1" mass="2"/></body></worldbody></mujoco>';

test("trajectory columns separate observations from aligned control intervals", () => {
  const trace = rollout(new Simulation(pendulum), { steps: 3, controls: [1, 2, 3] });
  const states = trajectoryColumns(trace);
  const intervals = trajectoryColumns(trace, { includeControls: true });
  assert.deepEqual(states.time, trace.time);
  assert.deepEqual(states.qpos0, trace.qpos);
  assert.equal("ctrl0" in states, false);
  assert.deepEqual(intervals.ctrl0, trace.ctrl);
  assert.deepEqual(intervals.qvel0, trace.qvel.subarray(0, 3));
  assert.ok(Object.values(intervals).every((column) => column.length === 3));
  intervals.time[0] = intervals.ctrl0[0] = -10;
  assert.equal(trace.time[0], 0);
  assert.equal(trace.ctrl[0], 1);
  const ball = rollout(new Simulation(free), { steps: 2 });
  assert.deepEqual([...trajectoryColumns(ball).qpos2], [ball.qpos[2], ball.qpos[9], ball.qpos[16]]);
  assert.throws(() => trajectoryColumns({ ...ball, qpos: ball.qpos.slice(1) }), /qpos/);
  assert.equal(trajectoryColumns(rollout(new Simulation(free), { steps: 0 })).time.length, 1);
});

test("semi-implicit free fall and applied forces", () => {
  const { model: m, data: d } = new Simulation(free);
  const h = m.opt.timestep;
  d.body("ball").xfrc_applied[0] = 4;
  mj_step(m, d, 100);
  near(d.time, 100 * h);
  near(d.qvel[0], 0.4);
  near(d.qvel[2], -9.81 * 100 * h);
  near(d.qpos[2], 2 - 9.81 * h * h * 5050);
  mj_forward(m, d);
  mj_inverse(m, d);
  vector(d.qfrc_inverse, [4, 0, 0, 0, 0, 0]);
  const out = new Float64Array(6);
  mj_applyFT(m, d, [0, 0, 1], null, [d.qpos[0] + 1, 0, d.qpos[2]], 1, out);
  vector(out, [0, 0, 1, 0, -1, 0]);
});
test("Jacobian agrees with central differences, mass solve and inverse dynamics", () => {
  const { xml, inputs } = fixture("two-link"),
    s = new Simulation(xml),
    { model: m, data: d } = s;
  for (const [k, v] of Object.entries(inputs)) d[k].set(v);
  s.forward();
  const { position } = s.jacobian("site", "end"),
    eps = 1e-6;
  for (let i = 0; i < m.nv; i++) {
    const p = d.qpos[i];
    d.qpos[i] = p + eps;
    mj_kinematics(m, d);
    const plus = d.site_xpos.slice();
    d.qpos[i] = p - eps;
    mj_kinematics(m, d);
    for (let j = 0; j < 3; j++)
      near(
        position[j * m.nv + i],
        (plus[j] - d.site_xpos[j]) / (2 * eps),
        1e-8,
      );
    d.qpos[i] = p;
  }
  s.forward();
  const M = new Float64Array(4);
  mj_fullM(m, d, M);
  near(M[1], M[2]);
  const x = new Float64Array(2);
  mj_solveM(m, d, x, [M[0] + M[1], M[2] + M[3]]);
  vector(x, [1, 1]);
  s.inverse();
  vector(
    d.qfrc_inverse,
    d.qfrc_smooth.map((v, i) => v + d.qfrc_bias[i] - d.qfrc_passive[i]),
  );
  assert.throws(() => mj_jacSite(m, d, x, null, 0), /Jacobian/);
});
test("split control and explicit refresh preserve MuJoCo sensor timing", () => {
  const s = new Simulation(pendulum.replace("RK4", "Euler")).reset("release"),
    other = s.fork();
  const { model: m, data: d } = s;
  mj_step1(m, d);
  d.actuator("drive").ctrl[0] = 3;
  mj_step2(m, d);
  other.control([3]).step();
  vector(s.state(), other.state());
  assert.equal(d.ctrl[0], 3);
  assert.equal(d.actuator_force[0], 2);
  assert.equal(s.sensor("angle")[0], 1.15);
  s.forward();
  assert.equal(d.sensor("angle").data[0], d.qpos[0]);
  assert.notEqual(d.qpos[0], 1.15);
});
test("position differences invert quaternion integration and respect opposite signs", () => {
  const s = new Simulation(free),
    m = s.model,
    p = s.data.qpos.slice(),
    x = Float64Array.of(0.1, -0.2, 0.3, 2, 3, -4),
    v = new Float64Array(m.nv);
  mj_integratePos(m, p, x, 0.12);
  for (let i = 3; i < 7; i++) p[i] *= -2;
  mj_normalizeQuat(m, p);
  mj_differentiatePos(m, v, 0.12, m.qpos0, p);
  vector(v, x);
  near(Math.hypot(...p.slice(3)), 1);
  assert.throws(() => mj_differentiatePos(m, v, 0, m.qpos0, p), /nonzero/);
});
test("integration state is independent, replayable, and supports partial updates", () => {
  const s = new Simulation(pendulum).reset("release").control([1]).step(11);
  const { model: m, data: d } = s;
  const initial = s.state();
  const other = s.fork().step(50);
  s.step(20).restore(initial).step(50);
  assert.deepEqual(s.state(), other.state());
  const spec = mjtState.mjSTATE_QPOS | mjtState.mjSTATE_CTRL;
  assert.equal(mj_stateSize(m, spec), 2);
  const t = d.time;
  mj_setState(m, d, [0.4, 0.2], spec);
  assert.equal(d.time, t);
  vector(mj_getState(m, d, new Float64Array(2), spec), [0.4, 0.2]);
  const prev = s.state();
  assert.throws(() => mj_setState(m, d, [0.3, NaN], spec), /finite/);
  assert.deepEqual(s.state(), prev);
  assert.throws(() => mj_stateSize(m, 1 << 20), /mask/);
  assert.throws(() => mj_resetDataKeyframe(m, d, 4), /key/);
  assert.deepEqual(s.state(), prev);
  mj_resetData(m, d);
  assert.equal(d.time, 0);
  assert.equal(d.ctrl[0], 0);
  assert.equal(d.qpos[0], 0);
  assert.throws(
    () => mj_step(m, new MjData(new Simulation(free).model)),
    /different/,
  );
});
test("rollouts record initial and final samples and isolate failed feedback", () => {
  const s = new Simulation(pendulum).reset("release"),
    before = s.state();
  const controls = new Float64Array([0.1, 0.2, 0.3]);
  const t = rollout(s, { steps: 3, frameSkip: 4, controls });
  controls.fill(0);
  vector(t.ctrl, [0.1, 0.2, 0.3]);
  vector(t.time, [0, 0.008, 0.016, 0.024]);
  assert.equal(t.qpos.length, 4);
  assert.equal(t.sensordata.length, 20);
  for (let i = 0; i < 4; i++) near(t.sensordata[i * 5], t.qpos[i]);
  assert.deepEqual(s.state(), before);
  assert.throws(
    () =>
      rollout(s, {
        steps: 5,
        controls: (_, i) => (i === 3 ? [Infinity] : [1]),
      }),
    /finite/,
  );
  assert.deepEqual(s.state(), before);
  assert.throws(() => rollout(s, { steps: 1, frameSkip: 0 }), /positive/);
  assert.throws(() => rollout(s, { steps: 2, controls: [1] }), /controls/);
  for (const value of ["1", null, NaN, Infinity]) {
    assert.throws(
      () => rollout(s, { steps: 2, controls: [1, value], preserve: false }),
      /controls\[1\] must be finite/,
    );
    assert.deepEqual(s.state(), before);
  }
  assert.throws(() => s.step(-1), /integer/);
  assert.throws(() => s.control([]), /ctrl/);
  const trace = rollout(s, { steps: 2, controls: () => [1], preserve: false });
  assert.equal(s.data.qpos[0], trace.qpos.at(-1));
  near(s.data.time, 0.004);
});
test("contact forces, gaps, collision selection and stable rest", () => {
  const s = new Simulation(fixture("sphere-drop").xml).step(800).forward();
  const { model: m, data: d } = s;
  const force = new Float64Array(6);
  assert.equal(d.ncon, 1);
  mj_contactForce(m, d, 0, force);
  near(force[0], 9.81, 1e-7);
  near(d.qvel[2], 0);
  assert.throws(() => mj_contactForce(m, d, 1, force), /contact/);
  const copy = s.contacts()[0];
  copy.force.fill(0);
  copy.pos[0] = 9;
  assert.notEqual(d.contact[0].force[0], 0);
  assert.notEqual(d.contact[0].pos[0], 9);
  m.opt.contact = false;
  s.forward();
  assert.equal(d.ncon, 0);
  const gap = new Simulation(
    fixture("sphere-drop")
      .xml.replace('size=".1"', 'size=".1" gap=".02"')
      .replace(".1 0 .5", ".1 0 .11"),
  );
  assert.equal(gap.data.ncon, 1);
  assert.equal(gap.data.nefc, 0);
});
test("linearizing a saturated joint uses an in-range perturbation", () => {
  const s = new Simulation(pendulum.replace("RK4", "Euler")).control([2]);
  const { A, B, C, D } = s.linearize();
  assert.ok(B[1] > 0);
  near(B[0], B[1] * s.model.opt.timestep, 1e-9);
  assert.deepEqual([A.length, B.length, C.length, D.length], [4, 2, 10, 5]);
  assert.throws(() => s.linearize(0), /positive/);
  assert.throws(
    () => mjd_transitionFD(s.model, s.data, 1e-6, true, B, null, null, null),
    /derivative/,
  );
});
