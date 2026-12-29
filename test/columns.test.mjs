import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import {
  Simulation,
  rollout,
  rolloutInto,
  trajectoryColumns,
} from "mujoco-typescript";
import { createWasmSimulation } from "mujoco-typescript/wasm";

const pendulum = readFileSync(
  new URL("../examples/pendulum.xml", import.meta.url),
  "utf8",
);
const plate = `<mujoco>
  <option timestep="0.001" gravity="0 0 -9.81" integrator="RK4"/>
  <worldbody><body name="plate">
    <joint name="slide" type="slide" axis="0 0 1"/>
    <geom type="box" size="0.04 0.02 0.003" mass="0.05"/>
  </body></worldbody>
</mujoco>`;

test("a sliding plate writes SI samples into adjacent caller-owned views on both engines", async () => {
  const storage = new Float64Array(305).fill(-1);
  const columns = {
    time: storage.subarray(1, 102),
    qpos0: storage.subarray(102, 203),
    qvel0: storage.subarray(203, 304),
  };
  for (const sim of [
    new Simulation(plate),
    await createWasmSimulation(plate),
  ]) {
    try {
      storage.fill(-1);
      sim.data.qpos[0] = 1;
      const initial = sim.state();
      const forward = sim.forward.bind(sim);
      let calls = 0;
      sim.forward = () => {
        calls++;
        return forward();
      };
      const result = rolloutInto(sim, columns, { steps: 100, frameSkip: 2 });
      assert.equal(result, columns);
      assert.deepEqual(sim.state(), initial);
      assert.equal(calls, 1); // One refresh on restore.
      assert.equal(storage[0], -1);
      assert.equal(storage.at(-1), -1);
      for (let i = 0; i <= 100; i++) {
        const t = 0.002 * i;
        assert.ok(Math.abs(columns.time[i] - t) < 1e-14);
        assert.ok(Math.abs(columns.qpos0[i] - (1 - 4.905 * t * t)) < 1e-13);
        assert.ok(Math.abs(columns.qvel0[i] + 9.81 * t) < 1e-13);
      }
    } finally {
      sim.dispose?.();
    }
  }
});

test("sensor samples and feedback controls use the same pose as a full rollout", () => {
  const sim = new Simulation(pendulum).reset("release");
  const options = {
    steps: 8,
    frameSkip: 3,
    controls: (s) => [-s.sensor("angle")[0] - 0.2 * s.sensor("speed")[0]],
  };
  const trace = rollout(sim, options);
  const full = trajectoryColumns(trace);
  const columns = rolloutInto(
    sim,
    {
      sensordata4: new Float64Array(9),
      qpos0: new Float64Array(9),
      ctrl0: new Float64Array(8),
    },
    options,
  );
  assert.deepEqual(columns.sensordata4, full.sensordata4);
  assert.deepEqual(columns.qpos0, full.qpos0);
  assert.deepEqual(columns.ctrl0, trace.ctrl);

  const controls = trace.ctrl.slice();
  rolloutInto(
    sim,
    { qpos0: columns.qpos0, ctrl0: controls },
    {
      ...options,
      controls,
      preserve: false,
    },
  );
  assert.deepEqual(controls, trace.ctrl);
  assert.deepEqual(columns.qpos0, full.qpos0);
  assert.equal(sim.sensor("angle")[0], full.qpos0.at(-1));
  const last = rolloutInto(
    sim,
    { time: new Float64Array(1), ctrl0: new Float64Array(0) },
    { steps: 0 },
  );
  assert.equal(last.time[0], trace.time.at(-1));
});

test("selected free-joint components use the position and velocity widths independently", () => {
  const sim = new Simulation(`<mujoco><worldbody>
    <body pos="0 0 1"><freejoint/><geom type="sphere" size="0.1"/></body>
  </worldbody></mujoco>`);
  sim.data.qvel[5] = 0.5;
  const options = { steps: 8, frameSkip: 2 };
  const full = trajectoryColumns(rollout(sim, options));
  const selected = rolloutInto(
    sim,
    {
      qpos2: new Float64Array(9),
      qpos6: new Float64Array(9),
      qvel5: new Float64Array(9),
    },
    options,
  );
  assert.deepEqual(selected.qpos2, full.qpos2);
  assert.deepEqual(selected.qpos6, full.qpos6);
  assert.deepEqual(selected.qvel5, full.qvel5);
  assert.throws(
    () => rolloutInto(sim, { qvel6: new Float64Array(9) }, options),
    /component/,
  );
});

test("invalid destinations fail before changing any column or simulation state", () => {
  const sim = new Simulation(pendulum).reset("release");
  const initial = sim.state();
  const storage = new Float64Array(5).fill(-1);
  const time = storage.subarray(0, 3);
  for (const [columns, reason] of [
    [{}, /at least one/],
    [{ time, qvel0: new Float32Array(3) }, /Float64Array/],
    [{ time, qpos00: new Float64Array(3) }, /Unknown/],
    [{ time, qpos1: new Float64Array(3) }, /component/],
    [{ time, ctrl0: new Float64Array(3) }, /2 entries/],
    [{ time, qpos0: storage.subarray(2) }, /overlap/],
  ])
    assert.throws(
      () => rolloutInto(sim, columns, { steps: 2, preserve: false }),
      reason,
    );
  assert.throws(
    () => rolloutInto(sim, { time: sim.data.qpos }, { steps: 0 }),
    /separate/,
  );
  assert.throws(
    () => rolloutInto(sim, { time: sim.data.qacc }, { steps: 0 }),
    /separate/,
  );
  assert.deepEqual(storage, new Float64Array(5).fill(-1));
  assert.deepEqual(sim.state(), initial);
});

test("feedback can read fresh sensors with a state-only selection and restores on error", () => {
  const sim = new Simulation(pendulum).reset("release");
  const initial = sim.state();
  const time = new Float64Array(5);
  assert.throws(
    () =>
      rolloutInto(
        sim,
        { time },
        {
          steps: 4,
          controls(s, i) {
            assert.equal(s.sensor("angle")[0], s.data.qpos[0]);
            if (i === 2) throw new Error("stopped");
            return [0.3];
          },
        },
      ),
    /stopped/,
  );
  assert.ok(time[2] > time[1]);
  assert.deepEqual(sim.state(), initial);
});
