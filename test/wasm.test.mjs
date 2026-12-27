import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { Simulation, rollout, mjtState } from "mujoco-typescript";
import { createWasmSimulation } from "mujoco-typescript/wasm";

const xml = readFileSync(
  new URL("../examples/pendulum.xml", import.meta.url),
  "utf8",
);
test("WASM rollouts, named access, saved model, fork lifetime and state transfer", async () => {
  const sim = await createWasmSimulation(xml);
  let fork, reloaded;
  try {
    sim.reset("release").control([0.4]).step(4).forward();
    assert.equal(sim.sensor("angle")[0], sim.data.qpos[0]);
    assert.equal(sim.id("actuator", "drive"), 0);
    assert.throws(() => sim.id("body", "missing"), /Unknown/);
    assert.throws(() => sim.step(1.5), /integer/);
    assert.throws(() => sim.state(0xffff), /mask/);
    assert.throws(() => sim.restore([0]), /state/);
    assert.equal(sim.state(mjtState.mjSTATE_PHYSICS).length, 2);
    const origin = sim.state(),
      native = new Simulation(xml).restore(origin);
    assert.deepEqual(native.state(), origin);
    const jac = sim.jacobian("site", "tip");
    assert.ok(
      Math.abs(jac.position[0] - native.jacobian("site", "tip").position[0]) <
        1e-14,
    );
    const trace = rollout(sim, {
      steps: 10,
      controls: (s) => [-s.sensor("angle")[0]],
    });
    assert.equal(trace.qpos.length, 11);
    assert.deepEqual(sim.state(), origin);
    fork = sim.fork();
    reloaded = await createWasmSimulation(sim.binary(), { module: sim.module });
    reloaded.restore(origin);
    sim.dispose();
    sim.dispose();
    assert.ok(sim.disposed);
    assert.throws(() => sim.data, /disposed/);
    assert.throws(() => sim.step(0), /disposed/);
    assert.deepEqual(fork.step(10).state(), reloaded.step(10).state());
  } finally {
    sim.dispose();
    fork?.dispose();
    reloaded?.dispose();
  }
});

test("VFS includes and assets are isolated between compiles", async () => {
  const source =
    '<mujoco><worldbody><include file="parts/moving.xml"/></worldbody></mujoco>';
  const fragment =
    '<mujocoinclude><body name="pod"><freejoint/><geom type="sphere" size=".1"/></body></mujocoinclude>';
  const s = await createWasmSimulation(source, {
    assets: { "parts/moving.xml": new TextEncoder().encode(fragment) },
  });
  try {
    assert.equal(s.id("body", "pod"), 1);
    await assert.rejects(createWasmSimulation(source), /moving.xml/);
    assert.equal(s.step().data.time, 0.002);
  } finally {
    s.dispose();
  }
  await assert.rejects(
    createWasmSimulation("<mujoco><oops/></mujoco>"),
    /oops/,
  );
  await assert.rejects(createWasmSimulation(new Uint8Array()), /binary/);
});

test("an expanded MJCF scene runs on the official backend", async () => {
  const scene = `<mujoco><option cone="elliptic" integrator="implicit"/>
 <worldbody><geom type="plane" size="0 0 .1"/>
 <replicate count="4" offset=".22 0 0"><body pos="0 0 .09"><freejoint/><geom size=".1"/></body></replicate>
 </worldbody></mujoco>`;
  const sim = await createWasmSimulation(scene);
  try {
    assert.equal(sim.model.nbody, 5);
    const copy = sim.contacts();
    assert.equal(copy.length, 4);
    const initial = copy[0].force[0];
    for (let i = 0; i < 20; i++) sim.step().forward().contacts();
    assert.equal(copy[0].force[0], initial);
    assert.notEqual(sim.contacts()[0].force[0], initial);
  } finally {
    sim.dispose();
  }
});

test("URDF slider and compiled MJB share the same motion", async () => {
  const robot = `<robot name="slider">
 <link name="base"/>
 <link name="block"><collision><geometry><sphere radius="0.1"/></geometry></collision></link>
 <joint name="rail" type="prismatic"><parent link="base"/><child link="block"/>
 <axis xyz="0 0 1"/><limit lower="-10" upper="10" effort="2" velocity="5"/></joint>
 </robot>`;
  const a = await createWasmSimulation(robot);
  let b;
  try {
    b = await createWasmSimulation(a.binary());
    assert.equal(a.id("joint", "rail"), 0);
    a.step(10).forward();
    b.step(10).forward();
    assert.deepEqual(b.state(), a.state());
    assert.ok(Math.abs(a.data.qpos[0] + 0.0021582) < 1e-15);
  } finally {
    b?.dispose();
    a.dispose();
  }
});

test("RK4 linearization error leaves the official runtime usable", async () => {
  const sim = await createWasmSimulation(xml);
  try {
    const initial = sim.state();
    assert.throws(() => sim.linearize(), /RK4/);
    assert.deepEqual(sim.state(), initial);
    assert.equal(sim.step().data.time, 0.002);
  } finally {
    sim.dispose();
  }
});

test("kinetic sensor observation precedes the energy flag reset", async () => {
  const xml =
    '<mujoco><worldbody><body pos="0 0 1"><joint type="slide"/><geom mass="1" size=".1"/></body></worldbody><sensor><e_kinetic/></sensor></mujoco>';
  const wasm = await createWasmSimulation(xml);
  try {
    for (const sim of [new Simulation(xml), wasm]) {
      sim.data.qvel[0] = 2;
      sim.forward();
      assert.deepEqual([...sim.data.sensordata], [2]);
      assert.deepEqual([...sim.data.energy], [0, 0]);
    }
  } finally {
    wasm.dispose();
  }
});

test("binary imports respect byte offsets and always remove temporary MEMFS files", async () => {
  const s = await createWasmSimulation(xml);
  const fs = s.module.FS;
  const existing = "/tmp/mujoco-typescript-0.mjb";
  fs.writeFile(existing, "preserve");
  let restored;
  try {
    const before = fs.readdir("/tmp").sort();
    const bytes = s.binary();
    const padded = new Uint8Array(bytes.length + 20);
    padded.set(bytes, 8);
    restored = await createWasmSimulation(
      padded.subarray(8, 8 + bytes.length),
      { module: s.module },
    );
    assert.equal(restored.model.nv, s.model.nv);
    await assert.rejects(
      createWasmSimulation(new Uint8Array([1, 2, 3, 4]), { module: s.module }),
    );
    assert.deepEqual(fs.readdir("/tmp").sort(), before);
    assert.equal(new TextDecoder().decode(fs.readFile(existing)), "preserve");
  } finally {
    restored?.dispose();
    fs.unlink(existing);
    s.dispose();
  }
});
