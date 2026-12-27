import { test } from "node:test";
import assert from "node:assert/strict";
import { spawnSync } from "node:child_process";
import { mkdtempSync, writeFileSync, rmSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { fileURLToPath } from "node:url";

const cli = (...args) =>
  spawnSync(process.execPath, ["dist/cli.js", ...args], {
    encoding: "utf8",
    cwd: fileURLToPath(new URL("..", import.meta.url)),
  });
test("CLI prints a single usable JSON snapshot for either backend", () => {
  const states = ["native", "wasm"].map((engine) => {
    const result = cli(
      "examples/pendulum.xml",
      "--engine",
      engine,
      "--steps",
      "100",
      "--key",
      "release",
      "--ctrl=-.2",
    );
    assert.equal(result.status, 0, result.stderr);
    const state = JSON.parse(result.stdout);
    assert.equal(state.engine, engine);
    assert.equal(state.nq, 1);
    assert.ok(Math.abs(state.time - 0.2) < 1e-12);
    assert.equal(state.qpos[0], state.sensordata[0]);
    assert.deepEqual(state.ctrl, [-0.2]);
    return state;
  });
  assert.ok(Math.abs(states[0].qpos[0] - states[1].qpos[0]) < 1e-12);
});
test("CLI usage and invalid arguments", () => {
  assert.match(cli("--help").stdout, /Usage: mujoco-ts/);
  for (const args of [
    ["--steps", "-1"],
    ["--engine", "other"],
    ["--key", "bogus"],
    ["--ctrl", "0,1"],
    ["--asset", "bad"],
  ]) {
    const result = cli("examples/pendulum.xml", ...args);
    assert.equal(result.status, 1);
    assert.match(result.stderr, /mujoco-ts:/);
    assert.equal(result.stdout, "");
  }
});

test("CLI loads an explicit WebAssembly factory", () => {
  const file = fileURLToPath(import.meta.resolve("@mujoco/mujoco"));
  const result = cli(
    "examples/pendulum.xml",
    "--engine",
    "wasm",
    "--module",
    file,
    "--steps",
    "2",
  );
  assert.equal(result.status, 0, result.stderr);
  assert.equal(JSON.parse(result.stdout).time, 0.004);
  assert.match(
    cli("examples/pendulum.xml", "--module", file).stderr,
    /--engine wasm/,
  );
});

test("CLI retains state when a large contact list grows WASM memory", () => {
  const temp = mkdtempSync(join(tmpdir(), "mj-contacts-"));
  const file = join(temp, "boxes.xml");
  try {
    writeFileSync(
      file,
      `<mujoco><worldbody>
  <geom type="plane" size="0 0 .1"/>
  <replicate count="96" offset=".3 0 0">
   <body pos="0 0 .099"><freejoint/><geom type="box" size=".1 .1 .1"/></body>
  </replicate>
 </worldbody></mujoco>`,
    );
    const result = cli(file, "--engine", "wasm");
    assert.equal(result.status, 0, result.stderr);
    const snapshot = JSON.parse(result.stdout);
    assert.equal(snapshot.qpos.length, 96 * 7);
    assert.equal(snapshot.qvel.length, 96 * 6);
    assert.equal(snapshot.contacts.length, 96 * 4);
    assert.ok(snapshot.contacts.every((c) => c.force[0] > 0));
  } finally {
    rmSync(temp, { recursive: true, force: true });
  }
});
