import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { reference, compare } from "../reference/compare.mjs";
import { Simulation } from "mujoco-typescript";
import { createWasmSimulation } from "mujoco-typescript/wasm";

for (const fixture of reference.cases) {
  test(`MuJoCo ${reference.version} · ${fixture.name}`, async () => {
    const xml =
      fixture.xml ??
      readFileSync(
        new URL("../examples/" + fixture.file, import.meta.url),
        "utf8",
      );
    const wasm = await createWasmSimulation(xml);
    try {
      for (const [kind, result] of [
        ["native", compare(fixture)],
        ["wasm", compare(fixture, () => wasm)],
      ]) {
        const tol =
          kind === "wasm"
            ? 1e-9
            : fixture.name === "cylinder-plane"
              ? 1e-7
              : 1e-8;
        assert.ok(result.total > 0);
        for (const [key, err] of Object.entries(result.errors))
          assert.ok(
            err.scaled < tol,
            `${kind} ${key}[${err.i}] at step ${err.step} was ${err.actual}, expected ${err.expected}`,
          );
      }
    } finally {
      wasm.dispose();
    }
  });
}
for (const name of [
  "two-link",
  "sphere-drop",
  "limits",
  "rotated-slide",
  "relative-frames",
]) {
  test("one-step linearization · " + name, async () => {
    const { xml, inputs } = reference.cases.find((f) => f.name === name);
    const native = new Simulation(xml),
      wasm = await createWasmSimulation(xml);
    try {
      for (const sim of [native, wasm]) {
        for (const [k, v] of Object.entries(inputs)) sim.data[k].set(v);
        sim.forward();
      }
      for (const centered of [true, false]) {
        const saved = native.state(),
          savedWasm = wasm.state();
        const x = native.linearize(1e-6, centered),
          y = wasm.linearize(1e-6, centered);
        for (const k of ["A", "B", "C", "D"]) {
          assert.equal(x[k].length, y[k].length);
          x[k].forEach((v, i) =>
            assert.ok(
              Math.abs(v - y[k][i]) < 5e-8,
              `${k}[${i}] ${v} vs ${y[k][i]}`,
            ),
          );
        }
        assert.deepEqual(native.state(), saved);
        assert.deepEqual(wasm.state(), savedWasm);
      }
    } finally {
      wasm.dispose();
    }
  });
}

test("surface mixing matches MuJoCo for damping, stiffness, and priority", async () => {
  for (const [mix, ra, rb, priority] of [
    ["min", ".03 .7", ".04 1.3", 0],
    ["geometric", "0 -2", "0 -3", 0],
    ["max", "0 -2", ".03 .7", 0],
    ["geometric", "-150 -1", "-20 -5", 0],
    ["min", "-150 -1", "-20 -5", 1],
  ]) {
    const xml = `<mujoco>
    <option solmix="series" fricmix="${mix}"/>
    <worldbody>
    <geom type="plane" size="0 0 .1" friction=".2 .04 .03" solref="${ra}" priority="${priority}"/>
    <body pos="0 0 .09"><freejoint/><geom size=".1" mass="1" solref="${rb}" friction=".6 .08 .015"/></body>
    </worldbody></mujoco>`;
    const native = new Simulation(xml),
      wasm = await createWasmSimulation(xml);
    try {
      const a = native.contacts()[0],
        b = wasm.contacts()[0];
      for (const field of ["solref", "solimp", "friction", "force"]) {
        assert.equal(a[field].length, b[field].length);
        a[field].forEach((x, i) =>
          assert.ok(
            Math.abs(x - b[field][i]) < 1e-8,
            `${field}[${i}] ${x} vs ${b[field][i]}`,
          ),
        );
      }
    } finally {
      wasm.dispose();
    }
  }
});
