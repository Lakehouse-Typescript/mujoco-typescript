#!/usr/bin/env node
import { createRequire } from "node:module";
import { readFile } from "node:fs/promises";
import { parseArgs } from "node:util";
import { resolve } from "node:path";
import { pathToFileURL } from "node:url";
import { Simulation, type Simulator } from "./simulation.js";
import { count } from "./math.js";
import { ModelError } from "./xml.js";

const help = `Usage: mujoco-ts MODEL.xml [options]

  --engine native|wasm   TypeScript (default) or DeepMind WebAssembly
  --module PATH          Load a trusted local WASM factory with --engine wasm
  --steps N              Integrate N steps, default 0
  --ctrl X,Y,...         Constant actuator inputs
  --key NAME             Start from a named keyframe
  --asset NAME=PATH      Supply an include or WASM asset (repeatable)
  -h, --help             Show this help
  --version              Print the installed version

Example:
  mujoco-ts pendulum.xml --steps 100

The WASM engine also accepts binary .mjb files. Output is a JSON snapshot.`;
async function run() {
  const { values, positionals } = parseArgs({
    allowPositionals: true,
    options: {
      engine: { type: "string", default: "native" },
      module: { type: "string" },
      steps: { type: "string", default: "0" },
      ctrl: { type: "string" },
      key: { type: "string" },
      asset: { type: "string", multiple: true },
      help: { type: "boolean", short: "h" },
      version: { type: "boolean" },
    },
  });
  if (values.version)
    return console.log(
      createRequire(import.meta.url)("../package.json").version,
    );
  if (values.help) {
    console.log(help);
    return;
  }
  if (positionals.length !== 1) throw new Error(help);
  const path = positionals[0],
    binary = /\.mjb$/i.test(path);
  if (!["native", "wasm"].includes(values.engine))
    throw new Error("Choose --engine native or wasm");
  if (values.engine !== "wasm" && values.module !== undefined)
    throw new Error("Use --engine wasm with --module");
  if (values.engine !== "wasm" && binary)
    throw new Error("Use --engine wasm with binary models");
  if (!/^\d+$/.test(values.steps))
    throw new Error("--steps requires a nonnegative integer");
  const n = count(Number(values.steps));
  const bytes = await readFile(path);
  let sim: Simulator;
  const assets: Record<string, Uint8Array> = Object.create(null);
  for (const entry of values.asset ?? []) {
    const i = entry.indexOf("=");
    if (i <= 0 || i === entry.length - 1)
      throw new Error("Expected --asset NAME=PATH");
    assets[entry.slice(0, i)] = await readFile(entry.slice(i + 1));
  }
  if (values.engine === "wasm") {
    const { createWasmSimulation, loadMuJoCo } = await import("./wasm.js");
    const load: typeof loadMuJoCo =
      values.module === undefined
        ? loadMuJoCo
        : (await import(pathToFileURL(resolve(values.module)).href)).default;
    if (typeof load !== "function")
      throw new Error("Expected a module exporting a default MuJoCo factory");
    const module = await load({ print: console.error });
    sim = await createWasmSimulation(binary ? bytes : bytes.toString("utf8"), {
      assets,
      module,
    });
  } else sim = new Simulation(bytes.toString("utf8"), { assets });
  try {
    if (values.key !== undefined) sim.reset(values.key);
    if (values.ctrl !== undefined)
      sim.control(
        values.ctrl.split(",").map((v) => (v.trim() ? Number(v) : NaN)),
      );
    sim.step(n).forward();
    const contacts = sim
      .contacts()
      .map(({ geom1, geom2, dist, pos, force }) => ({
        geom1,
        geom2,
        dist,
        pos,
        force: [...force],
      }));
    // Copy contacts before borrowing state views. Creating the contact list
    // can grow WebAssembly memory and detach any earlier views.
    const { nq, nv, nu, nsensordata } = sim.model,
      { time, qpos, qvel, ctrl, sensordata } = sim.data;
    console.log(
      JSON.stringify(
        {
          engine: values.engine,
          nq,
          nv,
          nu,
          nsensordata,
          time,
          qpos: [...qpos],
          qvel: [...qvel],
          ctrl: [...ctrl],
          sensordata: [...sensordata],
          contacts,
        },
        null,
        2,
      ),
    );
  } finally {
    sim.dispose?.();
  }
}
run().catch((error: unknown) => {
  let message = error instanceof Error ? error.message : String(error);
  if (error instanceof ModelError && message.includes("Unsupported"))
    message += "\nFor extended MJCF support, try --engine wasm.";
  if (message.includes("Cannot find package '@mujoco/mujoco'"))
    message = "Install @mujoco/mujoco to use --engine wasm.";
  if (
    error instanceof Error &&
    "code" in error &&
    error.code === "ERR_PARSE_ARGS_UNKNOWN_OPTION"
  )
    message =
      message.split(". To specify a positional argument")[0] +
      "\nRun mujoco-ts --help for usage.";
  console.error("mujoco-ts: " + message);
  process.exitCode = 1;
});
