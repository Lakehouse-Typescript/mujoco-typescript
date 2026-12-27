// Local smoke check for a checkout of google-deepmind/mujoco.
import { readFile, readdir } from "node:fs/promises";
import { join, dirname, resolve, relative, sep } from "node:path";
import { pathToFileURL } from "node:url";
import { parseArgs } from "node:util";
import { Simulation } from "mujoco-typescript";
import { createWasmSimulation } from "mujoco-typescript/wasm";

const { values, positionals } = parseArgs({
  allowPositionals: true,
  options: {
    native: { type: "boolean" },
    module: { type: "string" },
    compare: { type: "string" },
    "binary-dir": { type: "string" },
  },
});
if (positionals.length !== 1)
  throw new Error("Pass the path to the upstream MuJoCo checkout");
if (values.native && (values.module || values["binary-dir"]))
  throw new Error(
    "Choose --native for XML or --module and --binary-dir for WebAssembly",
  );
const module = values.module
  ? await (await import(pathToFileURL(resolve(values.module)).href)).default()
  : undefined;
const reference = values.compare
  ? JSON.parse(await readFile(values.compare, "utf8"))
  : undefined;
const root = resolve(positionals[0], "model");
const paths = (await readdir(root, { recursive: true, withFileTypes: true }))
  .filter((f) => f.isFile())
  .map((f) => join(f.parentPath ?? f.path, f.name))
  .sort();
const files = paths.filter((path) => path.endsWith(".xml"));
const failed = [];
let passed = 0,
  total = 0,
  worst = { scaled: 0 };
async function loadScene(path, title) {
  if (values["binary-dir"]) {
    const bytes = await readFile(
      join(values["binary-dir"], title.replace(/\.xml$/, ".mjb")),
    );
    return createWasmSimulation(bytes, { module });
  }
  const dir = dirname(path);
  const xml = await readFile(path, "utf8"),
    assets = Object.create(null);
  for (const candidate of paths) {
    const name = relative(dir, candidate).split(sep).join("/");
    if (
      candidate !== path &&
      (!name.startsWith("../") || xml.includes(name)) &&
      /\.(xml|obj|png|msh|jpg|stl|svg|ply|bin|vtu)$/i.test(name)
    )
      assets[name] = await readFile(candidate);
  }
  return values.native
    ? new Simulation(xml, { assets })
    : createWasmSimulation(xml, { assets, module });
}
for (const path of files) {
  const title = relative(root, path).split(sep).join("/");
  let sim;
  try {
    sim = await loadScene(path, title);
    sim.step(2).forward();
    if (
      !sim.data.qpos.every(Number.isFinite) ||
      !sim.data.qvel.every(Number.isFinite) ||
      !(sim.data.time > 0)
    )
      throw new Error("Invalid state after two steps");
    if (reference) {
      if (!values.native && reference.version !== sim.module.mj_versionString())
        throw new Error("Engine versions differ");
      const sample = reference.samples[title];
      if (!sample) throw new Error("Missing Python reference");
      let peak = 0;
      for (const key of ["time", "qpos", "qvel"]) {
        const actual = key === "time" ? [sim.data.time] : sim.data[key],
          expected = key === "time" ? [sample.time] : sample[key];
        if (actual.length !== expected.length)
          throw new Error("Shape mismatch in " + key);
        for (let i = 0; i < actual.length; i++) {
          const scaled =
            Math.abs(actual[i] - expected[i]) / (1 + Math.abs(expected[i]));
          if (!Number.isFinite(scaled))
            throw new Error("Invalid comparison in " + key);
          peak = Math.max(peak, scaled);
          if (scaled > worst.scaled)
            worst = {
              scaled,
              title,
              key,
              i,
              actual: actual[i],
              expected: expected[i],
            };
          total++;
        }
      }
      if (peak > 1e-8) throw new Error("Scaled difference " + peak);
    }
    passed++;
  } catch (error) {
    failed.push([title, String(error).split("\n")[0]]);
  } finally {
    sim?.dispose?.();
  }
}
console.log({
  files: files.length,
  passed,
  failed,
  ...(reference ? { total, worst } : {}),
});
if (
  !files.length ||
  failed.length ||
  (reference && files.length !== Object.keys(reference.samples).length)
)
  process.exitCode = 1;
