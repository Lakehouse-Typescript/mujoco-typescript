import { readFile } from "node:fs/promises";
import { createWasmSimulation } from "mujoco-typescript/wasm";

const xml = await readFile(new URL("humanoid.xml", import.meta.url), "utf8");
const sim = await createWasmSimulation(xml);
try {
  sim.reset("squat").step(50).forward();
  console.log({
    version: sim.module.mj_versionString(),
    time: sim.data.time,
    contacts: sim.contacts().length,
    binaryBytes: sim.binary().length,
  });
} finally {
  sim.dispose();
}
