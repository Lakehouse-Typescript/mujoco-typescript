import { readFile } from "node:fs/promises";
import { Simulation, rollout } from "mujoco-typescript";
const xml = await readFile(new URL("humanoid.xml", import.meta.url), "utf8");
const sim = new Simulation(xml);
const trace = rollout(sim, { steps: 100, preserve: false });
console.log({
  degreesOfFreedom: sim.model.nv,
  controls: sim.model.nu,
  elapsed: trace.time.at(-1),
  torso: [...sim.data.body("torso").xpos],
  contacts: sim.contacts().length,
});
