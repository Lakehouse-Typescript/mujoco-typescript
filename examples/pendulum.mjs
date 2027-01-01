// Run `npm run demo` from the repository root.

import { readFile } from "node:fs/promises";
import { Simulation, rollout } from "mujoco-typescript";

const xml = await readFile(new URL("pendulum.xml", import.meta.url), "utf8");
const sim = new Simulation(xml).reset("release");
const trace = rollout(sim, {
  steps: 200,
  frameSkip: 5,
  controls: (s) => [0.35 * Math.sin(3 * s.data.time)],
});

console.log(" time (s)   angle (rad)   speed (rad/s)");
for (let i = 0; i < trace.time.length; i += 20) {
  console.log(
    [trace.time[i], trace.qpos[i], trace.qvel[i]]
      .map((x) => x.toFixed(4).padStart(11))
      .join("  "),
  );
}
