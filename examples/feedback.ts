import { rollout, type Simulator } from "mujoco-typescript";

// Both backends expose the same feedback loop for pendulum.xml.
export function stabilize(sim: Simulator) {
  return rollout(sim.reset("release"), {
    steps: 300,
    frameSkip: 5,
    controls(s) {
      const angle = s.sensor("angle")[0];
      const speed = s.sensor("speed")[0];
      return [-1.5 * angle - 0.8 * speed];
    },
  });
}
