# MuJoCo TypeScript — MJCF rigid body simulation and control

Load MJCF models, simulate articulated bodies and inspect contact forces in Node.js or a browser. Use the native TypeScript engine or run [MuJoCo via WebAssembly](GUIDE.md#run-deepminds-engine) with the same control and rollout methods.

Node.js 20+ · [Quick start](#quick-start) · [Features](https://github.com/Lakehouse-Typescript/mujoco-typescript/blob/main/FEATURES.md) · [Guide](https://github.com/Lakehouse-Typescript/mujoco-typescript/blob/main/GUIDE.md) · [Ecosystem](https://github.com/Lakehouse-Typescript/lakehouse-ecosystem-docs) · [Apache 2.0](LICENSE) · [Notice](NOTICE)

## Quick start

Run both simulations from the project directory.

```sh
npm ci
npm run demo
npm run demo:humanoid
```

The pendulum example prints position and velocity over two seconds. The humanoid example reports 27 degrees of freedom and 21 controls.

Run `npm run viewer` and open the local URL it prints. Start the pendulum, change its motor torque, and inspect the joint angle and energy. Switch to DeepMind’s humanoid to try five starting poses, orbit the model, and inspect ground contacts.

Run `npm run viewer:offline` to create `build/viewer.html`. Open this file directly to run both examples offline.

To install a local build into another project, run `npm pack` here and `npm install /path/to/mujoco-typescript-0.1.0.tgz` there.

## Simulate a falling ball

Save this as `ball.mjs` and run `node ball.mjs`. The ball falls under gravity and comes to rest on the plane. Its normal force approaches 9.81 N.

```js
import { Simulation } from "mujoco-typescript";

const sim = new Simulation(`<mujoco>
  <worldbody>
    <geom type="plane" size="0 0 0.1"/>
    <body name="ball" pos="0 0 1">
      <freejoint/>
      <geom type="sphere" size="0.1" mass="1"/>
    </body>
  </worldbody>
</mujoco>`);

sim.step(1000).forward();
console.log(sim.data.time, sim.data.body("ball").xpos[2]);
console.log(sim.contacts()[0].force[0].toFixed(2)); // 9.81
```

`step(n)` advances the integrated state by `n` physics timesteps. Call `forward()` to refresh geometry, sensors, and contacts at the new state. The native entry point is a standalone ES module with zero runtime dependencies.

[Feedback controller](GUIDE.md#run-a-feedback-controller) · [CLI](GUIDE.md#command-line) · [Reference checks](reference/README.md)
