# MuJoCo TypeScript

Simulate a pendulum, a falling ball or a humanoid and measure contact forces in Node.js or a browser. Load an MJCF model in TypeScript or [MuJoCo via WebAssembly](GUIDE.md#run-deepminds-engine). Both engines share the same control and rollout methods.

Node.js 20+ · [Quick start](#quick-start) · [CLI](#command-line) · [Features](https://github.com/Lakehouse-Typescript/mujoco-typescript/blob/main/FEATURES.md) · [Guide](https://github.com/Lakehouse-Typescript/mujoco-typescript/blob/main/GUIDE.md) · [Ecosystem](https://github.com/Lakehouse-Typescript/lakehouse-ecosystem-docs) · [Apache 2.0](LICENSE) · [Notice](NOTICE)

## Quick start

From the project directory, try the pendulum and humanoid models.

```sh
npm ci
npm run demo
npm run demo:humanoid
```

The pendulum run tracks angle and angular velocity for two seconds. The humanoid has 27 degrees of freedom and 21 controls.

## Explore the models

Run `npm run viewer` and open the local URL it prints.

- Adjust the pendulum’s motor torque and watch the joint angle and energy change.
- Switch to DeepMind’s humanoid to try five starting poses, orbit the model and inspect ground contacts.

For offline use, run `npm run viewer:offline` and open `build/viewer.html` directly.

To use the package elsewhere, run `npm pack` here, then `npm install /path/to/mujoco-typescript-0.1.0.tgz` in your app.

## Simulate a falling ball

Save this as `ball.mjs` in the project directory and run `node ball.mjs`. Once the one-kilogram ball comes to rest, the plane pushes up with about `9.81` newtons of force.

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

`step(n)` advances the simulation by `n` time steps. Call `forward()` to update geometry, sensor readings and contacts at that instant. The native engine ships as a standalone ES module with zero runtime dependencies.

## Command line

After `npm run build`, use `node dist/cli.js --help` for options or `node dist/cli.js --version` to check the version. The installed command is `mujoco-ts`.

Run `node dist/cli.js examples/pendulum.xml --steps 100` to print the state after 100 integration steps. Compare it with the same command at `--steps 0` to see the initial state.

[Feedback controller](GUIDE.md#run-a-feedback-controller) · [CLI](GUIDE.md#command-line) · [Reference checks](reference/README.md)
