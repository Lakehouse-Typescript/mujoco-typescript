# MuJoCo TypeScript — Rigid body simulation and control

Load MJCF robots, simulate rigid bodies, and run feedback controllers in Node.js and browsers. The native engine uses TypeScript and double-precision typed arrays. The optional WebAssembly entry point runs [Google DeepMind’s MuJoCo](https://github.com/google-deepmind/mujoco/tree/4.2.0) with the same control, state, and rollout methods.

Node.js 20+ · [Quick start](#quick-start) · [Features](FEATURES.md) · [Falling ball](#simulate-a-falling-ball) · [Feedback controller](#run-a-feedback-controller) · [Development](#development) · [License](#license)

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
console.log(sim.contacts()[0].force[0]);
```

`step(n)` advances the integrated state by `n` physics timesteps. Call `forward()` to refresh geometry, sensors, and contacts at the new state. The native entry point is a standalone ES module with zero runtime dependencies.

## Run a feedback controller

From this checkout, the following example loads [pendulum.xml](examples/pendulum.xml) and samples a trajectory every five simulation steps.

```js
import { readFile } from "node:fs/promises";
import { Simulation, rollout } from "mujoco-typescript";

const xml = await readFile("examples/pendulum.xml", "utf8");
const sim = new Simulation(xml).reset("release");
const trace = rollout(sim, {
  steps: 200,
  frameSkip: 5,
  controls: s => [-1.5 * s.data.qpos[0] - 0.8 * s.data.qvel[0]],
});

console.log(trace.time.length, trace.time.at(-1), trace.qpos.at(-1));
```

The result includes the initial state and 200 later observations. By default the simulation returns to its starting state. Pass `preserve: false` to continue at the final state. Use `sim.state()`, `sim.restore(snapshot)`, and `sim.fork()` to compare controllers from the same initial conditions.

The pendulum advances 0.002 seconds per physics step. With `frameSkip: 5`, observations are 0.01 seconds apart. Read a sample from each flat array using the corresponding model dimension as the row width.

```js
const i = 100
const { nq, nu } = sim.model
const pose = trace.qpos.subarray(i * nq, (i + 1) * nq)
const drive = trace.ctrl.subarray(i * nu, (i + 1) * nu)
console.log(trace.time[i].toFixed(2), pose.length, drive.length) // 1.00 1 1
```

Control row `i` drives the interval from observation `i` to `i + 1`. For an open-loop run, pass a flat array of `steps * nu` finite numbers in actuator order as `controls`.

Use `trajectoryColumns(trace)` to copy all observations into equal-length `Float64Array` columns named `time`, `qpos0`, `qvel0`, `sensordata0` and so on. Pass the result to a data frame such as `new DataFrame(trajectoryColumns(trace))` from `pandas-typescript`.

For model training, `trajectoryColumns(trace, { includeControls: true })` pairs each starting state with the controls applied during that interval. This example yields 200 rows with the drive in `ctrl0`, compared with 201 observations for the full trace.

## Run DeepMind’s engine

Install the optional peer with `npm install @mujoco/mujoco`. Use this entry point for mesh assets, replicated mechanisms, flexible bodies, additional solvers, and binary MJB models. The [official bindings](https://github.com/google-deepmind/mujoco/blob/4.2.0/wasm/README.md) expose the underlying engine through `sim.module`. Browser bundlers should serve the accompanying `.wasm` asset.

```js
import { readFile } from "node:fs/promises";
import { createWasmSimulation } from "mujoco-typescript/wasm";

const xml = await readFile("examples/humanoid.xml", "utf8");
const sim = await createWasmSimulation(xml);
try {
  sim.reset("squat").step(50).forward();
  console.log(sim.module.mj_versionString(), sim.contacts().length);
} finally {
  sim.dispose();
}
```

For models using PID actuators, signed distance fields or touch grids, use the [plugin build](reference/README.md#plugin-build). Install the companion archive with `npm install ./mujoco-typescript-plugins-4.2.0.tgz`. From a source checkout, you can also import its factory directly from `./build/plugins/mujoco.js`.

```js
import loadPlugins from "mujoco-typescript-plugins";
import { createWasmSimulation } from "mujoco-typescript/wasm";

const module = await loadPlugins();
export function loadScene(xml, assets = {}) {
  return createWasmSimulation(xml, { module, assets });
}
```

## Command line

The CLI prints one JSON snapshot with model dimensions, time, positions, velocities, controls, sensor readings, and contact forces. Use `mujoco-ts` after installation or run the built script directly from the checkout.

```sh
npm run build
node dist/cli.js examples/pendulum.xml --key release --steps 500 --ctrl=0.4
node dist/cli.js examples/humanoid.xml --engine wasm --key squat --steps 100
node dist/cli.js --help
```

Use comma-separated inputs in actuator order, such as `--ctrl=-0.5,0.2`. For multi-file scenes, supply each referenced file with `--asset name=path`. Use `--engine wasm --module build/plugins/mujoco.js` to load a trusted local WebAssembly factory.

## Guides

[Pendulum](examples/pendulum.mjs) · [Humanoid](examples/humanoid.mjs) · [Reference checks](reference/README.md)

## Development

```sh
npm run typecheck
npm test
npm run coverage
```

The tests compare both backends with recorded Python MuJoCo 4.2.0 outputs. The [reference guide](reference/README.md) covers regeneration and larger local comparisons.

## License

[Apache License 2.0](LICENSE). [NOTICE](NOTICE) credits the original algorithms and humanoid model.
