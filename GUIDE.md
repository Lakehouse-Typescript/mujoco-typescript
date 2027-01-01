# MuJoCo controllers, WebAssembly and CLI

[Project overview](README.md) · [Quick start](README.md#quick-start) · [CLI](README.md#command-line) · [Features](FEATURES.md)

[Run a feedback controller](#run-a-feedback-controller) · [Run DeepMind’s engine](#run-deepminds-engine) · [Command line](#command-line)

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

## Record selected columns

Use `rolloutInto` to record directly into reusable `Float64Array` columns. This pendulum example passes seconds and radians to `eureqa-typescript` for a velocity estimate. The simulation also records angular velocity for comparison.

```js
import { rolloutInto } from "mujoco-typescript";
import { differentiate, regressionMetrics } from "eureqa-typescript";

const motion = {
  time: new Float64Array(201),
  qpos0: new Float64Array(201),
  qvel0: new Float64Array(201),
};
rolloutInto(sim, motion, { steps: 200, frameSkip: 5 });
const estimate = differentiate(motion.time, motion.qpos0);
console.log(regressionMetrics(motion.qvel0, estimate).rmse);
```

Both engines return the same column object you supplied. Reuse it for another run or use disjoint views of one buffer for each trial. Each observation column includes the initial sample. Use `steps` entries for a control column such as `ctrl0`, one per interval.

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

## Development

```sh
npm run typecheck
npm test
npm run coverage
```

The tests compare both backends with recorded Python MuJoCo 4.2.0 outputs. The [reference guide](reference/README.md) covers regeneration and larger local comparisons.
