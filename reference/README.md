# Comparing results with MuJoCo

[Project overview](../README.md) · [Quick start](../README.md#quick-start) · [CLI](../README.md#command-line) · [Features](../FEATURES.md) · [Guide](../GUIDE.md)

Run these checks locally from the source checkout. The recorded examples and the large gallery answer different questions. The examples measure numerical agreement at several points in a trajectory. The gallery checks the range of models the WebAssembly engine can compile and step.

## Recorded trajectories

```sh
npm ci
npm test
npm run reference:sweep -- 1000
```

[Google DeepMind’s MuJoCo 4.2.0](https://github.com/google-deepmind/mujoco/tree/4.2.0) produced the 19 cases in `reference/cases.json`. For each engine the tests check 6,433 values including joint positions, velocities, accelerations, mass matrices, body and site poses, forces, energy and sensors. The examples include the original humanoid, free rotation, nested frames, moving reference frames, contact, friction, limits, tendons, coupled joints and all four native integrators.

Each comparison measures `abs(actual - expected) / (1 + abs(expected))`. The tolerance for the native engine is `1e-8`, with `1e-7` for the spinning cylinder in contact with a plane. The WebAssembly tolerance is `1e-9`. The tests check array lengths and finite results before comparing individual values. Five cases also compare centered and one-sided transition derivatives directly with the official runtime.

The sweep generates reproducible two-body systems using seed 7351. Each trial varies the geometry, initial conditions, applied forces and control. It compares the two engines at steps 0, 1 and 20. A local 1,000-trial run checked 90,000 values with a largest scaled difference of `8.68e-14`.

To reproduce the recorded trajectories, use a Python environment with MuJoCo 4.2.0 and NumPy. The generator prints JSON to standard output, so you can review changes before updating the fixtures.

```sh
mkdir -p build
python reference/generate.py > build/regenerated.json
diff -u reference/cases.json build/regenerated.json
```

## Plugin build

The optional build compiles the original C and C++ engine and links the [PID, SDF and touch grid plugins](https://github.com/google-deepmind/mujoco/tree/4.2.0/plugin) into one WebAssembly module. It uses the upstream source tree as input and writes files under `build/`. The local build used Emscripten 4.0.10, CMake and Ninja. Activate the Emscripten SDK in the shell before building. The first build fetches MuJoCo’s CMake dependencies.

```sh
git clone --depth 1 --branch 4.2.0 https://github.com/google-deepmind/mujoco.git build/upstream
npm run build:plugins -- build/upstream
npm pack ./build/plugins
npm run build
node dist/cli.js build/upstream/model/plugin/actuator/pid.xml --engine wasm \
  --module build/plugins/mujoco.js --ctrl=.1,.1,.1,.1 --steps 1500
```

The pack command produces the installable `mujoco-typescript-plugins-4.2.0.tgz` companion. The four sliders use different gains. After three simulated seconds the two controllers with integral gain put their sliders within 0.00004 m of the 0.1 m target.

Keep `mujoco.js` and `mujoco.wasm` together. The optional `@mujoco/mujoco` peer provides matching TypeScript declarations. The engine version and plugin registration order are part of MJB compatibility. This build uses `sdf,actuator,sensor` by default. To match a different order reported by the Python gallery script, set `MUJOCO_PLUGIN_ORDER` to the reported comma-separated list when running `npm run build:plugins`.

## Upstream model gallery

The gallery reads every XML file in the upstream [model directory](https://github.com/google-deepmind/mujoco/tree/4.2.0/model), supplies its assets, advances two steps and checks the time, positions and velocities. The optional Python comparison checks each value against a scaled tolerance of `1e-8`. Generating the compiled models uses about 650 MiB of local storage.

```sh
npm run reference:gallery -- build/upstream --module build/plugins/mujoco.js
python reference/gallery.py build/upstream build/gallery.json --binary-dir build/models
npm run reference:gallery -- build/upstream --module build/plugins/mujoco.js \
  --compare build/gallery.json --binary-dir build/models
```

| Local check on MuJoCo 4.2.0 | Result |
| --- | --- |
| Native TypeScript, XML load and two steps | 2 of 117 models, the mannequin and humanoid |
| Official npm module, XML load and two steps | 104 of 117 models |
| Plugin build, XML load and two steps | 117 of 117 models |
| Plugin build, independently compiled XML compared with Python | 116 of 117 models |
| Plugin build, Python-compiled MJB compared with Python | 117 of 117 models, 110,910 values, largest scaled difference `2.60e-10` or less |

Run `npm run reference:gallery -- build/upstream --native` for the native compiler diagnostics, or `npm run reference:gallery -- build/upstream` for the official npm build. The plugin build handles 13 additional models that use plugins. For the independent XML comparison, omit `--binary-dir build/models` from the last command. On this machine, `replicate/stonehenge.xml` starts with box positions differing by about `3.6e-15` m between native Python and both WebAssembly builds. The effect on the contact set changes one vertical velocity by about 0.0172 m/s at step two. Sharing the same compiled MJB gives matching initial geometry and motion. The comparison reports this difference directly and returns a nonzero exit code whenever a tolerance is exceeded.

The gallery measures short-term behavior on this specific model set. For a new controller, compare the quantities and time horizon that matter to your application.
