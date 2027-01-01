# Simulation API

[Project overview](README.md) · [Quick start](README.md#quick-start) · [CLI](README.md#command-line) · [Guide](GUIDE.md)

## Choose an engine

| Capability | Native TypeScript | DeepMind WebAssembly |
| --- | --- | --- |
| Entry point | `new Simulation(xml)` | `await createWasmSimulation(xml)` from `mujoco-typescript/wasm` |
| Runtime | ES modules and typed arrays | Optional `@mujoco/mujoco` peer |
| Model source | MJCF text or a compiled `MjModel` | MJCF text, URDF through MuJoCo’s XML loader, or MJB bytes |
| State and control | Synchronous | Synchronous after loading |
| Lifetime | JavaScript garbage collection | `dispose()` or TypeScript `using` |
| Best fit | Analyzing and controlling small articulated systems | The broader MuJoCo compiler, collision, plugin and solver features available in the installed WASM build |

Both implementations satisfy `Simulator`. Choose an engine explicitly so the same model always follows the selected implementation. For large models, the official backend provides the optimized sparse engine. See the [upstream simulation guide](https://mujoco.readthedocs.io/en/stable/programming/simulation.html) for the model and data lifecycle.

### Shared methods

| Method | Result |
| --- | --- |
| `forward()` | Refresh derived quantities, including sensors, positions, mass matrix, and contacts |
| `step(n = 1)` | Advance by a nonnegative integer number of physics steps |
| `control(values)` | Set exactly `model.nu` finite control inputs |
| `reset(key?)` | Restore the reference state or a named or indexed keyframe and run forward dynamics |
| `state(mask?)` | Copy a packed state, defaulting to `mjtState.mjSTATE_INTEGRATION` |
| `restore(values, mask?)` | Restore the matching packed state and refresh derived values |
| `fork()` | Create independent simulation data at the current state. Native forks share the compiled model |
| `id(kind, nameOrId)` | Resolve a typed object name or check a numeric index |
| `sensor(nameOrId)` | Copy a sensor’s current values |
| `contacts()` | Copy geometry IDs, positions, frames, distances, friction and six-component forces |
| `massMatrix()` | Copy the dense `nv × nv` inertia matrix |
| `jacobian(kind, nameOrId)` | Return `position` and `rotation` matrices, each `3 × nv`. Choose `body`, `com`, `geom` or `site` |
| `inverse()` | Evaluate required generalized forces in `data.qfrc_inverse` using the current `qacc` |
| `linearize(eps = 1e-6, centered = true)` | Compute one-step transition and sensor Jacobians. Use Euler or implicit integration for cross-engine comparisons |

All matrices use row-major storage. Positions use metres, time uses seconds, angles in state vectors use radians, and quaternions use scalar-first order `[w, x, y, z]`. A free joint stores seven positions and six velocities. A ball joint stores four positions and three velocities. Use `mj_integratePos` and `mj_differentiatePos` for tangent-space updates.

### Timing and rollouts

`step()` follows MuJoCo’s evaluation order. The integrator updates time, positions and velocities after evaluating the forces. Use `step().forward()` when observations should describe the new instant. In a split control loop, call `mj_step1(m, d)`, set `ctrl` or external forces, then call `mj_step2(m, d)`. The split loop uses Euler for RK4 models, following MuJoCo.

`rollout(sim, { steps, frameSkip, controls, preserve })` samples the starting state and each interval endpoint. Supply controls as a flat array with one row per interval or a synchronous function `(sim, interval) => values`. Each row stays in effect for `frameSkip` timesteps, default 1. Omit controls to retain the existing inputs. The default `preserve: true` restores the full integration state in a finally block, including when a controller throws.

| Output | Shape |
| --- | --- |
| `time` | `steps + 1` |
| `qpos`, `qvel` | `(steps + 1) × nq`, `(steps + 1) × nv` |
| `sensordata` | `(steps + 1) × nsensordata` |
| `ctrl` | `steps × nu` |

`rolloutInto(sim, columns, options)` accepts the same options and writes selected components directly into caller-owned `Float64Array` views. Use `time` or zero-based component names such as `qpos2`, `qvel2`, `sensordata0` and `ctrl0`. Each control column has `steps` entries and each observation column has `steps + 1`. Give every column a distinct region of storage separate from the simulation. Sensor columns and feedback callbacks trigger a forward evaluation at each sample. Position, velocity and time come directly from the integrator.

For linearization, let `nx = 2 * nv + na` and `ns = nsensordata`. The matrices have shapes `A[nx,nx]`, `B[nx,nu]`, `C[ns,nx]`, and `D[ns,nu]`. Position perturbations use velocity coordinates. At control bounds the derivative uses an available one-sided perturbation. Sensor derivatives follow MuJoCo’s stage reuse, including position-stage sampling of `e_kinetic` during velocity perturbations.

### Native model support

The native compiler and dense solver implement the following MJCF subset. Use the WebAssembly entry point for the complete set supported by your installed MuJoCo build.

- Model hierarchy, nested rigid frames, inherited defaults, class selection, nested XML includes, named lookup, explicit and geometry-derived inertia, full symmetric inertia tensors, degree and radian input, quaternion, Euler, axis-angle, xy-axis and z-axis frames.
- Hinge, slide, ball and free joints, armature, damping, springs, gravity compensation, applied joint and Cartesian forces, joint limits, friction loss, joint polynomial equalities and fixed tendons.
- Scalar motor, position and velocity actuators targeting hinges, slides and fixed tendons, with gear ratios, control bounds and force bounds.
- Euler with implicit joint damping, RK4 with tangent-space rotation stages, implicit and implicitfast velocity integration. Dense acceleration-space Newton solves with pyramidal friction, contact dimensions 1, 3, 4 and 6, contact masks, exclusions, margins, gaps and solver reference and impedance parameters. Material mixing supports minimum, maximum and geometric friction, along with average and series compliance.
- Plane against sphere, capsule, box, cylinder and ellipsoid. Sphere against sphere, capsule, box and cylinder. Capsule against capsule and box. Box against box. Collision pairs outside this table raise a model error when selected.
- Joint, ball, actuator, tendon, frame, subtree, clock and energy sensors, plus site accelerometers, gyroscopes and velocimeters. Frame position, orientation, axes and velocity sensors support moving references through `reftype` and `refname`. Native visual metadata, cameras, lights and material declarations serve as scene annotations. The included viewer projects sphere and capsule geometry from the two example models.

The native API exposes `MjModel.fromXML(xml)`, `MjModel.from_xml_string(xml)`, `loadXML(xml)` and `new MjData(model)`. The model is the reusable description. Treat its topology, mass and geometry as fixed after compilation. Data owns live arrays for one running system. For example, `data.joint("hinge").qpos[0] = 0.5` edits the simulation state. Follow direct edits with `mj_forward(model, data)`. Read `data.body(name).xpos` for a body frame, `data.xipos` for centres of mass, and `data.site(name).xmat` for a site rotation.

`mj_name2id` returns −1 for an unknown name and `mj_id2name` returns null for an unnamed object. Named accessors throw on invalid indices. `mj_jac`, `mj_jacBody`, `mj_jacBodyCom`, `mj_jacGeom`, `mj_jacSite`, `mj_applyFT`, `mj_solveM`, `mj_fullM`, `mj_contactForce` and `mjd_transitionFD` write to typed output buffers. The first three entries of a contact force are force components in the contact frame. The remaining three are torque components. The first frame axis is the normal from the first geom toward the second.

### XML assets and binary models

Both constructors accept an in-memory file map. Native includes look in the model directory and then the directory of the enclosing XML file. Supply each path once.

```js
const xml = '<mujoco><worldbody><include file="arm.xml"/></worldbody></mujoco>';
const assets = {
  "arm.xml": '<root><body><joint/><geom size=".1"/></body></root>',
};
const sim = new Simulation(xml, { assets });
```

For the official build, pass `{ assets }` to `createWasmSimulation` with XML strings or `Uint8Array` file contents. The virtual file system belongs to one compilation. `sim.binary()` returns a copy of the MJB model. Load it with `await createWasmSimulation(bytes)` using a matching engine version and plugin registration order. The [plugin build guide](reference/README.md#plugin-build) covers PID, SDF and touch grid models. Store a separate `state()` snapshot for the current motion.

`sim.module`, `sim.model` and `sim.data` provide direct access to the official bindings. Treat the model and data handles as borrowed. Call `sim.dispose()` on every instance, including forks. Read live WASM arrays afresh after allocations and use `.slice()` for persistent values. Release any additional handles created through the raw bindings according to the [official memory management guide](https://github.com/google-deepmind/mujoco/blob/4.2.0/wasm/README.md#memory-management). To customize module initialization, load a module with `loadMuJoCo(options)` and pass it as `{ module }` to the constructor.
