// Local differential check against the upstream WebAssembly runtime.
import { Simulation } from "mujoco-typescript";
import { createWasmSimulation } from "mujoco-typescript/wasm";

const trials = Number(process.argv[2] ?? 100);
if (!Number.isSafeInteger(trials) || trials < 1)
  throw new Error("Expected a positive trial count");
let seed = 7351;
const random = () =>
  (seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0) / 2 ** 32;
const vector = (n, bound) =>
  Array.from({ length: n }, () => bound * (random() * 2 - 1));
let worst = { scaled: 0 },
  total = 0;
for (let i = 0; i < trials; i++) {
  const integrator = ["Euler", "RK4", "implicitfast", "implicit"][i % 4];
  const joint = i % 8 < 4 ? "hinge" : "slide";
  const xml = `<mujoco>
 <compiler angle="radian"/>
 <option timestep=".002" integrator="${integrator}"/>
 <worldbody><body euler="${vector(3, 1).join(" ")}">
 <joint name="root" type="${joint}" axis="${vector(3, 1).join(" ")}" damping=".2" armature=".01" stiffness=".3"/>
 <geom type="capsule" fromto="0 0 0 .1 .1 -.35" size=".03" mass="${0.2 + random()}"/>
 <body pos=".1 .1 -.35" euler="${vector(3, 1).join(" ")}" gravcomp="${random()}">
 <joint type="ball" pos="0 0 .1" damping=".005" stiffness=".01"/>
 <geom type="box" size=".09 .1 .04" mass="${0.1 + random()}" pos=".01 .07 0"/>
 <site name="tip" pos=".02 0 -.1"/>
 </body></body></worldbody>
 <actuator><position joint="root" kp="1" kv=".1" gear="1.5"/></actuator>
 <sensor><framepos objtype="site" objname="tip"/><gyro site="tip"/><accelerometer site="tip"/></sensor>
 </mujoco>`;
  const native = new Simulation(xml),
    ref = await createWasmSimulation(xml);
  try {
    const q = vector(4, 1),
      length = Math.hypot(...q);
    native.data.qpos.set([random() - 0.5, ...q.map((v) => v / length)]);
    native.data.qvel.set(vector(4, 2));
    native.data.ctrl.set(vector(1, 0.5));
    native.data.xfrc_applied.set(vector(6, 0.1), 12);
    ref.restore(native.state());
    for (const steps of [0, 1, 19]) {
      for (const sim of [native, ref]) sim.step(steps).forward();
      for (const key of [
        "qpos",
        "qvel",
        "qacc",
        "sensordata",
        "qfrc_bias",
        "qfrc_passive",
      ]) {
        const x = native.data[key],
          y = ref.data[key];
        if (x.length !== y.length) throw new Error(`Shape mismatch in ${key}`);
        for (let j = 0; j < x.length; j++) {
          const scaled = Math.abs(x[j] - y[j]) / (1 + Math.abs(y[j]));
          if (!Number.isFinite(scaled)) throw new Error("Non-finite result");
          if (scaled > worst.scaled)
            worst = {
              scaled,
              trial: i,
              integrator,
              key,
              j,
              actual: x[j],
              expected: y[j],
            };
          total++;
        }
      }
    }
  } finally {
    ref.dispose();
  }
}
console.log({ trials, total, worst });
if (worst.scaled > 1e-8) process.exitCode = 1;
