import {
  MjData,
  mj_getState,
  mj_setState,
  mj_integratePos,
  mj_differentiatePos,
} from "./data.js";
import { mj_step } from "./dynamics.js";
import type { MjModel } from "./model.js";

export interface Transition {
  /** Derivatives of next state with respect to state and control, row-major. */
  A: Float64Array;
  B: Float64Array;
  /** Derivatives of the sensor readings produced during the step. */
  C: Float64Array;
  D: Float64Array;
}
type Output = Float64Array | null;
export function mjd_transitionFD(
  m: MjModel,
  d: MjData,
  eps: number,
  centered: boolean,
  A: Output,
  B: Output,
  C: Output,
  D: Output,
) {
  if (!(eps > 0 && Number.isFinite(eps)))
    throw new RangeError("Expected a positive finite difference step");
  const n = m.nv,
    nx = 2 * n,
    ns = m.nsensordata,
    nu = m.nu;
  for (const [out, size] of [
    [A, nx * nx],
    [B, nx * nu],
    [C, ns * nx],
    [D, ns * nu],
  ] as const) {
    if (out && out.length !== size)
      throw new RangeError(`Expected ${size} derivative entries`);
  }
  const initial = mj_getState(m, d),
    dx = new Float64Array(n);
  const nominal = new MjData(m),
    plus = new MjData(m),
    minus = new MjData(m);
  function evaluate(out: MjData, i: number, h: number) {
    mj_setState(m, out, initial);
    if (i >= nx) out.ctrl[i - nx] += h;
    else if (i >= n) out.qvel[i - n] += h;
    else if (i >= 0) {
      dx[i] = h;
      mj_integratePos(m, out.qpos, dx, 1);
      dx[i] = 0;
    }
    mj_step(m, out);
  }
  evaluate(nominal, -1, 0);
  for (let i = 0; i < nx + nu; i++) {
    const control = i >= nx,
      X = control ? B : A,
      Y = control ? D : C;
    if (!X && !Y) continue;
    const j = control ? i - nx : i,
      width = control ? nu : nx;
    const range = control ? m.actuators[j].ctrlrange : null;
    const available = (h: number) =>
      !range ||
      [d.ctrl[j], d.ctrl[j] + h].every((x) => x >= range[0] && x <= range[1]);
    const fwd = available(eps),
      back = (centered || !fwd) && available(-eps);
    if (fwd) evaluate(plus, i, eps);
    if (back) evaluate(minus, i, -eps);
    const a = back ? minus : nominal,
      b = fwd ? plus : nominal,
      dt = fwd && back ? 2 * eps : eps;
    if (X) {
      mj_differentiatePos(m, dx, dt, a.qpos, b.qpos);
      for (let k = 0; k < n; k++) {
        X[k * width + j] = dx[k];
        X[(n + k) * width + j] = (b.qvel[k] - a.qvel[k]) / dt;
      }
      dx.fill(0);
    }
    // MuJoCo reuses position-stage sensors for velocity perturbations, and
    // both earlier stages for control perturbations (including e_kinetic).
    if (Y)
      for (const sensor of m.sensors) {
        const reuse = control
          ? sensor.stage !== "acceleration"
          : i >= n && sensor.stage === "position";
        for (let k = sensor.adr; k < sensor.adr + sensor.dim; k++)
          Y[k * width + j] = reuse
            ? 0
            : (b.sensordata[k] - a.sensordata[k]) / dt;
      }
  }
}
export function linearize(
  m: MjModel,
  d: MjData,
  eps = 1e-6,
  centered = true,
): Transition {
  const nx = 2 * m.nv,
    ns = m.nsensordata,
    nu = m.nu;
  const A = new Float64Array(nx * nx),
    B = new Float64Array(nx * nu),
    C = new Float64Array(ns * nx),
    D = new Float64Array(ns * nu);
  mjd_transitionFD(m, d, eps, centered, A, B, C, D);
  return { A, B, C, D };
}
