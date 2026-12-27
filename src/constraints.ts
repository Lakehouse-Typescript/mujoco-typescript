import type { Contact, MjData } from "./data.js";
import type { MjModel, SolverParams, Limited } from "./model.js";
import { mj_applyFT } from "./kinematics.js";
import {
  clamp,
  factor,
  inner,
  logMap,
  norm,
  quat,
  scale,
  solve,
  unit,
  vec,
} from "./math.js";

interface Row {
  J: Float64Array;
  target: number;
  R: number;
  lo: number;
  hi: number;
}

function parameters(m: MjModel, p: SolverParams, pos: number, weight: number) {
  const bound = (x: number) => clamp(x, 0.0001, 0.9999);
  const [a, b, width, midpoint, power] = p.solimp;
  const start = bound(a),
    end = bound(b),
    mid = bound(midpoint),
    exponent = Math.max(1, power);
  const x = Math.min(1, Math.abs(pos) / width);
  const y =
    width <= 1e-15
      ? 0.5
      : x <= mid
        ? mid * (x / mid) ** exponent
        : 1 - (1 - mid) * ((1 - x) / (1 - mid)) ** exponent;
  const imp = start + (end - start) * y;
  let [time, ratio] = p.solref;
  if (time > 0 !== ratio > 0) {
    time = 0.02;
    ratio = 1;
  }
  if (time > 0 && m.opt.refsafe) time = Math.max(time, 2 * m.opt.timestep);
  const K = time > 0 ? 1 / (end * time * ratio) ** 2 : -time / end ** 2;
  const B = ratio > 0 ? 2 / (end * time) : -ratio / end;
  return { K: K * imp, B, R: Math.max(1e-15, (weight * (1 - imp)) / imp) };
}
function rowsFor(m: MjModel, d: MjData) {
  const rows: Row[] = [];
  if (!m.opt.constraint) return rows;
  const axis = (i: number) => {
    const x = new Float64Array(m.nv);
    x[i] = 1;
    return x;
  };
  function row(
    J: Float64Array,
    pos: number,
    weight: number,
    p: SolverParams,
    lo = 0,
    hi = Infinity,
  ) {
    const { K, B, R } = parameters(m, p, pos, weight);
    rows.push({ J, target: -K * pos - B * inner(J, d.qvel), R, lo, hi });
  }
  for (const e of m.equalities)
    if (m.opt.equality && d.eq_active[e.id]) {
      const a = m.joints[e.joint1],
        b = m.joints[e.joint2],
        x = b ? d.qpos[b.qposadr] - b.ref : 0;
      const J = axis(a.dofadr);
      const [k0, k1, k2, k3, k4] = e.polycoef;
      const pos =
        d.qpos[a.qposadr] -
        a.ref -
        (k0 + x * (k1 + x * (k2 + x * (k3 + x * k4))));
      if (b) J[b.dofadr] -= k1 + x * (2 * k2 + x * (3 * k3 + 4 * x * k4));
      row(
        J,
        pos,
        m.dof_invweight0[a.dofadr] + (b ? m.dof_invweight0[b.dofadr] : 0),
        e,
        -Infinity,
      );
    }
  for (const j of m.joints)
    if (m.opt.frictionloss && j.frictionloss > 0)
      for (let k = j.dofadr; k < j.dofadr + j.nv; k++)
        row(
          axis(k),
          0,
          m.dof_invweight0[k],
          j.frictionParams,
          -j.frictionloss,
          j.frictionloss,
        );
  function limit(p: Limited, value: number, J: Float64Array, weight: number) {
    if (!p.range) return;
    const lo = value - p.range[0] - p.margin,
      hi = p.range[1] - value - p.margin;
    if (lo < 0) row(J, lo, weight, p);
    if (hi < 0)
      row(
        J.map((x) => -x),
        hi,
        weight,
        p,
      );
  }
  if (m.opt.limit) {
    for (const j of m.joints)
      if (j.range) {
        const i = j.dofadr;
        if (j.type === "ball") {
          const v = logMap(quat(d.qpos, j.qposadr)),
            dist = j.range[1] - norm(v) - j.margin;
          if (dist < 0 && norm(v) > 0) {
            const J = new Float64Array(m.nv);
            J.set(scale(unit(v), -1), i);
            row(J, dist, m.dof_invweight0[i], j);
          }
        } else limit(j, d.qpos[j.qposadr], axis(i), m.dof_invweight0[i]);
      }
    for (const t of m.tendons)
      limit(t, d.ten_length[t.id], t.row, m.tendon_invweight0[t.id]);
  }
  function contact(c: Contact) {
    const pos = c.dist - c.includemargin;
    if (pos >= 0) return;
    const a = m.geoms[c.geom1].body,
      b = m.geoms[c.geom2].body;
    const weight = m.body_invweight0[2 * a] + m.body_invweight0[2 * b];
    const direction = (k: number) => {
      const J = new Float64Array(m.nv),
        v = vec(c.frame, 3 * (k % 3));
      for (const [body, sign] of [
        [a, -1],
        [b, 1],
      ]) {
        const x = scale(v, sign);
        mj_applyFT(m, d, k < 3 ? x : null, k >= 3 ? x : null, c.pos, body, J);
      }
      return J;
    };
    const normal = direction(0);
    c.efc_address = rows.length;
    if (c.dim === 1) {
      row(normal, pos, weight, c);
      return;
    }
    const mu2 = c.friction[0] ** 2;
    const diag = (weight * (1 + mu2) * 2 * mu2) / m.opt.impratio;
    for (let k = 1; k < c.dim; k++) {
      const tangent = direction(k);
      for (const sign of [1, -1])
        row(
          normal.map((v, i) => v + sign * c.friction[k - 1] * tangent[i]),
          pos,
          diag,
          c,
        );
    }
  }
  for (const c of d.contact) contact(c);
  return rows;
}

function publish(d: MjData, rows: Row[]) {
  d.qfrc_constraint.fill(0);
  d.efc_force = Float64Array.from(rows, (r) =>
    clamp((r.target - inner(r.J, d.qacc)) / r.R, r.lo, r.hi),
  );
  for (let k = 0; k < rows.length; k++)
    for (let i = 0; i < d.qacc.length; i++)
      d.qfrc_constraint[i] += rows[k].J[i] * d.efc_force[k];
  for (const c of d.contact) {
    const i = c.efc_address;
    c.force.fill(0);
    if (i < 0) continue;
    if (c.dim === 1) c.force[0] = d.efc_force[i];
    for (let j = 0; j < c.dim - 1; j++) {
      const a = d.efc_force[i + 2 * j],
        b = d.efc_force[i + 2 * j + 1];
      c.force[0] += a + b;
      c.force[j + 1] = (a - b) * c.friction[j];
    }
  }
}

// Minimize the convex acceleration-space objective with a damped Newton step.
// Each clamped dual force contributes curvature only on its unsaturated interval.
export function constraints(m: MjModel, d: MjData, inverse: boolean) {
  const rows = rowsFor(m, d),
    n = m.nv,
    M = d.massMatrix,
    f = d.qfrc_smooth;
  if (inverse) {
    publish(d, rows);
    return;
  }
  const a = d.qacc;
  a.set(solve(d.factor, f));
  if (!rows.length) {
    publish(d, rows);
    return;
  }
  function objective(
    x: Float64Array,
    gradient?: Float64Array,
    H?: Float64Array,
  ) {
    let cost = 0;
    for (let i = 0; i < n; i++) {
      const v = inner(M.subarray(i * n, i * n + n), x);
      cost += x[i] * (0.5 * v - f[i]);
      if (gradient) gradient[i] = v - f[i];
    }
    for (const r of rows) {
      const err = r.target - inner(r.J, x),
        force = clamp(err / r.R, r.lo, r.hi);
      cost += force * (err - 0.5 * r.R * force);
      if (!gradient || !H) continue;
      const active = force > r.lo && force < r.hi;
      for (let i = 0; i < n; i++)
        if (r.J[i]) {
          gradient[i] -= r.J[i] * force;
          if (active)
            for (let j = 0; j <= i; j++)
              H[i * n + j] += (r.J[i] * r.J[j]) / r.R;
        }
    }
    return cost;
  }
  if (objective(d.qacc_warmstart) < objective(a)) a.set(d.qacc_warmstart);
  const g = new Float64Array(n),
    next = new Float64Array(n);
  for (let k = 0; k < m.opt.iterations; k++) {
    const H = M.slice(),
      cost = objective(a, g, H);
    if (inner(g, g) < Math.max(1e-26, m.opt.tolerance ** 2)) break;
    const step = solve(factor(H, n), g),
      decrease = inner(step, g);
    let alpha = 1;
    for (;;) {
      for (let i = 0; i < n; i++) next[i] = a[i] - alpha * step[i];
      if (
        objective(next) <=
          cost - 1e-4 * alpha * decrease + 1e-14 * (1 + Math.abs(cost)) ||
        alpha < 1e-12
      )
        break;
      alpha *= 0.5;
    }
    a.set(next);
    if (alpha * decrease < 1e-25) break;
  }
  publish(d, rows);
}
