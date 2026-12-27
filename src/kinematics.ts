import { checkData, MjData, type Axis } from "./data.js";
import {
  add,
  axisAngle,
  basis,
  checkVector,
  cross,
  diagonalTensor,
  dot,
  factor,
  inner,
  matVec,
  mulQuat,
  normalize,
  quat,
  quatToMat,
  rotate,
  scale,
  solve,
  sub,
  vec,
  zero,
  type Numbers,
  type Vec3,
} from "./math.js";
import type { Body, MjModel } from "./model.js";

function linear(a: Axis, p: Numbers) {
  return a.rot ? cross(a.direction, sub(p, a.anchor)) : a.direction;
}
export function velocity(
  d: MjData,
  dofs: number[],
  p: Numbers,
  end = Infinity,
) {
  let v = zero(),
    w = zero();
  for (const i of dofs) {
    if (i >= end) break;
    const a = d.axes[i];
    v = add(v, scale(linear(a, p), d.qvel[i]));
    if (a.rot) w = add(w, scale(a.direction, d.qvel[i]));
  }
  return { v, w };
}

// Differentiate each screw axis in the parent frame. Supplying qacc adds J*qacc to Jdot*qvel.
export function acceleration(
  d: MjData,
  dofs: number[],
  p: Numbers,
  v: Vec3,
  qacc?: Numbers,
) {
  let lin = zero(),
    ang = zero();
  for (const i of dofs) {
    const a = d.axes[i],
      rate = d.qvel[i],
      acc = qacc?.[i] ?? 0;
    const t = add(scale(a.derivative, rate), scale(a.direction, acc));
    if (a.rot) {
      ang = add(ang, t);
      lin = add(
        lin,
        add(
          cross(t, sub(p, a.anchor)),
          scale(cross(a.direction, sub(v, a.velocity)), rate),
        ),
      );
    } else lin = add(lin, t);
  }
  return { lin, ang };
}

export function mj_kinematics(m: MjModel, d: MjData) {
  checkData(m, d);
  checkVector(d.qpos, m.nq, "qpos");
  checkVector(d.qvel, m.nv, "qvel");
  for (const b of m.bodies) {
    const i = b.id,
      par = b.parent,
      pq = i ? quat(d.xquat, 4 * par) : b.quat;
    let p = i ? add(vec(d.xpos, 3 * par), rotate(pq, b.pos)) : b.pos,
      q = i ? mulQuat(pq, b.quat) : b.quat;
    for (const jid of b.joints) {
      const j = m.joints[jid],
        s = j.qposadr,
        k = j.dofadr;
      const axis = rotate(q, j.axis);
      let anchor = add(p, rotate(q, j.pos));
      if (j.type === "free") {
        p = vec(d.qpos, s);
        anchor = p;
        q = normalize(quat(d.qpos, s + 3));
      } else if (j.type === "slide") p = add(p, scale(axis, d.qpos[s] - j.ref));
      else {
        q = mulQuat(
          q,
          j.type === "ball"
            ? normalize(quat(d.qpos, s))
            : axisAngle(j.axis, d.qpos[s] - j.ref),
        );
        p = sub(anchor, rotate(q, j.pos));
      }
      d.xanchor.set(anchor, 3 * jid);
      d.xaxis.set(axis, 3 * jid);
      if (j.type === "free") {
        for (let l = 0; l < 3; l++)
          d.axes[k + l] = {
            rot: false,
            direction: basis[l],
            anchor,
            velocity: zero(),
            derivative: zero(),
          };
      }
      const start = j.type === "free" ? k + 3 : k;
      const { v, w } = velocity(d, b.dofs, anchor, start);
      for (let l = start; l < k + j.nv; l++) {
        const direction = j.nv === 1 ? axis : rotate(q, basis[l - start]);
        d.axes[l] = {
          rot: j.type !== "slide",
          direction,
          anchor,
          velocity: v,
          derivative: cross(w, direction),
        };
      }
    }
    q = normalize(q);
    d.xpos.set(p, 3 * i);
    d.xquat.set(q, 4 * i);
    d.xmat.set(quatToMat(q), 9 * i);
    const iq = mulQuat(q, b.iquat);
    d.xipos.set(add(p, rotate(q, b.ipos)), 3 * i);
    d.xiquat.set(iq, 4 * i);
    d.ximat.set(quatToMat(iq), 9 * i);
  }
  for (const [items, positions, quats, matrices] of [
    [m.geoms, d.geom_xpos, d.geom_xquat, d.geom_xmat],
    [m.sites, d.site_xpos, d.site_xquat, d.site_xmat],
  ] as const) {
    for (const item of items) {
      const i = item.id,
        b = item.body,
        q = quat(d.xquat, 4 * b),
        r = mulQuat(q, item.quat);
      positions.set(add(vec(d.xpos, 3 * b), rotate(q, item.pos)), 3 * i);
      quats.set(r, 4 * i);
      matrices.set(quatToMat(r), 9 * i);
    }
  }
  const mass = m.body_mass;
  d.subtree_com.fill(0);
  for (let i = m.nbody - 1; i >= 0; i--) {
    const b = m.bodies[i];
    for (let j = 0; j < 3; j++) {
      const k = 3 * i + j;
      d.subtree_com[k] += b.mass * d.xipos[k];
      if (i) d.subtree_com[3 * b.parent + j] += d.subtree_com[k];
      d.subtree_com[k] = mass[i] ? d.subtree_com[k] / mass[i] : d.xipos[k];
    }
    if (i) mass[b.parent] += mass[i];
  }
}

export function mj_jac(
  m: MjModel,
  d: MjData,
  jacp: Float64Array | null,
  jacr: Float64Array | null,
  point: Numbers,
  body: number,
) {
  checkData(m, d);
  const b = m.body(body);
  checkVector(point, 3, "point");
  for (const out of [jacp, jacr])
    if (out) {
      if (out.length !== 3 * m.nv)
        throw new RangeError("Jacobian requires 3 * nv entries");
      out.fill(0);
    }
  for (const i of b.dofs) {
    const a = d.axes[i],
      v = linear(a, point);
    for (let j = 0; j < 3; j++) {
      if (jacp) jacp[j * m.nv + i] = v[j];
      if (jacr && a.rot) jacr[j * m.nv + i] = a.direction[j];
    }
  }
}
type Output = Float64Array | null;
export function mj_jacBody(
  m: MjModel,
  d: MjData,
  p: Output,
  r: Output,
  id: number,
) {
  mj_jac(m, d, p, r, vec(d.xpos, 3 * id), id);
}
export function mj_jacBodyCom(
  m: MjModel,
  d: MjData,
  p: Output,
  r: Output,
  id: number,
) {
  mj_jac(m, d, p, r, vec(d.xipos, 3 * id), id);
}
export function mj_jacSite(
  m: MjModel,
  d: MjData,
  p: Output,
  r: Output,
  id: number,
) {
  mj_jac(m, d, p, r, vec(d.site_xpos, 3 * id), m.site(id).body);
}
export function mj_jacGeom(
  m: MjModel,
  d: MjData,
  p: Output,
  r: Output,
  id: number,
) {
  mj_jac(m, d, p, r, vec(d.geom_xpos, 3 * id), m.geom(id).body);
}
export function mj_applyFT(
  m: MjModel,
  d: MjData,
  force: Numbers | null,
  torque: Numbers | null,
  point: Numbers,
  body: number,
  out: Float64Array,
) {
  checkData(m, d);
  if (out.length !== m.nv) throw new RangeError("Expected nv force entries");
  if (force) checkVector(force, 3, "force");
  if (torque) checkVector(torque, 3, "torque");
  checkVector(point, 3, "point");
  for (const i of m.body(body).dofs) {
    const a = d.axes[i];
    if (force) out[i] += dot(linear(a, point), force);
    if (torque && a.rot) out[i] += dot(a.direction, torque);
  }
}
export function mj_fullM(m: MjModel, d: MjData, out: Float64Array) {
  checkData(m, d);
  if (out.length !== m.nv * m.nv)
    throw new RangeError("Expected nv * nv entries");
  out.set(d.massMatrix);
}
export function mj_solveM(
  m: MjModel,
  d: MjData,
  out: Float64Array,
  rhs: Numbers,
) {
  checkData(m, d);
  checkVector(rhs, m.nv, "rhs");
  if (out.length !== m.nv || d.factor.length !== m.nv * m.nv)
    throw new RangeError("Expected an nv vector and a factored mass matrix");
  out.set(solve(d.factor, rhs));
}
export function gravity(m: MjModel) {
  return m.opt.gravityEnabled ? m.opt.gravity : zero();
}

function addInertia(m: MjModel, d: MjData, b: Body) {
  const p = vec(d.xipos, 3 * b.id),
    I = diagonalTensor(b.inertia, quat(d.xiquat, 4 * b.id));
  const { v, w } = velocity(d, b.dofs, p),
    { lin, ang } = acceleration(d, b.dofs, p, v);
  const force = scale(sub(lin, gravity(m)), b.mass),
    torque = add(matVec(I, ang), cross(w, matVec(I, w)));
  const columns = b.dofs.map((i) => linear(d.axes[i], p));
  for (let u = 0; u < b.dofs.length; u++) {
    const i = b.dofs[u],
      a = d.axes[i],
      moment = a.rot ? matVec(I, a.direction) : zero();
    d.qfrc_bias[i] +=
      dot(columns[u], force) + (a.rot ? dot(a.direction, torque) : 0);
    for (let v = 0; v <= u; v++) {
      const j = b.dofs[v],
        other = d.axes[j];
      const entry =
        b.mass * dot(columns[u], columns[v]) +
        (other.rot ? dot(moment, other.direction) : 0);
      d.massMatrix[i * m.nv + j] += entry;
      if (i !== j) d.massMatrix[j * m.nv + i] += entry;
    }
  }
}
export function inertia(m: MjModel, d: MjData) {
  d.massMatrix.fill(0);
  d.qfrc_bias.fill(0);
  for (const b of m.bodies) if (b.dofs.length) addInertia(m, d, b);
  for (const j of m.joints)
    for (let i = j.dofadr; i < j.dofadr + j.nv; i++)
      d.massMatrix[i * (m.nv + 1)] += j.armature;
  d.factor = factor(d.massMatrix, m.nv);
}

export function setConstants(m: MjModel) {
  const d = new MjData(m),
    n = m.nv;
  mj_kinematics(m, d);
  inertia(m, d);
  const weight = (row: Float64Array) => inner(row, solve(d.factor, row));
  m.body_invweight0 = new Float64Array(2 * m.nbody);
  m.dof_invweight0 = new Float64Array(n);
  for (const b of m.bodies) {
    if (!b.dofs.length) continue;
    if (
      m.bodies[b.parent].weld === 0 &&
      b.ipos.every((x) => x === 0) &&
      b.iquat[0] === 1 &&
      b.joints.every((id) => {
        const j = m.joints[id];
        return (
          j.type === "slide" &&
          j.pos.every((x) => x === 0) &&
          j.axis.filter((x) => Math.abs(x) > 1e-14).length === 1
        );
      }) &&
      !m.bodies.some((c) => c.parent === b.id)
    ) {
      m.body_invweight0[2 * b.id] = 1 / b.mass;
      for (const i of b.dofs) m.dof_invweight0[i] = 1 / b.mass;
      continue;
    }
    const p = new Float64Array(3 * n),
      r = new Float64Array(3 * n);
    mj_jacBodyCom(m, d, p, r, b.id);
    for (let k = 0; k < 3; k++) {
      m.body_invweight0[2 * b.id] += weight(p.subarray(k * n, (k + 1) * n)) / 3;
      m.body_invweight0[2 * b.id + 1] +=
        weight(r.subarray(k * n, (k + 1) * n)) / 3;
    }
    for (const id of b.joints) {
      const j = m.joints[id],
        width = j.nv === 1 ? 1 : 3;
      for (let i = j.dofadr; i < j.dofadr + j.nv; i += width) {
        let w = 0;
        for (let k = i; k < i + width; k++) {
          const e = new Float64Array(n);
          e[k] = 1;
          w += weight(e) / width;
        }
        m.dof_invweight0.fill(w, i, i + width);
      }
    }
  }
  m.tendon_invweight0 = Float64Array.from(m.tendons, (t) => weight(t.row));
}

// Accumulate h * d(qfrc_bias)/d(qvel) at fixed qpos. A pair of successive joints
// contributes twice the parent's angular velocity crossed with the child's linear
// velocity. Angular coordinates within one ball or free joint rotate together.
export function addBiasDerivative(
  m: MjModel,
  d: MjData,
  H: Float64Array,
  full: boolean,
) {
  const groups = new Int32Array(m.nv),
    free = new Set<number>();
  for (const j of m.joints) {
    groups.fill(j.dofadr, j.dofadr, j.dofadr + j.nv);
    if (j.type === "free") {
      groups.fill(j.dofadr + 3, j.dofadr + 3, j.dofadr + 6);
      if (!m.bodies.some((b) => b.dofs[0] === j.dofadr && b.dofs.length > 6))
        free.add(j.dofadr);
    }
  }
  if (!full && !free.size) return false;
  for (const b of m.bodies) {
    const ids = b.dofs;
    if (!ids.length || (!full && !free.has(ids[0]))) continue;
    const p = vec(d.xipos, 3 * b.id),
      I = diagonalTensor(b.inertia, quat(d.xiquat, 4 * b.id));
    const V = ids.map((i) => linear(d.axes[i], p)),
      W = ids.map((i) => (d.axes[i].rot ? d.axes[i].direction : zero()));
    const { w } = velocity(d, ids, p),
      Iw = matVec(I, w);
    for (let k = 0; k < ids.length; k++) {
      let dv = zero(),
        dw = zero();
      for (let j = 0; j < ids.length; j++) {
        const rate = d.qvel[ids[j]];
        if (!rate) continue;
        const u = Math.min(k, j),
          v = Math.max(k, j);
        if (groups[ids[k]] === groups[ids[j]]) {
          dv = add(dv, scale(add(cross(W[j], V[k]), cross(W[k], V[j])), rate));
        } else {
          dv = add(dv, scale(cross(W[u], V[v]), 2 * rate));
          dw = add(dw, scale(cross(W[u], W[v]), rate));
        }
      }
      const torque = add(
        matVec(I, dw),
        add(cross(W[k], Iw), cross(w, matVec(I, W[k]))),
      );
      for (let j = 0; j < ids.length; j++)
        H[ids[j] * m.nv + ids[k]] +=
          m.opt.timestep * (b.mass * dot(V[j], dv) + dot(W[j], torque));
    }
  }
  return true;
}
