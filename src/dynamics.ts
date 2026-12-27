import { checkData, mj_integratePos, type MjData } from "./data.js";
import {
  acceleration,
  addBiasDerivative,
  gravity,
  inertia,
  mj_applyFT,
  mj_kinematics,
  velocity,
} from "./kinematics.js";
import { mj_collision } from "./collision.js";
import { constraints } from "./constraints.js";
import {
  add,
  diagonalTensor,
  matVec,
  zero,
  checkVector,
  clamp,
  col,
  conjugate,
  count,
  cross,
  dot,
  factor,
  inner,
  logMap,
  mulQuat,
  norm,
  quat,
  quatToMat,
  rotate,
  scale,
  solve,
  solveGeneral,
  sub,
  vec,
  type Numbers,
} from "./math.js";
import type { Actuator, MjModel, Sensor } from "./model.js";

function passive(m: MjModel, d: MjData) {
  const f = d.qfrc_passive,
    g = gravity(m);
  let potential = 0;
  f.fill(0);
  for (const b of m.bodies) {
    const p = vec(d.xipos, 3 * b.id);
    potential -= b.mass * dot(g, p);
    if (b.gravcomp)
      mj_applyFT(m, d, scale(g, -b.mass * b.gravcomp), null, p, b.id, f);
  }
  for (const j of m.joints) {
    const i = j.qposadr,
      v = j.dofadr;
    if (m.opt.damper)
      for (let k = 0; k < j.nv; k++) f[v + k] -= j.damping * d.qvel[v + k];
    if (!m.opt.spring || !j.stiffness) continue;
    const delta =
      j.nq === 1
        ? [d.qpos[i] - j.springref]
        : j.type === "ball"
          ? logMap(quat(d.qpos, i))
          : [
              ...sub(vec(d.qpos, i), vec(m.qpos0, i)),
              ...logMap(
                mulQuat(conjugate(quat(m.qpos0, i + 3)), quat(d.qpos, i + 3)),
              ),
            ];
    for (let k = 0; k < j.nv; k++) f[v + k] -= j.stiffness * delta[k];
    potential += 0.5 * j.stiffness * inner(delta, delta);
  }
  for (const t of m.tendons) {
    let x = 0;
    for (const j of m.joints)
      if (j.nq === 1) x += d.qpos[j.qposadr] * t.row[j.dofadr];
    d.ten_length[t.id] = x;
    const v = (d.ten_velocity[t.id] = inner(t.row, d.qvel));
    const dx = m.opt.spring
      ? x - clamp(x, t.springlength[0], t.springlength[1])
      : 0;
    for (let i = 0; i < m.nv; i++)
      f[i] -=
        t.row[i] * (t.stiffness * dx + (m.opt.damper ? t.damping * v : 0));
    potential += 0.5 * t.stiffness * dx ** 2;
  }
  const energyPos =
    m.opt.energy || m.sensors.some((s) => s.type === "e_potential");
  d.energy[0] = energyPos ? potential : 0;
  if (m.opt.energy || m.sensors.some((s) => s.type === "e_kinetic")) {
    let kinetic = 0;
    for (let i = 0; i < m.nv; i++)
      kinetic +=
        d.qvel[i] *
        inner(d.massMatrix.subarray(i * m.nv, (i + 1) * m.nv), d.qvel);
    d.energy[1] = kinetic / 2;
  } else d.energy[1] = 0;
}

function actuatorInput(m: MjModel, d: MjData, a: Actuator) {
  const u = d.ctrl[a.id];
  return m.opt.clampctrl && a.ctrlrange
    ? clamp(u, a.ctrlrange[0], a.ctrlrange[1])
    : u;
}
function transmission(m: MjModel, d: MjData) {
  for (const a of m.actuators) {
    const j = m.joints[a.joint];
    d.actuator_length[a.id] =
      a.gear * (j ? d.qpos[j.qposadr] : d.ten_length[a.tendon]);
    d.actuator_velocity[a.id] =
      a.gear * (j ? d.qvel[j.dofadr] : d.ten_velocity[a.tendon]);
  }
}
function actuation(m: MjModel, d: MjData) {
  checkVector(d.ctrl, m.nu, "ctrl");
  const f = d.qfrc_actuator;
  f.fill(0);
  d.actuator_force.fill(0);
  if (!m.opt.actuation) return;
  for (const a of m.actuators) {
    const i = a.id,
      j = m.joints[a.joint];
    let force =
      a.gain * actuatorInput(m, d, a) -
      a.kp * d.actuator_length[i] -
      a.kv * d.actuator_velocity[i];
    if (a.forcerange) force = clamp(force, a.forcerange[0], a.forcerange[1]);
    d.actuator_force[i] = force;
    if (j) f[j.dofadr] += a.gear * force;
    else
      for (let k = 0; k < m.nv; k++)
        f[k] += a.gear * force * m.tendons[a.tendon].row[k];
  }
}

function objectFrame(
  m: MjModel,
  d: MjData,
  type: Sensor["objtype"],
  i: number,
) {
  const site = type === "site",
    geom = type === "geom",
    com = type === "body";
  const b = m.bodies[site ? m.sites[i].body : geom ? m.geoms[i].body : i];
  const p = vec(
    site ? d.site_xpos : geom ? d.geom_xpos : com ? d.xipos : d.xpos,
    3 * i,
  );
  const q = quat(
    site ? d.site_xquat : geom ? d.geom_xquat : com ? d.xiquat : d.xquat,
    4 * i,
  );
  return { p, q, b };
}
function frameSensor(m: MjModel, d: MjData, s: Sensor): Numbers {
  const { p, q, b } = objectFrame(m, d, s.objtype, s.objid);
  if (s.reference) {
    const ref = objectFrame(m, d, s.reference.type, s.reference.id);
    const inv = conjugate(ref.q),
      offset = sub(p, ref.p);
    if (s.type === "framepos") return rotate(inv, offset);
    if (s.type === "framequat") return mulQuat(inv, q);
    if (s.type.endsWith("axis"))
      return rotate(inv, col(quatToMat(q), "xyz".indexOf(s.type[5])));
    const a = velocity(d, b.dofs, p),
      r = velocity(d, ref.b.dofs, ref.p);
    // The origin of a rotating observer also carries points away from its axis.
    return rotate(
      inv,
      s.type === "frameangvel"
        ? sub(a.w, r.w)
        : sub(sub(a.v, r.v), cross(r.w, offset)),
    );
  }
  if (s.type === "framepos") return p;
  if (s.type === "framequat") return q;
  if (s.type.endsWith("axis"))
    return col(quatToMat(q), "xyz".indexOf(s.type[5]));
  const { v, w } = velocity(d, b.dofs, p);
  if (s.type === "framelinvel") return v;
  if (s.type === "frameangvel") return w;
  if (s.type === "gyro" || s.type === "velocimeter")
    return rotate(conjugate(q), s.type === "gyro" ? w : v);
  const { lin, ang } = acceleration(d, b.dofs, p, v, d.qacc);
  if (s.type === "frameangacc") return ang;
  const specific = sub(lin, gravity(m));
  return s.type === "accelerometer" ? rotate(conjugate(q), specific) : specific;
}
function subtree(m: MjModel, d: MjData, id: number, angular: boolean) {
  const center = vec(d.subtree_com, 3 * id);
  let total = zero(),
    mass = 0;
  for (const b of m.bodies) {
    let ancestor = b.id;
    while (ancestor > id) ancestor = m.bodies[ancestor].parent;
    if (ancestor !== id || !b.mass) continue;
    const p = vec(d.xipos, 3 * b.id),
      { v, w } = velocity(d, b.dofs, p);
    const momentum = scale(v, b.mass);
    mass += b.mass;
    if (angular) {
      const I = diagonalTensor(b.inertia, quat(d.xiquat, 4 * b.id));
      total = add(total, add(matVec(I, w), cross(sub(p, center), momentum)));
    } else total = add(total, momentum);
  }
  return angular || !mass ? total : scale(total, 1 / mass);
}

function readSensor(m: MjModel, d: MjData, s: Sensor): Numbers {
  const i = s.objid;
  switch (s.type) {
    case "subtreecom":
      return vec(d.subtree_com, 3 * i);
    case "subtreelinvel":
    case "subtreeangmom":
      return subtree(m, d, i, s.type === "subtreeangmom");
    case "e_potential":
      return [d.energy[0]];
    case "e_kinetic":
      return [d.energy[1]];
    case "clock":
      return [d.time];
    case "jointpos":
    case "ballquat":
      return d.joint(i).qpos;
    case "jointvel":
    case "ballangvel":
      return d.joint(i).qvel;
    case "jointactuatorfrc":
      return [d.qfrc_actuator[m.joints[i].dofadr]];
    case "actuatorpos":
      return [d.actuator_length[i]];
    case "actuatorvel":
      return [d.actuator_velocity[i]];
    case "actuatorfrc":
      return [d.actuator_force[i]];
    case "tendonpos":
      return [d.ten_length[i]];
    case "tendonvel":
      return [d.ten_velocity[i]];
    default:
      return frameSensor(m, d, s);
  }
}
function sensors(m: MjModel, d: MjData, late: boolean) {
  for (const s of m.sensors) {
    if (late !== (s.stage === "acceleration")) continue;
    const x = readSensor(m, d, s);
    for (let j = 0; j < s.dim; j++)
      d.sensordata[s.adr + j] =
        s.cutoff && s.dim !== 4 ? clamp(x[j], -s.cutoff, s.cutoff) : x[j];
  }
}

export function mj_step1(m: MjModel, d: MjData) {
  mj_kinematics(m, d);
  inertia(m, d);
  mj_collision(m, d);
  passive(m, d);
  transmission(m, d);
  sensors(m, d, false);
  // MuJoCo clears both energy slots after the position stage when only e_kinetic was sampled.
  if (!m.opt.energy && !m.sensors.some((s) => s.type === "e_potential"))
    d.energy[1] = 0;
}
function finish(m: MjModel, d: MjData, inverse = false) {
  actuation(m, d);
  checkVector(d.qfrc_applied, m.nv, "qfrc_applied");
  checkVector(d.xfrc_applied, 6 * m.nbody, "xfrc_applied");
  const f = d.qfrc_smooth;
  for (let i = 0; i < m.nv; i++)
    f[i] =
      d.qfrc_passive[i] -
      d.qfrc_bias[i] +
      d.qfrc_applied[i] +
      d.qfrc_actuator[i];
  for (const b of m.bodies)
    if (b.dofs.length) {
      const i = b.id;
      mj_applyFT(
        m,
        d,
        vec(d.xfrc_applied, 6 * i),
        vec(d.xfrc_applied, 6 * i + 3),
        vec(d.xipos, 3 * i),
        i,
        f,
      );
    }
  constraints(m, d, inverse);
  checkVector(d.qacc, m.nv, "qacc");
  sensors(m, d, true);
}
export function mj_forward(m: MjModel, d: MjData) {
  mj_step1(m, d);
  finish(m, d);
}
export function mj_inverse(m: MjModel, d: MjData) {
  mj_step1(m, d);
  finish(m, d, true);
  for (let i = 0; i < m.nv; i++)
    d.qfrc_inverse[i] =
      inner(d.massMatrix.subarray(i * m.nv, i * m.nv + m.nv), d.qacc) +
      d.qfrc_bias[i] -
      d.qfrc_passive[i] -
      d.qfrc_constraint[i];
}

function advance(m: MjModel, d: MjData) {
  const h = m.opt.timestep,
    n = m.nv,
    full = m.opt.integrator === "implicit",
    implicit = full || m.opt.integrator === "implicitfast";
  let acc = d.qacc;
  if (
    implicit ||
    (m.opt.damper && m.opt.eulerdamp && m.joints.some((j) => j.damping))
  ) {
    const H = d.massMatrix.slice();
    for (const j of m.joints)
      for (let k = j.dofadr; k < j.dofadr + j.nv; k++)
        if (m.opt.damper) H[k * n + k] += h * j.damping;
    function addDamping(row: Float64Array, coefficient: number) {
      for (let i = 0; i < n; i++)
        for (let j = 0; j < n; j++)
          H[i * n + j] += h * coefficient * row[i] * row[j];
    }
    if (implicit) {
      for (const t of m.tendons)
        if (m.opt.damper && t.damping) addDamping(t.row, t.damping);
      if (m.opt.actuation)
        for (const a of m.actuators)
          if (a.kv) {
            const j = m.joints[a.joint],
              k = a.kv * a.gear ** 2;
            if (j) H[j.dofadr * (n + 1)] += h * k;
            else addDamping(m.tendons[a.tendon].row, k);
          }
    }
    const rhs = d.qfrc_smooth.map((x, i) => x + d.qfrc_constraint[i]);
    acc =
      implicit && addBiasDerivative(m, d, H, full)
        ? solveGeneral(H, rhs)
        : solve(factor(H, n), rhs);
  }
  d.qacc_warmstart.set(d.qacc);
  for (let i = 0; i < n; i++) d.qvel[i] += h * acc[i];
  mj_integratePos(m, d.qpos, d.qvel, h);
  d.time += h;
}

function rk4(m: MjModel, d: MjData) {
  const h = m.opt.timestep,
    t = d.time,
    p = d.qpos.slice(),
    v = d.qvel.slice();
  const sensor = d.sensordata.slice(),
    energy = d.energy.slice();
  const dv = new Float64Array(m.nv),
    dp = new Float64Array(m.nv);
  let rate = v;
  for (let stage = 0; stage < 4; stage++) {
    const w = stage === 0 || stage === 3 ? 1 / 6 : 1 / 3;
    for (let k = 0; k < m.nv; k++) {
      dv[k] += w * d.qacc[k];
      dp[k] += w * rate[k];
    }
    if (stage === 3) break;
    const dt = stage === 2 ? h : h / 2;
    d.qpos.set(p);
    mj_integratePos(m, d.qpos, rate, dt);
    for (let k = 0; k < m.nv; k++) d.qvel[k] = v[k] + dt * d.qacc[k];
    d.time = t + dt;
    // Integrate rotation vectors in the tangent space at the original orientation (RKMK).
    const previous = rate;
    rate = d.qvel.slice();
    for (const j of m.joints)
      if (j.nv > 1) {
        const k = j.dofadr + j.nv - 3,
          omega = vec(rate, k);
        let r = scale(vec(previous, k), dt);
        const angle = norm(r);
        if (angle > Math.PI)
          r = scale(
            r,
            1 - (2 * Math.PI * Math.round(angle / (2 * Math.PI))) / angle,
          );
        const theta = norm(r),
          c =
            theta < 1e-4
              ? 1 / 12 + theta ** 2 / 720
              : (1 - theta / 2 / Math.tan(theta / 2)) / theta ** 2;
        const y = cross(r, omega);
        rate.set(add(omega, add(scale(y, 0.5), scale(cross(r, y), c))), k);
      }
    mj_forward(m, d);
  }
  d.qacc_warmstart.set(d.qacc);
  d.qacc.set(dv);
  d.sensordata.set(sensor);
  d.energy.set(energy);
  d.qpos.set(p);
  mj_integratePos(m, d.qpos, dp, h);
  for (let k = 0; k < m.nv; k++) d.qvel[k] = v[k] + h * dv[k];
  d.time = t + h;
}

function validateStep(m: MjModel, d: MjData) {
  checkData(m, d);
  if (!(m.opt.timestep > 0 && Number.isFinite(m.opt.timestep)))
    throw new RangeError("Expected a finite positive timestep");
}
export function mj_step2(m: MjModel, d: MjData) {
  validateStep(m, d);
  if (d.factor.length !== m.nv * m.nv)
    throw new Error("Call mj_step1 before mj_step2");
  finish(m, d);
  advance(m, d);
}
export function mj_step(m: MjModel, d: MjData, nstep = 1) {
  validateStep(m, d);
  count(nstep);
  for (let i = 0; i < nstep; i++) {
    mj_forward(m, d);
    if (m.opt.integrator === "RK4") rk4(m, d);
    else advance(m, d);
  }
}
