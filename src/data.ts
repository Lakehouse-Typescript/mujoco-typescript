import type { MjModel, SolverParams } from "./model.js";
import {
  checkVector,
  conjugate,
  expMap,
  logMap,
  mulQuat,
  normalize,
  quat,
  scale,
  vec,
  type Numbers,
  type Vec3,
} from "./math.js";

export interface Contact extends SolverParams {
  geom1: number;
  geom2: number;
  dist: number;
  pos: Vec3;
  frame: number[];
  dim: number;
  friction: number[];
  includemargin: number;
  efc_address: number;
  force: Float64Array;
}
export interface Axis {
  rot: boolean;
  direction: Vec3;
  anchor: Vec3;
  derivative: Vec3;
  velocity: Vec3;
}
export class MjData {
  readonly model: MjModel;
  time = 0;
  readonly qpos: Float64Array;
  readonly qvel: Float64Array;
  readonly qacc: Float64Array;
  readonly qacc_warmstart: Float64Array;
  readonly act = new Float64Array(0);
  readonly ctrl: Float64Array;
  readonly userdata: Float64Array;
  readonly qfrc_applied: Float64Array;
  readonly xfrc_applied: Float64Array;
  readonly qfrc_bias: Float64Array;
  readonly qfrc_passive: Float64Array;
  readonly qfrc_actuator: Float64Array;
  readonly qfrc_constraint: Float64Array;
  readonly qfrc_smooth: Float64Array;
  readonly qfrc_inverse: Float64Array;
  readonly actuator_force: Float64Array;
  readonly actuator_length: Float64Array;
  readonly actuator_velocity: Float64Array;
  readonly ten_length: Float64Array;
  readonly ten_velocity: Float64Array;
  readonly eq_active: Uint8Array;
  readonly sensordata: Float64Array;
  readonly energy = new Float64Array(2);
  readonly xpos: Float64Array;
  readonly xquat: Float64Array;
  readonly xmat: Float64Array;
  readonly xipos: Float64Array;
  readonly ximat: Float64Array;
  readonly xiquat: Float64Array;
  readonly xanchor: Float64Array;
  readonly xaxis: Float64Array;
  readonly geom_xpos: Float64Array;
  readonly geom_xmat: Float64Array;
  readonly geom_xquat: Float64Array;
  readonly site_xpos: Float64Array;
  readonly site_xmat: Float64Array;
  readonly site_xquat: Float64Array;
  readonly subtree_com: Float64Array;
  readonly contact: Contact[] = [];
  get ncon() {
    return this.contact.length;
  }
  efc_force: Float64Array = new Float64Array();
  get nefc() {
    return this.efc_force.length;
  }
  readonly massMatrix: Float64Array;
  /** @internal */ factor: Float64Array = new Float64Array();
  /** @internal */ readonly axes: Axis[] = [];
  constructor(m: MjModel) {
    this.model = m;
    const v = () => new Float64Array(m.nv),
      u = () => new Float64Array(m.nu);
    this.qpos = m.qpos0.slice();
    this.qvel = v();
    this.qacc = v();
    this.qacc_warmstart = v();
    this.ctrl = u();
    this.userdata = new Float64Array(m.nuserdata);
    this.qfrc_applied = v();
    this.xfrc_applied = new Float64Array(6 * m.nbody);
    this.qfrc_bias = v();
    this.qfrc_passive = v();
    this.qfrc_actuator = v();
    this.qfrc_constraint = v();
    this.qfrc_smooth = v();
    this.qfrc_inverse = v();
    this.actuator_force = u();
    this.actuator_length = u();
    this.actuator_velocity = u();
    this.ten_length = new Float64Array(m.ntendon);
    this.ten_velocity = new Float64Array(m.ntendon);
    this.eq_active = Uint8Array.from(m.equalities, (e) => Number(e.active));
    this.sensordata = new Float64Array(m.nsensordata);
    const xyz = (n = m.nbody) => new Float64Array(3 * n),
      q = (n = m.nbody) => new Float64Array(4 * n),
      mat = (n = m.nbody) => new Float64Array(9 * n);
    this.xpos = xyz();
    this.xquat = q();
    this.xmat = mat();
    this.xipos = xyz();
    this.ximat = mat();
    this.xiquat = q();
    this.subtree_com = xyz();
    this.xanchor = xyz(m.njnt);
    this.xaxis = xyz(m.njnt);
    this.geom_xpos = xyz(m.ngeom);
    this.geom_xmat = mat(m.ngeom);
    this.geom_xquat = q(m.ngeom);
    this.site_xpos = xyz(m.nsite);
    this.site_xmat = mat(m.nsite);
    this.site_xquat = q(m.nsite);
    this.massMatrix = new Float64Array(m.nv * m.nv);
  }
  joint(key: string | number) {
    const j = this.model.joint(key),
      i = j.qposadr,
      k = j.dofadr;
    return {
      id: j.id,
      name: j.name,
      qpos: this.qpos.subarray(i, i + j.nq),
      qvel: this.qvel.subarray(k, k + j.nv),
      qacc: this.qacc.subarray(k, k + j.nv),
    };
  }
  jnt(key: string | number) {
    return this.joint(key);
  }
  body(key: string | number) {
    const { id, name } = this.model.body(key);
    return {
      id,
      name,
      xpos: this.xpos.subarray(3 * id, 3 * id + 3),
      xquat: this.xquat.subarray(4 * id, 4 * id + 4),
      xmat: this.xmat.subarray(9 * id, 9 * id + 9),
      xfrc_applied: this.xfrc_applied.subarray(6 * id, 6 * id + 6),
    };
  }
  geom(key: string | number) {
    const { id, name } = this.model.geom(key);
    return {
      id,
      name,
      xpos: this.geom_xpos.subarray(3 * id, 3 * id + 3),
      xmat: this.geom_xmat.subarray(9 * id, 9 * id + 9),
    };
  }
  site(key: string | number) {
    const { id, name } = this.model.site(key);
    return {
      id,
      name,
      xpos: this.site_xpos.subarray(3 * id, 3 * id + 3),
      xmat: this.site_xmat.subarray(9 * id, 9 * id + 9),
    };
  }
  actuator(key: string | number) {
    const { id, name } = this.model.actuator(key);
    return {
      id,
      name,
      ctrl: this.ctrl.subarray(id, id + 1),
      force: this.actuator_force.subarray(id, id + 1),
      length: this.actuator_length.subarray(id, id + 1),
      velocity: this.actuator_velocity.subarray(id, id + 1),
    };
  }
  sensor(key: string | number) {
    const { id, name, adr, dim } = this.model.sensor(key);
    return { id, name, data: this.sensordata.subarray(adr, adr + dim) };
  }
}
export function checkData(m: MjModel, d: MjData) {
  if (d.model !== m) throw new TypeError("MjData belongs to a different model");
}
export function mj_resetData(m: MjModel, d: MjData) {
  checkData(m, d);
  d.time = 0;
  for (const v of Object.values(d)) if (v instanceof Float64Array) v.fill(0);
  d.qpos.set(m.qpos0);
  d.eq_active.set(m.equalities.map((e) => +e.active));
  d.contact.length = 0;
  d.axes.length = 0;
  d.efc_force = new Float64Array();
  d.factor = new Float64Array();
}
export function mj_resetDataKeyframe(
  m: MjModel,
  d: MjData,
  key: string | number,
) {
  const k = m.key(key);
  mj_resetData(m, d);
  d.time = k.time;
  d.qpos.set(k.qpos);
  d.qvel.set(k.qvel);
  d.ctrl.set(k.ctrl);
  mj_normalizeQuat(m, d.qpos);
}
export function mj_normalizeQuat(m: MjModel, qpos: Float64Array) {
  checkVector(qpos, m.nq, "qpos");
  for (const j of m.joints)
    if (j.nq > 1) {
      const i = j.qposadr + j.nq - 4;
      qpos.set(normalize(quat(qpos, i)), i);
    }
}
export function mj_integratePos(
  m: MjModel,
  qpos: Float64Array,
  qvel: Numbers,
  dt: number,
) {
  checkVector(qpos, m.nq, "qpos");
  checkVector(qvel, m.nv, "qvel");
  if (!Number.isFinite(dt)) throw new RangeError("dt must be finite");
  for (const j of m.joints) {
    let p = j.qposadr,
      v = j.dofadr;
    if (j.type === "free")
      for (let k = 0; k < 3; k++) qpos[p++] += dt * qvel[v++];
    if (j.nq === 1) qpos[p] += dt * qvel[v];
    else
      qpos.set(normalize(mulQuat(quat(qpos, p), expMap(vec(qvel, v), dt))), p);
  }
}
export function mj_differentiatePos(
  m: MjModel,
  out: Float64Array,
  dt: number,
  q1: Numbers,
  q2: Numbers,
) {
  if (!dt || !Number.isFinite(dt) || out.length !== m.nv)
    throw new RangeError("Expected a finite nonzero dt and nv output entries");
  checkVector(q1, m.nq, "qpos1");
  checkVector(q2, m.nq, "qpos2");
  for (const j of m.joints) {
    let p = j.qposadr,
      v = j.dofadr;
    if (j.type === "free")
      for (let k = 0; k < 3; k++, p++) out[v++] = (q2[p] - q1[p]) / dt;
    if (j.nq === 1) out[v] = (q2[p] - q1[p]) / dt;
    else
      out.set(
        scale(logMap(mulQuat(conjugate(quat(q1, p)), quat(q2, p))), 1 / dt),
        v,
      );
  }
}

export const mjtState = {
  mjSTATE_TIME: 1,
  mjSTATE_QPOS: 2,
  mjSTATE_QVEL: 4,
  mjSTATE_ACT: 8,
  mjSTATE_HISTORY: 16,
  mjSTATE_WARMSTART: 32,
  mjSTATE_CTRL: 64,
  mjSTATE_QFRC_APPLIED: 128,
  mjSTATE_XFRC_APPLIED: 256,
  mjSTATE_EQ_ACTIVE: 512,
  mjSTATE_MOCAP_POS: 1024,
  mjSTATE_MOCAP_QUAT: 2048,
  mjSTATE_USERDATA: 4096,
  mjSTATE_PLUGIN: 8192,
  mjSTATE_PLASTIC: 16384,
  mjSTATE_PHYSICS: 16414,
  mjSTATE_FULLPHYSICS: 24607,
  mjSTATE_USER: 8128,
  mjSTATE_INTEGRATION: 32767,
} as const;
const all: number = mjtState.mjSTATE_INTEGRATION;
const fields = [
  "qpos",
  "qvel",
  "act",
  null,
  "qacc_warmstart",
  "ctrl",
  "qfrc_applied",
  "xfrc_applied",
  "eq_active",
  null,
  null,
  "userdata",
] as const;
export function mj_stateSize(m: MjModel, spec = all) {
  if (!Number.isInteger(spec) || spec < 0 || spec > all)
    throw new RangeError("Invalid state mask");
  return [
    1,
    m.nq,
    m.nv,
    m.na,
    0,
    m.nv,
    m.nu,
    m.nv,
    6 * m.nbody,
    m.neq,
    0,
    0,
    m.nuserdata,
  ].reduce((n, len, i) => n + ((spec >> i) & 1) * len, 0);
}
export function mj_getState(
  m: MjModel,
  d: MjData,
  out: Float64Array | undefined = undefined,
  spec = all,
): Float64Array {
  checkData(m, d);
  out ??= new Float64Array(mj_stateSize(m, spec));
  if (out.length !== mj_stateSize(m, spec))
    throw new RangeError("State length mismatch");
  let i = 0;
  if (spec & 1) out[i++] = d.time;
  fields.forEach((k, j) => {
    if (k && spec & (2 << j)) {
      out.set(d[k], i);
      i += d[k].length;
    }
  });
  return out;
}
export function mj_setState(m: MjModel, d: MjData, state: Numbers, spec = all) {
  checkData(m, d);
  checkVector(state, mj_stateSize(m, spec), "state");
  const s = Float64Array.from(state);
  let i = 0;
  if (spec & 1) d.time = s[i++];
  fields.forEach((k, j) => {
    if (k && spec & (2 << j)) {
      d[k].set(s.subarray(i, i + d[k].length));
      i += d[k].length;
    }
  });
}
