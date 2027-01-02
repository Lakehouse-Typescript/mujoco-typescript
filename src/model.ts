import { compile } from "./compiler.js";
import { ModelError, type ModelOptions } from "./xml.js";
import type {
  Named,
  Pose,
  Body,
  SolverParams,
  Joint,
  Geometry,
  Tendon,
  Actuator,
  Sensor,
  Options,
} from "./model-types.js";
export type {
  Named,
  Pose,
  Body,
  SolverParams,
  Limited,
  Joint,
  Geometry,
  Tendon,
  Actuator,
  FrameType,
  Sensor,
  Options,
} from "./model-types.js";

export interface Site extends Named, Pose {
  body: number;
}
export interface Keyframe extends Named {
  time: number;
  qpos: number[];
  qvel: number[];
  ctrl: number[];
}
export interface Equality extends Named, SolverParams {
  joint1: number;
  joint2: number;
  polycoef: number[];
  active: boolean;
}
export const mjtObj = {
  mjOBJ_BODY: 1,
  mjOBJ_XBODY: 2,
  mjOBJ_JOINT: 3,
  mjOBJ_GEOM: 5,
  mjOBJ_SITE: 6,
  mjOBJ_EQUALITY: 17,
  mjOBJ_TENDON: 18,
  mjOBJ_ACTUATOR: 19,
  mjOBJ_SENSOR: 20,
  mjOBJ_KEY: 24,
} as const;
export type ObjectType =
  | "body"
  | "joint"
  | "geom"
  | "site"
  | "equality"
  | "tendon"
  | "actuator"
  | "sensor"
  | "key";
const types: Record<number, ObjectType> = {
  1: "body",
  2: "body",
  3: "joint",
  5: "geom",
  6: "site",
  17: "equality",
  18: "tendon",
  19: "actuator",
  20: "sensor",
  24: "key",
};

export class MjModel {
  static fromXML(xml: string, options?: ModelOptions) {
    return compile(new MjModel(), xml, options);
  }
  static from_xml_string(xml: string, options?: ModelOptions) {
    return compile(new MjModel(), xml, options);
  }
  name = "MuJoCo Model";
  readonly opt: Options = {
    timestep: 0.002,
    gravity: [0, 0, -9.81],
    integrator: "Euler",
    iterations: 100,
    tolerance: 1e-8,
    impratio: 1,
    fricmix: "max",
    solmix: "average",
    contact: true,
    constraint: true,
    limit: true,
    gravityEnabled: true,
    spring: true,
    damper: true,
    frictionloss: true,
    equality: true,
    eulerdamp: true,
    actuation: true,
    clampctrl: true,
    energy: false,
    filterparent: true,
    refsafe: true,
  };
  readonly bodies: Body[] = [];
  readonly joints: Joint[] = [];
  readonly geoms: Geometry[] = [];
  readonly sites: Site[] = [];
  readonly actuators: Actuator[] = [];
  readonly sensors: Sensor[] = [];
  readonly tendons: Tendon[] = [];
  readonly equalities: Equality[] = [];
  readonly keys: Keyframe[] = [];
  readonly excludes = new Set<string>();
  readonly tables = {
    body: this.bodies,
    joint: this.joints,
    geom: this.geoms,
    site: this.sites,
    equality: this.equalities,
    tendon: this.tendons,
    actuator: this.actuators,
    sensor: this.sensors,
    key: this.keys,
  };
  private readonly names = new Map<string, number>();
  /** @internal */
  register(kind: ObjectType, name = ""): Named {
    const id = this.tables[kind].length;
    if (name) {
      const k = kind + ":" + name;
      if (this.names.has(k))
        throw new ModelError(`Duplicate ${kind} name '${name}'`);
      this.names.set(k, id);
    }
    return { id, name };
  }
  name2id(kind: ObjectType, name: string) {
    return this.names.get(kind + ":" + name) ?? -1;
  }
  id(kind: ObjectType, key: number | string) {
    const id = typeof key === "string" ? this.name2id(kind, key) : key;
    if (!Number.isInteger(id) || id < 0 || id >= this.tables[kind].length)
      throw new ModelError(`Unknown ${kind} '${key}'`);
    return id;
  }
  body(key: number | string) {
    return this.bodies[this.id("body", key)];
  }
  joint(key: number | string) {
    return this.joints[this.id("joint", key)];
  }
  jnt(key: number | string) {
    return this.joint(key);
  }
  geom(key: number | string) {
    return this.geoms[this.id("geom", key)];
  }
  site(key: number | string) {
    return this.sites[this.id("site", key)];
  }
  sensor(key: number | string) {
    return this.sensors[this.id("sensor", key)];
  }
  actuator(key: number | string) {
    return this.actuators[this.id("actuator", key)];
  }
  tendon(key: number | string) {
    return this.tendons[this.id("tendon", key)];
  }
  key(key: number | string) {
    return this.keys[this.id("key", key)];
  }
  get nbody() {
    return this.bodies.length;
  }
  get njnt() {
    return this.joints.length;
  }
  get ngeom() {
    return this.geoms.length;
  }
  get nsite() {
    return this.sites.length;
  }
  get nsensor() {
    return this.sensors.length;
  }
  get nu() {
    return this.actuators.length;
  }
  get ntendon() {
    return this.tendons.length;
  }
  get neq() {
    return this.equalities.length;
  }
  get nkey() {
    return this.keys.length;
  }
  get nq() {
    return this.qpos0.length;
  }
  nv = 0;
  readonly na = 0;
  nsensordata = 0;
  nuserdata = 0;
  qpos0: Float64Array = new Float64Array();
  body_invweight0: Float64Array = new Float64Array();
  dof_invweight0: Float64Array = new Float64Array();
  tendon_invweight0: Float64Array = new Float64Array();
  get jnt_qposadr() {
    return Int32Array.from(this.joints, (j) => j.qposadr);
  }
  get jnt_dofadr() {
    return Int32Array.from(this.joints, (j) => j.dofadr);
  }
  get body_mass() {
    return Float64Array.from(this.bodies, (b) => b.mass);
  }
  get body_parentid() {
    return Int32Array.from(this.bodies, (b) => b.parent);
  }
  get body_inertia() {
    return Float64Array.from(this.bodies.flatMap((b) => b.inertia));
  }
  get body_ipos() {
    return Float64Array.from(this.bodies.flatMap((b) => b.ipos));
  }
  get geom_bodyid() {
    return Int32Array.from(this.geoms, (g) => g.body);
  }
  get sensor_adr() {
    return Int32Array.from(this.sensors, (s) => s.adr);
  }
  get sensor_dim() {
    return Int32Array.from(this.sensors, (s) => s.dim);
  }
}
export function mj_name2id(
  m: MjModel,
  type: ObjectType | number,
  name: string,
) {
  return m.name2id(typeof type === "number" ? types[type] : type, name);
}
export function mj_id2name(m: MjModel, type: ObjectType | number, id: number) {
  return (
    m.tables[typeof type === "number" ? types[type] : type]?.[id]?.name || null
  );
}
export function mj_getTotalmass(m: MjModel) {
  return m.bodies.reduce((sum, b) => sum + b.mass, 0);
}
export const loadXML = MjModel.fromXML;
