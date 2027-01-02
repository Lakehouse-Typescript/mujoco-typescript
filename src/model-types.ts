import type { Quat, Vec3 } from "./math.js";

export interface Named {
  id: number;
  name: string;
}

export interface Pose {
  pos: Vec3;
  quat: Quat;
}

export interface Body extends Named, Pose {
  parent: number;
  joints: number[];
  dofs: number[];
  weld: number;
  mass: number;
  ipos: Vec3;
  iquat: Quat;
  inertia: Vec3;
  gravcomp: number;
}

export interface SolverParams {
  solref: number[];
  solimp: number[];
}

export interface Limited extends SolverParams {
  range: number[] | null;
  margin: number;
}

export interface Joint extends Named, Limited {
  type: "free" | "ball" | "hinge" | "slide";
  body: number;
  pos: Vec3;
  axis: Vec3;
  qposadr: number;
  dofadr: number;
  nq: number;
  nv: number;
  ref: number;
  springref: number;
  damping: number;
  stiffness: number;
  armature: number;
  frictionloss: number;
  frictionParams: SolverParams;
}

export interface Geometry extends Named, Pose, SolverParams {
  body: number;
  type: "plane" | "sphere" | "capsule" | "box" | "cylinder" | "ellipsoid";
  size: Vec3;
  mass: number;
  inertia: Vec3;
  contype: number;
  conaffinity: number;
  condim: number;
  priority: number;
  friction: number[];
  margin: number;
  gap: number;
  rgba: number[];
}

export interface Tendon extends Named, Limited {
  row: Float64Array;
  stiffness: number;
  damping: number;
  springlength: number[];
}

export interface Actuator extends Named {
  type: "motor" | "position" | "velocity";
  joint: number;
  tendon: number;
  gear: number;
  ctrlrange: number[] | null;
  forcerange: number[] | null;
  gain: number;
  kp: number;
  kv: number;
}

export type FrameType = "body" | "xbody" | "site" | "geom";

export interface Sensor extends Named {
  reference?: { type: FrameType; id: number };
  stage: "position" | "velocity" | "acceleration";
  type: string;
  objtype:
    | "joint"
    | "body"
    | "xbody"
    | "geom"
    | "site"
    | "actuator"
    | "tendon"
    | "clock"
    | "energy";
  objid: number;
  adr: number;
  dim: number;
  cutoff: number;
}

export interface Options {
  timestep: number;
  gravity: Vec3;
  integrator: "Euler" | "RK4" | "implicit" | "implicitfast";
  iterations: number;
  tolerance: number;
  impratio: number;
  fricmix: "max" | "min" | "geometric";
  solmix: "average" | "series";
  contact: boolean;
  constraint: boolean;
  limit: boolean;
  gravityEnabled: boolean;
  spring: boolean;
  damper: boolean;
  frictionloss: boolean;
  equality: boolean;
  eulerdamp: boolean;
  actuation: boolean;
  clampctrl: boolean;
  energy: boolean;
  filterparent: boolean;
  refsafe: boolean;
}
