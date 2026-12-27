/// <reference lib="esnext.disposable" preserve="true" />
import type { MainModule, MjModel, MjData, DoubleBuffer } from "@mujoco/mujoco";
import type { Assets } from "./xml.js";
import { mjtState, type Contact } from "./data.js";
import { checkVector, count, vec, type Numbers } from "./math.js";
import { mjtObj, type ObjectType } from "./model.js";
import type { SimulationState, Simulator, Target } from "./simulation.js";
export type { MainModule, Assets };

/** Load the optional upstream peer on demand. Custom factories can supply their own module. */
export const loadMuJoCo: typeof import("@mujoco/mujoco").default = async (
  options,
) => {
  const { default: factory } = await import("@mujoco/mujoco");
  return factory(options);
};
export interface WasmOptions {
  /** A pre-loaded single or multi-threaded module. */
  module?: MainModule;
  /** File names are relative to the XML document. */
  assets?: Assets;
}
type LiveData = Omit<MjData, keyof SimulationState> & SimulationState;
const objects: Record<ObjectType, [number, keyof MjModel]> = {
  body: [mjtObj.mjOBJ_BODY, "nbody"],
  joint: [mjtObj.mjOBJ_JOINT, "njnt"],
  geom: [mjtObj.mjOBJ_GEOM, "ngeom"],
  site: [mjtObj.mjOBJ_SITE, "nsite"],
  sensor: [mjtObj.mjOBJ_SENSOR, "nsensor"],
  key: [mjtObj.mjOBJ_KEY, "nkey"],
  actuator: [mjtObj.mjOBJ_ACTUATOR, "nactuator"],
  tendon: [mjtObj.mjOBJ_TENDON, "ntendon"],
  equality: [mjtObj.mjOBJ_EQUALITY, "neq"],
};
let shared: Promise<MainModule> | undefined;
let nextBinaryId = 0;
function runtime() {
  return (shared ??= loadMuJoCo().catch((error) => {
    shared = undefined;
    throw error;
  }));
}
function doubles(
  mj: MainModule,
  length: number,
  fn: (buffer: DoubleBuffer) => void,
) {
  const b = new mj.DoubleBuffer(length);
  try {
    fn(b);
    return Float64Array.from(b.GetView() as Float64Array);
  } finally {
    b.delete();
  }
}

/** Owns the model and data handles. Use dispose() once the simulation is finished. */
export class WasmSimulation implements Simulator {
  private closed = false;
  private constructor(
    readonly module: MainModule,
    private readonly m: MjModel,
    private readonly d: MjData,
  ) {}
  private static adopt(mj: MainModule, m: MjModel) {
    let d: MjData | undefined;
    try {
      d = new mj.MjData(m);
      return new WasmSimulation(mj, m, d).forward();
    } catch (error) {
      d?.delete();
      m.delete();
      throw error;
    }
  }
  static async create(source: string | Uint8Array, options: WasmOptions = {}) {
    const mj = options.module ?? (await runtime());
    const vfs = new mj.MjVFS();
    try {
      const encoder = new TextEncoder();
      for (const [file, data] of Object.entries(options.assets ?? {})) {
        if (!file || file.includes("\0")) throw new Error("Invalid asset name");
        vfs.addBuffer(
          file,
          typeof data === "string" ? encoder.encode(data) : data,
        );
      }
      if (typeof source === "string")
        return this.adopt(mj, mj.MjModel.from_xml_string(source, vfs));
      if (!source.length) throw new RangeError("Expected binary MJB data");
      // MjVFS.addBuffer converts individual bytes through Embind. MEMFS copies
      // the entire typed array and lets mj_loadModel read it synchronously.
      const fs = mj.FS;
      let path: string;
      do {
        path = `/tmp/mujoco-typescript-${nextBinaryId++}.mjb`;
      } while (fs.analyzePath(path, true).exists);
      const exclusiveWrite = 1 | 64 | 128; // O_WRONLY | O_CREAT | O_EXCL
      fs.writeFile(path, source, { flags: exclusiveWrite });
      try {
        return this.adopt(mj, mj.MjModel.from_binary_path(path, vfs));
      } finally {
        fs.unlink(path);
      }
    } finally {
      vfs.delete();
    }
  }
  get model() {
    this.assertOpen();
    return this.m;
  }
  get data(): LiveData {
    this.assertOpen();
    return this.d;
  }
  get disposed() {
    return this.closed;
  }
  private assertOpen() {
    if (this.closed) throw new Error("This simulation has been disposed");
  }
  dispose() {
    if (this.closed) return;
    this.closed = true;
    try {
      this.d.delete();
    } finally {
      this.m.delete();
    }
  }
  [Symbol.dispose]() {
    this.dispose();
  }
  id(kind: ObjectType, key: number | string) {
    const [type, size] = objects[kind];
    const id =
      typeof key === "string"
        ? this.module.mj_name2id(this.model, type, key)
        : key;
    if (!Number.isInteger(id) || id < 0 || id >= Number(this.model[size]))
      throw new RangeError(`Unknown ${kind} '${key}'`);
    return id;
  }
  forward() {
    this.module.mj_forward(this.model, this.d);
    return this;
  }
  inverse() {
    this.module.mj_inverse(this.model, this.d);
    return this;
  }
  step(steps = 1) {
    this.assertOpen();
    count(steps);
    for (let i = 0; i < steps; i++) this.module.mj_step(this.m, this.d);
    return this;
  }
  control(values: Numbers) {
    checkVector(values, this.model.nu, "ctrl");
    this.data.ctrl.set(values);
    return this;
  }
  reset(key?: string | number) {
    if (key === undefined) this.module.mj_resetData(this.model, this.d);
    else
      this.module.mj_resetDataKeyframe(this.model, this.d, this.id("key", key));
    return this.forward();
  }
  sensor(key: string | number) {
    const i = this.id("sensor", key),
      start = this.m.sensor_adr[i];
    return this.data.sensordata.slice(start, start + this.m.sensor_dim[i]);
  }
  private stateSize(spec: number) {
    if (
      !Number.isInteger(spec) ||
      spec < 0 ||
      spec > mjtState.mjSTATE_INTEGRATION
    )
      throw new RangeError("Invalid state mask");
    return this.module.mj_stateSize(this.model, spec);
  }
  state(spec: number = mjtState.mjSTATE_INTEGRATION) {
    return doubles(this.module, this.stateSize(spec), (b) =>
      this.module.mj_getState(this.m, this.d, b, spec),
    );
  }
  restore(state: Numbers, spec: number = mjtState.mjSTATE_INTEGRATION) {
    checkVector(state, this.stateSize(spec), "state");
    this.module.mj_setState(this.m, this.d, Array.from(state), spec);
    return this.forward();
  }
  fork() {
    const copy = WasmSimulation.adopt(
      this.module,
      new this.module.MjModel(this.model),
    );
    try {
      return copy.restore(this.state());
    } catch (error) {
      copy.dispose();
      throw error;
    }
  }
  binary(): Uint8Array {
    const size = Number(this.module.mj_sizeModel(this.model));
    const out = new this.module.Uint8Buffer(size);
    try {
      this.module.mj_saveModel(this.m, null, out);
      return Uint8Array.from(out.GetView() as Uint8Array);
    } finally {
      out.delete();
    }
  }
  linearize(eps = 1e-6, centered = true) {
    if (!(eps > 0 && Number.isFinite(eps)))
      throw new RangeError("Expected a positive finite difference step");
    const mj = this.module,
      m = this.model,
      n = 2 * m.nv + m.na,
      nu = m.nu,
      ns = m.nsensordata;
    const buffers: DoubleBuffer[] = [];
    const copy = new mj.MjData(m, this.d);
    try {
      for (const size of [n * n, n * nu, ns * n, ns * nu])
        buffers.push(new mj.DoubleBuffer(size));
      const [a, b, c, d] = buffers;
      mj.mjd_transitionFD(m, copy, eps, centered, a, b, c, d);
      const [A, B, C, D] = buffers.map((buffer) =>
        Float64Array.from(buffer.GetView() as Float64Array),
      );
      return { A, B, C, D };
    } finally {
      for (const b of buffers) b.delete();
      copy.delete();
    }
  }
  massMatrix() {
    return doubles(this.module, this.model.nv ** 2, (b) =>
      this.module.mj_fullM(this.m, this.d, b),
    );
  }
  jacobian(kind: Target, key: string | number) {
    const id = this.id(kind === "com" ? "body" : kind, key),
      mj = this.module,
      n = 3 * this.m.nv;
    const fn = {
      body: mj.mj_jacBody,
      com: mj.mj_jacBodyCom,
      site: mj.mj_jacSite,
      geom: mj.mj_jacGeom,
    }[kind];
    const p = new mj.DoubleBuffer(n);
    try {
      const rotation = doubles(mj, n, (r) => fn(this.m, this.d, p, r, id));
      return {
        position: Float64Array.from(p.GetView() as Float64Array),
        rotation,
      };
    } finally {
      p.delete();
    }
  }
  contacts(): Contact[] {
    if (!this.data.ncon) return [];
    const list = this.data.contact,
      result: Contact[] = [];
    let buffer: DoubleBuffer | undefined;
    try {
      buffer = new this.module.DoubleBuffer(6);
      for (let i = 0, n = list.size(); i < n; i++) {
        const c = list.get(i)!;
        try {
          this.module.mj_contactForce(this.m, this.d, i, buffer);
          const force = Float64Array.from(buffer.GetView() as Float64Array);
          result.push({
            geom1: c.geom1,
            geom2: c.geom2,
            dim: c.dim,
            dist: c.dist,
            pos: vec(c.pos),
            frame: [...c.frame],
            friction: [...c.friction],
            solref: [...c.solref],
            solimp: [...c.solimp],
            includemargin: c.includemargin,
            efc_address: c.efc_address,
            force,
          });
        } finally {
          c.delete();
        }
      }
      return result;
    } finally {
      buffer?.delete();
      list.delete();
    }
  }
}
export const createWasmSimulation = (
  source: string | Uint8Array,
  options?: WasmOptions,
) => WasmSimulation.create(source, options);

// The 4.2 Emscripten ccall declaration refers to the JS arguments object by this name.
declare global {
  interface Arguments extends IArguments {}
}
