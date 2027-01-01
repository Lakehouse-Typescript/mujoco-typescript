import type { ModelOptions } from "./xml.js";
import { linearize, type Transition } from "./derivative.js";
import { MjModel, type ObjectType } from "./model.js";
import {
  MjData,
  mj_getState,
  mj_setState,
  mj_resetData,
  mj_resetDataKeyframe,
  mj_stateSize,
  mjtState,
  type Contact,
} from "./data.js";
import { mj_forward, mj_inverse, mj_step } from "./dynamics.js";
import {
  mj_jacBody,
  mj_jacBodyCom,
  mj_jacGeom,
  mj_jacSite,
} from "./kinematics.js";
import { checkVector, count, type Numbers } from "./math.js";

export type Target = "body" | "com" | "site" | "geom";
export interface Jacobian {
  position: Float64Array;
  rotation: Float64Array;
}
export interface Dimensions {
  readonly nq: number;
  readonly nv: number;
  readonly nu: number;
  readonly nsensordata: number;
}
export interface SimulationState {
  readonly time: number;
  readonly qpos: Float64Array;
  readonly qvel: Float64Array;
  readonly ctrl: Float64Array;
  readonly sensordata: Float64Array;
}
export interface Simulator {
  readonly model: Dimensions;
  readonly data: SimulationState;
  forward(): this;
  inverse(): this;
  fork(): Simulator;
  dispose?(): void;
  step(steps?: number): this;
  reset(key?: string | number): this;
  state(spec?: number): Float64Array;
  restore(state: Numbers, spec?: number): this;
  control(values: Numbers): this;
  contacts(): Contact[];
  jacobian(kind: Target, key: string | number): Jacobian;
  id(kind: ObjectType, key: string | number): number;
  sensor(key: string | number): Float64Array;
  linearize(eps?: number, centered?: boolean): Transition;
  massMatrix(): Float64Array;
}
export class Simulation implements Simulator {
  readonly model: MjModel;
  readonly data: MjData;
  constructor(source: string | MjModel, options?: ModelOptions) {
    this.model =
      typeof source === "string" ? MjModel.fromXML(source, options) : source;
    this.data = new MjData(this.model);
    this.forward();
  }
  forward() {
    mj_forward(this.model, this.data);
    return this;
  }
  inverse() {
    mj_inverse(this.model, this.data);
    return this;
  }
  step(steps = 1) {
    mj_step(this.model, this.data, steps);
    return this;
  }
  reset(key?: string | number) {
    if (key === undefined) mj_resetData(this.model, this.data);
    else mj_resetDataKeyframe(this.model, this.data, key);
    return this.forward();
  }
  id(kind: ObjectType, key: string | number) {
    return this.model.id(kind, key);
  }
  control(values: Numbers) {
    checkVector(values, this.model.nu, "ctrl");
    this.data.ctrl.set(values);
    return this;
  }
  sensor(key: string | number) {
    return this.data.sensor(key).data.slice();
  }
  state(spec: number = mjtState.mjSTATE_INTEGRATION) {
    return mj_getState(
      this.model,
      this.data,
      new Float64Array(mj_stateSize(this.model, spec)),
      spec,
    );
  }
  restore(state: Numbers, spec: number = mjtState.mjSTATE_INTEGRATION) {
    mj_setState(this.model, this.data, state, spec);
    return this.forward();
  }
  fork() {
    return new Simulation(this.model).restore(this.state());
  }
  contacts() {
    return this.data.contact.map((c) => ({
      ...c,
      pos: [...c.pos] as typeof c.pos,
      frame: [...c.frame],
      force: c.force.slice(),
      friction: [...c.friction],
      solref: [...c.solref],
      solimp: [...c.solimp],
    }));
  }
  linearize(eps = 1e-6, centered = true) {
    return linearize(this.model, this.data, eps, centered);
  }
  massMatrix() {
    return this.data.massMatrix.slice();
  }
  jacobian(kind: Target, key: string | number) {
    const position = new Float64Array(3 * this.model.nv),
      rotation = position.slice();
    const fn = {
      body: mj_jacBody,
      com: mj_jacBodyCom,
      geom: mj_jacGeom,
      site: mj_jacSite,
    }[kind];
    fn(
      this.model,
      this.data,
      position,
      rotation,
      this.model.id(kind === "com" ? "body" : kind, key),
    );
    return { position, rotation };
  }
}

export interface RolloutOptions<S extends Simulator> {
  steps: number;
  frameSkip?: number;
  /** One row per control interval. A callback can use feedback from the preceding sample. */
  controls?: Numbers | ((sim: S, index: number) => Numbers);
  /** Restore the starting integration state on return or failure. Defaults to true. */
  preserve?: boolean;
}
export interface Trajectory {
  time: Float64Array;
  qpos: Float64Array;
  qvel: Float64Array;
  ctrl: Float64Array;
  sensordata: Float64Array;
}

/** Copy a rollout into equal-length fields for data frames and numerical analysis.
 * With controls, each row describes the state at the start of its control interval.
 */
export function trajectoryColumns(
  trace: Trajectory,
  { includeControls = false }: { includeControls?: boolean } = {},
): Record<string, Float64Array> {
  const samples = trace.time.length;
  if (!samples) throw new RangeError("Expected an initial observation");
  const rows = includeControls ? samples - 1 : samples;
  const columns: Record<string, Float64Array> = {
    time: trace.time.slice(0, rows),
  };
  function extract(name: string, data: Float64Array, count: number) {
    if (data.length === 0) return;
    const width = data.length / count;
    if (!Number.isSafeInteger(width))
      throw new RangeError("Incomplete trajectory field: " + name);
    for (let i = 0; i < width; i++) {
      const values = new Float64Array(rows);
      for (let j = 0; j < rows; j++) values[j] = data[j * width + i];
      columns[name + i] = values;
    }
  }
  extract("qpos", trace.qpos, samples);
  extract("qvel", trace.qvel, samples);
  extract("sensordata", trace.sensordata, samples);
  if (includeControls) extract("ctrl", trace.ctrl, samples - 1);
  return columns;
}

interface Recorder<T> {
  result: T;
  sample(data: SimulationState, index: number): void;
  control?(values: Float64Array, index: number): void;
  sensors: boolean;
}

function record<S extends Simulator, T>(
  sim: S,
  options: RolloutOptions<S>,
  prepare: (steps: number, nu: number, inputs?: Float64Array) => Recorder<T>,
): T {
  const n = count(options.steps),
    skip = count(options.frameSkip ?? 1, "frameSkip"),
    controls = options.controls;
  if (!skip) throw new RangeError("frameSkip must be positive");
  const { nu } = sim.model;
  let inputs: Float64Array | undefined;
  if (controls !== undefined && typeof controls !== "function") {
    checkVector(controls, n * nu, "controls");
    inputs = Float64Array.from(controls);
  }
  const output = prepare(n, nu, inputs);
  const saved = options.preserve === false ? undefined : sim.state();
  // Integration already updates time, qpos and qvel. Sensors and feedback
  // need derived values at the new pose, as does a caller keeping the last state.
  const forward = output.sensors || typeof controls === "function";
  try {
    for (let i = 0; i <= n; i++) {
      if (forward || (!saved && i === n)) sim.forward();
      output.sample(sim.data, i);
      if (i === n) break;
      if (inputs) sim.control(inputs.subarray(i * nu, (i + 1) * nu));
      else if (typeof controls === "function") sim.control(controls(sim, i));
      output.control?.(sim.data.ctrl, i);
      sim.step(skip);
    }
    return output.result;
  } finally {
    if (saved) sim.restore(saved);
  }
}

export function rollout<S extends Simulator>(
  sim: S,
  options: RolloutOptions<S>,
): Trajectory {
  return record(sim, options, (n, nu, inputs) => {
    const { nq, nv, nsensordata } = sim.model;
    const time = new Float64Array(n + 1),
      qpos = new Float64Array((n + 1) * nq),
      qvel = new Float64Array((n + 1) * nv),
      ctrl = inputs ?? new Float64Array(n * nu),
      sensordata = new Float64Array((n + 1) * nsensordata);
    return {
      result: { time, qpos, qvel, ctrl, sensordata },
      sensors: true,
      sample(d, i) {
        time[i] = d.time;
        qpos.set(d.qpos, i * nq);
        qvel.set(d.qvel, i * nv);
        sensordata.set(d.sensordata, i * nsensordata);
      },
      control(values, i) {
        ctrl.set(values, i * nu);
      },
    };
  });
}

type Field = Exclude<keyof SimulationState, "time">;
export type RolloutColumns = Partial<
  Record<"time" | `${Field}${number}`, Float64Array>
>;

interface Channel {
  column: Float64Array;
  component: number;
}

/** Record selected components in caller-owned columns. State columns have
 * steps + 1 entries, and each control column has steps entries. */
export function rolloutInto<S extends Simulator, C extends RolloutColumns>(
  sim: S,
  columns: C,
  options: RolloutOptions<S>,
): C {
  return record(sim, options, (n, nu) => {
    const { nq, nv, nsensordata } = sim.model;
    const width = { qpos: nq, qvel: nv, ctrl: nu, sensordata: nsensordata };
    const fields: Record<Field, Channel[]> = {
      qpos: [],
      qvel: [],
      ctrl: [],
      sensordata: [],
    };
    const buffers = new Map<ArrayBufferLike, Float64Array[]>();
    let time: Float64Array | undefined;
    for (const [name, column] of Object.entries(columns)) {
      if (!(column instanceof Float64Array))
        throw new TypeError(name + " requires a Float64Array");
      let rows = n + 1;
      if (name === "time") time = column;
      else {
        const match = /^(qpos|qvel|ctrl|sensordata)(0|[1-9][0-9]*)$/.exec(name);
        if (!match) throw new RangeError("Unknown trajectory column: " + name);
        const field = match[1] as Field,
          component = Number(match[2]);
        if (component >= width[field])
          throw new RangeError("Invalid component: " + name);
        if (field === "ctrl") rows = n;
        fields[field].push({ column, component });
      }
      if (column.length !== rows)
        throw new RangeError(name + " requires " + rows + " entries");
      const group = buffers.get(column.buffer);
      if (group) group.push(column);
      else buffers.set(column.buffer, [column]);
    }
    if (!buffers.size)
      throw new RangeError("Select at least one trajectory column");
    const data = sim.data;
    // Native data has separate backing stores for forces and derived values.
    // The WASM fields are views into the same linear memory.
    const live =
      data instanceof MjData
        ? Object.values(data)
        : [data.qpos, data.qvel, data.ctrl, data.sensordata];
    for (const value of live)
      if (ArrayBuffer.isView(value) && buffers.has(value.buffer))
        throw new RangeError(
          "Use output storage separate from simulation data",
        );
    for (const group of buffers.values()) {
      if (group.length < 2) continue;
      group.sort((a, b) => a.byteOffset - b.byteOffset);
      let end = 0;
      for (const view of group) {
        if (!view.byteLength) continue;
        if (view.byteOffset < end)
          throw new RangeError("Trajectory columns overlap");
        end = view.byteOffset + view.byteLength;
      }
    }
    const { qpos, qvel, sensordata, ctrl } = fields;
    function write(channels: Channel[], values: Float64Array, i: number) {
      for (const { column, component } of channels)
        column[i] = values[component];
    }
    const recorder: Recorder<C> = {
      result: columns,
      sensors: sensordata.length > 0,
      sample(d, i) {
        if (time) time[i] = d.time;
        if (qpos.length) write(qpos, d.qpos, i);
        if (qvel.length) write(qvel, d.qvel, i);
        if (sensordata.length) write(sensordata, d.sensordata, i);
      },
    };
    if (ctrl.length) recorder.control = (values, i) => write(ctrl, values, i);
    return recorder;
  });
}

export type { Field as RolloutField };
