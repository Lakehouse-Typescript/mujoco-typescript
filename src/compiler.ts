import {
  add,
  alignZ,
  axisAngle,
  basis,
  cross,
  identity,
  inner,
  matToQuat,
  mulQuat,
  norm,
  normalize,
  rotate,
  scale,
  sub,
  unit,
  vec,
  zero,
} from "./math.js";
import { inferMass, principal, primitive } from "./inertia.js";
import {
  MjModel,
  type Body,
  type Geometry,
  type Sensor,
  type Pose,
} from "./model.js";
import {
  attributes,
  bool,
  children,
  choice,
  integer,
  ModelError,
  num,
  parseXML,
  positive,
  values,
  type Attrs,
  type ModelOptions,
  type Element,
} from "./xml.js";
import { setConstants } from "./kinematics.js";

const orient = "quat axisangle euler xyaxes zaxis";
const common = "name class group user";
const poseKeys = "pos " + orient;
const solver = (a: Attrs, suffix = "") => ({
  solref: values(a["solref" + suffix], [0.02, 1]),
  solimp: values(a["solimp" + suffix], [0.9, 0.95, 0.001, 0.5, 2], true),
});
function range(a: Attrs, prefix: string, auto: boolean, factor = 1) {
  const r = a[prefix + "range"],
    limited = a[prefix + "limited"];
  if (r !== undefined && !auto && (limited === undefined || limited === "auto"))
    throw new ModelError("Specify limited when autolimits is disabled");
  if (!bool(limited, r !== undefined && auto)) return null;
  const v = values(r, [0, 0]).map((x) => x * factor);
  if (v[0] >= v[1])
    throw new ModelError("Limited range needs a lower and an upper bound");
  return v;
}
function defaults(root: Element) {
  type Class = Map<string, Attrs>;
  const classes = new Map<string, Class>([["main", new Map()]]);
  function visit(node: Element, parent: Class, top: boolean) {
    const name = node.attrs.class ?? (top ? "main" : "");
    if (!name || (!top && classes.has(name)))
      throw new ModelError("Expected a unique default class", node);
    const set = new Map(parent);
    for (const e of node.children)
      if (e.tag !== "default")
        set.set(e.tag, { ...set.get(e.tag), ...e.attrs });
    classes.set(name, set);
    for (const e of node.children)
      if (e.tag === "default") visit(e, set, false);
  }
  for (const e of root.children)
    if (e.tag === "default") visit(e, classes.get("main")!, true);
  return (node: Element, inherited: string, keys: string) => {
    const name = node.attrs.class ?? inherited,
      def = classes.get(name);
    if (!def) throw new ModelError(`Unknown default class '${name}'`, node);
    const inheritedAttrs = { ...def.get(node.tag) };
    if (orient.split(" ").some((k) => k in node.attrs))
      for (const key of orient.split(" ")) delete inheritedAttrs[key];
    const attrs = { ...inheritedAttrs, ...node.attrs };
    attributes({ ...node, attrs }, common + " " + keys);
    return attrs;
  };
}

export function compile(xml: string, options: ModelOptions = {}): MjModel {
  const root = parseXML(xml, options.assets),
    m = new MjModel();
  attributes(root, "model");
  children(
    root,
    "compiler option size statistic visual asset default worldbody contact tendon equality actuator sensor keyframe",
  );
  m.name = root.attrs.model ?? m.name;
  const sections = (tag: string) => root.children.filter((e) => e.tag === tag);
  const entries = (tag: string) => sections(tag).flatMap((e) => e.children);
  for (const e of root.children) {
    if (
      [
        "worldbody",
        "contact",
        "actuator",
        "sensor",
        "keyframe",
        "equality",
        "tendon",
      ].includes(e.tag)
    )
      attributes(e, "");
  }
  const config: Attrs = {};
  for (const e of sections("compiler")) {
    attributes(
      e,
      "angle autolimits eulerseq inertiafromgeom inertiagrouprange",
    );
    Object.assign(config, e.attrs);
  }
  const angle =
    choice(config.angle ?? "degree", ["degree", "radian"]) === "degree"
      ? Math.PI / 180
      : 1;
  const auto = bool(config.autolimits, true),
    inertiaGroup = values(config.inertiagrouprange, [0, 5]);
  const seq = config.eulerseq ?? "xyz";
  if (!/^[xyzXYZ]{3}$/.test(seq)) throw new ModelError("Invalid eulerseq");
  function pose(a: Attrs): Pose {
    let q = identity();
    const pos = vec(values(a.pos, zero()));
    if (orient.split(" ").filter((k) => a[k] !== undefined).length > 1)
      throw new ModelError("Specify one orientation per frame");
    if (a.quat !== undefined) {
      const v = values(a.quat, identity());
      if (inner(v, v) < 1e-30) throw new ModelError("Zero quaternion");
      q = normalize(v);
    }
    if (a.euler !== undefined)
      values(a.euler, zero()).forEach((x, i) => {
        const axis = seq[i].toLowerCase(),
          t = axisAngle(basis["xyz".indexOf(axis)], angle * x);
        q = seq[i] === axis ? mulQuat(q, t) : mulQuat(t, q);
      });
    if (a.axisangle !== undefined) {
      const v = values(a.axisangle, [0, 0, 1, 0]);
      q = axisAngle(unit(v), angle * v[3]);
    }
    if (a.zaxis !== undefined) q = alignZ(values(a.zaxis, zero()));
    if (a.xyaxes !== undefined) {
      const v = values(a.xyaxes, Array(6).fill(0)),
        x = unit(v),
        z = unit(cross(x, vec(v, 3))),
        y = cross(z, x);
      q = matToQuat([x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]]);
    }
    return { pos, quat: q };
  }
  for (const e of sections("option")) {
    attributes(
      e,
      "timestep gravity integrator iterations tolerance impratio cone solver jacobian fricmix solmix",
    );
    children(e, "flag");
    const a = e.attrs,
      o = m.opt;
    o.timestep = positive(num(a.timestep, o.timestep), "timestep");
    o.gravity = vec(values(a.gravity, o.gravity));
    o.integrator = choice(a.integrator ?? o.integrator, [
      "Euler",
      "RK4",
      "implicitfast",
      "implicit",
    ]);
    o.fricmix = choice(a.fricmix ?? o.fricmix, ["max", "min", "geometric"]);
    o.solmix = choice(a.solmix ?? o.solmix, ["average", "series"]);
    choice(a.cone ?? "pyramidal", ["pyramidal"]);
    choice(a.solver ?? "Newton", ["Newton"]);
    choice(a.jacobian ?? "auto", ["auto", "dense", "sparse"]);
    o.iterations = positive(
      integer(a.iterations, o.iterations),
      "iterations",
      true,
    );
    o.tolerance = positive(num(a.tolerance, o.tolerance), "tolerance", true);
    o.impratio = positive(num(a.impratio, o.impratio), "impratio");
    for (const f of e.children) {
      attributes(
        f,
        "contact constraint limit gravity spring damper frictionloss equality eulerdamp actuation clampctrl energy filterparent refsafe",
      );
      for (const [k, v] of Object.entries(f.attrs))
        Reflect.set(
          o,
          k === "gravity" ? "gravityEnabled" : k,
          choice(v, ["enable", "disable"]) === "enable",
        );
    }
  }
  for (const e of sections("size")) {
    attributes(e, "nuserdata memory nconmax njmax nstack");
    m.nuserdata = positive(integer(e.attrs.nuserdata), "nuserdata", true);
  }
  const attrs = defaults(root),
    qpos0: number[] = [];
  function compose(parent: Pose | undefined, child: Pose): Pose {
    if (!parent) return child;
    return {
      pos: add(parent.pos, rotate(parent.quat, child.pos)),
      quat: normalize(mulQuat(parent.quat, child.quat)),
    };
  }
  // A frame changes its children's local coordinates and default class without
  // adding a physical body or changing the order of joints and geometry.
  type Member = { node: Element; cls: string; frame: Pose | undefined };
  const frameNames = new Set<string>();
  function* members(
    node: Element,
    cls: string,
    frame?: Pose,
  ): Generator<Member> {
    children(
      node,
      "body geom joint freejoint site camera light inertial frame",
    );
    for (const child of node.children) {
      if (child.tag !== "frame") {
        yield { node: child, cls, frame };
        continue;
      }
      attributes(child, "name childclass " + poseKeys);
      const { name, childclass } = child.attrs;
      if (name && frameNames.has(name))
        throw new ModelError(`Duplicate frame name '${name}'`, child);
      if (name) frameNames.add(name);
      yield* members(
        child,
        childclass ?? cls,
        compose(frame, pose(child.attrs)),
      );
    }
  }
  function joint(e: Element, b: Body, cls: string, frame?: Pose) {
    const free = e.tag === "freejoint";
    const a = attrs(
      e,
      cls,
      free
        ? ""
        : "type pos axis ref springref damping armature stiffness limited range margin solreflimit solimplimit frictionloss solreffriction solimpfriction",
    );
    children(e, "");
    const type = free
      ? "free"
      : choice(a.type ?? "hinge", ["free", "ball", "hinge", "slide"] as const);
    const nq = type === "free" ? 7 : type === "ball" ? 4 : 1,
      nv = nq > 1 ? nq - 1 : 1;
    if (
      b.id === 0 ||
      b.joints.some((id) => m.joints[id].type === "free") ||
      (type === "free" && (b.parent || b.joints.length))
    )
      throw new ModelError(
        "Free joints require a top-level body with a single joint",
        e,
      );
    const factor = type === "hinge" || type === "ball" ? angle : 1,
      ref = num(a.ref) * factor;
    const limits = range(a, "", auto, factor);
    if (limits && (type === "free" || (type === "ball" && limits[0] !== 0)))
      throw new ModelError("Invalid joint limits", e);
    const j = {
      ...m.register("joint", a.name),
      type,
      body: b.id,
      pos: vec(values(a.pos, zero())),
      axis: unit(values(a.axis, [0, 0, 1])),
      nq,
      nv,
      ref,
      springref: num(a.springref) * factor,
      qposadr: qpos0.length,
      dofadr: m.nv,
      damping: positive(num(a.damping), "damping", true),
      armature: positive(num(a.armature), "armature", true),
      stiffness: positive(num(a.stiffness), "stiffness", true),
      frictionloss: positive(num(a.frictionloss), "frictionloss", true),
      range: limits,
      margin: num(a.margin),
      ...solver(a, "limit"),
      frictionParams: solver(a, "friction"),
    };
    if (frame && type !== "free") {
      j.pos = add(frame.pos, rotate(frame.quat, j.pos));
      j.axis = rotate(frame.quat, j.axis);
    }
    b.joints.push(m.njnt);
    m.joints.push(j);
    qpos0.push(
      ...(type === "free"
        ? [...b.pos, ...b.quat]
        : type === "ball"
          ? identity()
          : [ref]),
    );
    for (let i = 0; i < nv; i++) b.dofs.push(m.nv++);
    b.weld = b.id;
  }
  function geom(e: Element, b: Body, cls: string, frame?: Pose) {
    const a = attrs(
      e,
      cls,
      poseKeys +
        " type size fromto rgba material mass density contype conaffinity condim priority friction margin gap solref solimp",
    );
    children(e, "");
    const type = choice(a.type ?? "sphere", [
      "plane",
      "sphere",
      "capsule",
      "box",
      "ellipsoid",
      "cylinder",
    ] as const);
    const p = pose(a),
      size = vec(values(a.size, zero(), true));
    if (a.fromto !== undefined) {
      if (type === "plane" || type === "sphere" || a.pos !== undefined)
        throw new ModelError("Invalid fromto for geom", e);
      const v = values(a.fromto, Array(6).fill(0)),
        u = vec(v, 3),
        axis = sub(v, u);
      p.pos = scale(add(v, u), 0.5);
      p.quat = alignZ(axis);
      size[type === "box" || type === "ellipsoid" ? 2 : 1] = norm(axis) / 2;
    }
    if (type === "plane" && b.weld !== 0)
      throw new ModelError("A plane requires a fixed body", e);
    const condim = integer(a.condim, 3);
    if (![1, 3, 4, 6].includes(condim))
      throw new ModelError("Invalid condim", e);
    const props = primitive(
      type,
      size,
      num(a.density, 1000),
      a.mass === undefined ? undefined : num(a.mass),
    );
    const g: Geometry = {
      ...m.register("geom", a.name),
      ...compose(frame, p),
      ...props,
      body: b.id,
      type,
      size,
      contype: integer(a.contype, 1),
      conaffinity: integer(a.conaffinity, 1),
      condim,
      priority: integer(a.priority),
      friction: values(a.friction, [1, 0.005, 0.0001], true),
      margin: num(a.margin),
      gap: num(a.gap),
      rgba: values(a.rgba, [0.5, 0.5, 0.5, 1]),
      ...solver(a),
    };
    m.geoms.push(g);
    const group = integer(a.group);
    return group >= inertiaGroup[0] && group <= inertiaGroup[1] ? g : null;
  }
  function body(e: Element, parent: number, cls: string, frame?: Pose) {
    const world = e.tag === "worldbody",
      a = e.attrs;
    attributes(e, world ? "" : "name childclass gravcomp user " + poseKeys);
    cls = a.childclass ?? cls;
    const p = m.bodies[parent];
    const b: Body = {
      ...m.register("body", world ? "world" : a.name),
      ...compose(frame, pose(a)),
      parent,
      joints: [],
      dofs: p ? [...p.dofs] : [],
      weld: p?.weld ?? 0,
      mass: 0,
      ipos: zero(),
      iquat: identity(),
      inertia: zero(),
      gravcomp: num(a.gravcomp),
    };
    m.bodies.push(b);
    const items = [...members(e, cls)];
    for (const { node, cls, frame } of items)
      if (node.tag === "joint" || node.tag === "freejoint")
        joint(node, b, cls, frame);
    const parts: Geometry[] = [];
    for (const { node, cls, frame } of items) {
      if (node.tag === "geom") {
        const g = geom(node, b, cls, frame);
        if (g) parts.push(g);
      }
      if (node.tag === "site") {
        const s = attrs(node, cls, poseKeys + " type size rgba material");
        children(node, "");
        m.sites.push({
          ...m.register("site", s.name),
          ...compose(frame, pose(s)),
          body: b.id,
        });
      }
    }
    const inertials = items.filter(({ node }) => node.tag === "inertial"),
      it = inertials[0]?.node;
    if (inertials.length > 1 || (world && it))
      throw new ModelError("Invalid inertial element", e);
    if (!world) {
      if (bool(config.inertiafromgeom, !it)) inferMass(b, parts);
      else if (it) {
        const r = it.attrs;
        attributes(it, poseKeys + " mass diaginertia fullinertia");
        const ip = pose(r);
        b.iquat = ip.quat;
        b.mass = positive(num(r.mass), "mass");
        if (r.fullinertia !== undefined) {
          if (r.diaginertia || orient.split(" ").some((k) => k in r))
            throw new ModelError("fullinertia defines the principal frame", it);
          const [x, y, z, u, v, w] = values(r.fullinertia, Array(6).fill(0));
          Object.assign(b, principal([x, u, v, u, y, w, v, w, z]));
        } else b.inertia = vec(values(r.diaginertia, zero()));
        const local = compose(inertials[0].frame, {
          pos: ip.pos,
          quat: b.iquat,
        });
        b.ipos = local.pos;
        b.iquat = local.quat;
      }
      if (b.joints.length && (b.mass <= 0 || Math.min(...b.inertia) <= 0))
        throw new ModelError(
          "Moving bodies require positive mass and inertia",
          e,
        );
      if (
        2 * Math.max(...b.inertia) >
        b.inertia.reduce((v, w) => v + w, 0) + 1e-12
      )
        throw new ModelError("Inertia violates triangle inequality", e);
    }
    for (const { node, cls, frame } of items)
      if (node.tag === "body") body(node, b.id, cls, frame);
  }
  const world: Element = {
    tag: "worldbody",
    attrs: {},
    children: entries("worldbody"),
    line: root.line,
  };
  body(world, 0, "main");
  m.qpos0 = Float64Array.from(qpos0);
  for (const e of entries("contact")) {
    if (e.tag !== "exclude")
      throw new ModelError("Expected a contact exclusion", e);
    const i = m.body(e.attrs.body1).id,
      j = m.body(e.attrs.body2).id;
    m.excludes.add([Math.min(i, j), Math.max(i, j)].join(":"));
  }
  for (const e of entries("tendon")) {
    if (e.tag !== "fixed") throw new ModelError("Expected a fixed tendon", e);
    children(e, "joint");
    const a = attrs(
      e,
      "main",
      "stiffness damping springlength range limited margin solreflimit solimplimit",
    );
    const row = new Float64Array(m.nv);
    let length = 0;
    for (const c of e.children) {
      const j = m.joint(c.attrs.joint);
      if (j.nv !== 1) throw new ModelError("Tendon needs scalar joints", c);
      const coef = num(c.attrs.coef, 1);
      row[j.dofadr] += coef;
      length += coef * j.ref;
    }
    const springlength = values(a.springlength, [length, length], true);
    if (a.springlength?.trim().split(/\s+/).length === 1)
      springlength[1] = springlength[0];
    m.tendons.push({
      ...m.register("tendon", a.name),
      row,
      range: range(a, "", auto),
      margin: num(a.margin),
      stiffness: num(a.stiffness),
      damping: num(a.damping),
      springlength,
      ...solver(a, "limit"),
    });
  }
  for (const e of entries("equality")) {
    if (e.tag !== "joint") throw new ModelError("Expected a joint equality", e);
    const a = attrs(e, "main", "joint1 joint2 polycoef solref solimp active");
    const j = m.joint(a.joint1),
      k = a.joint2 ? m.joint(a.joint2) : null;
    if (j.nv !== 1 || (k && k.nv !== 1))
      throw new ModelError("Equality needs scalar joints", e);
    m.equalities.push({
      ...m.register("equality", a.name),
      joint1: j.id,
      joint2: k?.id ?? -1,
      polycoef: values(a.polycoef, [0, 1, 0, 0, 0]),
      active: bool(a.active, true),
      ...solver(a),
    });
  }
  for (const e of entries("actuator")) {
    children(e, "");
    const type = choice(e.tag, ["motor", "position", "velocity"] as const);
    const a = attrs(
      e,
      "main",
      "joint tendon gear ctrllimited ctrlrange forcelimited forcerange" +
        (type === "position" ? " kp kv" : type === "velocity" ? " kv" : ""),
    );
    if (!!a.joint === !!a.tendon)
      throw new ModelError("Specify one joint or tendon target", e);
    const j = a.joint ? m.joint(a.joint) : null;
    if (j && j.nv !== 1)
      throw new ModelError("Actuator needs a hinge or slide", e);
    const kp = type === "position" ? num(a.kp, 1) : 0,
      kv = num(a.kv, type === "velocity" ? 1 : 0);
    const gear = values(a.gear, [1, 0, 0, 0, 0, 0], true)[0];
    m.actuators.push({
      ...m.register("actuator", a.name),
      type,
      joint: j?.id ?? -1,
      tendon: a.tendon ? m.tendon(a.tendon).id : -1,
      gear,
      kp,
      kv,
      gain: type === "motor" ? 1 : type === "position" ? kp : kv,
      ctrlrange: range(a, "ctrl", auto),
      forcerange: range(a, "force", auto),
    });
  }
  for (const e of entries("sensor")) addSensor(m, e);
  for (const e of entries("keyframe")) {
    if (e.tag !== "key") throw new ModelError("Expected a keyframe", e);
    attributes(e, "name qpos qvel ctrl time");
    const a = e.attrs;
    m.keys.push({
      ...m.register("key", a.name),
      time: num(a.time),
      qpos: values(a.qpos, [...m.qpos0]),
      qvel: values(a.qvel, Array(m.nv).fill(0)),
      ctrl: values(a.ctrl, Array(m.nu).fill(0)),
    });
  }
  setConstants(m);
  return m;
}

function addSensor(m: MjModel, e: Element) {
  children(e, "");
  const a = e.attrs,
    type = e.tag;
  let objtype: Sensor["objtype"],
    dim = 1,
    id = -1;
  const frame = /^frame(pos|quat|[xyz]axis|linvel|angvel|linacc|angacc)$/.test(
    type,
  );
  if (frame) {
    objtype = choice(a.objtype ?? "", ["body", "xbody", "geom", "site"]);
    dim = type === "framequat" ? 4 : 3;
  } else if (
    [
      "jointpos",
      "jointvel",
      "jointactuatorfrc",
      "ballquat",
      "ballangvel",
    ].includes(type)
  ) {
    objtype = "joint";
    dim = type === "ballquat" ? 4 : type === "ballangvel" ? 3 : 1;
    if (
      m.joint(a.joint).type === "ball"
        ? dim === 1
        : dim > 1 || m.joint(a.joint).type === "free"
    )
      throw new ModelError("Sensor and joint type mismatch", e);
  } else if (["actuatorpos", "actuatorvel", "actuatorfrc"].includes(type))
    objtype = "actuator";
  else if (type === "tendonpos" || type === "tendonvel") objtype = "tendon";
  else if (["gyro", "accelerometer", "velocimeter"].includes(type)) {
    objtype = "site";
    dim = 3;
  } else if (["subtreecom", "subtreelinvel", "subtreeangmom"].includes(type)) {
    objtype = "body";
    dim = 3;
  } else if (type === "e_potential" || type === "e_kinetic") objtype = "energy";
  else if (type === "clock") objtype = "clock";
  else throw new ModelError("Unsupported sensor", e);
  attributes(
    e,
    "name cutoff user " +
      (frame
        ? "objtype objname" + (type.endsWith("acc") ? "" : " reftype refname")
        : objtype === "clock" || objtype === "energy"
          ? ""
          : objtype),
  );
  if (objtype !== "clock" && objtype !== "energy")
    id = m.id(
      objtype === "xbody" ? "body" : objtype,
      frame ? a.objname : a[objtype],
    );
  if (!!a.reftype !== !!a.refname)
    throw new ModelError("Specify reftype and refname together", e);
  const ref = a.reftype
    ? choice(a.reftype, ["body", "xbody", "geom", "site"] as const)
    : null;
  m.sensors.push({
    ...m.register("sensor", a.name),
    ...(ref
      ? {
          reference: {
            type: ref,
            id: m.id(ref === "xbody" ? "body" : ref, a.refname),
          },
        }
      : {}),
    stage:
      /(frc|acc)$/.test(type) || type === "accelerometer"
        ? "acceleration"
        : /vel$/.test(type) ||
            ["gyro", "velocimeter", "subtreeangmom"].includes(type)
          ? "velocity"
          : "position",
    type,
    objtype,
    objid: id,
    dim,
    adr: m.nsensordata,
    cutoff: positive(num(a.cutoff), "cutoff", true),
  });
  m.nsensordata += dim;
}
