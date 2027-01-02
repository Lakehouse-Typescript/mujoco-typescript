import type { MjModel } from "./model.js";
import type { Sensor } from "./model-types.js";
import {
  attributes,
  children,
  choice,
  ModelError,
  num,
  positive,
  type Element,
} from "./xml.js";

export function addSensor(m: MjModel, e: Element) {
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
