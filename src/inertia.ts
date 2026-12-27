import {
  add,
  col,
  cross,
  diagonalTensor,
  dot,
  identity,
  matToQuat,
  quatToMat,
  scale,
  sub,
  zero,
  type Vec3,
} from "./math.js";
import type { Body, Geometry } from "./model.js";
import { ModelError, positive } from "./xml.js";

export function primitive(
  type: Geometry["type"],
  size: Vec3,
  density: number,
  explicitMass?: number,
) {
  const [x, y, z] = size,
    r2 = x * x,
    h = 2 * y;
  const n =
    type === "sphere" ? 1 : type === "capsule" || type === "cylinder" ? 2 : 3;
  if (type === "plane") {
    if (x < 0 || y < 0 || z <= 0)
      throw new ModelError(
        "Plane size requires two nonnegative extents and a positive thickness",
      );
    return { mass: 0, inertia: zero() };
  }
  for (let i = 0; i < n; i++) positive(size[i], type + " size");
  const volume =
    type === "sphere"
      ? (4 * Math.PI * x ** 3) / 3
      : type === "capsule"
        ? Math.PI * r2 * (h + (4 * x) / 3)
        : type === "cylinder"
          ? Math.PI * r2 * h
          : type === "box"
            ? 8 * x * y * z
            : (4 * Math.PI * x * y * z) / 3;
  const mass = positive(explicitMass ?? density * volume, "mass", true);
  let inertia: Vec3;
  if (type === "sphere") inertia = scale([1, 1, 1], 0.4 * mass * r2);
  else if (type === "capsule" || type === "cylinder") {
    const sphere = type === "capsule" ? (mass * 4 * x) / (4 * x + 3 * h) : 0,
      cylinder = mass - sphere;
    const side =
      (cylinder * (3 * r2 + h * h)) / 12 +
      sphere * (0.4 * r2 + (h * (3 * x + 2 * h)) / 8);
    inertia = [side, side, (0.5 * cylinder + 0.4 * sphere) * r2];
  } else
    inertia = scale(
      [y * y + z * z, x * x + z * z, x * x + y * y],
      mass / (type === "box" ? 3 : 5),
    );
  return { mass, inertia };
}

// Diagonalize the symmetric tensor by Jacobi rotations. Keep a right-handed principal frame.
export function principal(a: number[]) {
  const r = quatToMat(identity());
  const rotateColumns = (
    x: number[],
    i: number,
    j: number,
    c: number,
    s: number,
  ) => {
    for (let k = 0; k < 9; k += 3) {
      const p = x[k + i],
        q = x[k + j];
      x[k + i] = c * p - s * q;
      x[k + j] = s * p + c * q;
    }
  };
  for (let it = 0; it < 40; it++) {
    const ij = [1, 2, 5].reduce((u, v) =>
      Math.abs(a[u]) >= Math.abs(a[v]) ? u : v,
    );
    const i = Math.floor(ij / 3),
      j = ij % 3;
    if (
      Math.abs(a[ij]) <=
      1e-15 * Math.max(Math.abs(a[0]), Math.abs(a[4]), Math.abs(a[8]))
    )
      break;
    const t = 0.5 * Math.atan2(2 * a[ij], a[4 * j] - a[4 * i]),
      c = Math.cos(t),
      s = Math.sin(t);
    rotateColumns(a, i, j, c, s);
    rotateColumns(r, i, j, c, s);
    for (let k = 0; k < 3; k++) {
      const p = a[3 * i + k],
        q = a[3 * j + k];
      a[3 * i + k] = c * p - s * q;
      a[3 * j + k] = s * p + c * q;
    }
  }
  const order = [0, 1, 2].sort((i, j) => a[4 * j] - a[4 * i]);
  const u = col(r, order[0]),
    v = col(r, order[1]),
    w = cross(u, v);
  return {
    inertia: order.map((i) => a[4 * i]) as Vec3,
    iquat: matToQuat([u[0], v[0], w[0], u[1], v[1], w[1], u[2], v[2], w[2]]),
  };
}
export function inferMass(body: Body, geoms: Geometry[]) {
  const parts = geoms.filter((g) => g.mass > 0);
  if (!parts.length) return;
  if (parts.length === 1) {
    const g = parts[0];
    body.mass = g.mass;
    body.ipos = g.pos;
    body.iquat = g.quat;
    body.inertia = g.inertia;
    return;
  }
  body.mass = parts.reduce((s, g) => s + g.mass, 0);
  body.ipos = scale(
    parts.reduce((p, g) => add(p, scale(g.pos, g.mass)), zero()),
    1 / body.mass,
  );
  const a = Array(9).fill(0);
  for (const g of parts) {
    const d = sub(g.pos, body.ipos),
      t = diagonalTensor(g.inertia, g.quat);
    for (let i = 0; i < 3; i++)
      for (let j = 0; j < 3; j++)
        a[3 * i + j] +=
          t[3 * i + j] + g.mass * ((i === j ? dot(d, d) : 0) - d[i] * d[j]);
  }
  Object.assign(body, principal(a));
}
