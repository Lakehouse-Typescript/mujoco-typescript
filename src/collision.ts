import { checkData, type MjData } from "./data.js";
import {
  add,
  basis,
  clamp,
  col,
  conjugate,
  cross,
  dot,
  norm,
  quat,
  rotate,
  scale,
  sub,
  unit,
  vec,
  type Vec3,
} from "./math.js";
import type { Geometry, MjModel } from "./model.js";
import { ModelError } from "./xml.js";

import { boxBox, roundedBox, type Hit } from "./boxes.js";
function frame(n: Vec3, t?: Vec3) {
  let z = cross(n, t ?? basis[Math.abs(n[1]) < 0.5 ? 1 : 2]);
  if (norm(z) < 1e-15) z = cross(n, basis[Math.abs(n[0]) < 0.9 ? 0 : 1]);
  z = unit(z);
  return [...n, ...cross(z, n), ...z];
}
function plane(d: MjData, a: Geometry, b: Geometry, margin: number) {
  const origin = vec(d.geom_xpos, 3 * a.id),
    p = vec(d.geom_xpos, 3 * b.id);
  const normal = col(d.geom_xmat.subarray(9 * a.id), 2),
    R = d.geom_xmat.subarray(9 * b.id),
    z = col(R, 2);
  const hits: Hit[] = [];
  const point = (v: Vec3, r = 0, tangent?: Vec3) => {
    const dist = dot(sub(v, origin), normal) - r;
    if (dist <= margin)
      hits.push({
        pos: sub(v, scale(normal, r + dist / 2)),
        dist,
        normal,
        ...(tangent ? { tangent } : {}),
      });
  };
  const [r, h] = b.size;
  switch (b.type) {
    case "sphere":
      point(p, r);
      break;
    case "capsule":
      point(add(p, scale(z, h)), r, z);
      point(sub(p, scale(z, h)), r, z);
      break;
    case "box":
      for (let mask = 0; mask < 8 && hits.length < 4; mask++) {
        const v = rotate(
          quat(d.geom_xquat, 4 * b.id),
          b.size.map((s, j) => (mask & (1 << j) ? s : -s)),
        );
        if (dot(v, normal) <= 0) point(add(p, v));
      }
      break;
    case "ellipsoid": {
      const q = quat(d.geom_xquat, 4 * b.id),
        u = rotate(conjugate(q), normal);
      const v = unit(u.map((x, i) => x * b.size[i]));
      point(
        sub(
          p,
          rotate(
            q,
            v.map((x, i) => x * b.size[i]),
          ),
        ),
      );
      break;
    }
    case "cylinder": {
      const axis = scale(z, dot(z, normal) > 0 ? -h : h),
        v = cross(z, cross(z, normal));
      const rim = scale(norm(v) < 1e-15 ? col(R, 0) : unit(v), r);
      point(add(add(p, axis), rim));
      point(add(sub(p, axis), rim));
      const u = scale(unit(cross(rim, axis)), (r * Math.sqrt(3)) / 2),
        base = sub(add(p, axis), scale(rim, 0.5));
      point(add(base, u));
      point(sub(base, u));
      break;
    }
  }
  return hits;
}
function spheres(
  p: Vec3,
  r: number,
  q: Vec3,
  s: number,
  margin: number,
): Hit[] {
  const u = sub(q, p),
    len = norm(u),
    dist = len - r - s;
  if (dist > margin) return [];
  const normal = len > 1e-15 ? scale(u, 1 / len) : basis[0];
  return [{ normal, dist, pos: add(p, scale(normal, r + dist / 2)) }];
}
function capsules(d: MjData, a: Geometry, b: Geometry, margin: number) {
  const p = vec(d.geom_xpos, 3 * a.id),
    q = vec(d.geom_xpos, 3 * b.id);
  const u = col(d.geom_xmat.subarray(a.id * 9), 2),
    v = col(d.geom_xmat.subarray(b.id * 9), 2);
  const s = a.type === "capsule" ? a.size[1] : 0,
    t = b.type === "capsule" ? b.size[1] : 0;
  const w = sub(q, p),
    c = dot(u, v),
    x = dot(u, w),
    y = dot(v, w),
    det = 1 - c * c;
  const test = (i: number, j: number) =>
    spheres(
      add(p, scale(u, i)),
      a.size[0],
      add(q, scale(v, j)),
      b.size[0],
      margin,
    );
  if (det < 1e-14 && s && t) {
    const lo = Math.max(-s, x - t),
      hi = Math.min(s, x + t);
    if (hi > lo + 1e-14)
      return [...test(lo, lo * c - y), ...test(hi, hi * c - y)];
  }
  let i = det > 1e-14 ? clamp((x - c * y) / det, -s, s) : clamp(x, -s, s);
  const j = clamp(i * c - y, -t, t);
  i = clamp(x + c * j, -s, s);
  return test(i, j);
}
function sphereCylinder(
  d: MjData,
  a: Geometry,
  b: Geometry,
  margin: number,
): Hit[] {
  const p = vec(d.geom_xpos, 3 * a.id),
    q = vec(d.geom_xpos, 3 * b.id),
    axis = col(d.geom_xmat.subarray(9 * b.id), 2);
  const [r, h] = b.size,
    x = dot(sub(p, q), axis),
    center = add(q, scale(axis, x));
  const radial = sub(p, center),
    rho = norm(radial);
  if (Math.abs(x) < h && (rho >= r || r - rho <= h - Math.abs(x)))
    return spheres(p, a.size[0], center, r, margin);
  if (rho < r) {
    const normal = scale(axis, x > 0 ? -1 : 1),
      dist = Math.abs(x) - h - a.size[0];
    return dist > margin
      ? []
      : [{ dist, normal, pos: add(p, scale(normal, a.size[0] + dist / 2)) }];
  }
  const rim = add(add(q, scale(axis, x > 0 ? h : -h)), scale(radial, r / rho));
  return spheres(p, a.size[0], rim, 0, margin);
}
const rank = {
  plane: 0,
  sphere: 2,
  capsule: 3,
  ellipsoid: 4,
  cylinder: 5,
  box: 6,
};
function harmonic(x: number, y: number) {
  return x > 0 && y > 0
    ? (2 * Math.min(x, y)) / (1 + Math.min(x, y) / Math.max(x, y))
    : 0;
}

// For series mixing, express both surfaces in terms of inverse natural
// frequency and damping ratio. Scale first to keep compliance weights finite.
function mixReference(x: number[], y: number[], series: boolean) {
  const standard = (r: number[]) => r[0] > 0 && r[1] > 0;
  const direct = (r: number[]) => r[0] <= 0 && r[1] <= 0;
  if (series && (standard(x) || direct(x)) && (standard(y) || direct(y))) {
    if (x[0] === 0 || y[0] === 0) {
      const damping =
        x[0] === 0 && y[0] === 0
          ? harmonic(-x[1], -y[1])
          : -(x[0] === 0 ? x[1] : y[1]);
      return [0, damping > 0 ? -damping : 0];
    }
    const period = (r: number[]) =>
      standard(r) ? r[0] * r[1] : 1 / Math.sqrt(-r[0]);
    const a = period(x),
      b = period(y),
      scale = Math.max(a, b);
    const w1 = (a / scale) ** 2,
      w2 = (b / scale) ** 2;
    const z1 = standard(x) ? x[1] : (-x[1] * a) / 2,
      z2 = standard(y) ? y[1] : (-y[1] * b) / 2;
    const ratio = (w1 * z1 + w2 * z2) / (w1 + w2),
      s = scale * Math.sqrt((w1 + w2) / 2);
    if (standard(x) && standard(y)) return [s / ratio, ratio];
    return [-((1 / s) ** 2), ratio > 0 ? (-2 * ratio) / s : 0];
  }
  return x.map((value, i) =>
    x[0] > 0 && y[0] > 0 ? (value + y[i]) / 2 : Math.min(value, y[i]),
  );
}

function collide(d: MjData, a: Geometry, b: Geometry) {
  const margin = a.margin + b.margin,
    cutoff = margin + a.gap + b.gap;
  let hits: Hit[];
  if (a.type === "plane") hits = plane(d, a, b, cutoff);
  else if (rank[b.type] <= 3) hits = capsules(d, a, b, cutoff);
  else if (b.type === "box" && rank[a.type] <= 3)
    hits = roundedBox(d, a, b, cutoff);
  else if (a.type === "box" && b.type === "box") hits = boxBox(d, a, b, cutoff);
  else if (a.type === "sphere" && b.type === "cylinder")
    hits = sphereCylinder(d, a, b, cutoff);
  else
    throw new ModelError(
      `Unsupported collision pair ${a.type} / ${b.type} (${a.name || a.id}, ${b.name || b.id})`,
    );
  if (!hits.length) return;
  const priority =
    a.priority === b.priority ? null : a.priority > b.priority ? a : b;
  const dim = priority?.condim ?? Math.max(a.condim, b.condim);
  const { fricmix, solmix } = d.model.opt;
  const [slide, spin, roll] =
    priority?.friction ??
    a.friction.map((x, i) => {
      const y = b.friction[i];
      if (fricmix === "geometric")
        return Math.sqrt(Math.max(0, x) * Math.max(0, y));
      return fricmix === "min" ? Math.min(x, y) : Math.max(x, y);
    });
  const friction = [slide, slide, spin, roll, roll].map((x) =>
    Math.max(1e-5, x),
  );
  const series = solmix === "series";
  const solref = priority?.solref ?? mixReference(a.solref, b.solref, series);
  const solimp =
    priority?.solimp ??
    a.solimp.map((x, i) =>
      series && i < 2 ? harmonic(x, b.solimp[i]) : (x + b.solimp[i]) / 2,
    );
  for (const h of hits)
    d.contact.push({
      geom1: a.id,
      geom2: b.id,
      dist: h.dist,
      pos: h.pos,
      frame: frame(h.normal, h.tangent),
      dim,
      friction,
      solref,
      solimp,
      includemargin: margin,
      efc_address: -1,
      force: new Float64Array(6),
    });
}
export function mj_collision(m: MjModel, d: MjData) {
  checkData(m, d);
  d.contact.length = 0;
  if (!m.opt.contact || !m.opt.constraint) return;
  for (let i = 0; i < m.ngeom; i++)
    for (let j = i + 1; j < m.ngeom; j++) {
      const a = m.geoms[i],
        b = m.geoms[j];
      if (!(a.contype & b.conaffinity) && !(b.contype & a.conaffinity))
        continue;
      const x = m.bodies[a.body].weld,
        y = m.bodies[b.body].weld;
      if (x === y || m.excludes.has(a.body + ":" + b.body)) continue;
      if (
        x &&
        y &&
        m.opt.filterparent &&
        (m.bodies[m.bodies[x].parent].weld === y ||
          m.bodies[m.bodies[y].parent].weld === x)
      )
        continue;
      if (rank[a.type] <= rank[b.type]) collide(d, a, b);
      else collide(d, b, a);
    }
}
export function mj_contactForce(
  m: MjModel,
  d: MjData,
  id: number,
  out: Float64Array,
) {
  checkData(m, d);
  if (!Number.isInteger(id) || !d.contact[id] || out.length !== 6)
    throw new RangeError("Expected a contact id and six force entries");
  out.set(d.contact[id].force);
}
