import type { MjData } from "./data.js";
import type { Geometry } from "./model.js";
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

export interface Hit {
  pos: Vec3;
  normal: Vec3;
  dist: number;
  tangent?: Vec3;
}
interface Box {
  p: Vec3;
  axes: Vec3[];
  size: Vec3;
}
function frame(d: MjData, g: Geometry): Box {
  return {
    p: vec(d.geom_xpos, g.id * 3),
    axes: [0, 1, 2].map((i) => col(d.geom_xmat.subarray(g.id * 9), i)),
    size: g.size,
  };
}
function support(b: Box, n: Vec3) {
  return b.axes.reduce((r, u, i) => r + Math.abs(dot(n, u)) * b.size[i], 0);
}
function edge(b: Box, n: Vec3, index: number) {
  return b.axes.reduce(
    (p, u, i) =>
      i === index
        ? p
        : add(p, scale(u, dot(n, u) >= 0 ? b.size[i] : -b.size[i])),
    b.p,
  );
}
function clip(poly: Vec3[], center: Vec3, axis: Vec3, half: number) {
  const output: Vec3[] = [];
  for (let i = 0; i < poly.length; i++) {
    const a = poly[(i + poly.length - 1) % poly.length],
      b = poly[i];
    const x = dot(sub(a, center), axis) - half,
      y = dot(sub(b, center), axis) - half;
    if (x > 0 !== y > 0) output.push(add(a, scale(sub(b, a), x / (x - y))));
    if (y <= 0) output.push(b);
  }
  return output;
}

// Test both sets of face normals and the nine pairs of edge directions.
export function boxBox(
  d: MjData,
  a: Geometry,
  b: Geometry,
  margin: number,
): Hit[] {
  const A = frame(d, a),
    B = frame(d, b),
    delta = sub(B.p, A.p);
  const directions = [
    ...A.axes,
    ...B.axes,
    ...A.axes.flatMap((u) => B.axes.map((v) => cross(u, v))),
  ];
  let best = -Infinity,
    index = 0,
    normal = basis[0];
  for (let i = 0; i < directions.length; i++) {
    if (norm(directions[i]) < 1e-12) continue;
    const n = unit(directions[i]),
      projection = dot(delta, n);
    const distance = Math.abs(projection) - support(A, n) - support(B, n);
    if (distance > margin) return [];
    if (distance > best + 1e-12) {
      index = i;
      normal = projection >= 0 ? n : scale(n, -1);
      best = distance;
    }
  }
  if (index >= 6) {
    const i = Math.floor((index - 6) / 3),
      j = index % 3,
      u = A.axes[i],
      v = B.axes[j];
    const p = edge(A, normal, i),
      q = edge(B, scale(normal, -1), j),
      w = sub(q, p);
    const x = dot(u, w),
      y = dot(v, w),
      c = dot(u, v);
    let t = clamp(
      (x - c * y) / Math.max(1e-15, 1 - c * c),
      -A.size[i],
      A.size[i],
    );
    const s = clamp(t * c - y, -B.size[j], B.size[j]);
    t = clamp(s * c + x, -A.size[i], A.size[i]);
    return [
      {
        dist: best,
        normal,
        pos: scale(add(add(p, scale(u, t)), add(q, scale(v, s))), 0.5),
      },
    ];
  }
  const ref = index < 3 ? A : B,
    inc = index < 3 ? B : A,
    n = index < 3 ? normal : scale(normal, -1);
  const face = index % 3,
    k = [0, 1, 2].reduce((x, y) =>
      Math.abs(dot(inc.axes[x], n)) >= Math.abs(dot(inc.axes[y], n)) ? x : y,
    );
  const p = add(
    inc.p,
    scale(inc.axes[k], dot(inc.axes[k], n) > 0 ? -inc.size[k] : inc.size[k]),
  );
  const u = (k + 1) % 3,
    v = (k + 2) % 3;
  let poly = [
    [1, 1],
    [-1, 1],
    [-1, -1],
    [1, -1],
  ].map(([x, y]) =>
    add(
      p,
      add(
        scale(inc.axes[u], x * inc.size[u]),
        scale(inc.axes[v], y * inc.size[v]),
      ),
    ),
  );
  for (let i = 0; i < 3; i++)
    if (i !== face)
      for (const s of [1, -1])
        poly = clip(poly, ref.p, scale(ref.axes[i], s), ref.size[i]);
  const hits: Hit[] = [];
  for (const x of poly) {
    const dist = dot(sub(x, ref.p), n) - ref.size[face];
    const pos = sub(x, scale(n, dist / 2));
    if (dist <= margin && !hits.some((h) => norm(sub(h.pos, pos)) < 1e-12))
      hits.push({ dist, normal, pos });
  }
  return hits;
}

export function roundedBox(
  d: MjData,
  a: Geometry,
  b: Geometry,
  margin: number,
): Hit[] {
  const p = vec(d.geom_xpos, 3 * a.id),
    q = vec(d.geom_xpos, 3 * b.id),
    r = quat(d.geom_xquat, 4 * b.id);
  const inv = conjugate(r),
    x = rotate(inv, sub(p, q)),
    axis = rotate(inv, col(d.geom_xmat.subarray(9 * a.id), 2));
  const radius = a.size[0],
    half = a.type === "sphere" ? 0 : a.size[1];
  const at = (t: number) => add(x, scale(axis, t));
  function hit(t: number): Hit {
    const v = at(t),
      closest = v.map((z, i) => clamp(z, -b.size[i], b.size[i])),
      offset = sub(closest, v);
    let dist = norm(offset),
      n: Vec3;
    if (dist > 1e-14) n = unit(offset);
    else {
      const gaps = b.size.map((s, i) => s - Math.abs(v[i])),
        i = gaps.indexOf(Math.min(...gaps));
      n = scale(basis[i], v[i] <= 0 ? 1 : -1);
      dist = -gaps[i];
    }
    dist -= radius;
    return {
      normal: rotate(r, n),
      dist,
      pos: add(q, rotate(r, add(v, scale(n, radius + dist / 2)))),
    };
  }
  if (half === 0) {
    const h = hit(0);
    return h.dist <= margin ? [h] : [];
  }
  // Squared distance to the box is quadratic between successive face crossings.
  const times = [-half, half];
  for (let i = 0; i < 3; i++)
    if (Math.abs(axis[i]) > 1e-14)
      for (const sign of [1, -1]) {
        const t = (sign * b.size[i] - x[i]) / axis[i];
        if (Math.abs(t) < half) times.push(t);
      }
  times.sort((u, v) => u - v);
  const candidates = times.slice();
  for (let i = 1; i < times.length; i++) {
    const lo = times[i - 1],
      hi = times[i],
      v = at((lo + hi) / 2);
    let num = 0,
      den = 0;
    for (let j = 0; j < 3; j++)
      if (Math.abs(v[j]) > b.size[j]) {
        num += axis[j] * (Math.sign(v[j]) * b.size[j] - x[j]);
        den += axis[j] ** 2;
      }
    if (den > 1e-20) candidates.push(clamp(num / den, lo, hi));
  }
  const hits = candidates
    .map(hit)
    .filter((h) => h.dist <= margin)
    .sort((a, b) => a.dist - b.dist);
  if (hits.length < 2) return hits;
  const first = hits[0],
    tangent = Math.abs(dot(first.normal, rotate(r, axis))) < Math.SQRT1_2;
  if (!tangent) return [first];
  const far = hits.reduce((a, b) =>
    norm(sub(a.pos, first.pos)) > norm(sub(b.pos, first.pos)) ? a : b,
  );
  return norm(sub(first.pos, far.pos)) > 1e-12 ? [first, far] : [first];
}
