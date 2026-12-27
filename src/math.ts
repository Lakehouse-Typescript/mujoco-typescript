/** Vectors are in world coordinates unless a local frame is specified. */
export type Vec3 = [number, number, number];
export type Quat = [number, number, number, number];
export type Numbers = ArrayLike<number>;
export const zero = (): Vec3 => [0, 0, 0];
export const identity = (): Quat => [1, 0, 0, 0];
export const basis: Vec3[] = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];
export const vec = (v: Numbers, i = 0): Vec3 => [v[i], v[i + 1], v[i + 2]];
export const quat = (v: Numbers, i = 0): Quat => [
  v[i],
  v[i + 1],
  v[i + 2],
  v[i + 3],
];
export const add = (a: Numbers, b: Numbers): Vec3 => [
  a[0] + b[0],
  a[1] + b[1],
  a[2] + b[2],
];
export const sub = (a: Numbers, b: Numbers): Vec3 => [
  a[0] - b[0],
  a[1] - b[1],
  a[2] - b[2],
];
export const scale = (a: Numbers, k: number): Vec3 => [
  a[0] * k,
  a[1] * k,
  a[2] * k,
];
export const dot = (a: Numbers, b: Numbers) =>
  a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a: Numbers, b: Numbers): Vec3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
export const norm = (a: Numbers) => Math.sqrt(dot(a, a));
export function unit(v: Numbers): Vec3 {
  const n = norm(v);
  if (!(n > 1e-15)) throw new RangeError("Expected a nonzero vector");
  return scale(v, 1 / n);
}
export function normalize(q: Numbers): Quat {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  if (n < 1e-15) return identity();
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}
export const conjugate = (q: Numbers): Quat => [q[0], -q[1], -q[2], -q[3]];
export function mulQuat(a: Numbers, b: Numbers): Quat {
  const [w, x, y, z] = quat(a),
    [p, i, j, k] = quat(b);
  return [
    w * p - x * i - y * j - z * k,
    w * i + x * p + y * k - z * j,
    w * j - x * k + y * p + z * i,
    w * k + x * j - y * i + z * p,
  ];
}
export function rotate(q: Numbers, v: Numbers): Vec3 {
  const u = vec(q, 1),
    t = scale(cross(u, v), 2);
  return add(add(v, scale(t, q[0])), cross(u, t));
}
export function axisAngle(axis: Numbers, angle: number): Quat {
  return [Math.cos(angle / 2), ...scale(axis, Math.sin(angle / 2))];
}
export function expMap(v: Numbers, dt = 1): Quat {
  const theta = norm(v) * dt;
  const k =
    Math.abs(theta) < 1e-8
      ? dt * (0.5 - (theta * theta) / 48)
      : (dt * Math.sin(theta / 2)) / theta;
  return [Math.cos(theta / 2), ...scale(v, k)];
}
export function logMap(q: Numbers): Vec3 {
  const u = vec(q, 1),
    n = norm(u);
  if (!n) return zero();
  const angle = 2 * Math.atan2(n, q[0]);
  return scale(u, (angle > Math.PI ? angle - 2 * Math.PI : angle) / n);
}
export function quatToMat(q: Numbers): number[] {
  const [w, x, y, z] = quat(q);
  return [
    1 - 2 * (y * y + z * z),
    2 * (x * y - z * w),
    2 * (x * z + y * w),
    2 * (x * y + z * w),
    1 - 2 * (x * x + z * z),
    2 * (y * z - x * w),
    2 * (x * z - y * w),
    2 * (y * z + x * w),
    1 - 2 * (x * x + y * y),
  ];
}
export function matToQuat(m: Numbers): Quat {
  const t = m[0] + m[4] + m[8];
  if (t > 0) return normalize([1 + t, m[7] - m[5], m[2] - m[6], m[3] - m[1]]);
  const i = m[0] > m[4] ? (m[0] > m[8] ? 0 : 2) : m[4] > m[8] ? 1 : 2,
    j = (i + 1) % 3,
    k = (i + 2) % 3;
  const q = identity();
  q[0] = m[k * 3 + j] - m[j * 3 + k];
  q[i + 1] = 1 + m[3 * i + i] - m[3 * j + j] - m[3 * k + k];
  q[j + 1] = m[3 * i + j] + m[3 * j + i];
  q[k + 1] = m[3 * i + k] + m[3 * k + i];
  return normalize(q);
}
export function alignZ(v: Numbers): Quat {
  const z = unit(v),
    axis: Vec3 = [-z[1], z[0], 0];
  if (norm(axis) < 1e-14) return z[2] < 0 ? [0, 1, 0, 0] : identity();
  return axisAngle(unit(axis), Math.atan2(norm(axis), z[2]));
}
export const col = (m: Numbers, j: number): Vec3 => [m[j], m[3 + j], m[6 + j]];
export const matVec = (m: Numbers, x: Numbers): Vec3 => [
  dot(m, x),
  dot(vec(m, 3), x),
  dot(vec(m, 6), x),
];
export function diagonalTensor(diag: Numbers, q: Numbers): number[] {
  const r = quatToMat(q),
    a = Array(9).fill(0);
  for (let i = 0; i < 3; i++)
    for (let j = 0; j < 3; j++)
      for (let k = 0; k < 3; k++)
        a[3 * i + j] += r[3 * i + k] * diag[k] * r[3 * j + k];
  return a;
}
export function inner(x: Numbers, y: Numbers) {
  let sum = 0;
  for (let i = 0; i < x.length; i++) sum += x[i] * y[i];
  return sum;
}
export function clamp(x: number, min: number, max: number) {
  return Math.min(max, Math.max(min, x));
}
export function checkVector(x: Numbers, n: number, label: string) {
  if (x.length !== n)
    throw new RangeError(
      `${label} requires ${n} numbers, received ${x.length}`,
    );
  for (let i = 0; i < n; i++)
    if (!Number.isFinite(x[i]))
      throw new RangeError(`${label}[${i}] must be finite`);
}
export function count(n: number, label = "steps") {
  if (!Number.isSafeInteger(n) || n < 0)
    throw new RangeError(`${label} must be a nonnegative integer`);
  return n;
}

// Row-major lower Cholesky factor. The same factor solves every right hand side for a pose.
export function factor(matrix: Float64Array, n: number) {
  const l = matrix.slice();
  for (let i = 0; i < n; i++)
    for (let j = 0; j <= i; j++) {
      let v = l[i * n + j];
      for (let k = 0; k < j; k++) v -= l[i * n + k] * l[j * n + k];
      if (i === j && !(v > 0))
        throw new RangeError(`Singular inertia at degree of freedom ${i}`);
      l[i * n + j] = i === j ? Math.sqrt(v) : v / l[j * n + j];
    }
  return l;
}
export function solve(l: Numbers, rhs: Numbers) {
  const x = Float64Array.from(rhs),
    n = x.length;
  for (let i = 0; i < n; i++) {
    for (let j = 0; j < i; j++) x[i] -= l[i * n + j] * x[j];
    x[i] /= l[i * n + i];
  }
  for (let i = n - 1; i >= 0; i--) {
    for (let j = i + 1; j < n; j++) x[i] -= l[j * n + i] * x[j];
    x[i] /= l[i * n + i];
  }
  return x;
}

// Implicit velocity integration adds a nonsymmetric bias derivative to the mass matrix.
// Eliminate with partial pivoting in the temporary step matrix.
export function solveGeneral(a: Float64Array, b: Float64Array) {
  const n = b.length;
  for (let j = 0; j < n; j++) {
    let p = j;
    for (let i = j + 1; i < n; i++)
      if (Math.abs(a[i * n + j]) > Math.abs(a[p * n + j])) p = i;
    if (!a[p * n + j]) throw new RangeError("Singular implicit step matrix");
    if (p !== j) {
      for (let k = j; k < n; k++)
        [a[j * n + k], a[p * n + k]] = [a[p * n + k], a[j * n + k]];
      [b[j], b[p]] = [b[p], b[j]];
    }
    for (let i = j + 1; i < n; i++) {
      const ratio = a[i * n + j] / a[j * n + j];
      for (let k = j + 1; k < n; k++) a[i * n + k] -= ratio * a[j * n + k];
      b[i] -= ratio * b[j];
    }
  }
  for (let j = n - 1; j >= 0; j--) {
    for (let i = j + 1; i < n; i++) b[j] -= a[j * n + i] * b[i];
    b[j] /= a[j * n + j];
  }
  return b;
}
