// 数学小工具：缓动、角度、向量与小矩阵（数组表示，长度不限）
import type { Vec } from "./fig";

export type Mat = number[][];

export const clamp = (x: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, x));
/** 从 start 秒开始、dur 秒内由 0 渐变到 1 */
export const fade = (t: number, start: number, dur = 0.6) => clamp((t - start) / dur, 0, 1);
export const ease = (u: number) => 0.5 - 0.5 * Math.cos(Math.PI * clamp(u, 0, 1));
/** 最小加加速度插值 10u³ − 15u⁴ + 6u⁵ 及其对 u 的导数（u 超出 [0, 1] 时停在两端） */
export const minJerk = (u: number) => (u <= 0 ? 0 : u >= 1 ? 1 : u ** 3 * (10 - 15 * u + 6 * u * u));
export const minJerkRate = (u: number) => (u <= 0 || u >= 1 ? 0 : 30 * u * u * (1 - u) ** 2);
export const deg = (r: number) => (r * 180) / Math.PI;
export const rad = (d: number) => (d * Math.PI) / 180;
export const linspace = (a: number, b: number, n: number): number[] => Array.from({ length: n }, (_, k) => a + ((b - a) * k) / (n - 1));
export const last = <T>(arr: readonly T[]): T => arr[arr.length - 1];

export const add = (a: Vec, b: Vec): Vec => a.map((v, k) => v + b[k]);
export const sub = (a: Vec, b: Vec): Vec => a.map((v, k) => v - b[k]);
export const mul = (a: Vec, s: number): Vec => a.map((v) => v * s);
export const dot = (a: Vec, b: Vec) => a.reduce((s, v, k) => s + v * b[k], 0);
export const norm = (a: Vec) => Math.hypot(...a);
export const unit = (a: Vec) => mul(a, 1 / norm(a));
export const matvec = (M: Mat, v: Vec): Vec => M.map((row) => dot(row, v));
export const transpose = (M: Mat): Mat => M[0].map((_, j) => M.map((row) => row[j]));
export const matmul = (A: Mat, B: Mat): Mat => A.map((row) => B[0].map((_, j) => row.reduce((s, v, k) => s + v * B[k][j], 0)));
export const col = (M: Mat, j: number): Vec => M.map((row) => row[j]);

export function inv2(M: Mat): Mat {
  const [[a, b], [c, d]] = M;
  const det = a * d - b * c;
  return [[d / det, -b / det], [-c / det, a / det]];
}

/** 2×2 对称矩阵的特征值（升序） */
export function eig2sym(M: Mat): [number, number] {
  const [[a, b], [, d]] = M;
  const m = (a + d) / 2, r = Math.hypot((a - d) / 2, b);
  return [m - r, m + r];
}

/** 用四阶龙格—库塔（步长 h）从 x0 积分 x' = f(x) 到 T 秒，每 dt 秒记一个状态 */
export function simulate(f: (x: Vec) => Vec, x0: Vec, T: number, dt: number, h = 1e-3): Vec[] {
  const every = Math.round(dt / h), out: Vec[] = [];
  let x = x0;
  for (let n = 0; n <= Math.round(T / h); n++) {
    if (n % every === 0) out.push(x);
    const k1 = f(x), k2 = f(add(x, mul(k1, h / 2))), k3 = f(add(x, mul(k2, h / 2))), k4 = f(add(x, mul(k3, h)));
    x = x.map((v, i) => v + (h / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
  }
  return out;
}

/** 关键帧动画：keys = [[时刻, 值], …]（时刻递增），相邻关键帧之间缓动插值 */
export function track(t: number, keys: [number, Vec][]): Vec {
  for (let k = 1; k < keys.length; k++) {
    const [t1, v1] = keys[k];
    if (t < t1) {
      const [t0, v0] = keys[k - 1];
      return add(v0, mul(sub(v1, v0), ease((t - t0) / (t1 - t0))));
    }
  }
  return last(keys)[1];
}

/** 第一个 ≥ value 的下标（同 np.searchsorted） */
export function searchsorted(arr: number[], value: number): number {
  let lo = 0, hi = arr.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (arr[mid] < value) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}
