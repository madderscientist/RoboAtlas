// N 连杆平面臂：正运动学、雅可比、画法，以及数值 IK 的一步（伪逆 / 阻尼最小二乘 / 零空间）
import { GRAY, ORANGE } from "@/engine/draw";
import type { Color, Panel, Vec } from "@/engine/fig";
import { add, dot, inv2, last, type Mat, matmul, matvec, mul, sub, transpose, unit } from "@/engine/math";

/** IK 章节用的三连杆 */
export const L3: Vec = [0.8, 0.6, 0.45];

/** 正运动学：[基座, 关节 2, …, 末端] */
export function fkN(L: Vec, q: Vec): Vec[] {
  const pts: Vec[] = [[0, 0]];
  let angle = 0;
  q.forEach((qi, i) => {
    angle += qi;
    pts.push(add(pts[i], [L[i] * Math.cos(angle), L[i] * Math.sin(angle)]));
  });
  return pts;
}

export const tipN = (L: Vec, q: Vec): Vec => last(fkN(L, q));

/** 2×n 位置雅可比：第 j 列 = 关节 j 到末端的连线转 90° */
export function jacN(L: Vec, q: Vec): Mat {
  const pts = fkN(L, q), tip = last(pts);
  return transpose(q.map((_, j) => {
    const d = sub(tip, pts[j]);
    return [-d[1], d[0]];
  }));
}

/** J⁺ = Jᵀ(JJᵀ + λ²I)⁻¹：λ = 0 时是最小范数伪逆，λ > 0 时是阻尼最小二乘（J 为 2×n） */
export function pinv(J: Mat, lam = 0): Mat {
  const A = matmul(J, transpose(J));
  A[0][0] += lam * lam;
  A[1][1] += lam * lam;
  return matmul(transpose(J), inv2(A));
}

/** 一步 IK：q + J⁺e + (I − J⁺J)·dq0（dq0 为零空间里想要的关节运动） */
export function ikStep(L: Vec, q: Vec, target: Vec, lam: number, dq0?: Vec): Vec {
  const J = jacN(L, q), Jp = pinv(J, lam);
  let dq = matvec(Jp, sub(target, tipN(L, q)));
  if (dq0) dq = add(dq, sub(dq0, matvec(Jp, matvec(J, dq0))));
  return add(q, dq);
}

/** 三连杆 2×3 雅可比的零空间方向（两行的叉积，单位向量） */
export function nullDir(L: Vec, q: Vec): Vec {
  const [[a, b, c], [d, e, f]] = jacN(L, q);
  return unit([b * f - c * e, c * d - a * f, a * e - b * d]);
}

/** 末端固定，从 q0 沿零空间往两边各走 steps 步：[-steps, …, 0 (= q0), …, +steps] */
export function selfMotion(L: Vec, q0: Vec, steps: number, h: number): Vec[] {
  const fixed = tipN(L, q0);
  const walk = (sign: number) => {
    const out: Vec[] = [];
    let q = q0, prev = mul(nullDir(L, q0), sign);
    for (let k = 0; k < steps; k++) {
      let n = nullDir(L, q);
      if (dot(n, prev) < 0) n = mul(n, -1);
      prev = n;
      q = ikStep(L, add(q, mul(n, h)), fixed, 0);
      out.push(q);
    }
    return out;
  };
  return [...walk(-1).reverse(), q0, ...walk(1)];
}

interface ChainOpts { alpha?: number; color?: Color; lw?: number; base?: boolean }

/** 基座：原点下方的三角形 */
export const drawBase = (ax: Panel, alpha = 1) => ax.polygon([[-0.13, -0.11], [0.13, -0.11], [0, 0]], { fc: "#bbbbbb", ec: "#888888", alpha });

/** 绕原点转动的单根杆（长 1） */
export function drawRod(ax: Panel, th: number, color: Color, alpha = 1) {
  ax.line([[0, 0], [Math.cos(th), Math.sin(th)]], { color, lw: 8, cap: "round", alpha });
  ax.circle([0, 0], 0.06, { fc: "white", ec: color, lw: 2.5, alpha });
}

/** 画 N 连杆（base = false 时不画基座，用于残影） */
export function drawChain(ax: Panel, L: Vec, q: Vec, o: ChainOpts = {}): Vec[] {
  const pts = fkN(L, q), alpha = o.alpha ?? 1, color = o.color ?? GRAY;
  if (o.base ?? true) drawBase(ax, alpha);
  ax.line(pts, { color, lw: o.lw ?? 9, cap: "round", alpha });
  for (const p of pts.slice(0, -1)) ax.circle(p, 0.055, { fc: "white", ec: color, lw: 2.5, alpha });
  ax.circle(last(pts), 0.045, { fc: "k", alpha });
  return pts;
}

/** 目标点：橙色十字 */
export function target(ax: Panel, p: Vec, alpha = 1, color: Color = ORANGE) {
  const r = 0.07;
  ax.line([[p[0] - r, p[1]], [p[0] + r, p[1]]], { color, lw: 2.5, alpha });
  ax.line([[p[0], p[1] - r], [p[0], p[1] + r]], { color, lw: 2.5, alpha });
  ax.circle(p, 0.045, { fc: null, ec: color, lw: 2, alpha });
}
