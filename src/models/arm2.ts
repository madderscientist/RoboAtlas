// 两连杆平面臂（均匀细杆各 1 kg，无重力）：运动学、动力学与画法
import { GRAY } from "@/engine/draw";
import type { Color, Fig, Panel, Vec } from "@/engine/fig";
import { add, deg, type Mat, mul, unit } from "@/engine/math";

const { sin, cos } = Math;

export const L1 = 1.0, L2 = 0.8;

/** 各场景共用的姿态 */
export const Q0: Vec = [0.55, 1.0];

/** 正运动学：[基座, 肘, 末端] */
export function fk2(q: Vec): Vec[] {
  const p1 = [L1 * cos(q[0]), L1 * sin(q[0])];
  return [[0, 0], p1, add(p1, [L2 * cos(q[0] + q[1]), L2 * sin(q[0] + q[1])])];
}

export function jac2(q: Vec): Mat {
  const s1 = sin(q[0]), c1 = cos(q[0]), s12 = sin(q[0] + q[1]), c12 = cos(q[0] + q[1]);
  return [[-L1 * s1 - L2 * s12, -L2 * s12], [L1 * c1 + L2 * c12, L2 * c12]];
}

/** J 对时间的导数（v 为关节速度） */
export function jdot2(q: Vec, v: Vec): Mat {
  const s1 = sin(q[0]), c1 = cos(q[0]), s12 = sin(q[0] + q[1]), c12 = cos(q[0] + q[1]), w = v[0] + v[1];
  return [[-L1 * c1 * v[0] - L2 * c12 * w, -L2 * c12 * w], [-L1 * s1 * v[0] - L2 * s12 * w, -L2 * s12 * w]];
}

/** 解析 IK（余弦定理）：elbow = +1 取 q2 > 0 的解，-1 取 q2 < 0 的解；够不着时返回 null */
export function ik2(p: Vec, elbow: 1 | -1 = 1): Vec | null {
  const c2 = (p[0] ** 2 + p[1] ** 2 - L1 ** 2 - L2 ** 2) / (2 * L1 * L2);
  if (Math.abs(c2) > 1) return null;
  const q2 = elbow * Math.acos(c2);
  return [Math.atan2(p[1], p[0]) - Math.atan2(L2 * sin(q2), L1 + L2 * cos(q2)), q2];
}

/** 两连杆（均匀细杆，各 1 kg）的关节空间质量矩阵 */
export function mass2(q: Vec): Mat {
  const lc1 = L1 / 2, lc2 = L2 / 2, i1 = L1 ** 2 / 12, i2 = L2 ** 2 / 12, c2 = cos(q[1]);
  const m11 = i1 + i2 + lc1 ** 2 + L1 ** 2 + lc2 ** 2 + 2 * L1 * lc2 * c2;
  const m12 = i2 + lc2 ** 2 + L1 * lc2 * c2;
  return [[m11, m12], [m12, i2 + lc2 ** 2]];
}

/** 科氏力/离心力（无重力） */
export function bias2(q: Vec, v: Vec): Vec {
  const k = L1 * (L2 / 2) * sin(q[1]);
  return [-k * (2 * v[0] * v[1] + v[1] ** 2), k * v[0] ** 2];
}

/** 两根连杆质心速度的雅可比 [J_c1, J_c2] */
export function comJacobians(q: Vec): Mat[] {
  const s1 = sin(q[0]), c1 = cos(q[0]), s12 = sin(q[0] + q[1]), c12 = cos(q[0] + q[1]);
  const lc1 = L1 / 2, lc2 = L2 / 2;
  return [[[-lc1 * s1, 0], [lc1 * c1, 0]], [[-L1 * s1 - lc2 * s12, -lc2 * s12], [L1 * c1 + lc2 * c12, lc2 * c12]]];
}

export function drawArm2(ax: Panel, q: Vec, alpha = 1, angles = true, color: Color = GRAY): Vec[] {
  const [base, p1, p2] = fk2(q);
  ax.polygon([[-0.13, -0.11], [0.13, -0.11], [0, 0]], { fc: "#bbbbbb", ec: "#888888", alpha });
  ax.line([base, p1, p2], { color, lw: 9, cap: "round", alpha });
  for (const p of [base, p1]) ax.circle(p, 0.055, { fc: "white", ec: color, lw: 2.5, alpha });
  ax.circle(p2, 0.045, { fc: "k", alpha });
  if (angles) {
    ax.arc(base, 0.5, 0.5, 0, deg(q[0]), { color: "#999999", lw: 1.5 });
    ax.text(0.33 * cos(q[0] / 2), 0.33 * sin(q[0] / 2), "$q_1$", { size: 20, ha: "center", va: "center" });
    const ext = add(p1, mul(unit(p1), 0.35));
    ax.line([p1, ext], { ls: ":", color: "#999999", lw: 1.5 });
    ax.arc(p1, 0.4, 0.4, deg(q[0]), deg(q[0] + q[1]), { color: "#999999", lw: 1.5 });
    const mid = q[0] + q[1] / 2;
    ax.text(p1[0] + 0.3 * cos(mid), p1[1] + 0.3 * sin(mid), "$q_2$", { size: 20, ha: "center", va: "center" });
    ax.text(p2[0] + 0.07, p2[1] + 0.08, "末端 $p$", { size: 18 });
  }
  return [base, p1, p2];
}

/** 左半边画两连杆的标准画布 */
export const arm2Canvas = (fig: Fig) => fig.panel([0.02, 0.15, 0.53, 0.70], [-0.5, 1.9], [-0.25, 1.85]);

export function wall(ax: Panel, p2: Vec) {
  ax.rect(p2[0] + 0.05, p2[1] - 0.45, 0.08, 0.9, { fc: "#dddddd", ec: "#999999", lw: 1, hatch: true });
}
