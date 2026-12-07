// 三连杆平面臂（第三根是工具）的动力学与画法：笛卡尔阻抗、平转解耦几节共用
import { GRAY, GREEN, ORANGE, torqueArc } from "@/engine/draw";
import type { Color, Fig, Panel, Vec } from "@/engine/fig";
import { add, clamp, last, type Mat, matvec, mul, norm, sub, transpose } from "@/engine/math";
import { drawChain, fkN, jacN, L3 } from "./planar";
import { hand, sensor } from "./sensor";
import { spring } from "./slider";

/** 三根均匀细杆，无重力；初始姿态工具朝下 */
export const MASS: Vec = [1.0, 0.8, 0.5], Q_START: Vec = [1.3, -1.6, -1.2];

/** 关节空间质量矩阵：Σ mᵢ J_cᵢᵀ J_cᵢ + (mᵢLᵢ²/12) J_ωᵢᵀ J_ωᵢ */
function massMatrix(q: Vec): Mat {
  const pts = fkN(L3, q), M = [0, 1, 2].map(() => [0, 0, 0]);
  let a = 0;
  q.forEach((qi, i) => {
    a += qi;
    const c = add(pts[i], [0.5 * L3[i] * Math.cos(a), 0.5 * L3[i] * Math.sin(a)]);
    const Jc = [0, 1, 2].map((j) => (j <= i ? [-(c[1] - pts[j][1]), c[0] - pts[j][0]] : [0, 0]));
    const inertia = (MASS[i] * L3[i] ** 2) / 12;
    for (let r = 0; r < 3; r++) for (let s = 0; s < 3; s++) {
      M[r][s] += MASS[i] * (Jc[r][0] * Jc[s][0] + Jc[r][1] * Jc[s][1]) + (r <= i && s <= i ? inertia : 0);
    }
  });
  return M;
}

/** 科氏力 / 离心力：cᵢ = Σ (∂M_ij/∂q_k − ½ ∂M_jk/∂q_i) q̇_j q̇_k（∂M 用中心差分） */
function bias(q: Vec, qd: Vec): Vec {
  const eps = 1e-6;
  const dM = [0, 1, 2].map((k) => {
    const hi = massMatrix(q.map((v, j) => v + (j === k ? eps : 0))), lo = massMatrix(q.map((v, j) => v - (j === k ? eps : 0)));
    return hi.map((row, r) => row.map((v, s) => (v - lo[r][s]) / (2 * eps)));
  });
  return [0, 1, 2].map((i) => {
    let c = 0;
    for (let j = 0; j < 3; j++) for (let k = 0; k < 3; k++) c += (dM[k][i][j] - 0.5 * dM[i][j][k]) * qd[j] * qd[k];
    return c;
  });
}

/** 3×3 线性方程组（克拉默法则） */
function solve3(A: Mat, b: Vec): Vec {
  const det = (m: Mat) => m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
    + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  const d = det(A);
  return [0, 1, 2].map((k) => det(A.map((row, r) => row.map((v, c) => (c === k ? b[r] : v)))) / d);
}

/** 关节加速度：M(q) q̈ = τ − c(q, q̇) */
export const qddot = (q: Vec, qd: Vec, tau: Vec): Vec => solve3(massMatrix(q), sub(tau, bias(q, qd)));

/** 任务空间：工具尖位置 + 工具朝向 φ = q₁ + q₂ + q₃ */
export const pose = (q: Vec): Vec => [...last(fkN(L3, q)), q[0] + q[1] + q[2]];
export const taskJac = (q: Vec): Mat => [...jacN(L3, q), [1, 1, 1]];

/** a–b 秒之间为 1，前后各用 r 秒渐变 */
export const ramp = (a: number, b: number, r: number) => (t: number) => clamp((t - a) / r, 0, 1) * clamp((b - t) / r, 0, 1);

/** 一个面板：初始姿态虚影、工具尖轨迹、机械臂（工具橙色）、手腕上的力传感器、手推的箭头；ghost 是另一个姿态的残影 */
export function armPanel(fig: Fig, rect: Vec, frames: { q: Vec }[], k: number, force: Vec, color: Color, sensorAlpha: number, ghost?: Vec): [Panel, Vec[]] {
  const ax = fig.panel(rect, [-0.3, 1.25], [-0.2, 1.05]);
  drawChain(ax, L3, Q_START, { alpha: 0.2, base: false });
  if (ghost) drawChain(ax, L3, ghost, { alpha: 0.3, base: false, color });
  ax.line(frames.slice(0, k + 1).map((f) => last(fkN(L3, f.q))), { color, lw: 2 });
  const pts = drawChain(ax, L3, frames[k].q);
  ax.line([pts[2], pts[3]], { color: ORANGE, lw: 9, cap: "round" });
  ax.circle(pts[3], 0.04, { fc: "k" });
  sensor(ax, pts[2], frames[k].q.reduce((a, b) => a + b), sensorAlpha, 0.07);
  hand(ax, pts[3], force, "$F$");
  return [ax, pts];
}

const dir = (th: number): Vec => [Math.cos(th), Math.sin(th)];

/** 一圈半的平面螺旋扭簧：内端钉在 rest 的反方向，外端跟着 angle 方向的杆转 */
function torsionSpring(ax: Panel, c: Vec, rest: number, angle: number, color: Color, alpha: number, r0 = 0.07, r1 = 0.17) {
  const start = rest + Math.PI, sweep = 3 * Math.PI + angle - rest;
  ax.line(Array.from({ length: 81 }, (_, i) => add(c, mul(dir(start + (i / 80) * sweep), r0 + (i / 80) * (r1 - r0)))), { color, lw: 1.8, alpha });
}

/** p0 → p1 的弹簧，p1 那头留 0.13 的直杆，给末端的扭簧让位 */
function coil(ax: Panel, p0: Vec, p1: Vec, color: Color, alpha: number, a = 0.025, n = 5) {
  const L = norm(sub(p1, p0)), u = mul(sub(p1, p0), 1 / L), s0 = 0.03, s1 = L - 0.13;
  const at = (s: number, h = 0): Vec => add(p0, add(mul(u, s), mul([-u[1], u[0]], h)));
  const pts: Vec[] = [p0, at(s0)];
  for (let i = 0; i < 2 * n; i++) pts.push(at(s0 + ((i + 0.5) / (2 * n)) * (s1 - s0), i % 2 ? -a : a));
  pts.push(at(s1), p1);
  ax.line(pts, { color, lw: 1.6, alpha });
}

/** 关节阻抗：每个关节一根扭簧，不受力时停在 Q_START */
export function jointSprings(ax: Panel, q: Vec, color: Color, alpha: number) {
  const pts = fkN(L3, q);
  let a = 0;
  q.forEach((qi, i) => {
    torsionSpring(ax, pts[i], a + Q_START[i], a + qi, color, alpha);
    a += qi;
  });
}

/** 笛卡尔阻抗：末端水平、竖直各一根弹簧（另一头的滑块顺着导轨走，只管自己那个方向），再加一根管姿态的扭簧 */
export function tipSprings(ax: Panel, q: Vec, color: Color, alpha: number) {
  const [x, y, phi] = pose(q), [x0, y0, phi0] = pose(Q_START), rx = x0 - 0.34, ry = y0 - 0.29, s = 0.04;
  ax.line([[rx, y0 - 0.1], [rx, y0 + 0.1]], { color: GRAY, lw: 2, alpha });
  ax.line([[x0 - 0.2, ry], [x0 + 0.12, ry]], { color: GRAY, lw: 2, alpha });
  coil(ax, [rx, y], [x, y], color, alpha);
  coil(ax, [x, ry], [x, y], color, alpha);
  ax.rect(rx - s / 2, y - s / 2, s, s, { fc: "white", ec: color, lw: 2, alpha });
  ax.rect(x - s / 2, ry - s / 2, s, s, { fc: "white", ec: color, lw: 2, alpha });
  torsionSpring(ax, [x, y], phi0 + Math.PI, phi + Math.PI, color, alpha, 0.06, 0.15);
}

/** 参考位姿 x = (工具尖 x, y, 朝向 φ) 画成一根虚线工具 */
export function refTool(ax: Panel, x: Vec, color: Color, alpha: number) {
  ax.line([sub([x[0], x[1]], mul(dir(x[2]), L3[2])), [x[0], x[1]]], { color, lw: 6, ls: "--", cap: "round", alpha: 0.75 * alpha });
  ax.circle([x[0], x[1]], 0.03, { fc: color, alpha });
}

/** 末端挂弹簧的示意：参考位姿在工具尖右边 0.28、多转 0.45 rad；平动弹簧、扭簧（透明度 s）和 Jᵀ 分到各关节的力矩（透明度 j） */
export function poseSprings(ax: Panel, color: Color, label: string, a: number, s: number, j: number) {
  const pts = drawChain(ax, L3, Q_START, { alpha: a }), tip = pts[3], phi = Q_START[0] + Q_START[1] + Q_START[2];
  const ref: Vec = [tip[0] + 0.28, tip[1], phi + 0.45];
  ax.line([pts[2], tip], { color: ORANGE, lw: 9, cap: "round", alpha: a });
  refTool(ax, ref, color, a);
  ax.text(ref[0] + 0.06, ref[1] + 0.25, label, { size: 14, color, alpha: a });
  spring(ax, tip[0] + 0.04, ref[0] - 0.04, tip[1], 0.03, GREEN, s, 7);
  ax.text(tip[0] + 0.19, tip[1] - 0.16, "$K_{\\mathit{v}}$：只看位置差", { size: 14, color: GREEN, ha: "center", alpha: s });
  ax.line([tip, sub(tip, mul(dir(ref[2]), 0.4))], { color, lw: 1.5, ls: "--", alpha: s });
  ax.curvedArrow(sub(tip, mul(dir(phi), 0.3)), sub(tip, mul(dir(ref[2]), 0.3)), 0.25, GREEN, { lw: 2.5, ms: 12, alpha: s });
  ax.text(tip[0] - 0.08, tip[1] + 0.36, "$K_\\omega$：只看姿态差", { size: 14, color: GREEN, ha: "right", alpha: s });
  const tq = matvec(transpose(taskJac(Q_START)), [800 * 0.28, 0, 20 * 0.45]);
  pts.slice(0, 3).forEach((p, i) => torqueArc(ax, p, tq[i] < 0, GREEN, `$\\tau_${i + 1}$`, j, i ? [0, 0.3] : [-0.3, 0.1]));
}
