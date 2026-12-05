// 节点「关节空间质量矩阵 M(q)」的场景动画
import { BLUE, boxed, caption, fmt, GREEN, header, matrix, ORANGE, RED, torqueArc, txt } from "@/engine/draw";
import type { Fig, Vec } from "@/engine/fig";
import { add, clamp, deg, ease, fade, inv2, type Mat, matvec, mul, sub } from "@/engine/math";
import { arm2Canvas, bias2, comJacobians, drawArm2, mass2, Q0 } from "@/models/arm2";

/** 只给肩关节 1 N·m，从 Q0 静止出发（RK4，0.6 s） */
const MASS_TAU = [1, 0];

const MASS_SIM = (() => {
  const acc = (q: Vec, v: Vec) => matvec(inv2(mass2(q)), sub(MASS_TAU, bias2(q, v)));
  const out: { q: Vec; v: Vec; a: Vec }[] = [];
  let q = [...Q0], v = [0, 0];
  const dt = 0.002;
  for (let k = 0; k <= 300; k++) {
    out.push({ q: [...q], v: [...v], a: acc(q, v) });
    const f = (s: Vec) => [s.slice(2), acc(s.slice(0, 2), s.slice(2))].flat();
    const s0 = [...q, ...v];
    const k1 = f(s0), k2 = f(add(s0, mul(k1, dt / 2))), k3 = f(add(s0, mul(k2, dt / 2))), k4 = f(add(s0, mul(k3, dt)));
    const s1 = s0.map((x, i) => x + (dt / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
    q = s1.slice(0, 2);
    v = s1.slice(2);
  }
  return out;
})();

/** 2×2 质量矩阵，非对角元标红 */
function massMatrix(fig: Fig, x: number, y: number, M: Mat, alpha: number, rowh = 0.06, size = 19) {
  matrix(fig, x, y, [[fmt(M[0][0], 2), ""], ["", fmt(M[1][1], 2)]], 0.08, rowh, size, alpha);
  for (const [r, c] of [[0, 1], [1, 0]]) {
    txt(fig, x + (c + 0.5) * 0.08, y - (r + 0.5) * rowh, fmt(M[r][c], 2), size, alpha, RED, { ha: "center" });
  }
}

export function mass_intro(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "关节空间质量矩阵 $M(q)$：关节版的“质量”");
  const ax = arm2Canvas(fig);
  const u = clamp((t - 4.0) / 7.5, 0, 1);
  const index = Math.round(u * (MASS_SIM.length - 1));
  for (const mark of [0, 0.25, 0.5, 0.75]) {
    if (u > mark) drawArm2(ax, MASS_SIM[Math.round(mark * (MASS_SIM.length - 1))].q, 0.18, false, "#7f9fbf");
  }
  const [base, p1] = drawArm2(ax, MASS_SIM[index].q, 1, false);
  const start = MASS_SIM[0].a;
  const a = fade(t, 3.5);
  torqueArc(ax, base, false, RED, "$\\tau_1 = 1$ N·m", a, [-0.45, 0.05]);
  ax.text(p1[0] + 0.12, p1[1] - 0.05, "$\\tau_2 = 0$", { size: 18, color: "#888888", alpha: a });
  const b = fade(t, 5.5);
  torqueArc(ax, p1, start[1] < 0, BLUE, "$\\ddot q_2$", b, [-0.3, 0.2]);
  txt(fig, 0.58, 0.79, "一根杆、一个关节：$\\mathit{\\tau} = I\\,\\ddot{\\mathit{q}}$（$I$ 是一个数）", 18, fade(t, 0.5));
  txt(fig, 0.58, 0.70, "两连杆：只给肩关节力矩，$\\tau = [1,\\ 0]$ N·m", 18, fade(t, 3.5));
  txt(fig, 0.58, 0.635, "起步时：", 16, fade(t, 4.5), "#444444");
  txt(fig, 0.60, 0.575, `$\\ddot q_1 = ${fmt(start[0], 2)}$ rad/s²`, 20, fade(t, 4.5));
  txt(fig, 0.60, 0.51, `$\\ddot q_2 = ${fmt(start[1], 2)}$ rad/s²`, 20, b, BLUE);
  txt(fig, 0.80, 0.51, "← 没给力矩，也在加速！", 15, b, BLUE);
  txt(fig, 0.58, 0.42, "$\\tau = M(q)\\,\\ddot q$，起始姿态：", 20, fade(t, 12.0));
  txt(fig, 0.60, 0.31, "$M(q) =$", 20, fade(t, 12.5));
  massMatrix(fig, 0.69, 0.37, mass2(Q0), fade(t, 12.5));
  txt(fig, 0.58, 0.235, "非对角 $M_{12} \\neq 0$：一个关节的力矩会带动另一个关节", 15, fade(t, 13.5), RED);
  txt(fig, 0.58, 0.18, "（均匀细杆各 1 kg，$l_1$ = 1 m，$l_2$ = 0.8 m，无重力）", 13, fade(t, 13.5), "#666666");
  if (t < 3.5) {
    caption(fig, "一个关节时：力矩 = 转动惯量 × 角加速度，转动惯量 $I$ 只是一个数。", fade(t, 0.3));
  } else if (t < 12) {
    caption(fig, "两连杆：只给肩关节力矩（红），肘关节不给力矩。\n肘关节却往回甩（蓝）——而且角加速度比肩关节还大。");
  } else {
    caption(fig, "$\\tau = M(q)\\,\\ddot q$：$M$ 是 2×2 矩阵。非对角元把两个关节耦合在一起；\n" +
      "$M$ 还随姿态 $q$ 变化，所以写成 $M(q)$。");
  }
}

export function mass_formula(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "$M(q)$ 从哪来？从动能来");
  const ax = arm2Canvas(fig);
  const q = [Q0[0], Q0[1] + 1.5 * ease((t - 13.5) / 3.5)];
  const [, p1, p2] = drawArm2(ax, q, 1, false);
  const coms = [mul(p1, 0.5), add(p1, mul(sub(p2, p1), 0.5))];
  const a = fade(t, 4.0);
  coms.forEach((c, k) => {
    ax.circle(c, 0.04, { fc: ORANGE, alpha: a });
    ax.text(c[0] + (k ? 0.06 : -0.08), c[1] + (k ? 0.06 : 0.07), `$m_${k + 1},\\ I_${k + 1}$`,
      { size: 16, color: ORANGE, alpha: a, ha: k ? "left" : "right" });
  });
  const b = fade(t, 5.0) * (1 - fade(t, 12.5));
  const qd = [0.5, 0.6];
  comJacobians(q).forEach((Jc, k) => {
    const v = matvec(Jc, qd);
    ax.arrow(coms[k], mul(v, 0.45), GREEN, { lw: 2.5, ms: 16, alpha: b });
    const tip = add(coms[k], mul(v, 0.5));
    ax.text(tip[0], tip[1] + 0.05, `$v_{c${k + 1}}$`, { size: 18, color: GREEN, alpha: b, ha: "center" });
  });
  txt(fig, 0.58, 0.79, "动能（关节视角）：$E = \\frac{1}{2}\\,\\dot q^\\top M(q)\\,\\dot q$", 20, fade(t, 0.5));
  txt(fig, 0.60, 0.725, "像 $\\frac{1}{2} m \\mathit{v}^2$：$M$ 就是关节空间的“质量”", 15, fade(t, 1.5), "#444444");
  txt(fig, 0.58, 0.645, "每根连杆：$E_i = \\frac{1}{2} m_i\\,|v_{ci}|^2 + \\frac{1}{2} I_i\\,\\omega_i^2$", 19, fade(t, 4.0));
  txt(fig, 0.60, 0.58, "$v_{ci} = J_{ci}\\,\\dot q$，$\\ \\omega_i = J_{\\omega i}\\,\\dot q$（每根杆自己的雅可比）", 16,
    fade(t, 5.0), GREEN);
  boxed(fig, 0.59, 0.49, "$M(q) = \\sum_i \\left(m_i\\,J_{ci}^\\top J_{ci} + I_i\\,J_{\\omega i}^\\top J_{\\omega i}\\right)$", 19,
    BLUE, fade(t, 8.0));
  txt(fig, 0.60, 0.405, "对称、正定，只和姿态 $q$ 有关（与速度无关）", 16, fade(t, 9.5), "#444444");
  const c = fade(t, 12.5);
  txt(fig, 0.58, 0.305, `$q_2 = ${Math.round(deg(q[1]))}°$`, 18, c);
  txt(fig, 0.70, 0.305, "$M =$", 18, c);
  massMatrix(fig, 0.76, 0.355, mass2(q), c, 0.05, 17);
  txt(fig, 0.58, 0.215, "肘弯起来 → $M_{11}$ 变小：肩关节转起来更轻", 15, fade(t, 15.0), BLUE);
  txt(fig, 0.58, 0.17, "下一步：$\\Lambda = (J\\,M^{-1}J^\\top)^{-1}$，把 $M$ 搬到末端", 15, fade(t, 17.5), GREEN);
  if (t < 4) {
    caption(fig, "用关节速度写出整条手臂的动能，系数就是 $M(q)$——就像 $\\frac{1}{2}m\\mathit{v}^2$ 里的 $m$。", fade(t, 0.3));
  } else if (t < 12.5) {
    caption(fig, "每根连杆：质心平动动能 + 绕质心转动动能。质心速度 = 它自己的雅可比 × $\\dot q$（绿箭头）。\n" +
      "全部加起来、提出 $\\dot q$，中间剩下的就是 $M(q)$。");
  } else {
    caption(fig, "把肘关节弯起来：前臂离肩更近，$M_{11}$ 变小，肩关节转起来更轻。\n" +
      "下一步：把 $M$ 经过雅可比“搬”到末端，就得到末端质量矩阵 $\\Lambda$。");
  }
}
