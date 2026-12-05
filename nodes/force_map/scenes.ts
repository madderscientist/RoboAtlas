// 节点「力的映射：τ = JᵀF，以及为什么是转置」的场景动画
import { BLUE, boxed, caption, fmt, GREEN, header, RED, torqueArc, txt } from "@/engine/draw";
import type { Fig } from "@/engine/fig";
import { add, col, fade, matvec, mul, transpose, unit } from "@/engine/math";
import { arm2Canvas, drawArm2, jac2, Q0, wall } from "@/models/arm2";

const FORCE_N = 10.0;

export function force(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "末端要推出力 $F$，每个关节该出多大力矩 $\\tau$？");
  const ax = arm2Canvas(fig);
  const [base, p1, p2] = drawArm2(ax, Q0, 1, false);
  wall(ax, p2);
  ax.arrow(p2, [0.45, 0], GREEN, { lw: 4, alpha: fade(t, 0.3), ms: 24 });
  ax.text(p2[0] + 0.2, p2[1] + 0.09, "$F$", { color: GREEN, size: 24, alpha: fade(t, 0.3) });
  const J = jac2(Q0);
  const tau = matvec(transpose(J), [FORCE_N, 0]);
  const a2 = fade(t, 10.0);
  if (a2 > 0) {
    for (const [c, color] of [[0, RED], [1, BLUE]] as const) {
      const v = mul(col(J, c), 0.38);
      ax.arrow(p2, v, color, { alpha: a2 });
      const u = unit(v);
      const proj = mul(u, 0.45 * u[0]);
      ax.line([[p2[0] + 0.45, p2[1]], add(p2, proj)], { ls: ":", color, lw: 2, alpha: a2 });
      ax.line([p2, add(p2, proj)], { color, lw: 6, alpha: 0.35 * a2 });
    }
    torqueArc(ax, base, tau[0] < 0, RED, "$\\tau_1$", a2);
    torqueArc(ax, p1, tau[1] < 0, BLUE, "$\\tau_2$", a2, [-0.28, 0.22]);
  }
  txt(fig, 0.58, 0.78, "功率守恒：关节输入功率 = 末端输出功率", 19, fade(t, 2.0));
  txt(fig, 0.60, 0.70, "$\\tau^\\top\\dot q \\;=\\; F^\\top\\dot p$", 24, fade(t, 3.5));
  txt(fig, 0.60, 0.625, "$\\qquad\\ \\;=\\; F^\\top J\\,\\dot q$", 24, fade(t, 5.0));
  ["$\\tau$：关节力矩（N·m）", "$\\dot q$：关节角速度", "$F$：末端力（N）", "$\\dot p$：末端速度"].forEach((line, k) => {
    txt(fig, 0.80, 0.735 - 0.05 * k, line, 13, fade(t, 3.5), "#444444");
  });
  txt(fig, 0.58, 0.48, "对任意 $\\dot q$ 都成立  $\\Rightarrow$", 19, fade(t, 6.5));
  boxed(fig, 0.80, 0.48, "$\\tau = J^\\top F$", 30, GREEN, fade(t, 7.5));
  txt(fig, 0.58, 0.355, `$\\tau_1 = J_1\\cdot F = ${fmt(tau[0])}$ N·m`, 21, a2, RED);
  txt(fig, 0.58, 0.28, `$\\tau_2 = J_2\\cdot F = ${fmt(tau[1])}$ N·m`, 21, a2, BLUE);
  txt(fig, 0.58, 0.21, `（$F$ = ${FORCE_N} N 水平向右，$l_1$ = 1 m，$l_2$ = 0.8 m；负号 = 顺时针）`, 13, a2, "#666666");
  if (t < 10) {
    caption(fig, "推墙时末端不动，但每个关节的电机都得使劲。\n" +
      "$\\tau$（tau）= 关节力矩，就是每个关节电机输出的扭矩。用“功率守恒”一步就能算出来。", fade(t, 0.3));
  } else {
    caption(fig, "每个关节的力矩 = 它那一列（红/蓝箭头）与 $F$ 的点积：\n" +
      "$F$ 越顺着这个关节能推动的方向，这个关节就越要出力。");
  }
}

export function why_transpose(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "为什么是转置，而不是逆？");
  const ax = arm2Canvas(fig);
  const [base, p1, p2] = drawArm2(ax, Q0, 1, false);
  wall(ax, p2);
  ax.arrow(p2, [0.45, 0], GREEN, { lw: 4, ms: 24 });
  const tau = matvec(transpose(jac2(Q0)), [FORCE_N, 0]);
  torqueArc(ax, base, tau[0] < 0, RED, "$\\tau_1$", fade(t, 0.8));
  torqueArc(ax, p1, tau[1] < 0, BLUE, "$\\tau_2$", fade(t, 0.8), [-0.28, 0.22]);
  txt(fig, 0.58, 0.78, "速度  关节 → 末端：", 19, fade(t, 0.5));
  txt(fig, 0.79, 0.78, "$\\dot p = J\\,\\dot q$", 23, fade(t, 0.5));
  txt(fig, 0.58, 0.70, "速度  末端 → 关节：", 19, fade(t, 1.5));
  txt(fig, 0.79, 0.70, "$\\dot q = J^{-1}\\dot p$", 23, fade(t, 1.5));
  txt(fig, 0.58, 0.62, "力    末端 → 关节：", 19, fade(t, 2.5), GREEN);
  txt(fig, 0.79, 0.62, "$\\tau = J^\\top F$", 23, fade(t, 2.5), GREEN);
  txt(fig, 0.58, 0.51, "① 由功率守恒推出：静止平衡时严格成立", 18, fade(t, 4.5));
  txt(fig, 0.58, 0.435, "② $J^{-1}F$ 连单位都不对（不是 N·m）", 18, fade(t, 6.0));
  txt(fig, 0.58, 0.36, "③ 只用几何，不需要质量；接近奇异也不会爆", 18, fade(t, 7.5));
  txt(fig, 0.58, 0.25, "阻抗控制：$\\tau = J^\\top(K\\,e - D\\,\\dot p)$", 21, fade(t, 9.0));
  txt(fig, 0.60, 0.185, "→ 末端像一根弹簧，静止时一点不差", 17, fade(t, 9.5), "#444444");
  if (t < 4.5) {
    caption(fig, "速度从关节到末端乘 $J$；反过来由末端速度求关节速度，才用 $J$ 的逆。\n" +
      "力的方向正好相反（从末端到关节），用的是转置。", fade(t, 0.3));
  } else {
    caption(fig, "所以笛卡尔阻抗控制用 $J^\\top$：只靠几何，就能让末端在静止时像一根精确的弹簧。");
  }
}
