// 节点「末端质量矩阵 Λ」的场景动画
import { caption, fmt, GRAY, GREEN, header, matrix, ORANGE, RED, txt } from "@/engine/draw";
import type { Fig, Panel } from "@/engine/fig";
import { add, clamp, deg, dot, eig2sym, fade, inv2, linspace, matmul, matvec, mul, sub, transpose, unit } from "@/engine/math";
import { arm2Canvas, drawArm2, jac2, mass2, Q0 } from "@/models/arm2";

const { sin, cos, PI } = Math;

export function lambda_intro(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "末端质量矩阵 $\\Lambda$ 是什么？");
  const ax = arm2Canvas(fig);
  const [, , p2] = drawArm2(ax, Q0, 1, false);
  const J = jac2(Q0);
  const lamInv = matmul(matmul(J, inv2(mass2(Q0))), transpose(J));
  const [small, big] = eig2sym(lamInv);
  const light = 1 / big, heavy = 1 / small;
  const scale = 0.25;
  const phi = PI / 4 + 2 * PI * clamp((t - 4.0) / 10.0, 0, 1);
  const u = [cos(phi), sin(phi)];
  const acc = matvec(lamInv, u);
  const shown = fade(t, 4.0);
  if (shown > 0) {
    ax.line(linspace(PI / 4, phi, 100).map((s) => add(p2, mul(matvec(lamInv, [cos(s), sin(s)]), scale))),
      { ls: ":", color: GREEN, lw: 2, alpha: shown });
    ax.line([sub(p2, mul(u, 0.5)), add(p2, mul(u, 0.5))], { ls: "--", color: RED, lw: 1, alpha: 0.5 * shown });
    ax.arrow(p2, mul(u, 0.35), RED, { lw: 3, alpha: shown });
    ax.arrow(p2, mul(acc, scale), GREEN, { lw: 3, alpha: shown });
    const fl = add(p2, mul(u, 0.45));
    ax.text(fl[0], fl[1], "$F$", { color: RED, size: 20, alpha: shown, ha: "center", va: "center" });
    const tip = add(add(p2, mul(acc, scale)), mul(unit(acc), 0.1));
    ax.text(tip[0], tip[1], "$a$", { color: GREEN, size: 20, alpha: shown, ha: "center", va: "center" });
  }
  txt(fig, 0.58, 0.78, "推一个箱子：$F = m\\,a$（$m$ 是一个数）", 19, fade(t, 0.5));
  txt(fig, 0.58, 0.70, "推机械臂末端：$F = \\Lambda\\,a$（$\\Lambda$ 是一个矩阵）", 19, fade(t, 1.5));
  txt(fig, 0.60, 0.62, "$\\Lambda = (J\\,M^{-1}J^\\top)^{-1}$", 22, fade(t, 2.5));
  txt(fig, 0.60, 0.555, "各连杆的质量 $M$，经过雅可比“搬”到末端", 14, fade(t, 2.5), "#666666");
  txt(fig, 0.58, 0.465, "同样 1 N 的力（红）沿不同方向推：", 16, fade(t, 4.0));
  txt(fig, 0.60, 0.40, `感到的质量  ${fmt(1 / dot(u, acc), 2)} kg`, 19, shown);
  const deviation = deg(Math.atan2(u[0] * acc[1] - u[1] * acc[0], dot(u, acc)));
  txt(fig, 0.60, 0.335, `加速度偏离力的方向  ${fmt(deviation, 0, true)}°`, 19, shown, GREEN);
  txt(fig, 0.58, 0.25, "6 维时还有转动：非对角元让纯力带出转动", 15, fade(t, 15.0), RED);
  txt(fig, 0.58, 0.195, "（见「力 ≠ 运动」：棍子和机械臂都是这样）", 13, fade(t, 15.0), "#666666");
  if (t < 4) {
    caption(fig, "一维时推箱子：力 = 质量 × 加速度。机械臂末端也满足同样的关系，\n" +
      "只是“质量”变成了一个矩阵 $\\Lambda$，叫作末端质量矩阵（也叫操作空间惯量）。", fade(t, 0.3));
  } else if (t < 15) {
    caption(fig, `同样 1 N 的力沿不同方向推末端：有的方向“轻”（${fmt(light, 2)} kg），有的方向“重”（${fmt(heavy, 1)} kg），\n` +
      "而且加速度（绿）不一定沿着力（红）的方向——这就是“质量是一个矩阵”的意思。");
  } else {
    caption(fig, "$\\Lambda$ 由各连杆的质量和雅可比算出来，并随姿态变化。在 6 维（平移 + 转动）里，\n" +
      "它的非对角元把“推”和“转”耦合在一起：纯力也会带出转动。");
  }
}

/** 棍子的变量示意图：底部 x_T、倾角 θ、质心距 c */
function stickDiagram(ax: Panel, a: number) {
  ax.line([[0, 0], [0, 1.2]], { color: GRAY, lw: 10, alpha: a, cap: "round" });
  const th = 0.35;
  ax.line([[0, 0], [-1.2 * sin(th), 1.2 * cos(th)]], { ls: "--", color: "#7f9fbf", lw: 3, alpha: a });
  ax.arc([0, 0], 0.8, 0.8, 90, 90 + deg(th), { color: "#666666", lw: 1.5, alpha: a });
  ax.text(-0.09, 0.47, "$\\theta$", { size: 18, ha: "center", alpha: a });
  ax.circle([0, 0.6], 0.045, { fc: ORANGE, alpha: a });
  ax.text(0.09, 0.70, "质心 $C$：$m,\\ I_C$", { size: 14, alpha: a });
  ax.circle([0, 0], 0.04, { fc: "k", alpha: a });
  ax.text(0.08, -0.06, "底部 $T$", { size: 14, alpha: a });
  ax.dblArrow([0.16, 0.0], [0.16, 0.6], "#666666", { lw: 1.5, alpha: a });
  ax.text(0.22, 0.3, "$c$", { size: 18, va: "center", alpha: a });
  ax.arrow([0, -0.22], [0.35, 0], "#666666", { lw: 2, ms: 14, alpha: a });
  ax.text(0.38, -0.22, "$x_T$", { size: 16, va: "center", alpha: a });
}

export function lambda_energy(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "$\\Lambda$ 到底是什么？从动能看");
  const a = fade(t, 9.0);
  if (a > 0) stickDiagram(fig.panel([0.02, 0.15, 0.34, 0.70], [-0.6, 0.75], [-0.35, 1.35]), a);
  const x = 0.40;
  txt(fig, x, 0.79, "动能（关节视角）：", 18, fade(t, 0.5));
  txt(fig, x + 0.19, 0.79, "$E = \\frac{1}{2}\\,\\dot q^\\top M\\,\\dot q$", 24, fade(t, 0.5));
  txt(fig, x, 0.72, "末端速度记作 $v$（即 $\\dot p$），$J$ 可逆时代入 $\\dot q = J^{-1}v$：", 18, fade(t, 2.0));
  txt(fig, x + 0.02, 0.65, "$E = \\frac{1}{2}\\,v^\\top(J^{-\\top}M\\,J^{-1})\\,v = \\frac{1}{2}\\,v^\\top\\Lambda\\,v$", 24, fade(t, 3.0));
  txt(fig, x + 0.02, 0.585, "（$J^{-\\top}M\\,J^{-1} = (J\\,M^{-1}J^\\top)^{-1}$，就是上一幕的 $\\Lambda$）", 13, fade(t, 3.5), "#666666");
  txt(fig, x, 0.535, "⇒ $\\Lambda$ 就是“从末端看过去”的质量（像 $\\frac{1}{2}m\\mathit{v}^2$ 里的 $m$）", 17, fade(t, 5.0), GREEN);
  txt(fig, x, 0.485, "对角元：沿该方向的“质量”；非对角元：不同方向之间的耦合", 15, fade(t, 6.5), "#444444");
  txt(fig, x, 0.43, "例：棍子，用底部位置 $x_T$ 和倾角 $\\theta$ 描述（小角度）", 17, fade(t, 9.0));
  txt(fig, x + 0.02, 0.36, "$x_C = x_T - c\\,\\theta$", 22, fade(t, 10.0));
  txt(fig, x + 0.22, 0.36, "$\\Rightarrow\\ E = \\frac{1}{2}m(\\dot x_T - c\\,\\dot\\theta)^2 + \\frac{1}{2}I_C\\,\\dot\\theta^2$", 22, fade(t, 11.0));
  const b = fade(t, 13.0);
  txt(fig, x + 0.02, 0.24, "$\\Lambda = $", 24, b);
  matrix(fig, x + 0.10, 0.30, [["$m$", ""], ["", "$I_C + m c^2$"]], 0.11, 0.06, 20, b);
  for (const [row, c] of [[0, 1], [1, 0]]) {
    txt(fig, x + 0.10 + (c + 0.5) * 0.11, 0.30 - (row + 0.5) * 0.06, "$-mc$", 20, b, RED, { ha: "center" });
  }
  txt(fig, x + 0.36, 0.24, "← 耦合：平移 ↔ 转动", 16, fade(t, 14.0), RED);
  if (t < 9) {
    caption(fig, "同一份动能，用关节速度写，系数是 $M$；用末端速度写，系数就是 $\\Lambda$。\n" +
      "所以 $\\Lambda$ 是“末端感受到的质量”。", fade(t, 0.3));
  } else {
    caption(fig, "用棍子算一个具体的 $\\Lambda$：把质心速度用底部速度和转速表示，展开动能，读出系数。\n" +
      "（$m$ 是质量，$I_C$ 是绕质心的转动惯量，$c$ 是质心到底部的距离）");
  }
}
