// 节点「雅可比」的场景动画
import { BLUE, caption, header, matrix, RED, txt } from "@/engine/draw";
import type { Fig } from "@/engine/fig";
import { add, col, fade, linspace, mul } from "@/engine/math";
import { arm2Canvas, drawArm2, fk2, jac2, Q0 } from "@/models/arm2";

const { sin, PI } = Math;

export function jacobian(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "雅可比：关节的小动作 → 末端的小动作");
  const ax = arm2Canvas(fig);
  const [phase, local] = t < 5 ? [0, t] : t < 10 ? [1, t - 5] : [2, t - 10];
  const envelope = Math.min(1, local / 0.5, Math.max(0, (5 - local) / 0.5));
  const wiggle = phase < 2 ? 0.16 * sin((2 * PI * local) / 2.5) * envelope : 0;
  const q = add(Q0, phase === 0 ? [wiggle, 0] : [0, wiggle]);
  const [base, p1, p2] = drawArm2(ax, q, 1, false);
  if (phase < 2) {
    const trail = linspace(-0.16, 0.16, 30).map((w) => fk2(add(Q0, phase === 0 ? [w, 0] : [0, w]))[2]);
    ax.line(trail, { color: phase === 0 ? RED : BLUE, lw: 2, alpha: 0.4 * envelope });
  }
  const J = jac2(q);
  const scale = 0.38;
  const show1 = phase !== 1 ? fade(t, 0.8) : 0.25;
  const show2 = phase >= 1 ? fade(t, 5.8) : 0;
  if (phase === 0 || phase === 2) ax.line([base, p2], { ls: "--", color: RED, lw: 1.5, alpha: 0.6 * show1 });
  if (phase === 1) ax.line([p1, p2], { ls: "--", color: BLUE, lw: 1.5, alpha: 0.6 * show2 });
  ax.arrow(p2, mul(col(J, 0), scale), RED, { alpha: show1 });
  ax.arrow(p2, mul(col(J, 1), scale), BLUE, { alpha: show2 });
  const l1 = add(p2, add(mul(col(J, 0), scale), [-0.12, 0.06]));
  const l2 = add(p2, add(mul(col(J, 1), scale), [-0.05, -0.16]));
  ax.text(l1[0], l1[1], "$J_1$", { color: RED, size: 22, alpha: show1 });
  ax.text(l2[0], l2[1], "$J_2$", { color: BLUE, size: 22, alpha: show2 });
  txt(fig, 0.58, 0.76, "只转关节 1：末端沿红箭头走", 20, fade(t, 0.5), RED);
  txt(fig, 0.60, 0.68, "$J_1 = \\partial p / \\partial q_1$", 23, fade(t, 1.0), RED);
  txt(fig, 0.58, 0.59, "只转关节 2：末端沿蓝箭头走", 20, fade(t, 5.5), BLUE);
  txt(fig, 0.60, 0.51, "$J_2 = \\partial p / \\partial q_2$", 23, fade(t, 6.0), BLUE);
  txt(fig, 0.58, 0.41, "$\\dot p = J_1\\dot q_1 + J_2\\dot q_2 = J(q)\\,\\dot q$", 24, fade(t, 10.3));
  txt(fig, 0.58, 0.27, "$J(q) =$", 22, fade(t, 11.3));
  matrix(fig, 0.665, 0.335, [["$-l_1 s_1 - l_2 s_{12}$", "$-l_2 s_{12}$"], ["$l_1 c_1 + l_2 c_{12}$", "$l_2 c_{12}$"]],
    0.135, 0.07, 19, fade(t, 11.3));
  txt(fig, 0.665, 0.165, "（$s_1=\\sin q_1,\\ s_{12}=\\sin(q_1+q_2)$，$c$ 同理）", 14, fade(t, 11.3), "#666666");
  if (phase === 0) {
    caption(fig, "只让关节 1 转一点点：末端沿红箭头移动。红箭头 $J_1$ 垂直于“关节1→末端”的连线，\n大小等于这段连线的长度（图中按比例缩短）：关节 1 每转 1 弧度，末端走过的弧长就是这个半径。", fade(t, 0.3));
  } else if (phase === 1) {
    caption(fig, "只让关节 2 转一点点：末端沿蓝箭头移动。这两个箭头就是雅可比 $J$ 的两列。");
  } else {
    caption(fig, "雅可比 $J$ 是一张“放大表”：关节速度乘上 $J$，就得到末端速度。它随姿态 $q$ 变化。");
  }
}
