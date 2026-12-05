// 节点「正运动学」的场景动画
import { caption, header, ORANGE, txt } from "@/engine/draw";
import type { Fig } from "@/engine/fig";
import { fade, linspace } from "@/engine/math";
import { arm2Canvas, drawArm2, fk2, Q0 } from "@/models/arm2";

const { sin, PI } = Math;

export function fk(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "机械臂与正运动学：关节角决定末端位置");
  const ax = arm2Canvas(fig);
  const pose = (tau: number) => { const ph = (2 * PI * tau) / T; return [Q0[0] + 0.25 * sin(ph), Q0[1] - 0.35 * sin(ph)]; };
  ax.line(linspace(0, t, Math.max(2, Math.floor(t * 20))).map((tau) => fk2(pose(tau))[2]),
    { color: ORANGE, lw: 2, alpha: 0.7 });
  drawArm2(ax, pose(t));
  txt(fig, 0.58, 0.74, "关节角 $q=(q_1,q_2)$  →  末端位置 $p=(x,y)$", 20, fade(t, 0.5));
  txt(fig, 0.60, 0.62, "$x = l_1\\cos q_1 + l_2\\cos(q_1+q_2)$", 23, fade(t, 1.5));
  txt(fig, 0.60, 0.53, "$y = l_1\\sin q_1 + l_2\\sin(q_1+q_2)$", 23, fade(t, 1.5));
  txt(fig, 0.60, 0.40, "记作  $p = f(q)$    （正运动学）", 23, fade(t, 3.0));
  caption(fig, "机械臂就是一串关节。关节角 $q$ 一旦确定，末端位置 $p$ 也就唯一确定。", fade(t, 0.3));
}
