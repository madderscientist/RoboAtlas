// 节点「OSC 验证：棍子与机械臂」的场景动画
import { caption, fmt, GRAY, GREEN, header, matrix, ORANGE, RED, torqueArc, txt } from "@/engine/draw";
import type { Fig, Vec } from "@/engine/fig";
import { add, clamp, deg, ease, fade, last, mul, norm, sub } from "@/engine/math";
import { animatePiper, drawPiper, lam, P, piperPanels } from "@/models/piper";
import { drawStick, STEP, STICK } from "@/models/stick";

export function osc_stick(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "用棍子验证：纯力 vs. OSC");
  const ax = fig.panel([0.02, 0.15, 0.53, 0.70], [-1.6, 1.2], [-0.35, 1.45]);
  const frac = clamp((t - 3.0) / 8.0, 0, 1);
  const index = Math.floor(frac * (STICK.length - 1));
  const left = -0.95, right = 0.45;
  const slide = (f: number): Vec => [0, 0.45 * f ** 2, 0.6, 0, 0];
  for (let k = 0; k < index; k += STEP) {
    drawStick(ax, STICK[k], 0.18, "#7f9fbf", 8, left);
    drawStick(ax, slide(k / (STICK.length - 1)), 0.18, "#7f9fbf", 8, right);
  }
  let [bottom, , center] = drawStick(ax, STICK[index], 1.0, GRAY, 10, left);
  ax.circle(center, 0.04, { fc: ORANGE });
  ax.arrow([bottom[0] - 0.42, bottom[1]], [0.38, 0], RED, { lw: 4, ms: 22 });
  [bottom, , center] = drawStick(ax, slide(frac), 1.0, GRAY, 10, right);
  ax.circle(center, 0.04, { fc: ORANGE });
  ax.arrow([bottom[0] - 0.42, bottom[1]], [0.38, 0], RED, { lw: 4, ms: 22 });
  torqueArc(ax, bottom, true, RED, "", 1.0);
  const a = fade(t, 12.0);
  ax.arrow([center[0] - 0.42, center[1]], [0.38, 0], GREEN, { lw: 3, ms: 20, ls: "--", alpha: a });
  ax.text(center[0] - 0.45, center[1] + 0.08, "等效", { color: GREEN, size: 15, alpha: a });
  ax.line([[-1.6, 0], [1.2, 0]], { ls: ":", color: "#bbbbbb", lw: 1 });
  ax.text(left, -0.22, "纯力 $F = [f;\\ 0]$", { size: 16, ha: "center" });
  ax.text(right, -0.22, "OSC：$F = \\Lambda a$", { size: 16, ha: "center" });
  txt(fig, 0.58, 0.79, "① 只给纯力 $F = [f;\\ 0]$：", 18, fade(t, 0.5));
  txt(fig, 0.60, 0.70, "$\\Lambda^{-1} = \\frac{1}{m\\,I_C}$", 20, fade(t, 1.0));
  matrix(fig, 0.735, 0.75, [["$I_C + mc^2$", "$mc$"], ["$mc$", "$m$"]], 0.085, 0.05, 17, fade(t, 1.0));
  txt(fig, 0.60, 0.60, "$\\ddot\\theta = \\frac{c}{I_C}\\,f \\neq 0$   → 会倒", 20, fade(t, 2.0), RED);
  txt(fig, 0.58, 0.50, "② OSC：想要 $a = [a_x;\\ 0]$（只平移、不转）", 18, fade(t, 6.0));
  txt(fig, 0.60, 0.41, "$F = \\Lambda\\,a = $", 20, fade(t, 7.0));
  matrix(fig, 0.72, 0.46, [["$m\\,a_x$"], ["$-mc\\,a_x$"]], 0.09, 0.05, 18, fade(t, 7.0));
  txt(fig, 0.83, 0.435, "← 力", 14, fade(t, 8.0), "#444444");
  txt(fig, 0.83, 0.385, "← 绕底部的力矩", 14, fade(t, 8.0), "#444444");
  txt(fig, 0.58, 0.30, "力 $m a_x$ + 力矩 $-mc\\,a_x$ = 在质心处推 $m a_x$！", 18, fade(t, 12.0), GREEN);
  txt(fig, 0.58, 0.225, "OSC 自动算出了「推质心」", 16, fade(t, 13.5));
  if (t < 12) {
    caption(fig, "左：底部只给纯力，棍子会倒。右：按 $F = \\Lambda a$ 给“力 + 力矩”（红色弧线），棍子纯平移。", fade(t, 0.3));
  } else {
    caption(fig, "底部的“力 + 力矩”等效于在质心推一个力（绿色虚线）。对单个刚体，OSC 的答案就是“推质心”；\n" +
      "机械臂的 $\\Lambda$ 更复杂，没有现成的“质心”，但 OSC 照样能算出该给的 $F$。");
  }
}

export function osc_piper(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "OSC 用在机械臂上");
  const [whole, zoom] = piperPanels(fig);
  const final = P.jt.progress.length - 1;
  for (const ax of [whole, zoom]) drawPiper(ax, "jt", final, 0.12, "#7f9fbf", "#7f9fbf", 5);
  const progress = 0.05 * ease((t - 10.0) / 8.0);
  const i = animatePiper(whole, zoom, "osc", progress, (f: number) => [0.2 * (1 - f), 0.55 + 0.25 * f, 0.25 * (1 - f)], GREEN, true, null);
  const fx = lam(0, 0), fz = lam(2, 0), my = lam(4, 0);
  const height = my / fx, tilt = deg(Math.atan2(-fz, fx));
  const a = fade(t, 7.0);
  if (a > 0) {
    const point = add(P.osc.tip[i], mul(P.osc.axis[i], height));
    const direction = mul([fx, fz], 1 / norm([fx, fz]));
    for (const [ax, length] of [[whole, 0.07], [zoom, 0.035]] as const) {
      ax.line([sub(point, mul(direction, 1.6 * length)), add(point, mul(direction, 2.2 * length))], { ls: ":", color: GREEN, lw: 1.5, alpha: a });
      ax.circle(point, 0.005, { fc: GREEN, alpha: a });
      ax.arrow(point, mul(direction, length), GREEN, { lw: 3, ms: 16, alpha: a });
    }
  }
  const rows = [0, 2, 4].map((r) => [0, 2, 4].map((c) => fmt(lam(r, c), 2)));
  txt(fig, 0.61, 0.80, "取 $x$ 平移、$z$ 平移、绕 $y$ 转动三个方向：", 15, fade(t, 0.3));
  txt(fig, 0.61, 0.69, "$\\Lambda \\approx$", 20, fade(t, 0.8));
  matrix(fig, 0.68, 0.765, rows, 0.07, 0.05, 16, fade(t, 0.8));
  ["$x$", "$z$", "$\\omega_y$"].forEach((label, k) => txt(fig, 0.905, 0.74 - 0.05 * k, label, 14, fade(t, 0.8), "#888888"));
  txt(fig, 0.61, 0.575, "想要 $a = [1,\\ 0,\\ 0]$ m/s²（只沿 $x$ 平移）", 16, fade(t, 2.5));
  txt(fig, 0.61, 0.505, `$F = \\Lambda a = (${fmt(fx, 2)}\\ \\mathrm{N},\\ ${fmt(fz, 2)}\\ \\mathrm{N},\\ ${fmt(my, 2)}\\ \\mathrm{N\\cdot m})$`, 16, fade(t, 4.0), GREEN);
  txt(fig, 0.61, 0.44, `= 向下斜 ${fmt(tilt)}° 的力，穿过 TCP 上方 ${Math.round(height * 1000)} mm`, 15, fade(t, 6.0), GREEN);
  txt(fig, 0.61, 0.395, `（水平推时是 ${Math.round(P.perc.offset[2] * 1000)} mm：等效点随力的方向变）`, 13, fade(t, 6.0), "#666666");
  txt(fig, 0.61, 0.355, "（从静止出发：$\\dot J\\dot q = 0$、$h = 0$）", 13, fade(t, 6.0), "#666666");
  const rot = P.osc.rot[i];
  const dq = P.osc.q[i].map((v, k) => deg(v - P.osc.q[0][k]));
  txt(fig, 0.61, 0.30, `末端行程 ${fmt(progress * 1000)} mm    偏转 ${fmt(rot, 2)}°`, 18, fade(t, 10.0));
  txt(fig, 0.61, 0.235, `J2 ${fmt(dq[1], 1, true)}°   J3 ${fmt(dq[2], 1, true)}°   J4 ${fmt(dq[3], 1, true)}°`, 16, fade(t, 10.0));
  txt(fig, 0.61, 0.185, "三个关节一起转，角度之和≈0 → 姿态不变", 14, fade(t, 18.0), "#444444");
  if (t < 10) {
    caption(fig, "把机械臂的 $\\Lambda$ 代进去：要沿 $x$ 纯平移，末端需要的是一个“向下斜、\n" +
      `并且穿过 TCP 上方 ${Math.round(height * 1000)} mm”的力（绿色）——既移了作用点，又改了方向。`, fade(t, 0.3));
  } else {
    caption(fig, `绿色：OSC。肩、肘、腕三个关节协同转动，末端只平移、不偏转。\n浅蓝：只给纯力 $J^\\top F$ 的结果（偏 ${fmt(last(P.jt.rot))}°）。`);
  }
}
