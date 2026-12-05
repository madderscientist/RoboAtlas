// 节点「推质心行不行：单个刚体 vs. 机械臂」的场景动画
import { caption, fmt, GRAY, GREEN, header, ORANGE, PURPLE, RED, txt } from "@/engine/draw";
import type { Fig } from "@/engine/fig";
import { add, clamp, deg, ease, fade, last, mul } from "@/engine/math";
import { animatePiper, drawPiper, type Mode, P, piperPanels } from "@/models/piper";
import { comRow, drawStick, STEP, STICK } from "@/models/stick";

export function com_stick(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "如果让力穿过质心呢？（先看单个刚体）");
  const ax = fig.panel([0.02, 0.15, 0.53, 0.70], [-1.6, 1.2], [-0.35, 1.45]);
  const index = Math.floor(clamp((t - 2.0) / 8.0, 0, 1) * (STICK.length - 1));
  const left = -0.95, right = 0.45;
  for (let k = 0; k < index; k += STEP) {
    drawStick(ax, STICK[k], 0.18, "#7f9fbf", 8, left);
    drawStick(ax, comRow(k), 0.18, "#7f9fbf", 8, right);
  }
  let [bottom, , center] = drawStick(ax, STICK[index], 1.0, GRAY, 10, left);
  ax.circle(center, 0.04, { fc: ORANGE });
  ax.arrow([bottom[0] - 0.42, bottom[1]], [0.38, 0], RED, { lw: 4, ms: 22 });
  [, , center] = drawStick(ax, comRow(index), 1.0, GRAY, 10, right);
  ax.circle(center, 0.04, { fc: ORANGE });
  ax.arrow([center[0] - 0.42, center[1]], [0.38, 0], RED, { lw: 4, ms: 22 });
  ax.line([[-1.6, 0], [1.2, 0]], { ls: ":", color: "#bbbbbb", lw: 1 });
  ax.text(left, -0.22, "推底部", { size: 18, ha: "center" });
  ax.text(right, -0.22, "推质心", { size: 18, ha: "center" });
  txt(fig, 0.58, 0.78, "牛顿–欧拉方程（对质心写）：", 19, fade(t, 0.5));
  txt(fig, 0.60, 0.70, "$m\\,\\ddot p_C = F$", 24, fade(t, 1.0));
  txt(fig, 0.80, 0.70, "平移：只看合力", 15, fade(t, 1.0), "#444444");
  txt(fig, 0.60, 0.615, "$I_C\\,\\ddot\\theta = r \\times F$", 24, fade(t, 1.5));
  txt(fig, 0.80, 0.615, "转动：只看力矩", 15, fade(t, 1.5), "#444444");
  txt(fig, 0.60, 0.55, "（$I_C$：绕质心的转动惯量，$r$：质心 → 力的作用点）", 13, fade(t, 1.5), "#666666");
  txt(fig, 0.58, 0.45, "力穿过质心：$r \\times F = 0$  $\\Rightarrow$  $\\ddot\\theta = 0$", 20, fade(t, 10.5), GREEN);
  txt(fig, 0.58, 0.37, "只要一直穿过质心，就一直纯平移", 18, fade(t, 11.5));
  txt(fig, 0.58, 0.275, "两边质心一样快；推底部时转动让底部往前甩，", 15, fade(t, 12.5), "#444444");
  txt(fig, 0.58, 0.22, "所以底部跑得更快（只“感到” $m/4$ 的质量）", 15, fade(t, 12.5), "#444444");
  if (t < 10) {
    caption(fig, "「力 ≠ 运动」里推的是棍子底部（左）。如果改成推它的质心（右）呢？同样大小的力：", fade(t, 0.3));
  } else {
    caption(fig, "单个刚体：力穿过质心 → 纯平移，任何方向、任何时刻都成立。\n那机械臂呢？让力穿过“末端的质心”就行了吗？");
  }
}

type PushMode = Exclude<Mode, "osc">;

/** 依次演示的作用点：[仿真, 名称, 颜色] */
const POINT_RUNS: [PushMode, string, string][] = [["jt", "TCP", "#7f9fbf"], ["com6", "夹爪质心", "#a0522d"],
  ["com4", "腕部质心", "#d16fb0"], ["perc", "$\\Lambda$ 等效点", PURPLE]];

/** 每次演示的起止时刻（秒） */
const RUN_WINDOWS: Record<PushMode, [number, number]> = { jt: [1.5, 4.0], com6: [4.0, 6.5], com4: [6.5, 9.0], perc: [9.5, 16.5] };

/** 末端轨迹偏离 x 轴的角度（°） */
function pathDeviation(mode: Mode) {
  const tip = P[mode].tip, first = tip[0], end = last(tip);
  // 侧视数据只有 x、z；y 方向漂移 < 0.5 mm，可忽略
  return deg(Math.atan2(Math.abs(end[1] - first[1]), end[0] - first[0]));
}

export function com_piper(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "机械臂：让力穿过“末端的质心”行吗？");
  const [whole, zoom, tip0] = piperPanels(fig);
  const axis0 = P.jt.axis[0];
  let active: [PushMode, string, number, number] | null = null;
  for (const [mode, , color] of POINT_RUNS) {
    const [start, end] = RUN_WINDOWS[mode];
    if (t >= end && mode !== "perc") {
      const final = P[mode].progress.length - 1;
      for (const ax of [whole, zoom]) drawPiper(ax, mode, final, 0.45, color, color, 4);
    } else if (t >= start) {
      active = [mode, color, start, end];
    }
  }
  if (active === null) {
    for (const ax of [whole, zoom]) drawPiper(ax, "jt", 0, 1);
  } else {
    const [mode, color, start, end] = active;
    const progress = 0.05 * ease((t - start) / (end - start));
    const i = animatePiper(whole, zoom, mode, progress, null, color, false, P[mode].offset[2]);
    zoom.line(P[mode].tip.slice(0, i + 1), { ls: ":", color, lw: 2.5 });
  }
  for (const [mode, , color] of POINT_RUNS) {
    const a = fade(t, RUN_WINDOWS[mode][0] - 0.5);
    const h = P[mode].offset[2];
    const point = add(tip0, mul(axis0, h));
    if (a > 0) {
      for (const ax of [whole, zoom]) ax.circle(point, 0.006, { fc: color, ec: "white", lw: 1, alpha: a });
      zoom.text(point[0] - 0.009, point[1], `${Math.round(h * 1000)}`, { size: 11, color, ha: "right", va: "center", alpha: a });
    }
  }
  const cols = [0.61, 0.80, 0.88];
  txt(fig, cols[0], 0.84, "末端沿 $x$ 走 50 mm 后：", 14, fade(t, 0.3), "#555555");
  txt(fig, cols[0], 0.79, "作用点（TCP 上方）", 14, fade(t, 0.3), "#555555");
  txt(fig, cols[1], 0.79, "姿态偏转", 14, fade(t, 0.3), "#555555");
  txt(fig, cols[2], 0.79, "轨迹偏离 $x$", 14, fade(t, 0.3), "#555555");
  POINT_RUNS.forEach(([mode, name, color], k) => {
    const a = fade(t, RUN_WINDOWS[mode][1]), y = 0.72 - 0.065 * k;
    txt(fig, cols[0], y, `${name}  ${Math.round(P[mode].offset[2] * 1000)} mm`, 16, a, color);
    txt(fig, cols[1] + 0.02, y, `${fmt(last(P[mode].rot))}°`, 18, a, color);
    txt(fig, cols[2] + 0.02, y, `${fmt(pathDeviation(mode), 0)}°`, 18, a, color);
  });
  txt(fig, 0.61, 0.47, "圆点 = 力的作用点；虚影 = 该作用点推完 50 mm 后的姿态", 13, fade(t, 4.0), "#666666");
  const percH = P.perc.offset[2], percY = P.perc_y_offset[2] * 1000;
  txt(fig, 0.61, 0.41, "① 末端不是自由刚体，后面的连杆也在拖它", 15, fade(t, 17.5));
  txt(fig, 0.61, 0.35, "② 等效点由 $\\Lambda$ 算出，还随推的方向变", 15, fade(t, 19.0));
  txt(fig, 0.63, 0.305, `（沿 $x$ 推：${Math.round(percH * 1000)} mm，沿 $y$ 推：${Math.round(percY)} mm）`, 13, fade(t, 19.0), "#666666");
  txt(fig, 0.61, 0.25, `③ 几乎不转了，但轨迹往上偏了 ${fmt(pathDeviation("perc"), 0)}°`, 15, fade(t, 20.5));
  txt(fig, 0.61, 0.19, "→ 要“不转”且“方向对”：OSC", 17, fade(t, 22.0), GREEN);
  if (t < 1.5) {
    caption(fig, "同样的水平力，作用点放在末端上方不同高度（圆点），看末端走 50 mm 后偏了多少：", fade(t, 0.3));
  } else if (t < 9.5) {
    caption(fig, "依次推 TCP（蓝）、夹爪质心（棕）、腕部质心（粉）：偏转只少了一点。\n" +
      "每次推完留下的半透明虚影，就是那一次的最终姿态（颜色对应右边表格）。");
  } else if (t < 17.5) {
    caption(fig, `按末端质量矩阵 $\\Lambda$ 反算出的“等效点”在 TCP 上方 ${Math.round(percH * 1000)} mm（紫色）：几乎不转了，\n` +
      "但末端一边走一边往上跑（紫色虚线是末端的轨迹）。");
  } else {
    caption(fig, "机械臂的 $\\Lambda$ 不是单个刚体的惯量，找不到一个对所有方向都管用的“质心”。\n" +
      "要同时做到“不转”和“方向对”，需要系统的方法——操作空间控制（OSC）。");
  }
}
