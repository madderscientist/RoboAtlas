// 画面通用元素：配色、标题、字幕条、矩阵、方框公式、力矩弧
import type { Color, Fig, Panel, TextOpts, Vec } from "./fig";
import { add, fade, rad } from "./math";

export const RED = "#d62728", BLUE = "#1f77b4", GREEN = "#2ca02c", GRAY = "#555555", ORANGE = "#ff7f0e", PURPLE = "#6a3d9a";

/** 保留 digits 位小数；sign 为真时正数带 "+"；接近 0 时不显示 "-0.0" */
export const fmt = (x: number, digits = 1, sign = false) => {
  const s = Math.abs(x) < 0.5 * 10 ** -digits ? (0).toFixed(digits) : x.toFixed(digits);
  return sign && !s.startsWith("-") ? "+" + s : s;
};

/** 左上角：节点名 + 本段标题 */
export function header(fig: Fig, part: string, title: string) {
  fig.text(0.03, 0.935, part, { size: 15, color: "#888888" });
  fig.text(0.03, 0.875, title, { size: 26, weight: "bold" });
}

/** 底部字幕条（画面内的说明文字，不是配音字幕） */
export function caption(fig: Fig, text: string, alpha = 1) {
  if (text && alpha > 0) {
    fig.text(0.5, 0.066, text, {
      ha: "center", va: "center", size: 17, alpha, linespacing: 1.5,
      box: { fc: "#f3f3f3", ec: "#d0d0d0", lw: 1, pad: 0.6 },
    });
  }
}

/** 按时间切换的字幕条：list = [[起始时刻, 文字], …]，第一条从它的起始时刻淡入 */
export function captions(fig: Fig, t: number, list: [number, string][]) {
  let k = 0;
  while (k + 1 < list.length && t >= list[k + 1][0]) k++;
  caption(fig, list[k][1], k ? 1 : fade(t, list[0][0]));
}

/** 竖直居中的文字（场景里最常用） */
export function txt(fig: Fig, x: number, y: number, s: string, size = 20, alpha = 1, color: Color = "k", opts: TextOpts = {}) {
  if (alpha > 0) fig.text(x, y, s, { size, alpha, color, va: "center", ...opts });
}

/** 在图坐标 (x, y)（左上角）画带方括号的矩阵 */
export function matrix(fig: Fig, x: number, y: number, rows: string[][], colw: number, rowh = 0.07, size = 19, alpha = 1, color: Color = "k") {
  if (alpha <= 0) return;
  rows.forEach((row, i) => row.forEach((entry, j) => {
    fig.text(x + (j + 0.5) * colw, y - (i + 0.5) * rowh, entry, { ha: "center", va: "center", size, alpha, color });
  }));
  const width = rows[0].length * colw, height = rows.length * rowh;
  for (const [left, tick] of [[x, 0.008], [x + width, -0.008]]) {
    fig.full.line([[left + tick, y], [left, y], [left, y - height], [left + tick, y - height]], { color, lw: 1.8, alpha });
  }
}

/** 2×2 分块对角矩阵：对角放 a、b，两个交叉块画成 0（颜色 zero） */
export function blockDiag(fig: Fig, x: number, y: number, a: string, b: string, colw: number, rowh: number, size: number, alpha: number, zero: Color = GREEN) {
  matrix(fig, x, y, [[a, ""], ["", b]], colw, rowh, size, alpha);
  for (const [i, j] of [[0, 1], [1, 0]]) txt(fig, x + (j + 0.5) * colw, y - (i + 0.5) * rowh, "$\\mathbf{0}$", size, alpha, zero, { ha: "center" });
}

/** 小坐标图：画左、下两条坐标轴和轴标签，返回数据坐标子图（不等比例、不裁剪） */
export function chart(fig: Fig, rect: Vec, xlim: Vec, ylim: Vec, xlabel: string, ylabel: string, alpha = 1): Panel {
  const ax = fig.panel(rect, xlim, ylim, false);
  ax.line([[xlim[0], ylim[1]], [xlim[0], ylim[0]], [xlim[1], ylim[0]]], { color: "#888888", lw: 1.2, alpha });
  ax.text(xlim[1], ylim[0], xlabel, { size: 13, color: "#666666", ha: "right", va: "top", alpha });
  ax.text(xlim[0], ylim[1], ylabel, { size: 13, color: "#666666", va: "bottom", alpha });
  return ax;
}

const TAG_COLORS: Record<string, Color> = { 问题: RED, 新问题: RED, 后果: RED, 原因: ORANGE, 想法: PURPLE, 做法: GRAY, 解法: GREEN, 效果: BLUE, 代价: GRAY };

/** 一行带彩色小标签的字：「问题」「原因」「解法」「效果」…… */
export function tagged(fig: Fig, x: number, y: number, tag: string, s: string, size: number, alpha: number, color: Color = "k") {
  if (alpha <= 0) return;
  const c = TAG_COLORS[tag] ?? GRAY;
  fig.text(x, y, tag, { size: size - 2, alpha, color: "#fff", va: "center", weight: "bold", box: { fc: c, ec: c, lw: 1, pad: 0.25 } });
  fig.text(x + 0.00109 * (size - 2) * (tag.length + 0.5) + 0.01, y, s, { size, alpha, color, va: "center" });
}

/** 带边框的重点公式 */
export function boxed(fig: Fig, x: number, y: number, s: string, size: number, color: Color, alpha: number) {
  if (alpha > 0) fig.text(x, y, s, { size, alpha, color, va: "center", box: { fc: "#fff", ec: color, lw: 2, pad: 0.4 } });
}

/** 关节处的弯箭头表示力矩方向 */
export function torqueArc(ax: Panel, center: Vec, clockwise: boolean, color: Color, label: string, alpha: number, labelOffset: Vec = [0, 0.32]) {
  if (alpha <= 0) return;
  const r = 0.2;
  const [a0, a1] = clockwise ? [rad(150), rad(30)] : [rad(30), rad(150)];
  ax.curvedArrow(add(center, [r * Math.cos(a0), r * Math.sin(a0)]), add(center, [r * Math.cos(a1), r * Math.sin(a1)]),
    clockwise ? -0.6 : 0.6, color, { ms: 18, lw: 2.5, alpha });
  if (label) ax.text(center[0] + labelOffset[0], center[1] + labelOffset[1], label, { color, size: 20, ha: "center", alpha });
}
