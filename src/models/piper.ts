// 六轴机械臂（侧视）理想仿真回放：数据由 tools/piper_sim.py 生成（piper.json）
import { GRAY, ORANGE, RED } from "@/engine/draw";
import type { Color, Fig, Panel, Vec } from "@/engine/fig";
import { add, type Mat, mul, searchsorted, sub } from "@/engine/math";
import data from "./piper.json";

/** 一次仿真：末端沿 x 走 50 mm 的过程（点的坐标都是侧视 [x, z]） */
interface Run {
  /** 力的作用点相对 TCP 的偏移 [x, y, z]（m） */
  offset: Vec;
  /** 末端沿 x 的行程（m），单调增 */
  progress: number[];
  /** 末端姿态偏转（°） */
  rot: number[];
  q: Vec[];
  /** 各连杆原点，顺序见 names */
  chain: Vec[][];
  tip: Vec[];
  /** 工具 z 轴方向 */
  axis: Vec[];
  /** 末端加速度 */
  acc: Vec[];
}

export type Mode = "jt" | "com6" | "com4" | "perc" | "osc";

export const P = data as { lambda: Mat; names: string[]; perc_y_offset: Vec } & Record<Mode, Run>;

export const at = (name: string) => P.names.indexOf(name);

export function piperPose(mode: Mode, progress: number): number {
  const prog = P[mode].progress;
  return Math.min(searchsorted(prog, progress), prog.length - 1);
}

export function drawPiper(ax: Panel, mode: Mode, i: number, alpha = 1, color: Color = GRAY, tool: Color = ORANGE, lw = 7, axis = true) {
  const chain = P[mode].chain[i];
  if (alpha >= 1) ax.polygon([[-0.035, -0.03], [0.035, -0.03], [0, 0]], { fc: "#bbbbbb", ec: "#888888" });
  ax.line(chain.slice(0, at("gripper_base") + 1), { color, lw, alpha, cap: "round" });
  for (const name of ["link2", "link3", "link4"]) ax.circle(chain[at(name)], 0.012, { fc: "white", ec: color, lw: 2, alpha });
  ax.line([chain[at("gripper_base")], chain[at("tcp")]], { color: tool, lw: lw * 1.2, alpha, cap: "round" });
  if (axis) {
    const tip = P[mode].tip[i], z = P[mode].axis[i];
    ax.line([sub(tip, mul(z, 0.04)), add(tip, mul(z, 0.30))], { ls: "--", color: tool, lw: 1.5, alpha });
  }
}

/** 左：整臂；中：末端放大。返回 [整臂, 放大, 初始末端位置] */
export function piperPanels(fig: Fig): [Panel, Panel, Vec] {
  const whole = fig.panel([0.01, 0.14, 0.35, 0.72], [-0.08, 0.42], [-0.28, 0.42]);
  const tip0 = P.jt.tip[0];
  const zoom = fig.panel([0.35, 0.14, 0.24, 0.72], [tip0[0] - 0.05, tip0[0] + 0.10], [tip0[1] - 0.04, tip0[1] + 0.30]);
  zoom.rect(tip0[0] - 0.05, tip0[1] - 0.04, 0.15, 0.34, { fill: false, ec: "#cccccc", lw: 1 });
  zoom.text(tip0[0] + 0.097, tip0[1] - 0.037, "末端放大", { size: 12, color: "#888888", ha: "right", va: "bottom" });
  whole.rect(tip0[0] - 0.05, tip0[1] - 0.04, 0.15, 0.34, { fill: false, ec: "#cccccc", lw: 1, ls: "--" });
  zoom.line([[tip0[0], tip0[1] - 0.03], [tip0[0], tip0[1] + 0.29]], { ls: ":", color: "#999999", lw: 1.2 });
  return [whole, zoom, tip0];
}

/** 虚影配色：f = 0 蓝 → 1 橙 */
export const ghostColors = (f: number): Color => [0.15 + 0.85 * f, 0.35 + 0.15 * f, 0.85 - 0.75 * f];

export const MARKS = [0, 0.01, 0.02, 0.03, 0.04, 0.05];

/** forceAt：红色水平力箭头画在 TCP 上方多高（m），null 表示不画 */
export function animatePiper(
  whole: Panel, zoom: Panel, mode: Mode, progress: number, palette: ((f: number) => Color) | null, finalColor: Color,
  ghosts = true, forceAt: number | null = 0,
): number {
  if (ghosts && palette) {
    MARKS.forEach((mark, k) => {
      if (progress >= mark - 1e-9) {
        const i = piperPose(mode, mark), color = palette(k / 5);
        for (const ax of [whole, zoom]) drawPiper(ax, mode, i, 0.25, color, color, 5);
      }
    });
  }
  const i = piperPose(mode, progress);
  for (const ax of [whole, zoom]) drawPiper(ax, mode, i, 1, GRAY, finalColor);
  if (forceAt !== null) {
    const point = add(P[mode].tip[i], mul(P[mode].axis[i], forceAt));
    whole.arrow(point, [0.07, 0], RED, { lw: 3, ms: 16 });
    zoom.arrow(point, [0.035, 0], RED, { lw: 3, ms: 18 });
  }
  return i;
}

/** 末端质量矩阵 Λ 的元素（6×6，顺序 x y z ωx ωy ωz） */
export const lam = (r: number, c: number) => P.lambda[r][c];
