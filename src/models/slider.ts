// 一维的「导纳 + 阻抗」串级：外环按力算出虚拟滑块，内环用弹簧阻尼器把真实末端拉过去；以及弹簧、阻尼器、滑块的画法
import { BLUE, GREEN, ORANGE, RED } from "@/engine/draw";
import type { Color, Panel, Vec } from "@/engine/fig";

/** 真实末端（夹爪）0.6 kg；内环刚度 800 N/m，阻尼取临界 */
export const M_REAL = 0.6, K_IN = 800, D_IN = 2 * Math.sqrt(K_IN * M_REAL);
/** 挡板：很硬的弹簧阻尼，只推不拉 */
const K_WALL = 2e4, D_WALL = 50;

export interface Cascade {
  /** 外环：虚拟质量、阻尼、刚度（目标在 0） */
  mv: number; d: number; k: number;
  /** 手的力：真实地推在末端上，力传感器也测到它 */
  hand: (t: number) => number;
  /** 外环用的力（默认等于手的力；可以是传感器的假读数） */
  sensed?: (t: number) => number;
  /** 挡板在 x 处，until 秒时拿开 */
  wall?: { x: number; until: number };
  /** 防卷绕：虚拟滑块最多领先末端这么多 */
  lag?: number;
}

/** p, v：真实末端；pr, vr：虚拟滑块；wall：挡板的力 */
export interface Frame { p: number; v: number; pr: number; vr: number; wall: number }

/** 外环用全隐式欧拉，末端用半隐式欧拉，步长 h，每 dt 记一帧（共 T/dt + 1 帧） */
export function cascade(o: Cascade, T: number, dt: number, h = 1e-4): Frame[] {
  const sensed = o.sensed ?? o.hand, every = Math.round(dt / h), out: Frame[] = [];
  let p = 0, v = 0, pr = 0, vr = 0;
  for (let n = 0; n <= Math.round(T / h); n++) {
    const t = n * h;
    const fw = o.wall && t < o.wall.until && p > o.wall.x ? Math.max(0, K_WALL * (p - o.wall.x) + D_WALL * v) : 0;
    if (n % every === 0) out.push({ p, v, pr, vr, wall: fw });
    vr = (vr + (h / o.mv) * (sensed(t) - o.k * pr)) / (1 + (o.d / o.mv) * h + (o.k / o.mv) * h * h);
    pr += h * vr;
    if (o.lag !== undefined && Math.abs(pr - p) > o.lag) {
      const s = Math.sign(pr - p);
      pr = p + s * o.lag;
      if ((vr - v) * s > 0) vr = v;
    }
    v += (h * (K_IN * (pr - p) + D_IN * (vr - v) + o.hand(t) - fw)) / M_REAL;
    p += h * v;
  }
  return out;
}

/** 水平弹簧：x0 → x1，齿高 a */
export function spring(ax: Panel, x0: number, x1: number, y: number, a: number, color: Color, alpha = 1, n = 6) {
  const lead = 0.15 * (x1 - x0), body = x1 - x0 - 2 * lead;
  const pts: Vec[] = [[x0, y], [x0 + lead, y]];
  for (let i = 0; i < 2 * n; i++) pts.push([x0 + lead + ((i + 0.5) / (2 * n)) * body, y + (i % 2 ? -a : a)]);
  pts.push([x1 - lead, y], [x1, y]);
  ax.line(pts, { color, lw: 1.6, alpha });
}

/** 阻尼器：x0 端连缸（最长 8a），x1 端连活塞杆 */
export function damper(ax: Panel, x0: number, x1: number, y: number, a: number, color: Color, alpha = 1) {
  const L = x1 - x0, c = (Math.sign(L) || 1) * Math.min(0.5 * Math.abs(L), 8 * a);
  const c0 = x0 + 0.15 * L, c1 = c0 + c, piston = c0 + 0.6 * c;
  ax.line([[x0, y], [c0, y]], { color, lw: 1.6, alpha });
  ax.line([[c1, y + a], [c0, y + a], [c0, y - a], [c1, y - a]], { color, lw: 1.6, alpha });
  ax.line([[piston, y + 0.75 * a], [piston, y - 0.75 * a]], { color, lw: 3, alpha });
  ax.line([[piston, y], [x1, y]], { color, lw: 1.6, alpha });
}

/** 弹簧（上）和阻尼器（下）并联，k = false 时只有阻尼器 */
function link(ax: Panel, x0: number, x1: number, y: number, u: number, color: Color, alpha: number, k = true) {
  const g = 0.3 * u;
  if (k) spring(ax, x0, x1, y + g, 0.12 * u, color, alpha);
  damper(ax, x0, x1, k ? y - g : y, 0.12 * u, color, alpha);
  if (k) for (const x of [x0, x1]) ax.line([[x, y + g], [x, y - g]], { color, lw: 1.6, alpha });
}

export interface SliderOpts {
  /** 画图尺寸（滑块边长），单位 m */
  u: number;
  /** 目标（橙色竖杆）的位置 */
  x0: number;
  /** 外环有没有弹簧 */
  k?: boolean;
  /** 手的力（N），画成真实末端上方的红箭头 */
  force?: number;
  alpha?: number;
}

/** 静止时：虚拟滑块在目标右边 1.5u + 2u，真实末端再往右 2.2u */
const GAP_OUT = 3.5, GAP_IN = 2.2;
export const virtualX = (f: Frame, o: SliderOpts) => o.x0 + GAP_OUT * o.u + f.pr;
export const realX = (f: Frame, o: SliderOpts) => o.x0 + (GAP_OUT + GAP_IN) * o.u + f.p;

/** 目标 —(外环)— 虚拟滑块（蓝色虚框）—(内环)— 真实末端（灰块），画在 y 处 */
export function drawSlider(ax: Panel, f: Frame, y: number, o: SliderOpts) {
  const { u, x0 } = o, a = o.alpha ?? 1, xv = virtualX(f, o), xr = realX(f, o);
  ax.line([[x0, y - 0.9 * u], [x0, y + 0.9 * u]], { color: ORANGE, lw: 3.5, alpha: a });
  link(ax, x0, xv, y, u, BLUE, a, o.k ?? true);
  link(ax, xv, xr, y, u, GREEN, a);
  ax.rect(xr - u / 2, y - u / 2, u, u, { fc: "#cfcfcf", ec: "#777777", lw: 1.5, alpha: a });
  ax.rect(xv - u / 2, y - u / 2, u, u, { fc: "#e8f1fa", ec: BLUE, lw: 2, ls: "--", alpha: 0.85 * a });
  const F = o.force ?? 0;
  if (Math.abs(F) > 0.05) {
    const len = 0.45 * u * Math.sign(F) * Math.min(Math.abs(F) / 2, 4), yy = y + 1.05 * u;
    ax.arrow([xr - len / 2, yy], [len, 0], RED, { lw: 2.5, ms: 12, alpha: a });
  }
}
