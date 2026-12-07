// 力传感器与手推的画法（导纳、串级、解耦几节共用）
import { PURPLE, RED } from "@/engine/draw";
import type { Panel, Vec } from "@/engine/fig";
import { norm, sub } from "@/engine/math";

/** 力传感器：紫色小方块，中心在 at 沿 angle 方向再走 x 处 */
export function sensor(ax: Panel, at: Vec, angle: number, alpha: number, x = -0.1) {
  const c = Math.cos(angle), s = Math.sin(angle), r = 0.045;
  ax.polygon([[-r, -r], [r, -r], [r, r], [-r, r]].map(([u, v]) => [at[0] + c * (x + u) - s * v, at[1] + s * (x + u) + c * v]), { fc: PURPLE, alpha });
}

/** 手推的箭头：箭头尖顶在 tip 上 */
export function hand(ax: Panel, tip: Vec, vec: Vec, label: string) {
  if (norm(vec) < 0.02) return;
  ax.arrow(sub(tip, vec), vec, RED, { lw: 3, ms: 16 });
  ax.text(tip[0] - vec[0] * 1.2, tip[1] - vec[1] * 1.2, label, { size: 15, color: RED, ha: "center", va: "center" });
}
