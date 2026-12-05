// 太空里的一根棍子（均匀细杆，无重力）：底部受恒定水平力的仿真与画法
import { GRAY } from "@/engine/draw";
import type { Color, Panel, Vec } from "@/engine/fig";

const { sin, cos } = Math;

/** 底部受恒定水平力 F = 1 N（m = 1 kg，长 1.2 m），直到底部走 0.45 m。行：[t, x, y, θ, 底部 x] */
export const STICK: Vec[] = (() => {
  const m = 1.0, length = 1.2, force = 1.0, c = length / 2, inertia = (m * length ** 2) / 12;
  let x = 0, y = c, th = 0, vx = 0, w = 0, time = 0;
  const dt = 1e-4, out: Vec[] = [];
  for (;;) {
    const bottomX = x + c * sin(th);
    out.push([time, x, y, th, bottomX]);
    if (bottomX >= 0.45) return out;
    vx += (force / m) * dt;
    w += ((c * cos(th) * force) / inertia) * dt;
    x += vx * dt;
    th += w * dt;
    time += dt;
  }
})();

/** 画轨迹虚影时的抽样间隔 */
export const STEP = Math.floor(STICK.length / 8);

/** 同样的力穿过质心：纯平移（m = F = 1，与 STICK 同一时间轴） */
export const comRow = (index: number): Vec => {
  const time = STICK[index][0];
  return [time, 0.5 * time ** 2, 0.6, 0, 0.5 * time ** 2];
};

/** 按一行状态画棍子，返回 [底部, 顶部, 质心] */
export function drawStick(ax: Panel, row: Vec, alpha: number, color: Color = GRAY, lw = 10, shift = 0): Vec[] {
  const [, x, y, th] = row;
  const u = [-sin(th), cos(th)], center = [x + shift, y];
  const bottom = [center[0] - 0.6 * u[0], center[1] - 0.6 * u[1]], top = [center[0] + 0.6 * u[0], center[1] + 0.6 * u[1]];
  ax.line([bottom, top], { color, lw, alpha, cap: "round" });
  return [bottom, top, center];
}
