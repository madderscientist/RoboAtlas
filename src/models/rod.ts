// 单根杆（均匀细杆 1 kg、长 1 m，绕一端转，无重力）：阻抗 / 位置环 / 位置环 + 导纳三种控制，以及杆旁的挡块
import type { Color, Panel, Vec } from "@/engine/fig";
import { simulate } from "@/engine/math";

/** 转动惯量、扭簧刚度和临界阻尼（同阻抗那一节）；导纳的虚拟惯量取得和真实的一样 */
export const I1 = 1 / 3, K1 = 4, D1 = 2 * Math.sqrt(K1 * I1), DT = 0.01;
/** 位置环：很硬的 PD，刚度是扭簧的 300 倍 */
export const KP = 1200;

export type RodMode = "position" | "admittance" | "impedance";

/**
 * 从 th0 静止出发，状态 [θ, θ̇, θ_c, θ̇_c, t]；ext 是外力矩（力传感器测的就是它）。
 * 位置环跟 θ_c 的刚度是 kp、阻尼取临界；串级就是 kp 取软一些的导纳。
 */
export function joint(mode: RodMode, th0: number, thd: number, ext: (th: number, w: number, t: number) => number, T: number, kp = KP): Vec[] {
  const dp = 2 * Math.sqrt(kp * I1);
  return simulate(([th, w, thc, wc, t]) => {
    const e = ext(th, w, t);
    const tau = mode === "impedance" ? K1 * (thd - th) - D1 * w : kp * (thc - th) - dp * w;
    const acc = mode === "admittance" ? (e - D1 * wc - K1 * (thc - thd)) / I1 : 0;
    return [w, (tau + e) / I1, wc, acc, 1];
  }, [th0, 0, th0, 0, 0], T, DT);
}

/** 墙在 thw 处：刚度 kw、阻尼 dw，只推不拉 */
export const wall = (thw: number, kw: number, dw: number) => (th: number, w: number) =>
  (th > thw ? -Math.max(0, kw * (th - thw) + dw * w) : 0);

/** 杆旁的挡块：贴杆那一面转到 face，背面在 back，厚 w（偏开半个杆宽） */
export function block(ax: Panel, face: number, back: number, w: number, fc: Color, ec: Color) {
  const at = (a: number, r: number, o: number): Vec => [r * Math.cos(a) - o * Math.sin(a), r * Math.sin(a) + o * Math.cos(a)];
  ax.polygon([at(face, 0.15, 0.04), at(face, 1.1, 0.04), at(back, 1.1, 0.04 + w), at(back, 0.15, 0.04 + w)], { fc, ec, lw: 1 });
}
