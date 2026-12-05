// 节点「OSC 的代价与实际做法」的场景动画
import { caption, header, txt } from "@/engine/draw";
import type { Fig } from "@/engine/fig";
import { fade } from "@/engine/math";

export function osc_cost(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "OSC 的代价与实际做法");
  /** [文字, 字号, 颜色, 出现时刻] */
  const lines: [string, number, string, number][] = [
    ["OSC 需要：", 20, "k", 0.5],
    ["•  准确的 $M(q)$、$h(q,\\dot q)$、$\\dot J$：模型不准，末端就不是纯平移", 18, "#333333", 1.5],
    ["•  每个控制周期都重新计算：控制/通信延迟大了，效果会变差", 18, "#333333", 3.0],
    ["•  接近奇异姿态时 $J^{-1}$ 很大，需要的力矩也会很大", 18, "#333333", 4.5],
    ["实际常用：", 20, "k", 6.5],
    ["•  OSC + 阻抗：$\\tau = J^\\top\\Lambda\\,(a_d + D\\,\\dot e + K\\,e - \\dot J\\dot q) + h$（跟踪 + 弹簧阻尼反馈）", 18, "#333333", 7.5],
    ["•  只用 $J^\\top$ 阻抗，靠足够大的转动刚度把偏转压住", 18, "#333333", 9.0],
    ["•  只补偿“平移 → 转动”的交叉项，作为前馈", 18, "#333333", 10.5],
  ];
  lines.forEach(([line, size, color, start], k) => {
    txt(fig, size === 20 ? 0.08 : 0.10, 0.78 - 0.075 * k, line, size, fade(t, start), color);
  });
  caption(fig, "没有免费的午餐：$J^\\top$ 只要几何、最稳；OSC 最准，但最依赖模型。", fade(t, 0.3));
}
