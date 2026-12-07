// 串级柔顺控制几节共用：开头定下的四个目标，以及每段右上角「这段解决哪个目标」的角标
import { PURPLE } from "@/engine/draw";
import type { Fig } from "@/engine/fig";

export const GOALS: readonly (readonly [string, string])[] = [
  ["手感可调", "想多重就多重：1 kg 轻快，5 kg 沉稳"],
  ["平转解耦", "推工具尖只平移，拧它只转动"],
  ["软硬可调", "刚度从很硬一直调到零（自由拖动）"],
  ["安全", "碰硬不抖，挡住松手不弹，断线停得住"],
];
export const NUM = ["①", "②", "③", "④"];

/** 右上角：这一段对应的目标 */
export function goalChip(fig: Fig, ids: number[], alpha = 1) {
  if (alpha <= 0) return;
  const s = `目标 ${ids.map((i) => NUM[i]).join("")}：${ids.map((i) => GOALS[i][0]).join(" · ")}`;
  fig.text(0.97, 0.925, s, { size: 14, color: PURPLE, ha: "right", va: "center", alpha, box: { fc: "#f6f2fa", ec: PURPLE, lw: 1, pad: 0.35 } });
}
