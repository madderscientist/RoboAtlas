// 节点「导纳 + 阻抗串级」的场景动画：四个目标与两种老办法的对照、两根弹簧夹一个虚拟滑块（一维）、单根杆碰硬墙时先看问题再看串级
import { BLUE, boxed, captions, chart, fmt, GREEN, header, ORANGE, PURPLE, RED, tagged, txt } from "@/engine/draw";
import type { Color, Fig, Vec } from "@/engine/fig";
import { clamp, deg, fade } from "@/engine/math";
import { GOALS, goalChip, NUM } from "@/models/goals";
import { drawBase, drawChain, drawRod, L3 } from "@/models/planar";
import { block, DT, joint, K1, KP, wall } from "@/models/rod";
import { hand, sensor } from "@/models/sensor";
import { cascade, drawSlider, K_IN, M_REAL, realX, type SliderOpts, virtualX } from "@/models/slider";

const BROWN = "#8c564b";

/** 每个目标：阻抗、导纳各自做不做得到 */
const TOOLS: [string, boolean][][] = [
  [["惯量是机械臂自己的", false], ["虚拟质量自己定", true]],
  [["$\\Lambda$ 有交叉项", false], ["虚拟惯量取块对角", true]],
  [["改刚度就行", true], ["改刚度就行", true]],
  [["碰硬稳，碰杆身也软", true], ["碰硬会弹，碰杆身硬顶", false]],
];
const GOAL_AT = [12.0, 18.5, 25.0, 32.0];
const ARM_Q: Vec = [1.3, -1.6, -1.2];

export function cas_goal(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "目标：想要什么样的手感");
  const a = fade(t, 0.3), ax = fig.panel([0.02, 0.26, 0.36, 0.58], [-0.3, 1.45], [-0.35, 1.1]);
  const pts = drawChain(ax, L3, ARM_Q, { alpha: a });
  ax.line([pts[2], pts[3]], { color: ORANGE, lw: 9, cap: "round", alpha: a });
  sensor(ax, pts[2], ARM_Q[0] + ARM_Q[1] + ARM_Q[2], a, 0.07);
  if (t > 3.0) hand(ax, [pts[3][0] + 0.05, pts[3][1]], [-0.3, 0], "手");
  ax.text(pts[2][0] + 0.1, pts[2][1] + 0.06, "腕部六维力传感器", { size: 13, color: PURPLE, alpha: a });
  ax.text(pts[3][0], pts[3][1] - 0.1, "工具尖", { size: 13, color: ORANGE, ha: "center", va: "top", alpha: a });

  txt(fig, 0.42, 0.80, "我们想要的手感", 18, fade(t, 9.0), "k", { weight: "bold" });
  GOALS.forEach(([name, desc], i) => {
    const y = 0.745 - 0.045 * i, g = fade(t, GOAL_AT[i]);
    txt(fig, 0.43, y, `${NUM[i]} ${name}`, 15, g, PURPLE, { weight: "bold" });
    txt(fig, 0.55, y, desc, 14, g, "#444444");
  });
  const tb = fade(t, 40.0);
  txt(fig, 0.42, 0.52, "手上的两个工具", 16, tb, "k", { weight: "bold" });
  txt(fig, 0.62, 0.52, "阻抗", 15, tb, GREEN, { weight: "bold" });
  txt(fig, 0.80, 0.52, "导纳（位置环）", 15, fade(t, 48.0), BLUE, { weight: "bold" });
  fig.full.line([[0.42, 0.497], [0.97, 0.497]], { color: "#cccccc", lw: 1, alpha: tb });
  TOOLS.forEach((row, i) => {
    const y = 0.47 - 0.045 * i;
    txt(fig, 0.43, y, `${NUM[i]} ${GOALS[i][0]}`, 14, tb, PURPLE);
    row.forEach(([s, ok], j) => txt(fig, j ? 0.80 : 0.62, y, `${ok ? "✓" : "✗"} ${s}`, 13, fade(t, j ? 48.0 : 41.0), ok ? GREEN : RED));
  });
  txt(fig, 0.42, 0.265, "各缺一块 → 把两者串起来", 17, fade(t, 58.5), PURPLE, { weight: "bold" });
  txt(fig, 0.42, 0.22, "接下来：串级怎么搭（①④）→ 平转解耦（②）→ 速度前馈（①）→ 落地细节（③④）", 13, fade(t, 62.0), "#666666");
  captions(fig, t, [
    [0.3, "一台轻型机械臂，手腕上装着六维力传感器，人扶着工具拖它走。我们希望手感满足四条："],
    [12, "① 手感可调，想多重就多重；② 平转解耦，推工具尖只平移，拧它只转动；"],
    [25, "③ 软硬可调，刚度从很硬一直调到零；④ 安全，碰硬不抖、挡住松手不弹，断线也停得住。"],
    [40, "阻抗碰硬很稳，可惯量是机械臂自己的，平动转动还缠在一起；导纳惯量随便定，可碰硬会弹、杆身被碰会硬顶。"],
    [58.5, "两个工具各缺一块，那就把它们串起来用；后面再一条条解决平转解耦、跟手和安全的细节。"],
  ]);
}

/** 手拉：0.3–2.3 s，前后各 0.1 s 渐变 */
const PULL = 8, T1 = 4;
const pull = (t: number) => PULL * clamp((t - 0.3) / 0.1, 0, 1) * clamp((2.3 - t) / 0.1, 0, 1);
/** 外环刚度 150 N/m，阻尼按临界跟着质量走 */
const K_OUT = 150;
const ROWS = ([[1, PURPLE], [5, BROWN]] as const).map(([mv, color]) => ({
  mv, color, frames: cascade({ mv, k: K_OUT, d: 2 * Math.sqrt(mv * K_OUT), hand: pull }, T1, DT),
}));
const LEAD = 1000 * (ROWS[0].frames[200].p - ROWS[0].frames[200].pr);

export function cas_springs(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "串级：两根弹簧夹一个滑块");
  goalChip(fig, [0, 3], fade(t, 0.3));
  const go = fade(t, 37.5), time = T1 * clamp((t - 37.5) / 12.0, 0, 1), k = Math.round(time / DT);
  const c = chart(fig, [0.06, 0.17, 0.46, 0.12], [0, T1], [0, 90], "时间 (s)", "离开目标（mm）", go);
  c.rect(0.3, 0, 2.0, 90, { fc: "#f2f2f2", alpha: go });
  c.text(1.3, 90, `手拉 ${PULL} N`, { size: 13, color: "#888888", ha: "center", va: "top", alpha: go });
  c.text(T1, 90, "实线：末端　虚线：虚拟滑块", { size: 13, color: "#666666", ha: "right", va: "top", alpha: go });
  ROWS.forEach(({ mv, color, frames }, i) => {
    const y0 = 0.60 - 0.24 * i, o: SliderOpts = { u: 0.02, x0: 0, force: t > 37.5 ? pull(time) : 0 };
    const ax = fig.panel([0.03, y0, 0.53, 0.21], [-0.03, 0.23], [-0.03, 0.035]);
    const f = frames[k], lab = fade(t, 0.3);
    drawSlider(ax, f, 0, o);
    ax.text(0, -0.03, "目标", { size: 13, color: "#888888", ha: "center", alpha: lab });
    ax.text(virtualX(f, o), -0.03, "虚拟滑块", { size: 13, color: BLUE, ha: "center", alpha: lab });
    ax.text(realX(f, o), -0.03, "末端", { size: 13, color: "#666666", ha: "center", alpha: lab });
    if (i === 0) {
      ax.text(virtualX(f, o) / 2, 0.016, "外环", { size: 13, color: BLUE, ha: "center", alpha: fade(t, 15.0) });
      ax.text((virtualX(f, o) + realX(f, o)) / 2, 0.016, "内环", { size: 13, color: GREEN, ha: "center", alpha: fade(t, 25.0) });
    }
    txt(fig, 0.04, y0 + 0.19, `$m_{\\mathit{v}} = ${mv}$ kg`, 16, go, color);
    if (t > 37.5) {
      c.line(frames.slice(0, k + 1).map((s, n) => [n * DT, 1000 * s.p]), { color, lw: 2, alpha: go });
      c.line(frames.slice(0, k + 1).map((s, n) => [n * DT, 1000 * s.pr]), { color, lw: 1.5, ls: "--", alpha: go });
    }
  });

  tagged(fig, 0.58, 0.80, "问题", "① 要惯量可调，④ 要碰硬东西稳", 15, fade(t, 0.3));
  tagged(fig, 0.58, 0.75, "想法", "外环导纳管手感，内环阻抗管安全", 15, fade(t, 8.0));
  txt(fig, 0.58, 0.685, "外环 · 导纳：算虚拟滑块", 16, fade(t, 15.0), BLUE);
  boxed(fig, 0.59, 0.63, "$m_{\\mathit{v}}\\,\\dot v_{\\text{ref}} + D_{\\text{out}}\\,v_{\\text{ref}} + K_{\\text{out}}\\,(p_{\\text{ref}} - p_t) = F$", 15, BLUE, fade(t, 15.0));
  txt(fig, 0.58, 0.56, "内环 · 阻抗：把末端拉过去", 16, fade(t, 25.0), GREEN);
  boxed(fig, 0.59, 0.505, "$F_{\\text{in}} = K_{\\text{in}}\\,(p_{\\text{ref}} - p) + D_{\\text{in}}\\,(v_{\\text{ref}} - v)$", 15, GREEN, fade(t, 25.0));
  txt(fig, 0.60, 0.445, "$\\tau = J^\\top F_{\\text{in}}$：不用逆运动学", 14, fade(t, 30.0), "#444444");
  tagged(fig, 0.58, 0.375, "效果", "虚拟质量 1 kg 轻快，5 kg 沉稳", 15, fade(t, 41.0));
  txt(fig, 0.60, 0.33, `真实末端只有 ${M_REAL} kg：手感全由外环决定`, 14, fade(t, 46.0), "#444444");
  tagged(fig, 0.58, 0.265, "代价", "末端跟不上虚拟滑块", 15, fade(t, 52.5));
  txt(fig, 0.60, 0.22, "内环刚度有限：差一段才出得了力，差 $K_{\\text{in}}^{-1}F$", 14, fade(t, 55.0), "#444444");
  txt(fig, 0.60, 0.18, `${PULL} N ÷ ${K_IN} N/m = ${fmt(LEAD, 0)} mm（实线与虚线之差）`, 14, fade(t, 60.0), "#444444");
  captions(fig, t, [
    [0.3, "既想惯量可调（①），又想碰硬也稳（④）：导纳管得了前者，阻抗管得了后者，那就把两个串起来。"],
    [15, "外环是导纳：读力传感器，按我们定的质量、阻尼、刚度，算出虚拟滑块该在哪里、走多快。"],
    [25, "内环是阻抗：较硬但有弹性的弹簧阻尼器把真实末端拉向虚拟滑块，再乘 $J^\\top$ 变成关节力矩。"],
    [37.5, `同样拉 ${PULL} N，虚拟质量 1 kg 的跟手轻快，5 kg 的慢慢才跟上；真实末端其实只有 ${M_REAL} kg。`],
    [52.5, `不过末端总跟不上虚拟滑块：内环刚度有限，得差一段才出得了力，差 $K_{\\text{in}}^{-1}F$ = ${PULL} N ÷ ${K_IN} N/m = ${fmt(LEAD, 0)} mm。`],
  ]);
}

/** 单根杆、目标在硬墙后：普通导纳（位置环 kp = 1200）先演一遍，再换串级（内环 k_in = 40） */
const KIN = 40, TH0 = 0.3, TH_W = 0.9, MISS = 0.5, TH_D = TH_W + MISS, T2 = 4;
const CONTACT = ([[KP, "普通导纳 · 硬位置环", RED, 9.5], [KIN, "串级 · 软内环", PURPLE, 24.0]] as const)
  .map(([kp, name, color, start]): [number[][], string, Color, number] => [joint("admittance", TH0, TH_D, wall(TH_W, 2000, 10), T2, kp), name, color, start]);

export function cas_contact(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "碰硬东西：内环有弹性");
  goalChip(fig, [3], fade(t, 0.3));
  const g = fade(t, 9.5);
  const c = chart(fig, [0.06, 0.19, 0.46, 0.11], [0, T2], [0, 70], "仿真时间 (s)", "关节角 $\\theta$（°）", g);
  c.line([[0, deg(TH_W)], [T2, deg(TH_W)]], { ls: "--", color: "#999999", lw: 1, alpha: g });
  c.text(T2, deg(TH_W), "墙", { size: 13, color: "#888888", ha: "left", va: "center", alpha: g });
  CONTACT.forEach(([frames, name, color, start], i) => {
    const x0 = 0.03 + 0.265 * i, time = T2 * clamp((t - start) / 8.0, 0, 1), k = Math.round(time / DT), [th, , thc] = frames[k];
    const a = i ? fade(t, 20.0) : fade(t, 0.3);
    if (a <= 0) return;
    const ax = fig.panel([x0, 0.40, 0.25, 0.42], [-0.45, 1.1], [-0.15, 1.2]);
    drawRod(ax, TH_D, BLUE, 0.25 * a);
    block(ax, TH_W, TH_W, 0.1, "#dddddd", "#999999");
    drawBase(ax, a);
    ax.line([[0, 0], [Math.cos(thc), Math.sin(thc)]], { color, lw: 2.5, ls: "--", alpha: 0.7 * a });
    drawRod(ax, th, color, a);
    txt(fig, x0 + 0.125, 0.37, name, 16, a, color, { ha: "center" });
    if (t > start) c.line(frames.slice(0, k + 1).map((s, n) => [n * DT, deg(s[0])]), { color, lw: 2, alpha: g });
  });
  txt(fig, 0.58, 0.80, "单根杆，目标在硬墙后（蓝色虚影）", 15, fade(t, 0.3), "#444444");
  tagged(fig, 0.58, 0.745, "问题", "普通导纳：在墙上来回弹", 15, fade(t, 9.5));
  tagged(fig, 0.58, 0.70, "原因", "墙硬、位置环也硬：外环总慢一拍", 15, fade(t, 13.0));
  tagged(fig, 0.58, 0.64, "解法", "内环换成有弹性的阻抗", 15, fade(t, 20.0));
  txt(fig, 0.60, 0.595, `$k_{\\text{in}} = ${KIN}$，只有位置环 $k_{\\mathit{p}} = ${KP}$ 的 1/${KP / KIN}`, 14, fade(t, 20.0), "#444444");
  txt(fig, 0.60, 0.55, "内环弹簧和墙串联：外环推的是一根软弹簧", 14, fade(t, 26.0), "#444444");
  tagged(fig, 0.58, 0.485, "效果", "弹一下就贴住墙", 15, fade(t, 33.5));
  txt(fig, 0.60, 0.44, "虚线：虚拟杆停在墙里一点，靠内环压着墙", 14, fade(t, 36.0), "#444444");
  tagged(fig, 0.58, 0.37, "问题", "传感器测不到：杆身被碰、断线", 15, fade(t, 43.5));
  txt(fig, 0.60, 0.325, `差 ${MISS} rad，只剩底层顶住的力矩：`, 14, fade(t, 47.0), "#444444");
  ([["位置环", KP, RED, 49.0], ["串级", KIN, PURPLE, 51.0], ["纯阻抗", K1, GREEN, 54.0]] as const).forEach(([name, kk, color, at], r) => {
    const y = 0.28 - 0.04 * r;
    txt(fig, 0.62, y, name, 15, fade(t, at), color);
    txt(fig, 0.71, y, `$${kk} \\times ${MISS}$ = ${fmt(kk * MISS, 0)} N·m`, 15, fade(t, at), color);
  });
  captions(fig, t, [
    [0.3, "安全的第一条是碰硬不抖。还是单根杆，目标设在墙后，先看普通导纳会怎样。"],
    [9.5, "它在墙上来回弹，停不下来：墙很硬，位置环也很硬，外环按力改位置总慢一拍。"],
    [20, `那就把内环换成有弹性的阻抗，刚度只有位置环的 1/${KP / KIN}；内环弹簧和墙串在一起，外环推的就成了软弹簧。`],
    [33.5, "这下弹一下就贴住墙停住了。虚线是虚拟杆，停在墙里一点，靠内环弹簧压着墙。"],
    [43.5, `传感器测不到时（杆身被碰、断线）只剩底层在顶：位置环 ${fmt(KP * MISS, 0)} N·m，串级只有 ${fmt(KIN * MISS, 0)} N·m，纯阻抗 ${fmt(K1 * MISS, 0)} N·m。`],
  ]);
}
