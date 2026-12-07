// 节点「导纳 + 阻抗串级」的场景动画：四个目标与两种老办法的对照、外环和内环各管什么、两根弹簧夹一个虚拟滑块（一维）、单根杆碰硬墙时先看问题再看串级
import { blockDiag, BLUE, boxed, captions, chart, fmt, GRAY, GREEN, header, ORANGE, PURPLE, RED, tagged, txt } from "@/engine/draw";
import type { Color, Fig, Vec } from "@/engine/fig";
import { clamp, deg, fade } from "@/engine/math";
import { poseSprings } from "@/models/arm3";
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
  txt(fig, 0.62, 0.52, "笛卡尔阻抗", 15, tb, GREEN, { weight: "bold" });
  txt(fig, 0.80, 0.52, "导纳（位置环）", 15, fade(t, 48.0), BLUE, { weight: "bold" });
  fig.full.line([[0.42, 0.497], [0.97, 0.497]], { color: "#cccccc", lw: 1, alpha: tb });
  TOOLS.forEach((row, i) => {
    const y = 0.47 - 0.045 * i;
    txt(fig, 0.43, y, `${NUM[i]} ${GOALS[i][0]}`, 14, tb, PURPLE);
    row.forEach(([s, ok], j) => txt(fig, j ? 0.80 : 0.62, y, `${ok ? "✓" : "✗"} ${s}`, 13, fade(t, j ? 48.0 : 41.0), ok ? GREEN : RED));
  });
  txt(fig, 0.42, 0.265, "各缺一块 → 把两者串起来", 17, fade(t, 58.5), PURPLE, { weight: "bold" });
  txt(fig, 0.42, 0.22, "接下来：外环、内环各管什么 → 平转解耦（②）→ 速度前馈（①）→ 落地细节（③④）", 13, fade(t, 62.0), "#666666");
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

/** 整条链路，外环、内环在同一个 200 Hz 循环里；第 focus 个方框加粗，其余淡一些 */
function loopStrip(fig: Fig, focus: number, alpha: number) {
  if (alpha <= 0) return;
  const ax = fig.full, y0 = 0.725, h = 0.06, ym = y0 + h / 2;
  ax.rect(0.2, 0.695, 0.53, 0.135, { fill: false, ec: "#999999", lw: 1.2, ls: "--", alpha });
  txt(fig, 0.205, 0.815, "同一个 200 Hz 循环", 12, alpha, "#888888");
  ([[0.04, 0.13, "力传感器", PURPLE], [0.23, 0.38, "外环 · 导纳", BLUE], [0.55, 0.70, "内环 · 阻抗", GREEN], [0.81, 0.96, "电机 · 机械臂", GRAY]] as const).forEach(([x0, x1, name, color], i) => {
    const on = i === focus, a = alpha * (on ? 1 : 0.5);
    ax.rect(x0, y0, x1 - x0, h, { fc: "#ffffff", ec: color, lw: on ? 2.5 : 1.2, alpha: a });
    txt(fig, (x0 + x1) / 2, ym, name, on ? 16 : 14, a, color, on ? { ha: "center", weight: "bold" } : { ha: "center" });
  });
  for (const [x0, x1] of [[0.13, 0.23], [0.38, 0.55], [0.70, 0.81]]) ax.arrow([x0, ym], [x1 - x0, 0], "#666666", { lw: 1.6, ms: 10, alpha });
  txt(fig, 0.18, ym + 0.025, "$F,\\ \\tau$", 13, alpha, "#444444", { ha: "center" });
  txt(fig, 0.465, ym + 0.025, "在哪 $p_{\\text{ref}},\\ R_{\\text{ref}}$", 13, alpha, "#444444", { ha: "center" });
  txt(fig, 0.465, ym - 0.025, "多快 $v_{\\text{ref}},\\ \\omega_{\\text{ref}}$", 13, alpha, "#444444", { ha: "center" });
  txt(fig, 0.755, ym + 0.025, "关节力矩", 13, alpha, "#444444", { ha: "center" });
  ax.line([[0.885, y0], [0.885, 0.68], [0.625, 0.68]], { color: "#999999", lw: 1.4, alpha });
  ax.arrow([0.625, 0.68], [0, y0 - 0.68], "#999999", { lw: 1.4, ms: 9, alpha });
  txt(fig, 0.755, 0.665, "关节角 → 末端 $p,\\ R,\\ v,\\ \\omega$", 12, alpha, "#666666", { ha: "center" });
}

export function cas_outer(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "外环：导纳推一个虚拟滑块");
  goalChip(fig, [0, 2], fade(t, 0.3));
  loopStrip(fig, 1, fade(t, 0.3));
  const time = T1 * clamp((t - 25.0) / 12.0, 0, 1), f = ROWS[0].frames[Math.round(time / DT)], push = t > 25.0 ? pull(time) : 0;
  const o: SliderOpts = { u: 0.02, x0: 0, force: push }, a = fade(t, 0.3), xv = virtualX(f, o), xr = realX(f, o);
  const ax = fig.panel([0.03, 0.38, 0.53, 0.25], [-0.03, 0.23], [-0.03, 0.045]);
  drawSlider(ax, f, 0, o);
  ax.text(0, -0.03, "目标", { size: 13, color: "#888888", ha: "center", alpha: a });
  ax.text(xv, -0.03, "虚拟滑块 $m_{\\mathit{v}}$", { size: 13, color: BLUE, ha: "center", alpha: a });
  ax.text(xr, -0.03, "末端", { size: 13, color: "#666666", ha: "center", alpha: a });
  ax.text(xv / 2, 0.016, "外环 $K_{\\text{out}},\\ D_{\\text{out}}$", { size: 13, color: BLUE, ha: "center", alpha: fade(t, 22.0) });
  ax.text((xv + xr) / 2, 0.016, "内环", { size: 13, color: "#999999", ha: "center", alpha: fade(t, 22.0) });
  const fa = Math.min(1, (2 * push) / PULL);
  ax.line([[xr, 0.03], [xv, 0.03]], { color: BLUE, lw: 1.8, ls: "--", alpha: fa });
  ax.arrow([xv, 0.03], [0, -0.016], BLUE, { lw: 1.8, ms: 11, alpha: fa });
  ax.text((xv + xr) / 2, 0.033, "测到的 $F$ 推的是虚拟滑块", { size: 13, color: BLUE, ha: "center", va: "bottom", alpha: fa });
  const m = fade(t, 38.0);
  txt(fig, 0.05, 0.285, "虚拟惯量 $M_{\\text{v}} =$", 17, m);
  blockDiag(fig, 0.195, 0.34, "$m_{\\mathit{v}}\\mathbf{I}$", "$I_{\\mathit{v}}\\mathbf{I}$", 0.075, 0.055, 17, m);
  txt(fig, 0.355, 0.3125, "← 平动", 14, m, "#666666");
  txt(fig, 0.355, 0.2575, "← 转动", 14, m, "#666666");
  txt(fig, 0.05, 0.20, "交叉块是 0；阻尼 $D_{\\text{out}}$、刚度 $K_{\\text{out}}$ 也一样分块", 14, fade(t, 40.0), "#444444");

  txt(fig, 0.58, 0.625, "外环 · 导纳：在软件里推一个虚拟滑块", 16, fade(t, 22.0), BLUE, { weight: "bold" });
  txt(fig, 0.58, 0.585, "测到的 $F$、$\\tau$ 先搬到工具尖（见「平转解耦」）", 14, fade(t, 24.0), "#444444");
  txt(fig, 0.58, 0.525, "平动", 14, fade(t, 27.0), "#666666");
  boxed(fig, 0.62, 0.525, "$m_{\\mathit{v}}\\,\\dot v_{\\text{ref}} + D_{\\text{out}}\\,v_{\\text{ref}} + K_{\\text{out}}\\,(p_{\\text{ref}} - p_t) = F$", 14, BLUE, fade(t, 27.0));
  txt(fig, 0.58, 0.46, "转动", 14, fade(t, 31.0), "#666666");
  boxed(fig, 0.62, 0.46, "$I_{\\mathit{v}}\\,\\dot\\omega_{\\text{ref}} + \\cdots = \\tau$", 14, BLUE, fade(t, 31.0));
  txt(fig, 0.80, 0.46, "扭转阻尼、扭簧同理", 13, fade(t, 31.0), "#666666");
  txt(fig, 0.58, 0.395, "两套方程各算各的，参数全是我们定的标量：", 14, fade(t, 38.0), "#444444");
  txt(fig, 0.60, 0.35, "质量想轻就轻、想重就重 → ① 手感可调", 14, fade(t, 41.0), PURPLE);
  txt(fig, 0.60, 0.305, "刚度从很硬一直调到零 → ③ 软硬可调", 14, fade(t, 45.0), PURPLE);
  txt(fig, 0.58, 0.24, "输出：在哪 $p_{\\text{ref}}, R_{\\text{ref}}$，多快 $v_{\\text{ref}}, \\omega_{\\text{ref}}$ → 内环", 14, fade(t, 54.5), "#444444");
  txt(fig, 0.58, 0.195, "它不碰电机：不管真臂多重、姿态怎么变", 14, fade(t, 58.0), "#444444");
  captions(fig, t, [
    [0.3, "整条链路：力传感器测到力和力矩 → 外环算虚拟滑块 → 内环算关节力矩 → 电机；两个环在同一个 200 Hz 循环里算完。"],
    [22, "外环是导纳：在软件里养着一个虚拟滑块，测到的力先搬到工具尖再推它；平动、转动各一套质量—阻尼—弹簧方程。"],
    [38, "参数全是我们定的标量，两套方程没有交叉项，写成矩阵就是块对角：质量随便定，刚度能一直调到零。"],
    [54.5, "外环只算虚拟滑块在哪、走多快，交给内环；它不碰电机，不管真臂多重、姿态怎么变。"],
  ]);
}

export function cas_inner(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "内环：就是笛卡尔阻抗");
  goalChip(fig, [1, 3], fade(t, 0.3));
  loopStrip(fig, 2, fade(t, 0.3));
  const a = fade(t, 0.3), ax = fig.panel([0.03, 0.17, 0.52, 0.47], [-0.3, 1.45], [-0.2, 1.05]);
  poseSprings(ax, BLUE, "虚拟滑块", a, a, a);

  txt(fig, 0.58, 0.635, "内环 · 阻抗：就是笛卡尔阻抗", 16, a, GREEN, { weight: "bold" });
  boxed(fig, 0.59, 0.578, "$F = K_{\\mathit{v}}\\,(p_{\\text{ref}} - p) + D_{\\mathit{v}}\\,(v_{\\text{ff}} - v)$", 14, GREEN, a);
  boxed(fig, 0.59, 0.508, "$\\tau = K_\\omega\\,e_{\\mathit{r}} + D_\\omega\\,(\\omega_{\\text{ff}} - \\omega)$", 14, GREEN, a);
  txt(fig, 0.86, 0.508, "$e_{\\mathit{r}}$：姿态差", 13, a, "#666666");
  txt(fig, 0.58, 0.425, "$K_{\\text{in}} =$", 16, a);
  blockDiag(fig, 0.645, 0.47, "$K_{\\mathit{v}}$", "$K_\\omega$", 0.05, 0.045, 15, a);
  txt(fig, 0.77, 0.425, "$D_{\\text{in}} =$", 16, a);
  blockDiag(fig, 0.835, 0.47, "$D_{\\mathit{v}}$", "$D_\\omega$", 0.05, 0.045, 15, a);
  txt(fig, 0.58, 0.35, "$\\tau_{\\text{joint}} = J^\\top (F,\\ \\tau) + \\tau_{\\text{g}} + \\tau_{\\text{f}}$", 14, a, "#444444");
  txt(fig, 0.58, 0.30, "不同的只有一处：弹簧另一头拴在虚拟滑块上，", 14, fade(t, 11.0), PURPLE);
  txt(fig, 0.60, 0.26, "阻尼的目标速度换成外环送来的 $v_{\\text{ff}}$、$\\omega_{\\text{ff}}$", 14, fade(t, 15.0), PURPLE);
  txt(fig, 0.58, 0.215, "被 $\\Lambda$ 带歪？手感交给外环，内环只管拉过去", 14, fade(t, 25.0), "#444444");
  txt(fig, 0.58, 0.17, `默认 $K_{\\mathit{v}}$ = ${K_IN} N/m、$K_\\omega$ ≈ 20 N·m/rad：跟得上又不硬顶`, 13, fade(t, 35.5), "#444444");
  captions(fig, t, [
    [0.3, "内环就是笛卡尔阻抗：每个方向独立算 PD，合成末端的力和力矩，乘 $J^\\top$ 变成关节力矩。"],
    [11, "不同的只有一处：弹簧另一头拴在外环算出来的虚拟滑块上，阻尼的目标速度也换成外环送来的速度。"],
    [25, "上一节说它一动起来就被 $\\Lambda$ 带歪，这回不怕：手感由外环定，内环只管把末端拉过去。"],
    [35.5, `内环默认 ${K_IN} N/m、约 20 N·m/rad：硬到能拉着末端跟上虚拟滑块，软到碰了东西不硬顶。`],
  ]);
}

export function cas_springs(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "一维试一试：手感由外环定");
  goalChip(fig, [0], fade(t, 0.3));
  const go = fade(t, 8.0), time = T1 * clamp((t - 8.0) / 12.0, 0, 1), k = Math.round(time / DT);
  const c = chart(fig, [0.06, 0.17, 0.46, 0.12], [0, T1], [0, 90], "时间 (s)", "离开目标（mm）", go);
  c.rect(0.3, 0, 2.0, 90, { fc: "#f2f2f2", alpha: go });
  c.text(1.3, 90, `手拉 ${PULL} N`, { size: 13, color: "#888888", ha: "center", va: "top", alpha: go });
  c.text(T1, 90, "实线：末端　虚线：虚拟滑块", { size: 13, color: "#666666", ha: "right", va: "top", alpha: go });
  ROWS.forEach(({ mv, color, frames }, i) => {
    const y0 = 0.60 - 0.24 * i, o: SliderOpts = { u: 0.02, x0: 0, force: t > 8.0 ? pull(time) : 0 };
    const ax = fig.panel([0.03, y0, 0.53, 0.21], [-0.03, 0.23], [-0.03, 0.035]);
    const f = frames[k], lab = fade(t, 0.3);
    drawSlider(ax, f, 0, o);
    ax.text(0, -0.03, "目标", { size: 13, color: "#888888", ha: "center", alpha: lab });
    ax.text(virtualX(f, o), -0.03, "虚拟滑块", { size: 13, color: BLUE, ha: "center", alpha: lab });
    ax.text(realX(f, o), -0.03, "末端", { size: 13, color: "#666666", ha: "center", alpha: lab });
    if (i === 0) {
      ax.text(virtualX(f, o) / 2, 0.016, "外环", { size: 13, color: BLUE, ha: "center", alpha: lab });
      ax.text((virtualX(f, o) + realX(f, o)) / 2, 0.016, "内环", { size: 13, color: GREEN, ha: "center", alpha: lab });
    }
    txt(fig, 0.04, y0 + 0.19, `$m_{\\mathit{v}} = ${mv}$ kg`, 16, go, color);
    if (t > 8.0) {
      c.line(frames.slice(0, k + 1).map((s, n) => [n * DT, 1000 * s.p]), { color, lw: 2, alpha: go });
      c.line(frames.slice(0, k + 1).map((s, n) => [n * DT, 1000 * s.pr]), { color, lw: 1.5, ls: "--", alpha: go });
    }
  });

  txt(fig, 0.58, 0.80, "目标 —外环— 虚拟滑块 —内环— 末端", 15, fade(t, 0.3), "#444444");
  txt(fig, 0.58, 0.75, `外环刚度 ${K_OUT} N/m，内环 ${K_IN} N/m；同样拉 ${PULL} N`, 14, fade(t, 6.0), "#444444");
  tagged(fig, 0.58, 0.68, "效果", "虚拟质量 1 kg 轻快，5 kg 沉稳", 15, fade(t, 12.5));
  txt(fig, 0.60, 0.635, `真实末端只有 ${M_REAL} kg：手感全由外环决定`, 14, fade(t, 16.0), "#444444");
  tagged(fig, 0.58, 0.565, "代价", "末端跟不上虚拟滑块", 15, fade(t, 24.5));
  txt(fig, 0.60, 0.52, "内环刚度有限：差一段才出得了力，差 $K_{\\text{in}}^{-1}F$", 14, fade(t, 27.0), "#444444");
  txt(fig, 0.60, 0.48, `${PULL} N ÷ ${K_IN} N/m = ${fmt(LEAD, 0)} mm（实线与虚线之差）`, 14, fade(t, 32.0), "#444444");
  txt(fig, 0.60, 0.42, "换来的是：碰到硬东西有弹性可退（下一段）", 14, fade(t, 40.0), "#444444");
  captions(fig, t, [
    [0.3, `两个环都搭好了，用一维试一下：目标、外环、虚拟滑块、内环、末端排成一串，同样拉 ${PULL} N。`],
    [12.5, `虚拟质量 1 kg 的跟手轻快，5 kg 的慢慢才跟上；真实末端其实只有 ${M_REAL} kg，手感全由外环决定。`],
    [24.5, `不过末端总跟不上虚拟滑块：内环刚度有限，得差一段才出得了力，差 $K_{\\text{in}}^{-1}F$ = ${PULL} N ÷ ${K_IN} N/m = ${fmt(LEAD, 0)} mm。`],
    [40, "牺牲这一点定位精度，换来的是碰到硬东西时有弹性可退，下一段就看这个。"],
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
