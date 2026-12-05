// 节点「实用 IK」的场景动画：从哪里出发（跳变 vs 记忆）、零空间拉回、工程细节
import { caption, chart, fmt, GRAY, GREEN, header, RED, txt } from "@/engine/draw";
import type { Fig, Vec } from "@/engine/fig";
import { add, clamp, deg, fade, last, linspace, mul, norm, sub } from "@/engine/math";
import { drawChain, ikStep, L3, target, tipN } from "@/models/planar";

const { sin, cos, PI } = Math;

/** 从 q 出发迭代 iters 次；给了 ref 时加零空间拉回 0.05·(ref − q) */
function solve(q: Vec, goal: Vec, iters: number, lam: number, ref?: Vec): Vec {
  for (let k = 0; k < iters; k++) q = ikStep(L3, q, goal, lam, ref && mul(sub(ref, q), 0.05));
  return q;
}

/** 左右两个画布：[轨迹, 标题, 颜色, 左边界] */
type Side = [Vec[], string, string, number];
const panel = (fig: Fig, x: number) => fig.panel([x, 0.33, 0.285, 0.45], [-1.5, 1.6], [-0.3, 1.95]);

// ---------- 从哪里出发：每帧从参考姿态 vs 从上一帧 ----------

const REF_A: Vec = [1.2, -1.2, -0.6];
const START = tipN(L3, REF_A), END: Vec = [-1.08, 1.04];
const STEPS = 120;
const goalAt = (k: number) => add(START, mul(sub(END, START), k / STEPS));

function sweep(fromRef: boolean): Vec[] {
  const qs = [REF_A];
  for (let k = 1; k <= STEPS; k++) qs.push(fromRef ? solve(REF_A, goalAt(k), 30, 0.05) : solve(qs[k - 1], goalAt(k), 3, 0.05));
  return qs;
}
const RESET = sweep(true), MEMORY = sweep(false);
/** 每帧各关节转角的最大值（rad） */
const perFrame = (qs: Vec[]) => qs.map((q, k) => (k ? Math.max(...q.map((v, i) => Math.abs(Math.atan2(sin(v - qs[k - 1][i]), cos(v - qs[k - 1][i]))))) : 0));
const MOVE_R = perFrame(RESET), MOVE_M = perFrame(MEMORY);
const JK = MOVE_R.indexOf(Math.max(...MOVE_R));

export function ik_memory(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "每一帧从哪里开始迭代？");
  // 跳变那一帧放在 t = 13 s
  const k = t < 13 ? Math.floor(JK * clamp((t - 2.0) / 11.0, 0, 0.999)) : JK + Math.round((STEPS - JK) * clamp((t - 13.0) / 7.0, 0, 1));
  const sides: Side[] = [[RESET, "每帧从参考姿态出发", RED, 0.01], [MEMORY, "从上一帧的解出发（记忆）", GREEN, 0.295]];
  for (const [qs, title, color, x] of sides) {
    const ax = panel(fig, x);
    ax.line([START, END], { ls: ":", color: "#bbbbbb", lw: 1.2 });
    for (let j = 0; j < k; j += 10) drawChain(ax, L3, qs[j], { alpha: 0.1, base: false, color, lw: 6 });
    if (qs === RESET && k >= JK) {
      const flash = 1 - fade(t, 21.5, 2.0);
      drawChain(ax, L3, RESET[JK - 1], { alpha: 0.6 * flash, base: false, color: RED, lw: 5 });
      const elbow = tipN(L3.slice(0, 2), RESET[JK - 1].slice(0, 2));
      ax.text(elbow[0], elbow[1] + 0.12, `跳变：一帧转了 ${fmt(deg(MOVE_R[JK]), 0)}°`, { size: 15, color: RED, ha: "center", va: "bottom", alpha: flash });
    }
    drawChain(ax, L3, qs[k]);
    target(ax, goalAt(k));
    fig.text(x + 0.1425, 0.80, title, { size: 17, color, ha: "center", va: "center", alpha: fade(t, 0.3) });
  }
  const g = fade(t, 2.0);
  const c = chart(fig, [0.07, 0.165, 0.45, 0.11], [0, STEPS], [0, 180], "帧", "每帧最大关节转角（°）", g);
  c.line(MOVE_R.slice(0, k + 1).map((m, j) => [j, Math.min(180, deg(m))]), { color: RED, lw: 1.8, alpha: g });
  c.line(MOVE_M.slice(0, k + 1).map((m, j) => [j, deg(m)]), { color: GREEN, lw: 1.8, alpha: g });
  txt(fig, 0.60, 0.79, "目标每帧都在动，每帧都要解一次 IK", 17, fade(t, 0.3));
  txt(fig, 0.60, 0.71, "每帧从固定的参考姿态出发：", 17, fade(t, 2.0), RED);
  txt(fig, 0.62, 0.65, "结果只取决于目标，看起来很干净", 16, fade(t, 3.0));
  txt(fig, 0.62, 0.59, "但解会从一支跳到另一支 → 手臂猛甩", 16, fade(t, 11.0), RED);
  txt(fig, 0.60, 0.49, "从上一帧的解出发（记忆）：", 17, fade(t, 21.5), GREEN);
  txt(fig, 0.62, 0.43, "每帧只差一点点，迭代 2~3 次就够", 16, fade(t, 22.0));
  txt(fig, 0.62, 0.37, "关节连续、平滑；代价：姿态会慢慢“漂”", 16, fade(t, 24.0));
  if (t < 11) {
    caption(fig, "目标（橙色十字）沿虚线走。左边每帧都从同一个参考姿态开始迭代，右边从上一帧的结果开始。", fade(t, 0.3));
  } else if (t < 21.5) {
    caption(fig, "左边：目标走到某处，迭代收敛到了另一支解，一帧之内关节转了大半圈——\n真机上手臂会猛甩，可能撞坏夹爪。");
  } else {
    caption(fig, "右边：从上一帧出发，相当于给求解器加上记忆，关节连续变化。\n代价是没有东西把姿态拉回来，它会慢慢漂走。");
  }
}

// ---------- 零空间拉回 ----------

const REF_B: Vec = [1.08, -1.03, -0.94];
const CENTER: Vec = [0.81, 0.68], RADIUS = 0.55, PER_LOOP = 120, LOOPS = 5;
const P0 = tipN(L3, REF_B);
const TH0 = Math.atan2(P0[1] - CENTER[1], P0[0] - CENTER[0]);
const circleAt = (k: number): Vec => add(CENTER, mul([cos(TH0 + (2 * PI * k) / PER_LOOP), sin(TH0 + (2 * PI * k) / PER_LOOP)], RADIUS));

function loops(pull: boolean): Vec[] {
  const qs = [REF_B];
  for (let k = 1; k <= PER_LOOP * LOOPS; k++) qs.push(solve(qs[k - 1], circleAt(k), 2, 0.02, pull ? REF_B : undefined));
  return qs;
}
const DRIFT = loops(false), HOLD = loops(true);
/** 每圈走完（目标回到起点）时与参考姿态的差：[圈数, 差] */
const loopEnds = (qs: Vec[]) => Array.from({ length: LOOPS + 1 }, (_, n) => [n, norm(sub(qs[n * PER_LOOP], REF_B))]);
const ENDS_DRIFT = loopEnds(DRIFT), ENDS_HOLD = loopEnds(HOLD);

export function ik_null(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "零空间：不动末端，把姿态拉回来");
  const k = Math.round(clamp((t - 1.0) / 33.0, 0, 1) * PER_LOOP * LOOPS);
  const sides: Side[] = [[DRIFT, "只靠记忆", RED, 0.01], [HOLD, "记忆 + 零空间拉回", GREEN, 0.295]];
  const circle = linspace(0, PER_LOOP, 121).map(circleAt);
  const done = Math.floor(k / PER_LOOP);
  for (const [qs, title, color, x] of sides) {
    const ax = panel(fig, x);
    ax.line(circle, { ls: ":", color: "#bbbbbb", lw: 1.2 });
    drawChain(ax, L3, REF_B, { alpha: 0.25, base: false, color: "#888888", lw: 5 });
    drawChain(ax, L3, qs[k]);
    target(ax, circleAt(k));
    fig.text(x + 0.1425, 0.80, title, { size: 17, color, ha: "center", va: "center", alpha: fade(t, 0.3) });
    const ends = qs === DRIFT ? ENDS_DRIFT : ENDS_HOLD;
    txt(fig, x + 0.03, 0.345, `走完 ${done} 圈：与参考姿态差 ${fmt(ends[done][1], 2)} rad`, 14, fade(t, 1.0), color);
  }
  const g = fade(t, 1.0);
  const c = chart(fig, [0.07, 0.165, 0.45, 0.11], [0, LOOPS], [0, last(ENDS_DRIFT)[1] * 1.15], "圈数", "每圈回到起点时的 $\\|q - q_{\\text{ref}}\\|$", g);
  for (const [ends, color] of [[ENDS_DRIFT, RED], [ENDS_HOLD, GREEN]] as const) {
    c.line(ends.slice(0, done + 1), { color, lw: 1.8, alpha: g });
    ends.slice(0, done + 1).forEach((p) => c.dot(p, { color, ms: 6, alpha: g }));
  }
  txt(fig, 0.60, 0.79, "灰色虚影：参考姿态 $q_{\\text{ref}}$", 16, fade(t, 0.3), GRAY);
  txt(fig, 0.60, 0.70, "零空间投影：", 17, fade(t, 8.5));
  txt(fig, 0.62, 0.62, "$\\Delta q = J^{+}e + (\\mathbf{I} - J^{+}J)\\,\\Delta q_{\\text{null}}$", 21, fade(t, 9.0));
  txt(fig, 0.62, 0.54, "$\\Delta q_{\\text{null}} = k\\,(q_{\\text{ref}} - q)$：往参考姿态拉", 17, fade(t, 12.0));
  txt(fig, 0.62, 0.45, "$J\\,(\\mathbf{I} - J^{+}J) = 0$：这部分不移动末端", 17, fade(t, 18.5));
  txt(fig, 0.62, 0.39, "→ 只改变姿态，不干扰主任务", 16, fade(t, 21.0), GREEN);
  if (t < 8.5) {
    caption(fig, "目标绕圈走五遍。只靠记忆（左）：每走完一圈，姿态都和上一圈不一样，越漂越远。", fade(t, 0.3));
  } else if (t < 18.5) {
    caption(fig, "在主任务的解 $J^+e$ 之外，再加一项投影到零空间的关节运动，把姿态往参考姿态拉。");
  } else if (t < 29.5) {
    caption(fig, "$\\mathbf{I} - J^{+}J$ 把任意关节运动里“会动末端”的部分去掉：\n剩下的只改变姿态，末端不动，所以不和主任务抢。");
  } else {
    caption(fig, "右边加了零空间拉回：转了五圈，姿态始终在参考姿态附近；左边越漂越远。");
  }
}

// ---------- 工程细节 ----------

export function ik_practice(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "调 IK 的工程细节");
  /** [文字, 字号, 出现时刻] */
  const lines: [string, number, number][] = [
    ["零空间拉回参考姿态：", 20, 0.5],
    ["•  阻尼伪逆投影 + 一直拉：拉力会“漏”到末端，稳态误差、收敛不了", 17, 1.5],
    ["•  加死区：偏离超过阈值 $d_0$ 才拉，偏得越远拉得越用力", 17, 11.0],
    ["•  只拉和肘有关的几个关节；个别关节可以无条件加偏好", 17, 14.0],
    ["约束：", 20, 19.0],
    ["•  限位：每次迭代后 $q \\leftarrow \\operatorname{clip}(q,\\ q_{\\min},\\ q_{\\max})$", 17, 19.5],
    ["•  限速：$|\\Delta \\mathit{q}_i| \\le \\dot{\\mathit{q}}_{i,\\max}\\,\\Delta t$，取范围内离目标最近的姿态", 17, 23.0],
    ["加权：", 20, 29.5],
    ["•  $\\min\\ (J\\Delta q - e)^\\top\\mathbf{W}\\,(J\\Delta q - e) + \\lambda^2\\|\\Delta q\\|^2$", 17, 30.0],
    ["•  位置权重大、姿态权重小：够不着时优先保证位置", 17, 32.0],
  ];
  lines.forEach(([line, size, start], k) => {
    txt(fig, size === 20 ? 0.06 : 0.08, 0.79 - 0.066 * k, line, size, fade(t, start), size === 20 ? "k" : "#333333");
  });
  const a = fade(t, 11.0);
  const c = chart(fig, [0.74, 0.55, 0.22, 0.20], [0, 1], [0, 1], "偏离 $d$", "拉力", a);
  c.line([[0, 0], [1, 0.8]], { ls: "--", color: GRAY, lw: 1.5, alpha: a });
  c.line([[0, 0], [0.35, 0], [1, 0.9]], { color: GREEN, lw: 2.5, alpha: a });
  c.line([[0.35, 0], [0.35, 0.08]], { color: GREEN, lw: 1, alpha: a });
  c.text(0.35, 0.1, "$d_0$", { size: 14, color: GREEN, ha: "center", va: "bottom", alpha: a });
  c.text(0.62, 0.68, "一直拉", { size: 13, color: GRAY, ha: "right", alpha: a });
  c.text(0.17, 0.03, "死区", { size: 13, color: GREEN, ha: "center", va: "bottom", alpha: a });
  if (t < 11) {
    caption(fig, "工程上投影常用带阻尼的伪逆 $J^{+}_{\\lambda} = J^\\top(JJ^\\top + \\lambda^2\\mathbf{I})^{-1}$ 来算，这时 $J(\\mathbf{I} - J^{+}_{\\lambda}J) \\ne 0$：\n" +
      "一直拉，拉力会漏到末端，末端停在目标旁边。", fade(t, 0.3));
  } else if (t < 19) {
    caption(fig, "偏离不大时不拉，偏得越远拉得越用力；只拉和肘有关的关节，别的关节专心跟踪目标。\n" +
      "个别关节还可以无条件加偏好，比如让大臂别往身体里收，避免手肘撞到身体。");
  } else if (t < 29.5) {
    caption(fig, "电机有最大速度：一帧之内每个关节最多转 $\\dot{\\mathit{q}}_{i,\\max}\\,\\Delta t$，\n在这个范围里找离 IK 解最近的姿态，下一帧继续追。");
  } else {
    caption(fig, "位置和姿态量纲不同，加权后够不着时先保证位置。");
  }
}
