// 节点「伪逆、奇异与阻尼」的场景动画：冗余与自运动、最小范数解、奇异与阻尼最小二乘
import { BLUE, boxed, caption, chart, fmt, GRAY, GREEN, header, ORANGE, PURPLE, RED, txt } from "@/engine/draw";
import type { Fig, Vec } from "@/engine/fig";
import { add, clamp, deg, dot, ease, eig2sym, fade, inv2, linspace, type Mat, matmul, matvec, mul, norm, sub, transpose, unit } from "@/engine/math";
import { arm2Canvas, drawArm2, fk2, ik2, jac2 } from "@/models/arm2";
import { drawChain, ikStep, jacN, L3, pinv, target, tipN } from "@/models/planar";

const { sin, cos, PI } = Math;

// ---------- 冗余：自运动 ----------

const QREF: Vec = [1.2, -1.2, -0.6];
const P_FIX = tipN(L3, QREF);

/** 2×3 雅可比的零空间方向（两行的叉积） */
function nullDir(q: Vec): Vec {
  const [[a, b, c], [d, e, f]] = jacN(L3, q);
  return unit([b * f - c * e, c * d - a * f, a * e - b * d]);
}

/** 末端固定在 P_FIX，沿零空间往两边各走 steps 步：[-steps, …, 0 (= QREF), …, +steps] */
function selfMotion(steps: number, h: number): Vec[] {
  const walk = (sign: number) => {
    const out: Vec[] = [];
    let q = QREF, prev = mul(nullDir(QREF), sign);
    for (let k = 0; k < steps; k++) {
      let n = nullDir(q);
      if (dot(n, prev) < 0) n = mul(n, -1);
      prev = n;
      q = ikStep(L3, add(q, mul(n, h)), P_FIX, 0);
      out.push(q);
    }
    return out;
  };
  return [...walk(-1).reverse(), QREF, ...walk(1)];
}
const SELF = selfMotion(60, 0.02);

export function ik_redundant(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "冗余：关节比任务多");
  const ax = arm2Canvas(fig);
  const ghosts = fade(t, 4.0);
  for (const k of [0, 30, 90, 120]) drawChain(ax, L3, SELF[k], { alpha: 0.18 * ghosts, base: false, color: BLUE });
  const q = SELF[Math.round(60 + 60 * sin((2 * PI * Math.max(0, t - 1.0)) / 8.0))];
  drawChain(ax, L3, q);
  target(ax, P_FIX);
  txt(fig, 0.04, 0.76, `$q$ = (${q.map((v) => fmt(deg(v), 0)).join("°, ")}°)，末端不动`, 16, fade(t, 1.0), "#555555");
  txt(fig, 0.58, 0.79, "三连杆：关节 $q \\in \\mathbb{R}^3$，任务 $p \\in \\mathbb{R}^2$", 18, fade(t, 0.3));
  txt(fig, 0.58, 0.72, "多 1 个自由度：末端不动，关节还能动（自运动）", 17, fade(t, 2.0), BLUE);
  txt(fig, 0.58, 0.62, "线性化 $J\\,\\Delta q = e$：$J$ 是 $2\\times 3$ 矩阵，没有逆", 18, fade(t, 12.0));
  txt(fig, 0.58, 0.55, "2 个方程、3 个未知数 → 无穷多个解", 17, fade(t, 13.5));
  txt(fig, 0.58, 0.45, "挑关节变化最小的那个：", 18, fade(t, 16.0));
  txt(fig, 0.60, 0.37, "$\\min\\ \\|\\Delta q\\|^2 \\quad \\text{s.t.}\\ \\ J\\,\\Delta q = e$", 22, fade(t, 16.5));
  txt(fig, 0.60, 0.29, "（满足约束的前提下，关节总共转得最少）", 15, fade(t, 16.5), "#666666");
  if (t < 12) {
    caption(fig, "三个关节只管平面上一个点：末端固定（橙色十字）时，手臂还能扭来扭去——这叫自运动。", fade(t, 0.3));
  } else {
    caption(fig, "$J$ 不是方阵，没有逆；满足 $J\\,\\Delta q = e$ 的解有无穷多个。需要一个准则挑一个：关节变化最小。");
  }
}

// ---------- 最小范数解 ----------

/** 示意：2 个关节、1 维任务，J = [0.8, 1.0]，e = 1 */
const A: Vec = [0.8, 1.0];
const FOOT = mul(A, 1 / dot(A, A));

export function ik_min_norm(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "最小范数解：伪逆 $J^+$");
  const ax = fig.panel([0.03, 0.16, 0.50, 0.66], [-0.9, 1.6], [-0.45, 1.75]);
  ax.arrow([-0.85, 0], [2.4, 0], "#888888", { lw: 1.2, ms: 10 });
  ax.arrow([0, -0.4], [0, 2.1], "#888888", { lw: 1.2, ms: 10 });
  ax.text(1.5, 0.06, "$\\Delta q_1$", { size: 18, ha: "right", va: "bottom" });
  ax.text(0.06, 1.68, "$\\Delta q_2$", { size: 18, va: "top" });
  const onLine = (x: number): Vec => [x, 1 - 0.8 * x];
  ax.line([onLine(-0.8), onLine(1.5)], { color: BLUE, lw: 3, alpha: fade(t, 0.5) });
  ax.text(-0.85, 1.25, "$J\\,\\Delta q = e$ 的所有解", { size: 17, color: BLUE, va: "top", alpha: fade(t, 0.5) });
  const slide = fade(t, 1.0) * (1 - fade(t, 5.0));
  if (slide > 0) {
    const p = onLine(1.2 - 1.6 * ease((t - 1.0) / 3.5));
    ax.line([[0, 0], p], { ls: "--", color: ORANGE, lw: 2, alpha: slide });
    ax.dot(p, { color: ORANGE, ms: 9, alpha: slide });
    ax.text(p[0] + 0.06, p[1] + 0.06, `$\\|\\Delta q\\|$ = ${fmt(norm(p), 2)}`, { size: 16, color: ORANGE, alpha: slide });
  }
  const r = 0.15 + (norm(FOOT) - 0.15) * ease((t - 5.0) / 6.0);
  ax.circle([0, 0], r, { fc: null, ec: GREEN, lw: 2, alpha: fade(t, 5.0) });
  const hit = fade(t, 11.0);
  ax.dot(FOOT, { color: GREEN, ms: 11, alpha: hit });
  ax.text(FOOT[0] + 0.08, FOOT[1] + 0.05, "最小范数解", { size: 17, color: GREEN, alpha: hit });
  const perp = fade(t, 13.0);
  if (perp > 0) {
    ax.arrow([0, 0], FOOT, PURPLE, { lw: 2.5, alpha: perp });
    const d = unit([1, -0.8]), n = unit(A), s = 0.07;
    ax.line([sub(FOOT, mul(n, s)), add(sub(FOOT, mul(n, s)), mul(d, s)), add(FOOT, mul(d, s))], { color: PURPLE, lw: 1.2, alpha: perp });
    ax.text(FOOT[0] * 0.5 - 0.06, FOOT[1] * 0.5 + 0.02, "沿 $J^\\top$", { size: 16, color: PURPLE, ha: "right", alpha: perp });
  }
  txt(fig, 0.58, 0.79, "以 2 个关节、1 维任务为例：解集是一条直线", 17, fade(t, 0.3));
  txt(fig, 0.58, 0.72, "最小范数解 = 原点到直线的垂足，方向沿 $J^\\top$", 17, fade(t, 13.0), PURPLE);
  txt(fig, 0.58, 0.62, "拉格朗日乘子：", 17, fade(t, 18.0));
  txt(fig, 0.60, 0.55, "$\\mathcal{L} = \\tfrac12\\|\\Delta q\\|^2 + \\vec\\mu^\\top(e - J\\,\\Delta q)$", 20, fade(t, 18.5));
  txt(fig, 0.60, 0.47, "$\\partial\\mathcal{L}/\\partial\\Delta q = 0 \\;\\Rightarrow\\; \\Delta q = J^\\top\\vec\\mu$", 20, fade(t, 21.0));
  txt(fig, 0.60, 0.39, "代入约束：$JJ^\\top\\vec\\mu = e \\;\\Rightarrow\\; \\vec\\mu = (JJ^\\top)^{-1}e$", 18, fade(t, 24.0));
  boxed(fig, 0.60, 0.29, "$\\Delta q = J^\\top(JJ^\\top)^{-1}e = J^{+}e$", 24, GREEN, fade(t, 27.0));
  txt(fig, 0.60, 0.20, "$J^+$：伪逆。$J$ 是可逆方阵时 $J^+ = J^{-1}$", 16, fade(t, 30.0));
  if (t < 13) {
    caption(fig, "以原点为圆心画圆、慢慢放大：第一次碰到直线的点，就是长度最小的解。", fade(t, 0.3));
  } else if (t < 18) {
    caption(fig, "它是原点到直线的垂足：从原点出发，沿 $J^\\top$ 的方向（直线的法向）走过去。");
  } else {
    caption(fig, "解写成 $J^\\top\\vec\\mu$，代回约束解出 $\\vec\\mu$：得到伪逆 $J^+ = J^\\top(JJ^\\top)^{-1}$。\n三连杆时 $JJ^\\top$ 是 $2\\times 2$，照样能求逆。");
  }
}

// ---------- 奇异与阻尼 ----------

const DIR: Vec = [cos(0.45), sin(0.45)];
const FRAMES = 240;
const LAMBDA = 0.15;
const radius = (k: number) => 1.35 + 0.6 * sin((PI * k) / FRAMES);

interface Track { q: Vec[]; step: number[] }

/** 目标沿 DIR 方向往外走到够不着、再退回来；每帧迭代一次 */
function follow(solve: (J: Mat) => Mat): Track {
  let q = ik2(mul(DIR, radius(0)))!;
  const out: Track = { q: [q], step: [0] };
  for (let k = 1; k <= FRAMES; k++) {
    const e = sub(mul(DIR, radius(k)), fk2(q)[2]);
    let dq = matvec(solve(jac2(q)), e);
    if (!dq.every(Number.isFinite)) dq = [0, 0];
    q = add(q, dq);
    out.q.push(q);
    out.step.push(norm(dq));
  }
  return out;
}
const RAW = follow(inv2);
const DLS = follow((J) => pinv(J, LAMBDA));
const sigmaMin = (q: Vec) => {
  const J = jac2(q);
  return Math.sqrt(Math.max(0, eig2sym(matmul(J, transpose(J)))[0]));
};

export function ik_singular(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "奇异：伸直时 $J^{-1}$ 爆掉，阻尼来救");
  const k = Math.round(clamp((t - 2.0) / 32.0, 0, 1) * FRAMES);
  const goal = mul(DIR, radius(k));
  const runs: [Track, string, string, number][] = [[RAW, "直接求逆 $J^{-1}$", RED, 0.01], [DLS, `阻尼 DLS（$\\lambda = ${LAMBDA}$）`, GREEN, 0.285]];
  for (const [run, title, color, x] of runs) {
    const ax = fig.panel([x, 0.36, 0.285, 0.43], [-0.4, 2.1], [-0.6, 1.5]);
    ax.line([[0, 0], mul(DIR, 2.0)], { ls: ":", color: "#bbbbbb", lw: 1 });
    ax.line(run.q.slice(Math.max(0, k - 8), k + 1).map((q) => fk2(q)[2]), { color, lw: 1.5, alpha: 0.6 });
    drawArm2(ax, run.q[k], 1, false);
    target(ax, goal);
    fig.text(x + 0.14, 0.80, title, { size: 17, color, ha: "center", va: "center", alpha: fade(t, 0.3) });
    const step = run.step[k];
    const move = step > 2 * PI ? `这一步转了 ${fmt(step / (2 * PI), 1)} 圈` : `$|\\Delta q|$ = ${fmt(step, 2)}`;
    txt(fig, x + 0.03, 0.335, `$\\sigma_{\\min}$ = ${fmt(sigmaMin(run.q[k]), 2)}，${move}`, 15, fade(t, 9.0), step > 1 ? RED : "#444444");
  }
  const g = fade(t, 20.0);
  const c = chart(fig, [0.07, 0.165, 0.45, 0.12], [0, 1.5], [0, 7], "奇异值 $\\sigma$", "增益", g);
  const sig = linspace(0.005, 1.5, 150);
  c.line(sig.filter((s) => s > 1 / 7).map((s) => [s, 1 / s]), { color: RED, lw: 1.8, alpha: g });
  c.line(sig.map((s) => [s, s / (s * s + LAMBDA ** 2)]), { color: GREEN, lw: 2, alpha: g });
  c.line([[0, 0], [0.1, 0], [0.1, 7]], { ls: "--", color: GRAY, lw: 1.2, alpha: fade(t, 38.0) });
  c.text(0.18, 6.2, "$1/\\sigma$", { size: 13, color: RED, alpha: g });
  c.text(0.32, 3.3, "$\\sigma/(\\sigma^2+\\lambda^2)$", { size: 13, color: GREEN, alpha: g });
  const now = sigmaMin(DLS.q[k]);
  c.line([[now, 0], [now, 7]], { ls: ":", color: GREEN, lw: 1.2, alpha: g });
  txt(fig, 0.60, 0.79, "手臂伸直：$J$ 的一个奇异值 $\\sigma \\to 0$", 17, fade(t, 11.0));
  txt(fig, 0.60, 0.72, "$J = \\mathbf{U}\\boldsymbol{\\Sigma}\\mathbf{V}^\\top,\\quad J^{+} = \\mathbf{V}\\boldsymbol{\\Sigma}^{+}\\mathbf{U}^\\top$", 19, fade(t, 12.0));
  txt(fig, 0.60, 0.65, "每个方向的增益是 $1/\\sigma$：$\\sigma \\to 0$ 时一步转好几圈", 16, fade(t, 14.0), RED);
  txt(fig, 0.60, 0.555, "阻尼最小二乘（DLS）：", 17, fade(t, 20.0));
  txt(fig, 0.60, 0.485, "$\\Delta q = J^\\top(JJ^\\top + \\lambda^2\\mathbf{I})^{-1}e$", 20, fade(t, 20.5), GREEN);
  txt(fig, 0.60, 0.415, "即 $\\min\\ \\|J\\Delta q - e\\|^2 + \\lambda^2\\|\\Delta q\\|^2$", 17, fade(t, 23.0));
  txt(fig, 0.60, 0.335, "增益 $\\dfrac{\\sigma}{\\sigma^2+\\lambda^2}$：$\\sigma$ 大时 $\\approx 1/\\sigma$，$\\sigma \\to 0$ 时 $\\to 0$", 16, fade(t, 26.0));
  txt(fig, 0.60, 0.25, "$\\lambda$ 大：不准、收敛慢；$\\lambda$ 小：奇异附近不稳", 16, fade(t, 36.5));
  txt(fig, 0.60, 0.19, "或截断：$\\sigma < \\varepsilon$ 的方向直接不动（灰色虚线）", 15, fade(t, 38.0), GRAY);
  if (t < 11) {
    caption(fig, "目标（橙色十字）沿虚线往外走，超出手臂长度后再退回来；两边每帧都只迭代一次。", fade(t, 0.3));
  } else if (t < 20) {
    caption(fig, "接近伸直时 $J$ 几乎奇异：求逆要除以很小的 $\\sigma$，一步转出好几圈，手臂乱甩。");
  } else if (t < 36.5) {
    caption(fig, "阻尼法：$\\sigma$ 大的方向几乎不受影响，$\\sigma$ 小的方向增益被压到 0——\n够不着时手臂平稳地伸直、指向目标，误差留着不硬追。");
  } else {
    caption(fig, "另外：完全伸直时，“往回收”方向的增益是 0，手臂可能卡在奇异位形回不来——\n下一节用零空间把手臂往（弯曲的）参考姿态拉。");
  }
}
