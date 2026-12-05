// 节点「数值 IK」的场景动画：线性化、牛顿迭代、转置法
import { BLUE, caption, chart, fmt, GRAY, GREEN, header, ORANGE, RED, txt } from "@/engine/draw";
import type { Fig, Panel, Vec } from "@/engine/fig";
import { add, clamp, ease, fade, inv2, last, linspace, matvec, mul, norm, sub, transpose } from "@/engine/math";
import { arm2Canvas, drawArm2, fk2, jac2, Q0 } from "@/models/arm2";
import { target } from "@/models/planar";

/** 目标点：离起始姿态 Q0 的末端约 0.75 m */
const PD: Vec = [1.4, 0.8];
const tip = (q: Vec) => fk2(q)[2];
const err = (q: Vec) => norm(sub(PD, tip(q)));

/** 从 Q0 出发迭代 n 步，返回 [q0, q1, …, qn] */
function iterate(step: (q: Vec) => Vec, n: number): Vec[] {
  const qs = [Q0];
  for (let k = 0; k < n; k++) qs.push(step(qs[k]));
  return qs;
}
const newton = (q: Vec) => add(q, matvec(inv2(jac2(q)), sub(PD, tip(q))));
const jtStep = (alpha: number) => (q: Vec) => add(q, mul(matvec(transpose(jac2(q)), sub(PD, tip(q))), alpha));
const NEWTON = iterate(newton, 5);
const JT = iterate(jtStep(0.1), 100);
const JT_FAST = iterate(jtStep(0.8), 100);

/** 第 x 步（可以是小数）的姿态：相邻两步之间缓动插值 */
function stepAt(qs: Vec[], x: number): Vec {
  if (x >= qs.length - 1) return last(qs);
  const k = Math.floor(x);
  return add(qs[k], mul(sub(qs[k + 1], qs[k]), ease(x - k)));
}

const lg = (e: number) => Math.max(-4, Math.log10(e));
const fmtErr = (e: number) => (e >= 0.01 ? `${fmt(e, 3)} m` : `${e.toExponential(1)} m`);

/** 误差的对数坐标图 */
function errChart(fig: Fig, rect: Vec, xmax: number, alpha: number): Panel {
  const ax = chart(fig, rect, [0, xmax], [-4, 0.3], "迭代次数", "误差（对数）", alpha);
  ["1", "0.1", "0.01", "1e-3", "1e-4"].forEach((s, k) => ax.text(0, -k, s + " ", { size: 11, ha: "right", va: "center", color: "#888888", alpha }));
  return ax;
}

export function ik_linearize(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "数值 IK：在当前姿态附近线性化");
  const ax = arm2Canvas(fig);
  const p0 = tip(Q0), e = sub(PD, p0), dq = sub(NEWTON[1], Q0);
  const s = ease((t - 22.0) / 4.0);
  const q = add(Q0, mul(dq, s));
  if (s > 0) {
    drawArm2(ax, Q0, 0.25, false);
    ax.line(linspace(0, s, 40).map((u) => tip(add(Q0, mul(dq, u)))), { color: BLUE, lw: 2.5 });
  }
  const [, , p] = drawArm2(ax, q, 1, false);
  target(ax, PD);
  const a = fade(t, 10.5);
  ax.arrow(p0, e, ORANGE, { lw: 2.5, alpha: a });
  const mid = add(p0, mul(e, 0.45));
  ax.text(mid[0] + 0.08, mid[1] + 0.04, "$e$", { size: 22, color: ORANGE, alpha: a });
  if (s > 0) {
    const pred = add(p0, mul(e, s));
    ax.dot(pred, { color: GREEN, ms: 9 });
    ax.line([pred, p], { ls: ":", color: "#888888", lw: 1.2 });
    ax.text(pred[0] + 0.08, pred[1] + 0.06, "线性预测", { size: 14, color: GREEN });
  }
  const done = fade(t, 26.2);
  if (done > 0) {
    ax.arrow(p, sub(PD, p), RED, { lw: 2.5, alpha: done });
    ax.text(p[0] - 0.06, p[1], `还差 ${fmt(err(NEWTON[1]), 2)} m`, { size: 15, color: RED, ha: "right", va: "center", alpha: done });
  }
  txt(fig, 0.58, 0.79, "在当前姿态 $q$ 附近一阶展开：", 18, fade(t, 0.3));
  txt(fig, 0.60, 0.71, "$f(q + \\Delta q) \\approx f(q) + J(q)\\,\\Delta q$", 22, fade(t, 1.5));
  txt(fig, 0.60, 0.645, "（$J = \\partial f / \\partial q$：雅可比，只在 $q$ 附近准）", 14, fade(t, 1.5), "#666666");
  txt(fig, 0.58, 0.55, "要求 $f(q + \\Delta q) = p_d$：", 18, fade(t, 10.5));
  txt(fig, 0.60, 0.47, "$J\\,\\Delta q = p_d - f(q) = e$", 22, fade(t, 11.5));
  txt(fig, 0.60, 0.385, "关节数 = 任务维度时 $J$ 是方阵：$\\Delta q = J^{-1}e$", 18, fade(t, 15.0));
  txt(fig, 0.58, 0.27, `按 $\\Delta q$ 走一步：误差 ${fmt(err(Q0), 2)} m → ${fmt(err(NEWTON[1]), 2)} m`, 18, done, RED);
  if (t < 10.5) {
    caption(fig, "数值解：不去求 $f$ 的反函数，只在当前姿态附近把 $f$ 近似成线性的。", fade(t, 0.3));
  } else if (t < 21) {
    caption(fig, "橙色箭头是误差 $e$（末端 → 目标）。按线性模型，关节走 $\\Delta q = J^{-1}e$，末端正好到目标。");
  } else {
    caption(fig, "但 $J$ 只在当前姿态附近准：真按 $\\Delta q$ 转过去，末端走的是曲线（蓝），\n" +
      "绿点是线性模型预测的位置。最后落在目标附近，而不是目标上。");
  }
}

export function ik_iterate(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "数值 IK：反复线性化，迭代逼近");
  const ax = arm2Canvas(fig);
  const x = clamp((t - 1.0) / 2.0, 0, NEWTON.length - 1);
  const n = Math.floor(x);
  const trial = stepAt(NEWTON, x);
  for (let k = 1; k <= n; k++) drawArm2(ax, NEWTON[k], 0.15, false, BLUE);
  const think = 1 - 0.6 * fade(t, 17.0, 2.0);
  drawArm2(ax, trial, 0.55 * think, false, BLUE);
  const tips = [...NEWTON.slice(0, n + 1).map(tip), tip(trial)];
  ax.line(tips, { ls: "--", color: ORANGE, lw: 1.5 });
  tips.slice(0, -1).forEach((p, k) => {
    ax.dot(p, { color: ORANGE, ms: 7 });
    if (k < 2) ax.text(p[0] + 0.05, p[1] + 0.05, String(k), { size: 14, color: ORANGE });
  });
  drawArm2(ax, add(Q0, mul(sub(last(NEWTON), Q0), ease((t - 17.0) / 4.0))), 1, false);
  target(ax, PD);
  txt(fig, 0.58, 0.79, "$q_{k+1} = q_k + J(q_k)^{-1}\\,\\big(p_d - f(q_k)\\big)$", 21, fade(t, 0.3));
  for (let k = 0; k < 5; k++) {
    txt(fig, 0.60, 0.70 - 0.05 * k, `${k ? `迭代 ${k} 次` : "起点"}　误差 ${fmtErr(err(NEWTON[k]))}`, 16, x >= k ? 1 : 0, k ? "k" : "#555555");
  }
  const c = errChart(fig, [0.83, 0.47, 0.13, 0.25], 5, fade(t, 1.0));
  c.line(NEWTON.slice(0, n + 1).map((q, k) => [k, lg(err(q))]), { color: ORANGE, lw: 2 });
  NEWTON.slice(0, n + 1).forEach((q, k) => c.dot([k, lg(err(q))], { color: ORANGE, ms: 5, alpha: fade(t, 1.0) }));
  txt(fig, 0.58, 0.37, "蓝色：只在计算里“试走”，真机（灰）还没动", 16, fade(t, 11.0), BLUE);
  txt(fig, 0.58, 0.31, "算准了再执行；每个控制周期都从当前姿态重新迭代 → 闭环", 16, fade(t, 14.0));
  txt(fig, 0.58, 0.22, "关节限位：每步后 $q \\leftarrow \\operatorname{clip}(q,\\ q_{\\min},\\ q_{\\max})$", 17, fade(t, 22.5));
  if (t < 11) {
    caption(fig, "每一步都在新的姿态重新算 $J$、重新线性化。离目标越近，线性近似越准，\n误差下降得越快（牛顿法：误差大致按平方缩小）。", fade(t, 0.3));
  } else if (t < 22.5) {
    caption(fig, "这些迭代都在计算里完成，像先在脑子里试走几步；算准了，真机再动。");
  } else {
    caption(fig, "关节有限位时，每次迭代后把 $q$ 截断到范围内；下一步会在新的 $J$ 下继续修正误差。");
  }
}

/** 末端和目标之间的弹簧（锯齿线） */
function spring(ax: Panel, a: Vec, b: Vec, alpha: number) {
  const d = sub(b, a), length = norm(d);
  if (length < 0.02) return;
  const normal = [-d[1] / length, d[0] / length];
  const pts = [a];
  for (let k = 1; k < 16; k++) pts.push(add(add(a, mul(d, k / 16)), mul(normal, (k % 2 ? 1 : -1) * 0.035)));
  pts.push(b);
  ax.line(pts, { color: ORANGE, lw: 1.5, alpha });
}

export function ik_transpose(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "转置法：误差的梯度下降");
  const ax = arm2Canvas(fig);
  // 演示两遍：第二遍（t ≥ 12）挂上弹簧；进度取立方，让前几步（变化最大）走得慢一些
  const run = t < 12.0 ? clamp((t - 2.0) / 9.0, 0, 1) : clamp((t - 12.5) / 8.5, 0, 1);
  const x = (JT.length - 1) * run ** 3;
  const n = Math.floor(x);
  const drawn = t < 12.0 ? n : JT.length - 1;
  const q = stepAt(JT, x);
  drawArm2(ax, Q0, 0.2, false);
  ax.line([...JT.slice(0, n + 1).map(tip), tip(q)], { color: GREEN, lw: 2 });
  const [, , p] = drawArm2(ax, q, 1, false);
  target(ax, PD);
  const sp = fade(t, 12.0);
  spring(ax, p, PD, sp);
  ax.arrow(p, mul(sub(PD, p), 0.4), RED, { lw: 3, alpha: sp });
  txt(fig, 0.04, 0.76, `迭代 ${n} 次，误差 ${fmtErr(err(q))}`, 16, fade(t, 2.0), GREEN);
  txt(fig, 0.58, 0.79, "代价 $E = \\tfrac12\\|e\\|^2$，对关节角求梯度：", 17, fade(t, 0.3));
  txt(fig, 0.60, 0.72, "$\\partial E / \\partial q = -J^\\top e$", 21, fade(t, 1.5));
  txt(fig, 0.60, 0.645, "$\\Delta q = \\alpha\\,J^\\top e$（不用求逆）", 21, fade(t, 3.0));
  txt(fig, 0.58, 0.565, "末端和目标之间挂一根弹簧 $F = k\\,e$：", 17, fade(t, 12.0));
  txt(fig, 0.60, 0.50, "$\\tau = J^\\top F$ 把手臂拉向目标（见「力的映射」）", 17, fade(t, 13.0), RED);
  const c = errChart(fig, [0.62, 0.20, 0.34, 0.21], 100, fade(t, 2.0));
  c.line(NEWTON.map((qk, k) => [k, lg(err(qk))]), { color: ORANGE, lw: 2, alpha: fade(t, 2.0) });
  c.line(JT.slice(0, drawn + 1).map((qk, k) => [k, lg(err(qk))]), { color: GREEN, lw: 2, alpha: fade(t, 2.0) });
  c.text(8, -3.3, "牛顿法", { size: 12, color: ORANGE, alpha: fade(t, 2.0) });
  c.text(55, -1.2, "转置法 $\\alpha = 0.1$", { size: 12, color: GREEN, alpha: fade(t, 2.0) });
  const fast = fade(t, 21.5);
  c.line(JT_FAST.map((qk, k) => [k, lg(err(qk))]), { color: GRAY, lw: 1.5, alpha: fast });
  c.text(100, lg(err(last(JT_FAST))) + 0.15, "$\\alpha = 0.8$：振荡", { size: 12, color: GRAY, ha: "right", va: "bottom", alpha: fast });
  if (t < 12) {
    caption(fig, "不求逆：把误差平方的一半当代价，沿负梯度 $J^\\top e$ 走一小步（梯度下降）。", fade(t, 0.3));
  } else if (t < 21.5) {
    caption(fig, "物理意义：末端挂一根弹簧拉向目标，弹簧力经 $J^\\top$ 变成关节力矩——\n和「力的映射」里的 $\\tau = J^\\top F$ 是同一件事。");
  } else {
    caption(fig, "转置法不会在奇异点爆掉，但收敛慢（上百步 vs 牛顿法几步），\n步长 $\\alpha$ 还要调：太大会来回振荡、不收敛。");
  }
}
