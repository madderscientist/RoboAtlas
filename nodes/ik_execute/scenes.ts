// 节点「执行 IK」的场景动画：关节全程匀速插值（末端轨迹、加速度、力、两头的冲击）与末端直线插值
import { BLUE, caption, chart, fmt, GRAY, GREEN, header, ORANGE, PURPLE, RED, txt } from "@/engine/draw";
import type { Fig, Panel, Vec } from "@/engine/fig";
import { add, clamp, deg, dot, fade, inv2, linspace, matvec, mul, norm, sub, transpose } from "@/engine/math";
import { bias2, drawArm2, fk2, ik2, jac2, jdot2, mass2, Q0 } from "@/models/arm2";
import { target } from "@/models/planar";

/** 运动时长（秒） */
const TM = 1.5;

/** 进度 s = t / TM 及 ds/dt：全程匀速，运动前后静止 */
const progress = (time: number): [number, number] => (time <= 0 ? [0, 0] : time >= TM ? [1, 0] : [time / TM, 1 / TM]);

const phase = (time: number) => (time <= 0 ? "静止" : time < TM ? "匀速运动中" : "已到达");

interface State { q: Vec; qd: Vec; p: Vec; v: Vec; a: Vec; F: Vec; impulse: Vec }

/** a = Jq̈ + J̇q̇；所需末端等效力 F = J⁻ᵀ(Mq̈ + h)；一瞬间刹停所需的冲量 Λv = J⁻ᵀMq̇（无重力） */
function state(q: Vec, qd: Vec, qdd: Vec): State {
  const J = jac2(q), JinvT = inv2(transpose(J)), M = mass2(q);
  return {
    q, qd, p: fk2(q)[2], v: matvec(J, qd),
    a: add(matvec(J, qdd), matvec(jdot2(q, qd), qd)),
    F: matvec(JinvT, add(matvec(M, qdd), bias2(q, qd))),
    impulse: matvec(JinvT, matvec(M, qd)),
  };
}

const PE: Vec = [-0.3, 0.9];
const QG = ik2(PE)!;
const DQ = sub(QG, Q0);
const P0 = fk2(Q0)[2], DP = sub(PE, P0);

/** 关节同步插值：q = q_start + s·Δq，每个关节全程匀速（q̈ = 0） */
function jointMove(time: number): State {
  const [s, sd] = progress(time);
  return state(add(Q0, mul(DQ, s)), mul(DQ, sd), [0, 0]);
}

/** 末端直线插值：p = p_start + s·Δp（末端匀速，a = 0），每个时刻解析求 IK */
function lineMove(time: number): State {
  const [s, sd] = progress(time);
  const q = ik2(add(P0, mul(DP, s)))!;
  const Jinv = inv2(jac2(q));
  const qd = matvec(Jinv, mul(DP, sd));
  return state(q, qd, mul(matvec(Jinv, matvec(jdot2(q, qd), qd)), -1));
}

/** 运动中的采样（不含两头的静止时刻） */
const moving = (move: (time: number) => State) => linspace(1e-6, TM - 1e-6, 151).map((x) => [x, move(x)] as const);

/** 和 arm2Canvas 同样的比例，往左移（目标在基座左上方） */
const canvas = (fig: Fig) => fig.panel([0.02, 0.15, 0.53, 0.70], [-0.8, 1.6], [-0.25, 1.85]);

const trace = (move: (time: number) => State, time: number) => linspace(0, time, 60).map((x) => move(x).p);
/** 等时间间隔的采样点（画残留箭头、圆点） */
const SAMPLES = linspace(0, TM, 13);
/** 箭头比例：速度、加速度、力、冲量 */
const SV = 0.3, SA = 0.4, SF = 0.4, SI = 0.75;

/** 末端的速度（蓝）、加速度（绿）和力（红）箭头，alpha = [v, a, F] */
function arrows(ax: Panel, st: State, alpha: Vec, lw = 3, labels = false) {
  const items = [[st.v, SV, "$v$", BLUE, alpha[0], lw * 0.6], [st.a, SA, "$a$", GREEN, alpha[1], lw], [st.F, SF, "$F$", RED, alpha[2], lw]] as const;
  for (const [vec, scale, name, color, a, w] of items) {
    ax.arrow(st.p, mul(vec, scale), color, { lw: w, alpha: a, ms: w * 6 });
    if (!labels || norm(vec) * scale < 0.06) continue;
    // F 常与 a 同向，标签放在箭头旁边
    const off = name === "$F$" ? [-vec[1], vec[0]] : vec;
    const at = add(st.p, add(mul(vec, scale), mul(off, 0.09 / norm(vec))));
    ax.text(at[0], at[1], name, { size: 20, color, ha: "center", va: "center", alpha: a });
  }
}

/** 两个向量的夹角（度） */
const angle = (u: Vec, v: Vec) => deg(Math.acos(clamp(dot(u, v) / (norm(u) * norm(v)), -1, 1)));

/** 刹停（sign = -1）或起步（sign = +1）时的冲量箭头；label 放在末端偏移 offset 处 */
function impulse(ax: Panel, st: State, sign: number, label: string, offset: Vec, alpha: number) {
  ax.arrow(st.p, mul(st.impulse, sign * SI), PURPLE, { lw: 4, ms: 22, alpha });
  ax.text(st.p[0] + offset[0], st.p[1] + offset[1], label, { size: 16, color: PURPLE, ha: "center", va: "center", alpha });
}

export function ik_joint_path(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "执行 IK：关节同步、全程匀速");
  const ax = canvas(fig);
  const time = TM * clamp((t - 4.0) / 15.0, 0, 1);
  const st = jointMove(time);
  const straight = fade(t, 20.0);
  ax.line([P0, PE], { ls: "--", color: GRAY, lw: 1.5, alpha: straight });
  const mid = add(P0, mul(DP, 0.5));
  ax.text(mid[0] - 0.06, mid[1] - 0.04, "直线", { size: 14, color: GRAY, ha: "right", alpha: straight });
  const goal = fade(t, 1.5);
  drawArm2(ax, QG, 0.3 * goal, false, BLUE);
  const elbow = fk2(QG)[1];
  ax.text(elbow[0] + 0.08, elbow[1] - 0.04, "IK 解 $q_{\\text{goal}}$", { size: 15, color: BLUE, va: "top", alpha: goal });
  ax.line(trace(jointMove, time), { color: BLUE, lw: 2.5 });
  for (const x of SAMPLES) if (x <= time) ax.dot(jointMove(x).p, { color: BLUE, ms: 6 });
  drawArm2(ax, st.q, 1, false);
  target(ax, PE);
  txt(fig, 0.04, 0.76, `末端速度 $|v|$ = ${fmt(norm(st.v), 2)} m/s`, 16, fade(t, 4.0), BLUE);
  txt(fig, 0.58, 0.79, "IK 给出终点 $q_{\\text{goal}}$，从当前姿态怎么走过去？", 17, fade(t, 0.3));
  txt(fig, 0.60, 0.715, "$q(t) = q_{\\text{start}} + \\tfrac{t}{T}\\,(q_{\\text{goal}} - q_{\\text{start}})$", 21, fade(t, 3.0));
  txt(fig, 0.60, 0.65, "进度 $t/T$ 均匀增长：每个关节全程匀速、同时到达", 15, fade(t, 12.5), "#555555");
  const a1 = fade(t, 12.5), rate = DQ.map((d) => deg(d) / TM);
  const c1 = chart(fig, [0.62, 0.43, 0.34, 0.14], [-0.2, TM + 0.2], [0, Math.max(...rate) * 1.25], "时间 (s)", "关节角速度（°/s）", a1);
  const a2 = fade(t, 5.0);
  const c2 = chart(fig, [0.62, 0.17, 0.34, 0.15], [-0.2, TM + 0.2], [0, 130], "时间 (s)", "关节角（°）", a2);
  for (const [i, color] of [[0, RED], [1, BLUE]] as const) {
    c1.line([[-0.2, 0], [0, 0], [0, rate[i]], [TM, rate[i]], [TM, 0], [TM + 0.2, 0]], { color, lw: 2, alpha: a1 });
    c1.text(TM / 2, rate[i], `$\\dot q_${i + 1}$`, { size: 14, color, ha: "center", va: "bottom", alpha: a1 });
    c2.line(linspace(0, time, 40).map((x) => [x, deg(jointMove(x).q[i])]), { color, lw: 2, alpha: a2 });
    c2.text(TM + 0.05, deg(QG[i]), `$q_${i + 1}$`, { size: 14, color, va: "center", alpha: a2 * fade(t, 18.5) });
  }
  c1.line([[time, 0], [time, Math.max(...rate) * 1.25]], { ls: ":", color: "k", lw: 1, alpha: a1 });
  c2.line([[TM, 0], [TM, 130]], { ls: "--", color: GRAY, lw: 1, alpha: a2 });
  c2.text(TM, 130, "同时到达", { size: 12, color: GRAY, ha: "center", va: "bottom", alpha: a2 });
  if (t < 12.5) {
    caption(fig, "IK 只给出终点的关节角（蓝色虚影）。关节空间插值：所有关节共用一个进度，从 0 均匀地走到 1。", fade(t, 0.3));
  } else if (t < 20) {
    caption(fig, "每个关节全程匀速：转得多的关节（$q_2$）转得快，同时出发、同时到达。");
  } else {
    caption(fig, "但 $p = f(q)$ 是非线性的：末端走的是曲线，不是虚线那样的直线；\n蓝点是等时间间隔的位置，间距有疏有密——末端速度的大小也在变。");
  }
}

const JOINT_SAMPLES = moving(jointMove);
const PEAK = Math.max(...JOINT_SAMPLES.map(([, st]) => Math.max(norm(st.a), norm(st.F))));

export function ik_joint_force(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "关节匀速：末端的加速度、力与到达时的冲击");
  const ax = canvas(fig);
  // 先完整走一遍（2–24 s），再慢放最后四分之一到终点（29–34 s）
  const time = t < 28.0 ? TM * clamp((t - 2.0) / 22.0, 0, 1) : TM * (0.75 + 0.25 * clamp((t - 29.0) / 5.0, 0, 1));
  const st = jointMove(time);
  const showF = fade(t, 13.0), stop = fade(t, 28.0);
  ax.line([P0, PE], { ls: "--", color: "#cccccc", lw: 1.2 });
  ax.line(trace(jointMove, TM), { color: BLUE, lw: 1.5, alpha: 0.25 });
  ax.line(trace(jointMove, time), { color: BLUE, lw: 2.5 });
  for (const x of SAMPLES.slice(1, -1)) if (x < time) arrows(ax, jointMove(x), [0, 0.25, 0.25 * showF], 2);
  drawArm2(ax, st.q, 1, false);
  target(ax, PE);
  arrows(ax, st, [0.8 * fade(t, 0.5), fade(t, 0.5), showF], 3, true);
  const first = jointMove(1e-6), final = jointMove(TM - 1e-6);
  if (time >= TM) {
    arrows(ax, final, [0.4, 0.4, 0.4 * showF], 2);
    impulse(ax, final, -1, "刹停冲量 $-\\Lambda v$", [0, -0.2], stop);
  }
  impulse(ax, first, 1, "起步冲量 $\\Lambda v$", [0.3, 0.2], fade(t, 38.0));
  txt(fig, 0.58, 0.79, "$\\dot q = \\Delta q / T$（常数），$\\ddot q = 0$", 18, fade(t, 0.3));
  fig.eq(0.60, 0.71, [["$a = {}$", "k"], ["$J\\,\\ddot q$", "#aaaaaa"], ["$\\ +\\ $", "k"], ["$\\dot J\\,\\dot q$", ORANGE]], {
    size: 22, alpha: fade(t, 1.0),
    braces: [{ i: 1, label: "= 0", color: "#999999" }, { i: 3, label: "拐弯 + 速度大小在变", color: ORANGE, alpha: fade(t, 5.0) }],
  });
  txt(fig, 0.60, 0.575, "$\\tau = M\\ddot q + h = h,\\qquad F = J^{-\\top}h$", 20, showF, RED);
  txt(fig, 0.60, 0.515, "（两连杆的巧合：此时 $F$ 恰好与 $a$ 同向）", 14, fade(t, 22.0), "#666666");
  const live = fade(t, 2.0);
  txt(fig, 0.60, 0.45, phase(time), 17, live, time >= TM ? PURPLE : "k");
  txt(fig, 0.72, 0.45, `$|a|$ = ${fmt(norm(st.a), 2)} m/s²`, 16, live, GREEN);
  txt(fig, 0.86, 0.45, `$|F|$ = ${fmt(norm(st.F), 2)} N`, 16, live * showF, RED);
  txt(fig, 0.60, 0.395, "刹停：$v$ 瞬间变 0，需冲量 $\\int F\\,dt = -\\Lambda v$", 16, stop, PURPLE);
  txt(fig, 0.60, 0.345, `冲量与 $v$ 的夹角：刹停 ${fmt(angle(final.impulse, final.v), 0)}°，起步 ${fmt(angle(first.impulse, first.v), 0)}°`, 16,
    fade(t, 43.0), PURPLE);
  const g = fade(t, 2.0), top = PEAK * 1.3;
  const c = chart(fig, [0.62, 0.17, 0.34, 0.105], [-0.15, TM + 0.15], [0, top], "时间 (s)", "$|a|$（绿）、$|F|$（红）", g);
  for (const [key, color, alpha] of [["a", GREEN, g], ["F", RED, g * showF]] as const) {
    c.line([[-0.15, 0], [0, 0], ...JOINT_SAMPLES.map(([x, s]) => [x, norm(s[key])]), [TM, 0], [TM + 0.15, 0]], { color, lw: 1.8, alpha });
  }
  for (const x of [0, TM]) c.arrow([x, 0], [0, top], PURPLE, { lw: 2, ms: 10, alpha: stop });
  c.text(TM, top, "冲击", { size: 12, color: PURPLE, ha: "center", va: "bottom", alpha: stop });
  c.line([[time, 0], [time, top]], { ls: ":", color: "k", lw: 1, alpha: g });
  if (t < 13) {
    caption(fig, "关节全程匀速，$\\ddot q = 0$；末端加速度（绿）却不为零：$a = \\dot J\\dot q$——\n路径在拐弯，速度（蓝）的大小也在变。", fade(t, 0.3));
  } else if (t < 28) {
    caption(fig, "红箭头：让手臂这样动所需的关节力矩，折算到末端的等效力 $F$（太空里，无重力、无摩擦）。\n关节匀速转也要出力：平衡科氏力和离心力 $h$。");
  } else if (t < 43) {
    caption(fig, "到终点时，速度要在一瞬间从 $v$ 变成 0：需要冲量 $-\\Lambda v$（紫），相当于无穷大的力——\n真机上就是冲击和振动。起步时也一样。");
  } else {
    caption(fig, "冲量的方向并不沿着速度：又是 $\\Lambda$ 在起作用。所以实际中会在两头加上加速、减速段，\n或者用五次多项式这样平滑的进度曲线（两端速度、加速度都为 0）。");
  }
}

const LINE_SAMPLES = moving(lineMove);
const RATE = LINE_SAMPLES.flatMap(([, st]) => st.qd.map(deg));
const RATE_LIM = [Math.min(0, ...RATE) * 1.15, Math.max(0, ...RATE) * 1.25];

export function ik_straight(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "另一种执行方式：末端匀速走直线");
  const ax = canvas(fig);
  const time = TM * clamp((t - 2.0) / 18.0, 0, 1);
  const st = lineMove(time);
  const curve = trace(jointMove, TM);
  ax.line(curve, { ls: ":", color: BLUE, lw: 2, alpha: 0.7 });
  const c0 = curve[30];
  ax.text(c0[0], c0[1] + 0.06, "关节插值的路径", { size: 14, color: BLUE, ha: "center", va: "bottom", alpha: 0.8 });
  ax.line([P0, st.p], { color: PURPLE, lw: 2.5 });
  const showF = fade(t, 12.5);
  for (const x of SAMPLES.slice(1, -1)) if (x < time) arrows(ax, lineMove(x), [0, 0, 0.25 * showF], 2);
  drawArm2(ax, st.q, 1, false);
  target(ax, PE);
  arrows(ax, st, [0.8 * fade(t, 0.5), 0, showF], 3, true);
  if (time >= TM) impulse(ax, lineMove(TM - 1e-6), -1, "刹停冲量 $-\\Lambda v$", [0, -0.2], fade(t, 21.5));
  txt(fig, 0.58, 0.79, "末端插值：$p(t) = p_{\\text{start}} + \\tfrac{t}{T}\\,(p_d - p_{\\text{start}})$", 17, fade(t, 0.3));
  txt(fig, 0.60, 0.73, "每一帧取直线上的下一个点，解一次 IK", 15, fade(t, 1.5), "#555555");
  txt(fig, 0.60, 0.665, "末端匀速直线：$a = 0$", 18, fade(t, 12.5), GREEN);
  txt(fig, 0.60, 0.60, "但 $F = -\\Lambda\\dot J\\dot q + J^{-\\top}h \\ne 0$", 18, fade(t, 14.0), RED);
  txt(fig, 0.60, 0.54, `$|F|$ = ${fmt(norm(st.F), 2)} N`, 16, fade(t, 14.0), RED);
  const g = fade(t, 21.5);
  const c = chart(fig, [0.62, 0.29, 0.34, 0.17], [-0.15, TM + 0.15], RATE_LIM, "时间 (s)", "关节角速度（°/s）：不再匀速", g);
  c.line([[-0.15, 0], [TM + 0.15, 0]], { color: "#cccccc", lw: 1, alpha: g });
  for (const [i, color] of [[0, RED], [1, BLUE]] as const) {
    const pts = LINE_SAMPLES.map(([x, s]) => [x, deg(s.qd[i])]);
    c.line([[-0.15, 0], [0, 0], ...pts, [TM, 0], [TM + 0.15, 0]], { color, lw: 2, alpha: g });
    const k = i ? 20 : 130;
    c.text(pts[k][0], pts[k][1], `$\\dot q_${i + 1}$`, { size: 13, color, ha: "center", va: "bottom", alpha: g });
  }
  c.line([[time, RATE_LIM[0]], [time, RATE_LIM[1]]], { ls: ":", color: "k", lw: 1, alpha: g });
  txt(fig, 0.60, 0.22, "关节插值：简单、关节匀速；末端走曲线", 15, fade(t, 32.5));
  txt(fig, 0.60, 0.17, "末端插值：路径可控；逐帧解 IK，要防奇异", 15, fade(t, 34.5));
  if (t < 12.5) {
    caption(fig, "想让末端走直线（紫色），就在末端空间插值：每一帧取直线上的下一个点，再用 IK 求关节角。", fade(t, 0.3));
  } else if (t < 21.5) {
    caption(fig, "末端匀速直线，加速度为 0；可所需的力 $F$ 不为 0：关节在加速、减速，\n还要平衡科氏力、离心力。");
  } else if (t < 32.5) {
    caption(fig, "关节不再匀速（右图），快慢一直在变；路径若靠近奇异位形，关节速度会很大。\n到终点同样要一瞬间刹停（紫色冲量）。");
  } else {
    caption(fig, "两种插值各有用处：关节插值适合大范围移动；末端插值适合插入、贴着表面走这类任务。");
  }
}
