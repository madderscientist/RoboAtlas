// 节点「执行 IK」的场景动画：关节全程匀速插值、末端直线插值、关节空间阻抗控制
import { BLUE, caption, chart, fmt, GRAY, GREEN, header, ORANGE, PURPLE, RED, txt } from "@/engine/draw";
import type { Color, Fig, Panel, Vec } from "@/engine/fig";
import { add, clamp, deg, fade, inv2, linspace, matvec, mul, norm, sub, transpose } from "@/engine/math";
import { bias2, drawArm2, fk2, ik2, jac2, jdot2, mass2, Q0 } from "@/models/arm2";
import { target } from "@/models/planar";

/** 运动时长（秒） */
const TM = 1.5;

/** 进度 s = t / TM 及 ds/dt：全程匀速，运动前后静止 */
const progress = (time: number): [number, number] => (time <= 0 ? [0, 0] : time >= TM ? [1, 0] : [time / TM, 1 / TM]);

interface State { q: Vec; qd: Vec; p: Vec; v: Vec }

const state = (q: Vec, qd: Vec): State => ({ q, qd, p: fk2(q)[2], v: matvec(jac2(q), qd) });

const PE: Vec = [-0.3, 0.9];
const QG = ik2(PE)!;
const DQ = sub(QG, Q0);
const P0 = fk2(Q0)[2], DP = sub(PE, P0);

/** 关节同步插值：q = q_start + s·Δq，每个关节全程匀速 */
function jointMove(time: number): State {
  const [s, sd] = progress(time);
  return state(add(Q0, mul(DQ, s)), mul(DQ, sd));
}

/** 末端直线插值：p = p_start + s·Δp（末端匀速），每个时刻解析求 IK */
function lineMove(time: number): State {
  const [s, sd] = progress(time);
  const q = ik2(add(P0, mul(DP, s)))!;
  return state(q, matvec(inv2(jac2(q)), mul(DP, sd)));
}

/** 运动中的采样（不含两头的静止时刻） */
const moving = (move: (time: number) => State) => linspace(1e-6, TM - 1e-6, 151).map((x) => [x, move(x)] as const);

/** 和 arm2Canvas 同样的比例，往左移（目标在基座左上方） */
const canvas = (fig: Fig) => fig.panel([0.02, 0.15, 0.53, 0.70], [-0.8, 1.6], [-0.25, 1.85]);

const trace = (move: (time: number) => State, time: number) => linspace(0, time, 60).map((x) => move(x).p);
/** 等时间间隔的采样点 */
const SAMPLES = linspace(0, TM, 13);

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

const LINE_SAMPLES = moving(lineMove);
const RATE = LINE_SAMPLES.flatMap(([, st]) => st.qd.map(deg));
const RATE_LIM = [Math.min(0, ...RATE) * 1.15, Math.max(0, ...RATE) * 1.25];

export function ik_straight(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "另一种执行方式：末端匀速走直线");
  const ax = canvas(fig);
  const time = TM * clamp((t - 2.0) / 12.0, 0, 1);
  const st = lineMove(time);
  const curve = trace(jointMove, TM);
  ax.line(curve, { ls: ":", color: BLUE, lw: 2, alpha: 0.7 });
  const c0 = curve[30];
  ax.text(c0[0], c0[1] + 0.06, "关节插值的路径", { size: 14, color: BLUE, ha: "center", va: "bottom", alpha: 0.8 });
  ax.line([P0, st.p], { color: PURPLE, lw: 2.5 });
  for (const x of SAMPLES) if (x <= time) ax.dot(lineMove(x).p, { color: PURPLE, ms: 6 });
  drawArm2(ax, st.q, 1, false);
  target(ax, PE);
  txt(fig, 0.04, 0.76, `末端速度 $|v|$ = ${fmt(norm(st.v), 2)} m/s`, 16, fade(t, 2.0), PURPLE);
  txt(fig, 0.58, 0.79, "末端插值：$p(t) = p_{\\text{start}} + \\tfrac{t}{T}\\,(p_d - p_{\\text{start}})$", 17, fade(t, 0.3));
  txt(fig, 0.60, 0.73, "每一帧取直线上的下一个点，解一次 IK", 15, fade(t, 1.5), "#555555");
  txt(fig, 0.60, 0.665, "末端匀速走直线：等时间的点等间距", 16, fade(t, 9.0), PURPLE);
  const g = fade(t, 2.0);
  const c = chart(fig, [0.62, 0.32, 0.34, 0.20], [-0.15, TM + 0.15], RATE_LIM, "时间 (s)", "关节角速度（°/s）：不再匀速", g);
  c.line([[-0.15, 0], [TM + 0.15, 0]], { color: "#cccccc", lw: 1, alpha: g });
  for (const [i, color] of [[0, RED], [1, BLUE]] as const) {
    const pts = LINE_SAMPLES.map(([x, s]) => [x, deg(s.qd[i])]);
    const tail = time >= TM ? [[TM, 0], [TM + 0.15, 0]] : [];
    c.line([[-0.15, 0], [0, 0], ...pts.filter(([x]) => x <= time), ...tail], { color, lw: 2, alpha: g });
    const k = i ? 20 : 130;
    c.text(pts[k][0], pts[k][1], `$\\dot q_${i + 1}$`, { size: 13, color, ha: "center", va: "bottom", alpha: g * fade(t, 14.5) });
  }
  c.line([[time, RATE_LIM[0]], [time, RATE_LIM[1]]], { ls: ":", color: "k", lw: 1, alpha: g });
  txt(fig, 0.60, 0.22, "关节插值：简单、关节匀速；末端走曲线", 15, fade(t, 24.0));
  txt(fig, 0.60, 0.17, "末端插值：路径可控；逐帧解 IK，要防奇异", 15, fade(t, 26.0));
  if (t < 14.5) {
    caption(fig, "想让末端走直线（紫色），就在末端空间插值：每一帧取直线上的下一个点，再用 IK 求关节角。", fade(t, 0.3));
  } else if (t < 24) {
    caption(fig, "代价是关节不再匀速（右图），快慢一直在变；\n路径若靠近奇异位形，关节速度会很大。");
  } else {
    caption(fig, "两种插值各有用处：关节插值适合大范围移动；末端插值适合插入、贴着表面走这类任务。");
  }
}

/** 阻抗控制的关节刚度（N·m/rad）与阻尼比 */
const KP: Vec = [20, 8], ZETA = 1.5;
/** 过阻尼：D = 2ζ√(K·M_ii)，M_ii 取运动范围内的最大值 */
const KD: Vec = KP.map((k, i) => 2 * ZETA * Math.sqrt(k * Math.max(mass2(Q0)[i][i], mass2(QG)[i][i])));

interface Imp { q: Vec; p: Vec; a: Vec; F: Vec }

/** 仿真时长与记录间隔（秒） */
const IMP_T = 3.5, IMP_DT = 0.005;

/** 从静止出发，RK4 积分 M q̈ + h = τ = K(q_goal − q) − D q̇ */
const IMP: Imp[] = (() => {
  const torque = (q: Vec, qd: Vec) => KP.map((k, i) => k * (QG[i] - q[i]) - KD[i] * qd[i]);
  const accel = (q: Vec, qd: Vec) => matvec(inv2(mass2(q)), sub(torque(q, qd), bias2(q, qd)));
  const deriv = (x: Vec) => [x[2], x[3], ...accel(x.slice(0, 2), x.slice(2))];
  const h = 1e-3, every = Math.round(IMP_DT / h), out: Imp[] = [];
  let x: Vec = [...Q0, 0, 0];
  for (let n = 0; n <= Math.round(IMP_T / h); n++) {
    if (n % every === 0) {
      const q = x.slice(0, 2), qd = x.slice(2), J = jac2(q);
      out.push({
        q, p: fk2(q)[2],
        a: add(matvec(J, accel(q, qd)), matvec(jdot2(q, qd), qd)),
        F: matvec(inv2(transpose(J)), torque(q, qd)),
      });
    }
    const k1 = deriv(x), k2 = deriv(add(x, mul(k1, h / 2))), k3 = deriv(add(x, mul(k2, h / 2))), k4 = deriv(add(x, mul(k3, h)));
    x = add(x, mul(add(add(k1, mul(k2, 2)), add(mul(k3, 2), k4)), h / 6));
  }
  return out;
})();
const impAt = (time: number) => IMP[Math.round(clamp(time, 0, IMP_T) / IMP_DT)];
const F_PEAK = Math.max(...IMP.map((s) => norm(s.F))), A_PEAK = Math.max(...IMP.map((s) => norm(s.a)));

/** 箭头长度随大小饱和：小值成比例，起步时的大值压到 0.6 以内 */
function squashed(ax: Panel, p: Vec, vec: Vec, x0: number, color: Color, label: string, alpha: number, side = 0) {
  const n = norm(vec);
  if (n < 1e-6) return;
  const len = 0.6 * (1 - Math.exp(-n / x0));
  ax.arrow(p, mul(vec, len / n), color, { lw: 3, ms: 18, alpha });
  if (len < 0.08) return;
  // side ≠ 0 时标签放在箭头侧面，避免与同向的另一个箭头的标签重叠
  const at = add(p, add(mul(vec, (len + (side ? 0 : 0.08)) / n), mul([-vec[1], vec[0]], (side * 0.09) / n)));
  ax.text(at[0], at[1], label, { size: 20, color, ha: "center", va: "center", alpha });
}

export function ik_impedance(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "执行 IK：关节空间阻抗控制");
  const ax = canvas(fig);
  // 慢放：起步的跳变放得最慢
  const time = IMP_T * clamp((t - 9.0) / 21.0, 0, 1) ** 2;
  const st = impAt(time);
  const goal = fade(t, 1.5), go = fade(t, 9.0);
  ax.line(trace(jointMove, TM), { ls: ":", color: BLUE, lw: 2, alpha: 0.7 * fade(t, 30.0) });
  drawArm2(ax, QG, 0.3 * goal, false, BLUE);
  const mid = add(fk2(QG)[1], PE).map((v) => v / 2);
  ax.text(mid[0], mid[1] - 0.1, "IK 解 $q_{\\text{goal}}$", { size: 15, color: BLUE, ha: "center", va: "top", alpha: goal });
  ax.line(IMP.slice(0, Math.round(time / IMP_DT) + 1).map((s) => s.p), { color: ORANGE, lw: 2.5 });
  for (const x of linspace(0, IMP_T, 15)) if (x <= time) ax.dot(impAt(x).p, { color: ORANGE, ms: 6 });
  drawArm2(ax, st.q, 1, false);
  target(ax, PE, goal);
  squashed(ax, st.p, st.F, 1.5, RED, "$F$", go, -1);
  squashed(ax, st.p, st.a, 3, GREEN, "$a$", go);
  txt(fig, 0.58, 0.79, "当前静止 → 设目标 $p_d$ → IK 得 $q_{\\text{goal}}$ → 阻抗控制", 17, fade(t, 0.3));
  txt(fig, 0.60, 0.725, "$\\tau = K\\,(q_{\\text{goal}} - q) - D\\,\\dot q$", 22, fade(t, 4.0));
  txt(fig, 0.60, 0.665, `$K = \\operatorname{diag}(${KP.join(", ")})$，$D = \\operatorname{diag}(${KD.map((d) => fmt(d, 1)).join(", ")})$`,
    15, fade(t, 5.5), "#444444");
  txt(fig, 0.60, 0.615, `阻尼比 $\\zeta$ = ${ZETA} > 1：过阻尼，不会冲过头`, 15, fade(t, 7.0), "#444444");
  txt(fig, 0.60, 0.555, "末端加速度 $a = J\\ddot q + \\dot J\\dot q$，$\\ddot q = M^{-1}(\\tau - h)$", 16, go, GREEN);
  txt(fig, 0.60, 0.505, "对外的力 $F = J^{-\\top}\\tau$（关节力矩折算到末端）", 16, go, RED);
  txt(fig, 0.60, 0.45, `仿真时间 ${fmt(time, 2)} s`, 15, go);
  txt(fig, 0.74, 0.45, `$|F|$ = ${fmt(norm(st.F), 2)} N`, 15, go, RED);
  txt(fig, 0.86, 0.45, `$|a|$ = ${fmt(norm(st.a), 2)} m/s²`, 15, go, GREEN);
  const n = Math.round(time / IMP_DT) + 1;
  const c1 = chart(fig, [0.62, 0.315, 0.34, 0.075], [0, IMP_T], [20, 130], "", "关节角（°）：单调靠近目标", go);
  const c2 = chart(fig, [0.62, 0.175, 0.34, 0.075], [0, IMP_T], [0, 1.1], "仿真时间 (s)", "$|F|$（红）、$|a|$（绿），各除以峰值", go);
  for (const [i, color] of [[0, RED], [1, BLUE]] as const) {
    c1.line([[0, deg(QG[i])], [IMP_T, deg(QG[i])]], { ls: "--", color, lw: 1, alpha: 0.5 * go });
    c1.line(IMP.slice(0, n).map((s, k) => [k * IMP_DT, deg(s.q[i])]), { color, lw: 2, alpha: go });
    c1.text(IMP_T, deg(QG[i]), `$q_${i + 1}$`, { size: 13, color, va: "bottom", ha: "right", alpha: go });
  }
  for (const [key, peak, color] of [["F", F_PEAK, RED], ["a", A_PEAK, GREEN]] as const) {
    c2.line(IMP.slice(0, n).map((s, k) => [k * IMP_DT, norm(s[key]) / peak]), { color, lw: 2, alpha: go });
  }
  for (const c of [c1, c2]) c.line([[time, c === c1 ? 20 : 0], [time, c === c1 ? 130 : 1.1]], { ls: ":", color: "k", lw: 1, alpha: go });
  if (t < 4) {
    caption(fig, "机械臂当前静止。设定目标位置，IK 算出目标关节角（蓝色虚影），再交给关节阻抗控制去追。", fade(t, 0.3));
  } else if (t < 9) {
    caption(fig, "每个关节像接了一根扭簧（刚度 $K$）和一个阻尼器（$D$）。\n$D$ 比临界阻尼还大：过阻尼，不会冲过头。");
  } else if (t < 15) {
    caption(fig, "起步瞬间 $\\dot q = 0$，阻尼不出力，弹簧力矩最大：力（红）和加速度（绿）一下跳到最大——\n是有限的跳变，不是冲量。箭头长度对大值做了压缩。");
  } else if (t < 30) {
    caption(fig, "速度起来后，阻尼抵消一部分弹簧力矩，力迅速变小，随后反向刹车；\n越靠近目标弹簧越松，末端慢慢停下，不冲过头。");
  } else if (t < 38) {
    caption(fig, "末端轨迹（橙）既不是直线，也不同于关节匀速插值（蓝点线）：\n惯量小的关节 2 先动，惯量大的关节 1 后跟上。");
  } else {
    caption(fig, "好处：力有限、到达平稳，对外像弹簧——碰到东西停住时，推力只有 $F = J^{-\\top}K\\,(q_{\\text{goal}} - q)$。\n代价：轨迹和到达时间由动力学决定，只能渐近地靠近目标。");
  }
}
