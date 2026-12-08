// 节点「对角刚度放进电机」的场景动画：20 ms 延迟会振荡、MIT 模式的电机高频环、以前直接执行力矩、
// 关节刚度 JᵀKJ 取对角设成电机 kp（kd、目标速度也能算）、偏置力矩折进目标位置
import { boxed, captions, chart, fmt, GRAY, GREEN, header, matrix, ORANGE, PURPLE, RED, BLUE, tagged, txt } from "@/engine/draw";
import type { Color, Fig, Vec } from "@/engine/fig";
import { clamp, deg, fade, linspace, matmul, transpose } from "@/engine/math";
import { jointSprings, poseSprings, Q_START, taskJac, tipSprings } from "@/models/arm3";
import { goalChip } from "@/models/goals";
import { drawChain, L3 } from "@/models/planar";
import { spring } from "@/models/slider";

/** 延迟用 τ，它是标量，不加箭头；k_p、k_d 的下标也不是向量 */
const TAU = "\\mathit{\\tau}", KP = "k_{\\mathit{p}}", KD = "k_{\\mathit{d}}";

/** 一维示意：16.5 Hz 的振动模态（1 kg、手和结构 10 kN/m、硬件阻尼 4 N·s/m），加 800 N/m 的软件弹簧，环路延迟 20 ms */
const M1 = 1, KS = 1e4, C1 = 4, K1 = 800, DELAY = 0.02, T1 = 1.5, H1 = 1e-4;
/** 电机就地执行 kp 那份刚度，其余 k − kp 晚到 DELAY（折叠恒等式）；从 0.1 mm 起振，返回 [时间 s, 位移 mm] */
function mode1d(kp: number): Vec[] {
  const n = Math.round(T1 / H1), nd = Math.round(DELAY / H1), xs = [1e-4], out: Vec[] = [[0, 0.1]];
  let v = 0;
  for (let i = 0; i < n; i++) {
    const x = xs[i], xd = xs[Math.max(0, i - nd)];
    v += (H1 * (-KS * x - C1 * v - K1 * xd + kp * (xd - x))) / M1;
    xs.push(x + H1 * v);
    if ((i + 1) % 20 === 0) out.push([(i + 1) * H1, 1000 * xs[i + 1]]);
  }
  return out;
}
const MODE = [0, K1].map(mode1d);
const AMP_END = MODE.map((xs) => Math.max(...xs.slice(-75).map(([, x]) => Math.abs(x))));

/** 一维示意的位移曲线：每条 [轨迹, 开始画的时刻, 颜色]，6 秒画完 */
function modeChart(fig: Fig, rect: Vec, alpha: number, t: number, runs: [Vec[], number, Color][]) {
  const c = chart(fig, rect, [0, T1], [-1.25, 1.25], "时间 (s)", "位移（mm）", alpha);
  c.line([[0, 0], [T1, 0]], { color: "#cccccc", lw: 1, alpha });
  for (const [xs, start, color] of runs) {
    if (t < start) continue;
    const k = Math.round(clamp((t - start) / 6, 0, 1) * (xs.length - 1));
    c.line(xs.slice(0, k + 1), { color, lw: 1.2, alpha: fade(t, start) });
  }
  return c;
}

/** 图坐标里以 (cx, cy) 为中心的方框加居中文字 */
function card(fig: Fig, cx: number, cy: number, w: number, h: number, s: string, color: Color, fill: Color, alpha: number) {
  fig.full.rect(cx - w / 2, cy - h / 2, w, h, { fc: fill, ec: color, lw: 1.5, alpha });
  txt(fig, cx, cy, s, 13, alpha, color, { ha: "center", linespacing: 1.3 });
}

/** 推秋千：16.5 Hz 振动两个周期里，速度 ẋ、不延迟的弹簧力 −kx、晚 20 ms 的弹簧力 */
const F_V = 16.5, WV = 2 * Math.PI * F_V, LAG = deg(WV * DELAY), T_MS = 2000 / F_V;
const TS = linspace(0, T_MS, 241);
/** 晚到的弹簧力和速度同向（往振动里灌能量）的时间段，单位 ms */
const PUMP: Vec[] = [];
TS.forEach((tm, i) => {
  const s = tm / 1000, pump = -Math.sin(WV * (s - DELAY)) * Math.cos(WV * s) > 0;
  if (pump && (i === 0 || !PUMP.length || PUMP[PUMP.length - 1][1] < TS[i - 1])) PUMP.push([tm, tm]);
  else if (pump) PUMP[PUMP.length - 1][1] = tm;
});

export function ms_delay(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "20 ms 延迟会振荡");
  goalChip(fig, [3], fade(t, 0.3));
  const a = fade(t, 0.3), d = fade(t, 10.0);
  card(fig, 0.12, 0.725, 0.13, 0.075, "上位机\n算力矩", ORANGE, "#fff4e8", a);
  card(fig, 0.30, 0.725, 0.13, 0.075, "主控板\n转发指令", GRAY, "#f3f3f3", a);
  card(fig, 0.47, 0.725, 0.11, 0.075, "电机\n出力", GREEN, "#eef8ee", a);
  fig.full.arrow([0.19, 0.725], [0.04, 0], GRAY, { lw: 1.5, ms: 9, alpha: a });
  fig.full.arrow([0.37, 0.725], [0.04, 0], GRAY, { lw: 1.5, ms: 9, alpha: a });
  fig.full.line([[0.12, 0.772], [0.12, 0.79], [0.47, 0.79], [0.47, 0.772]], { color: RED, lw: 1.8, alpha: d });
  txt(fig, 0.295, 0.812, "算出来 → 实际执行：约 20 ms", 13, d, RED, { ha: "center" });
  txt(fig, 0.30, 0.665, "其中 ≈ 15 ms 在固件里", 12, fade(t, 16.0), "#666666", { ha: "center" });

  const g = fade(t, 23.5), gp = fade(t, 38.0);
  const ca = chart(fig, [0.06, 0.19, 0.46, 0.36], [0, T_MS], [-1.45, 1.45], "时间（ms）", "16.5 Hz 振动的两个周期（归一化）", g);
  for (const [s, e] of PUMP) ca.rect(s, -1.15, e - s, 2.3, { fc: "#fbe0e0", alpha: gp });
  ca.text(PUMP[0][0] + 2, -1.12, "灌能量", { size: 12, color: RED, va: "bottom", alpha: gp });
  ca.line([[0, 0], [T_MS, 0]], { color: "#cccccc", lw: 1, alpha: g });
  ca.line(TS.map((tm) => [tm, Math.cos((WV * tm) / 1000)]), { color: GRAY, lw: 2, alpha: g });
  ca.line(TS.map((tm) => [tm, -Math.sin((WV * tm) / 1000)]), { color: GREEN, lw: 1.6, ls: "--", alpha: fade(t, 25.0) });
  ca.line(TS.map((tm) => [tm, -Math.sin(WV * (tm / 1000 - DELAY))]), { color: RED, lw: 2.2, alpha: fade(t, 27.0) });
  ca.text(2, 1.42, "速度 $\\dot x$", { size: 12, color: GRAY, va: "top", alpha: g });
  ca.text(26, 1.42, "不延迟的弹簧力 $-k\\,x$", { size: 12, color: GREEN, va: "top", alpha: fade(t, 25.0) });
  ca.text(76, 1.42, "晚 20 ms 的弹簧力", { size: 12, color: RED, va: "top", alpha: fade(t, 27.0) });

  tagged(fig, 0.58, 0.80, "问题", "手扶住末端：16–17 Hz 持续细抖，松手就停", 15, a);
  txt(fig, 0.60, 0.75, "J2/J3/J4 振幅约 10 mrad（rms）", 14, fade(t, 4.0), "#666666");
  tagged(fig, 0.58, 0.685, "原因", "算出来到实际执行，晚约 20 ms", 15, d);
  txt(fig, 0.60, 0.635, "大头 ≈ 15 ms 在机械臂固件里：软件砍不掉", 14, fade(t, 16.0), "#666666");
  boxed(fig, 0.59, 0.565, `$\\mathit{F}(t) = -k\\,x(t - ${TAU})$`, 17, RED, g);
  txt(fig, 0.80, 0.565, `$${TAU}$ ≈ 20 ms`, 13, g, "#666666");
  txt(fig, 0.59, 0.49, `16.5 Hz：20 ms ≈ 1/3 个周期，滞后 ${fmt(LAG, 0)}°`, 15, fade(t, 27.0));
  txt(fig, 0.59, 0.43, "晚到的弹簧力 ≈ 和速度同向", 15, fade(t, 31.0), RED);
  txt(fig, 0.59, 0.355, "像推秋千：顺着运动推，越推越高", 16, gp, PURPLE, { weight: "bold" });
  txt(fig, 0.59, 0.29, `等效负阻尼 $c_{\\text{eq}} \\approx -k${TAU}$：往振动里灌能量`, 14, fade(t, 42.0));
  txt(fig, 0.59, 0.235, "灌进去的多过硬件阻尼耗散的 → 振荡停不下来", 14, fade(t, 46.0), "#666666");
  captions(fig, t, [
    [0.3, "串级上了真机：手扶住末端时，机械臂以 16 Hz 左右持续细抖，一松手就停。"],
    [10, "原因是延迟：上位机按位置算出力矩，到电机真正执行要晚约 20 ms；\n其中大头约 15 ms 在机械臂固件里，软件砍不掉。"],
    [23.5, `对 16 Hz 的振动，20 ms 差不多是 1/3 个周期：弹簧力按 20 ms 前的位置算，\n到的时候已滞后 ${fmt(LAG, 0)}°，几乎和速度同向。`],
    [38, "像推秋千：每一推都顺着运动方向，越推越高。延迟的弹簧等效成负阻尼，往振动里灌能量，振荡停不下来。"],
  ]);
}

export function ms_mit(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "MIT 模式：电机里的高频环");
  goalChip(fig, [3], fade(t, 0.3));
  const a = fade(t, 0.3), s = fade(t, 8.5), loc = fade(t, 22.5), late = fade(t, 39.0);
  fig.full.rect(0.06, 0.70, 0.46, 0.10, { fc: "#fff4e8", ec: ORANGE, lw: 1.5, alpha: a });
  txt(fig, 0.08, 0.775, "上位机 · 200 Hz（每 5 ms 一条指令）", 14, a, ORANGE, { weight: "bold" });
  txt(fig, 0.08, 0.727, `发下 5 个数：$q_{\\text{des}},\\ \\dot q_{\\text{des}},\\ ${KP},\\ ${KD},\\ \\tau_{\\text{ff}}$`, 14, s);
  fig.full.arrow([0.29, 0.70], [0, -0.115], RED, { lw: 2, ms: 10, ls: "--", alpha: a });
  txt(fig, 0.305, 0.643, "CAN → 主控板 → 电机：晚约 20 ms", 13, a, RED);
  fig.full.rect(0.06, 0.36, 0.46, 0.22, { fc: "#eef8ee", ec: GREEN, lw: 1.5, alpha: a });
  txt(fig, 0.08, 0.555, "电机 MIT 环 · 20 kHz（每 50 µs 一次）", 14, a, GREEN, { weight: "bold" });
  txt(fig, 0.15, 0.48, "读编码器 $q,\\ \\dot q$", 13, s, "k", { ha: "center" });
  txt(fig, 0.30, 0.48, "算 $\\tau$", 13, s, "k", { ha: "center" });
  txt(fig, 0.43, 0.48, "出力", 13, s, "k", { ha: "center" });
  fig.full.arrow([0.20, 0.48], [0.055, 0], GREEN, { lw: 1.5, ms: 8, alpha: s });
  fig.full.arrow([0.325, 0.48], [0.065, 0], GREEN, { lw: 1.5, ms: 8, alpha: s });
  fig.full.curvedArrow([0.43, 0.455], [0.15, 0.455], -0.25, GREEN, { lw: 1.5, ms: 9, alpha: s });
  txt(fig, 0.29, 0.385, "每 50 µs 转一圈", 12, s, GREEN, { ha: "center" });

  txt(fig, 0.06, 0.30, "同样 5 ms 里：", 13, loc, "#666666");
  fig.full.line([[0.14, 0.255], [0.50, 0.255]], { color: "#cccccc", lw: 1, alpha: loc });
  fig.full.line([[0.14, 0.24], [0.14, 0.27]], { color: RED, lw: 3, alpha: loc });
  txt(fig, 0.06, 0.255, "上位机", 13, loc, RED);
  txt(fig, 0.505, 0.255, "1 次", 13, loc, RED);
  for (let i = 0; i < 100; i++) {
    const x = 0.14 + (0.36 * i) / 99;
    fig.full.line([[x, 0.19], [x, 0.215]], { color: GREEN, lw: 0.8, alpha: loc });
  }
  txt(fig, 0.06, 0.2025, "电机", 13, loc, GREEN);
  txt(fig, 0.505, 0.2025, "100 次", 13, loc, GREEN);

  tagged(fig, 0.58, 0.80, "想法", "延迟砍不掉 → 交给电机底层的高频环", 15, a);
  txt(fig, 0.60, 0.745, "MIT 模式：电机每 50 µs 执行一次", 14, s, "#444444");
  fig.eq(0.58, 0.675, [
    ["$\\tau_{\\text{motor}} = {}$", "k"], [`$${KP}\\,(q_{\\text{des}} - q) + ${KD}\\,(\\dot q_{\\text{des}} - \\dot q)$`, GREEN],
    ["$\\ +\\ $", "k"], ["$\\tau_{\\text{ff}}$", RED],
  ], {
    size: 16, alpha: s,
    braces: [{ i: 1, label: "电机就地：不经过 20 ms", color: GREEN, alpha: loc, size: 13 }, { i: 3, label: "晚 20 ms", color: RED, alpha: late, size: 13 }],
  });
  txt(fig, 0.60, 0.555, "$q,\\ \\dot q$：电机自己每 50 µs 读的编码器", 13, loc, GREEN);
  txt(fig, 0.60, 0.515, "→ 弹簧、阻尼两项一直跟着真实的位置和速度", 13, fade(t, 26.0), GREEN);
  txt(fig, 0.60, 0.45, "$\\tau_{\\text{ff}}$：上位机 20 ms 前算好的常数，到了已过时", 13, late, RED);
  txt(fig, 0.60, 0.41, `$q_{\\text{des}},\\ \\dot q_{\\text{des}}$ 晚到，弹簧和阻尼照样拉着真实的 $q,\\ \\dot q$`, 13, fade(t, 45.0), "#444444");
  txt(fig, 0.59, 0.33, `要躲开延迟：把弹簧尽量放进 $${KP}$、$${KD}$`, 16, fade(t, 54.5), PURPLE, { weight: "bold" });
  captions(fig, t, [
    [0.3, "延迟砍不掉，就换个思路：利用 MIT 模式，让电机底层的高频环来完成。"],
    [8.5, `MIT 模式下，电机每 50 µs 算一次力矩：$${KP}$ 乘位置差，加 $${KD}$ 乘速度差，再加前馈力矩；\n这 5 个数由上位机每 5 ms 发一次。`],
    [22.5, `关键在于：$${KP}$、$${KD}$ 两项里的 $q,\\ \\dot q$ 是电机自己每 50 µs 读的编码器。\n上位机发一条指令的工夫，电机已经算了 100 次，这两项不经过那 20 ms。`],
    [39, "只有上位机发下来的数是晚到的：前馈力矩是 20 ms 前算好的常数，到了已经过时；\n目标位置、目标速度晚到，弹簧和阻尼却仍然拉着真实的位置和速度。"],
    [54.5, `所以要躲开延迟，就把弹簧尽量放进 $${KP}$ 和 $${KD}$ 里。`],
  ]);
}

export function ms_old(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "以前：算好力矩，直接执行");
  goalChip(fig, [3], fade(t, 0.3));
  const a = fade(t, 0.3), j = fade(t, 9.5), old = fade(t, 24.5), bad = fade(t, 35.0);
  const ax = fig.panel([0.02, 0.33, 0.54, 0.45], [-0.3, 1.45], [-0.2, 1.05]);
  poseSprings(ax, BLUE, "虚拟滑块", a, a, j);
  const c = modeChart(fig, [0.06, 0.17, 0.46, 0.11], bad, t, [[MODE[0], 35.0, RED]]);
  c.text(T1, 1.25, `一维示意，整根 ${K1} N/m 弹簧晚 20 ms：0.1 → ${fmt(AMP_END[0], 1)} mm`, { size: 12, color: RED, ha: "right", va: "bottom", alpha: bad });

  txt(fig, 0.58, 0.80, "① 末端算合力 / 力矩", 16, a, "k", { weight: "bold" });
  boxed(fig, 0.59, 0.745, "$F_{\\text{in}} = K_{\\text{in}}\\,(p_{\\text{ref}} - p) + D_{\\text{in}}\\,(v_{\\text{ff}} - v)$", 15, GREEN, fade(t, 2.0));
  txt(fig, 0.60, 0.69, "转动同理：姿态差、角速度差 → 力矩", 13, fade(t, 4.0), "#666666");
  txt(fig, 0.58, 0.625, "② 乘 $J^\\top$ 折算到每个关节", 16, j, "k", { weight: "bold" });
  boxed(fig, 0.59, 0.565, "$\\tau_{\\text{joint}} = J^\\top (F,\\ \\tau) + \\tau_{\\text{g}} + \\tau_{\\text{f}}$", 15, GREEN, fade(t, 11.0));
  txt(fig, 0.60, 0.51, "加上重力、摩擦补偿：每个关节要出的力矩", 13, fade(t, 13.0), "#666666");
  txt(fig, 0.60, 0.47, "顺便去耦：力矩搬到作用点、阻尼取 3×3 块对角", 13, fade(t, 17.0), PURPLE);
  tagged(fig, 0.58, 0.40, "以前", "直接让电机执行这个力矩", 15, old);
  txt(fig, 0.60, 0.345, `全部当前馈：$\\tau_{\\text{ff}} = \\tau_{\\text{joint}}$，$${KP} = 0$`, 13, fade(t, 27.0));
  tagged(fig, 0.58, 0.28, "后果", "整根弹簧都在 $\\tau_{\\text{ff}}$ 里，全部晚 20 ms", 15, bad);
  txt(fig, 0.60, 0.225, "→ 16 Hz 越振越大", 14, fade(t, 39.0), RED);
  captions(fig, t, [
    [0.3, "先看力矩怎么算：末端笛卡尔阻抗按位置差和速度差，算出末端要出的合力和力矩。"],
    [9.5, "再乘 $J^\\top$ 折算到每个关节，加上重力和摩擦补偿，就是每个关节要出的力矩；\n去耦也顺便在这一步做：力矩搬到作用点，阻尼取块对角。"],
    [24.5, `以前的做法，就是让电机直接执行这个力矩：全部当前馈 $\\tau_{\\text{ff}}$ 发下去，$${KP} = 0$。`],
    [35, "于是整根弹簧都在前馈里，全部晚到 20 ms。一维试一下：同样 16 Hz 的振动，越振越大。"],
  ]);
}

/** 示意臂末端的刚度：平动 x、y 各 800 N/m，转动 24 Nm/rad；换到关节空间 K_q = JᵀKJ */
const K_CART = [[K1, 0, 0], [0, K1, 0], [0, 0, 24]];
const JQ = taskJac(Q_START), KQ = matmul(transpose(JQ), matmul(K_CART, JQ));
/** 三个关节的 kp 标签：左端位置（数据坐标） */
const KP_LABEL: Vec[] = [[0.2, -0.14], [-0.17, 0.98], [0.97, 0.72]];

export function ms_diag(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "取对角，设成电机的 kp");
  goalChip(fig, [3], fade(t, 0.3));
  const a = fade(t, 0.3), q = fade(t, 12.5), sp = fade(t, 26.0), cpl = fade(t, 33.0);
  const ax = fig.panel([0.02, 0.38, 0.50, 0.44], [-0.35, 1.3], [-0.25, 1.05]);
  const pts = drawChain(ax, L3, Q_START, { alpha: a });
  ax.line([pts[2], pts[3]], { color: ORANGE, lw: 9, cap: "round", alpha: a });
  ax.circle(pts[3], 0.04, { fc: "k", alpha: a });
  tipSprings(ax, Q_START, BLUE, a * (1 - 0.75 * sp));
  ax.text(0.97, -0.13, "末端弹簧 $K$", { size: 13, color: BLUE, va: "center", alpha: a * (1 - 0.6 * sp) });
  for (const p of pts.slice(0, 3)) ax.circle(p, 0.055, { fc: "#e6f4e6", ec: GREEN, lw: 2.5, alpha: sp });
  jointSprings(ax, Q_START, GREEN, sp);
  KP_LABEL.forEach(([x, y], i) => ax.text(x, y, `$${KP.replace("}", "}" + (i + 1))} = ${fmt(KQ[i][i], 0)}$`, { size: 14, color: GREEN, va: "center", alpha: sp }));
  ax.text(-0.33, 0.45, "电机 20 kHz\n就地执行", { size: 13, color: GREEN, va: "center", alpha: sp });

  txt(fig, 0.05, 0.33, "示意臂：$K = \\operatorname{diag}(800,\\ 800,\\ 24)$", 14, a, BLUE);
  txt(fig, 0.05, 0.225, "$K_{\\mathit{q}} = J^\\top K J =$", 16, q);
  matrix(fig, 0.205, 0.29, [["", "", ""], ["", "", ""], ["", "", ""]], 0.06, 0.042, 15, q);
  for (let i = 0; i < 3; i++) {
    for (let k = 0; k < 3; k++) {
      const diag = i === k, color = diag ? (sp > 0 ? GREEN : "k") : ORANGE;
      txt(fig, 0.205 + (k + 0.5) * 0.06, 0.29 - (i + 0.5) * 0.042, `$${fmt(KQ[i][k], 0)}$`, 15, diag ? q : fade(t, 16.0), color, { ha: "center", ...(diag && sp > 0 ? { weight: "bold" } : {}) });
    }
  }
  txt(fig, 0.40, 0.25, `■ 对角 → 电机 $${KP}$`, 13, sp, GREEN);
  txt(fig, 0.40, 0.205, "■ 非对角 → 上位机", 13, cpl, ORANGE);

  txt(fig, 0.58, 0.80, "① 末端弹簧 $K$：对角", 16, a, "k", { weight: "bold" });
  txt(fig, 0.60, 0.75, "$K_{\\text{in}} = \\operatorname{diag}(800,\\,800,\\,800,\\,24,\\,24,\\,24)$", 13, fade(t, 3.0), "#666666");
  txt(fig, 0.58, 0.685, "② 换到关节：$K_{\\mathit{q}} = J^\\top K J$，非对角", 16, q, "k", { weight: "bold" });
  txt(fig, 0.60, 0.635, "一个关节动了，别的关节也要出力：关节间耦合", 13, fade(t, 16.0), "#666666");
  txt(fig, 0.58, 0.57, `③ 取对角 → 每个关节的 $${KP}$`, 16, sp, GREEN, { weight: "bold" });
  boxed(fig, 0.59, 0.515, `$${KP} = \\operatorname{diag}(K_{\\mathit{q}})$`, 15, GREEN, fade(t, 27.0));
  txt(fig, 0.73, 0.515, "电机 20 kHz 就地执行", 13, fade(t, 27.0), GREEN);
  txt(fig, 0.60, 0.455, "非对角的耦合：留在上位机，仍晚 20 ms", 13, cpl, ORANGE);
  txt(fig, 0.60, 0.415, "真机：J1 302、J2 299、J3 191 Nm/rad，腕部几十", 13, fade(t, 40.0));
  txt(fig, 0.58, 0.35, `④ 每个关节的 $${KD}$ 也能算`, 16, fade(t, 52.0), "k", { weight: "bold" });
  txt(fig, 0.60, 0.30, `由惯量和 $K_{\\mathit{q}}$ 算出高频那部分阻尼，交给电机就地做`, 13, fade(t, 53.5), "#666666");
  txt(fig, 0.58, 0.235, "⑤ 目标速度也能算", 16, fade(t, 61.5), "k", { weight: "bold" });
  txt(fig, 0.60, 0.185, "$\\dot q_{\\text{des}} = J^{+}(v_{\\text{ff}},\\ \\omega_{\\text{ff}})$：导纳外环给的参考速度", 14, fade(t, 62.5));
  captions(fig, t, [
    [0.3, "现在换个分法。末端笛卡尔设的弹簧 $K$ 是对角的：平动 800 N/m，转动 24 Nm/rad，各方向互不相干。"],
    [12.5, "换到关节空间，$K_{\\mathit{q}} = J^\\top K J$ 就不再是对角的了：\n一个关节动了，别的关节也要跟着出力，这是关节之间的耦合。"],
    [26, `再取 $K_{\\mathit{q}}$ 的对角，作为每个关节自己的弹簧，直接设成电机的 $${KP}$，由 20 kHz 的硬件环就地执行；\n非对角的耦合留在上位机算。`],
    [40, `真机上：J1 的 $${KP}$ 是 302 Nm/rad，J2 299，J3 191，腕部几十。`],
    [52, `每个关节的 $${KD}$ 也可以算出来：由惯量和刚度算出高频那部分阻尼，交给电机就地做。`],
    [61.5, "目标速度也可以算：导纳外环给出末端的参考速度，乘雅可比的伪逆，就是每个关节的目标速度。"],
  ]);
}

/** 折叠示意里真实位置的晃动：t0 秒开始，周期 2 s，测量值晚 LAG_V 秒（示意，把延迟放大了） */
const T_WOBBLE = 15, LAG_V = 0.3;
const wobble = (t: number) => (t < T_WOBBLE ? 0 : 0.05 * fade(t, T_WOBBLE, 2) * Math.sin(Math.PI * (t - T_WOBBLE)));

export function ms_fold(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "偏置力矩放进目标位置");
  goalChip(fig, [3], fade(t, 0.3));
  const a = fade(t, 0.3), id = fade(t, T_WOBBLE), e1 = fade(t, 45.5), res = fade(t, 58.5);
  txt(fig, 0.06, 0.815, `电机里的弹簧：一头拉着真实的 $q$，另一头钉在 $q_{\\text{des}}$`, 13, a, "#666666");
  const P = fig.panel([0.06, 0.60, 0.46, 0.18], [-0.05, 1.25], [-0.5, 0.5], false);
  const xq = 0.3 + wobble(t), xm = 0.3 + wobble(t - LAG_V), xd = xm + 0.55;
  P.line([[0, -0.12], [1.2, -0.12]], { color: "#bbbbbb", lw: 2, alpha: a });
  P.rect(xm - 0.04, -0.12, 0.08, 0.28, { fc: null, ec: "#999999", lw: 1.5, ls: "--", alpha: a });
  P.rect(xq - 0.04, -0.12, 0.08, 0.28, { fc: "#444444", alpha: 0.85 * a });
  P.text(xq, 0.2, "$q$", { size: 14, ha: "center", va: "bottom", alpha: a });
  P.text(xm - 0.06, 0.0, "$q_{\\text{meas}}$（晚 20 ms）", { size: 12, color: "#666666", ha: "right", va: "center", alpha: a });
  spring(P, xq + 0.04, xd, 0.02, 0.07, GREEN, a, 6);
  P.text((xq + xd) / 2, 0.12, `$${KP}$`, { size: 14, color: GREEN, ha: "center", va: "bottom", alpha: a });
  P.line([[xd, -0.22], [xd, 0.28]], { color: GREEN, lw: 3, alpha: a });
  P.text(xd, 0.3, "$q_{\\text{des}}$", { size: 14, color: GREEN, ha: "center", va: "bottom", alpha: a });
  P.dblArrow([xm, -0.3], [xd, -0.3], ORANGE, { alpha: a });
  P.text((xm + xd) / 2, -0.34, `$\\tau_{\\text{b}} / ${KP}$`, { size: 13, color: ORANGE, ha: "center", va: "top", alpha: a });

  txt(fig, 0.06, 0.565, `一维示意：同一个 16 Hz 模态，只改 $${KP}$ 占整根弹簧的比例`, 13, e1, "#666666");
  const c = modeChart(fig, [0.06, 0.33, 0.46, 0.18], e1, t, [[MODE[0], 45.5, RED], [MODE[1], 51.5, GREEN]]);
  c.text(T1, 1.25, `$${KP} = 0$（以前）：0.1 → ${fmt(AMP_END[0], 1)} mm`, { size: 12, color: RED, ha: "right", va: "bottom", alpha: fade(t, 48.0) });
  c.text(0.05, -1.25, `$${KP}$ = 100%：0.1 → ${fmt(AMP_END[1], 3)} mm`, { size: 12, color: GREEN, va: "bottom", alpha: fade(t, 54.0) });

  const pw = fig.panel([0.08, 0.17, 0.44, 0.08], [-1.7, 2.6], [0, 1], false);
  txt(fig, 0.06, 0.28, "真机 16 Hz 手扶振动的模态功率（按实测振型，正 = 自激）", 13, res, "#444444");
  pw.line([[0, 0], [0, 1]], { color: "#888888", lw: 1.2, alpha: res });
  pw.text(-0.08, 0.98, "← 耗散", { size: 12, color: "#666666", ha: "right", va: "top", alpha: res });
  pw.text(0.08, 0.98, "自激 →", { size: 12, color: "#666666", va: "top", alpha: res });
  pw.rect(0.46, 0.4, 0.71, 0.26, { fc: RED, alpha: 0.75 * res });
  pw.text(1.25, 0.53, "改前 +0.46 ~ +1.17", { size: 12, color: RED, va: "center", alpha: res });
  const r2 = fade(t, 61.5);
  pw.rect(-1.44, 0.05, 1.12, 0.26, { fc: GREEN, alpha: 0.75 * r2 });
  pw.text(-1.4, 0.18, "改后 −1.44 ~ −0.32", { size: 12, color: "#ffffff", va: "center", alpha: r2 });

  tagged(fig, 0.58, 0.80, "做法", "偏置力矩整合进目标位置", 17, a);
  txt(fig, 0.60, 0.73, "$\\tau_{\\text{b}}$：上位机算的整个关节力矩 $\\tau_{\\text{joint}}$", 15, fade(t, 2.0), "#666666");
  boxed(fig, 0.59, 0.645, `$q_{\\text{des}} = q_{\\text{meas}} + \\tau_{\\text{b}} / ${KP}$`, 19, GREEN, fade(t, 5.0));
  fig.eq(0.585, 0.545, [
    [`$${KP}\\,(q_{\\text{des}} - q) = {}$`, "k"], ["$\\tau_{\\text{b}}$", ORANGE], ["$\\ +\\ $", "k"], [`$${KP}\\,(q_{\\text{meas}} - q)$`, GREEN],
  ], {
    size: 18, alpha: id,
    braces: [{ i: 1, label: "晚 20 ms", color: ORANGE, alpha: fade(t, 20.5), size: 14 }, { i: 3, label: "电机就地拉回", color: GREEN, alpha: fade(t, 22.5), size: 14 }],
  });
  txt(fig, 0.60, 0.41, `$-${KP}\\,q$：在电机里，没有延迟`, 15, fade(t, 31.0), GREEN);
  txt(fig, 0.60, 0.36, `$+${KP}\\,q_{\\text{meas}}$：抵掉 $\\tau_{\\text{b}}$ 里晚到的对角刚度`, 15, fade(t, 35.0));
  txt(fig, 0.60, 0.31, "→ 晚到的只剩耦合项；总刚度不变", 16, fade(t, 39.0), PURPLE, { weight: "bold" });
  tagged(fig, 0.58, 0.225, "效果", "16 Hz 手扶振动：自激 → 耗散", 17, res);
  captions(fig, t, [
    [0.3, `最后，上位机算出的整个关节力矩看成一个偏置力矩 $\\tau_{\\text{b}}$，把它整合进目标位置：\n目标位置取测量值，加上 $\\tau_{\\text{b}} / ${KP}$。`],
    [15, `代进电机的公式：电机输出 $\\tau_{\\text{b}}$，再加 $${KP}$ 乘测量值减真实值。\n真实位置等于测量值时正好是 $\\tau_{\\text{b}}$；手臂一动，电机就地把它拉回来。`],
    [31, `$-${KP} q$ 在电机里，没有延迟；$+${KP} q_{\\text{meas}}$ 正好抵掉 $\\tau_{\\text{b}}$ 里对角那份晚到的刚度。\n晚到的只剩耦合项，总刚度不变。`],
    [45.5, `一维试一下：$${KP} = 0$（以前的做法），越振越大；$${KP}$ 等于整根弹簧，同样的振动很快衰减。`],
    [58.5, "真机上，16 Hz 的手扶振动，模态功率从 +0.46 ~ +1.17 的自激，变成 −0.32 ~ −1.44 的耗散。"],
  ]);
}
