// 节点「关节空间阻抗控制」的场景动画：单关节的扭簧 + 阻尼器、多关节各配一套、对外像弹簧（推墙）
import { BLUE, boxed, caption, chart, fmt, GREEN, header, ORANGE, PURPLE, RED, txt } from "@/engine/draw";
import type { Color, Fig, Panel, Vec } from "@/engine/fig";
import { clamp, deg, fade, inv2, matvec, mul, norm, rk4, transpose } from "@/engine/math";
import { arm2Canvas, drawArm2, ik2, jac2, Q0 } from "@/models/arm2";
import { damping, simulateImpedance } from "@/models/impedance";

/** 单根杆（均匀细杆 1 kg、长 1 m，绕端点的转动惯量 1/3）：刚度相同，三种阻尼比 */
const I1 = 1 / 3, K1 = 4, TH0 = 0.2, THD = 1.4, T1 = 3, DT1 = 0.01;
const CASES: [number, string, Color][] = [[0.3, "欠阻尼", RED], [1, "临界阻尼", GREEN], [1.5, "过阻尼", BLUE]];
const SPRING = CASES.map(([zeta]) => {
  const d = 2 * zeta * Math.sqrt(K1 * I1), every = Math.round(DT1 / 1e-3), out: number[] = [];
  let x: Vec = [TH0, 0];
  for (let n = 0; n <= Math.round(T1 / 1e-3); n++) {
    if (n % every === 0) out.push(x[0]);
    x = rk4((s) => [s[1], (K1 * (THD - s[0]) - d * s[1]) / I1], x, 1e-3);
  }
  return out;
});

function link(ax: Panel, th: number, color: Color, alpha = 1) {
  ax.line([[0, 0], [Math.cos(th), Math.sin(th)]], { color, lw: 8, cap: "round", alpha });
  ax.circle([0, 0], 0.06, { fc: "white", ec: color, lw: 2.5, alpha });
}

export function jimp_spring(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "一个关节：扭簧 + 阻尼器");
  const time = T1 * clamp((t - 17.0) / 12.0, 0, 1), k = Math.round(time / DT1), go = fade(t, 17.0);
  CASES.forEach(([zeta, name, color], i) => {
    const x0 = 0.03 + 0.175 * i;
    const ax = fig.panel([x0, 0.40, 0.165, 0.40], [-0.5, 1.1], [-0.15, 1.2]);
    ax.polygon([[-0.13, -0.11], [0.13, -0.11], [0, 0]], { fc: "#bbbbbb", ec: "#888888" });
    link(ax, THD, BLUE, 0.25 * fade(t, 1.0));
    if (i === 0) ax.text(Math.cos(THD) + 0.08, Math.sin(THD) + 0.04, "目标 $\\theta_d$", { size: 14, color: BLUE, alpha: fade(t, 1.0) });
    link(ax, SPRING[i][k], color);
    txt(fig, x0 + 0.0825, 0.37, `$\\zeta$ = ${zeta}　${name}`, 15, go, color, { ha: "center" });
  });
  const c = chart(fig, [0.06, 0.17, 0.46, 0.13], [0, T1], [0, 2.0], "时间 (s)", "关节角 $\\theta$（rad）", go);
  c.line([[0, THD], [T1, THD]], { ls: "--", color: BLUE, lw: 1, alpha: 0.6 * go });
  CASES.forEach(([, , color], i) => c.line(SPRING[i].slice(0, k + 1).map((th, n) => [n * DT1, th]), { color, lw: 2, alpha: go }));
  c.line([[time, 0], [time, 2.0]], { ls: ":", color: "k", lw: 1, alpha: go });
  txt(fig, 0.58, 0.79, "控制律：$\\mathit{\\tau} = k\\,(\\theta_d - \\theta) - d\\,\\dot\\theta$", 20, fade(t, 0.3));
  txt(fig, 0.60, 0.725, "$k$：刚度——偏离目标越多，拉回的力矩越大", 15, fade(t, 5.5), "#444444");
  txt(fig, 0.60, 0.675, "$d$：阻尼——转得越快，阻力越大", 15, fade(t, 6.5), "#444444");
  txt(fig, 0.58, 0.60, "代入 $\\mathit{\\tau} = I\\,\\ddot\\theta$（$I$：转动惯量）：", 17, fade(t, 11.5));
  txt(fig, 0.60, 0.535, "$I\\,\\ddot\\theta + d\\,\\dot\\theta + k\\,\\theta = k\\,\\theta_d$", 22, fade(t, 11.5));
  txt(fig, 0.60, 0.475, "← 就是“质量—弹簧—阻尼器”", 15, fade(t, 13.0), "#666666");
  boxed(fig, 0.62, 0.385, "阻尼比 $\\zeta = \\dfrac{d}{2\\sqrt{k\\,I}}$", 20, ORANGE, fade(t, 19.0));
  txt(fig, 0.60, 0.29, "$\\zeta < 1$ 欠阻尼：冲过头、来回晃", 15, fade(t, 29.0), RED);
  txt(fig, 0.60, 0.245, "$\\zeta = 1$ 临界阻尼：最快且不冲过头", 15, fade(t, 31.0), GREEN);
  txt(fig, 0.60, 0.20, "$\\zeta > 1$ 过阻尼：不冲过头，但慢一些", 15, fade(t, 33.5), BLUE);
  if (t < 11.5) {
    caption(fig, "阻抗控制：让每个关节像接了一根扭簧和一个阻尼器。先看一个关节。", fade(t, 0.3));
  } else if (t < 17) {
    caption(fig, "力矩 = 转动惯量 × 角加速度，代进去就是熟悉的质量—弹簧—阻尼器。");
  } else if (t < 29) {
    caption(fig, "三根杆刚度 $k$ 相同、只有阻尼 $d$ 不同，起点和目标（蓝色虚影）也相同。\n决定行为的是阻尼比 $\\zeta$。");
  } else {
    caption(fig, "$\\zeta < 1$ 冲过头再晃回来；$\\zeta = 1$ 最快且不冲过头；$\\zeta > 1$ 不冲过头但慢一些。\n机械臂上通常取临界或略过阻尼。");
  }
}

/** 两连杆：同样的刚度和目标，欠阻尼与过阻尼对比 */
const QD: Vec = [1.2, 0.5], KA: Vec = [20, 8], TA = 4, DTA = 0.01;
const ARM_CASES: [number, string, Color][] = [[0.3, "欠阻尼", RED], [1.5, "过阻尼", BLUE]];
const ARM = ARM_CASES.map(([zeta]) => {
  const D = damping(KA, zeta, [Q0, QD]);
  return { D, frames: simulateImpedance(Q0, QD, KA, D, TA, DTA) };
});

export function jimp_arm(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "多个关节：各配一套扭簧和阻尼器");
  const time = TA * clamp((t - 16.0) / 12.0, 0, 1), k = Math.round(time / DTA), go = fade(t, 16.0);
  ARM_CASES.forEach(([zeta, name, color], i) => {
    const x0 = 0.02 + 0.27 * i, { frames } = ARM[i];
    const ax = fig.panel([x0, 0.34, 0.26, 0.48], [-0.4, 1.4], [-0.2, 1.9]);
    drawArm2(ax, QD, 0.3 * fade(t, 1.0), false, BLUE);
    ax.line(frames.slice(0, k + 1).map((s) => s.p), { color, lw: 2, alpha: go });
    drawArm2(ax, frames[k].q, 1, false);
    txt(fig, x0 + 0.13, 0.30, `$\\zeta$ = ${zeta}　${name}`, 16, go, color, { ha: "center" });
    const c = chart(fig, [x0 + 0.04, 0.16, 0.20, 0.08], [0, TA], [0, 90], "时间 (s)", "关节角（°）", go);
    for (const [j, jc] of [[0, ORANGE], [1, PURPLE]] as const) {
      c.line([[0, deg(QD[j])], [TA, deg(QD[j])]], { ls: "--", color: jc, lw: 1, alpha: 0.6 * go });
      c.line(frames.slice(0, k + 1).map((s, n) => [n * DTA, deg(s.q[j])]), { color: jc, lw: 2, alpha: go });
      c.text(TA, deg(QD[j]), `$q_${j + 1}$`, { size: 13, color: jc, ha: "left", va: "center", alpha: go });
    }
  });
  txt(fig, 0.58, 0.79, "$\\tau = K\\,(q_d - q) - D\\,\\dot q$", 22, fade(t, 0.3));
  txt(fig, 0.60, 0.73, "$K$、$D$ 是对角矩阵：每个关节各自一套", 16, fade(t, 1.5), "#444444");
  txt(fig, 0.58, 0.65, "动力学：$M\\,\\ddot q + h = \\tau$", 18, fade(t, 5.0));
  txt(fig, 0.60, 0.595, "$M$ 不是对角的：关节之间互相拽", 15, fade(t, 6.5), RED);
  txt(fig, 0.60, 0.55, "$h$：科氏力/离心力，随速度出现", 15, fade(t, 8.0), "#444444");
  txt(fig, 0.58, 0.48, "照样按各自的惯量选阻尼：$d_i = 2\\zeta\\sqrt{k_i\\,\\mathit{M}_{ii}}$", 15, fade(t, 10.5));
  txt(fig, 0.60, 0.42, `$K = \\operatorname{diag}(${KA.join(", ")})$`, 15, fade(t, 16.0), "#444444");
  ARM_CASES.forEach(([zeta, , color], i) => {
    txt(fig, 0.60, 0.375 - 0.045 * i, `$\\zeta$ = ${zeta}：$D = \\operatorname{diag}(${ARM[i].D.map((d) => fmt(d, 1)).join(", ")})$`, 15, go, color);
  });
  txt(fig, 0.58, 0.22, "只给了终点：中间怎么走，由弹簧、阻尼和惯量决定", 15, fade(t, 29.0), ORANGE);
  if (t < 5) {
    caption(fig, "多个关节时，每个关节各配一套扭簧和阻尼器：$K$、$D$ 都是对角矩阵。", fade(t, 0.3));
  } else if (t < 16) {
    caption(fig, "但关节之间不再独立：$M$ 的非对角元让关节互相拽，速度大了还有科氏力、离心力。\n实际中照样按每个关节自己的惯量 $\\mathit{M}_{ii}$ 选阻尼。");
  } else if (t < 29) {
    caption(fig, "同样的 $K$、同样的目标（蓝色虚影）：左边欠阻尼，冲过头再晃回来；右边过阻尼，平稳停住。");
  } else {
    caption(fig, "这里只给了终点的关节角，没有规定中间怎么走——\n末端轨迹由弹簧、阻尼和惯量一起决定。");
  }
}

/** 光滑的墙（无摩擦）：只有法向力，末端穿进去多少就推回多少 */
const XW = 1.3, KW = 2000, DW = 40;
const wallForce = (p: Vec, v: Vec): Vec => [-(p[0] > XW ? Math.max(0, KW * (p[0] - XW) + DW * v[0]) : 0), 0];
const QW = ik2([1.6, 0.7])!, TC = 4, DTC = 0.005, F_MAX = 12;
const RUNS = [1, 3].map((s, i) => {
  const K = KA.map((k) => k * s);
  return { K, color: i ? PURPLE : ORANGE, frames: simulateImpedance(Q0, QW, K, damping(K, 1, [Q0, QW]), TC, DTC, wallForce) };
});

export function jimp_contact(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "对外像弹簧：目标在墙后面");
  const ax = arm2Canvas(fig);
  const run = t < 25 ? 0 : 1, start = run ? 27.0 : 4.0;
  const time = TC * clamp((t - start) / 10.0, 0, 1), k = Math.round(time / DTC);
  const { K, color, frames } = RUNS[run], st = frames[k];
  ax.rect(XW, 0.3, 0.12, 1.5, { fc: "#dddddd", ec: "#999999", lw: 1, hatch: true });
  drawArm2(ax, QW, 0.3 * fade(t, 1.0), false, BLUE);
  ax.text(1.45, 0.55, "目标 $q_d$", { size: 15, color: BLUE, va: "top", alpha: fade(t, 1.0) });
  ax.line(frames.slice(0, k + 1).map((s) => s.p), { color, lw: 2 });
  drawArm2(ax, st.q, 1, false);
  // 末端推墙的力 = 墙对末端的力取反
  const push = mul(st.ext, -1), formula = matvec(inv2(transpose(jac2(st.q))), K.map((kk, i) => kk * (QW[i] - st.q[i])));
  if (norm(push) > 0.05) {
    const vec = mul(push, Math.min(0.06, 0.55 / norm(push)));
    ax.arrow(st.p, vec, RED, { lw: 3, ms: 18 });
    ax.text(st.p[0] + vec[0] / 2, st.p[1] + 0.1, "$F$", { size: 20, color: RED, ha: "center" });
  }
  txt(fig, 0.04, 0.80, `$K = \\operatorname{diag}(${K.join(", ")})$，$\\zeta$ = 1`, 17, fade(t, 0.3), color);
  txt(fig, 0.58, 0.79, "目标设在墙后（蓝色虚影）；墙光滑、固定", 16, fade(t, 0.3));
  txt(fig, 0.58, 0.72, "停住时 $\\dot q = 0$：$\\tau = K\\,(q_d - q)$", 18, fade(t, 14.0));
  txt(fig, 0.58, 0.655, "由力的映射 $\\tau = J^\\top F$：", 16, fade(t, 15.5));
  boxed(fig, 0.62, 0.585, "$F = J^{-\\top}K\\,(q_d - q)$", 22, RED, fade(t, 16.5));
  txt(fig, 0.58, 0.505, `推墙的力：仿真 ${fmt(norm(push), 2)} N，公式 ${fmt(norm(formula), 2)} N`, 15, fade(t, 16.5));
  const g = fade(t, 4.0);
  const c = chart(fig, [0.62, 0.27, 0.34, 0.15], [0, TC], [0, F_MAX], "仿真时间 (s)", "推墙的力（N），冲击处截断", g);
  RUNS.forEach((r, i) => {
    const n = i < run ? r.frames.length : i === run ? k + 1 : 0;
    c.line(r.frames.slice(0, n).map((s, m) => [m * DTC, Math.min(F_MAX, norm(s.ext))]), { color: r.color, lw: 2, alpha: g });
    if (n) c.text(TC, norm(r.frames[n - 1].ext), `$K$ ×${i ? 3 : 1}`, { size: 13, color: r.color, ha: "right", va: "bottom", alpha: g });
  });
  c.line([[time, 0], [time, F_MAX]], { ls: ":", color: "k", lw: 1, alpha: g });
  txt(fig, 0.58, 0.19, "刚度 ×3 → 推墙的力 ×3：力的大小由 $K$ 和误差决定", 15, fade(t, 37.0), PURPLE);
  if (t < 4) {
    caption(fig, "阻抗控制最大的好处：对外像一根弹簧。把目标设在一堵墙后面，会怎样？", fade(t, 0.3));
  } else if (t < 14) {
    caption(fig, "末端撞上墙，有一下冲击；随后贴着光滑的墙滑到受力平衡的位置，停住。");
  } else if (t < 25) {
    caption(fig, "停住时关节力矩只剩弹簧那一项。由 $\\tau = J^\\top F$，推墙的力 $F = J^{-\\top}K\\,(q_d - q)$——\n仿真和公式对得上：误差和刚度都是我们定的，力就是可控的。");
  } else if (t < 37) {
    caption(fig, "把刚度加到三倍，再来一次。");
  } else {
    caption(fig, "刚度就是“软硬”：刚度大，接近位置控制，碰到东西硬顶；刚度小，碰到人或物体更安全。");
  }
}
