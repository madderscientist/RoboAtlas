// 节点「速度前馈」的场景动画：内环阻尼的目标速度改了三版（方框图 + 正反馈捷径）、二阶临界阻尼低通与自动截止频率
import { boxed, captions, chart, fmt, GRAY, GREEN, header, ORANGE, RED, tagged, txt } from "@/engine/draw";
import type { Color, Fig, Vec } from "@/engine/fig";
import { fade, linspace } from "@/engine/math";
import { goalChip } from "@/models/goals";

/** 方框图里的一个方块（图坐标，中心 + 宽高） */
function box(fig: Fig, c: Vec, w: number, h: number, label: string, color: Color, alpha: number, size = 14) {
  fig.full.rect(c[0] - w / 2, c[1] - h / 2, w, h, { fc: "#ffffff", ec: color, lw: 1.5, alpha });
  txt(fig, c[0], c[1], label, size, alpha, color, { ha: "center" });
}

/** 折线，最后一段画成箭头 */
function wire(fig: Fig, pts: Vec[], color: Color, alpha: number, lw = 1.6) {
  if (pts.length > 2) fig.full.line(pts.slice(0, -1), { color, lw, alpha });
  const [a, b] = pts.slice(-2);
  fig.full.arrow(a, [b[0] - a[0], b[1] - a[1]], color, { lw, ms: 9, alpha });
}

const Y = 0.66, W = 0.09, H = 0.07, VY = 0.79;
const S: Vec = [0.09, Y], O: Vec = [0.22, Y], I: Vec = [0.37, Y], A: Vec = [0.50, Y], V: Vec = [0.295, VY];
/** 正反馈捷径：传感器 → 外环 → v_ref → 前馈 → 内环 → 机械臂 → 又被传感器测到 */
const LOOP: Vec[][] = [
  [[S[0] + W / 2, Y], [O[0] - W / 2, Y]],
  [[O[0], Y + H / 2], [O[0], VY], [V[0] - 0.035, VY]],
  [[V[0] + 0.035, VY], [I[0], VY], [I[0], Y + H / 2]],
  [[I[0] + W / 2, Y], [A[0] - W / 2, Y]],
  [[A[0], Y - H / 2], [A[0], 0.555], [S[0], 0.555], [S[0], Y - H / 2]],
];

const VERSIONS: [number, string, string, Color][] = [
  [15.5, "第 1 版：$v_{\\text{ff}} = 0$", "拖着走发沉", GRAY],
  [28.0, "第 2 版：$v_{\\text{ff}} = v_{\\text{ref}}$", "真机上发抖", RED],
  [59.5, "第 3 版：$v_{\\text{ff}} = H(s)\\,v_{\\text{ref}}$", "轻快、不抖", GREEN],
];

export function vff_versions(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "内环的目标速度给什么");
  goalChip(fig, [0], fade(t, 0.3));
  const a = fade(t, 0.3), ver = VERSIONS.filter(([at]) => t >= at).length - 1;
  const [vLabel, vColor] = ver < 0 ? ["?", GRAY] : [["× 0", "× 1", "$H(s)$"][ver], VERSIONS[ver][3]];
  const hot = fade(t, 38.0) * (1 - fade(t, 59.5));
  for (const seg of LOOP) fig.full.line(seg, { color: RED, lw: 9, alpha: 0.22 * hot, cap: "round" });
  box(fig, S, W, H, "力传感器", "k", a);
  box(fig, O, W, H, "外环 · 导纳", "#1f77b4", a);
  box(fig, I, W, H, "内环 · 阻抗", GREEN, a);
  box(fig, A, W, H, "机械臂", "k", a);
  box(fig, V, 0.07, 0.055, vLabel, vColor, a, 16);
  wire(fig, LOOP[0], "k", a);
  wire(fig, [[O[0] + W / 2, Y], [I[0] - W / 2, Y]], "k", a);
  wire(fig, LOOP[3], "k", a);
  wire(fig, LOOP[4], "k", a);
  wire(fig, LOOP[1], "k", a);
  wire(fig, LOOP[2], "k", a);
  txt(fig, 0.155, Y + 0.022, "$F$", 14, a, "k", { ha: "center" });
  txt(fig, 0.295, Y + 0.022, "$p_{\\text{ref}}$", 14, a, "k", { ha: "center" });
  txt(fig, 0.435, Y + 0.022, "$\\tau$", 14, a, "k", { ha: "center" });
  txt(fig, O[0] - 0.008, 0.75, "$v_{\\text{ref}}$", 14, a, "k", { ha: "right" });
  txt(fig, I[0] + 0.008, 0.75, "$v_{\\text{ff}}$", 14, a, vColor, { ha: "left" });
  txt(fig, 0.295, 0.53, "手扶着末端：末端一动，测到的力也跟着变", 12, a, "#777777", { ha: "center" });
  boxed(fig, 0.04, 0.45, "内环：$F_{\\text{in}} = K_{\\text{in}}\\,(p_{\\text{ref}} - p) + D_{\\text{in}}\\,(v_{\\text{ff}} - v)$", 16, GREEN, a);
  VERSIONS.forEach(([at, title, verdict, color], i) => {
    const y = 0.36 - 0.065 * i, al = fade(t, at) * (i === ver ? 1 : 0.5);
    txt(fig, 0.05, y, title, 16, al, color, i === ver ? { weight: "bold" } : {});
    txt(fig, 0.33, y, verdict, 15, al, color);
  });

  const v0 = a * (1 - fade(t, 15.5));
  txt(fig, 0.58, 0.80, "拖起来要轻快：内环阻尼里的 $v_{\\text{ff}}$ 给什么？", 17, v0, "k", { weight: "bold" });
  txt(fig, 0.60, 0.745, "$v_{\\text{ff}}$：给内环的目标速度", 15, v0, "#444444");
  txt(fig, 0.60, 0.70, "它决定拖起来的手感，前后改了三版", 15, fade(t, 6.0) * v0, "#444444");
  const v1 = fade(t, 15.5) * (1 - fade(t, 28.0));
  txt(fig, 0.58, 0.80, VERSIONS[0][1], 18, v1, GRAY);
  tagged(fig, 0.58, 0.745, "问题", "拖着走发沉，像在糖浆里", 15, v1);
  tagged(fig, 0.58, 0.69, "原因", "阻尼 $-D_{\\text{in}}\\,v$ 一直把末端往回拽", 15, fade(t, 19.0) * v1);
  txt(fig, 0.60, 0.645, "要拉得动，虚拟滑块得多领先末端一截：", 14, fade(t, 21.0) * v1, "#444444");
  txt(fig, 0.62, 0.595, "$K_{\\text{in}}^{-1} D_{\\text{in}}\\, v$", 17, fade(t, 21.0) * v1);
  const v2 = fade(t, 28.0) * (1 - fade(t, 59.5));
  txt(fig, 0.58, 0.80, VERSIONS[1][1], 18, v2, RED);
  tagged(fig, 0.58, 0.745, "做法", "低频 $v_{\\text{ref}} \\approx v$，阻力正好抵消", 15, v2);
  tagged(fig, 0.58, 0.69, "新问题", "真机一试：反而发抖", 15, fade(t, 33.0) * v2, RED);
  tagged(fig, 0.58, 0.635, "原因", "多了一条捷径（红色回路）：", 15, fade(t, 38.0) * v2);
  txt(fig, 0.60, 0.59, "力 → 外环 → $v_{\\text{ref}}$ → $\\times D_{\\text{in}}$ → 力 → 又被测到", 14, fade(t, 38.0) * v2, "#444444");
  txt(fig, 0.60, 0.545, "虚拟质量越轻，这条路增益越大", 14, fade(t, 45.0) * v2, "#444444");
  txt(fig, 0.60, 0.505, "环路延迟 ≈ 21 ms：通信、电机响应、力传感器滤波", 14, fade(t, 49.0) * v2, "#444444");
  txt(fig, 0.60, 0.465, "高频处相位一错开，越抖越推 → 自激", 14, fade(t, 53.0) * v2, RED);
  const v3 = fade(t, 59.5);
  txt(fig, 0.58, 0.80, VERSIONS[2][1], 18, v3, GREEN);
  tagged(fig, 0.58, 0.745, "解法", "$v_{\\text{ref}}$ 先过低通 $H(s)$", 15, v3);
  tagged(fig, 0.58, 0.69, "效果", "低频照样抵消阻力 → 轻快", 15, fade(t, 62.0));
  txt(fig, 0.625, 0.645, "高频切断捷径 → 不抖", 15, fade(t, 64.5), GREEN);
  txt(fig, 0.60, 0.575, "$H(s)$ 怎么选：下一段", 14, fade(t, 66.0), GRAY);
  captions(fig, t, [
    [0.3, "我们希望拖起来轻快。内环阻尼写成 $D_{\\text{in}}(v_{\\text{ff}} - v)$，$v_{\\text{ff}}$ 给什么决定了手感，前后改了三版。"],
    [15.5, "第 1 版给零，拖起来却发沉：阻尼一直把末端往回拽，虚拟滑块得领先一截才拉得动。"],
    [28, "第 2 版干脆直接给 $v_{\\text{ref}}$，低频正好抵消阻力，可真机一试反而发抖。"],
    [38, "原来它开出一条捷径：力 → $v_{\\text{ref}}$ → 力，又被传感器测到。虚拟质量越轻增益越大，\n再加上约 21 ms 的延迟，高频处相位一错开就自激了。"],
    [59.5, "所以第 3 版先过低通：低频照样抵消阻力，拖着轻快；高频把捷径切断，就不抖了。"],
  ]);
}

/** 一阶、巴特沃斯、二阶临界阻尼低通：阶跃响应（时间以 1/f_c 为单位）和幅频（f/f_c） */
const W0 = 2 * Math.PI, ZB = Math.SQRT1_2, WD = W0 * Math.sqrt(1 - ZB * ZB);
const FILTERS: [string, Color, (x: number) => number, (r: number) => number][] = [
  ["一阶", GRAY, (x) => 1 - Math.exp(-W0 * x), (r) => -10 * Math.log10(1 + r * r)],
  ["二阶巴特沃斯", ORANGE, (x) => 1 - Math.exp(-ZB * W0 * x) * (Math.cos(WD * x) + (ZB / Math.sqrt(1 - ZB * ZB)) * Math.sin(WD * x)),
    (r) => -10 * Math.log10(1 + r ** 4)],
  ["二阶临界阻尼", GREEN, (x) => 1 - (1 + W0 * x) * Math.exp(-W0 * x), (r) => -20 * Math.log10(1 + r * r)],
];
const XS = linspace(0, 1, 201), LOGF = linspace(-1, 1.25, 201);
const OVERSHOOT = 100 * (Math.max(...XS.map(FILTERS[1][2])) - 1), BW = Math.sqrt(Math.SQRT2 - 1);
/** 自动截止频率：延迟 21 ms + 力传感器 20 Hz 低通；内环 k_in = 800、m = 1 kg */
const TAU0 = 0.021, F_W = 20, TAU_W = 1 / (2 * Math.PI * F_W), F_DELAY = 1 / (4 * Math.PI * (TAU0 + TAU_W));
const W_IN = Math.min(Math.sqrt(800 / 1), 22), F_INNER = (0.8 * W_IN) / (2 * Math.PI);

export function vff_filter(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "二阶临界阻尼低通");
  goalChip(fig, [0], fade(t, 0.3));
  const g = fade(t, 0.3), g2 = fade(t, 8.5);
  const cs = chart(fig, [0.06, 0.54, 0.44, 0.24], [0, 1], [0, 1.15], "时间 × $f_c$", "阶跃响应", g);
  cs.line([[0, 1], [1, 1]], { color: "#cccccc", lw: 1, alpha: g });
  const cm = chart(fig, [0.06, 0.17, 0.44, 0.24], [-1, 1.25], [-50, 5], "$f / f_c$（对数）", "增益（dB）", g2);
  for (const [x, s] of [[0, "1"], [1, "10"]] as const) {
    cm.line([[x, -50], [x, 5]], { color: "#eeeeee", lw: 1, alpha: g2 });
    cm.text(x + 0.03, -48, s, { size: 12, color: "#888888", va: "bottom", alpha: g2 });
  }
  cm.line([[-1, -3], [1.25, -3]], { color: "#bbbbbb", lw: 1, ls: "--", alpha: g2 });
  cm.text(1.25, -3, "−3 dB", { size: 12, color: "#888888", ha: "left", va: "center", alpha: g2 });
  FILTERS.forEach(([name, color, step, mag], i) => {
    const show = i === 2 ? g : g2, lw = i === 2 ? 2.5 : 1.8;
    cs.line(XS.map((x) => [x, step(x)]), { color, lw, alpha: show });
    cm.line(LOGF.map((x) => [x, mag(10 ** x)]), { color, lw, alpha: show });
    txt(fig, 0.36, 0.64 - 0.035 * i, name, 13, show, color);
  });
  cm.dot([Math.log10(BW), -3], { color: GREEN, ms: 7, alpha: fade(t, 19.0) });
  cm.text(Math.log10(BW) - 0.05, -6, `${fmt(BW, 2)} $f_c$`, { size: 12, color: GREEN, ha: "right", va: "top", alpha: fade(t, 19.0) });

  tagged(fig, 0.58, 0.80, "问题", "低通选哪种？截止频率取多少？", 15, g);
  boxed(fig, 0.58, 0.705, "$H(s) = \\left(\\frac{\\omega_c}{s + \\omega_c}\\right)^2$", 18, GREEN, fade(t, 2.0));
  txt(fig, 0.79, 0.72, "二阶临界阻尼：", 13, fade(t, 2.0), "#444444");
  txt(fig, 0.79, 0.685, "两个相同的一阶串起来", 13, fade(t, 2.0), "#444444");
  txt(fig, 0.58, 0.625, "比一阶：高频每十倍频降 40 dB（一阶 20 dB）", 14, fade(t, 8.5));
  txt(fig, 0.58, 0.59, `比巴特沃斯：阶跃零超调（巴特沃斯 ${fmt(OVERSHOOT, 1)}%）`, 14, fade(t, 13.0));
  tagged(fig, 0.58, 0.555, "代价", `−3 dB 带宽只有 ${fmt(BW, 2)} $f_c$`, 14, fade(t, 19.0), "#666666");
  txt(fig, 0.58, 0.50, "截止频率自动取：", 16, fade(t, 24.5));
  boxed(fig, 0.74, 0.50, "$f_c = \\min(f_{\\text{delay}},\\ f_{\\text{inner}})$", 15, GREEN, fade(t, 24.5));
  txt(fig, 0.60, 0.435, "$f_{\\text{delay}} = \\dfrac{1}{4\\pi(\\tau_0 + \\mathit{\\tau}_w)}$", 16, fade(t, 27.0));
  txt(fig, 0.79, 0.445, `$\\tau_0$ ≈ ${TAU0 * 1000} ms：通信 + 电机`, 12, fade(t, 27.0), "#666666");
  txt(fig, 0.79, 0.415, "$\\mathit{\\tau}_w$：力传感器低通", 12, fade(t, 27.0), "#666666");
  txt(fig, 0.62, 0.375, "在 $f_{\\text{delay}}$ 处，延迟只吃掉 0.5 rad ≈ 29° 相位", 13, fade(t, 33.0), "#444444");
  txt(fig, 0.60, 0.325, "$f_{\\text{inner}} = 0.8\\,\\omega_{\\text{in}} / 2\\pi$，$\\omega_{\\text{in}} = \\min(\\sqrt{k_{\\text{in}} / m},\\ 22)$", 15, fade(t, 39.0));
  txt(fig, 0.58, 0.272, `例：力传感器低通 ${F_W} Hz → $f_{\\text{delay}}$ ≈ ${fmt(F_DELAY, 2)} Hz`, 13, fade(t, 44.0));
  txt(fig, 0.60, 0.238, `$k_{\\text{in}}$ = 800 N/m、m = 1 kg → $f_{\\text{inner}}$ ≈ ${fmt(F_INNER, 2)} Hz`, 13, fade(t, 44.0));
  txt(fig, 0.60, 0.20, `→ $f_c$ ≈ ${fmt(Math.min(F_DELAY, F_INNER), 2)} Hz`, 14, fade(t, 46.5), GREEN);
  txt(fig, 0.58, 0.158, "关掉前馈：25 ms 内指数衰减到 0，力矩不跳", 13, fade(t, 50.5), "#444444");
  captions(fig, t, [
    [0.3, "低通选哪种？我们用二阶临界阻尼，也就是两个相同的一阶串起来。"],
    [8.5, `它比一阶的高频衰减快一倍（−40 dB/十倍频），又不像巴特沃斯那样阶跃超调（${fmt(OVERSHOOT, 1)}%）；\n代价是 −3 dB 带宽只有 ${fmt(BW, 2)} $f_c$。`],
    [24.5, "截止频率自动取两个上限里较小的那个。一个看延迟：保证截止频率处，延迟只吃掉 0.5 rad 相位。"],
    [39, `另一个看内环：要比内环带宽再慢一截，内环才跟得上。力传感器低通取 ${F_W} Hz 时，$f_c$ ≈ ${fmt(Math.min(F_DELAY, F_INNER), 2)} Hz。`],
    [50.5, "最后，关掉前馈时让它在 25 ms 内指数衰减到零，力矩就不会突然跳一下。"],
  ]);
}
