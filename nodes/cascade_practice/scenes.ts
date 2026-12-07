// 节点「串级的落地细节」的场景动画：阻尼自动取临界 + 半隐式与全隐式积分对比、逐轴与范数死区 + 零刚度漂移、防卷绕（挡板拿开时的弹弓）
import { BLUE, boxed, captions, chart, fmt, GRAY, GREEN, header, PURPLE, RED, tagged, txt } from "@/engine/draw";
import type { Color, Fig, Panel, Vec } from "@/engine/fig";
import { clamp, deg, fade, linspace, norm, rad } from "@/engine/math";
import { goalChip } from "@/models/goals";
import { cascade, drawSlider, realX, type SliderOpts } from "@/models/slider";

/** 极端工况：转动惯量 0.005、刚度 100、卡顿一步 50 ms；阻尼按临界取 */
const I_X = 0.005, K_X = 100, DT_X = 0.05, D_X = Math.max(1.0, 2 * Math.sqrt(I_X * K_X)), X0 = 0.05, STEPS = 8;

/** 一步更新 [x, v] 的 2×2 矩阵：半隐式只有阻尼隐式，全隐式弹簧也隐式 */
function stepMatrix(implicit: boolean): number[][] {
  const den = 1 + (D_X / I_X) * DT_X + (implicit ? (K_X / I_X) * DT_X * DT_X : 0), g = (DT_X * K_X) / (I_X * den);
  return [[1 - DT_X * g, DT_X / den], [-g, 1 / den]];
}
const ITER = [false, true].map((implicit) => {
  const S = stepMatrix(implicit), xs = [X0];
  let s = [X0, 0];
  for (let n = 0; n < STEPS; n++) {
    s = [S[0][0] * s[0] + S[0][1] * s[1], S[1][0] * s[0] + S[1][1] * s[1]];
    xs.push(s[0]);
  }
  // 主特征值：实根取绝对值大的那个（带符号），复根取模
  const tr = S[0][0] + S[1][1], det = S[0][0] * S[1][1] - S[0][1] * S[1][0], disc = tr * tr - 4 * det;
  const roots = disc >= 0 ? [(tr + Math.sqrt(disc)) / 2, (tr - Math.sqrt(disc)) / 2] : [Math.sqrt(det)];
  return { xs, lam: roots.reduce((a, b) => (Math.abs(b) > Math.abs(a) ? b : a)) };
});

/** 折线画到 ±ylim 为止，出界的那一段画成箭头 */
function clipped(c: Panel, pts: Vec[], ylim: number, color: Color, alpha: number) {
  for (let k = 0; k + 1 < pts.length; k++) {
    const [a, b] = [pts[k], pts[k + 1]];
    if (Math.abs(b[1]) <= ylim) {
      c.line([a, b], { color, lw: 2, alpha });
      c.dot(b, { color, ms: 6, alpha });
      continue;
    }
    const y = Math.sign(b[1]) * ylim, u = (y - a[1]) / (b[1] - a[1]);
    c.arrow(a, [u * (b[0] - a[0]), y - a[1]], color, { lw: 2, ms: 10, alpha });
    return;
  }
}

export function prac_numeric(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "阻尼自动取临界 · 全隐式积分");
  goalChip(fig, [2, 3], fade(t, 0.3));
  const g1 = fade(t, 26.0), c1 = chart(fig, [0.06, 0.52, 0.44, 0.26], [0, STEPS], [-0.3, 0.3], "积分步数", "外环转角误差（rad）", g1);
  c1.line([[0, 0], [STEPS, 0]], { color: "#cccccc", lw: 1, alpha: g1 });
  ([[26.0, RED], [47.0, GREEN]] as const).forEach(([start, color], i) => {
    const n = Math.floor(clamp((t - start) / 1.2, 0, STEPS));
    c1.dot([0, X0], { color, ms: 6, alpha: fade(t, start) });
    clipped(c1, ITER[i].xs.slice(0, n + 1).map((x, k) => [k, x]), 0.3, color, fade(t, start));
  });
  txt(fig, 0.33, 0.755, `半隐式：每步 ×(${fmt(ITER[0].lam, 2)})`, 14, fade(t, 30.0), RED);
  txt(fig, 0.33, 0.72, `全隐式：每步 ×${fmt(ITER[1].lam, 2)}`, 14, fade(t, 49.0), GREEN);

  const g2 = fade(t, 14.0), c2 = chart(fig, [0.06, 0.17, 0.44, 0.22], [0, 400], [0, 100], "外环刚度 $k$（N/m）", "阻尼 $d$（N·s/m）", g2);
  ([[1, BLUE], [5, GRAY]] as const).forEach(([m, color]) => {
    c2.line(linspace(0, 400, 101).map((k) => [k, Math.max(20, 2 * Math.sqrt(m * k))]), { color, lw: 2, alpha: g2 });
    c2.text(400, Math.max(20, 2 * Math.sqrt(m * 400)), ` $m_{\\mathit{v}}$ = ${m} kg`, { size: 12, color, va: "center", alpha: g2 });
  });
  c2.text(30, 17, "$d_{\\min}$ = 20 兜底", { size: 12, color: "#888888", va: "top", alpha: fade(t, 19.0) });

  tagged(fig, 0.58, 0.80, "问题", "$k$ 加大、$m$ 减小，阻尼就不够 → 来回晃", 15, fade(t, 0.3));
  tagged(fig, 0.58, 0.745, "解法", "阻尼跟着刚度、质量自动算", 15, fade(t, 14.0));
  boxed(fig, 0.60, 0.69, "$d = \\max(d_{\\min},\\ 2\\zeta\\sqrt{m_{\\mathit{v}}\\,k})$", 16, BLUE, fade(t, 14.0));
  txt(fig, 0.60, 0.635, "默认 $\\zeta = 1$：临界，最快又不冲过头", 14, fade(t, 16.0), "#444444");
  txt(fig, 0.60, 0.598, "$k = 0$：$d_{\\min}$ 兜底（20 N·s/m、1 N·m·s/rad）", 14, fade(t, 19.0), "#444444");
  tagged(fig, 0.58, 0.545, "问题", "外环用半隐式积分：卡顿一步就炸", 15, fade(t, 26.0));
  txt(fig, 0.60, 0.505, `卡顿 $\\Delta t$ = ${DT_X * 1000} ms，$I$ = ${I_X}，$k$ = ${K_X}`, 13, fade(t, 28.0), RED);
  tagged(fig, 0.58, 0.465, "原因", "弹簧是显式的：用旧位置算力，步长一大就过冲", 15, fade(t, 42.0));
  tagged(fig, 0.58, 0.41, "解法", "全隐式：弹簧也隐式", 15, fade(t, 47.0));
  boxed(fig, 0.60, 0.335, "$v_{n+1} = \\dfrac{v_n + \\frac{\\Delta t}{m}\\,\\big(k\\,(p_t - p_n) + F\\big)}{1 + \\frac{d}{m}\\Delta t + \\frac{k}{m}\\Delta t^2}$", 14, GREEN, fade(t, 47.0));
  tagged(fig, 0.58, 0.245, "效果", "分母多出 $\\frac{k}{m}\\Delta t^2$ → 任意步长都稳", 15, fade(t, 52.0));
  txt(fig, 0.60, 0.20, "姿态用轴角的指数映射更新，旋转矩阵保持正交", 13, fade(t, 54.0), "#777777");
  captions(fig, t, [
    [0.3, "我们希望刚度从很硬调到零都稳。可要是各调各的，刚度一加大、质量一减小，阻尼就不够了，会来回晃。"],
    [14, "所以让阻尼跟着自动算，$\\zeta = 1$ 取临界；刚度为零（自由拖动）时再用最小阻尼兜底。"],
    [26, `外环要离散积分。半隐式（阻尼隐式、弹簧显式）碰上卡顿 ${DT_X * 1000} ms、惯量小、刚度大，\n误差每步乘 ${fmt(ITER[0].lam, 2)}，几步就炸——因为弹簧用的是旧位置，步长一大就冲过头。`],
    [47, "换成全隐式，弹簧也隐式，分母多出 $\\frac{k}{m}\\Delta t^2$，这样任意正刚度、任意步长都稳定。"],
  ]);
}

/** 死区 0.35 N；输入 0.8 N，方向在 5°–85° 之间来回扫，最后停在 20° */
const DZ = 0.35, FIN = 0.8, CYCLES = 1 + Math.acos(25 / 40) / (2 * Math.PI);
const perAxis = (f: Vec): Vec => f.map((v) => Math.sign(v) * Math.max(Math.abs(v) - DZ, 0));
const byNorm = (f: Vec): Vec => f.map((v) => (v * Math.max(norm(f) - DZ, 0)) / norm(f));

function forcePlane(fig: Fig, x0: number, name: string, color: Color, f: Vec, out: Vec, alpha: number, axisBands: boolean) {
  const ax = fig.panel([x0, 0.47, 0.25, 0.36], [-0.25, 1.0], [-0.25, 1.0]);
  if (axisBands) {
    ax.rect(-DZ, -0.25, 2 * DZ, 1.25, { fc: "#fbe3e3", alpha });
    ax.rect(-0.25, -DZ, 1.25, 2 * DZ, { fc: "#fbe3e3", alpha });
  } else ax.circle([0, 0], DZ, { fc: "#e3f2e3", alpha });
  ax.line([[-0.25, 0], [1.0, 0]], { color: "#999999", lw: 1, alpha });
  ax.line([[0, -0.25], [0, 1.0]], { color: "#999999", lw: 1, alpha });
  ax.text(0.98, -0.03, "$F_x$", { size: 13, color: "#777777", ha: "right", va: "top", alpha });
  ax.text(0.03, 0.98, "$F_y$", { size: 13, color: "#777777", va: "top", alpha });
  ax.arrow([0, 0], f, "#aaaaaa", { lw: 2.5, ms: 12, alpha });
  if (norm(out) > 1e-3) ax.arrow([0, 0], out, color, { lw: 3, ms: 13, alpha });
  txt(fig, x0 + 0.125, 0.445, name, 15, alpha, color, { ha: "center" });
  const ang = (v: Vec) => fmt(deg(Math.atan2(v[1], v[0])), 0);
  txt(fig, x0 + 0.125, 0.405, `输入 ${ang(f)}° → 输出 ${norm(out) > 1e-3 ? ang(out) : "—"}°`, 13, alpha, "#555555", { ha: "center" });
}

/** 残余 0.06 N 的假力：零刚度 vs 有弹簧（150 N/m） */
const FAKE = 0.06, D_MIN = 20, K_S = 150, T_D = 30;
const DRIFT = [0, K_S].map((k) => cascade({ mv: 1, k, d: Math.max(D_MIN, 2 * Math.sqrt(k)), hand: () => 0, sensed: () => FAKE }, T_D, 0.05));

export function prac_drift(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "死区与零刚度漂移");
  goalChip(fig, [2], fade(t, 0.3));
  const sweep = clamp((t - 0.3) / 21.0, 0, 1), th = rad(45 - 40 * Math.cos(2 * Math.PI * CYCLES * sweep));
  const f: Vec = [FIN * Math.cos(th), FIN * Math.sin(th)];
  forcePlane(fig, 0.03, "逐轴死区", RED, f, perAxis(f), fade(t, 0.3), true);
  forcePlane(fig, 0.29, "范数死区", GREEN, f, byNorm(f), fade(t, 12.5), false);

  const g = fade(t, 38.5), time = T_D * clamp((t - 38.5) / 12.0, 0, 1), k = Math.round(time / 0.05);
  const c = chart(fig, [0.06, 0.17, 0.46, 0.12], [0, T_D], [0, 100], "时间 (s)", "漂移（mm）", g);
  ([[GREEN, `有弹簧 ${K_S} N/m`], [RED, "零刚度"]] as const).forEach(([color, name], i) => {
    const frames = DRIFT[1 - i];
    if (t > 38.5) c.line(frames.slice(0, k + 1).map((s, n) => [n * 0.05, 1000 * s.p]), { color, lw: 2, alpha: g });
    const end = frames[k];
    c.text(time, 1000 * end.p + (i ? 4 : 6), name, { size: 12, color, ha: "right", va: "bottom", alpha: g });
  });

  txt(fig, 0.58, 0.80, `死区：零点噪声不该让它动（默认 ${DZ} N / 0.02 N·m）`, 15, fade(t, 0.3), "#444444");
  tagged(fig, 0.58, 0.745, "问题", "逐轴：小分量先被吞掉 → 方向吸到坐标轴上", 15, fade(t, 4.0));
  tagged(fig, 0.58, 0.69, "解法", "按范数：只缩短、不转向", 15, fade(t, 12.5));
  boxed(fig, 0.60, 0.63, "$F\\,(\\lVert F\\rVert - d) / \\lVert F\\rVert$", 16, GREEN, fade(t, 12.5));
  tagged(fig, 0.58, 0.545, "新问题", "零刚度时，末端自己漂走", 15, fade(t, 22.5));
  tagged(fig, 0.58, 0.49, "原因", "重力没扣干净", 15, fade(t, 29.5));
  txt(fig, 0.60, 0.445, `残余 0.41 N − 死区 ${DZ} N = ${FAKE} N 的假力`, 14, fade(t, 29.5), "#444444");
  txt(fig, 0.60, 0.40, `有弹簧：${FAKE} ÷ ${K_S} = ${fmt((1000 * FAKE) / K_S, 1)} mm，看不见`, 14, fade(t, 38.5), GREEN);
  txt(fig, 0.60, 0.36, `零刚度：${FAKE} ÷ ${D_MIN} = ${fmt((1000 * FAKE) / D_MIN, 0)} mm/s，一直漂`, 14, fade(t, 43.0), RED);
  tagged(fig, 0.58, 0.29, "解法", "力传感器清零（Tare），或做工具重力标定", 15, fade(t, 51.0));
  captions(fig, t, [
    [0.3, "力传感器零点有噪声，得加个死区。可要是逐轴做，斜着轻推时小分量先被吞掉，方向就被吸到坐标轴上了。"],
    [12.5, "改成按范数做就好了：力的大小超过死区才放行，只缩短、不转向。"],
    [22.5, "可真机上还碰到一件怪事：一切到零刚度，末端就自己慢慢漂走。"],
    [29.5, `原来是重力没扣干净，传感器上留了 0.41 N，比 ${DZ} N 的死区多出 ${FAKE} N。`],
    [38.5, `有弹簧时只偏 ${fmt((1000 * FAKE) / K_S, 1)} mm；零刚度时被一直积分，变成 ${fmt((1000 * FAKE) / D_MIN, 0)} mm/s 的匀速漂移。`],
    [51, "所以要给力传感器清零（Tare），或者做好工具的重力标定。"],
  ]);
}

/** 传感器上游的障碍挡住末端（传感器测不到它的反力）；手推 8 N（0.3–2.3 s），2.8 s 时障碍撤走；外环零刚度、阻尼 20 */
const PUSH = 8, WALL = 0.05, UNTIL = 2.8, LAG = 0.05, T_W = 4.5;
const push = (t: number) => PUSH * clamp((t - 0.3) / 0.1, 0, 1) * clamp((2.3 - t) / 0.1, 0, 1);
const WINDUP = [undefined, LAG].map((lag) => cascade({ mv: 1, k: 0, d: D_MIN, hand: push, wall: { x: WALL, until: UNTIL }, lag }, T_W, 0.01));
const WALL_MAX = WINDUP.map((frames) => Math.max(...frames.map((f) => f.wall)));

export function prac_windup(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "防卷绕：别让虚拟滑块跑远");
  goalChip(fig, [3], fade(t, 0.3));
  const g = fade(t, 36.0);
  const c = chart(fig, [0.06, 0.17, 0.46, 0.12], [0, T_W], [0, 0.9], "仿真时间 (s)", "末端位置（m）", g);
  c.rect(0.3, 0, 2.0, 0.9, { fc: "#f2f2f2", alpha: g });
  c.text(1.3, 0.9, `手推 ${PUSH} N`, { size: 12, color: "#888888", ha: "center", va: "top", alpha: g });
  c.line([[UNTIL, 0], [UNTIL, 0.9]], { color: "#999999", lw: 1, ls: "--", alpha: g });
  c.text(UNTIL - 0.05, 0.9, "障碍撤走", { size: 12, color: "#888888", ha: "right", va: "top", alpha: g });
  ([[36.0, 0.3, 20.0, "不限领先量", RED], [73.0, 70.0, 11.5, `领先量 ≤ ${LAG * 1000} mm`, GREEN]] as const).forEach(([start, show, dur, name, color], i) => {
    if (t < show) return;
    const time = T_W * clamp((t - start) / dur, 0, 1), k = Math.round(time / 0.01), f = WINDUP[i][k], y0 = 0.62 - 0.21 * i;
    const ax = fig.panel([0.03, y0, 0.53, 0.19], [-0.04, 1.16], [-0.09, 0.1]);
    const o: SliderOpts = { u: 0.06, x0: 0, k: false, force: t > start ? push(time) : 0, alpha: fade(t, show) };
    const a = o.alpha ?? 1, xr = realX(f, o);
    if (time < UNTIL) {
      const face = realX({ ...f, p: WALL }, o) + o.u / 2;
      ax.rect(face, -0.07, 0.03, 0.07 + o.u / 2, { fc: "#dddddd", ec: "#999999", lw: 1, hatch: true, alpha: a });
      if (i === 0) ax.text(face + 0.045, -0.06, "传感器上游的障碍（肘部、关节限位）", { size: 12, color: "#888888", va: "center", alpha: a });
    }
    // 手柄经力传感器连在末端上：障碍顶的是末端，传感器只测到手的力
    ax.line([[xr, o.u / 2], [xr, 1.05 * o.u]], { color: "#777777", lw: 2, alpha: a });
    ax.rect(xr - 0.012, o.u / 2, 0.024, 0.012, { fc: PURPLE, ec: PURPLE, lw: 1, alpha: a });
    if (i === 0) ax.text(0.24, 0.085, "紫色：力传感器（手柄和机械臂之间）", { size: 12, color: PURPLE, va: "center", alpha: a });
    drawSlider(ax, f, 0, o);
    txt(fig, 0.04, y0 + 0.175, name, 15, a, color);
    if (t > start) c.line(WINDUP[i].slice(0, k + 1).map((s, n) => [n * 0.01, s.p]), { color, lw: 2, alpha: fade(t, start) });
  });

  const A = 1 - fade(t, 70.0);
  txt(fig, 0.58, 0.80, "外环的虚拟滑块：闭着眼积分", 16, fade(t, 0.3) * A, "k", { weight: "bold" });
  boxed(fig, 0.59, 0.745, "$m_{\\mathit{v}}\\,\\dot v_{\\text{ref}} + D_{\\text{out}}\\,v_{\\text{ref}} + K_{\\text{out}}\\,(p_{\\text{ref}} - p_t) = F$", 14, BLUE, fade(t, 2.0) * A);
  txt(fig, 0.60, 0.685, "方程里没有真实末端 $p$：它默认真臂会跟上", 14, fade(t, 6.0) * A, "#444444");
  txt(fig, 0.60, 0.645, "末端撞墙 → 传感器测到反力 → 滑块被顶住", 14, fade(t, 14.0) * A, GREEN);
  tagged(fig, 0.58, 0.58, "问题", "障碍在传感器上游：反力测不到", 15, fade(t, 23.0) * A);
  txt(fig, 0.60, 0.535, "① 关节顶到限位、工作空间边界（最常见）", 13, fade(t, 25.0) * A, "#444444");
  txt(fig, 0.60, 0.50, "② 肘部、连杆碰到桌沿", 13, fade(t, 27.0) * A, "#444444");
  txt(fig, 0.60, 0.465, "③ 内环太软、电机力矩饱和：真臂跟不上", 13, fade(t, 29.5) * A, "#444444");
  tagged(fig, 0.58, 0.40, "后果", "虚拟滑块越积越远（卷绕）", 15, fade(t, 36.5) * A);
  txt(fig, 0.60, 0.355, `内环弹簧越拉越长：压障碍的力涨到 ${fmt(WALL_MAX[0], 0)} N`, 14, fade(t, 42.0) * A, RED);
  txt(fig, 0.60, 0.315, "障碍一撤 → 像拉满的弹弓，弹出去", 14, fade(t, 48.5) * A, RED);
  txt(fig, 0.60, 0.275, "顶在限位时往回推：滑块得倒车很久，像被粘住", 14, fade(t, 54.0) * A, "#444444");
  txt(fig, 0.60, 0.235, "纯阻抗没有积分状态 $p_{\\text{ref}}$，不会越积越远", 13, fade(t, 62.0) * A, "#777777");
  const B = fade(t, 70.0);
  txt(fig, 0.58, 0.80, "卷绕：上游障碍挡住真臂，虚拟滑块越积越远", 15, B, "#444444");
  tagged(fig, 0.58, 0.735, "解法", "限住虚拟滑块的领先量", 15, B);
  boxed(fig, 0.60, 0.68, `$\\lVert p_{\\text{ref}} - p\\rVert \\le ${LAG * 1000}$ mm（转动 0.35 rad）`, 15, GREEN, B);
  txt(fig, 0.60, 0.62, "超出的部分，连同向外的速度一起截掉", 14, fade(t, 76.0), "#444444");
  txt(fig, 0.60, 0.58, "速度前馈低通里存的向外速度：一起清掉", 14, fade(t, 80.0), "#444444");
  tagged(fig, 0.58, 0.515, "效果", `压障碍最多 ${fmt(WALL_MAX[1], 0)} N，撤掉只蹿 ${LAG * 1000} mm`, 15, fade(t, 86.0));
  tagged(fig, 0.58, 0.45, "问题", "力传感器断线", 15, fade(t, 91.5));
  tagged(fig, 0.58, 0.395, "解法", "0.1 s 没更新 → 外力当 0，平稳停下", 15, fade(t, 94.0));
  captions(fig, t, [
    [0.3, "为什么要防卷绕？恰恰是因为有了外环导纳：虚拟滑块闭着眼积分，方程里根本没有真实末端的位置。"],
    [12, "它默认真臂会跟上；末端要是撞了墙，力传感器会测到反力，把虚拟滑块顶住。"],
    [23, "可要是障碍在传感器上游（关节限位、肘部碰桌沿，或内环太软、力矩饱和），真臂停了，传感器却看不到反力。"],
    [36.5, `手还在推，传感器只看到手的力，虚拟滑块一路往前跑；内环弹簧越拉越长，压障碍的力涨到 ${fmt(WALL_MAX[0], 0)} N。`],
    [48.5, "障碍一撤，末端就像拉满的弹弓一样弹了出去。"],
    [54, "顶在关节限位时往回推，虚拟滑块还在老远外，得倒车很久，像被粘住。纯阻抗没有这个积分状态，不会越积越远。"],
    [70, `所以要限住虚拟滑块的领先量（平移 ${LAG * 1000} mm、转动 0.35 rad），超出部分连同向外的速度一起截掉；\n速度前馈低通里存着的向外速度也一起清掉。`],
    [86, `这样压障碍最多 ${fmt(WALL_MAX[1], 0)} N，撤掉也只蹿 ${LAG * 1000} mm。再加一道保险：力传感器 0.1 s 没更新，就把外力当作零。`],
  ]);
}
