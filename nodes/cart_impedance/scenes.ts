// 节点「笛卡尔阻抗控制」的场景动画：三连杆末端挂块对角的弹簧阻尼；推着不动时和关节阻抗比；快了跟不上；拖动时被 Λ 带歪
import { blockDiag, BLUE, boxed, captions, chart, fmt, GREEN, header, matrix, ORANGE, PURPLE, RED, tagged, txt } from "@/engine/draw";
import type { Fig, Vec } from "@/engine/fig";
import { add, clamp, deg, fade, last, matvec, minJerk, minJerkRate, mul, norm, simulate, sub, transpose } from "@/engine/math";
import { armPanel, jointSprings, pose, poseSprings, Q_START, qddot, ramp, refTool, taskJac, tipSprings } from "@/models/arm3";

const DT = 0.01, X0 = pose(Q_START), J0 = taskJac(Q_START);
interface Frame { q: Vec; x: Vec; ref: Vec }
type Ref = (t: number) => [Vec, Vec];

/** 关节力矩由 control 给出；记录关节角、末端位姿、目标位姿 */
function run(control: (q: Vec, qd: Vec, t: number) => Vec, ref: Ref, T: number): Frame[] {
  return simulate((s) => {
    const q = s.slice(0, 3), qd = s.slice(3, 6);
    return [...qd, ...qddot(q, qd, control(q, qd, s[6])), 1];
  }, [...Q_START, 0, 0, 0, 0], T, DT).map((s) => ({ q: s.slice(0, 3), x: pose(s.slice(0, 3)), ref: ref(s[6])[0] }));
}

/** 笛卡尔阻抗：τ = Jᵀ[K(x_d − x) + D(ẋ_d − ẋ) + 手推的力] */
const cartesian = (K: Vec, D: Vec, ref: Ref, hand: (t: number) => Vec) => (q: Vec, qd: Vec, t: number) => {
  const J = taskJac(q), x = pose(q), v = matvec(J, qd), [xd, vd] = ref(t), f = hand(t);
  return matvec(transpose(J), x.map((xi, i) => K[i] * (xd[i] - xi) + D[i] * (vd[i] - v[i]) + f[i]));
};
const still: Ref = () => [X0, [0, 0, 0]];
const tilt = (f: Frame) => deg(f.x[2] - X0[2]);

/** 推着不动：纯水平力慢慢推工具尖并保持；关节刚度、阻尼取末端那组在关节里的对角部分 */
const KS: Vec = [50, 50, 5], DS = KS.map((k, i) => 3 * Math.sqrt(k * [1.5, 1.5, 0.25][i])), T_S = 4;
const jointDiag = (Kx: Vec) => [0, 1, 2].map((j) => J0.reduce((s, row, i) => s + Kx[i] * row[j] ** 2, 0));
const KQ = jointDiag(KS), DQ = jointDiag(DS);
const PUSH_S = (t: number): Vec => [-5 * clamp((t - 0.3) / 1.5, 0, 1), 0, 0];
const STATIC = [
  run((q, qd, t) => add(q.map((qi, i) => KQ[i] * (Q_START[i] - qi) - DQ[i] * qd[i]), matvec(transpose(taskJac(q)), PUSH_S(t))), still, T_S),
  run(cartesian(KS, DS, still, PUSH_S), still, T_S),
];
const S_END = STATIC.map((frames) => sub(last(frames).x, X0));

export function ci_pd(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "每个方向一个 PD");
  const a = fade(t, 0.3), ax = fig.panel([0.02, 0.14, 0.54, 0.62], [-0.3, 1.45], [-0.2, 1.05]);
  poseSprings(ax, BLUE, "目标位姿", a, fade(t, 14.0), fade(t, 28.0));
  txt(fig, 0.58, 0.80, "把弹簧阻尼直接挂在末端", 16, a, "k", { weight: "bold" });
  txt(fig, 0.58, 0.75, "末端离目标差多少、速度差多少，就出多大的力", 14, fade(t, 5.0), "#444444");
  txt(fig, 0.58, 0.685, "每个方向独立算一个 PD：", 15, fade(t, 14.0), GREEN, { weight: "bold" });
  boxed(fig, 0.59, 0.625, "$F = K_{\\mathit{v}}\\,(p_d - p) + D_{\\mathit{v}}\\,(v_d - v)$", 15, GREEN, fade(t, 16.0));
  boxed(fig, 0.59, 0.555, "$\\tau = K_\\omega\\,e_{\\mathit{r}} + D_\\omega\\,(\\omega_d - \\omega)$", 15, GREEN, fade(t, 19.0));
  txt(fig, 0.86, 0.555, "$e_{\\mathit{r}}$：姿态差", 13, fade(t, 19.0), "#666666");
  const b = fade(t, 22.0);
  txt(fig, 0.58, 0.455, "$K =$", 16, b);
  blockDiag(fig, 0.62, 0.50, "$K_{\\mathit{v}}$", "$K_\\omega$", 0.05, 0.045, 15, b);
  txt(fig, 0.76, 0.455, "$D =$", 16, b);
  blockDiag(fig, 0.80, 0.50, "$D_{\\mathit{v}}$", "$D_\\omega$", 0.05, 0.045, 15, b);
  txt(fig, 0.58, 0.375, "交叉块是 0：平动只看位置和线速度，转动只看姿态和角速度", 14, fade(t, 24.0), "#444444");
  boxed(fig, 0.59, 0.30, "$\\tau_{\\text{joint}} = J^\\top (F,\\ \\tau) + \\tau_{\\text{g}}$", 15, GREEN, fade(t, 28.0));
  txt(fig, 0.82, 0.30, "不用逆运动学", 14, fade(t, 31.0), "#444444");
  txt(fig, 0.58, 0.22, "看上去，平动和转动已经彻底解耦了？", 15, fade(t, 39.5), PURPLE, { weight: "bold" });
  captions(fig, t, [
    [0.3, "关节阻抗把弹簧挂在关节上，可我们关心的是末端：那就把弹簧阻尼直接挂在末端，差多少就出多大的力。"],
    [14, "每个方向独立算一个 PD：平动看位置差和线速度差，转动看姿态差和角速度差，写成矩阵就是块对角。"],
    [28, "末端的力和力矩合在一起，乘 $J^\\top$ 分给各关节，再加上重力补偿 $\\tau_{\\text{g}}$，就是发给电机的力矩。"],
    [39.5, "这就是笛卡尔阻抗控制。弹簧拉位置，扭簧拧姿态，互不相干——看上去平转已经解耦了，下一段验证。"],
  ]);
}

export function ci_static(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "推着不动：确实解耦了");
  const g = fade(t, 6.0);
  const c = chart(fig, [0.06, 0.17, 0.46, 0.11], [0, T_S], [-14, 2], "仿真时间 (s)", "工具转角（°）", g);
  c.line([[0, 0], [T_S, 0]], { color: "#cccccc", lw: 1, alpha: g });
  ([[6.0, 0.3, "关节阻抗：扭簧在关节", RED], [31.0, 30.0, "笛卡尔阻抗：弹簧在末端", GREEN]] as const).forEach(([start, show, name, color], i) => {
    if (t < show) return;
    const time = T_S * clamp((t - start) / 10.0, 0, 1), k = Math.round(time / DT), x0 = 0.02 + 0.27 * i;
    const [ax] = armPanel(fig, [x0, 0.38, 0.27, 0.46], STATIC[i], k, mul(PUSH_S(t > start ? time : 0).slice(0, 2), 0.06), color, 0);
    (i ? tipSprings : jointSprings)(ax, STATIC[i][k].q, color, fade(t, show));
    txt(fig, x0 + 0.135, 0.355, name, 15, fade(t, show), color, { ha: "center" });
    if (t > start) c.line(STATIC[i].slice(0, k + 1).map((f, n) => [n * DT, tilt(f)]), { color, lw: 2, alpha: fade(t, start) });
  });
  txt(fig, 0.58, 0.80, "纯水平力慢慢推工具尖，推着不动", 15, fade(t, 0.3), "#444444");
  txt(fig, 0.58, 0.745, "关节阻抗：刚度取得和末端大致一样硬", 14, fade(t, 3.0), RED);
  tagged(fig, 0.58, 0.69, "问题", `工具歪了 ${fmt(Math.abs(deg(S_END[0][2])), 0)}°，还下沉 ${fmt(-1000 * S_END[0][1], 0)} mm`, 15, fade(t, 14.0));
  const m = fade(t, 18.0);
  txt(fig, 0.60, 0.615, "$J^{-\\top} K_{\\mathit{q}} J^{-1} =$", 16, m);
  matrix(fig, 0.73, 0.665, [["$K_{\\mathit{vv}}$", ""], ["", "$K_{\\omega\\omega}$"]], 0.07, 0.05, 15, m);
  txt(fig, 0.835, 0.64, "$K_{\\mathit{v}\\omega}$", 15, m, RED, { ha: "center" });
  txt(fig, 0.765, 0.59, "$K_{\\omega \\mathit{v}}$", 15, m, RED, { ha: "center" });
  txt(fig, 0.60, 0.535, "关节里各管各的，到末端成了满矩阵，还随姿态变", 14, fade(t, 22.0), "#444444");
  tagged(fig, 0.58, 0.465, "效果", `笛卡尔阻抗：平移 ${fmt(-1000 * S_END[1][0], 0)} mm，只歪 ${fmt(Math.abs(deg(S_END[1][2])), 1)}°`, 15, fade(t, 39.5));
  boxed(fig, 0.60, 0.395, "$p - p_d = K_{\\mathit{v}}^{-1}F$，姿态差 $= 0$", 15, GREEN, fade(t, 43.0));
  txt(fig, 0.60, 0.33, "弹簧力和手的力平衡；$K$ 块对角 → 纯力只换来纯平移", 14, fade(t, 45.0), "#444444");
  txt(fig, 0.58, 0.255, "静止时平转解耦了。动起来呢？", 15, fade(t, 52.5), PURPLE, { weight: "bold" });
  captions(fig, t, [
    [0.3, "验证一下：纯水平力慢慢推工具尖，推着不动。先看关节阻抗，每个关节一根扭簧，刚度和末端大致一样硬。"],
    [14, `工具歪了 ${fmt(Math.abs(deg(S_END[0][2])), 0)}°：关节里各管各的，到末端刚度成了 $J^{-\\top} K_{\\mathit{q}} J^{-1}$，满矩阵，推平动也带出转动。`],
    [30, "换成笛卡尔阻抗：关节上的扭簧拆掉，弹簧挂到末端，水平、竖直、姿态各一根。再推一次。"],
    [39.5, `只平移了 ${fmt(-1000 * S_END[1][0], 0)} mm，几乎没歪：推着不动时形变就是 $K^{-1}F$，$K$ 块对角，纯力只换来纯平移。`],
    [52.5, "静止时，平转确实解耦了。可机械臂总要动起来，动起来还解耦吗？"],
  ]);
}

/** 快慢两种速度跟一段 35 cm 的直线平移，姿态不动 */
const KT: Vec = [400, 400, 40], DT_K = KT.map((k, i) => 2 * Math.sqrt(k * [1, 1, 0.1][i])), SHIFT = 0.35, T_V = 2.6;
const line = (move: number): Ref => (t) => {
  const u = (t - 0.3) / move;
  return [[X0[0] - SHIFT * minJerk(u), X0[1], X0[2]], [(-SHIFT * minJerkRate(u)) / move, 0, 0]];
};
const SPEED = [2.0, 0.5].map((move) => run(cartesian(KT, DT_K, line(move), () => [0, 0, 0]), line(move), T_V));
const LAG = SPEED.map((frames) => frames.map((f) => 1000 * norm(sub(f.ref.slice(0, 2), f.x.slice(0, 2)))));
const LAG_MAX = LAG.map((lag) => Math.max(...lag));
const TILT = SPEED.map((frames) => Math.max(...frames.map((f) => Math.abs(tilt(f)))));

export function ci_speed(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "动起来：快了跟不上");
  const g = fade(t, 4.0);
  const c = chart(fig, [0.06, 0.17, 0.46, 0.11], [0, T_V], [0, 30], "仿真时间 (s)", "偏离目标（mm）", g);
  ([[4.0, 0.3, "慢：2 s 走完", GREEN], [19.5, 19.0, "快：0.5 s 走完", RED]] as const).forEach(([start, show, name, color], i) => {
    if (t < show) return;
    const time = T_V * clamp((t - start) / 10.0, 0, 1), k = Math.round(time / DT), x0 = 0.02 + 0.27 * i;
    const [ax] = armPanel(fig, [x0, 0.38, 0.27, 0.46], SPEED[i], k, [0, 0], color, 0);
    refTool(ax, SPEED[i][k].ref, BLUE, fade(t, show));
    txt(fig, x0 + 0.135, 0.355, name, 15, fade(t, show), color, { ha: "center" });
    if (t > start) c.line(LAG[i].slice(0, k + 1).map((e, n) => [n * DT, e]), { color, lw: 2, alpha: fade(t, start) });
  });
  txt(fig, 0.58, 0.80, `目标（蓝色虚影）直线平移 ${SHIFT * 100} cm，姿态不动`, 15, fade(t, 0.3), "#444444");
  txt(fig, 0.58, 0.755, `$K_{\\mathit{v}}$ = ${KT[0]} N/m，阻尼取临界`, 14, fade(t, 3.0), "#666666");
  txt(fig, 0.58, 0.70, `慢：最多差 ${fmt(LAG_MAX[0], 0)} mm，歪 ${fmt(TILT[0], 1)}°`, 15, fade(t, 11.0), GREEN);
  txt(fig, 0.58, 0.655, `快：最多差 ${fmt(LAG_MAX[1], 0)} mm，歪 ${fmt(TILT[1], 1)}°`, 15, fade(t, 30.0), RED);
  tagged(fig, 0.58, 0.59, "原因", "只有弹簧阻尼，没替惯量出过力", 15, fade(t, 33.0));
  boxed(fig, 0.60, 0.525, "$e \\approx K^{-1}(\\Lambda\\,\\ddot x + \\mu)$", 16, RED, fade(t, 40.0));
  txt(fig, 0.80, 0.525, "加速靠弹簧拉长来给", 13, fade(t, 40.0), "#666666");
  txt(fig, 0.60, 0.46, `快 4 倍，加速度大 16 倍，误差大 ${fmt(LAG_MAX[1] / LAG_MAX[0], 0)} 倍`, 14, fade(t, 50.0), "#444444");
  txt(fig, 0.60, 0.415, "$\\Lambda$ 有交叉块：平移一加速，姿态也被带歪", 14, fade(t, 54.0), "#444444");
  txt(fig, 0.58, 0.35, "把刚度调大？", 15, fade(t, 60.5), "k", { weight: "bold" });
  txt(fig, 0.60, 0.305, "· 不柔顺了，碰到东西硬顶", 14, fade(t, 62.0), "#444444");
  txt(fig, 0.60, 0.26, "· 200 Hz 加延迟，刚度阻尼太大会自激", 14, fade(t, 66.0), "#444444");
  tagged(fig, 0.58, 0.195, "解法", "前馈 $\\Lambda\\,\\ddot x_d + \\mu$：就是 OSC，代价是离不开模型", 15, fade(t, 72.0));
  captions(fig, t, [
    [0.3, `让目标沿直线平移 ${SHIFT * 100} cm、姿态不动，刚度 ${KT[0]} N/m；先用 2 s 慢慢走。`],
    [11, `慢的时候末端几乎贴着目标走，最多差 ${fmt(LAG_MAX[0], 0)} mm。换成 0.5 s，快四倍，再走一遍。`],
    [30, `差了 ${fmt(LAG_MAX[1], 0)} mm、歪 ${fmt(TILT[1], 0)}°：控制律只有弹簧阻尼，加速要的力全靠弹簧拉长来给，$e \\approx K^{-1}(\\Lambda\\ddot x + \\mu)$。`],
    [50, "快四倍，加速度大十六倍，误差也跟着大十几倍；$\\Lambda$ 还有交叉块，平移一加速，姿态也被带歪。"],
    [60.5, "刚度调大？一来不柔顺，碰东西硬顶；二来控制只有 200 Hz 还有延迟，刚度阻尼太大会自激。"],
    [72, "要又快又准，就得提前算好惯量和科氏力该出的力前馈进去——这是 OSC 的路子，代价是离不开模型。"],
  ]);
}

/** 快推一下：零刚度只留阻尼 vs 刚度加到 400 N/m（拴在起点） */
const F_C: Vec = [-5, 0], PUSH_C = ramp(0.3, 0.75, 0.05), T_C = 2;
const handC = (t: number): Vec => [...mul(F_C, PUSH_C(t)), 0];
const COUPLE = [run(cartesian([0, 0, 0], [8, 8, 1], still, handC), still, T_C), run(cartesian(KT, DT_K, still, handC), still, T_C)];
const SWING = COUPLE.map((frames) => Math.max(...frames.map((f) => Math.abs(tilt(f)))));
const PEAK = COUPLE.map((frames, i) => frames.findIndex((f) => Math.abs(tilt(f)) === SWING[i]));
const MOVED = COUPLE.map((frames) => 1000 * Math.max(...frames.map((f) => norm(sub(f.x.slice(0, 2), X0.slice(0, 2))))));

export function ci_coupling(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "分块了，为什么还耦合");
  const g = fade(t, 8.0);
  const c = chart(fig, [0.06, 0.17, 0.46, 0.11], [0, T_C], [-15, 15], "仿真时间 (s)", "工具转角（°）", g);
  c.line([[0, 0], [T_C, 0]], { color: "#cccccc", lw: 1, alpha: g });
  ([[8.0, 0.3, "零刚度 · 自由拖动", GREEN], [45.0, 41.5, `刚度加到 ${KT[0]} N/m`, ORANGE]] as const).forEach(([start, show, name, color], i) => {
    if (t < show) return;
    const time = T_C * clamp((t - start) / 9.0, 0, 1), k = Math.round(time / DT), x0 = 0.02 + 0.27 * i;
    const peak = k > PEAK[i] ? COUPLE[i][PEAK[i]].q : undefined;
    armPanel(fig, [x0, 0.38, 0.27, 0.46], COUPLE[i], k, mul(F_C, 0.06 * (t > start ? PUSH_C(time) : 0)), color, 0, peak);
    txt(fig, x0 + 0.135, 0.355, name, 15, fade(t, show), color, { ha: "center" });
    if (t > start) c.line(COUPLE[i].slice(0, k + 1).map((f, n) => [n * DT, tilt(f)]), { color, lw: 2, alpha: fade(t, start) });
  });
  txt(fig, 0.58, 0.80, "零刚度、只留阻尼：自由拖动，快推工具尖", 15, fade(t, 0.3), "#444444");
  tagged(fig, 0.58, 0.745, "问题", `每个方向各算各的，工具却甩了 ${fmt(SWING[0], 0)}°`, 15, fade(t, 17.5));
  tagged(fig, 0.58, 0.69, "原因", "PD 解耦的只是力，可力 ≠ 运动", 15, fade(t, 20.0));
  const a = fade(t, 24.0);
  txt(fig, 0.60, 0.615, "$\\Lambda =$", 17, a);
  matrix(fig, 0.645, 0.665, [["$\\Lambda_{\\mathit{vv}}$", ""], ["", "$\\Lambda_{\\omega\\omega}$"]], 0.07, 0.05, 15, a);
  txt(fig, 0.75, 0.64, "$\\Lambda_{\\mathit{v}\\omega}$", 15, a, RED, { ha: "center" });
  txt(fig, 0.68, 0.59, "$\\Lambda_{\\omega \\mathit{v}}$", 15, a, RED, { ha: "center" });
  txt(fig, 0.795, 0.615, "：一加速，纯力也带出转动", 14, a, "#444444");
  txt(fig, 0.60, 0.535, "静止时没有加速度，$\\Lambda$ 不露面，所以看着解耦", 14, fade(t, 33.0), "#444444");
  txt(fig, 0.58, 0.47, "只靠这一层：加大刚度阻尼，让扭簧硬扛", 14, fade(t, 41.5), ORANGE);
  txt(fig, 0.60, 0.425, `甩头压到 ${fmt(SWING[1], 1)}°，可只挪 ${fmt(MOVED[1], 0)} mm 就被拉回：拖不动`, 14, fade(t, 50.0), "#444444");
  txt(fig, 0.58, 0.36, "还有三个毛病：", 14, fade(t, 57.0), "#444444");
  txt(fig, 0.60, 0.315, "· 手感就是 $\\Lambda$ 本身，没法调", 14, fade(t, 58.5), "#444444");
  txt(fig, 0.60, 0.275, "· $\\Lambda$ 随姿态变，换个姿态手感就变", 14, fade(t, 62.0), "#444444");
  txt(fig, 0.60, 0.235, "· 猛地一敲，弹簧还没使上劲，照样甩", 14, fade(t, 66.0), "#444444");
  tagged(fig, 0.58, 0.17, "想法", "外环按块对角的虚拟惯量算运动 → 导纳 + 阻抗串级", 15, fade(t, 71.5), PURPLE);
  captions(fig, t, [
    [0.3, "再看拖动：刚度调到零、只留阻尼，就是自由拖动。按理说每个方向各算各的，推工具尖应该只平移。"],
    [17.5, `工具甩了 ${fmt(SWING[0], 0)}°：PD 解耦的只是力，可力不等于运动，末端质量矩阵 $\\Lambda$ 有交叉块，一加速纯力也带出转动。`],
    [33, "静止时没有加速度，$\\Lambda$ 不露面，所以看着解耦；一动起来，它就出来了。"],
    [41.5, `只靠这一层只能加大刚度硬扛：加到 ${KT[0]} N/m，甩头压到 ${fmt(SWING[1], 1)}°，可末端只挪 ${fmt(MOVED[1], 0)} mm 就被拉回，拖不动了。`],
    [57, "还有三个毛病：手感就是 $\\Lambda$，没法调；$\\Lambda$ 随姿态变；猛地一敲，弹簧还没使上劲，照样会甩。"],
    [71.5, "要真正解耦，得把运动也管起来：外环按块对角的虚拟惯量算末端怎么走，再让笛卡尔阻抗去跟——导纳 + 阻抗串级。"],
  ]);
}
