// 节点「平动与转动解耦」的场景动画：三连杆（工具朝下，手腕装力传感器）——力矩搬到工具尖；内环阻尼取块对角；串级的块对角虚拟惯量压住甩头
import { blockDiag, BLUE, boxed, captions, chart, fmt, GREEN, header, matrix, ORANGE, PURPLE, RED, tagged, torqueArc, txt } from "@/engine/draw";
import type { Fig, Vec } from "@/engine/fig";
import { add, clamp, deg, fade, last, matvec, minJerk, mul, norm, simulate, sub, transpose } from "@/engine/math";
import { armPanel, pose, Q_START, qddot, ramp, taskJac } from "@/models/arm3";
import { goalChip } from "@/models/goals";
import { fkN, L3 } from "@/models/planar";

const DT = 0.01;

/** 外环：虚拟惯量 diag(m_v, m_v, I_v)、阻尼（刚度 0，自由拖动）；内环：较硬的弹簧 + 临界阻尼 */
const MV: Vec = [1, 1, 0.15], DV: Vec = [8, 8, 1.0], KIN: Vec = [400, 400, 40], DIN = KIN.map((k, i) => 2 * Math.sqrt(k * [1, 1, 0.1][i]));

/** imp：纯笛卡尔阻抗（只有阻尼）；cas：串级，力矩已搬到工具尖；raw：串级，但直接用传感器测到的力矩 */
type Mode = "imp" | "cas" | "raw";

function drag(mode: Mode, F: Vec, push: (t: number) => number, T: number): { q: Vec; phi: number }[] {
  const x0 = pose(Q_START);
  return simulate((s) => {
    const q = s.slice(0, 3), qd = s.slice(3, 6), xr = s.slice(6, 9), vr = s.slice(9, 12);
    const f = mul(F, push(s[12])), J = taskJac(q), x = pose(q), v = matvec(J, qd);
    let Fc: Vec, ar: Vec = [0, 0, 0];
    if (mode === "imp") Fc = v.map((vi, i) => -DV[i] * vi);
    else {
      const r = [L3[2] * Math.cos(x[2]), L3[2] * Math.sin(x[2])], moment = mode === "raw" ? r[0] * f[1] - r[1] * f[0] : 0;
      ar = [f[0], f[1], moment].map((w, i) => (w - DV[i] * vr[i]) / MV[i]);
      Fc = x.map((xi, i) => KIN[i] * (xr[i] - xi) - DIN[i] * v[i]);
    }
    const tau = matvec(transpose(J), add(Fc, [f[0], f[1], 0]));
    return [...qd, ...qddot(q, qd, tau), ...vr, ...ar, 1];
  }, [...Q_START, 0, 0, 0, ...x0, 0, 0, 0, 0], T, DT).map((s) => ({ q: s.slice(0, 3), phi: deg(pose(s.slice(0, 3))[2] - x0[2]) }));
}

/** 第一层：同样的串级，力矩直接用 vs 搬到工具尖 */
const T1 = 2.5, F1: Vec = [-2.5, 0], PUSH1 = ramp(0.3, 1.0, 0.1);
const TOOL = (["raw", "cas"] as const).map((mode) => drag(mode, F1, PUSH1, T1));
const RAW_MAX = Math.max(...TOOL[0].map((f) => Math.abs(f.phi)));

export function dec_tool(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "推工具尖，它却转了");
  goalChip(fig, [1], fade(t, 0.3));
  const c = chart(fig, [0.06, 0.17, 0.46, 0.11], [0, T1], [-45, 5], "仿真时间 (s)", "工具转角（°）", fade(t, 4.0));
  c.line([[0, 0], [T1, 0]], { color: "#cccccc", lw: 1, alpha: fade(t, 4.0) });
  const explain = fade(t, 24.0) * (1 - fade(t, 35.0));
  ([[4.0, 0.3, "直接用传感器测到的力矩", RED], [38.0, 35.0, "力矩先搬到工具尖", PURPLE]] as const).forEach(([start, show, name, color], i) => {
    if (t < show) return;
    const time = T1 * clamp((t - start) / 9.0, 0, 1), k = Math.round(time / DT), x0 = 0.02 + 0.27 * i;
    const push = t > start ? PUSH1(time) : 0, f = i === 0 ? Math.max(push, explain) : push;
    const [ax, pts] = armPanel(fig, [x0, 0.38, 0.27, 0.46], TOOL[i], k, mul(F1, 0.1 * f), color, fade(t, show));
    const mid = mul(add(pts[2], pts[3]), 0.5);
    if (i === 0) {
      ax.text(mid[0] + 0.07, mid[1], "$r$", { size: 16, color: ORANGE, va: "center", alpha: fade(t, 13.0) * (1 - fade(t, 35.0)) });
      torqueArc(ax, pts[2], true, RED, "$r \\times F$", f, [0.28, 0.12]);
    }
    txt(fig, x0 + 0.135, 0.355, name, 15, fade(t, show), color, { ha: "center" });
    if (t > start) c.line(TOOL[i].slice(0, k + 1).map((s, n) => [n * DT, s.phi]), { color, lw: 2, alpha: fade(t, start) });
  });
  txt(fig, 0.58, 0.80, "直接按串级做，推一下工具尖", 15, fade(t, 0.3), "#444444");
  tagged(fig, 0.58, 0.745, "问题", `一推就歪了 ${fmt(RAW_MAX, 0)}°`, 15, fade(t, 10.0));
  tagged(fig, 0.58, 0.69, "原因", "平动和转动之间有三层耦合：", 15, fade(t, 10.0));
  txt(fig, 0.60, 0.645, "① 力臂：传感器不在手推的地方", 14, fade(t, 13.0), ORANGE, { weight: "bold" });
  txt(fig, 0.60, 0.605, "② 刚度、阻尼：平动和转动混在一起", 14, fade(t, 15.0), "#777777");
  txt(fig, 0.60, 0.565, "③ 惯量：$\\Lambda$ 的交叉项", 14, fade(t, 16.5), "#777777");
  txt(fig, 0.60, 0.505, "纯力推工具尖，传感器还测到力矩 $r \\times F$", 14, fade(t, 24.0), "#444444");
  txt(fig, 0.60, 0.465, "外环当成有人在拧 → 虚拟滑块被拧着转", 14, fade(t, 28.0), RED);
  tagged(fig, 0.58, 0.395, "解法", "力矩搬到工具尖", 15, fade(t, 35.0));
  boxed(fig, 0.60, 0.335, "$\\tau_{\\text{tool}} = \\mathbf{R}\\,(\\tau_s - r \\times F_s)$", 16, PURPLE, fade(t, 35.0));
  txt(fig, 0.83, 0.335, "$\\mathbf{R}$：换到基座坐标", 13, fade(t, 37.0), "#666666");
  tagged(fig, 0.58, 0.27, "效果", "纯力搬过去力矩为 0 → 只平移", 15, fade(t, 42.0));
  txt(fig, 0.58, 0.205, "② 内环的阻尼、③ 惯量：接下来两段", 14, fade(t, 46.5), "#444444");
  captions(fig, t, [
    [0.3, "我们希望推工具尖时它只平移、不转动。先直接按串级做，推一下试试（紫色是腕部力传感器）。"],
    [10, `结果歪了 ${fmt(RAW_MAX, 0)}°：平动和转动之间有三层耦合。第一层是力臂，传感器和工具尖之间隔着 $r$。`],
    [24, "纯力 $F$ 推在工具尖，传感器还会测到力矩 $r \\times F$；外环以为有人在拧，虚拟滑块就跟着转了。"],
    [35, "那就先把力矩搬到工具尖，减掉 $r \\times F$：手推的是纯力，搬过去力矩为零，于是只平移。"],
    [46.5, "第二层在内环的阻尼，第三层在惯量，接下来两段分别讲。"],
  ]);
}

/** 第二层：虚拟滑块纯平移、姿态不动，内环弹簧都在末端；阻尼一个用关节空间对角，一个用末端块对角 */
const K_TRACK: Vec = [400, 400, 20], D_TASK: Vec = [40, 40, 4], D_JOINT = 9, T3 = 3.0, SHIFT = 0.35, MOVE = 1.6;
const X0 = pose(Q_START);
const slide = (t: number): Vec => [X0[0] - SHIFT * minJerk((t - 0.3) / MOVE), X0[1], X0[2]];

function follow(jointDamping: boolean): { q: Vec; ref: Vec; phi: number }[] {
  return simulate((s) => {
    const q = s.slice(0, 3), qd = s.slice(3, 6), J = taskJac(q), x = pose(q), xr = slide(s[6]);
    const spring = matvec(transpose(J), x.map((xi, i) => K_TRACK[i] * (xr[i] - xi)));
    const damp = jointDamping ? mul(qd, -D_JOINT) : matvec(transpose(J), matvec(J, qd).map((vi, i) => -D_TASK[i] * vi));
    return [...qd, ...qddot(q, qd, add(spring, damp)), 1];
  }, [...Q_START, 0, 0, 0, 0], T3, DT).map((s) => ({ q: s.slice(0, 3), ref: slide(s[6]), phi: deg(pose(s.slice(0, 3))[2] - X0[2]) }));
}

const FOLLOW = [true, false].map(follow);
const TWIST = FOLLOW.map((frames) => Math.max(...frames.map((f) => Math.abs(f.phi))));

export function dec_damping(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "第二层：内环的阻尼");
  goalChip(fig, [1], fade(t, 0.3));
  const g = fade(t, 18.5);
  const c = chart(fig, [0.06, 0.17, 0.46, 0.11], [0, T3], [-12, 3], "仿真时间 (s)", "工具转角误差（°）", g);
  c.line([[0, 0], [T3, 0]], { color: "#cccccc", lw: 1, alpha: g });
  ([[22.0, 18.5, "关节空间阻尼 $-D_{\\mathit{q}}\\,\\dot q$", RED], [75.0, 70.4, "末端块对角阻尼", PURPLE]] as const).forEach(([start, show, name, color], i) => {
    if (t < show) return;
    const time = T3 * clamp((t - start) / 12.0, 0, 1), k = Math.round(time / DT), x0 = 0.02 + 0.27 * i, a = fade(t, show);
    const [ax] = armPanel(fig, [x0, 0.38, 0.27, 0.46], FOLLOW[i], k, [0, 0], color, 0);
    const r = FOLLOW[i][k].ref;
    ax.line([[r[0] - L3[2] * Math.cos(r[2]), r[1] - L3[2] * Math.sin(r[2])], [r[0], r[1]]], { color: BLUE, lw: 6, ls: "--", cap: "round", alpha: 0.7 * a });
    ax.circle([r[0], r[1]], 0.03, { fc: BLUE, alpha: a });
    ax.arrow([X0[0], -0.06], [-SHIFT, 0], BLUE, { lw: 2, ms: 12, alpha: 0.8 * a });
    ax.text(X0[0] - SHIFT / 2, -0.14, "虚拟滑块：纯平移", { size: 13, color: BLUE, ha: "center", alpha: a });
    txt(fig, x0 + 0.135, 0.355, name, 15, a, color, { ha: "center" });
    if (t > start) c.line(FOLLOW[i].slice(0, k + 1).map((s, n) => [n * DT, s.phi]), { color, lw: 2, alpha: fade(t, start) });
  });
  txt(fig, 0.58, 0.80, "外环只管虚拟滑块，真臂靠内环弹簧拉过去", 15, fade(t, 0.3), "#444444");
  tagged(fig, 0.58, 0.745, "问题", `关节空间阻尼：真臂被拉歪 ${fmt(TWIST[0], 0)}°`, 15, fade(t, 35.0));
  tagged(fig, 0.58, 0.69, "原因", "关节里的对角阻尼，到末端有交叉块", 15, fade(t, 36.5));
  const m = fade(t, 39.5);
  txt(fig, 0.60, 0.615, "$J^{-\\top} D_{\\mathit{q}} J^{-1} =$", 16, m);
  matrix(fig, 0.73, 0.665, [["$D_{\\mathit{vv}}$", ""], ["", "$D_{\\omega\\omega}$"]], 0.07, 0.05, 15, m);
  txt(fig, 0.835, 0.64, "$D_{\\mathit{v}\\omega}$", 15, m, RED, { ha: "center" });
  txt(fig, 0.765, 0.59, "$D_{\\omega \\mathit{v}}$", 15, m, RED, { ha: "center" });
  const pa = 1 - fade(t, 70.4);
  txt(fig, 0.60, 0.535, "平移时出一个寄生力矩 $\\tau = -D_{\\omega \\mathit{v}}\\,v$", 14, fade(t, 43.5) * pa, "#444444");
  txt(fig, 0.60, 0.49, "扭簧只好歪一个角来扛：$e_{\\mathit{r}} = K_\\omega^{-1}\\tau$", 14, fade(t, 51.8) * pa, "#444444");
  txt(fig, 0.60, 0.445, "真机 $K_\\omega$ ≈ 20 N·m/rad：1 N·m 就歪 0.05 rad ≈ 3°", 14, fade(t, 56.5) * pa, RED);
  txt(fig, 0.60, 0.40, "工业臂内环极硬看不出来；柔顺内环躲不掉", 14, fade(t, 64.5) * pa, "#666666");
  tagged(fig, 0.58, 0.535, "解法", "阻尼也搬到末端，取块对角", 15, fade(t, 70.4));
  const b = fade(t, 72.0);
  txt(fig, 0.60, 0.45, "$F_{\\text{damp}} = -$", 15, b);
  blockDiag(fig, 0.70, 0.495, "$D_{\\mathit{v}}$", "$D_\\omega$", 0.05, 0.045, 15, b);
  matrix(fig, 0.81, 0.495, [["$v - v_{\\text{ff}}$"], ["$\\omega - \\omega_{\\text{ff}}$"]], 0.09, 0.045, 14, b);
  txt(fig, 0.60, 0.385, "再乘 $J^\\top$ 分给关节：手腕照样转，末端转动分量为 0", 14, fade(t, 79.0), "#444444");
  tagged(fig, 0.58, 0.32, "效果", `同样平移只歪 ${fmt(TWIST[1], 1)}°（剩下的来自惯量）`, 15, fade(t, 87.4));
  txt(fig, 0.58, 0.255, "顺带：能直接减去速度前馈；为稳定裁阻尼时两块各裁各的；", 13, fade(t, 93.8), "#666666");
  txt(fig, 0.58, 0.215, "关掉外环、只用阻抗，这层解耦照样有效", 13, fade(t, 104.0), "#666666");
  captions(fig, t, [
    [0.3, "第二层在内环。外环只管虚拟滑块，真臂是靠内环一根有限刚度的弹簧拉过去的；内环阻尼要是平转串扰，真臂就会被拉歪。"],
    [18.5, "做个实验：虚拟滑块（蓝色虚影）纯平移、姿态不动；内环先用最省事的关节空间阻尼，比如直接交给电机的 kd。"],
    [35, `真臂一边追一边歪了 ${fmt(TWIST[0], 0)}°：关节里的对角阻尼换到末端是 $J^{-\\top} D_{\\mathit{q}} J^{-1}$，有交叉块，平移也出寄生力矩。`],
    [51.8, "这个力矩只能靠扭簧歪一个角来扛：真机转动刚度约 20 N·m/rad，1 N·m 就歪 0.05 rad，约 3°。"],
    [70.4, "所以阻尼也搬到末端，取块对角，再乘 $J^\\top$ 分给关节：手腕照样转，可力矩在末端一合，转动分量正好为零。"],
    [87.4, `同样平移只歪了 ${fmt(TWIST[1], 1)}°，剩下的来自惯量，下一段讲。`],
    [93.8, "顺带：阻尼按末端速度算，能直接减去速度前馈；裁小阻尼时两块各裁各的；关掉外环只用阻抗，这层解耦照样有效。"],
  ]);
}

/** 第三层：纯笛卡尔阻抗（零刚度、只有阻尼）vs 串级，同样快推一下 */
const T2 = 2.0, F2: Vec = [-5, 0], PUSH2 = ramp(0.3, 0.75, 0.05);
const DRAG = (["imp", "cas"] as const).map((mode) => drag(mode, F2, PUSH2, T2));
const SWING = DRAG.map((frames) => Math.max(...frames.map((f) => Math.abs(f.phi))));
const PEAK = DRAG.map((frames, i) => frames.findIndex((f) => Math.abs(f.phi) === SWING[i]));
const TIP0 = last(fkN(L3, Q_START));
const MOVED = 1000 * norm(sub(last(fkN(L3, last(DRAG[1]).q)), TIP0));

export function dec_inertia(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "第三层：惯量");
  goalChip(fig, [1], fade(t, 0.3));
  const c = chart(fig, [0.06, 0.17, 0.46, 0.11], [0, T2], [-15, 15], "仿真时间 (s)", "工具转角（°）", fade(t, 9.0));
  c.line([[0, 0], [T2, 0]], { color: "#cccccc", lw: 1, alpha: fade(t, 9.0) });
  ([[9.0, 0.3, "纯笛卡尔阻抗 · 零刚度", GREEN], [30.0, 26.0, "串级 · 块对角虚拟惯量", PURPLE]] as const).forEach(([start, show, name, color], i) => {
    if (t < show) return;
    const time = T2 * clamp((t - start) / 9.0, 0, 1), k = Math.round(time / DT), x0 = 0.02 + 0.27 * i;
    armPanel(fig, [x0, 0.38, 0.27, 0.46], DRAG[i], k, mul(F2, 0.06 * (t > start ? PUSH2(time) : 0)), color, i ? fade(t, show) : 0, k > PEAK[i] ? DRAG[i][PEAK[i]].q : undefined);
    txt(fig, x0 + 0.135, 0.355, name, 15, fade(t, show), color, { ha: "center" });
    if (t > start) c.line(DRAG[i].slice(0, k + 1).map((s, n) => [n * DT, s.phi]), { color, lw: 2, alpha: fade(t, start) });
  });
  txt(fig, 0.58, 0.80, "笛卡尔阻抗：PD 分块了，解耦的只是力", 15, fade(t, 0.3), "#444444");
  tagged(fig, 0.58, 0.745, "问题", `零刚度拖动：甩头 ${fmt(SWING[0], 0)}°`, 15, fade(t, 14.0));
  tagged(fig, 0.58, 0.69, "原因", "末端质量矩阵 $\\Lambda$ 有交叉块", 15, fade(t, 5.0));
  const a = fade(t, 5.0);
  txt(fig, 0.60, 0.615, "$\\Lambda =$", 17, a);
  matrix(fig, 0.645, 0.665, [["$\\Lambda_{\\mathit{vv}}$", ""], ["", "$\\Lambda_{\\omega\\omega}$"]], 0.07, 0.05, 15, a);
  txt(fig, 0.75, 0.64, "$\\Lambda_{\\mathit{v}\\omega}$", 15, a, RED, { ha: "center" });
  txt(fig, 0.68, 0.59, "$\\Lambda_{\\omega \\mathit{v}}$", 15, a, RED, { ha: "center" });
  txt(fig, 0.795, 0.615, "$= (J M^{-1} J^\\top)^{-1}$", 15, a);
  txt(fig, 0.60, 0.535, "只靠内环得加大刚度硬扛，就拖不动了", 14, fade(t, 19.0), "#444444");
  tagged(fig, 0.58, 0.465, "解法", "外环的虚拟惯量取块对角", 15, fade(t, 25.0));
  boxed(fig, 0.60, 0.405, "$\\operatorname{diag}(m_{\\mathit{v}},\\ m_{\\mathit{v}},\\ I_{\\mathit{v}})$：没有交叉项", 15, PURPLE, fade(t, 25.0));
  txt(fig, 0.60, 0.345, "内环一样硬，但拴在跟着手走的虚拟滑块上", 14, fade(t, 30.0), "#444444");
  tagged(fig, 0.58, 0.285, "效果", `甩头 ${fmt(SWING[1], 1)}°，末端照样拖走 ${fmt(MOVED, 0)} mm`, 15, fade(t, 37.0));
  txt(fig, 0.58, 0.235, "上限：快过传感器和内环带宽的猛敲，仍露出 $\\Lambda$", 13, fade(t, 47.0), "#777777");
  txt(fig, 0.58, 0.19, "两层分工：外环盖住 $\\Lambda$ 交叉项；内环块对角阻尼防拖歪", 13, fade(t, 57.5), PURPLE);
  captions(fig, t, [
    [0.3, `第三层是惯量：PD 分块解耦的只是力，$\\Lambda$ 有交叉块，一加速纯力也带出转动；零刚度快推一下，甩了 ${fmt(SWING[0], 0)}°。`],
    [19, "只靠内环得加大刚度硬扛、拖不动；串级让外环虚拟惯量取块对角，内环一样硬，但拴在跟着手走的虚拟滑块上。"],
    [37, `甩头只有 ${fmt(SWING[1], 1)}°，末端照样被拖走 ${fmt(MOVED, 0)} mm：推只平移，拧只转动，各方向一样轻重。`],
    [47, "猛敲串级也躲不掉：快过力传感器和内环的带宽，外环来不及反应，那一瞬露出来的还是 $\\Lambda$。"],
    [57.5, "两层分工：外环让虚拟滑块解耦，盖住 $\\Lambda$ 的交叉项；内环的块对角阻尼让真臂追的时候不被自己拖歪。"],
  ]);
}

