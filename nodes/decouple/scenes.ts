// 节点「平动与转动解耦」的场景动画：三连杆（工具朝下，手腕装力传感器）——力矩搬到工具尖；纯阻抗拖动会甩头，串级的块对角虚拟惯量把它压住
import { boxed, captions, chart, fmt, GREEN, header, matrix, ORANGE, PURPLE, RED, tagged, torqueArc, txt } from "@/engine/draw";
import type { Color, Fig, Panel, Vec } from "@/engine/fig";
import { add, clamp, deg, fade, last, type Mat, matvec, mul, simulate, sub, transpose } from "@/engine/math";
import { goalChip } from "@/models/goals";
import { drawChain, fkN, jacN, L3 } from "@/models/planar";
import { hand, sensor } from "@/models/sensor";

/** 三根均匀细杆（第三根是工具），无重力；初始姿态工具朝下 */
const MASS: Vec = [1.0, 0.8, 0.5], Q_START: Vec = [1.3, -1.6, -1.2], DT = 0.01;

/** 关节空间质量矩阵：Σ mᵢ J_cᵢᵀ J_cᵢ + (mᵢLᵢ²/12) J_ωᵢᵀ J_ωᵢ */
function massMatrix(q: Vec): Mat {
  const pts = fkN(L3, q), M = [0, 1, 2].map(() => [0, 0, 0]);
  let a = 0;
  q.forEach((qi, i) => {
    a += qi;
    const c = add(pts[i], [0.5 * L3[i] * Math.cos(a), 0.5 * L3[i] * Math.sin(a)]);
    const Jc = [0, 1, 2].map((j) => (j <= i ? [-(c[1] - pts[j][1]), c[0] - pts[j][0]] : [0, 0]));
    const inertia = (MASS[i] * L3[i] ** 2) / 12;
    for (let r = 0; r < 3; r++) for (let s = 0; s < 3; s++) {
      M[r][s] += MASS[i] * (Jc[r][0] * Jc[s][0] + Jc[r][1] * Jc[s][1]) + (r <= i && s <= i ? inertia : 0);
    }
  });
  return M;
}

/** 科氏力 / 离心力：cᵢ = Σ (∂M_ij/∂q_k − ½ ∂M_jk/∂q_i) q̇_j q̇_k（∂M 用中心差分） */
function bias(q: Vec, qd: Vec): Vec {
  const eps = 1e-6;
  const dM = [0, 1, 2].map((k) => {
    const hi = massMatrix(q.map((v, j) => v + (j === k ? eps : 0))), lo = massMatrix(q.map((v, j) => v - (j === k ? eps : 0)));
    return hi.map((row, r) => row.map((v, s) => (v - lo[r][s]) / (2 * eps)));
  });
  return [0, 1, 2].map((i) => {
    let c = 0;
    for (let j = 0; j < 3; j++) for (let k = 0; k < 3; k++) c += (dM[k][i][j] - 0.5 * dM[i][j][k]) * qd[j] * qd[k];
    return c;
  });
}

/** 3×3 线性方程组（克拉默法则） */
function solve3(A: Mat, b: Vec): Vec {
  const det = (m: Mat) => m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
    + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  const d = det(A);
  return [0, 1, 2].map((k) => det(A.map((row, r) => row.map((v, c) => (c === k ? b[r] : v)))) / d);
}

/** 任务空间：工具尖位置 + 工具朝向 φ = q₁ + q₂ + q₃ */
const pose = (q: Vec): Vec => [...last(fkN(L3, q)), q[0] + q[1] + q[2]];
const taskJac = (q: Vec): Mat => [...jacN(L3, q), [1, 1, 1]];

/** 外环：虚拟惯量 diag(m_v, m_v, I_v)、阻尼（刚度 0，自由拖动）；内环：较硬的弹簧 + 临界阻尼 */
const MV: Vec = [1, 1, 0.15], DV: Vec = [8, 8, 1.0], KIN: Vec = [400, 400, 40], DIN = KIN.map((k, i) => 2 * Math.sqrt(k * [1, 1, 0.1][i]));

/** imp：纯阻抗（只有阻尼）；cas：串级，力矩已搬到工具尖；raw：串级，但直接用传感器测到的力矩 */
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
    return [...qd, ...solve3(massMatrix(q), sub(tau, bias(q, qd))), ...vr, ...ar, 1];
  }, [...Q_START, 0, 0, 0, ...x0, 0, 0, 0, 0], T, DT).map((s) => ({ q: s.slice(0, 3), phi: deg(pose(s.slice(0, 3))[2] - x0[2]) }));
}

const ramp = (a: number, b: number, r: number) => (t: number) => clamp((t - a) / r, 0, 1) * clamp((b - t) / r, 0, 1);

/** 一个面板：初始姿态虚影、工具尖轨迹、机械臂（工具橙色）、手腕上的力传感器、手推的箭头；ghost 是另一个姿态的残影 */
function armPanel(fig: Fig, x0: number, frames: { q: Vec }[], k: number, force: Vec, color: Color, sensorAlpha: number, ghost?: Vec): [Panel, Vec[]] {
  const ax = fig.panel([x0, 0.38, 0.27, 0.46], [-0.3, 1.25], [-0.2, 1.05]);
  drawChain(ax, L3, Q_START, { alpha: 0.2, base: false });
  if (ghost) drawChain(ax, L3, ghost, { alpha: 0.3, base: false, color });
  ax.line(frames.slice(0, k + 1).map((f) => last(fkN(L3, f.q))), { color, lw: 2 });
  const pts = drawChain(ax, L3, frames[k].q);
  ax.line([pts[2], pts[3]], { color: ORANGE, lw: 9, cap: "round" });
  ax.circle(pts[3], 0.04, { fc: "k" });
  sensor(ax, pts[2], frames[k].q.reduce((a, b) => a + b), sensorAlpha, 0.07);
  hand(ax, pts[3], force, "$F$");
  return [ax, pts];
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
    const [ax, pts] = armPanel(fig, x0, TOOL[i], k, mul(F1, 0.1 * f), color, fade(t, show));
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
  txt(fig, 0.58, 0.205, "② 刚度、阻尼按平动、转动分块，互不串扰（内环）", 14, fade(t, 46.5), "#444444");
  captions(fig, t, [
    [0.3, "我们希望推工具尖时它只平移、不转动。先直接按串级做，推一下试试（紫色是腕部力传感器）。"],
    [10, `结果歪了 ${fmt(RAW_MAX, 0)}°：平动和转动之间有三层耦合。第一层是力臂，传感器和工具尖之间隔着 $r$。`],
    [24, "纯力 $F$ 推在工具尖，传感器还会测到力矩 $r \\times F$；外环以为有人在拧，虚拟滑块就跟着转了。"],
    [35, "那就先把力矩搬到工具尖，减掉 $r \\times F$：手推的是纯力，搬过去力矩为零，于是只平移。"],
    [46.5, "第二层在内环：刚度和阻尼按平动、转动分块，互不串扰。第三层在惯量，下一段讲。"],
  ]);
}

/** 第三层：纯阻抗（零刚度、只有阻尼）vs 串级，同样快推一下 */
const T2 = 2.0, F2: Vec = [-5, 0], PUSH2 = ramp(0.3, 0.75, 0.05);
const DRAG = (["imp", "cas"] as const).map((mode) => drag(mode, F2, PUSH2, T2));
const SWING = DRAG.map((frames) => Math.max(...frames.map((f) => Math.abs(f.phi))));
const PEAK = DRAG.map((frames, i) => frames.findIndex((f) => Math.abs(f.phi) === SWING[i]));

export function dec_inertia(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "第三层：惯量");
  goalChip(fig, [1], fade(t, 0.3));
  const c = chart(fig, [0.06, 0.17, 0.46, 0.11], [0, T2], [-15, 15], "仿真时间 (s)", "工具转角（°）", fade(t, 5.0));
  c.line([[0, 0], [T2, 0]], { color: "#cccccc", lw: 1, alpha: fade(t, 5.0) });
  ([[5.0, 0.3, "纯阻抗 · 零刚度拖动", GREEN], [31.0, 27.0, "串级 · 块对角虚拟惯量", PURPLE]] as const).forEach(([start, show, name, color], i) => {
    if (t < show) return;
    const time = T2 * clamp((t - start) / 9.0, 0, 1), k = Math.round(time / DT), x0 = 0.02 + 0.27 * i;
    armPanel(fig, x0, DRAG[i], k, mul(F2, 0.06 * (t > start ? PUSH2(time) : 0)), color, i ? fade(t, show) : 0, k > PEAK[i] ? DRAG[i][PEAK[i]].q : undefined);
    txt(fig, x0 + 0.135, 0.355, name, 15, fade(t, show), color, { ha: "center" });
    if (t > start) c.line(DRAG[i].slice(0, k + 1).map((s, n) => [n * DT, s.phi]), { color, lw: 2, alpha: fade(t, start) });
  });
  txt(fig, 0.58, 0.80, "力矩搬对了。纯阻抗、零刚度，快推一下", 15, fade(t, 0.3), "#444444");
  tagged(fig, 0.58, 0.745, "问题", `工具甩头 ${fmt(SWING[0], 0)}°`, 15, fade(t, 10.0));
  tagged(fig, 0.58, 0.69, "原因", "末端质量矩阵 $\\Lambda$ 有交叉块", 15, fade(t, 12.0));
  const a = fade(t, 12.0);
  txt(fig, 0.60, 0.615, "$\\Lambda =$", 17, a);
  matrix(fig, 0.645, 0.665, [["$\\Lambda_{\\mathit{vv}}$", ""], ["", "$\\Lambda_{\\omega\\omega}$"]], 0.07, 0.05, 15, a);
  txt(fig, 0.75, 0.64, "$\\Lambda_{\\mathit{v}\\omega}$", 15, a, RED, { ha: "center" });
  txt(fig, 0.68, 0.59, "$\\Lambda_{\\omega \\mathit{v}}$", 15, a, RED, { ha: "center" });
  txt(fig, 0.795, 0.615, "$= (J M^{-1} J^\\top)^{-1}$", 15, a);
  txt(fig, 0.60, 0.535, "纯力也带出转动；纯阻抗的手感就是 $\\Lambda$，躲不掉", 14, fade(t, 18.0), "#444444");
  tagged(fig, 0.58, 0.465, "解法", "外环的虚拟惯量自己定", 15, fade(t, 27.0));
  boxed(fig, 0.60, 0.405, "$\\operatorname{diag}(m_{\\mathit{v}},\\ m_{\\mathit{v}},\\ I_{\\mathit{v}})$：没有交叉项", 15, PURPLE, fade(t, 27.0));
  txt(fig, 0.60, 0.345, "内环够硬，把真实末端拉着跟上虚拟滑块", 14, fade(t, 32.0), "#444444");
  tagged(fig, 0.58, 0.28, "效果", `甩头 ${fmt(SWING[0], 0)}° → ${fmt(SWING[1], 1)}°`, 15, fade(t, 39.5));
  txt(fig, 0.78, 0.28, "（残影：甩得最厉害的一刻）", 13, fade(t, 39.5), "#777777");
  txt(fig, 0.60, 0.235, "推只平移；同理，拧只转动；各方向一样轻重", 14, fade(t, 42.0), "#444444");
  txt(fig, 0.58, 0.18, "上限：快过力传感器和内环带宽的猛敲，露出来的仍是 $\\Lambda$", 13, fade(t, 48.0), "#777777");
  captions(fig, t, [
    [0.3, "力矩搬对了，还剩第三层：惯量。先看纯阻抗，零刚度、只有阻尼，快推一下工具尖。"],
    [10, `工具甩了 ${fmt(SWING[0], 0)}° 的头：$\\Lambda$ 的平动、转动之间有交叉块，纯力也带出转动，纯阻抗的手感就是 $\\Lambda$。`],
    [27, "串级不一样：外环虚拟惯量 $\\operatorname{diag}(m_{\\mathit{v}}, m_{\\mathit{v}}, I_{\\mathit{v}})$ 没有交叉项，内环够硬，拉着真实末端跟上。"],
    [39.5, `甩头一下降到 ${fmt(SWING[1], 1)}°：推就只平移，拧就只转动，朝哪边推都一样轻重。`],
    [48, "不过要是猛地一敲，快过力传感器和内环的带宽，外环来不及反应，那一瞬露出来的还是 $\\Lambda$。"],
  ]);
}

