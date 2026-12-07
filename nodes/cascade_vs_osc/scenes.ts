// 节点「串级 vs OSC」的场景动画：
// 1) 两条路（动力学方程 + 单环抵消 vs 双环虚拟滑块信号流）
// 2) 硬接触（带 15 ms 延迟的力正反馈弹跳 vs 串级稳贴）与奇异点（Λ 最大特征值暴涨 vs Jᵀ 不求逆）
// 3) 高频冲击带宽 + 零空间 + 六维对照表与硬件选型
import { BLUE, boxed, captions, chart, fmt, GRAY, GREEN, header, ORANGE, PURPLE, RED, txt } from "@/engine/draw";
import type { Color, Fig, Panel, Vec } from "@/engine/fig";
import { clamp, fade, inv2, linspace, matmul, rad, transpose } from "@/engine/math";
import { drawArm2, jac2, mass2 } from "@/models/arm2";
import { drawChain, L3, selfMotion } from "@/models/planar";
import { spring } from "@/models/slider";

// ---------- 场景 1：两条路：直接抵消 vs 虚拟滑块 ----------

/** 在面板里画圆角/直角方框 + 居中文字 */
function box(ax: Panel, x: number, y: number, w: number, h: number, label: string, ec: Color, fc: Color, alpha: number, size = 13, color: Color = "k") {
  if (alpha <= 0) return;
  ax.rect(x, y, w, h, { fc, ec, lw: 1.6, alpha });
  ax.text(x + w / 2, y + h / 2, label, { ha: "center", va: "center", size, color, alpha });
}

/** 沿折线按比例 s ∈ [0, 1] 取点（画信号脉冲小球） */
function along(pts: Vec[], s: number): Vec {
  const segs: number[] = [];
  let total = 0;
  for (let i = 0; i + 1 < pts.length; i++) {
    const d = Math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]);
    segs.push(d);
    total += d;
  }
  let r = clamp(s, 0, 1) * total;
  for (let i = 0; i < segs.length; i++) {
    if (r <= segs[i] || i === segs.length - 1) {
      const u = segs[i] > 0 ? r / segs[i] : 0;
      return [pts[i][0] + (pts[i + 1][0] - pts[i][0]) * u, pts[i][1] + (pts[i + 1][1] - pts[i][1]) * u];
    }
    r -= segs[i];
  }
  return pts[0];
}

export function cvo_mechanism(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "两条路：直接抵消 vs 虚拟滑块");

  const ax = fig.panel([0.02, 0.16, 0.52, 0.67], [0, 1], [0, 1], false);
  const a0 = fade(t, 0.3), aOsc = fade(t, 24.5), aShape = fade(t, 40.0), aCas = fade(t, 56.5);

  // 顶部真实动力学条
  box(ax, 0.02, 0.89, 0.96, 0.095, "真实末端动力学：$\\Lambda(q)\\,\\ddot p + \\vec{\\mu}(q,\\dot q) + \\vec{g}_p(q) = F_{\\text{cmd}} + F_{\\text{ext}}$",
    "#bbbbbb", "#f7f7f7", a0, 14, "#222222");

  // --- 上半框：OSC 单环 ---
  ax.rect(0.02, 0.45, 0.96, 0.40, { fc: "#fff8f8", ec: "#e5b5b5", lw: 1.4, alpha: aOsc });
  ax.text(0.04, 0.825, "① OSC：单环力矩级逆动力学直接抵消", { size: 14, weight: "bold", color: RED, va: "top", alpha: aOsc });

  // 主通道：期望运动 -> Λ M_d^-1 -> (+) -> J^T -> 真臂
  box(ax, 0.04, 0.65, 0.18, 0.11, "期望控制\n$K_p e - D_d v$", "#888888", "#ffffff", aOsc, 12);
  ax.arrow([0.22, 0.705], [0.05, 0], "#666666", { lw: 1.6, ms: 10, alpha: aOsc });
  box(ax, 0.27, 0.65, 0.19, 0.11, "逆动力学\n$\\Lambda(q)\\,M_d^{-1}$", ORANGE, "#fff5eb", aOsc, 12, ORANGE);
  ax.arrow([0.46, 0.705], [0.055, 0], "#666666", { lw: 1.6, ms: 10, alpha: aOsc });
  // 加法节点
  box(ax, 0.518, 0.678, 0.044, 0.054, "+", "#555555", "#ffffff", aOsc, 15);
  ax.arrow([0.562, 0.705], [0.058, 0], "#666666", { lw: 1.6, ms: 10, alpha: aOsc });
  box(ax, 0.62, 0.65, 0.13, 0.11, "$J^\\top$\n变力矩 $\\tau$", "#666666", "#ffffff", aOsc, 12);
  ax.arrow([0.75, 0.705], [0.05, 0], "#666666", { lw: 1.6, ms: 10, alpha: aOsc });
  box(ax, 0.80, 0.65, 0.16, 0.11, "真臂\n$\\Lambda(q)$", "#555555", "#eeeeee", aOsc, 12);

  // 外力直通通道（惯量塑形 OSC 才出现）
  box(ax, 0.04, 0.48, 0.18, 0.11, "力传感器\n$F_{\\text{ext}}$", PURPLE, "#f5effa", aShape, 12, PURPLE);
  ax.arrow([0.22, 0.535], [0.05, 0], RED, { lw: 2.2, ms: 11, alpha: aShape });
  box(ax, 0.27, 0.48, 0.23, 0.11, "力反馈增益\n$\\Lambda M_d^{-1} - \\mathbf{I}$", RED, "#fdeaea", aShape, 12, RED);
  ax.line([[0.50, 0.535], [0.54, 0.535]], { color: RED, lw: 2.2, alpha: aShape });
  ax.arrow([0.54, 0.535], [0, 0.143], RED, { lw: 2.2, ms: 11, alpha: aShape });
  ax.text(0.59, 0.535, "外力直通电机力矩！", { size: 13, color: RED, weight: "bold", va: "center", alpha: aShape });

  if (aShape > 0.2) {
    const s = ((t - 40.0) * 0.55) % 1;
    const p = along([[0.13, 0.535], [0.54, 0.535], [0.54, 0.705], [0.88, 0.705]], s);
    ax.dot(p, { color: RED, ms: 8, alpha: aShape });
  }

  // --- 下半框：串级双环 ---
  ax.rect(0.02, 0.02, 0.96, 0.39, { fc: "#f8f5fc", ec: "#cbb9e6", lw: 1.4, alpha: aCas });
  ax.text(0.04, 0.385, "② 串级：双环虚拟滑块 + 不求逆柔顺伺服", { size: 14, weight: "bold", color: PURPLE, va: "top", alpha: aCas });

  // 外环虚线框
  ax.rect(0.04, 0.05, 0.45, 0.27, { fc: "#eff6fc", ec: BLUE, lw: 1.3, ls: "--", alpha: aCas });
  ax.text(0.055, 0.30, "外环 · 纯软件（不碰真实 $\\Lambda$）", { size: 12, color: BLUE, weight: "bold", va: "top", alpha: aCas });
  box(ax, 0.06, 0.11, 0.15, 0.12, "力传感器\n$F_{\\text{ext}}$", PURPLE, "#ffffff", aCas, 12, PURPLE);
  ax.arrow([0.21, 0.17], [0.04, 0], BLUE, { lw: 1.8, ms: 10, alpha: aCas });
  box(ax, 0.25, 0.11, 0.22, 0.12, "虚拟滑块 $M_d$\n全隐式积分", BLUE, "#ffffff", aCas, 12, BLUE);

  // 连接外环与内环
  ax.arrow([0.49, 0.17], [0.06, 0], PURPLE, { lw: 2.0, ms: 10, alpha: aCas });
  ax.text(0.52, 0.23, "$p_{\\text{ref}},\\ v_{\\text{ref}}$", { size: 12, color: PURPLE, ha: "center", alpha: aCas });

  // 内环虚线框
  ax.rect(0.54, 0.05, 0.42, 0.27, { fc: "#eff9ef", ec: GREEN, lw: 1.3, ls: "--", alpha: aCas });
  ax.text(0.555, 0.30, "内环 · 严格无源（只用 $J^\\top$）", { size: 12, color: GREEN, weight: "bold", va: "top", alpha: aCas });
  box(ax, 0.555, 0.11, 0.21, 0.12, "解耦阻抗\n$K_{\\text{in}},\\ D_{\\text{in}},\\ J^\\top$", GREEN, "#ffffff", aCas, 11.5, GREEN);
  ax.arrow([0.765, 0.17], [0.035, 0], GREEN, { lw: 1.8, ms: 10, alpha: aCas });
  box(ax, 0.80, 0.11, 0.145, 0.12, "真臂\n$\\Lambda(q)$", "#555555", "#eeeeee", aCas, 12);

  if (aCas > 0.2) {
    const s = ((t - 56.5) * 0.35) % 1;
    const p = along([[0.13, 0.17], [0.36, 0.17], [0.66, 0.17], [0.87, 0.17]], s);
    ax.dot(p, { color: s < 0.48 ? BLUE : GREEN, ms: 8, alpha: aCas });
  }

  // --- 右栏：方程与核心拆解 ---
  txt(fig, 0.565, 0.81, "本质区别", 17, a0, "k", { weight: "bold" });
  txt(fig, 0.565, 0.765, "• OSC：单环逆动力学，靠模型直接抹掉 $\\Lambda(q)$", 14, a0, RED);
  txt(fig, 0.565, 0.728, "• 串级：双环虚拟滑块解耦 + 不求逆内环压制耦合", 14, a0, PURPLE);

  const aLam = fade(t, 12.0);
  txt(fig, 0.565, 0.672, "真实惯量 $\\Lambda(q) = (J M^{-1} J^\\top)^{-1}$ 是满阵，随姿态剧变", 14, aLam, "#444444");

  txt(fig, 0.565, 0.615, "经典自由空间 OSC（无力传感器）", 15, aOsc, ORANGE, { weight: "bold" });
  boxed(fig, 0.575, 0.56, "$\\tau = J^\\top\\big[\\Lambda\\,(\\ddot p_d + K_p e + K_d \\dot e) + \\vec{\\mu}\\big] + \\vec{g}$", 13.5, ORANGE, aOsc);
  txt(fig, 0.575, 0.505, "自由空间解耦；一接触，右边仍多出 $\\Lambda^{-1}F_{\\text{ext}}$（仍耦合）", 13.5, fade(t, 31.0), "#444444");

  txt(fig, 0.565, 0.448, "惯量塑形 OSC（带六维力传感器）", 15, aShape, RED, { weight: "bold" });
  boxed(fig, 0.568, 0.392, "$\\tau = J^\\top\\big[\\Lambda M_d^{-1}(K_p e - D_d v) + (\\Lambda M_d^{-1}-\\mathbf{I})F_{\\text{ext}} + \\vec{\\mu}\\big] + \\vec{g}$", 11.3, RED, aShape);
  txt(fig, 0.57, 0.335, "多出 $(\\Lambda M_d^{-1}-\\mathbf{I})F_{\\text{ext}}$：外力直通力矩，最容易炸机", 13.5, fade(t, 44.0), RED);

  txt(fig, 0.565, 0.28, "串级：外环导纳 + 内环解耦阻抗", 15, aCas, PURPLE, { weight: "bold" });
  boxed(fig, 0.57, 0.228, "$M_d\\,\\dot v_{\\text{ref}} + D_{\\text{out}}\\,v_{\\text{ref}} = K_{\\text{out}}(p_t - p_{\\text{ref}}) + F_{\\text{ext}}$", 13, BLUE, aCas);
  boxed(fig, 0.57, 0.165, "$\\tau = J^\\top\\big[K_{\\text{in}}(p_{\\text{ref}} - p) + D_{\\text{in}}(v_{\\text{ff}} - v)\\big] + \\vec{g}$", 13, GREEN, fade(t, 62.0));

  captions(fig, t, [
    [0.3, "串级和 OSC 都能做出解耦手感，但路线截然不同：一个是单环逆动力学直接抵消，一个是双环虚拟滑块加柔顺伺服。"],
    [12.0, "真实末端质量矩阵 $\\Lambda(q) = (JM^{-1}J^\\top)^{-1}$ 是满阵，平动转动缠在一起，还随构型剧烈变化。"],
    [24.5, "经典自由空间 OSC 把 $\\Lambda$ 和 $\\vec{\\mu}$ 乘进控制律里抵消，自由空间很准；可一旦接触外界，外力响应仍带着 $\\Lambda^{-1}$ 耦合。"],
    [40.0, "想连外力响应也塑成标量 $M_d$，就得多出 $(\\Lambda M_d^{-1} - \\mathbf{I})F_{\\text{ext}}$——外力直通电机力矩，工程上最容易出事。"],
    [56.5, "串级反过来：外环在虚拟世界里解耦积分、不碰真实 $\\Lambda$；内环只用 $J^\\top$ 和柔顺弹簧拉着真臂走，靠刚度把耦合压住。"],
  ]);
}

// ---------- 场景 2：硬接触（力正反馈）与奇异点 ----------

/** 1D 硬接触仿真：Λ = 3.0 kg，期望 M_d = 0.75 kg（M_d < Λ → 增益 +3），15 ms 总线延迟 + 20 Hz 力低通 */
const LAM_C = 3.0, MD_C = 0.75, KP_C = 120, DD_C = 45, KIN_C = 350, DIN_C = 2 * Math.sqrt(KIN_C * LAM_C);
const KW_C = 20000, DW_C = 60, XW_C = 0.025, XT_C = 0.06, T_C = 2.4, DT_C = 0.01;

interface ContactFrame { t: number; p: number; pr: number; fw: number }

function simContact(mode: "osc" | "cas"): ContactFrame[] {
  const h = 1e-4, lag = Math.round(0.015 / h), tauF = 1 / (2 * Math.PI * 20), wcFf = 2 * Math.PI * 2.5;
  let p = 0, v = 0, pr = 0, vr = 0, vff1 = 0, vff2 = 0, fFilt = 0;
  const h1 = new Array<number>(lag + 1).fill(0), h2 = new Array<number>(lag + 1).fill(0);
  const every = Math.round(DT_C / h), out: ContactFrame[] = [];
  for (let n = 0; n <= Math.round(T_C / h); n++) {
    const fw = p > XW_C ? -Math.max(0, KW_C * (p - XW_C) + DW_C * v) : 0;
    fFilt += (h / tauF) * (fw - fFilt);
    let fCmd: number;
    if (mode === "osc") {
      const cmd = clamp((LAM_C / MD_C) * (KP_C * (XT_C - p) - DD_C * v) + (LAM_C / MD_C - 1) * fFilt, -250, 250);
      h1.push(cmd);
      fCmd = h1[h1.length - 1 - lag];
    } else {
      vr = (vr + (h / MD_C) * (fFilt + KP_C * (XT_C - pr))) / (1 + (DD_C / MD_C) * h + (KP_C / MD_C) * h * h);
      pr += h * vr;
      vff1 += h * wcFf * (vr - vff1);
      vff2 += h * wcFf * (vff1 - vff2);
      h1.push(pr);
      h2.push(vff2);
      fCmd = clamp(KIN_C * (h1[h1.length - 1 - lag] - p) + DIN_C * (h2[h2.length - 1 - lag] - v), -250, 250);
    }
    if (n % every === 0) out.push({ t: n * h, p, pr, fw: -fw });
    v += (h * (fCmd + fw)) / LAM_C;
    p += h * v;
  }
  return out;
}

const CONTACT_OSC = simContact("osc");
const CONTACT_CAS = simContact("cas");

/** 两连杆从 q₂ = 60° 伸直到 5°：算真实 Λ 最大特征值与移动度 J M⁻¹ Jᵀ 最大特征值 */
const SING_N = 110;
const SING = linspace(60, 5, SING_N + 1).map((deg2) => {
  const q: Vec = [0.5, rad(deg2)], J = jac2(q), M = mass2(q);
  const A = matmul(matmul(J, inv2(M)), transpose(J));
  const tr = A[0][0] + A[1][1], det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
  const disc = Math.sqrt(Math.max(0, tr * tr - 4 * det));
  return { deg2, q, lamMax: 1 / Math.max(1e-6, (tr - disc) / 2), mobMax: (tr + disc) / 2 };
});

export function cvo_contact_sing(fig: Fig, t: number, T: number, part: string) {
  const act2 = t >= 43.0;
  header(fig, part, act2 ? "接近奇异点：求逆暴涨 vs $J^\\top$ 平稳" : "碰硬面：力正反馈弹跳 vs 串级稳贴");

  if (!act2) {
    // --- 第一幕：硬接触 ---
    const a1 = fade(t, 0.3), aOsc = fade(t, 12.5), aCas = fade(t, 29.0);
    const c = chart(fig, [0.06, 0.17, 0.46, 0.18], [0, T_C], [0, 32], "仿真时间 (s)", "末端位置 (mm)", aOsc);
    c.line([[0, XW_C * 1000], [T_C, XW_C * 1000]], { color: "#888888", ls: "--", lw: 1.2, alpha: aOsc });
    c.text(T_C, XW_C * 1000 + 1, "硬桌面 25 mm", { size: 12, color: "#666666", ha: "right", va: "bottom", alpha: aOsc });

    const rows: [ContactFrame[], string, Color, number, number, boolean][] = [
      [CONTACT_OSC, "惯量塑形 OSC（$M_d < \\Lambda$）", RED, 12.5, 14.5, false],
      [CONTACT_CAS, "串级（外环导纳 + 内环阻抗）", PURPLE, 29.0, 12.5, true],
    ];
    rows.forEach(([frames, label, color, start, dur, isCas], i) => {
      const show = i ? aCas : a1;
      if (show <= 0) return;
      const y0 = 0.62 - 0.21 * i;
      const ax = fig.panel([0.03, y0, 0.51, 0.18], [-0.015, 0.08], [-0.018, 0.022], false);
      const time = T_C * clamp((t - start) / dur, 0, 1), k = Math.round(time / DT_C), f = frames[k];
      // 硬墙在 XW_C 处（滑块右边缘碰在 XW_C + half）
      const w = 0.012, half = w / 2;
      ax.rect(XW_C + half, -0.014, 0.008, 0.030, { fc: "#dddddd", ec: "#888888", lw: 1.2, hatch: true, alpha: show });
      ax.line([[XT_C, -0.014], [XT_C, 0.016]], { color: ORANGE, ls: "--", lw: 1.8, alpha: show });
      if (i === 0) {
        ax.text(XW_C + half + 0.004, 0.017, "硬桌面", { size: 12, color: "#666666", ha: "center", va: "bottom", alpha: show });
        ax.text(XT_C, 0.017, "目标 $p_t$", { size: 12, color: ORANGE, ha: "center", va: "bottom", alpha: show });
      }
      if (isCas) {
        spring(ax, f.p, f.pr, 0, 0.0045, GREEN, show, 5);
        ax.rect(f.pr - half, -0.0075, w, 0.015, { fc: "#e8f1fa", ec: BLUE, lw: 1.8, ls: "--", alpha: 0.85 * show });
        ax.text(f.pr + half + 0.002, 0.011, "虚拟滑块", { size: 11, color: BLUE, va: "center", alpha: show });
      }
      ax.rect(f.p - half, -0.0075, w, 0.015, { fc: "#d4d4d4", ec: color, lw: 2, alpha: show });
      if (f.fw > 2) {
        const len = 0.002 + 0.0004 * Math.min(f.fw, 35);
        ax.arrow([f.p + half, 0.011], [-len, 0], RED, { lw: 2.2, ms: 10, alpha: show });
      }
      txt(fig, 0.04, y0 + 0.165, label, 15, show, color, { weight: "bold" });
      if (t > start) {
        c.line(frames.slice(0, k + 1).map((s) => [s.t, s.p * 1000]), { color, lw: 2, alpha: show });
      }
    });

    // 右栏
    txt(fig, 0.565, 0.80, "同样工况：末端压向硬桌面（$K_{\\text{wall}} = 2\\times 10^4$ N/m）", 14.5, a1, "#333333");
    txt(fig, 0.565, 0.755, `真臂 $\\Lambda = ${fmt(LAM_C, 1)}$ kg → 期望轻手感 $M_d = ${fmt(MD_C, 2)}$ kg`, 14, a1, "#444444");
    txt(fig, 0.565, 0.715, "200 Hz 总线延迟 15 ms + 力传感器 20 Hz 低通", 14, a1, "#555555");

    txt(fig, 0.565, 0.645, "惯量塑形 OSC 为什么弹跳不停？", 16, aOsc, RED, { weight: "bold" });
    boxed(fig, 0.575, 0.585, "$(\\Lambda M_d^{-1} - \\mathbf{I})\\,F_{\\text{ext}} = (3.0 / 0.75 - 1)\\,F_{\\text{ext}} = +3\\,F_{\\text{ext}}$", 14, RED, aOsc);
    txt(fig, 0.575, 0.525, "当 $M_d < \\Lambda$ 时，这一项本质上是力正反馈", 14, fade(t, 16.0), RED);
    txt(fig, 0.575, 0.485, "墙往回顶，电机顺着再推 3 倍；叠加 15 ms 延迟就反复弹跳", 13.5, fade(t, 19.5), "#444444");

    txt(fig, 0.565, 0.40, "串级为什么碰硬面天然稳定？", 16, aCas, PURPLE, { weight: "bold" });
    txt(fig, 0.575, 0.352, "• $F_{\\text{ext}}$ 先进无条件稳定的全隐式积分器，不直通电机力矩", 14, aCas, BLUE);
    txt(fig, 0.575, 0.308, "• 内环柔顺弹簧与硬墙串联，把冲击隔成软弹簧", 14, fade(t, 33.0), GREEN);
    txt(fig, 0.575, 0.264, "• 虚拟滑块（蓝虚框）停在墙内一点，稳稳压住桌面", 14, fade(t, 37.0), PURPLE);
  } else {
    // --- 第二幕：接近奇异点 ---
    const a2 = fade(t, 43.0), aGrow = fade(t, 55.5), aCas = fade(t, 67.5);
    const prog = clamp((t - 45.5) / 22.0, 0, 1);
    const idx = Math.round(prog * SING_N), cur = SING[idx];

    // 左上：两连杆逐渐伸直
    const ax = fig.panel([0.03, 0.44, 0.50, 0.39], [-0.2, 2.38], [-0.2, 1.55]);
    const [, p1, p2] = drawArm2(ax, cur.q, a2, false);
    ax.text(p1[0] - 0.05, p1[1] + 0.16, `$q_2 = ${fmt(cur.deg2, 0)}^\\circ$`, { size: 16, color: cur.deg2 < 18 ? RED : "#333333", ha: "center", alpha: a2 });
    const radial: Vec = [p2[0] / Math.hypot(p2[0], p2[1]), p2[1] / Math.hypot(p2[0], p2[1])];
    ax.arrow(p2, [0.32 * radial[0], 0.32 * radial[1]], RED, { lw: 2.2, ms: 11, ls: "--", alpha: fade(t, 47.0) });
    ax.text(p2[0] + 0.36 * radial[0], p2[1] + 0.36 * radial[1], "奇异方向", { size: 13, color: RED, va: "center", alpha: fade(t, 47.0) });

    // 左下：Λ 最大特征值 vs 移动度曲线（横轴为伸直程度 60° → 5°）
    const c = chart(fig, [0.06, 0.17, 0.46, 0.23], [0, 55], [0, 40], "伸直过程（$q_2$：60° → 5°）", "特征值 / 增益", a2);
    c.text(55, 40, "OSC：$\\lambda_{\\max}(\\Lambda)$", { size: 12.5, color: RED, ha: "right", va: "top", alpha: aGrow });
    c.text(55, 6.5, "串级：移动度 $J M^{-1} J^\\top$", { size: 12.5, color: PURPLE, ha: "right", va: "bottom", alpha: aCas });

    const oscPts: Vec[] = [];
    for (let i = 0; i <= idx; i++) {
      const s = SING[i], x = 60 - s.deg2;
      if (s.lamMax <= 40) oscPts.push([x, s.lamMax]);
      else {
        if (oscPts.length) {
          const prev = oscPts[oscPts.length - 1];
          const u = (40 - prev[1]) / (s.lamMax - prev[1]);
          c.arrow(prev, [u * (x - prev[0]), 40 - prev[1]], RED, { lw: 2.2, ms: 10, alpha: a2 });
        }
        break;
      }
    }
    if (oscPts.length > 1) c.line(oscPts, { color: RED, lw: 2.2, alpha: a2 });
    if (cur.lamMax > 40) {
      c.text(39, 34, `$q_2 = ${fmt(cur.deg2, 0)}^\\circ$ 时达 ${fmt(cur.lamMax, 1)} kg！`, { size: 13, color: RED, weight: "bold", ha: "right", alpha: aGrow });
    }
    const mobPts = SING.slice(0, idx + 1).map((s): Vec => [60 - s.deg2, s.mobMax]);
    if (mobPts.length > 1) c.line(mobPts, { color: PURPLE, lw: 2.2, alpha: aCas });

    // 右栏
    txt(fig, 0.565, 0.79, "OSC：必须对 $J M^{-1} J^\\top$ 求逆", 16, a2, RED, { weight: "bold" });
    boxed(fig, 0.575, 0.725, "$\\Lambda(q) = (J M^{-1} J^\\top)^{-1}$", 16, RED, a2);
    txt(fig, 0.575, 0.655, "手臂一伸直，沿径向几乎动不了，最小特征值趋近 0", 14, fade(t, 48.0), "#444444");
    txt(fig, 0.575, 0.61, "$q_2$ 从 $60^\\circ \\to 5^\\circ$：$\\lambda_{\\max}(\\Lambda)$ 从 1.6 kg 飙到 88.5 kg", 14, aGrow, RED, { weight: "bold" });
    txt(fig, 0.575, 0.565, "一点力噪声或误差就被无限放大，只能靠阻尼伪逆兜底", 14, fade(t, 58.0), "#444444");

    txt(fig, 0.565, 0.455, "串级：全程只有 $J^\\top$，从不对雅可比求逆", 16, aCas, PURPLE, { weight: "bold" });
    boxed(fig, 0.575, 0.39, "$\\tau = J^\\top F_{\\text{in}}$　（不需要 $J^{-1}$ 或 $\\Lambda$）", 15, PURPLE, aCas);
    txt(fig, 0.575, 0.32, "• 内环就算按操作空间算阻尼，也只用到移动度 $J M^{-1} J^\\top$", 14, aCas, "#444444");
    txt(fig, 0.575, 0.275, "• 奇异处移动度趋于 0 而不是 $\\infty$，力矩始终平稳有界", 14, fade(t, 70.0), GREEN);
  }

  captions(fig, t, [
    [0.3, "先看碰硬桌面：真臂惯量 3 kg，想塑成 0.75 kg 的轻手感，200 Hz 总线带 15 ms 延迟。"],
    [12.5, "在惯量塑形 OSC 里，$M_d < \\Lambda$ 让 $(\\Lambda M_d^{-1} - \\mathbf{I}) = +3$ 变成力正反馈，加上延迟碰到硬面就反复弹跳。"],
    [29.0, "换成串级，外力先进全隐式积分器，没有力正反馈直通电机，内环弹簧又和硬墙串联，弹一下就稳稳贴住。"],
    [43.0, "再看手臂伸直、接近奇异点：OSC 算 $\\Lambda$ 必须对 $J M^{-1} J^\\top$ 求逆。"],
    [55.5, "肘关节从 $60^\\circ$ 伸到 $5^\\circ$，$\\Lambda$ 最大特征值从 1.6 kg 飙到 88.5 kg，力噪声和误差会被无限放大。"],
    [67.5, "串级全程只有 $J^\\top$，从不对雅可比求逆；算阻尼也只用移动度本身，伸直了力矩依然平稳有界。"],
  ]);
}

// ---------- 场景 3：动态带宽 + 零空间 + 六维对照表与选型 ----------

/** 15 ms 突发 20 N 轻敲：1 kHz 无延迟理想 OSC vs 带 20 Hz 力滤波的串级 */
const T_IMP = 0.10, DT_IMP = 0.001;
function simImpulse(mode: "osc" | "cas"): Vec[] {
  const lam = 2.0, md = 0.8, dd = 12.0, kin = 500, din = 2 * Math.sqrt(kin * lam), tauF = 1 / (2 * Math.PI * 20), h = 1e-4;
  let p = 0, v = 0, pr = 0, vr = 0, fFilt = 0;
  const every = Math.round(DT_IMP / h), out: Vec[] = [];
  for (let n = 0; n <= Math.round(T_IMP / h); n++) {
    const t = n * h;
    const fExt = t >= 0.01 && t <= 0.025 ? 20 * Math.sin((Math.PI * (t - 0.01)) / 0.015) : 0;
    fFilt += (h / tauF) * (fExt - fFilt);
    let fCmd: number;
    if (mode === "osc") fCmd = (lam / md) * (-dd * v) + (lam / md - 1) * fExt;
    else {
      vr = (vr + (h / md) * fFilt) / (1 + (dd / md) * h);
      pr += h * vr;
      fCmd = kin * (pr - p) - din * v;
    }
    if (n % every === 0) out.push([t * 1000, v * 1000]);
    v += (h * (fCmd + fExt)) / lam;
    p += h * v;
  }
  return out;
}

const IMP_OSC = simImpulse("osc");
const IMP_CAS = simImpulse("cas");
const NULL_MOT = selfMotion(L3, [0.95, -1.15, -0.35], 18, 0.03);

const TABLE_ROWS: [string, string, string, Color, Color][] = [
  ["解耦机理", "用模型算出 $\\Lambda(q)$，直接抵消真实耦合", "虚拟滑块解耦 + 内环足够高 $K_{\\text{in}}$ 压制", "#333333", "#333333"],
  ["硬接触稳定", "$M_d < \\Lambda$ 时力正反馈，带延迟碰硬易弹跳", "外力进隐式积分，无力正反馈，天然稳", RED, GREEN],
  ["奇异点", "须对 $J M^{-1} J^\\top$ 求逆，奇异处暴涨放大噪声", "全程只用 $J^\\top$，从不求逆，永不发散", RED, GREEN],
  ["模型与摩擦", "依赖精确 $M(q),\\vec{\\mu}$ 与关节扭矩传感，怕静摩擦", "不挑模型，内环刚度天然抵抗减速器静摩擦", RED, GREEN],
  ["动态带宽", "更强：单环直驱无相位滞后，高频撞击更通透", "低中频解耦，前 10–20 ms 瞬态偏硬", GREEN, ORANGE],
  ["冗余零空间", "更强：天然支持投影 $\\mathbf{N}^\\top = \\mathbf{I} - J^\\top \\bar{J}^\\top$", "无显式动力学投影（6 轴非冗余臂无损失）", GREEN, "#555555"],
];

export function cvo_tradeoff(fig: Fig, t: number, T: number, part: string) {
  const act2 = t >= 45.5;
  header(fig, part, act2 ? "六维全景对比与工程选型" : "OSC 更强的地方：带宽与零空间");

  if (!act2) {
    // --- 前半幕：OSC 更强的两个地方（瞬态冲击带宽 + 冗余臂零空间） ---
    const a1 = fade(t, 0.3), aOsc = fade(t, 13.5), aNull = fade(t, 29.5);
    const k = Math.round(clamp((t - 4.0) / 14.0, 0, 1) * (IMP_OSC.length - 1));

    const c = chart(fig, [0.06, 0.50, 0.45, 0.29], [0, 100], [0, 230], "时间 (ms)", "末端速度 (mm/s)", a1);
    c.rect(10, 0, 15, 230, { fc: "#f1f1f1", alpha: a1 });
    c.text(27, 224, "15 ms 突发轻敲", { size: 12, color: "#777777", ha: "left", va: "top", alpha: a1 });
    if (k > 0) {
      c.line(IMP_OSC.slice(0, k + 1), { color: BLUE, lw: 2.3, alpha: a1 });
      c.line(IMP_CAS.slice(0, k + 1), { color: PURPLE, lw: 2.3, alpha: a1 });
    }
    c.text(98, 195, "1 kHz 理想 OSC（立刻通透让开）", { size: 12.5, color: BLUE, ha: "right", alpha: aOsc });
    c.text(98, 86, "串级（前 15–20 ms 露本体惯量）", { size: 12.5, color: PURPLE, ha: "right", alpha: aOsc });

    // 左下：冗余零空间小图
    const ax = fig.panel([0.05, 0.16, 0.46, 0.26], [-0.2, 1.9], [-0.2, 1.15]);
    const mid = Math.floor(NULL_MOT.length / 2);
    const idx = Math.round(mid + (mid - 1) * Math.sin(t * 1.1));
    drawChain(ax, L3, NULL_MOT[0], { alpha: 0.2 * aNull, base: false, color: BLUE });
    drawChain(ax, L3, NULL_MOT[NULL_MOT.length - 1], { alpha: 0.2 * aNull, base: false, color: BLUE });
    drawChain(ax, L3, NULL_MOT[idx], { alpha: aNull, color: GRAY });
    ax.text(1.42, 0.92, "冗余臂零空间自运动", { size: 13.5, color: BLUE, weight: "bold", ha: "center", alpha: aNull });
    ax.text(1.42, 0.72, "末端不动，肘部避障", { size: 12.5, color: "#555555", ha: "center", alpha: aNull });

    // 右栏：与左图上下两块严格对应
    txt(fig, 0.56, 0.77, "① 动态带宽与瞬态冲击", 17, a1, BLUE, { weight: "bold" });
    txt(fig, 0.57, 0.71, "• OSC 单环直驱力矩，无外环积分和前馈滤波的相位滞后", 14.5, aOsc, "#333333");
    txt(fig, 0.57, 0.658, "• 高速跟踪带宽高，高频瞬态撞击更“通透”", 14.5, aOsc, BLUE);
    txt(fig, 0.57, 0.606, "• 串级低中频解耦，但前 10–20 ms 猛撞仍体现内环与本体惯量", 14, fade(t, 20.0), "#555555");

    txt(fig, 0.56, 0.43, "② 冗余臂动力学一致零空间", 17, aNull, BLUE, { weight: "bold" });
    boxed(fig, 0.57, 0.362, "$\\mathbf{N}^\\top = \\mathbf{I} - J^\\top \\bar{J}^\\top$（动力学一致零空间投影）", 14.5, BLUE, aNull);
    txt(fig, 0.57, 0.292, "• 末端不动、肘部避障时，零空间力矩不干扰末端加速度", 14.5, fade(t, 33.5), "#333333");
    txt(fig, 0.57, 0.24, "• 适合 7 轴冗余臂；6 轴非冗余臂上串级没有这项损失", 14, fade(t, 38.5), "#555555");
  } else {
    // --- 后半幕：六维对比表 + 选型卡片 ---
    const aTab = fade(t, 45.5), aPick = fade(t, 61.5);
    const panel = fig.full;
    const x0 = 0.04, x1 = 0.18, x2 = 0.57, xR = 0.96, yTop = 0.81, rowH = 0.062;

    // 表头
    panel.rect(x0, yTop - 0.045, xR - x0, 0.048, { fc: "#f0f3f7", ec: "#d0d7e0", lw: 1, alpha: aTab });
    txt(fig, x0 + 0.015, yTop - 0.021, "维度", 15, aTab, "#333333", { weight: "bold" });
    txt(fig, x1 + 0.012, yTop - 0.021, "经典 / 惯量塑形 OSC", 15, aTab, BLUE, { weight: "bold" });
    txt(fig, x2 + 0.012, yTop - 0.021, "串级（外环导纳 + 内环解耦阻抗）", 15, aTab, PURPLE, { weight: "bold" });

    TABLE_ROWS.forEach(([dim, oscText, casText, oscCol, casCol], i) => {
      const a = fade(t, 46.0 + 1.5 * i);
      const yBot = yTop - 0.045 - (i + 1) * rowH, yMid = yBot + rowH / 2;
      panel.rect(x0, yBot, xR - x0, rowH, { fc: i % 2 ? "#fafafa" : "#ffffff", ec: "#e4e7ec", lw: 0.8, alpha: a });
      txt(fig, x0 + 0.015, yMid, dim, 14.5, a, "#222222", { weight: "bold" });
      txt(fig, x1 + 0.012, yMid, oscText, 13.5, a, oscCol);
      txt(fig, x2 + 0.012, yMid, casText, 13.5, a, casCol);
    });
    // 竖线分隔
    const yEnd = yTop - 0.045 - TABLE_ROWS.length * rowH;
    for (const xv of [x1, x2]) panel.line([[xv, yTop + 0.003], [xv, yEnd]], { color: "#dcdfe6", lw: 1, alpha: aTab });

    // 底部两张选型卡片
    const yCard = 0.165, hCard = 0.195;
    panel.rect(0.04, yCard, 0.445, hCard, { fc: "#f2f7fd", ec: BLUE, lw: 1.8, alpha: aPick });
    txt(fig, 0.06, yCard + hCard - 0.035, "什么时候选 OSC（理论最优解）", 15.5, aPick, BLUE, { weight: "bold" });
    txt(fig, 0.06, yCard + hCard - 0.085, "• 1 kHz 控制、带关节扭矩传感器、低摩擦、精确标定 $M(q)$", 13.5, aPick, "#333333");
    txt(fig, 0.06, yCard + hCard - 0.132, "• 如高端 7 轴科研力控臂（Franka / iiwa 一类）", 13.5, aPick, "#444444");
    txt(fig, 0.06, yCard + hCard - 0.172, "→ 高速高带宽动态作业、需要冗余零空间时", 13.5, aPick, BLUE, { weight: "bold" });

    panel.rect(0.515, yCard, 0.445, hCard, { fc: "#f7f3fc", ec: PURPLE, lw: 1.8, alpha: fade(t, 67.5) });
    txt(fig, 0.535, yCard + hCard - 0.035, "什么时候选串级（工程最优解）", 15.5, fade(t, 67.5), PURPLE, { weight: "bold" });
    txt(fig, 0.535, yCard + hCard - 0.085, "• 200 Hz 总线（10–25 ms 延迟）、有减速器静摩擦", 13.5, fade(t, 67.5), "#333333");
    txt(fig, 0.535, yCard + hCard - 0.132, "• 无关节扭矩传感器、配腕部 1 kHz 六维力传感器的轻型臂", 13.5, fade(t, 67.5), "#444444");
    txt(fig, 0.535, yCard + hCard - 0.172, "→ 用一点极高频带宽，换不求逆、不挑模型、抗摩擦、碰硬不弹", 12.8, fade(t, 67.5), PURPLE, { weight: "bold" });
  }

  captions(fig, t, [
    [0.3, "串级并非处处都赢：给末端来一下 15 ms 突发轻敲，就能看出 OSC 更强的地方。"],
    [13.5, "OSC 单环直驱、没有外环积分与滤波的相位滞后，高频撞击更通透；串级前 10–20 ms 露出来的仍是内环与本体惯量。"],
    [29.5, "第二个 OSC 更强的地方是 7 轴冗余臂零空间控制：动力学一致投影让肘部避障不干扰末端；6 轴臂上串级没有这项损失。"],
    [45.5, "六个维度一对比就清楚了：OSC 强在带宽与零空间，但挑精确模型、怕静摩擦；串级天然抗静摩擦、碰硬稳、不怕奇异。"],
    [61.5, "高端 1 kHz 低摩擦扭矩传感臂选 OSC；200 Hz 带延迟、有减速器静摩擦、配腕部六维力传感器的轻型臂，串级是工程最优解。"],
  ]);
}
