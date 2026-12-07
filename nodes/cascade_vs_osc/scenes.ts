// 节点「串级 vs OSC」（精简 5 幕、大字号、强动画）：
// 1) cvo_routes   ：两条路线全宽信号流对比（单环模型抵消 vs 双环虚拟滑块）
// 2) cvo_contact  ：碰硬面（力正反馈弹跳 vs 隐式积分+串联弹簧稳贴）
// 3) cvo_singular ：接近奇异点（Λ 求逆暴涨 vs Jᵀ 有界平稳）
// 4) cvo_osc_wins ：OSC 更强的两件事（突发冲击带宽 + 冗余力矩零空间）
// 5) cvo_choose   ：六维对照表 + 硬件选型速判
import { BLUE, boxed, captions, chart, fmt, GRAY, GREEN, header, ORANGE, PURPLE, RED, txt } from "@/engine/draw";
import type { Color, Fig, Panel, Vec } from "@/engine/fig";
import { clamp, fade, inv2, linspace, matmul, rad, transpose } from "@/engine/math";
import { drawArm2, jac2, mass2 } from "@/models/arm2";
import { drawBase, drawChain, L3, selfMotion } from "@/models/planar";
import { spring } from "@/models/slider";

// ---------- 公共绘图工具 ----------

function box(ax: Panel, x: number, y: number, w: number, h: number, label: string, ec: Color, fc: Color, alpha: number, size = 15, color: Color = "k") {
  if (alpha <= 0) return;
  ax.rect(x, y, w, h, { fc, ec, lw: 1.8, alpha });
  ax.text(x + w / 2, y + h / 2, label, { ha: "center", va: "center", size, color, alpha });
}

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

// ---------- 场景 1：两条路线（全宽双排动画框图） ----------

export function cvo_routes(fig: Fig, t: number, _T: number, part: string) {
  header(fig, part, "两条路线：模型抵消 vs 虚拟滑块");

  const a0 = fade(t, 0.3);
  const aOsc = fade(t, 12.5);
  const aExt = fade(t, 19.0);
  const aCas = fade(t, 27.5);
  const aSum = fade(t, 41.5);

  const ax = fig.panel([0.03, 0.16, 0.94, 0.67], [0, 1], [0, 1], false);

  // 上排：OSC 单环
  ax.rect(0.01, 0.54, 0.77, 0.44, { fc: "#f3f8fe", ec: "#9fc2ea", lw: 1.6, alpha: aOsc });
  ax.text(0.028, 0.955, "OSC：单环力矩级直接抵消", { size: 17, weight: "bold", color: BLUE, va: "top", alpha: aOsc });

  box(ax, 0.03, 0.75, 0.145, 0.13, "期望加速度\n$\\ddot{\\vec{p}}_{\\text{des}}$", "#777777", "#ffffff", aOsc, 15);
  ax.arrow([0.175, 0.815], [0.04, 0], BLUE, { lw: 2.0, ms: 11, alpha: aOsc });
  box(ax, 0.215, 0.75, 0.155, 0.13, "乘操作惯量\n$\\mathbf{\\Lambda}(q)$", BLUE, "#e8f2fc", aOsc, 15, BLUE);
  ax.arrow([0.37, 0.815], [0.042, 0], BLUE, { lw: 2.0, ms: 11, alpha: aOsc });
  box(ax, 0.412, 0.78, 0.042, 0.07, "$\\Sigma$", "#444444", "#ffffff", aOsc, 17);
  ax.arrow([0.454, 0.815], [0.042, 0], BLUE, { lw: 2.0, ms: 11, alpha: aOsc });
  box(ax, 0.496, 0.75, 0.105, 0.13, "$\\mathbf{J}^\\top$\n算 $\\vec{\\tau}$", "#666666", "#ffffff", aOsc, 15);
  ax.arrow([0.601, 0.815], [0.04, 0], BLUE, { lw: 2.0, ms: 11, alpha: aOsc });
  box(ax, 0.641, 0.75, 0.12, 0.13, "真臂\n$\\mathbf{\\Lambda}(q)$", "#555555", "#ececec", aOsc, 15);

  // OSC 下支路：外力直通电机
  box(ax, 0.03, 0.57, 0.145, 0.13, "力传感器\n$\\vec{F}_{\\text{ext}}$", RED, "#fff5f5", aExt, 15, RED);
  ax.arrow([0.175, 0.635], [0.04, 0], RED, { lw: 2.3, ms: 11, alpha: aExt });
  box(ax, 0.215, 0.57, 0.175, 0.13, "乘 $\\mathbf{\\Lambda}\\mathbf{M}_d^{-1} - \\mathbf{I}$", RED, "#fdeaea", aExt, 15, RED);
  ax.line([[0.39, 0.635], [0.433, 0.635]], { color: RED, lw: 2.3, alpha: aExt });
  ax.arrow([0.433, 0.635], [0, 0.145], RED, { lw: 2.3, ms: 11, alpha: aExt });
  ax.text(0.465, 0.635, "外力直接进电机！", { size: 15.5, color: RED, weight: "bold", va: "center", alpha: aExt });

  // OSC 信号流动动画点
  if (aOsc > 0.2) {
    const s1 = ((t - 12.5) * 0.42) % 1;
    const p1 = along([[0.10, 0.815], [0.70, 0.815]], s1);
    ax.dot(p1, { color: BLUE, ms: 9, alpha: aOsc });
  }
  if (aExt > 0.2) {
    const s2 = ((t - 19.0) * 0.5) % 1;
    const p2 = along([[0.10, 0.635], [0.433, 0.635], [0.433, 0.815], [0.70, 0.815]], s2);
    ax.dot(p2, { color: RED, ms: 9, alpha: aExt });
  }

  // 下排：串级双环
  ax.rect(0.01, 0.04, 0.77, 0.44, { fc: "#f9f5fe", ec: "#c8b2e8", lw: 1.6, alpha: aCas });
  ax.text(0.028, 0.455, "串级：外环虚拟滑块 + 内环柔顺弹簧", { size: 17, weight: "bold", color: PURPLE, va: "top", alpha: aCas });

  // 外环虚线分组
  ax.rect(0.025, 0.075, 0.365, 0.31, { fc: "#f0f7fe", ec: BLUE, lw: 1.5, ls: "--", alpha: aCas });
  ax.text(0.04, 0.365, "外环：软件里跑，不碰 $\\mathbf{\\Lambda}$", { size: 14.5, color: BLUE, weight: "bold", va: "top", alpha: aCas });
  box(ax, 0.04, 0.12, 0.135, 0.16, "力传感器\n$\\vec{F}_{\\text{ext}}$", PURPLE, "#ffffff", aCas, 15, PURPLE);
  ax.arrow([0.175, 0.20], [0.038, 0], BLUE, { lw: 2.0, ms: 11, alpha: aCas });
  box(ax, 0.213, 0.12, 0.16, 0.16, "虚拟滑块\n$m_{\\mathit{v}}$ 隐式积分", BLUE, "#ffffff", aCas, 15, BLUE);

  ax.arrow([0.39, 0.20], [0.068, 0], PURPLE, { lw: 2.2, ms: 11, alpha: aCas });
  ax.text(0.424, 0.265, "$\\vec{p}_{\\text{ref}}$", { size: 16, color: PURPLE, ha: "center", weight: "bold", alpha: aCas });

  // 内环
  box(ax, 0.458, 0.12, 0.148, 0.16, "弹簧 $\\mathbf{K}_{\\text{in}}$\n$+\\ \\mathbf{J}^\\top$", GREEN, "#eefaf0", aCas, 15, GREEN);
  ax.arrow([0.606, 0.20], [0.035, 0], GREEN, { lw: 2.0, ms: 11, alpha: aCas });
  box(ax, 0.641, 0.12, 0.12, 0.16, "真臂\n$\\mathbf{\\Lambda}(q)$", "#555555", "#ececec", aCas, 15);

  if (aCas > 0.2) {
    const s3 = ((t - 27.5) * 0.36) % 1;
    const p3 = along([[0.10, 0.20], [0.30, 0.20], [0.53, 0.20], [0.70, 0.20]], s3);
    ax.dot(p3, { color: s3 < 0.46 ? BLUE : GREEN, ms: 9, alpha: aCas });
  }

  // 右侧一句话对比卡
  ax.rect(0.80, 0.54, 0.19, 0.44, { fc: "#edf5fe", ec: BLUE, lw: 1.6, alpha: aSum });
  ax.text(0.895, 0.83, "OSC 靠什么？", { size: 16, ha: "center", color: BLUE, weight: "bold", alpha: aSum });
  ax.text(0.895, 0.72, "靠模型抵消", { size: 18, ha: "center", color: BLUE, weight: "bold", alpha: aSum });
  ax.text(0.895, 0.61, "算准 $\\mathbf{\\Lambda}(q)$\n直抵真惯量", { size: 14.5, ha: "center", color: "#333333", alpha: aSum });

  ax.rect(0.80, 0.04, 0.19, 0.44, { fc: "#f6effd", ec: PURPLE, lw: 1.6, alpha: aSum });
  ax.text(0.895, 0.33, "串级靠什么？", { size: 16, ha: "center", color: PURPLE, weight: "bold", alpha: aSum });
  ax.text(0.895, 0.22, "靠刚度压制", { size: 18, ha: "center", color: PURPLE, weight: "bold", alpha: aSum });
  ax.text(0.895, 0.11, "不求逆不挑模型\n外环稳内环跟", { size: 14.5, ha: "center", color: "#333333", alpha: aSum });

  // 开场小提示（在两条路线出现前不留白）
  if (t < 12.5) {
    ax.text(0.50, 0.52, "同一个目标：让末端表现成一块解耦的理想质量块", { size: 20, ha: "center", va: "center", color: "#222222", weight: "bold", alpha: a0 });
    ax.text(0.50, 0.41, "OSC 与串级导纳阻抗，走了两条截然不同的路线", { size: 17, ha: "center", va: "center", color: "#555555", alpha: a0 });
  }

  captions(fig, t, [
    [0.3, "同样想让末端像解耦的理想质量块，OSC 和串级导纳阻抗走了两条不同的路。"],
    [12.5, "OSC 是单环力矩控制，靠操作惯量抵消真实动力学；改轻手感时外力直接进电机。"],
    [27.5, "串级外环在软件里跑虚拟滑块，不碰真实惯量，内环靠弹簧和雅可比转置拉真臂。"],
    [41.5, "OSC 靠模型正面抵消，串级靠刚度压制；下面看它们在硬接触和奇异点上的区别。"],
  ]);
}

// ---------- 场景 2：碰硬面（力正反馈弹跳 vs 串级稳贴） ----------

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

export function cvo_contact(fig: Fig, t: number, _T: number, part: string) {
  header(fig, part, "碰硬面：力正反馈弹跳 vs 串级稳贴");

  const a0 = fade(t, 0.3);
  const aOsc = fade(t, 11.5);
  const aCas = fade(t, 28.0);

  const c = chart(fig, [0.065, 0.16, 0.455, 0.16], [0, T_C], [0, 32], "时间 (s)", "末端位置 (mm)", aOsc);
  c.line([[0, XW_C * 1000], [T_C, XW_C * 1000]], { color: "#888888", ls: "--", lw: 1.3, alpha: aOsc });
  c.text(T_C, XW_C * 1000 + 1.2, "硬墙 25 mm", { size: 13.5, color: "#666666", ha: "right", va: "bottom", alpha: aOsc });

  const rows: [ContactFrame[], string, Color, number, number, boolean][] = [
    [CONTACT_OSC, "惯量塑形 OSC（$m_d < \\Lambda$）", RED, 11.5, 14.5, false],
    [CONTACT_CAS, "串级（外环滑块 + 内环弹簧）", PURPLE, 28.0, 13.0, true],
  ];
  rows.forEach(([frames, label, color, start, dur, isCas], i) => {
    const show = i ? aCas : a0;
    if (show <= 0) return;
    const y0 = 0.62 - 0.215 * i;
    const ax = fig.panel([0.03, y0, 0.51, 0.18], [-0.015, 0.08], [-0.018, 0.022], false);
    const time = T_C * clamp((t - start) / dur, 0, 1);
    const k = Math.round(time / DT_C);
    const f = frames[k];
    const w = 0.012, half = w / 2;

    ax.rect(XW_C + half, -0.014, 0.008, 0.030, { fc: "#dddddd", ec: "#888888", lw: 1.2, hatch: true, alpha: show });
    ax.line([[XT_C, -0.014], [XT_C, 0.016]], { color: ORANGE, ls: "--", lw: 1.8, alpha: show });
    if (i === 0) {
      ax.text(XW_C + half + 0.004, 0.017, "硬墙", { size: 13.5, color: "#666666", ha: "center", va: "bottom", alpha: show });
      ax.text(XT_C, 0.017, "目标", { size: 13.5, color: ORANGE, ha: "center", va: "bottom", alpha: show });
    }
    if (isCas) {
      spring(ax, f.p, f.pr, 0, 0.0045, GREEN, show, 5);
      ax.rect(f.pr - half, -0.0075, w, 0.015, { fc: "#e8f1fa", ec: BLUE, lw: 1.8, ls: "--", alpha: 0.85 * show });
      ax.text(f.pr + half + 0.002, 0.011, "虚拟滑块", { size: 13, color: BLUE, va: "center", alpha: show });
    }
    ax.rect(f.p - half, -0.0075, w, 0.015, { fc: "#d4d4d4", ec: color, lw: 2.2, alpha: show });
    if (f.fw > 2) {
      const len = 0.002 + 0.0004 * Math.min(f.fw, 35);
      ax.arrow([f.p + half, 0.011], [-len, 0], RED, { lw: 2.4, ms: 10, alpha: show });
    }
    txt(fig, 0.04, y0 + 0.168, label, 16, show, color, { weight: "bold" });
    if (t > start) {
      c.line(frames.slice(0, k + 1).map((s) => [s.t, s.p * 1000]), { color, lw: 2.4, alpha: show });
    }
  });

  // 右栏：大字号、精炼
  txt(fig, 0.565, 0.81, "同一工况：3 kg 真臂 → 0.75 kg 轻手感", 17.5, a0, "k", { weight: "bold" });
  txt(fig, 0.575, 0.755, "200 Hz 总线（15 ms 延迟）+ 硬桌面", 16, a0, "#444444");

  txt(fig, 0.565, 0.665, "为什么 OSC 会弹跳？", 18, aOsc, RED, { weight: "bold" });
  boxed(fig, 0.575, 0.59, "$(\\mathbf{\\Lambda}\\mathbf{M}_d^{-1} - \\mathbf{I})\\vec{F}_{\\text{ext}} = +3\\,\\vec{F}_{\\text{ext}}$", 17.5, RED, aOsc);
  txt(fig, 0.575, 0.515, "力正反馈：墙往回推，电机顺着加 3 倍", 16, aOsc, RED, { weight: "bold" });
  txt(fig, 0.575, 0.465, "一遇总线延迟，碰上硬面就反复弹跳", 16, aOsc, "#333333");

  txt(fig, 0.565, 0.37, "为什么串级能稳贴？", 18, aCas, PURPLE, { weight: "bold" });
  txt(fig, 0.575, 0.31, "外力只推软件虚拟滑块，不直通电机", 16, aCas, BLUE, { weight: "bold" });
  txt(fig, 0.575, 0.258, "内环弹簧与硬墙串联，把撞击变软", 16, aCas, GREEN, { weight: "bold" });
  txt(fig, 0.575, 0.205, "无力正反馈，碰上去稳稳贴住", 16, aCas, "#333333");

  captions(fig, t, [
    [0.3, "同样把 3 kg 真臂塑成 0.75 kg 轻手感，带上 200 Hz 常见的 15 ms 延迟去压硬桌面。"],
    [11.5, "惯量塑形 OSC 产生 +3 倍力正反馈：墙往回顶电机顺着推，加延迟立刻反复弹跳。"],
    [28.0, "串级外力只推虚拟滑块、不直通电机，内环弹簧又和硬墙串联，稳稳贴住硬面。"],
  ]);
}

// ---------- 场景 3：接近奇异点（Λ 求逆暴涨 vs Jᵀ 有界） ----------

const SING_N = 110;
const SING = linspace(60, 5, SING_N + 1).map((deg2) => {
  const q: Vec = [0.5, rad(deg2)], J = jac2(q), M = mass2(q);
  const A = matmul(matmul(J, inv2(M)), transpose(J));
  const tr = A[0][0] + A[1][1], det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
  const disc = Math.sqrt(Math.max(0, tr * tr - 4 * det));
  return { deg2, q, lamMax: 1 / Math.max(1e-6, (tr - disc) / 2) };
});

export function cvo_singular(fig: Fig, t: number, _T: number, part: string) {
  header(fig, part, "接近奇异点：求逆暴涨 vs $\\mathbf{J}^\\top$ 有界");

  const a0 = fade(t, 0.3);
  const aGrow = fade(t, 11.5);
  const aCas = fade(t, 26.0);

  const prog = clamp((t - 6.0) / 18.0, 0, 1);
  const idx = Math.round(prog * SING_N);
  const cur = SING[idx];

  const ax = fig.panel([0.03, 0.43, 0.49, 0.36], [-0.25, 2.05], [-0.15, 1.50], true);
  drawArm2(ax, cur.q, a0, true, prog > 0.78 ? RED : BLUE);
  txt(fig, 0.04, 0.818, `肘关节 $q_2 = ${fmt(cur.deg2, 0)}^\\circ$（手臂正在伸直）`, 16.5, a0, prog > 0.78 ? RED : "#222222", { weight: "bold" });

  // 只画 λ_max(Λ) 单条红线，纵轴物理量清晰统一
  const c = chart(fig, [0.075, 0.16, 0.445, 0.24], [60, 5], [0, 95], "肘角 $q_2$ (deg)", "$\\lambda_{\\max}(\\mathbf{\\Lambda})$ (kg)", a0);
  c.line(SING.slice(0, idx + 1).map((s) => [s.deg2, Math.min(93, s.lamMax)]), { color: RED, lw: 2.8, alpha: a0 });
  c.dot([cur.deg2, Math.min(93, cur.lamMax)], { color: RED, ms: 7, alpha: a0 });
  c.text(cur.deg2 + 3, Math.min(86, cur.lamMax + 6), `${fmt(cur.lamMax, 1)} kg`, { size: 15, color: RED, weight: "bold", ha: "right", alpha: a0 });

  // 右栏
  txt(fig, 0.565, 0.81, "OSC 必须对移动度矩阵求逆", 18, a0, BLUE, { weight: "bold" });
  boxed(fig, 0.575, 0.73, "$\\mathbf{\\Lambda}(q) = (\\mathbf{J}\\mathbf{M}^{-1}\\mathbf{J}^\\top)^{-1}$", 19, RED, a0);

  txt(fig, 0.565, 0.635, "手臂伸直时，逆矩阵暴涨", 18, aGrow, RED, { weight: "bold" });
  txt(fig, 0.575, 0.575, "$\\lambda_{\\max}(\\mathbf{\\Lambda})$：1.6 kg $\\longrightarrow$ 88.5 kg", 17, aGrow, RED, { weight: "bold" });
  txt(fig, 0.575, 0.52, "传感器噪声与小误差被几十倍放大", 16, aGrow, "#333333");

  txt(fig, 0.565, 0.41, "串级为什么不怕奇异？", 18, aCas, PURPLE, { weight: "bold" });
  boxed(fig, 0.575, 0.335, "$\\vec{\\tau} = \\mathbf{J}^\\top\\vec{F}_{\\text{in}}$", 19, GREEN, aCas);
  txt(fig, 0.575, 0.26, "全程只用 $\\mathbf{J}^\\top$，从不对雅可比求逆", 16.5, aCas, GREEN, { weight: "bold" });
  txt(fig, 0.575, 0.205, "手臂完全伸直，关节力矩依然有界平稳", 16, aCas, "#333333");

  captions(fig, t, [
    [0.3, "手臂接近伸直时，OSC 计算操作空间惯量必须对移动度矩阵求逆。"],
    [11.5, "肘角从 60° 伸到 5°，Λ 最大特征值从 1.6 kg 飙到 88.5 kg，噪声被成倍放大。"],
    [26.0, "串级全程只用雅可比转置，从不求逆，伸直了关节力矩依然平稳有界。"],
  ]);
}

// ---------- 场景 4：OSC 更强的两件事（突发冲击带宽 + 冗余零空间） ----------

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

export function cvo_osc_wins(fig: Fig, t: number, _T: number, part: string) {
  header(fig, part, "硬件达标时，OSC 更强的两件事");

  const a0 = fade(t, 0.3);
  const aBw = fade(t, 10.0);
  const aNull = fade(t, 28.0);

  // 左上：15 ms 突发冲击速度响应
  const uImp = clamp((t - 10.5) / 11.0, 0, 1);
  const kImp = Math.max(1, Math.round(uImp * (IMP_OSC.length - 1)));
  const c = chart(fig, [0.075, 0.495, 0.445, 0.27], [0, 100], [0, 225], "时间 (ms)", "退让速度 (mm/s)", aBw);
  c.rect(10, 0, 15, 225, { fc: "#fff2cc", ec: "none", alpha: 0.7 * aBw });
  c.text(17.5, 214, "15 ms 撞击", { size: 13.5, color: ORANGE, ha: "center", va: "top", weight: "bold", alpha: aBw });
  c.line(IMP_OSC.slice(0, kImp + 1), { color: BLUE, lw: 2.8, alpha: aBw });
  c.line(IMP_CAS.slice(0, kImp + 1), { color: PURPLE, lw: 2.5, ls: "--", alpha: aBw });
  c.text(98, 175, "1 kHz 理想 OSC（立刻让开）", { size: 13.5, color: BLUE, ha: "right", weight: "bold", alpha: aBw });
  c.text(98, 92, "串级（前 15 ms 偏硬）", { size: 13.5, color: PURPLE, ha: "right", alpha: aBw });
  txt(fig, 0.04, 0.822, "① 突发撞击：单环直驱响应更快", 16.5, aBw, BLUE, { weight: "bold" });

  // 左下：冗余零空间自运动
  const axN = fig.panel([0.04, 0.16, 0.48, 0.28], [-0.25, 1.55], [-0.25, 0.85], true);
  if (aNull > 0) {
    const phase = 0.5 - 0.5 * Math.cos((t - 28.0) * 1.4);
    const qi = NULL_MOT[Math.min(NULL_MOT.length - 1, Math.round(phase * (NULL_MOT.length - 1)))];
    drawBase(axN, 0.85 * aNull);
    drawChain(axN, L3, NULL_MOT[0], { color: GRAY, alpha: 0.30 * aNull });
    drawChain(axN, L3, qi, { color: BLUE, alpha: aNull });
    txt(fig, 0.04, 0.445, "② 冗余臂：末端不动，肘部自由避障", 16.5, aNull, GREEN, { weight: "bold" });
  }

  // 右栏
  txt(fig, 0.565, 0.81, "① 动态带宽更高", 18, aBw, BLUE, { weight: "bold" });
  txt(fig, 0.575, 0.752, "单环直驱无滤波滞后，高频撞击更通透", 16, aBw, "#333333");
  txt(fig, 0.575, 0.70, "串级受 20 Hz 力滤波与双环串联限制", 16, aBw, "#444444");
  txt(fig, 0.575, 0.648, "前 10–20 ms 瞬态手感略偏硬", 16, aBw, PURPLE);

  txt(fig, 0.565, 0.525, "② 原生力矩零空间投影", 18, aNull, GREEN, { weight: "bold" });
  boxed(fig, 0.575, 0.45, "$\\vec{\\tau} = \\vec{\\tau}_{\\text{OSC}} + \\mathbf{N}^\\top\\vec{\\tau}_0$", 18.5, BLUE, aNull);
  txt(fig, 0.575, 0.372, "衔接上一节「力矩零空间」", 16, aNull, GREEN, { weight: "bold" });
  txt(fig, 0.575, 0.32, "手握 $\\mathbf{\\Lambda}(q)$，顺手算出动力学投影", 16, aNull, "#333333");
  txt(fig, 0.575, 0.245, "串级不算 $\\mathbf{\\Lambda}$，本身没有这种投影", 16, aNull, PURPLE);
  txt(fig, 0.575, 0.195, "不过六轴非冗余臂本来也用不上", 16, aNull, "#555555");

  // 开场引导文字（0.3–10 s 画面不空）
  if (t < 10.0) {
    txt(fig, 0.565, 0.81, "硬件条件够好时，OSC 有两大优势", 18.5, a0, BLUE, { weight: "bold" });
    txt(fig, 0.575, 0.73, "1. 突发撞击下的超高动态带宽", 16.5, a0, "#333333");
    txt(fig, 0.575, 0.66, "2. 冗余臂原生的力矩零空间投影", 16.5, a0, "#333333");
  }

  captions(fig, t, [
    [0.3, "串级并不是全面碾压：在硬件达标时，OSC 有两件事明显更强。"],
    [10.0, "第一是动态带宽：面对 15 ms 突发撞击，理想 OSC 立刻让开，串级前十几毫秒偏硬。"],
    [28.0, "第二是冗余零空间：OSC 天然接上力矩零空间投影；串级没有它，但六轴臂用不上。"],
  ]);
}

// ---------- 场景 5：六维对照表 + 硬件选型 ----------

const TABLE_ROWS: [string, string, string, Color, Color][] = [
  ["解耦靠什么", "算 $\\mathbf{\\Lambda}(q)$ 正面抵消耦合", "虚拟滑块解耦 + 高刚度压制", "#333333", "#333333"],
  ["碰硬面", "$m_d < \\Lambda$ 力正反馈，带延迟易弹", "外力进隐式积分，天然稳贴", RED, GREEN],
  ["奇异附近", "求逆暴涨，放大噪声与误差", "只用 $\\mathbf{J}^\\top$ 不求逆，始终有界", RED, GREEN],
  ["模型与摩擦", "依赖精确动力学与扭矩传感", "不挑模型，刚度抵抗静摩擦", RED, GREEN],
  ["动态带宽", "更强：单环无滞后，撞击通透", "低中频好，前 15 ms 略偏硬", BLUE, ORANGE],
  ["冗余零空间", "更强：原生 $\\mathbf{N}^\\top$ 力矩投影", "无此投影（六轴臂无损失）", BLUE, "#555555"],
];

export function cvo_choose(fig: Fig, t: number, _T: number, part: string) {
  header(fig, part, "没有绝对高低，按硬件前提选");

  const aTab = fade(t, 0.3);
  const aOsc = fade(t, 13.0);
  const aCas = fade(t, 27.5);

  const ax = fig.panel([0.03, 0.16, 0.94, 0.67], [0, 1], [0, 1], false);

  // 表头
  const c1 = 0.01, w1 = 0.155;
  const c2 = c1 + w1, w2 = 0.41;
  const c3 = c2 + w2, w3 = 0.415;
  const rowH = 0.092, topY = 0.90;

  ax.rect(c1, topY, w1 + w2 + w3, 0.085, { fc: "#f1f4f8", ec: "#c5cdd8", lw: 1.4, alpha: aTab });
  ax.text(c1 + w1 / 2, topY + 0.042, "维度", { size: 16.5, ha: "center", va: "center", weight: "bold", color: "#222222", alpha: aTab });
  ax.text(c2 + w2 / 2, topY + 0.042, "OSC（操作空间力矩控制）", { size: 16.5, ha: "center", va: "center", weight: "bold", color: BLUE, alpha: aTab });
  ax.text(c3 + w3 / 2, topY + 0.042, "串级（外环导纳 + 内环阻抗）", { size: 16.5, ha: "center", va: "center", weight: "bold", color: PURPLE, alpha: aTab });

  TABLE_ROWS.forEach(([dim, oscText, casText, oscCol, casCol], i) => {
    const aRow = fade(t, 0.8 + i * 1.4, 0.5);
    const y = topY - (i + 1) * rowH;
    ax.rect(c1, y, w1 + w2 + w3, rowH, { fc: i % 2 === 0 ? "#ffffff" : "#f9fafc", ec: "#dce1e8", lw: 1.0, alpha: aRow });
    ax.line([[c2, y], [c2, y + rowH]], { color: "#dce1e8", lw: 1.0, alpha: aRow });
    ax.line([[c3, y], [c3, y + rowH]], { color: "#dce1e8", lw: 1.0, alpha: aRow });
    ax.text(c1 + w1 / 2, y + rowH / 2, dim, { size: 15.5, ha: "center", va: "center", weight: "bold", color: "#222222", alpha: aRow });
    ax.text(c2 + 0.018, y + rowH / 2, oscText, { size: 15.5, va: "center", color: oscCol, alpha: aRow });
    ax.text(c3 + 0.018, y + rowH / 2, casText, { size: 15.5, va: "center", color: casCol, alpha: aRow });
  });

  // 底部两条选型卡（并排双卡，大字号清晰）
  ax.rect(0.01, 0.02, 0.48, 0.295, { fc: "#edf5fe", ec: BLUE, lw: 1.8, alpha: aOsc });
  ax.text(0.03, 0.295, "选 OSC 的硬件前提", { size: 16.5, color: BLUE, weight: "bold", va: "top", alpha: aOsc });
  ax.text(0.03, 0.195, "• 1 kHz 高频力矩环 + 关节扭矩传感器", { size: 15, color: "#222222", va: "center", alpha: aOsc });
  ax.text(0.03, 0.125, "• 低摩擦 + 精准动力学模型", { size: 15, color: "#222222", va: "center", alpha: aOsc });
  ax.text(0.03, 0.055, "→ 换取最高动态带宽与冗余零空间", { size: 15, color: BLUE, weight: "bold", va: "center", alpha: aOsc });

  ax.rect(0.51, 0.02, 0.48, 0.295, { fc: "#f6effd", ec: PURPLE, lw: 1.8, alpha: aCas });
  ax.text(0.53, 0.295, "选串级的硬件前提", { size: 16.5, color: PURPLE, weight: "bold", va: "top", alpha: aCas });
  ax.text(0.53, 0.195, "• 200 Hz 带延迟 + 减速器静摩擦大", { size: 15, color: "#222222", va: "center", alpha: aCas });
  ax.text(0.53, 0.125, "• 仅腕部装 F/T 传感器、模型一般", { size: 15, color: "#222222", va: "center", alpha: aCas });
  ax.text(0.53, 0.055, "→ 工业 / 协作臂上最稳妥的工程主力", { size: 15, color: PURPLE, weight: "bold", va: "center", alpha: aCas });

  captions(fig, t, [
    [0.3, "六条维度放一起看：没有绝对的谁更高级，只是为不同硬件前提设计的方案。"],
    [13.0, "千赫兹力矩环、关节扭矩传感、低摩擦且模型精准，用 OSC 换高带宽和零空间。"],
    [27.5, "两百赫兹带延迟、减速器摩擦大、仅腕部有力传感器，串级就是稳妥主力。"],
  ]);
}
