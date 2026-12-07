// 节点「力矩零空间」（水平直线匀加速运动，直接画恒定目标加速度 vs 实际加速度）：
// 1) 目标与反例：水平直线匀加速 a_des = (-0.26, 0) 恒定不变；对比直接加 τ₀ 和只用 Jᵀ 几何投影时，末端加速度箭头与直线轨迹如何失控
// 2) 推导与验证：算出多余加速度 a_err = J M⁻¹ τ₀，减去 Jᵀ Λ a_err 得动力学一致零空间投影 Nᵀ = I - Jᵀ J̄ᵀ，验证加速度误差 0.00、严走直线
// 3) 位置偏好转力矩偏好：边走直线边用关节虚拟弹簧 + 阻尼抬肘，对比无阻尼晃动与加阻尼平稳收敛，全程无需逆解
import { BLUE, boxed, captions, chart, fmt, GRAY, GREEN, header, ORANGE, PURPLE, RED, torqueArc, txt } from "@/engine/draw";
import type { Fig, Panel, Vec } from "@/engine/fig";
import { add, clamp, ease, fade, inv2, last, matmul, matvec, mul, norm, sub, transpose } from "@/engine/math";
import type { Mat } from "@/engine/math";
import { drawBase, drawChain, fkN, jacN, L3 } from "@/models/planar";

// ---------- 3-DOF 平面机械臂自由空间动力学（水平向左匀加速直线运动，目标加速度全程恒定） ----------

const MASS = [2.0, 1.0, 0.3];
const Q0: Vec = [0.35, 1.05, -1.15];
const Q_REST: Vec = [1.25, -0.35, 0.15];
const P0: Vec = last(fkN(L3, Q0));          // ≈ [1.289, 0.977]
const A_DES: Vec = [-0.26, 0.0];            // 全程恒定的水平向左期望末端加速度 (m/s²)
const T_LINE = 2.4;                         // 2.4 s 走过 0.5 * 0.26 * 2.4² ≈ 0.75 m 水平直线
const P_END: Vec = add(P0, mul(A_DES, 0.5 * T_LINE * T_LINE));
const KQ = 3.2;
const DQ = 1.3;

/** 计算 3-DOF 质点连杆惯量矩阵 M(q)（对称正定 3×3） */
function massMatrix(q: Vec): Mat {
  const M: Mat = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let k = 0; k < 3; k++) {
    const Lsub = L3.slice(0, k + 1);
    const Jk = jacN(Lsub, q.slice(0, k + 1));
    const mk = MASS[k];
    for (let i = 0; i <= k; i++) {
      for (let j = 0; j <= k; j++) {
        M[i][j] += mk * (Jk[0][i] * Jk[0][j] + Jk[1][i] * Jk[1][j]);
      }
    }
  }
  return M;
}

/** 3×3 矩阵求逆 */
function inv3(A: Mat): Mat {
  const [[a, b, c], [d, e, f], [g, h, i]] = A;
  const c00 = e * i - f * h, c01 = -(d * i - f * g), c02 = d * h - e * g;
  const c10 = -(b * i - c * h), c11 = a * i - c * g, c12 = -(a * h - b * g);
  const c20 = b * f - c * e, c21 = -(a * f - c * d), c22 = a * e - b * d;
  const det = a * c00 + b * c01 + c * c02;
  return [
    [c00 / det, c10 / det, c20 / det],
    [c01 / det, c11 / det, c21 / det],
    [c02 / det, c12 / det, c22 / det],
  ];
}

/** 科氏 / 离心项 b(q, q̇) = C(q, q̇) q̇ */
function bias(q: Vec, qd: Vec): Vec {
  const eps = 1e-6;
  const dM: Mat[] = [0, 1, 2].map((k) => {
    const qp = q.slice(), qm = q.slice();
    qp[k] += eps; qm[k] -= eps;
    const Mp = massMatrix(qp), Mm = massMatrix(qm);
    return Mp.map((r, i) => r.map((v, j) => (v - Mm[i][j]) / (2 * eps)));
  });
  const out = [0, 0, 0];
  for (let i = 0; i < 3; i++) {
    let s = 0;
    for (let j = 0; j < 3; j++) {
      for (let k = 0; k < 3; k++) {
        s += 0.5 * (dM[k][i][j] + dM[j][i][k] - dM[i][j][k]) * qd[j] * qd[k];
      }
    }
    out[i] = s;
  }
  return out;
}

/** 计算 J̇(q, q̇) q̇（2×1 向量） */
function jdotQd(q: Vec, qd: Vec): Vec {
  let th = 0, w = 0, ax = 0, ay = 0;
  for (let k = 0; k < 3; k++) {
    th += q[k];
    w += qd[k];
    ax -= L3[k] * Math.cos(th) * w * w;
    ay -= L3[k] * Math.sin(th) * w * w;
  }
  return [ax, ay];
}

/** 四种策略：none 仅主任务 / raw 直接加 τ₀ / kin 几何(静力学 Jᵀ)投影 / dyn 动力学一致零空间投影 */
function project(mode: "none" | "raw" | "kin" | "dyn", q: Vec, tau0: Vec): Vec {
  if (mode === "none") return [0, 0, 0];
  if (mode === "raw") return tau0;
  const J = jacN(L3, q), JT = transpose(J);
  if (mode === "kin") {
    const JJTinv = inv2(matmul(J, JT));
    return sub(tau0, matvec(JT, matvec(JJTinv, matvec(J, tau0))));
  }
  const Minv = inv3(massMatrix(q));
  const Lam = inv2(matmul(matmul(J, Minv), JT));
  const aErr = matvec(J, matvec(Minv, tau0));
  return sub(tau0, matvec(JT, matvec(Lam, aErr)));
}

interface SimFrame { t: number; q: Vec; pTip: Vec; aTip: Vec; aErr: number; pErr: number; elbowY: number; tau: Vec }

/**
 * 自由空间精确多体动力学仿真（RK4）：
 * - 主任务 OSC 纯前馈精确实现恒定直线加速度 A_DES：τ_task = Jᵀ Λ (a_des - J̇q̇) + b
 * - 真实末端加速度严格为：p̈ = a_des + J M⁻¹ τ_add
 * - 因此在 dyn 投影下，无需任何反馈即可严格保证 p̈ ≡ a_des、直线偏离 0.0 mm
 */
function runLineSim(mode: "none" | "raw" | "kin" | "dyn", withDamping: boolean, T: number): SimFrame[] {
  const dt = 0.01, substeps = 5, h = dt / substeps;
  let q = Q0.slice(), qd = [0, 0, 0];

  const evalDyn = (qs: Vec, qds: Vec): { qdd: Vec; aTip: Vec; tau: Vec } => {
    const J = jacN(L3, qs), JT = transpose(J);
    const M = massMatrix(qs), Minv = inv3(M);
    const Lam = inv2(matmul(matmul(J, Minv), JT));
    const b = bias(qs, qds), jdq = jdotQd(qs, qds);
    const tauTask = add(matvec(JT, matvec(Lam, sub(A_DES, jdq))), b);
    const tau0 = sub(mul(sub(Q_REST, qs), KQ), mul(qds, withDamping ? DQ : 0));
    const tauAdd = project(mode, qs, tau0);
    const tau = add(tauTask, tauAdd);
    const qdd = matvec(Minv, sub(tau, b));
    const aTip = add(matvec(J, qdd), jdq);
    return { qdd, aTip, tau };
  };

  const out: SimFrame[] = [];
  const N = Math.round(T / dt);
  for (let n = 0; n <= N; n++) {
    const t = n * dt;
    const { aTip, tau } = evalDyn(q, qd);
    const pts = fkN(L3, q), pTip = last(pts);
    const pRef = add(P0, mul(A_DES, 0.5 * t * t));
    out.push({
      t, q: q.slice(), pTip, aTip,
      aErr: norm(sub(aTip, A_DES)),
      pErr: norm(sub(pTip, pRef)) * 1000,
      elbowY: pts[1][1] * 100,
      tau,
    });
    if (n === N) break;
    for (let s = 0; s < substeps; s++) {
      const a1 = evalDyn(q, qd).qdd;
      const q2 = add(q, mul(qd, 0.5 * h)), qd2 = add(qd, mul(a1, 0.5 * h));
      const a2 = evalDyn(q2, qd2).qdd;
      const q3 = add(q, mul(qd2, 0.5 * h)), qd3 = add(qd, mul(a2, 0.5 * h));
      const a3 = evalDyn(q3, qd3).qdd;
      const q4 = add(q, mul(qd3, h)), qd4 = add(qd, mul(a3, h));
      const a4 = evalDyn(q4, qd4).qdd;
      q = add(q, mul(add(add(qd, mul(qd2, 2)), add(mul(qd3, 2), qd4)), h / 6));
      qd = add(qd, mul(add(add(a1, mul(a2, 2)), add(mul(a3, 2), a4)), h / 6));
    }
  }
  return out;
}

const SIM_BASE = runLineSim("none", false, T_LINE);
const SIM_RAW = runLineSim("raw", true, 0.30);
const SIM_KIN = runLineSim("kin", true, 0.70);
const SIM_DYN0 = runLineSim("dyn", false, T_LINE);
const SIM_DYN = runLineSim("dyn", true, T_LINE);

// Q0 处即时量（用于第 2 节静态矢量抵消示意图）
const J0 = jacN(L3, Q0);
const MINV0 = inv3(massMatrix(Q0));
const TAU0_INIT = mul(sub(Q_REST, Q0), KQ);
const A_ERR_INIT = matvec(J0, matvec(MINV0, TAU0_INIT)); // ≈ [5.99, 33.33] m/s²

/** 把真实物理加速度 (m/s²) 映射为方向严格准确、长度易读且不越界的箭头向量 (m) */
function accelVec(a: Vec): Vec {
  const mag = norm(a);
  if (mag < 1e-6) return [0, 0];
  // 期望加速度 0.26 m/s² → 0.34 m，极大异常加速度平滑限幅至 0.62 m
  const len = mag <= 0.40 ? mag * (0.34 / 0.26) : 0.523 + 0.11 * (1 - Math.exp(-(mag - 0.40) / 3.5));
  return mul(a, len / mag);
}

/** 画水平直线目标轨道（从 P0 到 P_END 的虚线） */
function drawTrack(ax: Panel, alpha: number, showLabel = true) {
  if (alpha <= 0) return;
  ax.line([P0, P_END], { color: "#8a94a6", lw: 2.0, ls: "--", alpha: 0.9 * alpha });
  ax.dot(P0, { color: "#8a94a6", ms: 4.5, alpha });
  ax.dot(P_END, { color: GREEN, ms: 5.5, alpha });
  if (showLabel) {
    ax.text((P0[0] + P_END[0]) * 0.5, P0[1] + 0.08, "目标直线轨道", {
      size: 13, color: "#667085", ha: "center", va: "bottom", alpha,
    });
  }
}

/** 根据要展示的构型与额外点计算留足边距的等比面板坐标范围，彻底避免裁剪 */
function fitBounds(qs: Vec[], extraPts: Vec[] = [], pad = 0.16): { xlim: [number, number]; ylim: [number, number] } {
  let xMin = -0.15, xMax = 0.15, yMin = -0.13, yMax = 0.15;
  for (const q of qs) {
    for (const [x, y] of fkN(L3, q)) {
      if (x < xMin) xMin = x;
      if (x > xMax) xMax = x;
      if (y < yMin) yMin = y;
      if (y > yMax) yMax = y;
    }
  }
  for (const [x, y] of extraPts) {
    if (x < xMin) xMin = x;
    if (x > xMax) xMax = x;
    if (y < yMin) yMin = y;
    if (y > yMax) yMax = y;
  }
  return { xlim: [xMin - pad, xMax + pad], ylim: [yMin - pad, yMax + pad] };
}

const BOUNDS_GOAL = fitBounds(
  [Q0, ...SIM_BASE.map((f) => f.q), ...SIM_RAW.map((f) => f.q), ...SIM_KIN.map((f) => f.q)],
  [[P0[0] + 0.45, P0[1] + 0.68], [P_END[0] - 0.42, P0[1] - 0.25]],
  0.15,
);
const BOUNDS_DERIVE = fitBounds(
  [Q0, ...SIM_DYN.map((f) => f.q)],
  [[P0[0] + 0.55, P0[1] + 0.62], [P_END[0] - 0.42, P0[1] - 0.25]],
  0.15,
);
const BOUNDS_POSTURE = fitBounds(
  [Q0, Q_REST, ...SIM_DYN0.map((f) => f.q), ...SIM_DYN.map((f) => f.q)],
  [[P_END[0] - 0.36, P0[1] + 0.10]],
  0.14,
);

function sampleSim(sim: SimFrame[], u: number): { frame: SimFrame; idx: number } {
  const idx = Math.min(sim.length - 1, Math.round(clamp(u, 0, 1) * (sim.length - 1)));
  return { frame: sim[idx], idx };
}

// ---------- 场景 1：直线匀加速中，直接加 τ₀ 和只用 Jᵀ 投影为何破坏末端加速度 ----------

export function tns_goal(fig: Fig, t: number, _T: number, part: string) {
  header(fig, part, "直线匀加速中，保持末端加速度不变");

  const a0 = fade(t, 0.3);
  const aRaw = fade(t, 19.5);
  const aIO = fade(t, 32.0);
  const aKin = fade(t, 44.0);
  const aWhy = fade(t, 56.5);

  const ax = fig.panel([0.02, 0.33, 0.52, 0.47], BOUNDS_GOAL.xlim, BOUNDS_GOAL.ylim, true);
  drawBase(ax, 0.9 * a0);
  drawTrack(ax, a0, t < 19.5);
  const aDesVec = accelVec(A_DES);

  if (t < 19.5) {
    // 阶段一：纯主任务做水平向左匀加速直线运动，末端加速度绿箭头恒定不变，但肘部偏低
    const cycle = ((Math.max(0, t - 0.8)) % 6.2) / 5.4;
    const { frame, idx } = sampleSim(SIM_BASE, clamp(cycle, 0, 1));
    drawChain(ax, L3, frame.q, { color: "#222222", alpha: a0 });
    if (idx > 1) {
      ax.line(SIM_BASE.slice(0, idx + 1).map((f) => f.pTip), { color: GREEN, lw: 2.6, alpha: a0 });
    }
    // 恒定不变的末端加速度绿箭头
    ax.arrow(frame.pTip, aDesVec, GREEN, { lw: 3.4, ms: 13, alpha: a0 });
    ax.text(frame.pTip[0] + aDesVec[0] * 0.5, frame.pTip[1] - 0.14, "恒定 $\\vec{a}_{\\text{des}}$", {
      size: 14.5, color: GREEN, weight: "bold", ha: "center", va: "top", alpha: a0,
    });
    // 标注偏低的肘部，引出抬肘偏好
    const elbow = fkN(L3, frame.q)[1];
    ax.text(elbow[0] + 0.08, elbow[1] - 0.06, "想把肘部抬高", {
      size: 14, color: BLUE, weight: "bold", va: "top", alpha: a0,
    });
    txt(fig, 0.04, 0.818, "主任务：末端沿直线匀加速（$\\vec{a}_{\\text{des}}$ 恒定不变）", 16, a0, GREEN, { weight: "bold" });

    // 下方实时展示水平加速度恒为 -0.26 m/s²、竖直加速度恒为 0
    const c = chart(fig, [0.07, 0.16, 0.45, 0.13], [0, T_LINE], [-0.5, 0.5], "时间 (s)", "末端加速度 (m/s²)", a0);
    c.line([[0, 0], [T_LINE, 0]], { color: "#cccccc", lw: 1.0, alpha: a0 });
    if (idx > 1) {
      c.line(SIM_BASE.slice(0, idx + 1).map((f) => [f.t, f.aTip[0]]), { color: GREEN, lw: 2.5, alpha: a0 });
      c.line(SIM_BASE.slice(0, idx + 1).map((f) => [f.t, f.aTip[1]]), { color: BLUE, lw: 2.0, ls: "--", alpha: a0 });
    }
    c.text(T_LINE - 0.04, -0.34, "$a_x = -0.26$（恒定）", { size: 13.5, color: GREEN, ha: "right", weight: "bold", alpha: a0 });
    c.text(T_LINE - 0.04, 0.24, "$a_y = 0.00$（直线）", { size: 13.5, color: BLUE, ha: "right", alpha: a0 });
  } else if (t < 44.0) {
    // 阶段二：直接把抬肘偏好力矩 τ₀ 加上去，末端红加速度箭头瞬间冲向右上、轨道飞偏
    const u = clamp((t - 20.5) / 10.5, 0, 1);
    const { frame, idx } = sampleSim(SIM_RAW, u);
    const pts0 = fkN(L3, Q0);
    drawChain(ax, L3, Q0, { color: GRAY, alpha: 0.30 * aRaw });
    drawChain(ax, L3, frame.q, { color: "#222222", alpha: aRaw });
    if (idx > 1) {
      ax.line(SIM_RAW.slice(0, idx + 1).map((f) => f.pTip), { color: RED, lw: 2.8, alpha: aRaw });
    }
    if (t < 23.0) {
      torqueArc(ax, pts0[0], false, ORANGE, "$\\vec{\\tau}_0$", aRaw, [0.22, -0.16]);
    }
    // 目标恒定绿箭头 + 真实失控红箭头
    ax.arrow(frame.pTip, aDesVec, GREEN, { lw: 2.4, ms: 11, alpha: 0.65 * aRaw });
    ax.text(frame.pTip[0] + aDesVec[0] - 0.04, frame.pTip[1] - 0.04, "目标 $\\vec{a}_{\\text{des}}$", {
      size: 13.5, color: GREEN, ha: "right", va: "top", alpha: 0.9 * aRaw,
    });
    const av = accelVec(frame.aTip);
    ax.arrow(frame.pTip, av, RED, { lw: 3.6, ms: 14, alpha: aRaw });
    ax.text(P0[0] + 0.06, P0[1] + 0.56, `实际 $\\ddot{\\vec{p}}$（偏 ${fmt(frame.aErr, 1)} m/s²）`, {
      size: 14, color: RED, weight: "bold", ha: "center", va: "bottom", alpha: aRaw,
    });
    txt(fig, 0.04, 0.818, "直接加偏好力矩 $\\vec{\\tau}_0$：末端加速度瞬间冲飞", 16, aRaw, RED, { weight: "bold" });

    const c = chart(fig, [0.07, 0.16, 0.45, 0.13], [0, 0.30], [0, 36], "时间 (s)", "加速度误差 (m/s²)", aRaw);
    c.line(SIM_RAW.slice(0, idx + 1).map((f) => [f.t, f.aErr]), { color: RED, lw: 2.5, alpha: aRaw });
    const peakRaw = Math.max(...SIM_RAW.slice(0, idx + 1).map((f) => f.aErr));
    c.text(0.295, 30, `峰值误差 ${fmt(peakRaw, 1)} m/s²`, { size: 14, color: RED, ha: "right", weight: "bold", alpha: aRaw });
  } else {
    // 阶段三：只用 Jᵀ 的几何/静力学投影 (I - J⁺ J) τ₀，一动起来橙色加速度箭头歪着朝下、末端掉离直线
    const u = clamp((t - 45.0) / 11.0, 0, 1);
    const { frame, idx } = sampleSim(SIM_KIN, u);
    drawChain(ax, L3, Q0, { color: GRAY, alpha: 0.30 * aKin });
    drawChain(ax, L3, frame.q, { color: "#222222", alpha: aKin });
    if (idx > 1) {
      ax.line(SIM_KIN.slice(0, idx + 1).map((f) => f.pTip), { color: ORANGE, lw: 2.8, alpha: aKin });
    }
    ax.arrow(frame.pTip, aDesVec, GREEN, { lw: 2.4, ms: 11, alpha: 0.65 * aKin });
    ax.text(frame.pTip[0] + aDesVec[0] - 0.03, frame.pTip[1] + 0.05, "目标 $\\vec{a}_{\\text{des}}$", {
      size: 13.5, color: GREEN, ha: "right", va: "bottom", alpha: 0.9 * aKin,
    });
    const av = accelVec(frame.aTip);
    ax.arrow(frame.pTip, av, ORANGE, { lw: 3.6, ms: 14, alpha: aKin });
    ax.text(P0[0] + 0.02, P0[1] + 0.24, `实际 $\\ddot{\\vec{p}}$ 歪了（偏 ${fmt(frame.aErr, 1)} m/s²）`, {
      size: 14, color: ORANGE, weight: "bold", ha: "center", va: "bottom", alpha: aKin,
    });
    txt(fig, 0.04, 0.818, "只用 $\\mathbf{J}^\\top$ 几何投影：加速度歪斜，直线掉偏", 16, aKin, ORANGE, { weight: "bold" });

    const c = chart(fig, [0.07, 0.16, 0.45, 0.13], [0, 0.70], [0, 4.4], "时间 (s)", "加速度误差 (m/s²)", aKin);
    c.line(SIM_KIN.slice(0, idx + 1).map((f) => [f.t, f.aErr]), { color: ORANGE, lw: 2.5, alpha: aKin });
    const peakKin = Math.max(...SIM_KIN.slice(0, idx + 1).map((f) => f.aErr));
    c.text(0.69, 3.7, `峰值误差 ${fmt(peakKin, 1)} m/s²`, { size: 14, color: ORANGE, ha: "right", weight: "bold", alpha: aKin });
  }

  // 右栏：目标 → 输入输出 → 为什么只用 Jᵀ 静力学投影在运动中会失败
  txt(fig, 0.565, 0.81, "这一瞬间的目标", 18, a0, "k", { weight: "bold" });
  txt(fig, 0.575, 0.752, "保持末端加速度 $\\vec{a}_{\\text{des}}$ 完全不变", 16.5, a0, GREEN, { weight: "bold" });
  txt(fig, 0.575, 0.702, "只按偏好重新分配各关节力矩（抬肘）", 16.5, a0, "#333333");

  txt(fig, 0.565, 0.625, "我们要的投影工具", 18, aIO, BLUE, { weight: "bold" });
  boxed(fig, 0.575, 0.555, "输入 $\\vec{\\tau}_0$  $\\longrightarrow$  输出 $\\vec{\\tau}_{\\text{null}}$", 17.5, BLUE, aIO);
  txt(fig, 0.575, 0.49, "条件：附加末端加速度 $\\Delta\\ddot{\\vec{p}} = \\vec{0}$", 16, aIO, "#333333");
  txt(fig, 0.575, 0.44, "且在所有合法力矩中离 $\\vec{\\tau}_0$ 最近", 16, aIO, "#333333");

  txt(fig, 0.565, 0.355, "为什么只用 $\\mathbf{J}^\\top$（几何投影）不行？", 17.5, aWhy, ORANGE, { weight: "bold" });
  boxed(fig, 0.575, 0.285, "$\\Delta\\ddot{\\vec{p}} = \\mathbf{J}\\,\\mathbf{M}^{-1}\\,\\vec{\\tau}_{\\text{add}}$", 18.5, RED, aWhy);
  txt(fig, 0.575, 0.22, "静力学 $\\vec{\\tau} = \\mathbf{J}^\\top\\vec{F}$ 只在静止时成立", 16, aWhy, "#333333");
  txt(fig, 0.575, 0.17, "动起来必须经 $\\mathbf{M}^{-1}$，漏掉质量就会偏", 16, aWhy, ORANGE, { weight: "bold" });

  captions(fig, t, [
    [0.3, "末端沿水平直线匀加速，目标加速度恒定不变；我们想抬高肘部，但不能改变它。"],
    [19.5, "直接加上抬肘偏好力矩，红加速度箭头瞬间朝右上暴冲，末端立刻甩离直线。"],
    [32.0, "我们需要把偏好力矩投影成：对末端零额外加速度、且离偏好最近的力矩增量。"],
    [44.0, "只用 Jᵀ 做静力学几何投影还是不行：一动起来橙色加速度就朝下歪，末端掉离直线。"],
    [56.5, "静力学只在静止时成立；运动时力矩先乘惯量逆才变加速度，忽略质量就会漏给末端。"],
  ]);
}

// ---------- 场景 2：两步推导出动力学一致零空间投影 + 直线匀加速验证 ----------

export function tns_derive(fig: Fig, t: number, _T: number, part: string) {
  header(fig, part, "把多余的末端加速度精准减掉");

  const a0 = fade(t, 0.3);
  const aRed = fade(t, 5.0);
  const aSub = fade(t, 14.5);
  const aProj = fade(t, 28.5);
  const aSim = fade(t, 42.5);

  const ax = fig.panel([0.02, 0.33, 0.52, 0.47], BOUNDS_DERIVE.xlim, BOUNDS_DERIVE.ylim, true);
  drawBase(ax, 0.9 * a0);
  drawTrack(ax, a0, t >= 42.5);
  const aDesVec = accelVec(A_DES);

  if (t < 42.5) {
    // 静态分解：在目标绿箭头旁画出多余加速度（红）与精准抵消加速度（绿）首尾相消
    drawChain(ax, L3, Q0, { color: "#222222", alpha: a0 });
    ax.arrow(P0, aDesVec, GREEN, { lw: 2.6, ms: 11, alpha: 0.75 * a0 });
    ax.text(P0[0] + aDesVec[0] - 0.03, P0[1] - 0.08, "原目标 $\\vec{a}_{\\text{des}}$", {
      size: 13.5, color: GREEN, ha: "right", va: "top", alpha: 0.9 * a0,
    });

    const dir = mul(A_ERR_INIT, 0.52 / norm(A_ERR_INIT));
    const perp: Vec = [-dir[1] * 0.14, dir[0] * 0.14];
    const growR = ease((t - 5.0) / 1.4);
    if (aRed > 0) {
      const tipR = add(P0, mul(dir, growR));
      ax.arrow(P0, mul(dir, growR), RED, { lw: 3.4, ms: 13, alpha: aRed });
      ax.text(tipR[0] + 0.05, tipR[1] + 0.04, "多余 $\\vec{a}_{\\text{err}} = \\mathbf{J}\\mathbf{M}^{-1}\\vec{\\tau}_0$", {
        size: 14, color: RED, weight: "bold", ha: "center", va: "bottom", alpha: aRed,
      });
    }
    const growG = ease((t - 15.5) / 1.4);
    if (aSub > 0) {
      const startG = add(add(P0, dir), perp);
      ax.arrow(startG, mul(dir, -growG), GREEN, { lw: 3.4, ms: 13, alpha: aSub });
      ax.text(P0[0] - 0.08, P0[1] + 0.24, "抵消项 $-\\vec{a}_{\\text{err}}$", {
        size: 14, color: GREEN, weight: "bold", ha: "right", va: "bottom", alpha: aSub,
      });
    }
    if (aProj > 0) {
      ax.text(P0[0] + 0.06, P0[1] - 0.15, "相消后严格保持 $\\vec{a}_{\\text{des}}$", {
        size: 14.5, color: BLUE, weight: "bold", va: "top", alpha: aProj,
      });
    }
    txt(fig, 0.04, 0.818, "先把 $\\vec{\\tau}_0$ 惹出的多余末端加速度精准减掉", 16, a0, BLUE, { weight: "bold" });
  } else {
    // 动态验证：同一偏好力矩经 Nᵀ 投影后，一边沿水平直线匀加速、一边顺畅抬高肘部
    const u = clamp((t - 43.0) / 11.5, 0, 1);
    const { frame, idx } = sampleSim(SIM_DYN, u);
    drawChain(ax, L3, Q0, { color: GRAY, alpha: 0.28 * aSim });
    drawChain(ax, L3, frame.q, { color: BLUE, alpha: aSim });
    if (idx > 1) {
      ax.line(SIM_DYN.slice(0, idx + 1).map((f) => f.pTip), { color: GREEN, lw: 2.8, alpha: aSim });
      const elbowTrail = SIM_DYN.slice(0, idx + 1).map((f) => fkN(L3, f.q)[1]);
      ax.line(elbowTrail, { color: PURPLE, lw: 2.4, ls: "--", alpha: aSim });
      const curElbow = last(elbowTrail);
      ax.text(curElbow[0] - 0.08, curElbow[1] - 0.08, "肘部抬高", {
        size: 14, color: PURPLE, ha: "right", va: "top", weight: "bold", alpha: aSim,
      });
    }
    ax.arrow(frame.pTip, accelVec(frame.aTip), GREEN, { lw: 3.6, ms: 14, alpha: aSim });
    ax.text(frame.pTip[0] + aDesVec[0] * 0.5, frame.pTip[1] - 0.14, "$\\ddot{\\vec{p}} \\equiv \\vec{a}_{\\text{des}}$（误差 0.00）", {
      size: 14, color: GREEN, weight: "bold", ha: "center", va: "top", alpha: aSim,
    });
    txt(fig, 0.04, 0.818, "动力学投影 $\\mathbf{N}^\\top\\vec{\\tau}_0$：肘部抬高，严走直线", 16, aSim, GREEN, { weight: "bold" });
  }

  // 下方加速度误差对比图：几何投影虚线（峰值 3.9 m/s²）vs 动力学投影（0.00 m/s²）
  const c = chart(fig, [0.07, 0.16, 0.45, 0.13], [0, 0.70], [0, 4.4], "时间 (s)", "加速度误差 (m/s²)", aSim);
  if (aSim > 0) {
    c.line(SIM_KIN.map((f) => [f.t, f.aErr]), { color: ORANGE, lw: 1.9, ls: "--", alpha: 0.85 * aSim });
    c.text(0.69, 3.7, "几何投影：峰值 3.9 m/s²", { size: 13.5, color: ORANGE, ha: "right", alpha: aSim });
    const u = clamp((t - 43.0) / 11.5, 0, 1);
    const maxT = 0.70 * u;
    const dynPts = SIM_DYN.filter((f) => f.t <= maxT + 1e-6).map((f) => [f.t, f.aErr] as Vec);
    if (dynPts.length > 1) c.line(dynPts, { color: GREEN, lw: 2.8, alpha: aSim });
    c.text(0.69, 0.75, "动力学投影：0.00 m/s²", { size: 14, color: GREEN, ha: "right", weight: "bold", alpha: aSim });
  }

  // 右栏：两步公式推导 + 性质
  txt(fig, 0.565, 0.81, "① 算它推出的多余末端加速度", 17.5, a0, RED, { weight: "bold" });
  txt(fig, 0.575, 0.75, "$\\vec{a}_{\\text{err}} = \\mathbf{J}\\,\\mathbf{M}^{-1}\\,\\vec{\\tau}_0$", 18.5, aRed, RED);

  txt(fig, 0.565, 0.665, "② 减去刚好抵消它的关节力矩", 17.5, aSub, GREEN, { weight: "bold" });
  txt(fig, 0.575, 0.605, "$\\vec{\\tau}_{\\text{null}} = \\vec{\\tau}_0 - \\mathbf{J}^\\top \\mathbf{\\Lambda}\\,\\vec{a}_{\\text{err}}$", 18.5, aSub, GREEN);

  txt(fig, 0.565, 0.515, "整理成动力学一致零空间投影", 17.5, aProj, BLUE, { weight: "bold" });
  boxed(fig, 0.575, 0.44, "$\\vec{\\tau}_{\\text{null}} = \\mathbf{N}^\\top\\vec{\\tau}_0 = (\\mathbf{I} - \\mathbf{J}^\\top \\bar{\\mathbf{J}}^\\top)\\vec{\\tau}_0$", 18, BLUE, aProj);
  txt(fig, 0.575, 0.365, "其中 $\\bar{\\mathbf{J}} = \\mathbf{M}^{-1}\\mathbf{J}^\\top\\mathbf{\\Lambda}$，$\\mathbf{J}\\mathbf{M}^{-1}\\mathbf{N}^\\top = \\mathbf{0}$", 16, aProj, "#333333");

  txt(fig, 0.575, 0.285, "在 $\\mathbf{M}^{-1}$ 度量下，离 $\\vec{\\tau}_0$ 最近", 16.5, aProj, PURPLE, { weight: "bold" });
  txt(fig, 0.575, 0.215, "结果：肘部顺畅抬起，末端严走直线 0 mm", 16.5, aSim, GREEN, { weight: "bold" });

  captions(fig, t, [
    [0.3, "思路很简单：先算出偏好力矩会给末端带来多少多余加速度，再精准减去它。"],
    [14.5, "把多余加速度乘操作空间惯量变成末端反力，再用雅可比转置映回关节减掉。"],
    [28.5, "相减得到动力学一致零空间投影：对末端零额外加速度，且在惯量度量下离偏好最近。"],
    [42.5, "过一遍投影再加进去：肘部顺畅抬高，末端绿箭头全程重合，严丝合缝走直线。"],
  ]);
}

// ---------- 场景 3：位置偏好怎么变成力矩偏好（边走直线边调姿态） ----------

export function tns_posture(fig: Fig, t: number, _T: number, part: string) {
  header(fig, part, "把位置偏好变成力矩偏好");

  const a0 = fade(t, 0.3);
  const aSpring = fade(t, 15.5);
  const aOsc = fade(t, 28.0);
  const aDamp = fade(t, 40.5);

  const axL = fig.panel([0.02, 0.33, 0.255, 0.46], BOUNDS_POSTURE.xlim, BOUNDS_POSTURE.ylim, true);
  const axR = fig.panel([0.285, 0.33, 0.255, 0.46], BOUNDS_POSTURE.xlim, BOUNDS_POSTURE.ylim, true);

  const uOsc = clamp((t - 28.5) / 11.5, 0, 1);
  const uDamp = clamp((t - 41.0) / 13.0, 0, 1);
  const fOsc = sampleSim(SIM_DYN0, uOsc);
  const fDamp = sampleSim(SIM_DYN, uDamp);
  const aDesVec = accelVec(A_DES);

  // 左面板：仅虚拟弹簧（一边走直线、肘部一边剧烈来回晃）
  drawBase(axL, 0.9 * a0);
  drawTrack(axL, a0, false);
  drawChain(axL, L3, Q_REST, { color: BLUE, alpha: 0.28 * a0 });
  const curL = t < 28.5 ? SIM_DYN0[0] : fOsc.frame;
  drawChain(axL, L3, curL.q, { color: t < 28.5 ? "#222222" : ORANGE, alpha: a0 });
  if (t >= 28.5 && fOsc.idx > 1) {
    axL.line(SIM_DYN0.slice(0, fOsc.idx + 1).map((f) => f.pTip), { color: GREEN, lw: 2.2, alpha: a0 });
  }
  axL.arrow(curL.pTip, aDesVec, GREEN, { lw: 2.8, ms: 10, alpha: a0 });
  if (t < 28.5) {
    const restTip = last(fkN(L3, Q_REST));
    axL.text(restTip[0] - 0.04, restTip[1] + 0.04, "参考 $\\vec{q}_{\\text{rest}}$", {
      size: 13.5, color: BLUE, ha: "right", va: "bottom", weight: "bold", alpha: a0,
    });
  }
  txt(fig, 0.03, 0.818, t < 28.0 ? "当前构型 vs 蓝影参考构型" : "只加弹簧：肘部剧烈晃", 15.5, a0, t < 28.0 ? BLUE : ORANGE, { weight: "bold" });

  // 右面板：弹簧 + 阻尼（一边走直线、肘部一边平稳收敛在高位）
  if (aDamp > 0) {
    drawBase(axR, 0.9 * aDamp);
    drawTrack(axR, aDamp, false);
    drawChain(axR, L3, Q_REST, { color: BLUE, alpha: 0.28 * aDamp });
    drawChain(axR, L3, fDamp.frame.q, { color: GREEN, alpha: aDamp });
    if (fDamp.idx > 1) {
      axR.line(SIM_DYN.slice(0, fDamp.idx + 1).map((f) => f.pTip), { color: GREEN, lw: 2.2, alpha: aDamp });
    }
    axR.arrow(fDamp.frame.pTip, aDesVec, GREEN, { lw: 2.8, ms: 10, alpha: aDamp });
    txt(fig, 0.295, 0.818, "弹簧 + 阻尼：平稳收敛", 15.5, aDamp, GREEN, { weight: "bold" });
  }

  // 下方肘部高度曲线（ylim [-15, 92] 完整包住无阻尼的 -5 cm 到 80 cm）
  const c = chart(fig, [0.07, 0.16, 0.46, 0.13], [0, T_LINE], [-15, 92], "时间 (s)", "肘高 (cm)", aOsc);
  if (aOsc > 0) {
    const ptsOsc = SIM_DYN0.slice(0, fOsc.idx + 1).map((f) => [f.t, f.elbowY] as Vec);
    if (ptsOsc.length > 1) c.line(ptsOsc, { color: ORANGE, lw: 2.2, alpha: aOsc });
    c.text(T_LINE - 0.04, 4, "无阻尼：来回甩", { size: 13.5, color: ORANGE, ha: "right", alpha: aOsc });
  }
  if (aDamp > 0) {
    const ptsDamp = SIM_DYN.slice(0, fDamp.idx + 1).map((f) => [f.t, f.elbowY] as Vec);
    if (ptsDamp.length > 1) c.line(ptsDamp, { color: GREEN, lw: 2.6, alpha: aDamp });
    c.text(T_LINE - 0.04, 86, "加阻尼：平稳抬高", { size: 13.5, color: GREEN, ha: "right", va: "top", weight: "bold", alpha: aDamp });
  }

  // 右栏：位置偏好 → 虚拟弹簧力矩 → 加阻尼收敛
  txt(fig, 0.565, 0.81, "边走直线，边让姿态贴近 $\\vec{q}_{\\text{rest}}$", 17.5, a0, BLUE, { weight: "bold" });
  txt(fig, 0.575, 0.752, "$\\vec{q}_{\\text{rest}}$ 不必满足末端直线轨迹", 16, a0, "#333333");

  txt(fig, 0.565, 0.665, "把位置偏好写成关节虚拟弹簧", 17.5, aSpring, "k", { weight: "bold" });
  if (t < 40.5) {
    boxed(fig, 0.575, 0.59, "$\\vec{\\tau}_0 = \\mathbf{K}_{\\mathit{q}}(\\vec{q}_{\\text{rest}} - \\vec{q})$", 18.5, ORANGE, aSpring);
  } else {
    boxed(fig, 0.575, 0.59, "$\\vec{\\tau}_0 = \\mathbf{K}_{\\mathit{q}}(\\vec{q}_{\\text{rest}} - \\vec{q}) - \\mathbf{D}_{\\mathit{q}}\\dot{\\vec{q}}$", 18.5, GREEN, aDamp);
  }
  txt(fig, 0.575, 0.515, "每周期算完再投影 $\\mathbf{N}^\\top\\vec{\\tau}_0$", 16, aSpring, "#333333");

  txt(fig, 0.565, 0.43, "为什么必须加阻尼 $-\\mathbf{D}_{\\mathit{q}}\\dot{\\vec{q}}$？", 17.5, aOsc, ORANGE, { weight: "bold" });
  txt(fig, 0.575, 0.372, "只有弹簧，零空间里的能量散不掉", 16, aOsc, "#333333");
  txt(fig, 0.575, 0.322, "加阻尼后刹停在 $\\mathbf{N}^\\top\\vec{\\tau}_0 = \\vec{0}$", 16, aDamp, GREEN, { weight: "bold" });

  txt(fig, 0.565, 0.235, "全程无需逆解（IK），末端加速度误差 0.00", 16.5, aDamp, PURPLE, { weight: "bold" });

  captions(fig, t, [
    [0.3, "边走直线边想让肘部贴近舒服姿态：怎样把位置偏好转换成力矩零空间的输入？"],
    [15.5, "在关节里装虚拟弹簧，把角度差乘刚度得到偏好力矩，参考构型不必满足末端轨迹。"],
    [28.0, "只装弹簧每周期投影，零空间里的能量散不出去，肘部会边走直线边剧烈晃动。"],
    [40.5, "补上关节速度阻尼后稳稳收敛在最近姿态，全程无需逆解，末端严走直线。"],
  ]);
}
