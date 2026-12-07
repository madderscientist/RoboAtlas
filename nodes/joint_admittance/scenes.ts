// 节点「关节空间导纳控制」的场景动画：测力算位置（单关节）、手腕力传感器与拖动示教（两连杆）、碰硬墙时和阻抗控制对比
import { BLUE, boxed, captions, chart, fmt, GRAY, GREEN, header, ORANGE, PURPLE, RED, txt } from "@/engine/draw";
import type { Color, Fig, Panel, Vec } from "@/engine/fig";
import { clamp, deg, fade, matvec, mul, norm, simulate, sub, transpose } from "@/engine/math";
import { drawArm2, fk2, jac2, Q0 } from "@/models/arm2";
import { drawBase, drawRod } from "@/models/planar";

/** 单根杆同阻抗那一节（均匀细杆 1 kg、长 1 m）；虚拟惯量取得和真实的一样 */
const I1 = 1 / 3, K1 = 4, D1 = 2 * Math.sqrt(K1 * I1), DT = 0.01;
/** 位置环：很硬的 PD（临界阻尼），刚度是扭簧的 300 倍 */
const KP = 1200, DP = 2 * Math.sqrt(KP * I1);

/** 手推：0.3–1.8 s，前后各 0.15 s 渐变 */
const pulse = (t: number) => clamp((t - 0.3) / 0.15, 0, 1) * clamp((1.8 - t) / 0.15, 0, 1);

type Mode = "position" | "admittance" | "impedance";

/** 一个关节从 th0 静止出发，状态 [θ, θ̇, θ_c, θ̇_c, t]；ext 是外力矩，力传感器测的就是它 */
function joint(mode: Mode, th0: number, thd: number, ext: (th: number, w: number, t: number) => number, T: number): Vec[] {
  return simulate(([th, w, thc, wc, t]) => {
    const e = ext(th, w, t);
    const tau = mode === "impedance" ? K1 * (thd - th) - D1 * w : KP * (thc - th) - DP * w;
    const acc = mode === "admittance" ? (e - D1 * wc - K1 * (thc - thd)) / I1 : 0;
    return [w, (tau + e) / I1, wc, acc, 1];
  }, [th0, 0, th0, 0, 0], T, DT);
}

/** 力传感器：贴在末端内侧的小方块 */
function sensor(ax: Panel, tip: Vec, angle: number, alpha: number) {
  const c = Math.cos(angle), s = Math.sin(angle), r = 0.045, x = -0.1;
  ax.polygon([[-r, -r], [r, -r], [r, r], [-r, r]].map(([u, v]) => [tip[0] + c * (x + u) - s * v, tip[1] + s * (x + u) + c * v]), { fc: PURPLE, alpha });
}

/** 手推的箭头：箭头尖顶在末端上 */
function hand(ax: Panel, tip: Vec, vec: Vec, label: string) {
  if (norm(vec) < 0.02) return;
  ax.arrow(sub(tip, vec), vec, RED, { lw: 3, ms: 16 });
  ax.text(tip[0] - vec[0] * 1.2, tip[1] - vec[1] * 1.2, label, { size: 15, color: RED, ha: "center", va: "center" });
}

/** 推的时间段画成浅灰底 */
const pushBand = (c: Panel, ymax: number, alpha: number) => c.rect(0.3, 0, 1.5, ymax, { fc: "#f2f2f2", alpha });

/** 单关节：只有位置环 vs 位置环 + 导纳，同样被手推一下 */
const TH1 = 0.35, PUSH = 1.2, T1 = 3.5;
const IDEA = (["position", "admittance"] as const).map((mode, i): [number[], number, number, string, Color] => [
  joint(mode, TH1, TH1, (_th, _w, t) => PUSH * pulse(t), T1).map((s) => s[0]),
  i ? 26.0 : 17.5, i ? 10 : 7, i ? "位置环 + 导纳" : "只有位置环", i ? BLUE : GRAY,
]);
const HOLD_MAX = deg(Math.max(...IDEA[0][0]) - TH1);

export function adm_idea(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "反过来：测力，算位置");
  const g = fade(t, 17.5);
  const c = chart(fig, [0.06, 0.17, 0.46, 0.10], [0, T1], [0, 45], "时间 (s)", "关节角 $\\theta$（°）", g);
  pushBand(c, 45, g);
  c.text(1.05, 45, "手推", { size: 13, color: "#888888", ha: "center", va: "top", alpha: g });
  IDEA.forEach(([th, start, dur, name, color], i) => {
    const x0 = 0.03 + 0.26 * i, time = T1 * clamp((t - start) / dur, 0, 1), k = Math.round(time / DT);
    const ax = fig.panel([x0, 0.42, 0.25, 0.40], [-0.3, 1.25], [-0.15, 1.15]);
    drawBase(ax);
    drawRod(ax, th[k], color);
    const tip: Vec = [Math.cos(th[k]), Math.sin(th[k])];
    if (i) sensor(ax, tip, th[k], fade(t, 23.5));
    if (t > start) hand(ax, tip, mul([-Math.sin(th[k]), Math.cos(th[k])], 0.35 * pulse(time)), "手推");
    txt(fig, x0 + 0.125, 0.39, name, 16, fade(t, 0.3), color, { ha: "center" });
    if (t > start) c.line(th.slice(0, k + 1).map((v, n) => [n * DT, deg(v)]), { color, lw: 2, alpha: g });
  });
  txt(fig, 0.155, 0.35, `纹丝不动：最多偏 ${fmt(HOLD_MAX, 2)}°`, 14, fade(t, 21.0), GRAY, { ha: "center" });
  txt(fig, 0.58, 0.80, "阻抗：测运动 → 算力矩", 18, fade(t, 0.3), GREEN);
  txt(fig, 0.60, 0.745, "$\\mathit{\\tau} = k\\,(\\theta_d - \\theta) - d\\,\\dot\\theta$", 18, fade(t, 0.3));
  txt(fig, 0.60, 0.69, "前提：电机的力矩控得准", 15, fade(t, 4.0), "#444444");
  txt(fig, 0.60, 0.635, "工业臂：减速比大、摩擦大", 15, fade(t, 9.0), RED);
  txt(fig, 0.60, 0.595, "力矩控不准，位置却控得很准", 15, fade(t, 9.0), RED);
  txt(fig, 0.58, 0.515, "导纳：测力 → 算位置", 18, fade(t, 23.5), BLUE);
  boxed(fig, 0.60, 0.44, "$I_{\\mathit{v}}\\,\\ddot\\theta_c + d\\,\\dot\\theta_c + k\\,(\\theta_c - \\theta_d) = \\mathit{\\tau}_{\\text{ext}}$", 18, BLUE, fade(t, 23.5));
  txt(fig, 0.60, 0.365, "$\\mathit{\\tau}_{\\text{ext}}$：力传感器（紫色）测到的外力矩", 14, fade(t, 25.0), "#444444");
  txt(fig, 0.60, 0.325, "$\\theta_c$：算出的位置指令，交给位置环去跟", 14, fade(t, 26.5), "#444444");
  txt(fig, 0.60, 0.285, "$I_{\\mathit{v}}$：虚拟惯量，自己定", 14, fade(t, 28.0), "#444444");
  txt(fig, 0.58, 0.215, "同一个关系：$I\\,\\ddot\\theta + d\\,\\dot\\theta + k\\,(\\theta - \\theta_d) = \\mathit{\\tau}_{\\text{ext}}$", 16, fade(t, 40.5));
  txt(fig, 0.60, 0.165, "阻抗：$I$ 是真实的；导纳：换成自己定的 $I_{\\mathit{v}}$", 15, fade(t, 44.0), PURPLE);
  captions(fig, t, [
    [0.3, "阻抗控制：测关节的角度和速度，算出力矩交给电机。前提是力矩控得准。"],
    [9, "很多机械臂（比如工业臂）减速比大、摩擦大：力矩控不准，位置却控得很准。"],
    [17, "只有位置环时用手推：纹丝不动，位置环把它按在原处。"],
    [23.5, "导纳控制反过来：测外力矩，按虚拟的质量—弹簧—阻尼器算出位置指令 $\\theta_c$，交给位置环。"],
    [34, "推它会让开，松手回到原处：像接了扭簧和阻尼器。"],
    [40.5, "两者要的是同一个关系：阻抗测运动、出力矩，惯量是真实的；\n导纳测力、出位置，惯量是自己定的。"],
  ]);
}

/** 两连杆，手腕上装力传感器；位置环够快，直接取 q = q_c。左边有弹簧，右边 K = 0（拖动示教） */
const MV: Vec = [0.6, 0.2], KD: Vec = [20, 8], DD = KD.map((k, i) => 2 * Math.sqrt(k * MV[i]));
const F_HAND: Vec = [-2, -1], T2 = 3.5, P0 = fk2(Q0)[2];
const DRAG = [KD, [0, 0]].map((K) => simulate((s) => {
  const q = s.slice(0, 2), qd = s.slice(2, 4), tau = matvec(transpose(jac2(q)), mul(F_HAND, pulse(s[4])));
  return [...qd, ...q.map((qi, i) => (tau[i] - DD[i] * qd[i] - K[i] * (qi - Q0[i])) / MV[i]), 1];
}, [...Q0, 0, 0, 0], T2, DT).map((s) => ({ q: s.slice(0, 2), p: fk2(s.slice(0, 2))[2] })));

export function adm_drag(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "两个关节：力传感器装在手腕上");
  const time = T2 * clamp((t - 24.5) / 10.0, 0, 1), k = Math.round(time / DT), go = fade(t, 24.5);
  const names: [string, Color][] = [["$K = \\operatorname{diag}(20, 8)$：松手回原处", BLUE], ["$K = 0$：推到哪停在哪", ORANGE]];
  DRAG.forEach((frames, i) => {
    const x0 = 0.02 + 0.27 * i, { q, p } = frames[k];
    const ax = fig.panel([x0, 0.34, 0.26, 0.48], [-0.5, 1.4], [-0.2, 1.9]);
    drawArm2(ax, Q0, 0.3 * fade(t, 1.0), false, BLUE);
    ax.line(frames.slice(0, k + 1).map((s) => s.p), { color: names[i][1], lw: 2, alpha: go });
    drawArm2(ax, q, 1, false);
    sensor(ax, p, q[0] + q[1], fade(t, 0.3));
    hand(ax, p, mul(F_HAND, 0.15 * pulse(time)), "$F$");
    txt(fig, x0 + 0.13, 0.30, names[i][0], 15, go, names[i][1], { ha: "center" });
    const c = chart(fig, [x0 + 0.04, 0.16, 0.20, 0.08], [0, T2], [0, 1.2], "时间 (s)", "末端离开原处（m）", go);
    pushBand(c, 1.2, go);
    c.line(frames.slice(0, k + 1).map((s, n) => [n * DT, norm(sub(s.p, P0))]), { color: names[i][1], lw: 2, alpha: go });
  });
  txt(fig, 0.58, 0.80, "手腕上的力传感器测到手推的力 $F$", 16, fade(t, 0.3));
  txt(fig, 0.60, 0.745, "由力的映射：$\\tau_{\\text{ext}} = J^\\top F$", 18, fade(t, 4.0));
  boxed(fig, 0.60, 0.655, "$M_{\\mathit{v}}\\,\\ddot q_c + D\\,\\dot q_c + K\\,(q_c - q_d) = J^\\top F$", 20, BLUE, fade(t, 11.0));
  txt(fig, 0.60, 0.57, "$M_{\\mathit{v}}$、$D$、$K$ 都自己定，取对角：关节互不干扰", 15, fade(t, 13.0), "#444444");
  txt(fig, 0.60, 0.525, "阻抗里的 $M$ 是真实的：不对角、改不了", 15, fade(t, 17.5), RED);
  txt(fig, 0.60, 0.465, "位置环够快：$q \\approx q_c$", 15, fade(t, 21.0), "#444444");
  txt(fig, 0.60, 0.40, `$M_{\\mathit{v}} = \\operatorname{diag}(${MV.join(", ")})$，$D$ 按临界阻尼取`, 15, go, "#444444");
  txt(fig, 0.58, 0.32, "$K = 0$：只剩质量和阻尼 → 拖动示教", 17, fade(t, 33.5), ORANGE);
  txt(fig, 0.60, 0.27, "用手拉着机械臂走一遍，记下轨迹", 15, fade(t, 36.0), "#444444");
  txt(fig, 0.58, 0.20, "也常写在末端空间，再用 IK 换成关节指令", 15, fade(t, 44.0), GRAY);
  captions(fig, t, [
    [0.3, "两个关节：力传感器装在手腕上，测到手推的力 $F$；由力的映射换成关节外力矩 $J^\\top F$。"],
    [11, "导纳关系照写：虚拟质量、阻尼、刚度都自己定，取对角，各关节互不干扰；\n阻抗控制里的质量矩阵是机械臂真实的，改不了。"],
    [24.5, "同样推一下再松手：左边有弹簧，松手回到原处；右边刚度取零，推到哪停在哪。"],
    [33.5, "刚度取零只剩质量和阻尼：这就是拖动示教——用手拉着机械臂走一遍，记下轨迹。"],
    [44, "实际中也常把这个关系写在末端空间，再用逆运动学换成关节指令。"],
  ]);
}

/** 目标设在墙后：阻抗 · 硬墙、导纳 · 硬墙、导纳 · 软垫 */
const TH0 = 0.3, TH_W = 0.9, TH_D = 1.4, T3 = 4;
const wall = (kw: number, dw: number) => (th: number, w: number) => (th > TH_W ? -Math.max(0, kw * (th - TH_W) + dw * w) : 0);
const CONTACT = ([
  ["impedance", wall(2000, 10), "阻抗 · 硬墙", GREEN, 11.0, false],
  ["admittance", wall(2000, 10), "导纳 · 硬墙", RED, 11.0, false],
  ["admittance", wall(20, 2), "导纳 · 软垫", ORANGE, 32.0, true],
] as const).map(([mode, ext, name, color, start, soft]): [number[], string, Color, number, boolean] =>
  [joint(mode, TH0, TH_D, ext, T3).map((s) => s[0]), name, color, start, soft]);

/** 杆旁的挡块：贴杆那一面转到 face，背面在 back，厚 w（偏开半个杆宽） */
function block(ax: Panel, face: number, back: number, w: number, fc: Color, ec: Color) {
  const at = (a: number, r: number, o: number): Vec => [r * Math.cos(a) - o * Math.sin(a), r * Math.sin(a) + o * Math.cos(a)];
  ax.polygon([at(face, 0.15, 0.04), at(face, 1.1, 0.04), at(back, 1.1, 0.04 + w), at(back, 0.15, 0.04 + w)], { fc, ec, lw: 1 });
}

const TABLE = [
  ["测", "运动 $q$、$\\dot q$", "力 $F$"],
  ["出", "力矩 $\\tau$", "位置指令 $q_c$"],
  ["适合", "力矩控得准的臂", "位置控得准的臂"],
  ["擅长", "低刚度、碰硬东西", "高刚度、自由空间"],
  ["怕", "摩擦等没建模的力", "碰很硬的东西"],
];

export function adm_contact(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "碰到硬东西：目标在墙后");
  const g = fade(t, 11.0);
  const c = chart(fig, [0.06, 0.19, 0.46, 0.11], [0, T3], [0, 70], "仿真时间 (s)", "关节角 $\\theta$（°）", g);
  c.line([[0, deg(TH_W)], [T3, deg(TH_W)]], { ls: "--", color: "#999999", lw: 1, alpha: g });
  c.text(T3, deg(TH_W), "墙", { size: 13, color: "#888888", ha: "left", va: "center", alpha: g });
  CONTACT.forEach(([th, name, color, start, soft], i) => {
    const x0 = 0.03 + 0.175 * i, time = T3 * clamp((t - start) / 10.0, 0, 1), k = Math.round(time / DT);
    const ax = fig.panel([x0, 0.40, 0.165, 0.40], [-0.45, 1.1], [-0.15, 1.2]);
    drawRod(ax, TH_D, BLUE, 0.25 * fade(t, 1.0));
    if (soft) block(ax, Math.max(th[k], TH_W), TH_W, 0.22, "#f7e3b5", "#d9a441");
    else block(ax, TH_W, TH_W, 0.1, "#dddddd", "#999999");
    drawBase(ax);
    drawRod(ax, th[k], color);
    txt(fig, x0 + 0.0825, 0.37, name, 15, fade(t, 0.3), color, { ha: "center" });
    if (t > start) c.line(th.slice(0, k + 1).map((v, n) => [n * DT, deg(v)]), { color, lw: 2, alpha: g });
  });
  const out = 1 - fade(t, 42.0);
  txt(fig, 0.58, 0.79, "目标设在墙后（蓝色虚影）", 16, fade(t, 0.3) * out);
  txt(fig, 0.58, 0.725, "阻抗：撞一下就停住，贴着墙推", 15, fade(t, 13.0) * out, GREEN);
  txt(fig, 0.58, 0.68, "导纳：在墙上来回弹，停不下来", 15, fade(t, 15.5) * out, RED);
  txt(fig, 0.58, 0.60, "为什么？", 16, fade(t, 19.5) * out);
  txt(fig, 0.60, 0.55, "墙很硬：位置差一点，力就差很多", 15, fade(t, 19.5) * out, "#444444");
  txt(fig, 0.60, 0.505, "导纳按力改位置指令 $\\theta_c$", 15, fade(t, 23.0) * out, "#444444");
  txt(fig, 0.60, 0.46, "位置环跟上要时间：总慢一拍 → 来回弹", 15, fade(t, 25.5) * out, RED);
  txt(fig, 0.58, 0.38, "软垫：同样的导纳，稳稳停住", 15, fade(t, 32.0) * out, ORANGE);
  txt(fig, 0.58, 0.335, "加大虚拟质量、阻尼也能缓解，但推起来更沉", 14, fade(t, 37.0) * out, "#444444");
  const tb = fade(t, 42.0);
  txt(fig, 0.58, 0.80, "各有所长", 18, tb, "k", { weight: "bold" });
  txt(fig, 0.66, 0.73, "阻抗", 16, tb, GREEN, { weight: "bold" });
  txt(fig, 0.82, 0.73, "导纳", 16, tb, BLUE, { weight: "bold" });
  fig.full.line([[0.58, 0.70], [0.97, 0.70]], { color: "#cccccc", lw: 1, alpha: tb });
  TABLE.forEach((row, r) => row.forEach((s, j) => {
    txt(fig, [0.58, 0.66, 0.82][j], 0.66 - 0.065 * r, s, 14, tb, j ? "#333333" : "#888888");
  }));
  captions(fig, t, [
    [0.3, "碰到东西时两者就不同了。目标设在墙后（蓝色虚影）；左边阻抗、中间导纳，墙都很硬。"],
    [11, "阻抗控制撞一下就停住，贴着墙推；导纳控制却在墙上来回弹，停不下来。"],
    [19.5, "墙很硬：位置差一点，力就差很多。导纳按力改位置指令，位置环跟上又要时间——\n总是慢一拍，于是来回弹。"],
    [32, "换成软垫，同样的导纳就能稳稳停住。加大虚拟质量和阻尼也能缓解，代价是推起来更沉。"],
    [42, "各有所长：阻抗适合力矩控得准的机械臂，碰硬东西稳；\n导纳适合位置控得准的工业臂，空中准，但怕碰很硬的东西。"],
  ]);
}
