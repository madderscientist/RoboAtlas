// 节点「零空间」的场景动画：不移动末端的关节运动、维数、拆分与投影 I − J⁺J
import { BLUE, caption, fmt, GREEN, header, RED, torqueArc, txt } from "@/engine/draw";
import type { Fig, Vec } from "@/engine/fig";
import { add, deg, dot, ease, fade, last, matvec, mul, norm, sub } from "@/engine/math";
import { drawChain, ikStep, jacN, L3, nullDir, pinv, selfMotion, target, tipN } from "@/models/planar";

const { sin, PI } = Math;

const QN: Vec = [1.2, -1.2, -0.6];
const PN = tipN(L3, QN);
const SELF = selfMotion(L3, QN, 60, 0.02);
/** 随便给的关节运动（度） */
const DELTA_DEG: Vec = [10, 20, -30];
const DELTA = DELTA_DEG.map((d) => (d * PI) / 180);
/** 零空间投影 (I − J⁺J)·dq */
const project = (q: Vec, dq: Vec) => {
  const J = jacN(L3, q);
  return sub(dq, matvec(pinv(J), matvec(J, dq)));
};
/** 只走零空间部分：分 40 小步投影，每步把末端拉回原处（去掉二阶漂移） */
const NULL_PATH = (() => {
  const out = [QN];
  for (let k = 0; k < 40; k++) out.push(ikStep(L3, add(last(out), mul(project(last(out), DELTA), 1 / 40)), PN, 0));
  return out;
})();
const RED_TIP = tipN(L3, add(QN, DELTA));
/** 最省的重做：从 QN 出发，用伪逆迭代到红色的末端位置（关节转动量最小） */
const QB = (() => {
  let q = QN;
  for (let k = 0; k < 50; k++) q = ikStep(L3, q, RED_TIP, 0);
  return q;
})();

export function null_what(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "什么是零空间");
  const ax = fig.panel([0.02, 0.15, 0.53, 0.70], [-0.5, 1.9], [-0.25, 1.85]);
  if (t < 21) {
    const q = SELF[Math.round(60 + 60 * sin((2 * PI * Math.max(0, t - 1.0)) / 8.0))];
    for (const k of [0, 30, 90, 120]) drawChain(ax, L3, SELF[k], { alpha: 0.15 * fade(t, 4.0), base: false, color: BLUE });
    const pts = drawChain(ax, L3, q);
    // 叉积的符号不固定，统一成和起始姿态的方向一致
    const n = dot(nullDir(L3, q), nullDir(L3, QN)) < 0 ? mul(nullDir(L3, q), -1) : nullDir(L3, q);
    n.forEach((ni, i) => torqueArc(ax, pts[i], ni < 0, GREEN, fmt(ni, 2), fade(t, 13.0), i ? [0, 0.3] : [-0.35, 0.05]));
    txt(fig, 0.04, 0.80, `零空间方向 $n$ = (${n.map((v) => fmt(v, 2)).join(", ")})`, 16, fade(t, 13.0), GREEN);
  } else {
    const red = add(QN, mul(DELTA, ease((t - 22.0) / 4.0))), blue = add(QN, mul(sub(QB, QN), ease((t - 30.0) / 5.0)));
    const green = NULL_PATH[Math.round(40 * ease((t - 42.5) / 4.0))];
    const a = fade(t, 22.0), b = fade(t, 30.0), c = fade(t, 42.5);
    drawChain(ax, L3, red, { alpha: 0.45 * a, base: false, color: RED, lw: 6 });
    drawChain(ax, L3, blue, { alpha: 0.6 * b, base: false, color: BLUE, lw: 6 });
    drawChain(ax, L3, green, { alpha: 0.6 * c, base: false, color: GREEN, lw: 6 });
    drawChain(ax, L3, QN, { alpha: 0.6 });
    const tipRed = tipN(L3, red);
    if (norm(sub(tipRed, PN)) > 0.02) ax.arrow(PN, sub(tipRed, PN), RED, { lw: 2.5, ms: 14, alpha: a });
    const moved = (q: Vec) => `末端移动 ${fmt(100 * norm(sub(tipN(L3, q), PN)), 0)} cm`;
    const turned = (q: Vec) => `$\\|\\Delta q\\|$ = ${fmt(deg(norm(sub(q, QN))), 0)}°`;
    txt(fig, 0.04, 0.80, `红：原样转 $\\delta q$，${turned(red)}，${moved(red)}`, 15, a, RED);
    txt(fig, 0.04, 0.755, `蓝：最省的重做，${turned(blue)}，${moved(blue)}`, 15, b, BLUE);
    txt(fig, 0.04, 0.71, `绿：剩下的部分，${moved(green)}`, 15, c, GREEN);
  }
  target(ax, PN);
  txt(fig, 0.58, 0.79, "零空间：不移动末端的关节运动", 18, fade(t, 0.3));
  txt(fig, 0.60, 0.715, "$\\mathcal{N}(J) = \\{\\, \\Delta q \\ :\\ J\\,\\Delta q = 0 \\,\\}$", 22, fade(t, 4.0));
  // 拆分部分用到右侧的空间，维数那几行先淡出
  const keep = 1 - fade(t, 21.0);
  txt(fig, 0.60, 0.645, "三连杆：$J$ 是 2×3，零空间是 1 维的一条线", 16, fade(t, 13.0) * keep);
  txt(fig, 0.60, 0.595, "→ 三个关节按比例 $n$ 一起转（$n$ 随姿态变）", 15, fade(t, 15.0) * keep, GREEN);
  txt(fig, 0.60, 0.545, "非奇异时：维数 = 关节数 − 任务维数", 14, fade(t, 17.0) * keep, "#555555");
  txt(fig, 0.60, 0.50, "（六轴做 6 维任务：0；七轴：1）", 14, fade(t, 17.0) * keep, "#555555");
  txt(fig, 0.58, 0.645, "随便转一下 $\\delta q$：末端位移 $J\\,\\delta q$", 16, fade(t, 22.0), RED);
  txt(fig, 0.58, 0.585, "用最省的方式重做一遍：$J^{+}(J\\,\\delta q)$", 16, fade(t, 27.0), BLUE);
  txt(fig, 0.60, 0.535, "同样的末端位移，关节转得最少（伪逆 = 最小范数解）", 14, fade(t, 30.0), "#555555");
  txt(fig, 0.58, 0.475, "剩下的 $\\delta q - J^{+}J\\,\\delta q$：末端不动", 16, fade(t, 42.5), GREEN);
  fig.eq(0.60, 0.39, [["$\\delta q$", RED], ["$\\ =\\ $", "k"], ["$J^{+}J\\,\\delta q$", BLUE], ["$\\ +\\ $", "k"], ["$(\\mathbf{I} - J^{+}J)\\,\\delta q$", GREEN]], {
    size: 22, alpha: fade(t, 50.0),
    braces: [{ i: 2, label: "最省的重做", color: BLUE, alpha: fade(t, 50.5) }, { i: 4, label: "零空间：不动末端", color: GREEN, alpha: fade(t, 51.0) }],
  });
  txt(fig, 0.60, 0.26, "因为 $J\\,(\\mathbf{I} - J^{+}J) = J - JJ^{+}J = 0$（$JJ^{+} = \\mathbf{I}$）", 16, fade(t, 54.0));
  txt(fig, 0.60, 0.205, "$\\mathbf{I} - J^{+}J$：零空间投影", 16, fade(t, 56.0), GREEN);
  if (t < 13) {
    caption(fig, "上一节的自运动：末端（橙色十字）不动，手臂还能扭。\n这些不移动末端的关节运动，就是雅可比 $J$ 的零空间。", fade(t, 0.3));
  } else if (t < 22) {
    caption(fig, "三连杆在每个姿态只有一个这样的方向 $n$：三个关节按这个比例一起转一点（绿色弧箭头），末端不动。\n转过之后姿态变了，$n$ 也跟着变（看左上角的数值）。");
  } else if (t < 27) {
    caption(fig, `红：随便转一下（${DELTA_DEG.map((d) => (d > 0 ? "+" : "−") + Math.abs(d) + "°").join("、")}），末端跑了。这个 $\\delta q$ 怎么拆？`);
  } else if (t < 42.5) {
    caption(fig, "蓝：用最省的方式重做一遍——把末端位移 $J\\delta q$ 交给伪逆，$J^{+}(J\\delta q)$ 是\n达到同样末端位移、关节转得最少的解：末端到了同一个地方，关节转动量只有一半。");
  } else if (t < 50) {
    caption(fig, "绿：$\\delta q$ 里剩下的那部分对末端没有贡献，只在零空间里绕——末端不动。");
  } else if (t < 59.5) {
    caption(fig, "$J^{+}J$ 挑出 “干正事” 的部分（负责全部末端位移），$\\mathbf{I} - J^{+}J$ 留下多余的部分。");
  } else {
    caption(fig, "所以 IK 的所有解 = $J^{+}e$ + 零空间里的任意一项。\n在零空间里加东西，只改姿态、不动末端。");
  }
}
