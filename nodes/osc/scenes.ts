// 节点「OSC 推导：符号、三步」的场景动画
import { BLUE, boxed, caption, GRAY, GREEN, header, ORANGE, PURPLE, txt } from "@/engine/draw";
import type { Fig } from "@/engine/fig";
import { add, col, fade, linspace, mul, unit } from "@/engine/math";
import { arm2Canvas, drawArm2, fk2, jac2, Q0 } from "@/models/arm2";

/** [符号, 含义, 维度, 颜色] */
const SYMBOLS: [string, string, string, string][] = [
  ["$q$", "关节角（6 个关节）", "6", BLUE],
  ["$\\dot q,\\ \\ddot q$", "关节角速度、关节角加速度", "6", BLUE],
  ["$\\tau$", "关节力矩（电机输出的扭矩）", "6", BLUE],
  ["$M(q)$", "关节空间质量矩阵：动能 $= \\frac{1}{2}\\,\\dot q^\\top M\\,\\dot q$", "6×6", BLUE],
  ["$h(q,\\dot q)$", "科氏力/离心力（关节在动时，不加速也要出的力矩）", "6", BLUE],
  ["$J(q)$", "雅可比：$v = J\\,\\dot q$（连接两个空间）", "6×6", PURPLE],
  ["$v = [\\dot p;\\ \\vec\\omega]$", "末端速度：平移 3 维 + 角速度 3 维", "6", GREEN],
  ["$a = \\dot v$", "末端加速度（我们想要的）", "6", GREEN],
  ["$F = [\\vec f;\\ \\vec m]$", "末端力旋量：力 3 维 + 力矩 3 维", "6", GREEN],
  ["$\\Lambda(q)$", "末端质量矩阵（见「末端质量矩阵 Λ」）", "6×6", GREEN],
];

export function osc_symbols(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "先认识符号");
  fig.eq(0.42, 0.885, [["蓝 = 关节空间", BLUE], ["　　绿 = 操作空间（末端）", GREEN], ["　　紫 = 连接两者", PURPLE]],
    { size: 15, alpha: fade(t, 0.3) });
  for (const [x, label] of [[0.07, "符号"], [0.27, "含义"], [0.86, "维度"]] as const) txt(fig, x, 0.80, label, 15, fade(t, 0.3), "#888888");
  fig.full.line([[0.06, 0.775], [0.94, 0.775]], { color: "#cccccc", lw: 1 });
  SYMBOLS.forEach(([symbol, meaning, dim, color], k) => {
    const a = fade(t, 0.8 + 1.3 * k), y = 0.735 - 0.057 * k;
    txt(fig, 0.07, y, symbol, 20, a, color);
    txt(fig, 0.27, y, meaning, 17, a);
    txt(fig, 0.86, y, dim, 17, a, "#555555");
  });
  txt(fig, 0.07, 0.165, "约定：全图都在太空里，无重力、无摩擦（真机上只是多补几项力矩，算法不变）", 14, fade(t, 6.5), "#666666");
  if (t < 9) {
    caption(fig, "OSC（Operational Space Control，操作空间控制）：直接规定末端要多大的加速度，\n" +
      "再算出每个关节该出的力矩。先认识要用到的符号：", fade(t, 0.3));
  } else {
    caption(fig, "“操作空间”就是末端（工具）所在的空间：位置 3 维 + 姿态 3 维，共 6 维。\n" +
      "目标：给定想要的末端加速度 $a$，求关节力矩 $\\tau$。");
  }
}

export function osc_step1(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "第 1 步：末端加速度 ↔ 关节加速度");
  const ax = arm2Canvas(fig);
  const q1 = 0.1 + 0.03 * t;
  ax.line(linspace(0.1, q1, 40).map((s) => fk2([s, Q0[1]])[2]), { ls: ":", color: GRAY, lw: 2 });
  const [, , p2] = drawArm2(ax, [q1, Q0[1]], 1, false);
  const tangent = unit(col(jac2([q1, Q0[1]]), 0));
  const inward = mul(unit(p2), -1);
  ax.arrow(p2, mul(tangent, 0.4), GREEN, { alpha: fade(t, 1.0) });
  ax.arrow(p2, mul(inward, 0.35), ORANGE, { alpha: fade(t, 2.0) });
  const tip = add(p2, mul(tangent, 0.45));
  ax.text(tip[0], tip[1] + 0.05, "$v$", { color: GREEN, size: 22, alpha: fade(t, 1.0) });
  const mid = add(p2, mul(inward, 0.3));
  ax.text(mid[0] + 0.06, mid[1] - 0.12, "$\\dot J\\,\\dot q$", { color: ORANGE, size: 22, alpha: fade(t, 2.0) });
  ax.text(0.35, -0.2, "关节 1 匀速转，关节 2 不动：$\\ddot q = 0$", { size: 16, alpha: fade(t, 0.5) });
  txt(fig, 0.58, 0.79, "已知（雅可比）：", 18, fade(t, 0.5));
  txt(fig, 0.76, 0.79, "$v = J(q)\\,\\dot q$", 24, fade(t, 0.5));
  txt(fig, 0.58, 0.71, "两边对时间求导，用乘积法则 $(u\\mathit{v})' = u'\\mathit{v} + u\\mathit{v}'$：", 16, fade(t, 2.5));
  fig.eq(0.60, 0.62, [["$a = \\dot v = {}$", "k"], ["$J\\,\\ddot q$", BLUE], ["$\\ +\\ $", "k"], ["$\\dot J\\,\\dot q$", ORANGE]], {
    size: 28, alpha: fade(t, 4.0),
    braces: [{ i: 1, label: "关节加速", color: BLUE, alpha: fade(t, 5.0) }, { i: 3, label: "$J$ 在变", color: ORANGE, alpha: fade(t, 5.5) }],
  });
  txt(fig, 0.58, 0.47, "关节匀速转，$J$ 也在变 → 末端仍有加速度", 16, fade(t, 6.5), "#444444");
  txt(fig, 0.58, 0.385, "移项，解出 $\\ddot q$（$J$ 是 6×6 方阵，非奇异时可逆）：", 16, fade(t, 10.0));
  boxed(fig, 0.62, 0.285, "$\\ddot q = J^{-1}\\,(a - \\dot J\\,\\dot q)$", 30, BLUE, fade(t, 11.5));
  if (t < 10) {
    caption(fig, "对 $v = J\\dot q$ 求导要用乘积法则，因为 $J$ 本身也随姿态变化。多出来的 $\\dot J\\dot q$：\n" +
      "就像匀速圆周运动也有向心加速度（左图橙色箭头）。", fade(t, 0.3));
  } else {
    caption(fig, "反过来：想要末端加速度 $a$，先减掉“白送”的 $\\dot J\\dot q$，\n剩下的用 $J^{-1}$ 换算成关节加速度 $\\ddot q$。");
  }
}

export function osc_step2(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "第 2 步：关节版的“$F = m\\,a$”");
  txt(fig, 0.08, 0.76, "一个质点：", 19, fade(t, 0.5));
  txt(fig, 0.30, 0.76, "$F = m\\,a$", 28, fade(t, 0.5));
  txt(fig, 0.08, 0.63, "机械臂的关节：", 19, fade(t, 2.0));
  fig.eq(0.30, 0.63, [["$\\tau = {}$", "k"], ["$M(q)\\,\\ddot q$", BLUE], ["$\\ +\\ $", "k"], ["$h(q,\\dot q)$", ORANGE]], {
    size: 28, alpha: fade(t, 2.0),
    braces: [
      { i: 1, label: "让关节加速所需的力矩", color: BLUE, alpha: fade(t, 3.5) },
      { i: 3, label: "科氏力/离心力（先抵消掉）", color: ORANGE, alpha: fade(t, 5.0), drop: 0.075 },
    ],
  });
  txt(fig, 0.08, 0.40, "把第 1 步的 $\\ddot q = J^{-1}(a - \\dot J\\dot q)$ 代进去：", 19, fade(t, 7.5));
  boxed(fig, 0.12, 0.28, "$\\tau = M\\,J^{-1}\\,(a - \\dot J\\,\\dot q) + h$", 32, GREEN, fade(t, 9.0));
  txt(fig, 0.62, 0.28, "← 这就是 OSC！", 24, fade(t, 10.0), GREEN);
  txt(fig, 0.12, 0.18, "（从静止出发时 $h = 0$、$\\dot J\\dot q = 0$，只剩 $\\tau = M\\,J^{-1}a$）", 15, fade(t, 11.0), "#666666");
  if (t < 7.5) {
    caption(fig, "关节空间的动力学方程，就是关节版的 $F = ma$：\n质量矩阵 $M$ × 关节加速度，再加上科氏力/离心力 $h$。", fade(t, 0.3));
  } else {
    caption(fig, "想要的末端加速度 $a$ → 第 1 步换算成关节加速度 → 第 2 步乘上质量、补上 $h$ → 关节力矩。\n" +
      "这就是操作空间控制（OSC）。");
  }
}

export function osc_step3(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "第 3 步：换成末端的语言——转置并没有错");
  txt(fig, 0.08, 0.79, "$\\tau = M\\,J^{-1}(a - \\dot J\\dot q) + h$", 24, fade(t, 0.3), "#777777");
  txt(fig, 0.50, 0.79, "（第 2 步的结果）", 15, fade(t, 0.3), "#777777");
  txt(fig, 0.08, 0.70, "回忆末端质量矩阵：", 18, fade(t, 1.5));
  txt(fig, 0.42, 0.70, "$\\Lambda = (J\\,M^{-1}J^\\top)^{-1}$", 24, fade(t, 1.5));
  txt(fig, 0.08, 0.61, "逆的规则：$(\\mathbf{ABC})^{-1} = \\mathbf{C}^{-1}\\mathbf{B}^{-1}\\mathbf{A}^{-1}$", 18, fade(t, 3.5));
  txt(fig, 0.50, 0.61, "$\\Rightarrow\\ \\Lambda = J^{-\\top}M\\,J^{-1}$", 24, fade(t, 4.5));
  txt(fig, 0.08, 0.52, "两边左乘 $J^\\top$：", 18, fade(t, 6.0));
  txt(fig, 0.30, 0.52, "$J^\\top\\Lambda = J^\\top J^{-\\top}M\\,J^{-1} = M\\,J^{-1}$", 24, fade(t, 6.5));
  txt(fig, 0.75, 0.52, "（$J^\\top J^{-\\top} = \\mathbf{I}$）", 15, fade(t, 6.5), "#666666");
  fig.eq(0.12, 0.39, [["$\\tau = {}$", "k"], ["$J^\\top$", PURPLE], ["$\\,\\Lambda\\,(a - \\dot J\\,\\dot q)$", GREEN], ["$\\ +\\ h$", "k"]], {
    size: 32, alpha: fade(t, 9.0),
    braces: [
      { i: 1, label: "还是转置", color: PURPLE, alpha: fade(t, 10.0) },
      { i: 2, label: "$F$：末端该出的力旋量", color: GREEN, alpha: fade(t, 10.5) },
    ],
  });
  txt(fig, 0.58, 0.39, "OSC = 两步：", 18, fade(t, 12.0));
  txt(fig, 0.60, 0.33, "① 算 $F = \\Lambda\\,(a - \\dot J\\dot q)$（末端版 $F = ma$）", 17, fade(t, 12.5), GREEN);
  txt(fig, 0.60, 0.27, "② 用转置 $\\tau = J^\\top F + h$", 17, fade(t, 13.5), PURPLE);
  if (t < 9) {
    caption(fig, "把 $MJ^{-1}$ 改写成 $J^\\top\\Lambda$：只用到一条规则——乘积求逆，顺序要反过来。", fade(t, 0.3));
  } else {
    caption(fig, "所以转置没有错，错的是 $F$：随便给一个纯力，并不对应纯平移。\n" +
      "按 $F = \\Lambda a$ 算出的 $F$（一般带力矩），再用转置，末端才会按 $a$ 运动。");
  }
}
