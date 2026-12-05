// 节点「力 ≠ 运动：推棍子底部、推机械臂末端」的场景动画
import { caption, fmt, GREEN, header, matrix, ORANGE, RED, txt } from "@/engine/draw";
import type { Fig, Vec } from "@/engine/fig";
import { add, clamp, deg, ease, fade, last, mul, searchsorted, sub } from "@/engine/math";
import { animatePiper, at, ghostColors, lam, MARKS, P, piperPanels } from "@/models/piper";
import { drawStick, STEP, STICK } from "@/models/stick";

export function dynamics(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "但是：力 ≠ 运动");
  const ax = fig.panel([0.02, 0.15, 0.53, 0.70], [-0.9, 1.1], [-0.25, 1.45]);
  const index = Math.floor(clamp((t - 3.0) / 8.0, 0, 1) * (STICK.length - 1));
  for (let k = 0; k < index; k += STEP) drawStick(ax, STICK[k], 0.18, "#7f9fbf", 8);
  const [bottom, , center] = drawStick(ax, STICK[index], 1.0);
  ax.circle(center, 0.04, { fc: ORANGE });
  ax.text(center[0] + 0.07, center[1], "质心", { size: 16, color: ORANGE });
  ax.arrow([bottom[0] - 0.45, bottom[1]], [0.4, 0], RED, { lw: 4, ms: 24, alpha: fade(t, 1.0) });
  ax.text(bottom[0] - 0.4, bottom[1] + 0.07, "$F$", { color: RED, size: 24, alpha: fade(t, 1.0) });
  ax.line([[-0.9, STICK[0][2] - 0.6], [1.1, STICK[0][2] - 0.6]], { ls: ":", color: "#bbbbbb", lw: 1 });
  txt(fig, 0.58, 0.78, "机械臂从静止出发、能自由运动时：", 19, fade(t, 0.3));
  txt(fig, 0.60, 0.71, "$M(q)\\,\\ddot q = \\tau = J^\\top F$", 24, fade(t, 1.0));
  txt(fig, 0.60, 0.655, "$M$：关节空间质量矩阵，$\\ddot q$：关节角加速度，$\\tau$：关节力矩", 13, fade(t, 1.0), "#444444");
  txt(fig, 0.60, 0.595, "$\\ddot p = J\\,M^{-1}J^\\top F = \\Lambda^{-1} F$", 24, fade(t, 2.0));
  txt(fig, 0.60, 0.53, "$\\Lambda$：末端“感觉到”的质量（是个矩阵）", 17, fade(t, 3.0), "#444444");
  txt(fig, 0.58, 0.42, "推棍子底部：力穿过底部 → 对底部没有力矩", 18, fade(t, 6.0));
  txt(fig, 0.58, 0.345, "可质心在上方，惯性力 $-m\\ddot x$ 绕底部有力矩：", 18, fade(t, 8.0));
  txt(fig, 0.60, 0.26, "$I_T\\,\\ddot\\theta \\;=\\; m\\,c\\,\\ddot x_T$", 24, fade(t, 9.5));
  txt(fig, 0.80, 0.26, "$I_T$：绕底部的转动惯量", 14, fade(t, 9.5), "#666666");
  txt(fig, 0.60, 0.195, "（$T$：被推的底部，$c$：质心到底部的距离，$\\theta$ 逆时针为正）", 14, fade(t, 9.5), "#666666");
  if (t < 6) {
    caption(fig, "想象太空里竖着一根棍子（没有重力），只在它的底部水平地推（就像推扫帚底部）：", fade(t, 0.3));
  } else {
    caption(fig, "底部被推着跑，上面的质量“拖后腿”——棍子一边平移一边倾倒。\n只给末端一个力，并不能保证末端只平移。");
  }
}

export function piper(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "真实机械臂：末端只给水平力 $F$");
  const [whole, zoom] = piperPanels(fig);
  for (const [name, label] of [["link2", "J2"], ["link3", "J3"], ["link4", "J4"]]) {
    const p = P.jt.chain[0][at(name)];
    whole.text(p[0] + 0.02, p[1] + 0.015, label, { size: 14, color: "#333333" });
  }
  const progress = 0.05 * ease((t - 3.0) / 7.0);
  const i = animatePiper(whole, zoom, "jt", progress, ghostColors, ORANGE);
  const acc = P.jt.acc[i];
  zoom.arrow(P.jt.tip[i], mul(acc, 0.009), GREEN, { lw: 3, ms: 18, alpha: fade(t, 1.5) });
  const tilt = deg(Math.atan2(acc[1], acc[0]));
  const rot = P.jt.rot[i];
  const dq = P.jt.q[i].map((v, k) => deg(v - P.jt.q[0][k]));
  const tips = P.jt.tip.slice(0, i + 1);
  zoom.line(tips, { color: "#1f77b4", lw: 1.5, alpha: fade(t, 2.5) });
  txt(fig, 0.61, 0.79, "理想仿真：无重力/摩擦/阻尼，从静止出发", 15, fade(t, 0.3), "#555555");
  txt(fig, 0.61, 0.72, "$\\tau = J^\\top F$，$F$ 只有水平 $x$ 分量", 20, fade(t, 0.8));
  txt(fig, 0.61, 0.64, `末端行程  ${fmt(progress * 1000)} mm`, 21, fade(t, 2.5));
  txt(fig, 0.61, 0.58, `姿态偏转  ${fmt(rot)}°`, 21, fade(t, 2.5), rot > 1 ? RED : "k");
  txt(fig, 0.61, 0.52, `绿箭头 = 末端加速度 $a$：比 $F$ ${tilt >= 0 ? "偏上" : "偏下"} ${fmt(Math.abs(tilt))}°`, 19, fade(t, 1.5), GREEN);
  txt(fig, 0.61, 0.46, `关节变化  J2 ${fmt(dq[1], 1, true)}°   J3 ${fmt(dq[2], 1, true)}°   J4 ${fmt(dq[3], 1, true)}°`, 17, fade(t, 2.5));
  const u = ease((t - 10.3) / 2.0);
  if (u > 0) {
    // 蓝线从“末端放大”框里取出，移到左下空白处，同时竖直放大 10 倍
    const pathMm = tips.map((p) => mul(sub(p, tips[0]), 1000));
    const sx = 0.0038, sy = (sx * 10 * fig.W) / fig.H;
    const place = (mm: Vec) => {
      const src = zoom.toFig(add(tips[0], mul(mm, 0.001)));
      const dst = [0.03 + mm[0] * sx, 0.24 + mm[1] * sy];
      return [(1 - u) * src[0] + u * dst[0], (1 - u) * src[1] + u * dst[1]];
    };
    const line = pathMm.map(place);
    const straight = [place([0, 0]), place([50, 0])];
    fig.full.line(straight, { ls: "--", color: "#999999", lw: 1.2, alpha: u });
    fig.full.line(line, { color: "#1f77b4", lw: 1.5 + 1.5 * u });
    MARKS.forEach((mark, k) => {
      const j = Math.min(searchsorted(pathMm.map((p) => p[0]), mark * 1000), line.length - 1);
      fig.full.dot(line[j], { color: ghostColors(k / 5), ms: 7, alpha: u });
    });
    const b = fade(t, 12.3);
    const low = pathMm.reduce((best, p, k) => (p[1] < pathMm[best][1] ? k : best), 0);
    fig.text(0.03, 0.355, "末端路径（竖直放大 10 倍）", { size: 13, color: "#1f77b4", alpha: b });
    fig.text(line[low][0], line[low][1] - 0.015, `最低 ${fmt(pathMm[low][1], 1, true)} mm`,
      { size: 12, color: "#1f77b4", alpha: b, ha: "center", va: "top" });
    fig.text(last(line)[0], last(line)[1] + 0.012, `终点 ${fmt(last(pathMm)[1], 1, true)} mm`,
      { size: 12, color: "#1f77b4", alpha: b, ha: "right", va: "bottom" });
    fig.text(straight[1][0], straight[1][1] - 0.012, "直线", { size: 12, color: "#888888", alpha: b, ha: "right", va: "top" });
  }
  const a = fade(t, 13.0);
  txt(fig, 0.61, 0.39, "末端质量矩阵 $\\Lambda$（$x$ 平移 与 绕 $y$ 转动）：", 16, a);
  matrix(fig, 0.66, 0.35, [[fmt(lam(0, 0), 2), fmt(lam(0, 4), 2)], [fmt(lam(4, 0), 2), fmt(lam(4, 4), 2)]], 0.08, 0.06, 19, a);
  txt(fig, 0.84, 0.29, "非对角 ≠ 0", 17, a, RED);
  txt(fig, 0.61, 0.19, "→ 纯力也会产生转动加速度", 17, a, RED);
  if (t < 3) {
    caption(fig, "回到真实的 6 轴机械臂。理想条件下，只在末端施加一个水平力 $F$（红箭头）：", fade(t, 0.3));
  } else if (t < 13) {
    caption(fig, "末端一边平移一边偏转：走 50 mm 偏了约 10°。几乎全靠最轻的腕关节 J4 在摆，\n" +
      "肩、肘（J2、J3）基本不动——这就是“推扫帚底部”。");
  } else {
    caption(fig, "原因：较重的腕部在末端上方约 0.26 m，末端质量矩阵 $\\Lambda$ 有“平移–转动”交叉项，\n" +
      "纯力 $F$ 经过 $\\Lambda^{-1}$ 就带出了转动。");
  }
}
