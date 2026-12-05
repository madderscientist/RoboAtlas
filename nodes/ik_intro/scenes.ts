// 节点「逆运动学」的场景动画：问题（多解 / 无解）与两连杆解析解
import { BLUE, caption, fmt, GRAY, header, RED, txt } from "@/engine/draw";
import type { Fig, Panel, Vec } from "@/engine/fig";
import { add, deg, fade, linspace, mul, sub, track, unit } from "@/engine/math";
import { arm2Canvas, drawArm2, fk2, ik2, L1, L2 } from "@/models/arm2";
import { target } from "@/models/planar";

const { sin, cos, PI } = Math;

const polar = (rt: Vec): Vec => [rt[0] * cos(rt[1]), rt[0] * sin(rt[1])];

/** 工作空间：半径 |l1 − l2| 到 l1 + l2 的圆环 */
function workspace(ax: Panel, alpha: number) {
  const ring = (r: number, a0: number, a1: number) => linspace(a0, a1, 121).map((a) => [r * cos(a), r * sin(a)]);
  ax.polygon([...ring(L1 + L2, 0, 2 * PI), ...ring(L1 - L2, 2 * PI, 0)], { fc: "#eaf1f8", alpha });
  for (const r of [L1 + L2, L1 - L2]) ax.line(ring(r, 0, 2 * PI), { color: "#9bb7d4", lw: 1.2, ls: "--", alpha });
}

/** 画目标 p 的两个解；够不着时画一条伸直指向目标的红色手臂。返回是否有解 */
function solutions(ax: Panel, p: Vec, ghost: number): boolean {
  const qa = ik2(p, 1), qb = ik2(p, -1);
  if (qa && qb) {
    drawArm2(ax, qb, 0.4 * ghost, false, BLUE);
    drawArm2(ax, qa, 1, false);
    return true;
  }
  const reach = Math.atan2(p[1], p[0]);
  const [, , tip] = drawArm2(ax, [reach, 0], 0.7, false, RED);
  ax.line([tip, p], { ls: ":", color: RED, lw: 2 });
  return false;
}

export function ik_problem(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "逆运动学：已知末端位置，求关节角");
  const ax = arm2Canvas(fig);
  workspace(ax, fade(t, 12.5));
  const rt = track(t, [[0, [1.5, 0.45]], [7.0, [1.5, 0.45]], [12.0, [1.5, 1.15]], [13.0, [1.5, 1.15]],
    [16.0, [2.05, 0.6]], [18.5, [2.05, 0.6]], [21.5, [1.15, 0.65]]]);
  const p = polar(rt);
  const ghost = fade(t, 6.5);
  const ok = solutions(ax, p, ghost);
  target(ax, p);
  if (ok) {
    const ea = fk2(ik2(p, 1)!)[1], eb = fk2(ik2(p, -1)!)[1];
    ax.text(ea[0] + 0.08, ea[1] - 0.06, "解 1", { size: 15, color: GRAY, alpha: ghost, va: "top" });
    ax.text(eb[0] - 0.08, eb[1] + 0.06, "解 2", { size: 15, color: BLUE, alpha: ghost, ha: "right", va: "bottom" });
  } else {
    ax.text(p[0], p[1] + 0.1, "无解", { size: 18, color: RED, ha: "center", va: "bottom" });
  }
  txt(fig, 0.58, 0.78, "正运动学：$p = f(q)$，结果唯一", 19, fade(t, 0.3));
  txt(fig, 0.58, 0.71, "逆运动学：给目标 $p_d$，求 $q$ 使 $f(q) = p_d$", 19, fade(t, 1.5));
  txt(fig, 0.58, 0.60, "够得着：通常两个解（肘部朝两边弯）", 18, fade(t, 6.5), BLUE);
  txt(fig, 0.58, 0.53, "超出工作空间：无解", 18, fade(t, 12.5), RED);
  txt(fig, 0.58, 0.46, "关节比任务维度多（冗余）：无穷多解", 18, fade(t, 18.5));
  txt(fig, 0.58, 0.39, "6 轴臂求 6 维位姿：常见构型最多 8 组解", 18, fade(t, 21.0));
  txt(fig, 0.58, 0.28, `目标到基座 ${fmt(rt[0], 2)} m（可达范围 ${fmt(L1 - L2, 2)} ~ ${fmt(L1 + L2, 2)} m）`, 16,
    fade(t, 12.5), ok ? "#555555" : RED);
  if (t < 6.5) {
    caption(fig, "正运动学给角度算位置；逆运动学（IK）反过来：给末端目标 $p_d$（橙色十字），求关节角 $q$。", fade(t, 0.3));
  } else if (t < 12.5) {
    caption(fig, "两连杆够得着目标时通常有两个解：灰色和蓝色两种姿态，末端都落在目标上。");
  } else if (t < 18.5) {
    caption(fig, "浅蓝色圆环是工作空间：比 $l_1+l_2$ 远、或比 $|l_1-l_2|$ 近的点都够不着——无解。");
  } else {
    caption(fig, "关节数比任务维度多时（比如三连杆只管平面上一个点）有无穷多个解，\n需要额外的准则挑一个——后面的节点会讲。");
  }
}

export function ik_analytic(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "两连杆的解析解：余弦定理");
  const ax = arm2Canvas(fig);
  const rt = track(t, [[0, [1.35, 1.0]], [14.5, [1.35, 1.0]], [17.0, [1.95, 1.0]], [19.0, [1.95, 1.0]], [21.5, [1.35, 1.0]]]);
  const p = polar(rt);
  const ok = solutions(ax, p, fade(t, 6.5));
  target(ax, p);
  const c2 = (p[0] ** 2 + p[1] ** 2 - L1 ** 2 - L2 ** 2) / (2 * L1 * L2);
  if (ok) {
    const q = ik2(p, 1)!;
    const [base, elbow, tip] = fk2(q);
    const beta = rt[1];
    const a = fade(t, 0.5);
    ax.line([base, tip], { ls: "--", color: "#888888", lw: 1.5, alpha: a });
    const center = mul(add(add(base, elbow), tip), 1 / 3);
    const side = (m: Vec, d: number) => add(m, mul(unit(sub(m, center)), d));
    const m1 = side(mul(add(base, elbow), 0.5), 0.12), m2 = side(mul(add(elbow, tip), 0.5), 0.12);
    const m3 = add(center, [0.02, 0]);
    ax.text(m1[0], m1[1], "$l_1$", { size: 20, ha: "center", va: "center", alpha: a });
    ax.text(m2[0], m2[1], "$l_2$", { size: 20, ha: "center", va: "center", alpha: a });
    ax.text(m3[0], m3[1], "$\\sqrt{x^2+y^2}$", { size: 17, ha: "center", va: "center", alpha: a, color: "#666666" });
    const b = fade(t, 6.5);
    ax.line([elbow, add(elbow, mul(unit(elbow), 0.35))], { ls: ":", color: "#999999", lw: 1.5, alpha: b });
    ax.arc(elbow, 0.5, 0.5, deg(q[0]), deg(q[0] + q[1]), { color: "#999999", lw: 1.5, alpha: b });
    const mid2 = q[0] + q[1] / 2;
    ax.text(elbow[0] + 0.36 * cos(mid2), elbow[1] + 0.36 * sin(mid2), "$q_2$", { size: 18, ha: "center", va: "center", alpha: b });
    const c = fade(t, 10.0);
    ax.line([base, [0.75, 0]], { ls: ":", color: "#999999", lw: 1.5, alpha: c });
    ax.arc(base, 1.0, 1.0, 0, deg(beta), { color: "#999999", lw: 1.5, alpha: c });
    ax.text(0.6 * cos(beta / 2), 0.6 * sin(beta / 2), "$\\beta$", { size: 18, ha: "center", va: "center", alpha: c });
    ax.arc(base, 0.6, 0.6, deg(q[0]), deg(beta), { color: "#d62728", lw: 1.5, alpha: c });
    const midPsi = (q[0] + beta) / 2;
    ax.text(0.4 * cos(midPsi), 0.4 * sin(midPsi), "$\\psi$", { size: 16, ha: "center", va: "center", alpha: c, color: RED });
  }
  txt(fig, 0.58, 0.79, "三角形三边 $l_1$、$l_2$、$\\sqrt{x^2+y^2}$，余弦定理：", 17, fade(t, 0.5));
  txt(fig, 0.60, 0.715, "$x^2+y^2 = l_1^2 + l_2^2 + 2\\,l_1 l_2\\cos q_2$", 21, fade(t, 2.0));
  txt(fig, 0.60, 0.61, "$q_2 = \\pm\\arccos\\dfrac{x^2+y^2-l_1^2-l_2^2}{2\\,l_1 l_2}$", 21, fade(t, 6.5));
  txt(fig, 0.60, 0.505, "$q_1 = \\beta - \\psi$", 21, fade(t, 10.0));
  txt(fig, 0.60, 0.44, "$\\beta = \\operatorname{atan2}(y,\\,x),\\quad \\psi = \\operatorname{atan2}(l_2\\sin q_2,\\ l_1 + l_2\\cos q_2)$",
    14, fade(t, 10.0), "#444444");
  txt(fig, 0.60, 0.36, `$\\cos q_2 =$ ${fmt(c2, 2)}${Math.abs(c2) > 1 ? "，绝对值 > 1：无解" : ""}`, 18, fade(t, 14.5),
    Math.abs(c2) > 1 ? RED : "k");
  txt(fig, 0.58, 0.27, "解析解：快、准、能列出全部解，但要针对构型推导", 16, fade(t, 19.0));
  txt(fig, 0.58, 0.21, "腕部三轴交于一点的 6 轴臂：先求腕心位置，再求姿态", 15, fade(t, 22.0), "#555555");
  if (t < 6.5) {
    caption(fig, "两连杆可以直接用几何求解：基座、肘、末端构成一个三角形，三条边的长度都知道。", fade(t, 0.3));
  } else if (t < 14.5) {
    caption(fig, "余弦定理给出 $\\cos q_2$，正负两个 $q_2$ 对应两个解（灰、蓝）；\n再用两个角相减得到 $q_1$（以灰色的解为例）。");
  } else if (t < 19.0) {
    caption(fig, "目标太远或太近时 $|\\cos q_2| > 1$，arccos 没有意义：够不着，无解。");
  } else {
    caption(fig, "解析解又快又准，但要针对具体构型推导；构型一般、或者关节冗余时，就要用数值方法。");
  }
}
