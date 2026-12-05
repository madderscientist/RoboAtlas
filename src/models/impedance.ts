// 两连杆在关节空间阻抗控制 τ = K(q_d − q) − D q̇ 下的仿真（太空里：无重力、无摩擦）
import type { Vec } from "@/engine/fig";
import { add, inv2, matvec, rk4, sub, transpose } from "@/engine/math";
import { bias2, fk2, jac2, jdot2, mass2 } from "./arm2";

export interface ImpFrame { q: Vec; p: Vec; a: Vec; tau: Vec; ext: Vec }

/** 按各关节自己的惯量取阻尼：d_i = 2ζ√(k_i·M_ii)，M_ii 取给定姿态中最大的 */
export const damping = (K: Vec, zeta: number, poses: Vec[]): Vec =>
  K.map((k, i) => 2 * zeta * Math.sqrt(k * Math.max(...poses.map((q) => mass2(q)[i][i]))));

/** 从 q0 静止出发仿真 T 秒（步长 1 ms），每 dt 秒记一帧；ext(p, v) 是环境作用在末端上的力 */
export function simulateImpedance(q0: Vec, goal: Vec, K: Vec, D: Vec, T: number, dt: number,
  ext: (p: Vec, v: Vec) => Vec = () => [0, 0]): ImpFrame[] {
  const dynamics = (q: Vec, qd: Vec) => {
    const J = jac2(q), tau = K.map((k, i) => k * (goal[i] - q[i]) - D[i] * qd[i]);
    const f = ext(fk2(q)[2], matvec(J, qd));
    const qdd = matvec(inv2(mass2(q)), sub(add(tau, matvec(transpose(J), f)), bias2(q, qd)));
    return { J, tau, f, qdd };
  };
  const h = 1e-3, every = Math.round(dt / h), out: ImpFrame[] = [];
  let x: Vec = [...q0, 0, 0];
  for (let n = 0; n <= Math.round(T / h); n++) {
    if (n % every === 0) {
      const q = x.slice(0, 2), qd = x.slice(2), { J, tau, f, qdd } = dynamics(q, qd);
      out.push({ q, p: fk2(q)[2], a: add(matvec(J, qdd), matvec(jdot2(q, qd), qd)), tau, ext: f });
    }
    x = rk4((s) => [s[2], s[3], ...dynamics(s.slice(0, 2), s.slice(2)).qdd], x, h);
  }
  return out;
}
