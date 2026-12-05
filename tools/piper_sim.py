"""生成网页用的机械臂（PiPER-X 模型）理想仿真数据（无重力、无摩擦、无阻尼、无电枢，手指焊死）：
从名义插入位姿静止出发，末端沿世界系 x 走 50 mm，分别用
  jt : τ = Jᵀ F（末端纯 x 向力，作用在 TCP）
  com6 / com4 / perc: 同样的纯 x 向力，作用点换成 link6 子树质心 / link4 子树质心 / Λ 的等效点（随末端一起动）
  osc: τ = M J⁻¹(a − J̇q̇) + h（末端纯 x 向加速度，操作空间控制）
输出 src/models/piper.json（只保留侧视 x、z 分量）。依赖 InsertAnything 仓库里的 PiPER-X 模型：
  CUDA_VISIBLE_DEVICES= PYTHONPATH=~/InsertAnything python tools/piper_sim.py
"""
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

from actuators.piper_x.model import NOMINAL_Q, REFERENCE_TIP_M
from actuators.piper_x.piper_x_mujoco.mjcf import ArmModelConfig, build_piper_wrench_mjcf

TRAVEL = 0.05
cfg = ArmModelConfig(gravity_z=0.0, tip_offset_m=(0.0, 0.0, REFERENCE_TIP_M), joint_damping=(0.0,) * 6,
                     joint_frictionloss=(0.0,) * 6, joint_armature=(0.0,) * 6)
root = ET.fromstring(build_piper_wrench_mjcf(cfg))
for body in root.iter("body"):
    for joint in body.findall("joint"):
        if joint.get("name") in ("joint7", "joint8"):
            body.remove(joint)
for actuator in list(root.find("actuator")):
    if actuator.get("joint") in ("joint7", "joint8"):
        root.find("actuator").remove(actuator)
for joint in root.iter("joint"):
    joint.set("limited", "false")
    joint.attrib.pop("range", None)
model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
model.opt.integrator = mujoco.mjtIntegrator.mjINT_RK4
nv = model.nv
site = model.site("plug_tip_site").id
chain = []
body = model.site_bodyid[site]
while body > 0:
    chain.append(body)
    body = model.body_parentid[body]
chain = chain[::-1]
twist = np.array([1.0, 0, 0, 0, 0, 0])


def jacobian(d):
    jp, jr = np.zeros((3, nv)), np.zeros((3, nv))
    mujoco.mj_jacSite(model, d, jp, jr, site)
    return np.vstack((jp, jr))


def lambda_inv(d):
    M = np.zeros((nv, nv))
    mujoco.mj_fullM(model, d, M)
    J = jacobian(d)
    return J @ np.linalg.solve(M, J.T)


def percussion_offset(d, force):
    """TCP 系里的作用点 r（⊥force），使纯力的瞬时角加速度最小"""
    li, R = lambda_inv(d), d.site_xmat[site].reshape(3, 3)
    skew = np.array([[0, -force[2], force[1]], [force[2], 0, -force[0]], [-force[1], force[0], 0]])
    r, *_ = np.linalg.lstsq(li[3:, 3:] @ -skew, -li[3:, :3] @ force, rcond=None)
    return R.T @ r


def run(mode, r_local=np.zeros(3)):
    d = mujoco.MjData(model)
    d.qpos[:] = NOMINAL_Q
    mujoco.mj_forward(model, d)
    tip0, r0 = d.site_xpos[site].copy(), d.site_xmat[site].reshape(3, 3).copy()
    out = {k: [] for k in ("progress", "chain", "tip", "axis", "q", "rot", "acc", "alpha")}
    out["dir0"] = 0.0
    while True:
        r = d.site_xmat[site].reshape(3, 3)
        out["progress"].append((d.site_xpos[site] - tip0)[0])
        out["chain"].append([d.xpos[b].copy() for b in chain] + [d.site_xpos[site].copy()])
        out["tip"].append(d.site_xpos[site].copy())
        out["axis"].append(r[:, 2].copy())
        out["q"].append(d.qpos.copy())
        out["rot"].append(np.degrees(np.arccos(np.clip((np.trace(r0.T @ r) - 1) / 2, -1, 1))))
        J = jacobian(d)
        jpd, jrd = np.zeros((3, nv)), np.zeros((3, nv))
        mujoco.mj_jacDot(model, d, jpd, jrd, d.site_xpos[site], model.site_bodyid[site])
        M = np.zeros((nv, nv))
        mujoco.mj_fullM(model, d, M)
        if mode != "osc":
            wrench = np.concatenate((twist[:3], np.cross(r @ r_local, twist[:3])))
            if len(out["rot"]) == 1:
                acc = lambda_inv(d) @ wrench
                out["dir0"] = np.degrees(np.arctan2(np.linalg.norm(acc[1:3]), acc[0]))
            d.ctrl[:] = J.T @ wrench
        else:
            d.ctrl[:] = M @ np.linalg.solve(J, twist - np.vstack((jpd, jrd)) @ d.qvel) + d.qfrc_bias
        # 末端实际加速度 = J q̈ + J̇ q̇（含速度项）
        qacc = np.linalg.solve(M, d.ctrl - d.qfrc_bias)
        out["acc"].append(J[:3] @ qacc + jpd @ d.qvel)
        out["alpha"].append(J[3:] @ qacc + jrd @ d.qvel)
        if out["progress"][-1] >= TRAVEL:
            break
        mujoco.mj_step(model, d)
        mujoco.mj_forward(model, d)
    return {k: np.array(v) for k, v in out.items()}


d = mujoco.MjData(model)
d.qpos[:] = NOMINAL_Q
mujoco.mj_forward(model, d)
J = jacobian(d)
M = np.zeros((nv, nv))
mujoco.mj_fullM(model, d, M)
lam = np.linalg.inv(J @ np.linalg.solve(M, J.T))
data = {"lambda": lam, "names": np.array([model.body(b).name for b in chain] + ["tcp"]),
        "perc_y_offset": percussion_offset(d, np.array([0.0, 1.0, 0.0]))}
R0, tip0 = d.site_xmat[site].reshape(3, 3), d.site_xpos[site]
offsets = {"jt": np.zeros(3), "com6": R0.T @ (d.subtree_com[model.body("link6").id] - tip0),
           "com4": R0.T @ (d.subtree_com[model.body("link4").id] - tip0),
           "perc": percussion_offset(d, twist[:3]), "osc": np.zeros(3)}
for mode, offset in offsets.items():
    data[f"{mode}_offset"] = offset
    for key, value in run(mode, offset).items():
        data[f"{mode}_{key}"] = value
    tip_drift = (data[f"{mode}_tip"][-1] - data[f"{mode}_tip"][0]) * 1e3
    print(f"{mode:5s} offset {(offset * 1e3).round(0)} mm  rot {data[f'{mode}_rot'][-1]:.2f} deg  "
          f"dir0 {data[f'{mode}_dir0']:.1f} deg  drift {tip_drift.round(1)} mm")
    acc = data[f"{mode}_acc"]
    tilt = np.degrees(np.arctan2(acc[:, 2], acc[:, 0]))
    print(f"      acc tilt in xz (deg) start {tilt[0]:.2f} mid {tilt[len(tilt) // 2]:.2f} end {tilt[-1]:.2f}  "
          f"|a| start {np.linalg.norm(acc[0]):.3f} end {np.linalg.norm(acc[-1]):.3f}  ay0 {acc[0, 1]:.4f}")
web = {"lambda": lam.round(4).tolist(), "names": [str(n) for n in data["names"]],
       "perc_y_offset": data["perc_y_offset"].round(5).tolist()}
for mode in offsets:
    web[mode] = {"offset": data[f"{mode}_offset"].round(5).tolist(), "progress": data[f"{mode}_progress"].round(6).tolist(),
                 "rot": data[f"{mode}_rot"].round(4).tolist(), "q": data[f"{mode}_q"].round(5).tolist()}
    for key in ("chain", "tip", "axis", "acc"):
        web[mode][key] = data[f"{mode}_{key}"][..., [0, 2]].round(5).tolist()
out = Path(__file__).resolve().parents[1] / "src" / "models" / "piper.json"
out.write_text(json.dumps(web, separators=(",", ":")))
print("saved", out, f"{out.stat().st_size / 1e3:.0f} kB")
print("Lambda (vx, vz, wy):", lam[np.ix_([0, 2, 4], [0, 2, 4])].round(3))
print("percussion offset for y force (mm):", (data["perc_y_offset"] * 1e3).round(0))
