"""用台架统计量标定观测器噪声, 再在标定噪声下扫参数.

问题
----
2026-11-25 台架 I-f 阶段 (80Hz, 5A) 实测:
    nfoerr  均值 +9.5°   std 7.0°   (-8.1 ~ +23.9)
    flux    均值 0.844   std 0.075 mWb  (真值 0.836)
    vel_diff(NFO速-I-f速)  std 46 rad/s
接管后 ~110ms 磁链崩到 2.257 mWb、角度 -90°, 随后过流。

仿真里观测器是理想的 (nfoerr 1.5°), 复现不出这个噪声水平, 也就无法
判断"该改观测器参数还是改别处"。这里反过来做:

  1. 用理想 PMSM 解析电压/电流做观测器输入;
  2. 叠加"死区符号误差 + 白噪声", 扫噪声幅值, 找到能复现
     nfoerr std≈7.0° / flux std≈0.075mWb 的标定点;
  3. 在标定噪声下扫 radial_bw 与 PLL 带宽, 看哪个组合噪声最小
     (且不牺牲收敛速度)。

噪声模型为什么是"死区 + 白噪声"而不是别的:
  - 死区/管压降是与电流符号相关的方波误差, 主要贡献**均值**偏差
    (实测 9.5°), 基波分量约 4/π·Vdead;
  - 电流采样量化、Vbus 纹波、占空比量化是**随机**误差, 贡献 std;
  - 两者在观测器里都表现为积分漂移, 必须分开。

用法:
    python foc_nfo_noise_sweep.py            # 标定 + 扫参
    python foc_nfo_noise_sweep.py --calib    # 只做噪声标定
"""

import argparse
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from foc_nfo_offline import Nfo  # noqa: E402

TWO_PI = 2.0 * math.pi
DT = 50.0e-6

R_TRUE = 0.039164
L_TRUE = 2.6401e-06
LAM_TRUE = 0.836e-03

# 台架 I-f 工况
F_ELEC = 80.0
OMEGA = TWO_PI * F_ELEC
I_IF = 5.0
DELTA_DEG = 69.0          # 负载角 (控制角超前转子)

# 台架实测统计量 (标定目标)
TGT_ERR_STD_DEG = 7.0
TGT_FLUX_STD_MWb = 0.075


def gen_ideal(n, delta):
    """生成 I-f 稳态的理想 αβ 电压/电流与转子角.

    电流在控制帧是 (0, I): i_αβ = I·(-sinθc, cosθc)
    转子 θr = θc - δ
    电压 v = R·i + L·di/dt + ωλ·(-sinθr, cosθr)
    """
    out = []
    thc = 0.0
    thr = -delta
    w = OMEGA
    for _ in range(n):
        c, s = math.cos(thc), math.sin(thc)
        cr, sr = math.cos(thr), math.sin(thr)
        ia, ib = -I_IF * s, I_IF * c
        dia, dib = -I_IF * w * c, I_IF * w * s
        va = R_TRUE * ia + L_TRUE * dia - w * LAM_TRUE * sr
        vb = R_TRUE * ib + L_TRUE * dib + w * LAM_TRUE * cr
        out.append((va, vb, ia, ib, thr))
        thc = (thc + w * DT) % TWO_PI
        thr = (thr + w * DT) % TWO_PI
    return out


def dead_ab(ia, ib, vdead):
    """每相 ±vdead 的符号误差 -> αβ (Clarke)."""
    ic = -(ia + ib)
    ea = vdead * (1.0 if ia > 0 else -1.0)
    eb = vdead * (1.0 if ib > 0 else -1.0)
    ec = vdead * (1.0 if ic > 0 else -1.0)
    return (2 * ea - eb - ec) / 3.0, (eb - ec) / math.sqrt(3.0)


def run_case(data, sigma, vdead, radial_bw, pll_hz, skip=0.30):
    """返回 (nfoerr均值°, nfoerr std°, flux均值mWb, flux std mWb)."""
    rnd = random.Random(12345)
    n = len(data)
    n0 = int(skip / DT)
    obs = Nfo(R_TRUE, L_TRUE, LAM_TRUE, period=DT,
              seed_phase=data[0][4], seed_vel=OMEGA,
              radial_bw=radial_bw, pll_hz=pll_hz)
    errs, flux, vel = [], [], []
    for k in range(n):
        va, vb, ia, ib, thr = data[k]
        da, db = dead_ab(ia, ib, vdead)
        na = rnd.gauss(0.0, sigma) if sigma > 0 else 0.0
        nb = rnd.gauss(0.0, sigma) if sigma > 0 else 0.0
        obs.step(va + da + na, vb + db + nb, ia, ib)
        if k >= n0:
            e = (obs.phase - thr + math.pi) % TWO_PI - math.pi
            errs.append(math.degrees(e))
            flux.append(obs.flux_magnitude * 1e3)
            vel.append(obs.phase_vel)
    m = sum(errs) / len(errs)
    ve = sum((x - m) ** 2 for x in errs) / len(errs)
    mf = sum(flux) / len(flux)
    vf = sum((x - mf) ** 2 for x in flux) / len(flux)
    mv = sum(vel) / len(vel)
    vv = sum((x - mv) ** 2 for x in vel) / len(vel)
    return m, math.sqrt(ve), mf, math.sqrt(vf), math.sqrt(vv)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--calib", action="store_true")
    ap.add_argument("--seconds", type=float, default=1.2)
    args = ap.parse_args()

    delta = math.radians(DELTA_DEG)
    n = int(args.seconds / DT)
    data = gen_ideal(n, delta)

    print("工况: %.0f Hz 电频率, I=%.1fA, δ=%.0f°, 输入噪声模型 = 死区 + 白噪声"
          % (F_ELEC, I_IF, DELTA_DEG))
    print("台架目标: nfoerr 均值 +9.5° / std 7.0°, flux 0.844 / std 0.075 mWb\n")

    # --- 1. 标定: 死区给均值, 噪声给 std ---
    print("一. 噪声标定 (radial=1.0Hz, PLL=45Hz, 固件当前值)")
    print("%9s %9s %10s %10s %10s %10s" % (
        "Vdead", "sigma(V)", "err均值°", "err std°", "flux均值", "flux std"))
    best = None
    for vdead in (0.00, 0.04, 0.08, 0.12):
        for sigma in (0.0, 0.01, 0.02, 0.04, 0.08):
            m, e, mf, f, vv = run_case(data, sigma, vdead, 1.0, 45.0)
            score = abs(e - TGT_ERR_STD_DEG) / TGT_ERR_STD_DEG + \
                abs(f - TGT_FLUX_STD_MWb) / TGT_FLUX_STD_MWb + \
                abs(m - 9.5) / 9.5
            print("%9.3f %9.3f %10.1f %10.2f %10.3f %10.4f" %
                  (vdead, sigma, m, e, mf, f))
            if best is None or score < best[0]:
                best = (score, vdead, sigma, m, e, mf, f)
    _, vd, sg, m0, e0, mf0, f0 = best
    print("\n最佳标定: Vdead=%.3f V, sigma=%.3f V -> err %+.1f°±%.1f°, "
          "flux %.3f±%.3f mWb" % (vd, sg, m0, e0, mf0, f0))

    if args.calib:
        return

    # --- 2. 在标定噪声下扫观测器参数 ---
    print("\n二. 扫观测器参数 (噪声固定在标定值)")
    print("  目标: err std 越小越好; 同时看均值是否被压下来")
    print("%10s %8s %10s %10s %10s %10s %10s" % (
        "radial_Hz", "PLL_Hz", "err均值°", "err std°", "flux均值", "flux std",
        "vel std"))
    rows = []
    for rb in (1.0, 2.0, 3.0, 5.0, 8.0):
        for ph in (45.0, 30.0, 25.0, 20.0, 15.0):
            m, e, mf, f, vv = run_case(data, sg, vd, rb, ph)
            print("%10.1f %8.0f %10.1f %10.2f %10.3f %10.3f %10.4f" %
                  (rb, ph, m, e, mf, f, vv))
            rows.append((e, m, f, rb, ph))
    rows.sort()
    print("\n按 err std 排序前 5:")
    for e, m, f, rb, ph in rows[:5]:
        print("  radial=%.1fHz PLL=%.0fHz -> err %+.1f°±%.2f°, flux std %.4f"
              % (rb, ph, m, e, f))
    print("\n当前固件: radial=1.0Hz PLL=45Hz")


if __name__ == "__main__":
    main()
