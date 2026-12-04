"""实测相电压经硬件 RC 后直接喂 NFO 的角差评估.

硬件 (原理图 2026-11-25 核对)
-----------------------------
    相端 -- R84 10k -- R91 10k -- VA -- R99 1k -- GND
    VA 另有 D15 钳位 3V3, C75 1uF 对地。

    DIVIDER = 21 : 1
    R_eq    = 20k ∥ 1k = 952 ohm
    tau     = 952 ohm × 1uF = 0.952 ms
    fc      = 1/(2*pi*tau) = 167 Hz

关键: fc 正好压在电机工作频段 (8 rps -> 14 对极 -> 112 Hz 电频率)。
所以实测电压不是一个"带标度误差的真值", 而是一个**随转速变化的
一阶低通输出**: 幅度衰减 + 相位滞后都随电频率变化。

本脚本回答三件事
----------------
1. 直接拿 RC 输出喂 NFO, 角差有多大 (扫 1~12 rps);
2. 用已知 tau 做正交补偿 v_true = v + j*w*tau*v, 能否救回来;
3. tau 有 ±10/20% 容差时, 补偿后还剩多少残差。

用法: python tools/foc_vsrc_rc_eval.py
"""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from foc_nfo_offline import (  # noqa: E402
    LAM_TRUE,
    L_TRUE,
    Nfo,
    R_TRUE,
    TWO_PI,
    wrap,
)

R_SER = 20e3
R_BOT = 1e3
C_FILT = 1e-6
DIVIDER = (R_SER + R_BOT) / R_BOT
R_EQ = R_SER * R_BOT / (R_SER + R_BOT)
TAU = R_EQ * C_FILT
FC = 1.0 / (TWO_PI * TAU)
DT = 50e-6          # 20 kHz 电流环
POLE_PAIRS = 14


def rc_mag_phase(f_elec, tau=TAU):
    w = TWO_PI * f_elec
    mag = 1.0 / math.hypot(1.0, w * tau)
    ph = -math.degrees(math.atan(w * tau))
    return mag, ph


def run(elec_hz, mode="ideal", tau=TAU, tau_comp=None, scale=1.0,
        iq=0.8, id_=0.0, seconds=1.5, skip=0.7):
    """mode: ideal | rc | comp | mag_only

    scale: 电压标度误差 (例如 16/21 表示用错分压比)
    """
    w = TWO_PI * elec_hz
    obs = Nfo(R_TRUE, L_TRUE, LAM_TRUE, period=DT,
              seed_phase=0.0, seed_vel=w)
    if tau_comp is None:
        tau_comp = tau
    alpha = 1.0 - math.exp(-DT / tau)
    va_f = vb_f = 0.0
    errs, mags = [], []
    theta = 0.0
    n = int(seconds / DT)
    n0 = int(skip / DT)

    for k in range(n):
        c, s = math.cos(theta), math.sin(theta)
        i_a = id_ * c - iq * s
        i_b = id_ * s + iq * c
        psi_a = L_TRUE * i_a + LAM_TRUE * c
        psi_b = L_TRUE * i_b + LAM_TRUE * s
        v_a = R_TRUE * i_a - w * psi_b
        v_b = R_TRUE * i_b + w * psi_a

        if mode == "ideal":
            vaf, vbf = v_a * scale, v_b * scale
        else:
            va_f += alpha * (v_a - va_f)
            vb_f += alpha * (v_b - vb_f)
            if mode == "rc":
                vaf, vbf = va_f * scale, vb_f * scale
            elif mode == "comp":
                v0a, v0b = va_f, vb_f
                vaf = (v0a - w * tau_comp * v0b) * scale
                vbf = (v0b + w * tau_comp * v0a) * scale
            elif mode == "mag_only":
                g = math.hypot(1.0, w * tau)
                vaf, vbf = va_f * g * scale, vb_f * g * scale
            else:
                raise ValueError(mode)

        obs.step(vaf, vbf, i_a, i_b)
        theta = wrap(theta + w * DT)
        if k >= n0:
            errs.append(abs(wrap(obs.phase - theta)))
            mags.append(obs.flux_magnitude)

    errs.sort()
    mags.sort()
    return (math.degrees(errs[len(errs) // 2]),
            math.degrees(errs[-1]),
            mags[len(mags) // 2] * 1e3)


def table_main():
    print("=== 1) 直接喂 RC 电压 vs 正交补偿 (Iq=0.8A, 空载) ===")
    print("  rps   fe(Hz)   |H|     ∠H      ideal   rc直接   +正交补偿  +仅补幅值")
    for rps in (1, 2, 3, 5, 8, 12):
        fe = rps * POLE_PAIRS
        mag, ph = rc_mag_phase(fe)
        e_ideal, _, _ = run(fe, "ideal")
        e_rc, _, f_rc = run(fe, "rc")
        e_cp, _, f_cp = run(fe, "comp")
        e_mg, _, _ = run(fe, "mag_only")
        print("  %2d   %6.1f   %.3f  %+6.1f   %5.1f°   %5.1f°    %5.1f°     %5.1f°"
              % (rps, fe, mag, ph, e_ideal, e_rc, e_cp, e_mg))
    print("  磁链: RC 直接 %.3f mWb, 补偿后 %.3f mWb (真值 %.3f)"
          % (f_rc, f_cp, LAM_TRUE * 1e3))
    print()


def table_tau_tolerance():
    print("=== 2) tau 容差对补偿残差的影响 (8 rps / 112 Hz) ===")
    print("  tau 偏差   tau(ms)   补偿后角差   残差相位(理论)")
    fe = 8 * POLE_PAIRS
    for d in (-0.20, -0.10, 0.0, 0.10, 0.20):
        tc = TAU * (1.0 + d)
        e, _, _ = run(fe, "comp", tau_comp=tc)
        w = TWO_PI * fe
        resid = math.degrees(math.atan(w * tc) - math.atan(w * TAU))
        print("  %+5.0f%%     %.3f      %5.1f°       %+5.1f°"
              % (d * 100, tc * 1e3, e, resid))
    print()


def table_divider():
    print("=== 3) 分压比系数错误 (16 vs 21) 的影响 ===")
    print("  rps   用 16 (偏低 24%)   用 21 (正确)")
    for rps in (3, 8):
        fe = rps * POLE_PAIRS
        e_wrong, _, f_wrong = run(fe, "ideal", scale=16.0 / 21.0)
        e_right, _, f_right = run(fe, "ideal", scale=1.0)
        print("  %2d      %5.1f° / %.3f mWb    %5.1f° / %.3f mWb"
              % (rps, e_wrong, f_wrong, e_right, f_right))
    print("  -> 标度误差对角度不敏感, 但磁链直接按比例缩水; 遥测 Va/Vb/Vc")
    print("     也会低 24%, 这正是之前 VOFA 上相电压看着偏小的原因。")
    print()


def table_low_speed_id():
    print("=== 4) 低速用实测电压辨识死区/压降的可行性 ===")
    print("  RC 在低速几乎不引入幅相误差, 可以做\"实测 - 重建\"的直流差辨识:")
    for rps in (1, 2):
        fe = rps * POLE_PAIRS
        mag, ph = rc_mag_phase(fe)
        e_rc, _, _ = run(fe, "rc")
        e_id, _, _ = run(fe, "ideal")
        print("  %d rps (%.0f Hz): |H|=%.4f, ∠H=%+.1f°, 角差贡献 %.1f°"
              % (rps, fe, mag, ph, e_rc - e_id))
    print("  -> 1 rps 时 RC 只带来 %.1f° 相位, 0.3V 量级的死区误差投影误差"
          % (abs(rc_mag_phase(POLE_PAIRS)[1])))
    print("     约 sin(4.8°)=8%%, 即 0.024V —— 足以把死区补偿标定准。")
    print()


if __name__ == "__main__":
    print()
    print("实测相电压 RC 网络评估 (R84/R91=10k, R99=1k, C75=1uF)")
    print("=" * 76)
    print("  分压比 = %.0f : 1,  R_eq = %.0f ohm,  tau = %.3f ms,  fc = %.1f Hz"
          % (DIVIDER, R_EQ, TAU * 1e3, FC))
    print("  注: 14 对极, 1 rps 对应 %.0f Hz 电频率" % POLE_PAIRS)
    print()
    table_main()
    table_tau_tolerance()
    table_divider()
    table_low_speed_id()
