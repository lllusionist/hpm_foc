"""生成"已知误差"的合成录波, 用来验证 foc_wave_replay.py 是否可信.

思路: 我先按理想 PMSM 造一段已知工况 (转速、Iq、磁链), 再人为注入
已知的误差 (电流偏置 / 角度偏置 / 电压比例), 输出成固件同格式的 CSV。
回放工具如果正确, 就应该把这几个已知量原样报出来。

用法:
    python foc_wave_synth.py out.csv --rps 1.0 --fs 5000 \
        --i-off 0.04 --ang-err 20
    python foc_wave_replay.py out.csv --replay --fit
"""

import argparse
import math

import numpy as np

R_TRUE = 0.039164
L_TRUE = 2.6401e-06
LAM_TRUE = 0.836e-03
PP = 14
FULL_NCH = 51


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--rps", type=float, default=1.0, help="机械转速")
    ap.add_argument("--fs", type=float, default=5000.0)
    ap.add_argument("--sec", type=float, default=0.5)
    ap.add_argument("--iq", type=float, default=0.80)
    ap.add_argument("--i-off", type=float, default=0.0,
                    help="A 相加 +i_off, C 相加 -i_off (差模偏置)")
    ap.add_argument("--ang-err", type=float, default=0.0,
                    help="NFO 角相对真值的固定偏差 (deg)")
    ap.add_argument("--vbus", type=float, default=24.0)
    args = ap.parse_args()

    w = 2.0 * math.pi * args.rps * PP
    n = int(args.sec * args.fs)
    t = np.arange(n) / args.fs
    th = w * t
    iq = args.iq

    # 真实相电流: 电流矢量定向在 q 轴 (iα=-I·sinθ, iβ=I·cosθ)
    ial = -iq * np.sin(th)
    ibe = iq * np.cos(th)
    ia = ial
    ib = -0.5 * ial + (math.sqrt(3.0) / 2.0) * ibe
    ic = -0.5 * ial - (math.sqrt(3.0) / 2.0) * ibe

    # 物理电压只由真实电流决定 (偏置是"读数误差", 不改变物理量)
    psi_a = L_TRUE * ia + LAM_TRUE * np.cos(th)
    psi_b = L_TRUE * ib + LAM_TRUE * np.sin(th)
    va = R_TRUE * ia - w * psi_b
    vb = R_TRUE * ib + w * psi_a
    vd = va * np.cos(th) + vb * np.sin(th)
    vq = -va * np.sin(th) + vb * np.cos(th)

    # 录波里的电流 += 差模偏置 (A 相 +off, C 相 -off)
    ia = ia + args.i_off
    ic = ic - args.i_off

    err = math.radians(args.ang_err)
    nph = th + err                  # NFO 角 = 真值 + 已知偏差
    enc = th                        # 编码器 = 真值

    a = np.full((n, FULL_NCH + 1), np.nan)
    a[:, 0] = t
    a[:, 1 + 0] = ia
    a[:, 1 + 1] = ib
    a[:, 1 + 2] = ic
    a[:, 1 + 3] = 0.0               # Id
    a[:, 1 + 4] = iq                # Iq
    a[:, 1 + 9] = args.vbus
    a[:, 1 + 12] = vd
    a[:, 1 + 13] = vq
    a[:, 1 + 14] = enc
    a[:, 1 + 15] = w
    a[:, 1 + 16] = ia + ib + ic
    a[:, 1 + 25] = nph
    a[:, 1 + 26] = w
    a[:, 1 + 28] = LAM_TRUE
    a[:, 1 + 29] = 1.0
    a[:, 1 + 39] = 4.0              # 段标记: NFO

    np.savetxt(args.out, a, delimiter=",", header="t," + ",".join(
        f"ch{i}" for i in range(FULL_NCH)), comments="")
    print(f"已生成 {args.out}: {n} 帧 @ {args.fs:.0f}Hz, "
          f"{args.rps:.2f} rps ({w / 2 / math.pi:.1f}Hz 电), "
          f"Iq={iq:.2f}A, 差模偏置={args.i_off * 1000:+.0f}mA, "
          f"角度偏差={args.ang_err:+.1f}°")


if __name__ == "__main__":
    main()
