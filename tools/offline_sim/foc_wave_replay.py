"""录波离线解析 / 观测器回放 (T2-0 + T2-1).

背景 (重要): 遥测是 200Hz, 而 8rps 时电频率已 114.7Hz —— 低于奈奎斯特,
角度通道(nfo_phase / encoder phase)在录波里是**严重混叠**的, 直接插值回放
必然错 (实测会得到 90°+ 的假误差和 4 倍假磁链)。

所以这里不插值, 而是**用已知电频率做正弦拟合重建基波**:
  - 电频率 ω 从 nfo_phase_vel 取中位 (它是速度, 不混叠);
  - 角度用"减去 ωt 再解卷绕"恢复连续值 (斜率已知, 解卷绕唯一);
  - 电流/电压的 αβ 分量拟合成 A·cos(ωt)+B·sin(ωt)+C, 再合成到
    REPLAY_HZ 回放 —— 相当于"平均模型", 保留观测器真正要跟踪的基波。

用法:
    python foc_wave_replay.py <csv>                 # 统计解析
    python foc_wave_replay.py <csv> --replay        # 观测器回放
    python foc_wave_replay.py <csv> --replay --fit  # 反推等效输入误差
    python foc_wave_replay.py <csv> --state IF
"""

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from foc_nfo_offline import Nfo, LAM_TRUE, R_TRUE, L_TRUE  # noqa: E402

SAMPLE_HZ = 200.0
REPLAY_HZ = 5000.0
DT = 1.0 / REPLAY_HZ

CH_IA, CH_IB, CH_IC = 0, 1, 2
CH_ID, CH_IQ = 3, 4
CH_VD, CH_VQ = 12, 13
CH_ENC, CH_ENC_VEL = 14, 15
CH_ISUM = 16
CH_ERR = 20
CH_NPHASE, CH_NVEL = 25, 26
CH_NFLUX, CH_NVALID = 28, 29
CH_STATE = 39
CH_VBUS = 9

STATE_CODE = {"NFO": 4, "IF": 2, "ALIGN": 1}
TWO_PI = 2.0 * math.pi


def wrap(x):
    return (x + math.pi) % TWO_PI - math.pi


def cget(a, ch):
    if a.shape[1] <= ch + 1:
        return None
    x = a[:, ch + 1]
    return x if np.any(np.isfinite(x)) else None


def longest_segment(states, code):
    best, start = (0, 0), None
    for i, s in enumerate(states):
        ok = s is not None and abs(s - code) < 0.5
        if ok and start is None:
            start = i
        elif not ok and start is not None:
            if i - start > best[1] - best[0]:
                best = (start, i)
            start = None
    if start is not None and len(states) - start > best[1] - best[0]:
        best = (start, len(states))
    return best


def unwrap_with_freq(phase, w, t):
    """已知角速度时精确解卷绕: 先减掉 ωt, 残余量很小, 再常规 unwrap."""
    r = np.unwrap(np.array([wrap(p - w * tt) for p, tt in zip(phase, t)]))
    return w * t + r


def fit_sin(t, y, w):
    """最小二乘拟合 A·cos(ωt) + B·sin(ωt) + C."""
    m = np.column_stack([np.cos(w * t), np.sin(w * t), np.ones_like(t)])
    coef, *_ = np.linalg.lstsq(m, y, rcond=None)
    return float(coef[0]), float(coef[1]), float(coef[2])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--state", default="NFO", choices=list(STATE_CODE))
    ap.add_argument("--replay", action="store_true")
    ap.add_argument("--fit", action="store_true")
    ap.add_argument("--fs", type=float, default=SAMPLE_HZ,
                    help="录波采样率 (固件遥测 200Hz; 合成/突发录制可更高)")
    args = ap.parse_args()

    a = np.genfromtxt(args.csv, delimiter=",", skip_header=1)
    st = cget(a, CH_STATE)
    i0, i1 = longest_segment(list(st) if st is not None else [None] * len(a),
                             STATE_CODE[args.state])
    if i1 - i0 < 8:
        raise SystemExit(f"没有长度足够的 {args.state} 段 ({i1 - i0} 帧)")

    seg = slice(i0, i1)
    fs = args.fs
    t = np.arange(i1 - i0) / fs
    print(f"文件 {os.path.basename(args.csv)}  段 {i0}..{i1} "
          f"({i1 - i0} 帧 ≈ {t[-1]:.2f}s @ {fs:.0f}Hz)")

    nvel = cget(a, CH_NVEL)
    if nvel is None:
        raise SystemExit("缺少 nfo_phase_vel, 无法确定电频率")
    w = float(np.median(nvel[seg]))
    f_elec = w / TWO_PI
    fs_ratio = fs / max(f_elec, 1e-6)
    print(f"电频率 {f_elec:.1f} Hz ({f_elec / 14:.2f} rps 机械); "
          f"采样率/电频率 = {fs_ratio:.2f}")
    if fs_ratio < 3.0:
        print(f"  !! 采样率不足: {fs:.0f}Hz 对 {f_elec:.0f}Hz 信号低于奈奎斯特, "
              f"角度与电流都已混叠, 无法回放。")
        print("     需要 >=3 倍电频率 (即转速越低越好, <=2rps 时 200Hz 够用),")
        print("     或者给固件加 20kHz 突发录制 (RAM 缓存后再整包上传)。")
        print("     本次只输出统计解析, 跳过回放。")
        return

    ia, ib, ic = cget(a, CH_IA), cget(a, CH_IB), cget(a, CH_IC)
    if any(x is None for x in (ia, ib, ic)):
        raise SystemExit("缺少三相电流通道")
    i_al = (2 * ia[seg] - ib[seg] - ic[seg]) / 3.0
    i_be = (ib[seg] - ic[seg]) / math.sqrt(3.0)

    print("\n=== 统计解析 ===")
    print(f"  电流幅值 |Iαβ| 中位 {np.median(np.hypot(i_al, i_be)):.2f} A "
          f"(Iq 中位 {np.median(cget(a, CH_IQ)[seg]):.2f} A)")

    enc = cget(a, CH_ENC)
    nph = cget(a, CH_NPHASE)
    th_e = th_n = None
    if enc is not None and nph is not None:
        th_e = unwrap_with_freq(enc[seg], w, t)
        th_n = unwrap_with_freq(nph[seg], w, t)
        d = np.array([wrap(x) for x in (th_n - th_e)])
        print(f"  NFO-编码器 角差: 中位 {math.degrees(np.median(d)):+.1f}° "
              f"std {math.degrees(np.std(d)):.1f}° "
              f"范围 [{math.degrees(np.min(d)):+.0f}°, "
              f"{math.degrees(np.max(d)):+.0f}°]")

    fl = cget(a, CH_NFLUX)
    if fl is not None:
        print(f"  磁链估计 中位 {np.median(fl[seg]) * 1e3:.3f} mWb "
              f"(真值 {LAM_TRUE * 1e3:.3f}), std {np.std(fl[seg]) * 1e3:.3f}")
    isum = cget(a, CH_ISUM)
    if isum is not None:
        print(f"  三相和 isum 中位 {np.median(np.abs(isum[seg])) * 1e3:.1f} mA "
              f"(理想 0; 只反映三路零偏之和, 共模部分不影响 Clarke)")

    if not args.replay:
        return

    # ---- 正弦拟合重建基波 ----
    ai = fit_sin(t, i_al, w)
    bi = fit_sin(t, i_be, w)
    # 拟合质量: 残差 RMS / 基波幅值。>20% 说明这段录波不是稳态正弦
    # (丢帧、转速在变、或 ω 取得不准), 回放结果不可信。
    for nm, y, c in (("iα", i_al, ai), ("iβ", i_be, bi)):
        pred = c[0] * np.cos(w * t) + c[1] * np.sin(w * t) + c[2]
        res = float(np.sqrt(np.mean((y - pred) ** 2)))
        amp = math.hypot(c[0], c[1])
        print(f"  拟合质量 {nm}: 残差 {res:.3f} A / 幅值 {amp:.2f} A "
              f"= {100 * res / max(amp, 1e-9):.1f}%")
        if res > 0.2 * max(amp, 1e-9):
            print("    !! 残差过大, 后面的回放仅供参考")
    vd = float(np.median(cget(a, CH_VD)[seg]))
    vq = float(np.median(cget(a, CH_VQ)[seg]))

    th_ctrl0 = float(nph[seg][0])
    nrep = int(t[-1] / DT)
    tr = np.arange(nrep) * DT
    ia_r = ai[0] * np.cos(w * tr) + ai[1] * np.sin(w * tr) + ai[2]
    ib_r = bi[0] * np.cos(w * tr) + bi[1] * np.sin(w * tr) + bi[2]
    th_r = w * tr + th_ctrl0
    va_r = vd * np.cos(th_r) - vq * np.sin(th_r)
    vb_r = vd * np.sin(th_r) + vq * np.cos(th_r)

    th_enc_r = None
    if th_e is not None:
        off = wrap(th_e[0] - th_ctrl0)
        th_enc_r = th_r + off

    def run(i_off=(0.0, 0.0), v_scale=1.0, use_enc=False):
        obs = Nfo(R_TRUE, L_TRUE, LAM_TRUE, period=DT,
                  seed_phase=th_ctrl0, seed_vel=w)
        errs, mags = [], []
        for k in range(nrep):
            obs.step(v_scale * va_r[k], v_scale * vb_r[k],
                     ia_r[k] + i_off[0], ib_r[k] + i_off[1])
            if k > nrep // 5:
                ref = th_enc_r[k] if use_enc else th_r[k]
                errs.append(abs(wrap(obs.phase - ref)))
                mags.append(obs.flux_magnitude)
        return errs, mags

    print(f"\n=== 观测器回放 (基波重建 @ {REPLAY_HZ:.0f}Hz) ===")
    e, m = run()
    print(f"  vs 控制角: 中位 {math.degrees(np.median(e)):.1f}°  "
          f"磁链 {np.median(m) * 1e3:.3f} mWb  "
          f"(这两项应≈0/≈真值, 否则说明录波或重建有问题)")
    e2 = e
    if th_enc_r is not None:
        e2, m2 = run(use_enc=True)
        print(f"  vs 编码器: 中位 {math.degrees(np.median(e2)):.1f}°  "
              f"95% {math.degrees(np.percentile(e2, 95)):.1f}°  "
              f"磁链 {np.median(m2) * 1e3:.3f} mWb")

    if args.fit:
        print("\n  电压增益扫描 (v_fed = k·v_cmd):")
        for k in (0.90, 0.95, 1.00, 1.05, 1.10):
            ek, _ = run(v_scale=k, use_enc=True)
            print(f"    k={k:.2f} -> {math.degrees(np.median(ek)):5.1f}°")
        print("\n  等效电流偏置扫描 (mA, 加到 iα/iβ):")
        print("    iβ\\iα " + "".join(f"{x:>7d}" for x in range(-60, 61, 20)))
        best = (1e9, 0, 0)
        for ob in range(-60, 61, 20):
            row = ""
            for oa in range(-60, 61, 20):
                ek, _ = run(i_off=(oa * 1e-3, ob * 1e-3), use_enc=True)
                v = math.degrees(np.median(ek))
                row += f"{v:7.1f}"
                if v < best[0]:
                    best = (v, oa, ob)
            print(f"    {ob:+4d} {row}")
        print(f"    -> 最小 {best[0]:.1f}° @ iα={best[1]:+d} mA, "
              f"iβ={best[2]:+d} mA")


if __name__ == "__main__":
    main()
