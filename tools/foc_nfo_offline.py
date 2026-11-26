"""NFO 观测器离线复现与参数敏感度扫描 (T2-1).

目的: 回答"角差 11°/56° 到底由什么造成"。把固件里的 nfo.c 逐行搬到
Python, 用理想 PMSM 的解析电压/电流做输入, 就能把三类误差来源分开:

  A. 参数误差 (R / L / lambda 与真实值不符)
  B. 输入误差 (电压重建、电流标度)
  C. PLL / 径向环的动态

判据: 稳态角差(电角度). 0 表示该因素不贡献误差。

用法:
    python foc_nfo_offline.py                # 扫 lambda / R / L
    python foc_nfo_offline.py --gain         # 另扫径向环带宽
"""

import argparse
import math

TWO_PI = 2.0 * math.pi

# --- 固件常量 (与 nfo.h / nfo.c 保持一致) ---
PLL_DIVIDER = 4
PLL_NATURAL_HZ = 45.0
PLL_DAMPING = 0.70710678118
PLL_SPEED_FILTER_HZ = 200.0
RADIAL_BANDWIDTH_HZ = 1.0

# --- 台架实测真值 (5210) ---
R_TRUE = 0.039164
L_TRUE = 2.6401e-06
LAM_TRUE = 0.836e-03      # 标定实测磁链
LAM_CFG = 0.68635e-03     # 固件当前配置 (FOCFG 里 LAM=0.00068635)
DT = 25.0e-06             # 40kHz


def wrap(x):
    x = (x + math.pi) % TWO_PI - math.pi
    return x


class Nfo:
    """nfo.c 的逐行移植."""

    def __init__(self, r, l, lam, period=DT, max_speed=1.0e5,
                 seed_phase=0.0, seed_vel=0.0, v_a=0.0, v_b=0.0,
                 i_a=0.0, i_b=0.0, radial_bw=RADIAL_BANDWIDTH_HZ,
                 pll_hz=PLL_NATURAL_HZ, pll_divider=PLL_DIVIDER):
        self.r = r
        self.l = l
        self.lam = lam
        self.flux_squared = lam * lam
        self.flux_inverse = 1.0 / lam
        self.radial_gain = (TWO_PI * radial_bw) / (2.0 * self.flux_squared)
        self.integrator_gain = 0.5 * period
        self.period = period
        self.speed_limit = max_speed
        self.pll_divider_max = pll_divider
        self.pll_dt = pll_divider * period
        wc = TWO_PI * pll_hz
        self.pll_kp = 2.0 * PLL_DAMPING * wc
        self.pll_ki = wc * wc
        tau = 1.0 / (TWO_PI * PLL_SPEED_FILTER_HZ)
        self.pll_speed_filter_gain = self.pll_dt / (tau + self.pll_dt)

        self.flux_alpha = l * i_a + lam * math.cos(seed_phase)
        self.flux_beta = l * i_b + lam * math.sin(seed_phase)
        self.derivative_alpha = v_a - r * i_a
        self.derivative_beta = v_b - r * i_b
        self.phase = wrap(seed_phase)
        self.phase_vel = seed_vel
        self.pll_integral = seed_vel
        self.cosine = math.cos(seed_phase)
        self.sine = math.sin(seed_phase)
        self.flux_magnitude = lam
        self.pll_divider = 0
        self.valid = abs(seed_vel) >= TWO_PI * 10.0

    def step(self, v_a, v_b, i_a, i_b):
        cf_a = self.l * i_a
        cf_b = self.l * i_b
        mf_a = self.flux_alpha - cf_a
        mf_b = self.flux_beta - cf_b
        radial_err = self.flux_squared - (mf_a * mf_a + mf_b * mf_b)
        d_a = v_a - self.r * i_a + self.radial_gain * mf_a * radial_err
        d_b = v_b - self.r * i_b + self.radial_gain * mf_b * radial_err
        f_a = self.flux_alpha + self.integrator_gain * (d_a + self.derivative_alpha)
        f_b = self.flux_beta + self.integrator_gain * (d_b + self.derivative_beta)

        self.flux_alpha, self.flux_beta = f_a, f_b
        self.derivative_alpha, self.derivative_beta = d_a, d_b
        mf_a = f_a - cf_a
        mf_b = f_b - cf_b
        self.flux_magnitude = math.hypot(mf_a, mf_b)
        self.cosine = mf_a * self.flux_inverse
        self.sine = mf_b * self.flux_inverse

        self.pll_divider += 1
        if self.pll_divider >= self.pll_divider_max:
            self.pll_divider = 0
            err = self.sine * math.cos(self.phase) - \
                self.cosine * math.sin(self.phase)
            integral = self.pll_integral + self.pll_ki * self.pll_dt * err
            self.pll_integral = max(-self.speed_limit,
                                    min(self.speed_limit, integral))
            speed = self.pll_integral + self.pll_kp * err
            speed = max(-self.speed_limit, min(self.speed_limit, speed))
            self.phase_vel -= self.pll_speed_filter_gain * \
                (self.phase_vel - speed)

        self.phase = wrap(self.phase + self.phase_vel * self.period)
        lo, hi = 0.5 * self.lam, 1.5 * self.lam
        self.valid = lo <= self.flux_magnitude <= hi and \
            abs(self.phase_vel) >= TWO_PI * 10.0


def run(n_elec_hz=114.7, iq=1.19, id_=0.0, r=None, l=None, lam=None,
        radial_bw=RADIAL_BANDWIDTH_HZ, seconds=1.0, skip=0.5):
    """理想 PMSM 稳态: 恒定 id/iq, 恒定电频率. 返回 (角差中位°, 磁链中位, 角差峰峰°)."""
    w = TWO_PI * n_elec_hz
    obs = Nfo(r if r is not None else R_TRUE,
              l if l is not None else L_TRUE,
              lam if lam is not None else LAM_CFG,
              seed_phase=0.0, seed_vel=w,
              radial_bw=radial_bw)
    n = int(seconds / DT)
    n0 = int(skip / DT)
    errs = []
    mags = []
    theta = 0.0
    for k in range(n):
        # 旋转坐标系 -> αβ (θ = 转子磁链角)
        c, s = math.cos(theta), math.sin(theta)
        i_a = id_ * c - iq * s
        i_b = id_ * s + iq * c
        # 稳态电压: v = R·i + dψ/dt, ψ = L·i + λ·e^{jθ}, dψ/dt = jω·ψ
        psi_a = L_TRUE * i_a + LAM_TRUE * c
        psi_b = L_TRUE * i_b + LAM_TRUE * s
        v_a = R_TRUE * i_a - w * psi_b
        v_b = R_TRUE * i_b + w * psi_a

        obs.step(v_a, v_b, i_a, i_b)
        theta = wrap(theta + w * DT)
        if k >= n0:
            errs.append(abs(wrap(obs.phase - theta)))
            mags.append(obs.flux_magnitude)

    errs = sorted(errs)
    mm = sorted(mags)
    return (math.degrees(errs[len(errs) // 2]),
            mm[len(mm) // 2] * 1e3,
            math.degrees(errs[-1]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gain", action="store_true")
    ap.add_argument("--speed", type=float, default=114.7)
    args = ap.parse_args()

    f = args.speed
    print(f"工况: {f:.1f} Hz 电频率 ({f / 14:.2f} rps), Iq=1.19A, Id=0, 理想电压输入")
    print(f"真值 R={R_TRUE:.5f} L={L_TRUE * 1e6:.2f}uH lambda={LAM_TRUE * 1e3:.3f}mWb\n")

    print("A. 磁链参数 (其余用真值) — 当前配置 %.3f mWb" % (LAM_CFG * 1e3))
    print(f"{'lambda(mWb)':>12}{'角差中位°':>11}{'估计磁链mWb':>13}{'角差峰峰°':>11}")
    for lam in (0.686, 0.75, 0.80, 0.836, 0.90, 1.00):
        e, m, pp = run(f, lam=lam * 1e-3)
        flag = "  <- 当前配置" if abs(lam - 0.686) < 1e-6 else ""
        print(f"{lam:12.3f}{e:11.2f}{m:13.3f}{pp:11.2f}{flag}")

    print("\nB. 相电阻参数 (lambda 用真值)")
    print(f"{'R(ohm)':>12}{'角差中位°':>11}{'角差峰峰°':>11}")
    for r in (0.0196, 0.0392, 0.0784, 0.1175):
        e, m, pp = run(f, r=r, lam=LAM_TRUE)
        print(f"{r:12.4f}{e:11.2f}{pp:11.2f}")

    print("\nC. 电感参数 (lambda 用真值)")
    print(f"{'L(uH)':>12}{'角差中位°':>11}{'角差峰峰°':>11}")
    for l in (1.3, 2.64, 5.3, 10.6):
        e, m, pp = run(f, l=l * 1e-6, lam=LAM_TRUE)
        print(f"{l:12.2f}{e:11.2f}{pp:11.2f}")

    print("\nD. 电压输入标度误差 (lambda/R/L 都用真值)")
    print("   模拟占空比重建时的增益偏差: v_fed = k * v_true")
    print(f"{'k':>8}{'角差中位°':>11}")
    for k in (0.90, 0.95, 1.00, 1.05, 1.10, 1.20, 2.00):
        e = run_scale(f, k)
        print(f"{k:8.2f}{e:11.2f}")

    if args.gain:
        print("\nE. 径向环带宽 (lambda 用当前配置 0.686)")
        print(f"{'BW(Hz)':>10}{'角差中位°':>11}{'角差峰峰°':>11}")
        for bw in (0.1, 0.5, 1.0, 5.0, 20.0):
            e, m, pp = run(f, lam=LAM_CFG, radial_bw=bw)
            print(f"{bw:10.2f}{e:11.2f}{pp:11.2f}")


def run_scale(n_elec_hz, k, seconds=1.0, skip=0.5):
    w = TWO_PI * n_elec_hz
    iq = 1.19
    obs = Nfo(R_TRUE, L_TRUE, LAM_TRUE, seed_phase=0.0, seed_vel=w)
    n, n0 = int(seconds / DT), int(skip / DT)
    errs = []
    theta = 0.0
    for i in range(n):
        c, s = math.cos(theta), math.sin(theta)
        i_a, i_b = -iq * s, iq * c
        psi_a = L_TRUE * i_a + LAM_TRUE * c
        psi_b = L_TRUE * i_b + LAM_TRUE * s
        v_a = k * (R_TRUE * i_a - w * psi_b)
        v_b = k * (R_TRUE * i_b + w * psi_a)
        obs.step(v_a, v_b, i_a, i_b)
        theta = wrap(theta + w * DT)
        if i >= n0:
            errs.append(abs(wrap(obs.phase - theta)))
    errs.sort()
    return math.degrees(errs[len(errs) // 2])


if __name__ == "__main__":
    main()


def run_closed_loop(eps0_deg=5.0, n_elec_hz=114.7, iq=1.19,
                    seconds=1.0, lam_cfg=None):
    """闭环自洽实验: 电压由"估计角"产生 (真实控制器就是这样).

    转速由外部维持 (转子惯量足够大 / 被 I-f 拖住), 电流环在**估计坐标系**
    里把电流控到 (0, iq)。于是真实电流 = (0,iq) 被 (θ_est-θ_true) 旋转。
    返回 ε = θ_est - θ_true 的时间轨迹 (度), 每 50ms 取一点。
    """
    w = TWO_PI * n_elec_hz
    lam_cfg = LAM_CFG if lam_cfg is None else lam_cfg
    eps = math.radians(eps0_deg)
    theta = 0.0
    obs = Nfo(R_TRUE, L_TRUE, lam_cfg, seed_phase=eps, seed_vel=w)
    traj = []
    n = int(seconds / DT)
    for k in range(n):
        theta_est = wrap(theta + eps)
        # 估计坐标系里的电流给定 (0, iq) -> 真实坐标系
        ce, se = math.cos(eps), math.sin(eps)
        i_d_true = -iq * se
        i_q_true = iq * ce
        c, s = math.cos(theta), math.sin(theta)
        i_a = i_d_true * c - i_q_true * s
        i_b = i_d_true * s + i_q_true * c
        # 物理稳态电压 (真实参数)
        psi_a = L_TRUE * i_a + LAM_TRUE * c
        psi_b = L_TRUE * i_b + LAM_TRUE * s
        v_a = R_TRUE * i_a - w * psi_b
        v_b = R_TRUE * i_b + w * psi_a

        obs.step(v_a, v_b, i_a, i_b)
        theta = wrap(theta + w * DT)
        eps = wrap(obs.phase - theta)
        if k % int(0.05 / DT) == 0:
            traj.append((k * DT, math.degrees(eps)))
    return traj


def run_voltage_error(v_err, n_elec_hz=114.7, iq=1.19, seconds=1.0, skip=0.5):
    """每相串一个 v_err*sign(i) 的电压误差 (死区 + MOS/二极管压降).

    观测器拿到的仍是"按占空比重建"的参考电压 (固件就是用补偿前的 base
    duty 重建的), 所以这个误差对它完全不可见 -> 直接变成角度偏差。
    """
    w = TWO_PI * n_elec_hz
    obs = Nfo(R_TRUE, L_TRUE, LAM_TRUE, seed_phase=0.0, seed_vel=w)
    n, n0 = int(seconds / DT), int(skip / DT)
    errs, mags = [], []
    theta = 0.0
    for k in range(n):
        c, s = math.cos(theta), math.sin(theta)
        i_a, i_b = -iq * s, iq * c
        i_c = -(i_a + i_b)
        psi_a = L_TRUE * i_a + LAM_TRUE * c
        psi_b = L_TRUE * i_b + LAM_TRUE * s
        # 真实施加电压 = 参考 + 每相符号电压误差; 观测器只用参考
        v_a_ref = R_TRUE * i_a - w * psi_b
        v_b_ref = R_TRUE * i_b + w * psi_a
        ia_c, ib_c, ic_c = -iq * math.sin(theta + 0.0), iq * math.cos(theta), 0.0
        i_c = -(i_a + i_b)
        ea = v_err * (1 if i_a > 0 else -1)
        eb = v_err * (1 if i_b > 0 else -1)
        ec = v_err * (1 if i_c > 0 else -1)
        e_a = (2 * ea - eb - ec) / 3.0
        e_b = (eb - ec) / math.sqrt(3.0)
        obs.step(v_a_ref + e_a, v_b_ref + e_b, i_a, i_b)
        theta = wrap(theta + w * DT)
        if k >= n0:
            errs.append(abs(wrap(obs.phase - theta)))
            mags.append(obs.flux_magnitude)
    errs.sort()
    mags.sort()
    return math.degrees(errs[len(errs) // 2]), mags[len(mags) // 2] * 1e3


def run_current_offset(off, n_elec_hz=114.7, iq=1.19, seconds=1.0, skip=0.5):
    """电流采样偏置 (A): 观测器看到的电流被平移."""
    w = TWO_PI * n_elec_hz
    obs = Nfo(R_TRUE, L_TRUE, LAM_TRUE, seed_phase=0.0, seed_vel=w)
    n, n0 = int(seconds / DT), int(skip / DT)
    errs = []
    theta = 0.0
    for k in range(n):
        c, s = math.cos(theta), math.sin(theta)
        i_a, i_b = -iq * s, iq * c
        psi_a = L_TRUE * i_a + LAM_TRUE * c
        psi_b = L_TRUE * i_b + LAM_TRUE * s
        v_a = R_TRUE * i_a - w * psi_b
        v_b = R_TRUE * i_b + w * psi_a
        obs.step(v_a, v_b, i_a + off, i_b + off)
        theta = wrap(theta + w * DT)
        if k >= n0:
            errs.append(abs(wrap(obs.phase - theta)))
    errs.sort()
    return math.degrees(errs[len(errs) // 2])
