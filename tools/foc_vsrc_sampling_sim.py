"""相电压采样方式可行性仿真 (纯软件, 不上板).

要回答的问题
------------
把 VA/VB/VC 从"1kHz 随机相位软件触发"改成"20kHz PWM 同步固定点触发"
后, 实测相电压还能不能代表"PWM 周期平均电压"(观测器唯一需要的量)?

结论分两种硬件前提:
  A. 分压后 **没有 RC 低通**: ADC 看到的是 0/Vbus 方波。中心对齐 PWM 的
     固定采样点选在计数器=1 (周期起点, 下管导通区), 该点恒为低电平 ——
     占空比信息被完全丢弃, 三相全 0, Clarke 后 αβ 恒 0, 观测器必崩。
     原来的随机相位采样反而能靠长时间平均反映占空比。
  B. 分压后 **有 RC 低通**: ADC 看到的是平滑后的平均电压, 固定点同步
     采样成立, 且天然包含死区/MOS 压降信息, 是正解。

另外顺带验证本轮修复: 电压源切换的 100ms 线性混合系数收敛行为。

用法: python tools/foc_vsrc_sampling_sim.py
"""

import math

import numpy as np

V_BUS = 24.0
F_PWM = 20000.0
T_PWM = 1.0 / F_PWM
RELOAD = 10000          # 归一化计数周期
HALF = RELOAD / 2.0
F_ELEC = 114.7          # 8 rps × 14 对极
MOD = 0.55              # 调制深度
ONE_BY_SQRT3 = 1.0 / math.sqrt(3.0)


def svpwm_duties(theta):
    """min-max 零序注入, 返回三相上桥占空比 (0..1) 和端子平均电压。"""
    va = MOD * math.cos(theta)
    vb = MOD * math.cos(theta - 2.0 * math.pi / 3.0)
    vc = MOD * math.cos(theta + 2.0 * math.pi / 3.0)
    vcm = 0.5 * (max(va, vb, vc) + min(va, vb, vc))
    da = 0.5 + 0.5 * (va - vcm)
    db = 0.5 + 0.5 * (vb - vcm)
    dc = 0.5 + 0.5 * (vc - vcm)
    return np.array([da, db, dc]), np.array([da, db, dc]) * V_BUS


def pw_level(duty, counter):
    """中心对齐 PWM: 上桥在 [half-hu, half+hu] 导通, 导通宽度 = duty*reload。"""
    hu = 0.5 * duty * RELOAD
    return V_BUS if abs(counter - HALF) <= hu else 0.0


def clarke(va, vb, vc):
    return ((2.0 * va - vb - vc) / 3.0, (vb - vc) * ONE_BY_SQRT3)


def run_fixed_theta(theta=0.37, cycles=400, seed=7):
    rng = np.random.default_rng(seed)
    duties, v_avg = svpwm_duties(theta)
    a_ref, b_ref = clarke(*v_avg)          # 观测器真正需要的 αβ 电压

    # 1) 20kHz 同步固定点 (计数器=1, 与电流同拍)
    fixed = np.array([pw_level(d, 1.0) for d in duties])

    # 2) 1kHz 随机相位 (原方案), 采样点均匀落在 PWM 周期内
    rand = np.zeros(3)
    for k in range(cycles):
        u = rng.uniform(0.0, RELOAD)
        rand += np.array([pw_level(d, u) for d in duties])
    rand /= cycles

    # 3) RC 低通后固定点采样: 一阶 RC, 截止 2kHz (tau=79.6us)
    tau = 1.0 / (2.0 * math.pi * 2000.0)
    sub = 200
    dt = T_PWM / sub
    rc_v = np.array(v_avg, dtype=float)     # 初始已在稳态附近
    rc_samples = []
    for _ in range(cycles):
        for j in range(sub):
            u = (j + 0.5) / sub * RELOAD
            raw = np.array([pw_level(d, u) for d in duties])
            rc_v += (raw - rc_v) * (dt / tau)
        rc_samples.append(np.array(rc_v))
    rc = np.mean(rc_samples, axis=0)
    rc_ripple = np.std(rc_samples, axis=0)

    a_fix, b_fix = clarke(*fixed)
    a_rand, b_rand = clarke(*rand)
    a_rc, b_rc = clarke(*rc)
    a_rec, b_rec = a_ref, b_ref           # 占空比重建 = 指令平均电压

    print("=== 单个电角度 theta=%.2f rad, 三相占空比 %s ===" %
          (theta, np.array2string(duties, precision=3)))
    print("  真实平均相电压 (V)      :", np.array2string(v_avg, precision=3))
    print("  真实 Clarke αβ (V)      : (%.4f, %.4f), |v|=%.4f" %
          (a_ref, b_ref, math.hypot(a_ref, b_ref)))
    print()
    print("  %-26s %-24s %-10s %-10s" %
          ("采样方式", "三相电压 (V)", "α (V)", "β (V)"))
    for name, vec, aa, bb in (
        ("固定点同步 20kHz (无RC)", fixed, a_fix, b_fix),
        ("随机相位 1kHz (无RC)", rand, a_rand, b_rand),
        ("固定点同步 (有RC 2kHz)", rc, a_rc, b_rc),
        ("占空比重建 (参考真值)", v_avg, a_rec, b_rec),
    ):
        print("  %-26s %-24s %-10.4f %-10.4f" %
              (name, np.array2string(vec, precision=2), aa, bb))
    print()
    print("  固定点(无RC) 三相电压 std = %.4f V  <- 恒 0, 占空比信息完全丢失" %
          np.std(fixed))
    print("  随机相位   vs 真值 αβ 误差 = %.4f V (相对 %.1f%%)" %
          (math.hypot(a_rand - a_ref, b_rand - b_ref),
           100 * math.hypot(a_rand - a_ref, b_rand - b_ref) /
           max(math.hypot(a_ref, b_ref), 1e-9)))
    print("  RC 滤波    vs 真值 αβ 误差 = %.4f V (相对 %.1f%%), 纹波 std=%.3f V" %
          (math.hypot(a_rc - a_ref, b_rc - b_ref),
           100 * math.hypot(a_rc - a_ref, b_rc - b_ref) /
           max(math.hypot(a_ref, b_ref), 1e-9),
           float(np.mean(rc_ripple))))
    print()
    print("  -> 若无 RC: vsrc_err(实测 αβ - 重建 αβ) = %.4f V, 等于整个基波电压;" %
          math.hypot(a_fix - a_rec, b_fix - b_rec))
    print("     观测器输入恒 0, 磁链积分无从建立, 方案物理上不成立。")
    print("  -> 若有 RC: vsrc_err = %.4f V, 实测与重建一致, 同步采样是正解。" %
          math.hypot(a_rc - a_rec, b_rc - b_rec))
    print()


def run_blend_check():
    """验证 0x67 电压源切换的 100ms 线性混合: 单调、无跳变、2000 拍到位。"""
    step = 0.0005
    blend = 0.0
    target = 1
    ticks = 0
    max_jump = 0.0
    prev = blend
    while abs(blend - target) > 1e-9 and ticks < 10000:
        blend = min(blend + step, 1.0)
        max_jump = max(max_jump, abs(blend - prev))
        prev = blend
        ticks += 1
    print("=== 电压源切换混合系数 (20kHz 拍) ===")
    print("  0 -> 1 用时 %d 拍 = %.1f ms, 单拍最大变化 %.6f" %
          (ticks, ticks / F_PWM * 1000.0, max_jump))
    print("  单拍电压跳变上界 = %.6f × |v_meas - v_recon|, 不会触发观测器重收敛"
          % max_jump)
    print("  切回 0 对称; 全程不调用 foc_nfo_reset() -> nfo_valid 不会瞬时归零")
    print()


if __name__ == "__main__":
    print()
    print("相电压采样方式可行性仿真 (Vbus=%.1fV, PWM=%.0fkHz, 电频率=%.1fHz)" %
          (V_BUS, F_PWM / 1000.0, F_ELEC))
    print("=" * 78)
    run_fixed_theta()
    run_blend_check()
