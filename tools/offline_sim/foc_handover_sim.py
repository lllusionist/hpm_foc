"""I-f -> NFO 接管过程的全链路离线仿真.

目的: 定位"接管后 ~100ms 必撞 12A 相过流"的机理. 台架只能给 200Hz 遥测
快照 (OC 快照 OCIQ=-12.94 而指令 +2.01), 无法回答"电压矢量在哪一拍与
反电势脱开". 这里把 20kHz 逐拍闭环搬到 PC 上, 不驱动电机、不触发过流.

仿真回路严格按固件顺序:
    ADC 电流 -> 观测器 -> 状态机 sl_step -> 电流给定 -> dq 电流环
    -> 逆 Park(pwm_phase) -> 电机 L·di/dt = v - R·i - e
    -> 转子机械 (J·dω/dt = Te - T_damp - T_load)

启动链完整: ALIGN -> IF_RAMP(2->80Hz) -> HANDOVER -> NFO.

关键观测量:
    eps       = wrap(angle_ctrl - theta_true)  控制角比转子超前多少
                I-f 稳态 eps = delta (负载角, 由 Te=T_load 决定)
                接管瞬间 blend_off = -eps, 之后 10ms 内线性收到 0
    nfo_err   = wrap(nfo_phase - theta_true)   观测器角误差
    ctrl_nfo  = wrap(angle_ctrl - nfo_phase)   blend 轨迹偏离
    若 eps 在接管后自己漂走而 nfo_err 不动 => blend 轨迹问题
    若 nfo_err 在接管后跳变/发散        => 观测器问题

用法:
    python foc_handover_sim.py             # 基线
    python foc_handover_sim.py --sweep     # 场景扫描
    python foc_handover_sim.py --blend 0   # 对照: 跳帧 + 旋转 PI 积分
"""

import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from foc_nfo_offline import Nfo  # noqa: E402  观测器逐行移植

TWO_PI = 2.0 * math.pi
DT = 50.0e-6                 # 20 kHz
P = 14                       # 极对数

# --- 台架标定真值 (5210) ---
R_TRUE = 0.039164
L_TRUE = 2.6401e-06
LAM_TRUE = 0.836e-03
VBUS = 24.0
I_LIMIT = 12.0               # 硬件相过流门限
IQ_LIMIT = 8.0               # Config.current_limit

# --- 电流环: bw=300Hz, Kp=L·ωc, Ki=R·ωc ---
BW_HZ = 300.0
KP = L_TRUE * TWO_PI * BW_HZ
KI = R_TRUE * TWO_PI * BW_HZ

# --- 速度环 ---
VEL_KP = 0.66
VEL_KI = 20.8
CTRL_TICKS = 4               # 速度环 5kHz / 电流环 20kHz
VEL_INT_LIMIT = 4.0

# --- 机械 (5210 台架辨识) ---
J_ROTOR = 2.0e-05
T_COULOMB = 0.0100           # N·m, 由 8rps 稳态 Iq=0.73A 反推
B_VISC = 1.0e-04
# I-f 拖动时转子相对旋转定子磁场的异步阻尼. 只用粘性 B 时, 转矩角
# delta 的摆动方程 d²δ/dt² = (p²·Kt·I·sinδ/J)·Δδ 是正反馈, 阻尼比仅
# 0.003 —— 转子会以 ~147Hz 无阻尼振荡. 实机靠磁钢涡流/铁损提供阻尼,
# 这里用等效阻尼系数 D 表示: T_damp = -D·(ω_rotor - ω_field).
D_ASYNC = 0.011

# --- 状态机参数 (与 sensorless.c 一致) ---
ALIGN_I = 1.5
ALIGN_S = 0.6
IF_I = 5.0
IF_START_HZ = 2.0
IF_RAMP_HZ_S = 8.0
HANDOVER_HZ = 80.0
HANDOVER_I = 1.5
TAPER_HZ = 20.0
HANDOVER_HOLD = 150
VEL_TOL = 31.4159
NFO_LOST_HOLD = 400
ID_BLEND_TICKS = 4000
VEL_DIFF_ALPHA = 0.005
NFO_GRACE_S = 0.20

SL_IDLE, SL_ALIGN, SL_IF, SL_HANDOVER, SL_NFO, SL_FAILED = range(6)


def wrap(x):
    return (x + math.pi) % TWO_PI - math.pi


def wrap_2pi(x):
    return x % TWO_PI


def park(a, b, th):
    c, s = math.cos(th), math.sin(th)
    return a * c + b * s, -a * s + b * c


def inv_park(d, q, th):
    c, s = math.cos(th), math.sin(th)
    return d * c - q * s, d * s + q * c


class Sim:
    def __init__(self, blend_ticks=200, noise_rad_s=0.0, dead_v=0.0,
                 lam_cfg=None, kp_scale=1.0, seed_err_deg=25.0,
                 ramp_hz_s=IF_RAMP_HZ_S, d_async=D_ASYNC, align_s=ALIGN_S,
                 angle_bias_deg=0.0, iq_seed=None, handover_i=HANDOVER_I):
        self.blend_ticks = blend_ticks
        self.noise = noise_rad_s
        self.dead_v = dead_v
        self.lam_cfg = LAM_TRUE if lam_cfg is None else lam_cfg
        self.kp = KP * kp_scale
        self.ki = KI * kp_scale
        self.ramp_hz_s = ramp_hz_s
        self.d_async = d_async
        self.angle_bias = math.radians(angle_bias_deg)
        self.iq_seed = iq_seed        # 接管瞬间 Iq 给定接续值 (None=归零)
        self.handover_i = handover_i

        # --- 状态机 ---
        self.state = SL_ALIGN
        self.align_s = align_s
        self.angle = 0.0
        self.elec_vel = 0.0
        self.if_hz = IF_START_HZ
        self.t_s = 0.0
        self.hold_cnt = 0
        self.tries = 0
        self.lost_cnt = 0
        self.nfo_ticks = 0
        self.id_base = 0.0
        self.blend_off = 0.0
        self.vel_diff_ema = 1.0e9
        self.angle_err = 0.0

        # --- 物理: 静止, 转子在 0 ---
        self.theta = 0.0
        self.omega = 0.0
        self.i_a = 0.0
        self.i_b = 0.0

        # --- 观测器 ---
        self.obs = Nfo(R_TRUE, L_TRUE, self.lam_cfg, period=DT,
                       seed_phase=math.radians(seed_err_deg),
                       seed_vel=0.0)

        # --- 电流环 ---
        self.int_d = 0.0
        self.int_q = 0.0
        self.v_ab_prev = (0.0, 0.0)

        # --- 速度环 ---
        self.nfo_speed_filt = 0.0
        self.nfo_hold = 0
        self.vel_setpoint = 0.0
        self.vel_integrator = 0.0
        self.iq_cmd = 0.0

        self.aborted = None
        self.t_handover = None
        self.traj = []
        self.i_peak = 0.0
        self.t_peak = 0.0
        self.t = 0.0
        self.ff_field_vel = 0.0     # 定子磁场电角速度 (算异步阻尼用)

    # ---------- 给定 ----------
    def if_current_now(self):
        if self.state == SL_HANDOVER:
            return self.handover_i
        if self.state != SL_IF:
            return 0.0
        start = HANDOVER_HZ - TAPER_HZ
        if self.if_hz <= start:
            return IF_I
        k = min(1.0, (self.if_hz - start) / TAPER_HZ)
        return IF_I + (self.handover_i - IF_I) * k

    # ---------- 状态机 ----------
    def sl_step(self, nfo_valid, nfo_phase, nfo_vel):
        dt = DT
        if self.state == SL_ALIGN:
            self.t_s += dt
            self.angle = 0.0
            self.elec_vel = 0.0
            if self.t_s >= self.align_s:
                self.state = SL_IF
                self.t_s = 0.0
                self.if_hz = IF_START_HZ
                self.hold_cnt = 0
            return

        if self.state in (SL_IF, SL_HANDOVER):
            self.t_s += dt
            if self.state == SL_IF:
                self.if_hz += self.ramp_hz_s * dt
                if self.if_hz >= HANDOVER_HZ:
                    self.if_hz = HANDOVER_HZ
                    self.state = SL_HANDOVER
                    self.hold_cnt = 0
                    self.vel_diff_ema = 1.0e9
                    self.t_s = 0.0
            self.elec_vel = TWO_PI * self.if_hz
            self.angle = wrap_2pi(self.angle + self.elec_vel * dt)

            if self.state == SL_HANDOVER:
                if_cur = self.if_current_now()
                self.angle_err = abs(wrap(nfo_phase - self.angle)) \
                    if math.isfinite(nfo_phase) else float("inf")

                locked = False
                if nfo_valid and math.isfinite(nfo_vel):
                    dv = nfo_vel - self.elec_vel
                    if self.vel_diff_ema > 1.0e8:
                        self.vel_diff_ema = dv
                    else:
                        self.vel_diff_ema += (dv - self.vel_diff_ema) * \
                            VEL_DIFF_ALPHA
                    locked = abs(self.vel_diff_ema) <= VEL_TOL

                if locked:
                    self.hold_cnt += 1
                    if self.hold_cnt >= HANDOVER_HOLD:
                        self.blend_off = wrap(nfo_phase - self.angle)
                        self.id_base = if_cur * math.sin(self.blend_off)
                        if self.blend_ticks == 0:
                            self.angle = wrap_2pi(nfo_phase)
                            cd, sd = math.cos(self.blend_off), \
                                math.sin(self.blend_off)
                            d0, q0 = self.int_d, self.int_q
                            self.int_d = d0 * cd + q0 * sd
                            self.int_q = -d0 * sd + q0 * cd
                        self.state = SL_NFO
                        self.elec_vel = nfo_vel
                        self.hold_cnt = 0
                        self.lost_cnt = 0
                        self.nfo_ticks = 0
                        self.vel_diff_ema = 1.0e9
                        self.t_s = 0.0
                        self.t_handover = self.t
                        # 无扰接续: 接管后 Iq 若归零, 转子只剩摩擦 -> 10ms
                        # 掉速 ~15%, NFO 跟着掉, 速度环要 200ms 才补回来.
                        # 用 I-f 电流初始化速度环积分器, 让转矩无缝接上.
                        # iq_seed="cos" = 用真实转矩分量 I·cos(blend_off),
                        # 与固件 foc.c 的实现严格一致.
                        if self.iq_seed is None:
                            self.vel_integrator = 0.0
                        elif self.iq_seed == "cos":
                            self.vel_integrator = if_cur * math.cos(
                                self.blend_off)
                        else:
                            self.vel_integrator = self.iq_seed * if_cur
                        self.nfo_speed_filt = TWO_PI * HANDOVER_HZ
                        self.nfo_hold = 0
                else:
                    self.hold_cnt = 0

                if self.t_s >= 0.5:
                    self.t_s = 0.0
                    self.tries += 1
                    if self.tries > 10:
                        self.state = SL_FAILED
                        self.aborted = (self.t, "NO_LOCK")
            return

        if self.state == SL_NFO:
            if not (math.isfinite(nfo_phase) and math.isfinite(nfo_vel)):
                self.angle = wrap_2pi(self.angle + self.elec_vel * dt)
                self.lost_cnt += 1
                if self.lost_cnt >= NFO_LOST_HOLD:
                    self.aborted = (self.t, "NFO_NAN")
                    self.state = SL_FAILED
                return
            if (self.nfo_ticks * dt > NFO_GRACE_S) and not nfo_valid:
                self.angle = wrap_2pi(self.angle + self.elec_vel * dt)
                self.lost_cnt += 1
                if self.lost_cnt >= NFO_LOST_HOLD:
                    self.aborted = (self.t, "NFO_INVALID")
                    self.state = SL_FAILED
                return
            self.lost_cnt = 0
            self.nfo_ticks += 1
            k = min(1.0, self.nfo_ticks / self.blend_ticks) \
                if self.blend_ticks else 1.0
            self.angle = wrap_2pi(nfo_phase + self.angle_bias -
                                  self.blend_off * (1.0 - k))
            self.elec_vel = nfo_vel
            self.t_s += dt

    # ---------- 一步 ----------
    def step(self, k):
        self.t = k * DT
        dt = DT

        # 1) 观测器
        # 固件用**补偿前** duty 反算电压喂观测器, 而物理端电压 = 参考 + 补偿 - 真实死区。
        # 所以两者之差 = (补偿 - 真实死区) = 残留误差, 见 self.dead_v。
        # 观测器吃参考电压; 物理侧在下面加同一份残留 (符号随相电流)。
        v_a, v_b = self.v_ab_prev
        self.obs.step(v_a, v_b, self.i_a, self.i_b)

        nfo_phase = self.obs.phase
        nfo_vel = self.obs.phase_vel
        nfo_vel_ctrl = nfo_vel
        if self.noise > 0.0:
            nfo_vel_ctrl = nfo_vel + self.noise * math.sin(
                2.0 * math.pi * 173.0 * self.t)

        lam = self.lam_cfg
        nfo_valid = (0.5 * lam <= self.obs.flux_magnitude <= 1.8 * lam) \
            and abs(nfo_vel) >= TWO_PI * 10.0

        # 2) 状态机
        prev_state = self.state
        self.sl_step(nfo_valid, nfo_phase, nfo_vel_ctrl)
        if self.state == SL_FAILED:
            self._sample()
            return False

        # 3) 速度环
        if self.state == SL_NFO:
            if self.nfo_hold < 300:
                self.nfo_hold += 1
            else:
                step = (nfo_vel_ctrl - self.nfo_speed_filt) * 0.008
                step = max(-0.5, min(0.5, step))
                self.nfo_speed_filt += step
            if k % CTRL_TICKS == 0:
                vel_meas = self.nfo_speed_filt / (TWO_PI * P)
                v_err = self.vel_setpoint - vel_meas
                integ = self.vel_integrator + \
                    (VEL_KI * CTRL_TICKS * dt) * v_err
                self.vel_integrator = max(-VEL_INT_LIMIT,
                                          min(VEL_INT_LIMIT, integ))
                self.iq_cmd = VEL_KP * v_err + self.vel_integrator
        elif self.state in (SL_IF, SL_HANDOVER):
            self.vel_setpoint = self.if_hz / P
            self.vel_integrator = 0.0
            self.iq_cmd = 0.0
        else:
            self.vel_setpoint = 0.0

        # 4) 电流给定 + 前馈速度
        if self.state == SL_ALIGN:
            id_set, iq_set, ff_vel = ALIGN_I, 0.0, 0.0
        elif self.state in (SL_IF, SL_HANDOVER):
            id_set, iq_set, ff_vel = 0.0, self.if_current_now(), self.elec_vel
        else:
            iq_set = max(-IQ_LIMIT, min(IQ_LIMIT, self.iq_cmd))
            if self.blend_ticks == 0:
                blend = max(0.0, 1.0 - self.nfo_ticks / ID_BLEND_TICKS)
                id_set = self.id_base * blend
            else:
                id_set = 0.0
            ff_vel = self.nfo_speed_filt

        # 5) 电流环
        phase = self.angle
        i_d, i_q = park(self.i_a, self.i_b, phase)
        e_d, e_q = id_set - i_d, iq_set - i_q
        v_d = e_d * self.kp + self.int_d
        v_q = e_q * self.kp + self.int_q
        v_d += -ff_vel * L_TRUE * i_q
        v_q += ff_vel * (L_TRUE * i_d + LAM_TRUE)

        vmax = 0.9 * math.sqrt(3.0) / 2.0 / 1.5 * VBUS
        vmag = math.hypot(v_d, v_q)
        if vmag > vmax:
            v_d *= vmax / vmag
            v_q *= vmax / vmag
            self.int_d *= 0.99
            self.int_q *= 0.99
        else:
            self.int_d += e_d * self.ki * dt
            self.int_q += e_q * self.ki * dt

        # 6) 逆 Park + 物理
        pwm_phase = phase + ff_vel * dt
        v_a, v_b = inv_park(v_d, v_q, pwm_phase)
        self.v_ab_prev = (v_a, v_b)
        self.ff_field_vel = ff_vel

        c, s = math.cos(self.theta), math.sin(self.theta)
        ea, eb = -self.omega * LAM_TRUE * s, self.omega * LAM_TRUE * c
        if self.dead_v > 0.0:
            dab = self._dead_ab()
            ea += dab[0]
            eb += dab[1]

        den = 1.0 + dt * R_TRUE / L_TRUE
        self.i_a = (self.i_a + dt * (v_a - ea) / L_TRUE) / den
        self.i_b = (self.i_b + dt * (v_b - eb) / L_TRUE) / den

        # 7) 机械
        idd, iqq = park(self.i_a, self.i_b, self.theta)
        te = 1.5 * P * LAM_TRUE * iqq
        wm = self.omega / P            # 机械角速度 (rad/s)
        # 摩擦必须用机械角速度: 用电角速度会把粘性项放大 P=14 倍,
        # 1.5A 时凭空多出 0.046N·m 负载 -> 假的"失步"(实测 δ=102°).
        tf = T_COULOMB * math.tanh(wm / 5.0) + B_VISC * wm
        slip = self.omega - self.ff_field_vel
        td = self.d_async * slip
        wm += dt * (te - tf - td) / J_ROTOR
        self.omega = wm * P
        self.theta = wrap_2pi(self.theta + self.omega * dt)

        # 8) 过流
        imax = max(abs(self.i_a), abs(self.i_b), abs(self.i_a + self.i_b))
        if imax > self.i_peak:
            self.i_peak, self.t_peak = imax, self.t
        if imax > I_LIMIT and self.aborted is None:
            self.aborted = (self.t, "PHASE_OC(%.1fA)" % imax)
            self.state = SL_FAILED

        self._sample()
        return True

    def _dead_ab(self):
        ia, ib = self.i_a, self.i_b
        ic = -(ia + ib)
        ea = self.dead_v * (1.0 if ia > 0 else -1.0)
        eb = self.dead_v * (1.0 if ib > 0 else -1.0)
        ec = self.dead_v * (1.0 if ic > 0 else -1.0)
        return (2 * ea - eb - ec) / 3.0, (eb - ec) / math.sqrt(3.0)

    def _sample(self):
        eps = wrap(self.angle - self.theta)
        idd, iqq = park(self.i_a, self.i_b, self.theta)
        self.traj.append(dict(
            t=self.t, st=self.state,
            eps=math.degrees(eps),
            nfo_err=math.degrees(wrap(self.obs.phase - self.theta)),
            ctrl_nfo=math.degrees(wrap(self.angle - self.obs.phase)),
            speed=self.omega / (TWO_PI * P),
            id_meas=idd, iq_meas=iqq,
            iq_set=(self.if_current_now()
                    if self.state in (SL_IF, SL_HANDOVER) else self.iq_cmd),
            flux=self.obs.flux_magnitude * 1e3,
            ipk=max(abs(self.i_a), abs(self.i_b), abs(self.i_a + self.i_b)),
            if_hz=self.if_hz,
        ))


def run(seconds, sample_hz=200.0, **kw):
    s = Sim(**kw)
    n = int(seconds / DT)
    stride = max(1, int(round(1.0 / (sample_hz * DT))))
    rows = []
    for k in range(n):
        ok = s.step(k)
        if k % stride == 0:
            rows.append(s.traj[-1])
        if not ok:
            rows.append(s.traj[-1])
            break
    return s, rows


def report(s, rows):
    print("=" * 78)
    print("接管时刻      : %s" % ("%.4f s" % s.t_handover
                                  if s.t_handover else "未接管"))
    if s.t_handover is not None:
        print("blend_off     : %+.2f deg  (接管瞬间控制角超前转子)"
              % math.degrees(s.blend_off))
        print("id_base       : %+.3f A   (仅跳帧模式使用)" % s.id_base)
    print("峰值相电流    : %.2f A @ %.4f s" % (s.i_peak, s.t_peak))
    print("终止          : %s" % ("%.4f s  %s" % s.aborted if s.aborted
                                  else "跑完未终止"))

    if s.t_handover is None:
        return s

    th = s.t_handover
    pre = [r for r in rows if -0.05 < r["t"] - th < 0]
    if pre:
        print("\nI-f 稳态 (接管前 50ms 均值):")
        print("  eps=%+.1f°  nfo_err=%+.1f°  iq=%.2fA  flux=%.3f mWb  "
              "rps=%.2f  ipk=%.2fA" % (
                  sum(r["eps"] for r in pre) / len(pre),
                  sum(r["nfo_err"] for r in pre) / len(pre),
                  sum(r["iq_meas"] for r in pre) / len(pre),
                  sum(r["flux"] for r in pre) / len(pre),
                  sum(r["speed"] for r in pre) / len(pre),
                  max(r["ipk"] for r in pre)))

    print("\n接管后轨迹 (每 5ms 一行)")
    print("%9s %4s %8s %9s %9s %8s %8s %7s %7s" % (
        "t-th(ms)", "st", "eps°", "nfo_err°", "ctrl-nfo°", "iq_meas",
        "ipk(A)", "flux", "rps"))
    last = -999.0
    for r in rows:
        d = (r["t"] - th) * 1e3
        if -0.01 <= d <= 400.0 and d - last >= 4.99:
            print("%9.1f %4d %8.1f %9.1f %9.1f %8.2f %8.2f %7.3f %7.2f" % (
                d, r["st"], r["eps"], r["nfo_err"], r["ctrl_nfo"],
                r["iq_meas"], r["ipk"], r["flux"], r["speed"]))
            last = d
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--blend", type=int, default=200)
    ap.add_argument("--noise", type=float, default=0.0)
    ap.add_argument("--dead", type=float, default=0.0)
    ap.add_argument("--kp-scale", type=float, default=1.0)
    ap.add_argument("--lam-cfg", type=float, default=None,
                    help="观测器 lambda (mWb), 默认真值")
    ap.add_argument("--ramp", type=float, default=IF_RAMP_HZ_S,
                    help="I-f 升频速率 Hz/s")
    ap.add_argument("--damp", type=float, default=D_ASYNC)
    ap.add_argument("--bias", type=float, default=0.0,
                    help="注入的控制角常值偏差 (deg), 用于量化敏感度")
    ap.add_argument("--ho-i", type=float, default=HANDOVER_I,
                    help="接管窗口 I-f 电流 (A), 固件当前 1.5")
    ap.add_argument("--iq-seed", default=None,
                    help="接管瞬间 Iq 给定接续: 'cos'=I·cos(Δ), 数字=系数, "
                         "缺省=归零")
    ap.add_argument("--seconds", type=float, default=None)
    ap.add_argument("--sweep", action="store_true")
    ap.add_argument("--sens", action="store_true",
                    help="角度误差 -> 峰值电流 敏感度扫描")
    args = ap.parse_args()

    base = dict(blend_ticks=args.blend, noise_rad_s=args.noise,
                dead_v=args.dead, kp_scale=args.kp_scale,
                lam_cfg=None if args.lam_cfg is None else args.lam_cfg * 1e-3,
                ramp_hz_s=args.ramp, d_async=args.damp,
                angle_bias_deg=args.bias,
                iq_seed=(args.iq_seed if args.iq_seed in (None, "cos")
                         else float(args.iq_seed)),
                handover_i=args.ho_i)
    # 时长要盖住 ALIGN + 升频 + 接管后观察窗
    auto = ALIGN_S + (HANDOVER_HZ - IF_START_HZ) / args.ramp + 1.2
    secs = args.seconds if args.seconds else auto

    if args.sens:
        print("控制角常值偏差 -> 结果 (I-f 稳态角度误差已含在内)")
        print("%8s %9s %9s %8s %9s %9s" % (
            "偏差°", "峰值(A)", "终止(s)", "状态", "接管后eps", "接管后rps"))
        for b in (0, 5, 10, 15, 20, 30, 45, 60, 90):
            s, rows = run(secs, sample_hz=200.0, **{**base,
                                                    "angle_bias_deg": b})
            th = s.t_handover
            post = [r for r in rows if th and 0.15 < r["t"] - th < 0.20]
            print("%8d %9.2f %9s %8s %9.1f %9.2f" % (
                b, s.i_peak,
                "%.4f" % s.aborted[0] if s.aborted else "-",
                (s.aborted[1][:6] if s.aborted else "OK"),
                sum(r["eps"] for r in post) / len(post) if post
                else float("nan"),
                sum(r["speed"] for r in post) / len(post) if post
                else float("nan")))
        return

    if args.sweep:
        print("场景扫描 (每项完整跑 ALIGN+I-f+接管+%s)" % "0.5s")
        print("%-26s %8s %9s %7s %8s %9s %9s" % (
            "场景", "接管(s)", "峰值(A)", "终止", "I-f eps", "接管初eps",
            "实测eps末"))
        cases = [
            ("基线 blend=200", {}),
            ("跳帧 blend=0", dict(blend_ticks=0)),
            ("速度抖动 100rad/s", dict(noise_rad_s=100.0)),
            ("速度抖动 300rad/s", dict(noise_rad_s=300.0)),
            ("死区 0.05V", dict(dead_v=0.05)),
            ("死区 0.10V", dict(dead_v=0.10)),
            ("kp=0.5x", dict(kp_scale=0.5)),
            ("kp=2x", dict(kp_scale=2.0)),
            ("lam 配 0.686mWb", dict(lam_cfg=0.686e-3)),
            ("lam 配 1.0mWb", dict(lam_cfg=1.0e-3)),
        ]
        for name, extra in cases:
            s, rows = run(secs, sample_hz=200.0, **{**base, **extra})
            th = s.t_handover
            pre = [r for r in rows if th and -0.05 < r["t"] - th < 0]
            post = [r for r in rows if th and 0.30 < r["t"] - th < 0.35]
            print("%-26s %8s %9.2f %7s %8.1f %9.1f %9.1f" % (
                name,
                "%.3f" % th if th else "-",
                s.i_peak,
                (s.aborted[1][:6] if s.aborted else "OK"),
                sum(r["eps"] for r in pre) / len(pre) if pre else float("nan"),
                rows[-1]["eps"] if rows else float("nan"),
                sum(r["eps"] for r in post) / len(post) if post
                else float("nan")))
        return

    s, rows = run(secs, sample_hz=200.0, **base)
    report(s, rows)


if __name__ == "__main__":
    main()
