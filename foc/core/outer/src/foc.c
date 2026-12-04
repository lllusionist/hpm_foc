#include "foc.h"
#include "adc.h"
#include "encoder.h"
#include "foc_ctrl.h"
#include "foc_task.h"
#include "nfo.h"
#include "sensorless.h"
#include "vofa.h"

volatile foc_data_t FOC;

/* 看门狗用 ADC 心跳计数: ISR 每拍递增, FOC 任务检测是否停更 */
volatile uint32_t g_wdg_adc_cnt;

/* 20 kHz 电流阶跃采样，完成后由 VOFA 整包上传。 */
#define FOC_STEP_N 800U
#define FOC_STEP_PRE 400U
static float step_buf[FOC_STEP_N][3];
static volatile uint16_t step_n;
static volatile float step_amp;
static volatile float step_base; /* 偏置电流, 小信号阶跃时先用 */
static volatile uint8_t step_state; /* 0 idle, 1 running, 2 done */

static volatile float resistance_voltage;
static volatile uint32_t arm_adc_frame;
static volatile foc_phase_trip_t phase_trip;
#define FOC_NFO_PHASE_MATCH_LIMIT_RAD 0.20f

/* 定义在后面: foc_sensorless_abort() 需要它, 而 abort 在文件靠前的位置 */
static void disable_bldc_pwm_output(void);

/* 死区补偿量的在线微调必须渐变: 4% 周期的电压阶跃 (24V×4%≈0.96V)
 * 在 2.6µH 上 50µs 就能拉出 ~18A。0.5ns/拍 → 140ns 全量约 14ms。 */
#define FOC_DEAD_NS_SLEW 0.5f
static float g_dead_ns_cur;

static nfo_t nfo_observer;
static nfo_motion_t nfo_startup_motion;
static uint32_t nfo_startup_motion_gap;
static bool nfo_startup_motion_seen;
static bool nfo_has_step;
static float nfo_applied_voltage_alpha;
static float nfo_applied_voltage_beta;
static float nfo_pending_voltage_alpha;
static float nfo_pending_voltage_beta;
static float nfo_emf_dc_alpha;
static float nfo_emf_dc_beta;
static float nfo_eff_resistance;

static void foc_nfo_reset_estimate(void)
{
	nfo_reset(&nfo_observer);
	nfo_motion_reset(&nfo_startup_motion);
	nfo_startup_motion_gap = 0U;
	nfo_startup_motion_seen = false;
	nfo_has_step = false;
	FOC.nfo_phase = NAN;
	FOC.nfo_phase_vel = NAN;
	FOC.nfo_phase_error = NAN;
	FOC.nfo_flux = NAN;
	FOC.nfo_valid = 0.0f;
	FOC.nfo_flux_phase = NAN;
	FOC.control_phase = NAN;
	FOC.nfo_reversal_active = 0.0f;
}

static void foc_nfo_reset(void)
{
	foc_nfo_reset_estimate();
	nfo_applied_voltage_alpha = 0.0f;
	nfo_applied_voltage_beta = 0.0f;
	nfo_pending_voltage_alpha = 0.0f;
	nfo_pending_voltage_beta = 0.0f;
	nfo_emf_dc_alpha = 0.0f;
	nfo_emf_dc_beta = 0.0f;
	nfo_eff_resistance = 0.0f;
}

static float foc_nfo_resistance(void)
{
	return (nfo_eff_resistance > 0.0f && isfinite(nfo_eff_resistance)) ?
		nfo_eff_resistance : Config.phase_resistance;
}

/*==================== 无感启动与 NFO 闭环 ====================*/
static sl_t g_sl;
static bool g_sl_ready;
static volatile int32_t g_sl_start_result = -1;
/* NFO 电角速度反馈的平滑值。 */
static volatile float g_nfo_speed_filt;
static uint32_t g_nfo_hold_ticks;
static float g_nfo_target_direction;
static volatile bool g_nfo_reversal_active;
static uint32_t g_nfo_reversal_relock_ticks;
static uint32_t g_nfo_reversal_ticks;
static float g_nfo_reversal_timeout_s;
static float g_nfo_reversal_phase;
static volatile float g_nfo_reversal_elec_vel;
static uint32_t g_nfo_reversal_encoder_seq;
static uint32_t g_nfo_reversal_encoder_age;
static bool g_nfo_reversal_encoder_seen;
static float g_nfo_reversal_encoder_offset;
static volatile uint8_t g_nfo_reversal_source;

#define NFO_REVERSAL_RELOCK_ELECTRICAL_HZ (15.0f)
#define NFO_REVERSAL_RELOCK_TARGET_FRACTION 0.90f
#define NFO_REVERSAL_RELOCK_TICKS (2000U)
#define NFO_REVERSAL_PHASE_RELOCK_RAD (0.5235988f)
#define NFO_REVERSAL_MIN_PHASE_DOT (0.5f)
#define NFO_REVERSAL_MIN_TIMEOUT_S 2.0f
#define NFO_REVERSAL_TIMEOUT_MARGIN_S 0.50f
#define NFO_REVERSAL_ENCODER_MAX_AGE_TICKS (40U)

/* 0x6E/0x6F 保留固定电流的调试通道，默认在角度交接完成后立即交权。 */
static uint32_t g_sl_openloop_ticks = 0U;
static float g_sl_openloop_iq_set = 0.6f;
static volatile bool g_sl_closed;

static void foc_sl_ensure_init(void)
{
	sl_cfg_t cfg;

	if (g_sl_ready)
		return;

	sl_default_config(&cfg);
	g_sl_ready = sl_init(&g_sl, &cfg);
	FOC.sl_state = (float)g_sl.state;
	FOC.sl_angle_err = 0.0f;
	FOC.sl_if_hz = 0.0f;
}

float foc_sensorless_if_handover_hz(void)
{
	return g_sl_ready ? g_sl.cfg.handover_hz : SL_IF_HANDOVER_DEFAULT_HZ;
}

float foc_sensorless_if_current_a(void)
{
	return g_sl_ready ? g_sl.cfg.if_current_a : SL_IF_CURRENT_DEFAULT_A;
}

float foc_sensorless_if_handover_current_a(void)
{
	return g_sl_ready ? g_sl.cfg.handover_current_a :
		SL_IF_HANDOVER_CURRENT_DEFAULT_A;
}

bool foc_sensorless_start(bool use_if)
{
	tControlMode mode = Controller.op_mode_pending ?
		Controller.op_mode_req : (tControlMode)Controller.ctrl_mode;
	tFSMState stage;
	float target = 0.0f;
	bool started;

	g_sl_start_result = -1;
	foc_sl_ensure_init();
	if (!g_sl_ready) {
		g_sl_start_result = 1;
		return false;
	}

	/* 只允许从完全初始化后的 IDLE 拉起无感链。
	 * BOOT_UP->RUN 不在 FSM 转移表中, CALIBRATION/ANTICOGGING 也不能
	 * 切换角度源。先前只排除 RUN, 其它阶段会静默丢弃 RUN 请求。 */
	if (FOC.is_armed) {
		g_sl_start_result = 2;
		return false;
	}
	stage = foc_get_stage();
	if (stage != IDLE) {
		g_sl_start_result = 10 + (int32_t)stage;
		return false;
	}

	if (!foc_sensorless_mode_allowed(mode)) {
		g_sl_start_result = 4;
		return false;
	}

	if (!foc_sensorless_params_ready()) {
		g_sl_start_result = 7;
		return false;
	}

	if (use_if) {
		/* USB 已按反转设置转换给定，RUN 进入前从缓冲区读方向。 */
		target = mode == CONTROL_MODE_CURRENT_RAMP ?
			Controller.input_current_buffer :
			Controller.input_velocity_buffer;
		if (!isfinite(target) || target == 0.0f ||
		    Config.pole_pairs <= 0 ||
		    !isfinite(Config.velocity_limit) ||
		    g_sl.cfg.handover_hz >
		    Config.velocity_limit * (float)Config.pole_pairs) {
			g_sl_start_result = 6;
			return false;
		}
	}
	started = use_if ? sl_start_if(&g_sl, target < 0.0f) :
		sl_start_direct(&g_sl);
	if (!started) {
		g_sl_start_result = 3;
		return false;
	}

	foc_nfo_reset();
	FOC.current_ctrl_integral_d = 0.0f;
	FOC.current_ctrl_integral_q = 0.0f;
	Controller.vel_integrator = 0.0f;
	Controller.cur_setpoint = 0.0f;
	g_sl_closed = false;
	g_nfo_speed_filt = 0.0f;
	g_nfo_target_direction = 0.0f;
	g_nfo_reversal_active = false;
	g_nfo_reversal_relock_ticks = 0U;
	g_nfo_reversal_ticks = 0U;
	g_nfo_reversal_phase = 0.0f;
	g_nfo_reversal_elec_vel = 0.0f;
	g_nfo_reversal_encoder_seq = encoder.phase_seq;
	g_nfo_reversal_encoder_age = UINT32_MAX;
	g_nfo_reversal_encoder_seen = false;
	g_nfo_reversal_encoder_offset = 0.0f;
	g_nfo_reversal_source = 0U;

	FOC.sl_state = (float)g_sl.state;
	FOC.sl_angle_err = 0.0f;
	FOC.sl_if_hz = 0.0f;

	if (!foc_request_stage(RUN)) {
		sl_abort(&g_sl);
		FOC.sl_state = (float)g_sl.state;
		g_sl_start_result = 5;
		return false;
	}
	g_sl_start_result = 0;
	return true;
}

int32_t foc_sensorless_start_result(void)
{
	return g_sl_start_result;
}

static void foc_sensorless_reset(void)
{
	sl_abort(&g_sl);
	FOC.sl_state = (float)g_sl.state;
	FOC.sl_angle_err = 0.0f;
	FOC.sl_if_hz = 0.0f;
}

void foc_sensorless_abort(void)
{
	if (!g_sl_ready)
		return;

	/* 运行中直接切回编码器角度源, 电流矢量会瞬间跳到 encoder.phase:
	 * 编码器没接/数据陈旧时那是个任意角, 一步就能拉出 >10A。
	 * 必须先关断输出再回退角度源。
	 * 不用 foc_disarm(): 它用 taskENTER_CRITICAL, 而本函数会从 USB
	 * 中断 (0x31) 调用, ISR 里用 task 版临界区不合规。 */
	if (FOC.is_armed) {
		disable_bldc_pwm_output();
		FOC.is_armed = false;
		FOC.statusword.status.armed = 0;
		FOC.current_ctrl_integral_d = 0.0f;
		FOC.current_ctrl_integral_q = 0.0f;
		FOC.Iq_set = 0.0f;
	}

	foc_sensorless_reset();

	/* 主动中止同样要退到 IDLE: 否则 stage 留在 RUN, 下一次
	 * foc_sensorless_start() 会被 `stage == RUN` 拒绝。
	 * 这里用 foc_request_stage 而不是 foc_fault_request: 后者会置
	 * s_fault_req 锁住请求槽, 把之后的 MOTOR_ENABLE(0x21) 也一起挡掉
	 * —— 中止是用户的正常操作, 不该要求先清一次故障。 */
	foc_request_stage(IDLE);
}

bool foc_sensorless_active(void)
{
	return g_sl_ready && sl_active(&g_sl);
}

bool foc_sensorless_override_idq(void)
{
	return g_sl_ready && (sl_override_idq(&g_sl) ||
		(foc_sensorless_nfo_after_if() && !g_sl_closed));
}

bool foc_sensorless_nfo_active(void)
{
	return g_sl_ready && (g_sl.state == SL_NFO);
}

bool foc_sensorless_nfo_after_if(void)
{
	return foc_sensorless_nfo_active() && !g_sl.direct;
}

bool foc_sensorless_nfo_acquiring(void)
{
	return foc_sensorless_nfo_active() && g_sl.direct && !g_sl.acquired;
}

float foc_sensorless_align_current(void)
{
	return g_sl_ready ? g_sl.cfg.align_current_a : 0.0f;
}

bool foc_sensorless_reversal_active(void)
{
	return g_nfo_reversal_active;
}

bool foc_sensorless_reversal_uses_encoder(void)
{
	return g_nfo_reversal_source == 1U;
}

bool foc_sensorless_nfo_settling(void)
{
	/* 4000 拍 @20kHz = 200ms。接管瞬间参考系刚切到 NFO 帧, 观测器需要
	 * 时间在新帧收敛; 这段时间若立刻按目标加速度出力 (实测 Iq 冲到
	 * 5.4A), 观测器会被扰动到失锁。 */
	return foc_sensorless_nfo_after_if() &&
	       ((float)g_sl.nfo_ticks * CURRENT_MEASURE_PERIOD <
		SL_NFO_GRACE_S);
}

float foc_sensorless_id_cmd(void)
{
	return g_sl_ready ? sl_id_cmd(&g_sl) : 0.0f;
}

float foc_sensorless_iq_cmd(void)
{
	return g_sl_ready ? sl_iq_cmd(&g_sl) : 0.0f;
}

float foc_sensorless_speed_rps(void)
{
	if (!g_sl_ready || (Config.pole_pairs <= 0))
		return 0.0f;

	/* 预定位 / I-f / 接管窗口: 转速由 I-f 电频率直接换算 (电频率/极对数)。
	 * 不能用 encoder.vel —— 无感的意义就是不依赖编码器, 拔线后它可能是
	 * 0 或陈旧值, 会让速度给定与实际转速脱节: 接管瞬间变成"给定 0 vs
	 * 实际 5.7rps", 速度环反向出力把电机拖停。 */
	if ((g_sl.state == SL_ALIGN) || (g_sl.state == SL_IF_RAMP) ||
	    (g_sl.state == SL_HANDOVER))
		return g_sl.elec_vel / (M_2PI * (float)Config.pole_pairs);

	float vel = g_nfo_reversal_active ? g_nfo_reversal_elec_vel :
		g_nfo_speed_filt;

	if (!isfinite(vel))
		return 0.0f;

	return vel / (M_2PI * (float)Config.pole_pairs);
}

float foc_sensorless_fast_speed_rps(void)
{
	float vel = FOC.nfo_phase_vel;

	if (!foc_sensorless_nfo_active() || foc_sensorless_nfo_acquiring() ||
	    foc_sensorless_reversal_active() || Config.pole_pairs <= 0 ||
	    !isfinite(vel))
		return NAN;

	return vel / (M_2PI * (float)Config.pole_pairs);
}

/* 两种观测器电压源之间做 100 ms 线性混合, 而不是一步切换。
 * 一步切换必须 foc_nfo_reset() 才能让积分状态跟上, 但在无感闭环里 reset
 * 会把 nfo_phase/vel/flux/valid 全清成 NAN, foc_nfo_lockable() 立刻判失锁
 * -> 状态机关断 PWM; 而且 0x67 从 USB 中断调用, 与 20kHz ISR 存在竞态。
 * 线性混合让观测器输入连续变化, 无需 reset, 也保留在线 A/B 对比能力。 */
#define FOC_VSRC_BLEND_STEP (0.0005f) /* 20kHz 下 ≈2000 拍 = 100ms */
static float g_vsrc_blend;	      /* 0=占空比重建, 1=实测相电压 */
static volatile uint8_t g_vsrc_target;

void foc_set_vsrc_measured(uint8_t on)
{
	/* 只写单字节目标值 (USB 中断上下文, 单字节访问是原子的)。
	 * 实际混合系数由 20kHz ISR 在 foc_current() 里逐拍逼近, 无竞态。 */
	g_vsrc_target = on ? 1U : 0U;
	FOC.vsrc_measured = g_vsrc_target;
}

uint8_t foc_get_vsrc_measured(void)
{
	return FOC.vsrc_measured;
}

void foc_set_vsrc_tau(float tau_s)
{
	/* USB 中断调用。RV32 上对齐 float 赋值是单条 sw, 原子, 无需临界区。 */
	if (!isfinite(tau_s))
		return;
	if (tau_s < 0.2e-3f)
		tau_s = 0.2e-3f;
	if (tau_s > 3.0e-3f)
		tau_s = 3.0e-3f;
	FOC.vsrc_tau = tau_s;
}

void foc_set_dead_comp_ns(float ns)
{
	/* USB 中断调用; 限幅到 0~2000ns (24V/20kHz 下已超过 4% 占空比) */
	if (!isfinite(ns))
		return;
	if (ns < 0.0f)
		ns = 0.0f;
	if (ns > 2000.0f)
		ns = 2000.0f;
	FOC.dead_comp_ns = ns;
}

bool foc_set_flux_linkage(float wb)
{
	/* nfo_init() 会把 λ²、1/λ、径向增益全部缓存下来, 所以改 λ 必须
	 * 复位观测器重新初始化。复位会清积分与 nfo_valid, 运行中做等于
	 * 人为制造一次失锁 —— 只在失能时允许。 */
	if (!isfinite(wb) || (wb <= 0.0f) || FOC.is_armed)
		return false;
	Config.flux_linkage = wb;
	foc_nfo_reset();
	return true;
}

bool foc_motor_params_valid(void)
{
	return (Config.pole_pairs > 0) &&
	       isfinite(Config.phase_resistance) &&
	       (Config.phase_resistance > 0.0f) &&
	       isfinite(Config.phase_inductance) &&
	       (Config.phase_inductance > 0.0f) &&
	       isfinite(Config.flux_linkage) &&
	       (Config.flux_linkage > 0.0f) &&
	       isfinite(Config.current_limit) &&
	       (Config.current_limit > 0.0f) &&
	       isfinite(Config.velocity_limit) &&
	       (Config.velocity_limit > 0.0f);
}

bool foc_sensorless_params_ready(void)
{
	return Config.calib_valid ||
	       ((Config.param_mode == PARAM_MODE_MANUAL) &&
		foc_motor_params_valid());
}

bool foc_set_param_mode(int32_t mode)
{
	if (FOC.is_armed || (foc_get_stage() == CALIBRATION) ||
	    ((mode != PARAM_MODE_AUTO_CALIB) && (mode != PARAM_MODE_MANUAL)))
		return false;
	Config.param_mode = mode;
	foc_nfo_reset();
	return true;
}

bool foc_set_pole_pairs(int32_t pp)
{
	if (FOC.is_armed || (foc_get_stage() == CALIBRATION) ||
	    (pp < 1) || (pp > 40))
		return false;
	Config.pole_pairs = pp;
	foc_nfo_reset();
	return true;
}

bool foc_set_phase_resistance(float ohm)
{
	if (!isfinite(ohm) || (ohm <= 0.0f) || FOC.is_armed ||
	    (foc_get_stage() == CALIBRATION))
		return false;
	Config.phase_resistance = ohm;
	FOC_update_current_ctrl_gain(Config.current_ctrl_bw);
	foc_nfo_reset();
	return true;
}

bool foc_set_phase_inductance(float henry)
{
	if (!isfinite(henry) || (henry <= 0.0f) || FOC.is_armed ||
	    (foc_get_stage() == CALIBRATION))
		return false;
	Config.phase_inductance = henry;
	FOC_update_current_ctrl_gain(Config.current_ctrl_bw);
	foc_nfo_reset();
	return true;
}

bool foc_set_velocity_limit(float rps)
{
	if (!isfinite(rps) || (rps <= 0.0f) || FOC.is_armed ||
	    (foc_get_stage() == CALIBRATION))
		return false;
	Config.velocity_limit = rps;
	foc_nfo_reset();
	return true;
}

void foc_sensorless_set_openloop_iq(float amp)
{
	if (!isfinite(amp) || (amp < 0.0f))
		return;
	if (amp > 4.0f) /* 上限 4A: 再大就接近限流, 起不到"温和维持"的作用 */
		amp = 4.0f;
	g_sl_openloop_iq_set = amp;
}

void foc_sensorless_set_openloop_ticks(float ticks)
{
	if (!isfinite(ticks) || (ticks < 0.0f))
		return;
	if (ticks > 40000.0f) /* 上限 2s @20kHz, 防止误输入把闭环永远关掉 */
		ticks = 40000.0f;
	g_sl_openloop_ticks = (uint32_t)ticks;
}

bool foc_sensorless_set_param(uint8_t id, float value)
{
	sl_cfg_t cfg;

	foc_sl_ensure_init();
	if (!g_sl_ready || !isfinite(value))
		return false;
	/* 运行中改参数会让状态机行为不可预测 */
	if (sl_active(&g_sl))
		return false;

	cfg = g_sl.cfg;
	switch (id) {
	case 0:
		cfg.align_current_a = value;
		break;
	case 1:
		cfg.if_current_a = value;
		break;
	case 2:
		cfg.if_start_hz = value;
		break;
	case 3:
		cfg.if_ramp_hz_per_s = value;
		break;
	case 4:
		cfg.handover_hz = value;
		break;
	case 5:
		cfg.handover_vel_tol = value;
		break;
	case 6:
		if (value < 1.0f || value >= 4294967296.0f)
			return false;
		cfg.if_timeout_ticks = (uint32_t)value;
		break;
	case 7:
		cfg.align_time_s = value;
		break;
	case 8:
		cfg.handover_current_a = value;
		break;
	case 9:
		cfg.handover_taper_hz = value;
		break;
	default:
		return false;
	}

	if (!sl_init(&g_sl, &cfg))
		return false;

	FOC.sl_state = (float)g_sl.state;
	FOC.sl_angle_err = 0.0f;
	FOC.sl_if_hz = 0.0f;
	return true;
}

/* NFO 电角速度反馈的平滑值.
 * nfo_phase_vel 噪声极大 (实测 80Hz 恒速下 std≈128 rad/s), 直接拿去做
 * 速度反馈会在接管瞬间用错值出力: 实测 NFO 报 874 rad/s 而实际 483,
 * 速度环判定超速 -> Iq 一路变负到 -8A 把电机刹停.
 * 20 kHz 下 alpha=0.008 对应约 6 ms 时间常数 (~25 Hz)。 */
#define FOC_NFO_FEEDBACK_FILTER_ALPHA 0.008f
/* 反馈的单拍最大变化量 (rad/s per 20kHz tick = 10k rad/s²)。
 * PLL 噪声尖峰经 alpha 后仍可能一步跳 8 rad/s, 速度环会据此把积分器
 * 冲到 ±current_limit; 实机对比表明更高限幅会扩大角差，不采用。 */
#define FOC_NFO_SPEED_SLEW 0.5f

/* 实测相电压的极性. 分压电路 Va/Vb/Vc 采的是"相对母线负极"的相端电压,
 * 上桥导通时为正, 与物理极性一致, 故取 +1。
 * 注意: 占空比重建公式里的负号不是"电压极性反相", 而是因为 SVPWM 的
 * duty 是上桥占空比的补 (v_phase = (0.5 - duty)·Vbus), 推导后 αβ 与
 * 实测相电压的 Clarke 结果同号同量纲 —— FOC.vsrc_err 可以直接相减比较。
 * 若上台架发现观测器角度整体偏 180° (表现为 Iq 反向出力), 改成 -1。 */
#define FOC_VMEAS_SIGN (+1.0f)

/* 接管后的一段时间内不采信 NFO 转速, 先把滤波器冻结在 I-f 频率上.
 * 原因: 参考系切换会给观测器一个扰动, 实测接管瞬间 nfo_phase_vel 从 483
 * 冲到 983 rad/s。速度环据此判定超速, Iq 一路变负把电机刹停。
 * 300 ms 足够观测器重新收敛, 之后再切到真实反馈 (滤波器从 I-f 速度
 * 连续过渡, 不会跳变)。 */
/* 接管后速度反馈"冻结在 I-f 频率"的拍数 @20kHz (600 拍 = 30ms)。
 * 需要覆盖参考系旋转过程 (angle_blend_ticks = 400 拍 = 20ms), 留 10ms 余量。
 * 太长会有害: 冻结期间转子其实在加速, 速度误差恒定不变, 积分器一路积到
 * 8A 限幅 (实测 150ms 时接管后 0.4s 内 Iq 冲到 9.4A)。 */
#define FOC_SL_SPEED_HOLD_TICKS 300U

static bool foc_nfo_flux_usable(float flux, float lam)
{
	return isfinite(flux) && isfinite(lam) && lam > 0.0f &&
	       flux >= 0.5f * lam && flux <= 1.8f * lam;
}

/* 接管可用性判据: 只看磁链幅值与转速, 刻意不比对控制角。
 * 原因见 sensorless.h 中 handover_vel_tol 的说明: I-f 阶段转子真实位置
 * 与强制角相差约 90°-负载角, 比对角度会永远不成立。
 * 磁链上界取 1.8x: Config.flux_linkage(0.686mWb) 比实测(0.836)低约 20%,
 * 估计值稳定在 ~1.33x 处。 */
static bool foc_nfo_lockable(void)
{
	float flux = FOC.nfo_flux;
	float lam = Config.flux_linkage;

	if (!foc_nfo_flux_usable(flux, lam) || !isfinite(FOC.nfo_phase_vel))
		return false;
	/* 反向切换经过零速时，速度判据必然短暂失效。换向窗口内改由
	 * PLL 相位与估算磁链方向的一致性判断角度是否仍可用。 */
	if (g_nfo_reversal_active) {
		float flux_cos = nfo_observer.cosine;
		float flux_sin = nfo_observer.sine;
		float phase_cos = cos_f32(nfo_observer.phase);
		float phase_sin = sin_f32(nfo_observer.phase);
		float phase_dot = (flux_cos * phase_cos + flux_sin * phase_sin) *
				  (lam / flux);

		if (!isfinite(phase_dot) ||
		    (phase_dot < NFO_REVERSAL_MIN_PHASE_DOT))
			return false;
		return true;
	}

	return fabsf(FOC.nfo_phase_vel) >=
	       M_2PI * NFO_PLL_MIN_ELECTRICAL_HZ;
}

static float wrap_pi_fast(float x);

static float foc_nfo_reversal_timeout(float speed, float relock_hz)
{
	float relock_rps = relock_hz / (float)Config.pole_pairs;
	float ramp = fabsf(Config.velocity_ramp_rate);
	float settle = SL_NFO_GRACE_S +
		       NFO_REVERSAL_RELOCK_TICKS * CURRENT_MEASURE_PERIOD;
	float travel;

	if (!(ramp > 0.0f))
		return NFO_REVERSAL_MIN_TIMEOUT_S;
	travel = (fabsf(speed) + relock_rps) / ramp;

	return fmaxf(NFO_REVERSAL_MIN_TIMEOUT_S,
		     travel + settle + NFO_REVERSAL_TIMEOUT_MARGIN_S);
}

static void foc_nfo_update_reversal_state(float observed_phase)
{
	/* 电流模式允许用反向转矩制动，转矩符号不代表速度目标。 */
	if (Controller.ctrl_mode != CONTROL_MODE_VELOCITY_RAMP) {
		g_nfo_reversal_active = false;
		g_nfo_reversal_source = 0U;
		g_nfo_target_direction = 0.0f;
		return;
	}

	float target = Controller.input_velocity;
	float bridge_target = Controller.vel_setpoint;
	float relock_speed = nfo_observer.lock_speed;
	float target_hz = fabsf(target) * (float)Config.pole_pairs;
	float relock_hz = CLAMP(target_hz * NFO_REVERSAL_RELOCK_TARGET_FRACTION,
				NFO_PLL_MIN_ELECTRICAL_HZ,
				NFO_REVERSAL_RELOCK_ELECTRICAL_HZ);

	if (!isfinite(bridge_target))
		bridge_target = target;
	if (!g_nfo_reversal_encoder_seen) {
		g_nfo_reversal_encoder_seq = encoder.phase_seq;
		g_nfo_reversal_encoder_seen = true;
	} else if (encoder.phase_seq != g_nfo_reversal_encoder_seq) {
		g_nfo_reversal_encoder_seq = encoder.phase_seq;
		g_nfo_reversal_encoder_age = 0U;
	} else if (g_nfo_reversal_encoder_age < UINT32_MAX) {
		g_nfo_reversal_encoder_age++;
	}

	if (fabsf(target) > 0.05f) {
		float direction = target > 0.0f ? 1.0f : -1.0f;

		if (g_nfo_target_direction == 0.0f) {
			g_nfo_target_direction = direction;
		} else if (direction != g_nfo_target_direction) {
			g_nfo_target_direction = direction;
			g_nfo_reversal_active = true;
			g_nfo_reversal_relock_ticks = 0U;
			g_nfo_reversal_ticks = 0U;
			g_nfo_reversal_timeout_s =
				foc_nfo_reversal_timeout(bridge_target,
							 relock_hz);
			g_nfo_reversal_phase = g_sl.angle;
			g_nfo_reversal_elec_vel = isfinite(g_nfo_speed_filt) ?
				g_nfo_speed_filt : relock_speed;
			g_nfo_reversal_source = 0U;
		}
	}

	if (!g_nfo_reversal_active)
		return;

	if (++g_nfo_reversal_ticks * CURRENT_MEASURE_PERIOD >=
	    g_nfo_reversal_timeout_s) {
		g_nfo_reversal_active = false;
		g_sl.state = SL_ABORTED;
		g_sl.status = SL_ERR_NFO_LOST;
		return;
	}

	/* Prefer the fresh encoder only while it is actively updating. This provides
	 * a low-speed bridge on equipped benches while retaining NFO/model fallback
	 * when the encoder is absent. */
	if ((g_nfo_reversal_encoder_age <=
	     NFO_REVERSAL_ENCODER_MAX_AGE_TICKS) &&
	    isfinite(encoder.phase) && isfinite(encoder.phase_vel)) {
		float encoder_sync_latency =
			1.0f / (2.0f * (float)ENCODER_TASK_HZ) +
			0.5f * CURRENT_MEASURE_PERIOD;
		float encoder_phase = encoder.phase + encoder.phase_vel *
			(encoder_sync_latency +
			 (float)g_nfo_reversal_encoder_age *
			 CURRENT_MEASURE_PERIOD);

		while (encoder_phase >= M_2PI)
			encoder_phase -= M_2PI;
		while (encoder_phase < 0.0f)
			encoder_phase += M_2PI;
		/* 首次使用编码器时对齐当前控制角，过零期间沿用该偏置。 */
		if (g_nfo_reversal_source != 1U) {
			g_nfo_reversal_encoder_offset =
				wrap_pi_fast(g_sl.angle - encoder_phase);
		}
		encoder_phase += g_nfo_reversal_encoder_offset;
		if (encoder_phase >= M_2PI)
			encoder_phase -= M_2PI;
		else if (encoder_phase < 0.0f)
			encoder_phase += M_2PI;
		g_nfo_reversal_phase = encoder_phase;
		g_nfo_reversal_elec_vel = encoder.phase_vel;
		g_nfo_reversal_source = 1U;
	} else {
		bool observer_phase_available =
			isfinite(observed_phase) && foc_nfo_lockable() &&
			(fabsf(FOC.nfo_phase_vel) >=
			 M_2PI * NFO_PLL_MIN_ELECTRICAL_HZ);
		if (observer_phase_available) {
			g_nfo_reversal_phase = observed_phase;
			g_nfo_reversal_elec_vel = g_nfo_speed_filt;
			g_nfo_reversal_source = 2U;
		} else if (Config.pole_pairs > 0) {
			float pole_pairs = (float)Config.pole_pairs;
			float target_elec_vel = M_2PI * pole_pairs * bridge_target;
			float max_elec_step = M_2PI * pole_pairs *
				fabsf(Config.velocity_ramp_rate) *
				CURRENT_MEASURE_PERIOD;
			float speed_step = CLAMP(target_elec_vel -
				g_nfo_reversal_elec_vel, -max_elec_step,
				max_elec_step);

			g_nfo_reversal_elec_vel += speed_step;
			g_nfo_reversal_phase += g_nfo_reversal_elec_vel *
				CURRENT_MEASURE_PERIOD;
			if (g_nfo_reversal_phase >= M_2PI)
				g_nfo_reversal_phase -= M_2PI;
			else if (g_nfo_reversal_phase < 0.0f)
				g_nfo_reversal_phase += M_2PI;
			g_nfo_reversal_source = 3U;
		}
	}

	float phase_error = isfinite(FOC.nfo_phase) ?
		wrap_pi_fast(FOC.nfo_phase - g_nfo_reversal_phase) : INFINITY;
	/* FOC.nfo_valid 还要求 NFO 与编码器误差小于 0.20 rad。
	 * 反向桥接时可见稳定约 0.33 rad 的编码器相位偏差，尽管 NFO 与
	 * 桥接角仍在 30°内且磁链/速度有效，该标志也会频繁清零，导致
	 * 2 s 桥接超时。这里用观测器自身的磁链和速度有效性，再由上面的
	 * bridge phase_error、方向和重锁速度门槛验证切回条件。 */
	if (nfo_observer.valid && isfinite(relock_speed) &&
	    (fabsf(phase_error) <= NFO_REVERSAL_PHASE_RELOCK_RAD) &&
	    ((target * relock_speed) > 0.0f) &&
	    (fabsf(relock_speed) >= M_2PI * relock_hz)) {
		if (g_nfo_reversal_relock_ticks < NFO_REVERSAL_RELOCK_TICKS)
			g_nfo_reversal_relock_ticks++;
	} else {
		g_nfo_reversal_relock_ticks = 0U;
	}

	if (g_nfo_reversal_relock_ticks >= NFO_REVERSAL_RELOCK_TICKS) {
		g_nfo_reversal_active = false;
		g_nfo_reversal_relock_ticks = 0U;
		g_nfo_reversal_ticks = 0U;
		g_nfo_reversal_phase = FOC.nfo_phase;
		g_nfo_reversal_elec_vel = FOC.nfo_phase_vel;
		g_nfo_reversal_source = 0U;
	}
}

/* 角差归一化到 [-pi, pi]。输入是两角之差 (范围 (-2pi, 2pi)), 一次修正
 * 就够 —— 比 libm 的 remainderf 快很多, 而本函数在 20kHz ISR 里每拍都跑。 */
static float wrap_pi_fast(float x)
{
	if (x > M_PI)
		x -= M_2PI;
	else if (x < -M_PI)
		x += M_2PI;
	return x;
}

/* nfo_flux_phase 只是诊断量, 每 100 拍 (5ms) 算一次就够。
 * atan2f 在 -O0 下开销很大, 每拍算会把 20kHz ISR 顶过 50µs,
 * 导致 ADC 中断丢失 -> FOC_FAULT_ADC (2026-11-25 13:0x 实机踩到)。 */
static uint16_t s_flux_phase_div;

static void foc_nfo_publish(float phase, float phase_vel)
{
	float ctrl_error = wrap_pi_fast(nfo_observer.phase - phase);

	/* 遥测必须与"编码器真值"比: phase 是无感模式下的控制角, 而控制角在
	 * 接管后就是 nfo_phase 本身, 两者相减恒为 0 —— 实测一直显示 0.014 rad
	 * (0.8°), 看起来极准, 实际上完全没有对照。编码器接在板上时就拿它做
	 * 真值, 才能看出观测器真实误差 (这也是唯一能验证 NFO 的手段)。 */
	FOC.nfo_phase = nfo_observer.phase;
	FOC.nfo_phase_vel = nfo_observer.phase_vel;
	FOC.nfo_flux = nfo_observer.flux_magnitude;
	if (++s_flux_phase_div >= 100U) {
		s_flux_phase_div = 0U;
		FOC.nfo_phase_error =
		    wrap_pi_fast(nfo_observer.phase - encoder.phase);
		FOC.nfo_flux_phase =
		    atan2f(nfo_observer.sine, nfo_observer.cosine);
	}
	/* valid 仍然用"与控制角一致"的语义 (接管门限依赖它) */
	FOC.nfo_valid = nfo_has_step && nfo_observer.valid &&
		fabsf(phase_vel) >=
			M_2PI * NFO_PLL_MIN_ELECTRICAL_HZ &&
		fabsf(ctrl_error) <= FOC_NFO_PHASE_MATCH_LIMIT_RAD ?
		1.0f : 0.0f;
}

/* 在任务上下文读取锁存快照，避免下一拍覆盖原始越限值。 */
bool foc_read_phase_trip(foc_phase_trip_t *trip)
{
	bool valid;

	taskENTER_CRITICAL();
	valid = (FOC.fault_code & FOC_FAULT_PHASE_OC_ISR) != 0;
	if (valid)
		*trip = phase_trip;
	taskEXIT_CRITICAL();
	return valid;
}

void FOC_step_set_base(float base)
{
	float lim = Config.current_limit;

	if (step_state == 1U || !isfinite(base))
		return;
	if (base > lim)
		base = lim;
	if (base < -lim)
		base = -lim;
	step_base = base;
}

void FOC_step_start(float amp)
{
	float lim = Config.current_limit;
	float b = step_base;

	if (step_state != 0U)
		return;
	/* 只在使能的 RUN 状态下接受, 否则电流环会在失能时驱动 PWM */
	if (!FOC.is_armed || (foc_get_stage() != RUN) ||
	    foc_sensorless_active())
		return;
	if (!isfinite(amp) || !isfinite(b))
		return;
	b = CLAMP(b, -lim, lim);
	if (b + amp > lim)
		amp = lim - b;
	if (b + amp < -lim)
		amp = -lim - b;
	step_base = b;
	step_amp = amp;
	step_n = 0;
	step_state = 1;
}

uint8_t FOC_step_state(void)
{
	return step_state;
}

uint16_t FOC_step_count(void)
{
	return FOC_STEP_N;
}

uint16_t FOC_step_pre(void)
{
	return FOC_STEP_PRE;
}

const float *FOC_step_data(void)
{
	return &step_buf[0][0];
}

void FOC_step_clear(void)
{
	step_state = 0;
}

/*==================== 20 kHz 环形录波 ====================*/
/* 见 foc.h 的说明。逐拍记录观测器和控制数据，进 SL_NFO 时自动 arm。
 * 缓冲放普通 BSS(DLM), 1500×9×4 = 54KB; 当前 DLM 余量 ~93KB, 够用。
 * ISR 里只在 armed 时写 9 个 float, 平时只多一次判空。 */
static float g_trace_buf[FOC_TRACE_LEN][FOC_TRACE_NCH];
static float g_trace_snap[FOC_TRACE_NCH];
static volatile uint16_t g_trace_head;
static volatile uint8_t g_trace_wrapped; /* 已绕圈: 缓冲里全是最近 LEN 拍 */
static volatile uint8_t g_trace_state;	 /* 0=idle 1=recording 2=frozen */

/* 环形 + 冻结, 而不是"采满即停"。
 * 原因: 失锁时刻不确定 (实测 60~200ms 都出现), 采满即停的话窗口一旦落在
 * 失锁之前就什么都看不到 —— 第一次验证就正好卡在这个坑上 (1500 拍跑到
 * 75ms 时状态还正常, 而失锁发生在之后)。
 * 改成一直绕圈覆盖, 由状态机判失锁时调 foc_trace_freeze() 定住,
 * 这样 dump 出来的永远是"失锁前最近 75ms"。 */
void foc_trace_arm(void)
{
	g_trace_head = 0U;
	g_trace_wrapped = 0U;
	g_trace_state = 1U;
}

void foc_trace_freeze(void)
{
	if (g_trace_state == 1U)
		g_trace_state = 2U;
}

void foc_trace_clear(void)
{
	g_trace_state = 0U;
	g_trace_head = 0U;
	g_trace_wrapped = 0U;
}

uint8_t foc_trace_state(void)
{
	return g_trace_state;
}

uint16_t foc_trace_count(void)
{
	return g_trace_wrapped ? FOC_TRACE_LEN : g_trace_head;
}

/* 缓冲里"最旧样本"的下标: 绕圈后是 head, 未绕圈是 0。
 * 上传时上位机按 np.roll(-start) 还原时间顺序。 */
uint16_t foc_trace_start(void)
{
	return g_trace_wrapped ? g_trace_head : 0U;
}

const float *foc_trace_data(void)
{
	return &g_trace_buf[0][0];
}

/* 在 foc_current 末尾调用: 记下"本拍算出来的控制量", 由 ISR 开头写入缓冲。
 * 放在 current 里而不是 ISR 尾部, 是因为 ISR 有多条 return 路径(标定/开环/
 * 无感/编码器), 逐条插会漏; 而所有电动路径最终都过 foc_current。
 * 代价是缓冲里的数据比写入时刻早一拍(50µs), 相对 75ms 窗口可忽略。 */
static void foc_trace_capture(float control_phase, float ia_alpha,
			      float ib_beta, float v_alpha, float v_beta)
{
	g_trace_snap[0] = control_phase;
	g_trace_snap[1] = FOC.nfo_phase;
	g_trace_snap[2] = encoder.phase;
	g_trace_snap[3] = ia_alpha;
	g_trace_snap[4] = ib_beta;
	g_trace_snap[5] = v_alpha;
	g_trace_snap[6] = v_beta;
	g_trace_snap[7] = FOC.nfo_phase_vel;
	g_trace_snap[8] = g_nfo_speed_filt;
	g_trace_snap[9] = nfo_observer.lock_speed;
	g_trace_snap[10] = FOC.nfo_flux;
	g_trace_snap[11] = (float)g_sl.lost_cnt;
}

/* ISR 开头调用 */
static inline void foc_trace_push(void)
{
	uint16_t h;

	if (g_trace_state != 1U)
		return;
	/* 关断即冻结 —— 必须覆盖过流 trip, 而不只是状态机失锁。
	 * 过流走 foc_check_and_trip, 不经过 SL_FAILED 分支, 只在那边 freeze
	 * 的话 trace 会继续用最后一拍的 snap 填满缓冲 (实测 dump 出来 1500 拍
	 * 方差为 0, 全是常数)。foc_current 在关断后不再被调用, snap 因此
	 * 停更, 正好把"关断前最后一拍"保下来。 */
	if (!FOC.is_armed) {
		g_trace_state = 2U;
		return;
	}
	h = g_trace_head;
	g_trace_buf[h][0] = g_trace_snap[0];
	g_trace_buf[h][1] = g_trace_snap[1];
	g_trace_buf[h][2] = g_trace_snap[2];
	g_trace_buf[h][3] = g_trace_snap[3];
	g_trace_buf[h][4] = g_trace_snap[4];
	g_trace_buf[h][5] = g_trace_snap[5];
	g_trace_buf[h][6] = g_trace_snap[6];
	g_trace_buf[h][7] = g_trace_snap[7];
	g_trace_buf[h][8] = g_trace_snap[8];
	g_trace_buf[h][9] = g_trace_snap[9];
	g_trace_buf[h][10] = g_trace_snap[10];
	g_trace_buf[h][11] = g_trace_snap[11];
	h++;
	if (h >= FOC_TRACE_LEN) {
		h = 0U;
		g_trace_wrapped = 1U;
	}
	g_trace_head = h;
}

/* ADC */
#define VBUS_DIVIDER_RATIO 16.0f
#define ADC_REF_VOLTAGE 3.3f	/* ADC参考电压3.3V */
#define ADC_RESOLUTION 65536.0f /* 16位ADC分辨率 */
#define VBUS_SCALE_FACTOR \
	(VBUS_DIVIDER_RATIO * ADC_REF_VOLTAGE / ADC_RESOLUTION)

/* 上电初值取实际母线标称值 (24V)。原来写 12V: 在第一次读回真实 Vbus 之前,
 * SVPWM 用 1.5/12 归一化, 同一 Vd 指令下实际电压是目标的 2 倍。
 * 虽然 foc_arm() 会等 adc_ready, 但初值贴近实际可以少一个上电瞬态隐患。 */
#define VBUS_DEFAULT 24.0f

bool foc_adc_midpoint(void)
{
	float adc_a_sum = 0;
	float adc_b_sum = 0;
	float adc_c_sum = 0;
	float adc_ibus_sum = 0;
	float adc_va_sum = 0;
	float adc_vb_sum = 0;
	float adc_vc_sum = 0;
	uint32_t times = 0;
	uint32_t ibus_times = 0;
	const uint32_t frames0 = FOC.vadc_frames;

	for (uint8_t i = 0; i < 32; i++) {
		uint16_t va, vb, vc;
		uint16_t ia, ib, ic;
		uint16_t ibus_raw;
		uint32_t f0, f1;

		/* 相电压由 PWM 同步硬件触发, ISR 每拍发布快照。这里只读快照,
		 * 绝不软件触发 TRG0B —— 硬件触发从上电起就一直在跑, 软触发会
		 * 与 20kHz 硬件触发抢同一队列 (TRIG_SW/HW_CFLCT + 撕裂帧)。
		 * 读前后比对帧计数, 避免拿到跨两帧的撕裂快照。 */
		f0 = FOC.vadc_frames;
		va = FOC.va_raw;
		vb = FOC.vb_raw;
		vc = FOC.vc_raw;
		f1 = FOC.vadc_frames;

		if ((f0 != f1) || !adc_current_snapshot(&ia, &ib, &ic)) {
			sys_delay_ms(1);
			continue;
		}

		adc_a_sum += ia;
		adc_b_sum += ib;
		adc_c_sum += ic;
		if (adc1_read_ibus(&ibus_raw)) {
			adc_ibus_sum += ibus_raw;
			ibus_times++;
		}
		adc_va_sum += (float)va;
		adc_vb_sum += (float)vb;
		adc_vc_sum += (float)vc;
		times += 1;
		sys_delay_ms(1);
	}
	/* 相电压队列必须真的在出帧。若 ADC1 硬件触发没起来, va_raw 恒 0,
	 * 但 adc_current_snapshot 仍然成功 —— 原来会把 Va_midpoint 静默标成 0,
	 * adc_ready 照样置 1, 观测器随后拿到恒 0 电压却毫无提示。
	 * 要求整轮至少新增一帧, 否则判标定失败 (任务层报 FOC_FAULT_ADC)。 */
	if ((times < 16U) || (ibus_times < 16U) ||
	    (FOC.vadc_frames == frames0))
		return false;
	FOC.Ia_midpoint = adc_a_sum / times;
	FOC.Ib_midpoint = adc_b_sum / times;
	FOC.Ic_midpoint = adc_c_sum / times;
	FOC.Ibus_midpoint = adc_ibus_sum / ibus_times;
	FOC.Va_midpoint = adc_va_sum / times;
	FOC.Vb_midpoint = adc_vb_sum / times;
	FOC.Vc_midpoint = adc_vc_sum / times;
	FOC.adc_ready = true;
	return true;
}

/* 以 1 kHz 读取并滤波三相电压和母线电压。 */
void foc_update_voltages(void)
{
	uint16_t ibus_raw;
	const float k = (3.3f / 65536.0f) * FOC_VPHASE_DIVIDER;
	static uint32_t last_frames;
	static uint32_t stale_cnt;
	uint16_t va, vb, vc, vbus_raw;
	uint32_t frames;

	if (adc1_read_ibus(&ibus_raw)) {
		FOC.Ibus = ibus_raw;
		FOC.adc_ibus_missed = 0U;
		float ibus =
		    ((float)ibus_raw - FOC.Ibus_midpoint) * FOC_IBUS_SCALE;
		UTILS_LP_FAST(FOC.Ibus_filt, ibus, 0.1f);
		FOC.adc_ibus_frames++;
	} else {
		FOC.adc_ibus_missed++;
	}

	/* 相电压帧由 ADC 中断 (PWM 同步) 采集并发布, 这里只读快照。
	 * 读前后比对帧计数, 避免拿到跨两帧的撕裂快照。 */
	{
		frames = FOC.vadc_frames;
		va = FOC.va_raw;
		vb = FOC.vb_raw;
		vc = FOC.vc_raw;
		vbus_raw = FOC.vbus_raw;
		if (frames != FOC.vadc_frames)
			return; /* 本拍作废, 下一拍再读 */
	}

	if (frames == last_frames) {
		/* 硬件触发队列停更。绝不退回软件触发 TRG0B (会与 20kHz 硬件
		 * 触发抢 DMA 缓冲和完成标志)。
		 * 但单帧校验失败是正常波动, 不应立刻累计成故障: 连续 20ms
		 * 都没有新帧才记一次, 任务层 3 次 (=60ms) 才报 FOC_FAULT_ADC。
		 * 这样偶发丢帧能自愈, 真正停更仍会被抓住。 */
		if (++stale_cnt >= 20U) {
			stale_cnt = 0U;
			FOC.adc_voltage_missed++;
		}
		return;
	}
	stale_cnt = 0U;
	last_frames = frames;
	FOC.adc_voltage_missed = 0;
	FOC.adc_voltage_frames++; /* 成功读到一次 1kHz 电压采样 (去抖用) */

	FOC.Va = ((float)va - FOC.Va_midpoint) * k;
	FOC.Vb = ((float)vb - FOC.Vb_midpoint) * k;
	FOC.Vc = ((float)vc - FOC.Vc_midpoint) * k;

	/* 保护需要看到量程两端；调制另用滤波值和除零保护。 */
	FOC.Vbus = (float)vbus_raw * (3.3f / 65536.0f) * FOC_VBUS_DIVIDER;
	UTILS_LP_FAST(FOC.Vbus_filt, FOC.Vbus, 0.1f);
}

/* PWM 外设死区与栅极驱动器延迟叠加.
 * 实测 (5210, 24V): ures=0.3V/4.15A 时 Voff=0.133V -> 等效死区 ≈138ns,
 * 所以取 140ns (原来按数据手册的 100ns 会少补 0.037V ≈ 0.9A). */
#define DT_DEAD_NS (PWM_DEAD_TIME_NS + 140U)
#define DT_COMP_ITH (0.8f)
#define NFO_DEADTIME_CURRENT_BAND_A 0.16f

/* 母线电压保护: Vbus_filt 被拉到 0 或变 NaN 时回退到标称值。
 * 否则 1.5/Vbus 变成 inf, 调制量/duty 全变 NaN, 观测器电压输入归零 ——
 * 这是 2026-11-25 无感链"接管后 20ms 失锁"的直接原因。 */
static float foc_vbus_safe(void)
{
	float vbus = FOC.Vbus_filt;

	if (!(vbus > 6.0f))
		return VBUS_DEFAULT;
	return vbus;
}

static void foc_voltage(float Vd, float Vq, float phase)
{
	float v_to_mod = 1.5f / foc_vbus_safe();
	float mod_vd = Vd * v_to_mod;
	float mod_vq = Vq * v_to_mod;

	/* 电压矢量限幅到线性调制范围，避免过调制。 */
	float factor = 0.9f * SQRT3_BY_2 / sqrtf(SQ(mod_vd) + SQ(mod_vq));
	if (factor < 1.0f) {
		mod_vd *= factor;
		mod_vq *= factor;
	}

	/* 逆 Park 变换，将 dq 电压转换到 αβ 坐标系。 */
	float alpha, beta;
	float pwm_phase = phase;
	inverse_park(mod_vd, mod_vq, pwm_phase, &alpha, &beta);

	float dtc_a, dtc_b, dtc_c;
	if (0 == SVPWM(alpha, beta, &dtc_a, &dtc_b, &dtc_c)) {
#if DT_COMP_IN_VOLTAGE
		/* 标定实验开关, 判读方法见 foc.h 里 DT_COMP_IN_VOLTAGE 注释 */
		const float dt_comp =
		    g_dead_ns_cur * 1e-9f / CURRENT_MEASURE_PERIOD;
		float ca = ((FOC.Ia - FOC.Ia_midpoint) * FOC_CURRENT_SCALE) /
			   DT_COMP_ITH;
		float cb = ((FOC.Ib - FOC.Ib_midpoint) * FOC_CURRENT_SCALE) /
			   DT_COMP_ITH;
		float cc = ((FOC.Ic - FOC.Ic_midpoint) * FOC_CURRENT_SCALE) /
			   DT_COMP_ITH;
		if (ca > 1.0f) ca = 1.0f; else if (ca < -1.0f) ca = -1.0f;
		if (cb > 1.0f) cb = 1.0f; else if (cb < -1.0f) cb = -1.0f;
		if (cc > 1.0f) cc = 1.0f; else if (cc < -1.0f) cc = -1.0f;
		/* 减号: 实测加号是在叠加畸变 (Voff 0.244 -> 0.133), 见 foc.h */
		dtc_a -= dt_comp * ca;
		dtc_b -= dt_comp * cb;
		dtc_c -= dt_comp * cc;
#endif
		pwm_set_duty(dtc_a, dtc_b, dtc_c);
	}
}

/* 电阻测量的电压由任务给定，在 ADC 中断完成过流检查后施加。 */
void foc_set_resistance_voltage(float voltage)
{
	resistance_voltage = voltage;
}

/* 解除软件强制输出，恢复正常 PWM。 */
static void enable_bldc_pwm_output(void)
{
	for (pwm_channel_t ch = pwm_channel_0; ch <= pwm_channel_5; ch++)
		pwmv2_disable_software_force(PWM, ch);
}

/* 将 PWM 输出强制到无效电平，关闭功率输出。 */
static void disable_bldc_pwm_output(void)
{
	for (pwm_channel_t ch = pwm_channel_0; ch <= pwm_channel_5; ch++) {
		pwmv2_set_force_update_time(PWM, ch, pwm_force_immediately);
		pwmv2_force_update_time_by_shadow(
		    PWM, ch, pwm_force_update_shadow_immediately);
		pwmv2_enable_force_by_software(PWM, ch);
		pwmv2_enable_software_force(PWM, ch);
	}

	pwmv2_shadow_register_unlock(PWM);
	for (pwm_channel_t ch = pwm_channel_0; ch <= pwm_channel_5; ch++)
		pwmv2_force_output(PWM, ch, pwm_force_output_1, false);
	pwmv2_shadow_register_lock(PWM);
}

void foc_disarm(void)
{
	taskENTER_CRITICAL();

	if (FOC.is_armed)
		disable_bldc_pwm_output();
	FOC.is_armed = false;
	FOC.statusword.status.armed = 0;
	/* 校准关断 PWM 后还要保存结果，由调用方决定何时退出。 */
	if (g_sl_ready)
		foc_sensorless_reset();
	resistance_voltage = 0.0f;
	if (step_state == 1U)
		step_state = 0U;

	/* 关断后预置零占空比，避免再次使能时带出旧的比较值。 */
	pwm_set_duty(0.0f, 0.0f, 0.0f);

	FOC.Iq = 0;
	FOC.Iq_filt = 0;
	FOC.Id = 0;
	FOC.Id_filt = 0;
	FOC.Ibus = 0;
	FOC.Ibus_filt = 0;
	FOC.Power_filt = 0;

	FOC.current_ctrl_integral_d = 0;
	FOC.current_ctrl_integral_q = 0;

	FOC.Iq_set = 0;
	foc_nfo_reset();

	taskEXIT_CRITICAL();
}

void foc_arm(void)
{
	if (!FOC.adc_ready || FOC.adc_voltage_frames == 0U) {
		FOC.fault_code |= FOC_FAULT_ADC;
		FOC.statusword.errors.adc_fault = 1;
		return;
	}
	if (FOC.is_armed)
		return;

	taskENTER_CRITICAL();

	FOC.Iq = 0;
	FOC.Iq_filt = 0;
	FOC.Id = 0;
	FOC.Id_filt = 0;
	FOC.Ibus = 0;
	FOC.Ibus_filt = 0;
	FOC.Power_filt = 0;

	FOC.current_ctrl_integral_d = 0;
	FOC.current_ctrl_integral_q = 0;

	/* 故障未清除则拒绝使能 (故障锁存, 需上位机 0x22 禁用 + 0x26 清故障)。
	 * 先查故障再开输出, 避免在故障态短暂使能 PWM。 */
	if (FOC.fault_code != FOC_FAULT_NONE) {
		taskEXIT_CRITICAL();
		return;
	}

	if (FOC.Vbus > Config.protect_over_voltage)
		FOC.fault_code |= FOC_FAULT_OVER_VOLTAGE;
	if (FOC.Vbus < Config.protect_under_voltage)
		FOC.fault_code |= FOC_FAULT_UNDER_VOLTAGE;
	if (FOC.fault_code != FOC_FAULT_NONE) {
		FOC.statusword.errors.errors_code |= (uint16_t)FOC.fault_code;
		taskEXIT_CRITICAL();
		return;
	}

	arm_adc_frame = FOC.adc_current_frames;
	enable_bldc_pwm_output();
	FOC.is_armed = true;
	FOC.statusword.status.armed = 1;

	taskEXIT_CRITICAL();
}

/* NFO 与编码器并行运行。v_alpha/v_beta 是"上一 PWM 周期实际施加"的
 * αβ 电压: 可由占空比重建, 也可由 PWM 同步采到的相电压换算 (见
 * foc_current 里的 vsrc 选择)。观测器的精度几乎完全取决于这一对输入。 */
static void foc_nfo_observe(float v_alpha, float v_beta, float i_alpha,
			    float i_beta, float phase, float phase_vel)
{
	if (!FOC.is_armed || !foc_sensorless_params_ready() ||
	    !foc_motor_params_valid()) {
		FOC.nfo_phase = NAN;
		FOC.nfo_phase_vel = NAN;
		FOC.nfo_phase_error = NAN;
		FOC.nfo_flux = NAN;
		FOC.nfo_valid = 0.0f;
		FOC.nfo_flux_phase = NAN;
		return;
	}

	if (!nfo_observer.initialized) {
		if (!nfo_init(&nfo_observer, foc_nfo_resistance(),
			      Config.phase_inductance, Config.flux_linkage,
			      CURRENT_MEASURE_PERIOD,
			      M_2PI * (float)Config.pole_pairs * Config.velocity_limit,
			      phase, phase_vel, v_alpha, v_beta,
			      i_alpha, i_beta)) {
			FOC.nfo_phase = NAN;
			FOC.nfo_phase_vel = NAN;
			FOC.nfo_phase_error = NAN;
			FOC.nfo_flux = NAN;
			FOC.nfo_valid = 0.0f;
			FOC.nfo_flux_phase = NAN;
			return;
		}

		/* Initialization consumes this voltage/current pair as the seed sample. */
		foc_nfo_publish(phase, phase_vel);
		return;
	}

	nfo_observer.resistance = foc_nfo_resistance();
	nfo_observer.reversal_active = g_nfo_reversal_active;
	if (!nfo_step(&nfo_observer, v_alpha, v_beta, i_alpha, i_beta)) {
		FOC.nfo_phase = NAN;
		FOC.nfo_phase_vel = NAN;
		FOC.nfo_phase_error = NAN;
		FOC.nfo_flux = nfo_observer.flux_magnitude;
		FOC.nfo_valid = 0.0f;
		FOC.nfo_flux_phase = NAN;
		return;
	}

	nfo_has_step = true;
	foc_nfo_publish(phase, phase_vel);
}

void FOC_update_current_ctrl_gain(float bw)
{
	float bandwidth = bw * M_2PI;

	FOC.current_ctrl_p_gain = Config.phase_inductance * bandwidth;
	FOC.current_ctrl_i_gain = Config.phase_resistance * bandwidth;

	Config.current_kp = FOC.current_ctrl_p_gain;
	Config.current_ki = FOC.current_ctrl_i_gain;
}

static void foc_current(float Id_set, float Iq_set, float phase,
			float phase_vel)
{
	float ia = (FOC.Ia - FOC.Ia_midpoint) * FOC_CURRENT_SCALE;
	float ib = (FOC.Ib - FOC.Ib_midpoint) * FOC_CURRENT_SCALE;
	float ic = (FOC.Ic - FOC.Ic_midpoint) * FOC_CURRENT_SCALE;

	float i_alpha, i_beta;
	clarke_transform(ia, ib, ic, &i_alpha, &i_beta);
	tFSMState stage = foc_get_stage();

	/* 观测器输入电压有两种来源, 由 g_vsrc_blend 在两者间线性混合:
	 *   0 = 按占空比重建 (默认). 不受分压器误差影响, 但看到的是
	 *       "我们让它输出多少", 死区与 MOS/二极管压降全被忽略 ——
	 *       离线复现表明 0.2~0.4V 的漏算就能把磁链估到 2 倍。
	 *   1 = PWM 同步采到的实测相电压. 死区/压降是"真的被测到",
	 *       代价是引入分压器增益/零偏误差 (需先标定)。
	 * 注意两者并非严格同时刻: ADC1 队列 4 路比 ADC0 电流队列 3 路慢,
	 * ADC0 ISR 触发时 ADC1 末通道通常还没完成, 所以电压快照固定滞后
	 * 电流一个 PWM 周期 (50µs, 114.7Hz 电频率下约 2° 电角度)。 */
	float obs_va = nfo_applied_voltage_alpha;
	float obs_vb = nfo_applied_voltage_beta;
	/* ADC 在 PWM 重载后触发。本次电流对应刚结束的周期；
	 * 上次 ISR 写入的影子比较值到本次重载才生效。 */
	nfo_applied_voltage_alpha = nfo_pending_voltage_alpha;
	nfo_applied_voltage_beta = nfo_pending_voltage_beta;

	/* 逐拍把混合系数逼向 USB 0x67 设定的目标; 混合系数只在 20kHz
	 * ISR 里写, 不存在跨上下文竞态。 */
	if (g_vsrc_blend < (float)g_vsrc_target) {
		g_vsrc_blend += FOC_VSRC_BLEND_STEP;
		if (g_vsrc_blend > 1.0f)
			g_vsrc_blend = 1.0f;
	} else if (g_vsrc_blend > (float)g_vsrc_target) {
		g_vsrc_blend -= FOC_VSRC_BLEND_STEP;
		if (g_vsrc_blend < 0.0f)
			g_vsrc_blend = 0.0f;
	}

	if (g_vsrc_blend > 0.0f) {
		const float kv = (3.3f / 65536.0f) * FOC_VPHASE_DIVIDER;
		float va = ((float)FOC.va_raw - FOC.Va_midpoint) * kv;
		float vb = ((float)FOC.vb_raw - FOC.Vb_midpoint) * kv;
		float vc = ((float)FOC.vc_raw - FOC.Vc_midpoint) * kv;
		float ma = (2.0f * va - vb - vc) * (1.0f / 3.0f);
		float mb = (vb - vc) * ONE_BY_SQRT3;

		/* 硬件 RC (R_eq 952Ω ∥ C 1µF, τ=0.952ms) 的一阶低通在电频率处
		 * 有可观衰减与滞后 (8rps/112Hz: -17%, -34°)。观测器吃的是
		 * "电压相位", 滞后多少度角差就多少度 (离线仿真 34.9°) ——
		 * 所以必须补偿。已知 τ 与 ωe 时逆网络是 v_true = v·(1+jωτ),
		 * 在 αβ 上就是一次正交交叉项。只补基波: 若做全带宽微分, 会把
		 * 被 RC 压掉 120 倍的 20kHz 方波原样还原, 完全不能用。
		 * ωe 用调用方传入的速度 (编码器/ I-f 频率 / NFO 滤波速度),
		 * 都是平滑量, 不会把速度噪声放大成电压噪声。 */
		float wt = phase_vel * FOC.vsrc_tau;
		if (wt > 1.5f)
			wt = 1.5f; /* ±57°, 覆盖 12rps; 超出说明速度异常 */
		else if (wt < -1.5f)
			wt = -1.5f;
		float ca = ma - wt * mb;
		float cb = mb + wt * ma;

		/* 诊断: 补偿后实测与重建的 αβ 电压差, 反映死区/压降残差 */
		FOC.vsrc_err = hypotf(ca - obs_va, cb - obs_vb);
		obs_va += g_vsrc_blend * (FOC_VMEAS_SIGN * ca - obs_va);
		obs_vb += g_vsrc_blend * (FOC_VMEAS_SIGN * cb - obs_vb);
	} else {
		FOC.vsrc_err = 0.0f;
	}

	if (stage == RUN || stage == ANTICOGGING) {
		/* 磁链积分输入是 v−Ri。按该量估算零偏，保留用于抵消电阻压降
		 * 的电压直流分量。电流有直流分量时，单独滤电压会产生磁链漂移。 */
		const float dc_gain = M_2PI * CURRENT_MEASURE_PERIOD;
		bool aligning = g_sl.state == SL_ALIGN;
		bool acquiring = g_sl.state == SL_NFO && g_sl.direct &&
				 !g_sl.acquired;

		/* 占空比重建下预定位尾段转子已静止，辨识含线阻与死区残差的回路等效电阻。 */
		if (aligning && g_vsrc_blend <= 0.0f &&
		    g_sl.cfg.align_time_s > 0.0f &&
		    g_sl.t_s >= 0.75f * g_sl.cfg.align_time_s) {
			float i_sq = i_alpha * i_alpha + i_beta * i_beta;

			if (i_sq >= 0.25f && Config.phase_resistance > 0.0f) {
				float r_inst = (obs_va * i_alpha +
						obs_vb * i_beta) / i_sq;
				float r_min = 0.5f * Config.phase_resistance;
				float r_max = 3.0f * Config.phase_resistance;

				r_inst = CLAMP(r_inst, r_min, r_max);
				if (!(nfo_eff_resistance > 0.0f))
					nfo_eff_resistance = r_inst;
				else
					nfo_eff_resistance += 0.005f *
						(r_inst - nfo_eff_resistance);
			}
		}

		float r_obs = foc_nfo_resistance();
		float emf_alpha = obs_va - r_obs * i_alpha;
		float emf_beta = obs_vb - r_obs * i_beta;
		float interval_va = obs_va;
		float interval_vb = obs_vb;

		/* 占空比重建在静态定位时无分压零偏，避免将串联压降误学为固定轴偏置。 */
		if (!acquiring && (!aligning || g_vsrc_blend > 0.0f)) {
			nfo_emf_dc_alpha += dc_gain *
				(emf_alpha - nfo_emf_dc_alpha);
			nfo_emf_dc_beta += dc_gain *
				(emf_beta - nfo_emf_dc_beta);
		}
		obs_va -= nfo_emf_dc_alpha;
		obs_vb -= nfo_emf_dc_beta;
		FOC.nfo_valpha = obs_va;
		FOC.nfo_vbeta = obs_vb;
		foc_nfo_observe(obs_va, obs_vb, i_alpha, i_beta, phase,
				phase_vel);
		if (acquiring) {
			uint32_t window = g_sl.cfg.handover_hold / 2U;

			/* 等长窗口自行消偏，用去直流前的区间电压检验转动。 */
			if (isfinite(FOC.nfo_phase))
				nfo_motion_step(&nfo_startup_motion,
					&nfo_observer, window, interval_va,
					interval_vb, i_alpha, i_beta);
			else
				nfo_motion_reset(&nfo_startup_motion);
		}
	}

	float i_d, i_q;
	park_transform(i_alpha, i_beta, phase, &i_d, &i_q);

	float i_d_err = Id_set - i_d;
	float i_q_err = Iq_set - i_q;
	float v_d =
	    i_d_err * FOC.current_ctrl_p_gain + FOC.current_ctrl_integral_d;
	float v_q =
	    i_q_err * FOC.current_ctrl_p_gain + FOC.current_ctrl_integral_q;

	/* 反电势前馈与 d/q 解耦；标定期间关闭以保持模型不变。 */
	if (FOC.ff_enable && !FOC.calib_mode) {
		v_d += -phase_vel * Config.phase_inductance * i_q;
		v_q += phase_vel *
		       (Config.phase_inductance * i_d + Config.flux_linkage);
	}

	FOC.Vd_out = v_d;
	FOC.Vq_out = v_q;
	FOC.Vmag = sqrtf(SQ(v_d) + SQ(v_q));

	/* 将电压值归一化为 SVPWM 调制输入。 */
	float v_to_mod = 1.5f / foc_vbus_safe();
	float mod_vd = v_d * v_to_mod;
	float mod_vq = v_q * v_to_mod;

	/* 电压矢量限幅到线性调制范围，避免过调制。 */
	float factor = 0.9f * SQRT3_BY_2 / sqrtf(SQ(mod_vd) + SQ(mod_vq));
	if (factor < 1.0f) {
		mod_vd *= factor;
		mod_vq *= factor;
		FOC.current_ctrl_integral_d *= 0.99f;
		FOC.current_ctrl_integral_q *= 0.99f;
		FOC.saturated = true;
	} else {
		FOC.saturated = false;
		FOC.current_ctrl_integral_d +=
		    i_d_err *
		    (FOC.current_ctrl_i_gain * CURRENT_MEASURE_PERIOD);
		FOC.current_ctrl_integral_q +=
		    i_q_err *
		    (FOC.current_ctrl_i_gain * CURRENT_MEASURE_PERIOD);
	}

	/* 按电角速度外推一个电流环周期，补偿采样至 PWM 生效的延迟。 */
	float alpha, beta;
	float pwm_phase = phase + phase_vel * CURRENT_MEASURE_PERIOD;
	inverse_park(mod_vd, mod_vq, pwm_phase, &alpha, &beta);

	/* 把 dtc 用局部变量代替 volatile 字段: 只在 ISR 里用, 无需跨上下文可见 */
	float dtc_a, dtc_b, dtc_c;
	if (0 == SVPWM(alpha, beta, &dtc_a, &dtc_b, &dtc_c)) {
		/*
		 * The compare-duty correction below compensates the hardware dead time.
		 * Reconstruct NFO voltage from the base SVPWM duties so the observer
		 * does not count that compensation as extra motor terminal voltage.
		 */
		float nfo_duty_a = CLAMP(dtc_a, 0.0f, 0.96f);
		float nfo_duty_b = CLAMP(dtc_b, 0.0f, 0.96f);
		float nfo_duty_c = CLAMP(dtc_c, 0.0f, 0.96f);

		/* 死区补偿: 用"给定 dq 电流"反算三相电流方向来定补偿极性.
		 * 绝不能用实测相电流: 那是一条正反馈支路, 增量增益
		 *     Vbus·(DT_DEAD_NS/T_pwm)/DT_COMP_ITH
		 *     = 24V×0.56%/0.8A = 0.17 V/A
		 * 5210 相电阻只有 0.04Ω, 等效电阻变成负的 -> 小电流段自激
		 * (一拍打到电压轨, 25µs 冲 12A), 一进闭环就撞 12A 硬限幅.
		 * 用给定值则是纯前馈: 只算电压, 不构成环路, 不会自激.
		 * 由 ia+ib+ic=0 可以从 (id,iq,θ) 直接得到三相电流方向.
		 * 极性符号由 0x27 的 Voff 实测确定 (见 foc.h DT_COMP_IN_VOLTAGE). */
		const float dt_comp =
		    g_dead_ns_cur * 1e-9f / CURRENT_MEASURE_PERIOD;
		float i_alpha_cmd, i_beta_cmd;
		float ca, cb, cc;

		inverse_park(Id_set, Iq_set, phase, &i_alpha_cmd,
			     &i_beta_cmd);
		ca = i_alpha_cmd / DT_COMP_ITH;
		cb = (-0.5f * i_alpha_cmd + SQRT3_BY_2 * i_beta_cmd) /
		     DT_COMP_ITH;
		cc = (-0.5f * i_alpha_cmd - SQRT3_BY_2 * i_beta_cmd) /
		     DT_COMP_ITH;
		if (ca > 1.0f) ca = 1.0f;
		else if (ca < -1.0f) ca = -1.0f;
		if (cb > 1.0f) cb = 1.0f;
		else if (cb < -1.0f) cb = -1.0f;
		if (cc > 1.0f) cc = 1.0f;
		else if (cc < -1.0f) cc = -1.0f;
		/* 减号: 与 FOC_voltage 一致 (实测加号是在叠加畸变, 见 foc.h) */
		dtc_a -= dt_comp * ca;
		dtc_b -= dt_comp * cb;
		dtc_c -= dt_comp * cc;

		FOC.duty_a_base = nfo_duty_a;
		FOC.duty_b_base = nfo_duty_b;
		FOC.duty_c_base = nfo_duty_c;
		float fade_speed = 2.0f * M_2PI * NFO_PLL_MIN_ELECTRICAL_HZ;
		float speed = fabsf(g_nfo_speed_filt);
		if (g_sl.direct && speed < fade_speed && sl_active(&g_sl)) {
			/* 小电流时占空比前馈只补了部分死区。估算端用实测
			 * 电流方向扣除剩余的压降，避免把它积分为转子磁链。 */
			float blend = fminf(2.0f * (1.0f - speed / fade_speed), 1.0f);
			float sa = CLAMP(ia / NFO_DEADTIME_CURRENT_BAND_A, -1.0f, 1.0f);
			float sb = CLAMP(ib / NFO_DEADTIME_CURRENT_BAND_A, -1.0f, 1.0f);
			float sc = CLAMP(ic / NFO_DEADTIME_CURRENT_BAND_A, -1.0f, 1.0f);

			nfo_duty_a = CLAMP(nfo_duty_a + blend * dt_comp * (sa - ca),
					  0.0f, 0.96f);
			nfo_duty_b = CLAMP(nfo_duty_b + blend * dt_comp * (sb - cb),
					  0.0f, 0.96f);
			nfo_duty_c = CLAMP(nfo_duty_c + blend * dt_comp * (sc - cc),
					  0.0f, 0.96f);
		}
		/* PWM 上桥输出极性与 SVPWM 比较值反相，恢复基准高边占空比后还原 αβ 电压。 */
		nfo_pending_voltage_alpha = -foc_vbus_safe() *
			(2.0f * nfo_duty_a - nfo_duty_b - nfo_duty_c) / 3.0f;
		nfo_pending_voltage_beta = -foc_vbus_safe() *
			(nfo_duty_b - nfo_duty_c) * ONE_BY_SQRT3;
		/* 发布补偿前后占空比供录波回放。 */
		FOC.duty_a_comp = dtc_a;
		FOC.duty_b_comp = dtc_b;
		FOC.duty_c_comp = dtc_c;
		pwm_set_duty(dtc_a, dtc_b, dtc_c);
	}

	FOC.Iq = i_q;
	UTILS_LP_FAST(FOC.Iq_filt, FOC.Iq, 0.01f);
	FOC.Id = i_d;
	UTILS_LP_FAST(FOC.Id_filt, FOC.Id, 0.01f);

	/* 表贴式 PMSM 转矩估算：T = 1.5 × 极对数 × 磁链 × Iq。 */
	FOC.torque =
	    1.5f * (float)Config.pole_pairs * Config.flux_linkage * i_q;

	FOC.Power_filt = 1.5f * (v_d * i_d + v_q * i_q);

	/* 20kHz 录波快照: 记本拍控制量, 由 ISR 开头写进环形缓冲 */
	foc_trace_capture(phase, i_alpha, i_beta,
			  FOC.nfo_valpha, FOC.nfo_vbeta);
}

static void foc_sensorless_current(float id, float iq, float phase,
				  float elec_vel)
{
	float limit = Config.current_limit;
	float magnitude_squared = id * id + iq * iq;

	if (magnitude_squared > limit * limit) {
		float scale = limit / sqrtf(magnitude_squared);

		id *= scale;
		iq *= scale;
	}
	foc_current(id, iq, phase, elec_vel);
}

static void foc_try_start_assist(void)
{
	float target, current, limit;
	bool current_mode;

	if (g_sl.direct_proven || Config.pole_pairs <= 0 ||
	    !(Config.current_limit > 0.0f) ||
	    g_sl.cfg.handover_hz > Config.velocity_limit *
		(float)Config.pole_pairs ||
	    fabsf(g_nfo_speed_filt) >= M_2PI * g_sl.cfg.handover_hz)
		return;

	current_mode = Controller.ctrl_mode == CONTROL_MODE_CURRENT_RAMP;
	target = current_mode ? Controller.input_current :
		Controller.input_velocity;
	if (!isfinite(target) || target == 0.0f)
		return;

	limit = fminf(Config.current_limit, g_sl.cfg.if_current_a);
	current = g_sl.cfg.align_current_a;
	if (current_mode)
		current = fmaxf(current, fabsf(target));
	current = copysignf(fminf(current, limit), target);
	/* 低速失去反电势时暂用强制角，仍由原电流环控制 Iq。 */
	(void)sl_start_assist(&g_sl, FOC.Iq_set, current,
			      fabsf(Config.current_ramp_rate));
}

static void foc_if_handover_current(float *id, float *iq)
{
	uint32_t ticks = g_sl.nfo_ticks;
	uint32_t blend = g_sl.cfg.angle_blend_ticks;
	float limit = Config.current_limit;

	if (ticks <= blend) {
		float hold = CLAMP(sl_if_hold_iq(&g_sl), -limit, limit);
		float phase_delta = g_sl.angle - g_sl.if_angle;

		/* 角度切换时保持定子坐标系中的电流矢量连续。 */
		park_transform(0.0f, hold, phase_delta, id, iq);
		g_sl.id_base = *id;
	} else {
		float target = g_sl.if_direction * g_sl_openloop_iq_set;
		float step = fabsf(Config.current_ramp_rate) *
			CURRENT_MEASURE_PERIOD;

		*id = sl_id_ref(&g_sl, *iq, target);
		if (ticks < g_sl_openloop_ticks)
			*iq += CLAMP(target - *iq, -step, step);
	}

	FOC.Iq_set = *iq;
	if (ticks >= blend && ticks >= g_sl_openloop_ticks) {
		/* 速度/电流任务从已施加的转矩开始，避免接管电流阶跃。 */
		Controller.vel_setpoint = foc_sensorless_speed_rps();
		Controller.vel_integrator = *iq;
		Controller.cur_setpoint = *iq;
		g_sl_closed = true;
	}
}

/*==================== ADC 采样峰峰值诊断 ====================*/
/* 在 20 kHz 的 ISR 里按 200 ms 窗口统计原始码值的 min/max, 折算成安培.
 * 必须在这里统计: 遥测只有 200 Hz, 用遥测波形量 20 kHz 的采样噪声会
 * 漏掉大部分峰值 (实测会低估 5~10 倍). */
#define FOC_ADC_PP_WINDOW 4000U

static uint16_t adc_pp_min[3];
static uint16_t adc_pp_max[3];
static uint16_t adc_pp_cnt;
static bool adc_pp_seeded;

static void foc_adc_pp_track(uint16_t ia, uint16_t ib, uint16_t ic)
{
	const uint16_t v[3] = {ia, ib, ic};
	uint8_t i;

	if (!adc_pp_seeded) {
		for (i = 0U; i < 3U; i++) {
			adc_pp_min[i] = v[i];
			adc_pp_max[i] = v[i];
		}
		adc_pp_seeded = true;
		adc_pp_cnt = 0U;
		return;
	}

	for (i = 0U; i < 3U; i++) {
		if (v[i] < adc_pp_min[i])
			adc_pp_min[i] = v[i];
		if (v[i] > adc_pp_max[i])
			adc_pp_max[i] = v[i];
	}

	if (++adc_pp_cnt >= FOC_ADC_PP_WINDOW) {
		for (i = 0U; i < 3U; i++)
			FOC.adc_pp[i] =
			    (float)(adc_pp_max[i] - adc_pp_min[i]) *
			    FOC_CURRENT_SCALE;
		adc_pp_seeded = false;
	}
}

void foc_adc_callback(uint16_t ia_raw, uint16_t ib_raw, uint16_t ic_raw)
{
	/* 20kHz 录波: 先把上一拍算出的控制量写进环形缓冲 (armed 时才写) */
	foc_trace_push();

	/* 死区补偿量向目标渐变: 台架用 0x6A 在线微调时, 突变 140ns 相当于
	 * 4% 周期电压阶跃, 低电感电机上会直接拉出大电流。 */
	if (g_dead_ns_cur < FOC.dead_comp_ns) {
		g_dead_ns_cur += FOC_DEAD_NS_SLEW;
		if (g_dead_ns_cur > FOC.dead_comp_ns)
			g_dead_ns_cur = FOC.dead_comp_ns;
	} else if (g_dead_ns_cur > FOC.dead_comp_ns) {
		g_dead_ns_cur -= FOC_DEAD_NS_SLEW;
		if (g_dead_ns_cur < FOC.dead_comp_ns)
			g_dead_ns_cur = FOC.dead_comp_ns;
	}

	foc_adc_pp_track(ia_raw, ib_raw, ic_raw);
	float ia = ((float)ia_raw - FOC.Ia_midpoint) * FOC_CURRENT_SCALE;
	float ib = ((float)ib_raw - FOC.Ib_midpoint) * FOC_CURRENT_SCALE;
	float ic = ((float)ic_raw - FOC.Ic_midpoint) * FOC_CURRENT_SCALE;
	float limit = Config.protect_over_current;
	tFSMState stage = foc_get_stage();

	/* adc.c 传来原始码值, 在这里存入 FOC 结构体 (保持分层清洁) */
	FOC.Ia = (float)ia_raw;
	FOC.Ib = (float)ib_raw;
	FOC.Ic = (float)ic_raw;

	/* 更新帧计数 (adc.c 内部也维护, 这里保持 FOC 结构体对外可见).
	 * 注意: adc_current_missed 不能在此镜像 —— 本回调只在有效帧被调用,
	 * 且调用前 adc.c 刚把它清零, 镜像恒为 0; 改由 FOC 任务直接读。 */
	FOC.adc_current_frames = adc_current_frames();

	/* 看门狗心跳: 每拍递增, FOC 任务确认其在增才喂狗 */
	g_wdg_adc_cnt++;

	FOC.isum = ia + ib + ic;

	/* 先取上一帧再触发下一帧，避免复制期间 DMA 重写缓冲。 */
	{
		static uint8_t vdiv;
		uint16_t va, vb, vc, vbus;

		if (adc1_latest_voltages(&va, &vb, &vc, &vbus)) {
			FOC.va_raw = va;
			FOC.vb_raw = vb;
			FOC.vc_raw = vc;
			FOC.vbus_raw = vbus;
			FOC.vadc_frames++;
		}
		if (++vdiv >= 2U) {
			vdiv = 0U;
			adc1_request_voltages();
		}
	}

	/* 所有输出模式共用实测三相保护，Ic 重构只供控制环使用。 */
	if (FOC.is_armed && (fabsf(ia) > limit || fabsf(ib) > limit ||
			     fabsf(ic) > limit)) {
		disable_bldc_pwm_output();
		phase_trip.ia = ia;
		phase_trip.ib = ib;
		phase_trip.ic = ic;
		phase_trip.limit = limit;
		phase_trip.resistance_voltage = resistance_voltage;
		phase_trip.inductance_amplitude =
		    FOC.calib_vinj_mode ? FOC.vinj_amp : 0.0f;
		phase_trip.motor_profile = Config.motor_profile;
		phase_trip.frames_since_arm =
		    FOC.adc_current_frames - arm_adc_frame;
		phase_trip.id = FOC.Id;
		phase_trip.iq = FOC.Iq;
		phase_trip.iq_cmd =
		    FOC.calib_mode ? FOC.calib_iq : FOC.Iq_set;
		phase_trip.vd = FOC.Vd_out;
		phase_trip.vq = FOC.Vq_out;
		phase_trip.int_d = FOC.current_ctrl_integral_d;
		phase_trip.int_q = FOC.current_ctrl_integral_q;
		phase_trip.angle = FOC.calib_mode ? FOC.calib_angle
						  : encoder.phase;
		phase_trip.kp = FOC.current_ctrl_p_gain;
		phase_trip.ki = FOC.current_ctrl_i_gain;
		FOC.fault_code |= FOC_FAULT_PHASE_OC_ISR;
		FOC.statusword.errors.phase_oc = 1;
		FOC.is_armed = false;
		FOC.statusword.status.armed = 0;
		if (step_state == 1U)
			step_state = 0U;
		return;
	}

	if (FOC.adc_ready) {
		float ic_fix = FOC.Ic_midpoint -
			       (FOC.Ia - FOC.Ia_midpoint) -
			       (FOC.Ib - FOC.Ib_midpoint);
		if (ic_fix < 0.0f)
			ic_fix = 0.0f;
		else if (ic_fix > 65535.0f)
			ic_fix = 65535.0f;
		FOC.Ic = ic_fix;
	}

	/* RUN 退出后，阶跃给定随之作废。 */
	if ((step_state == 1U) &&
	    (!FOC.is_armed || (stage != RUN) || foc_sensorless_active()))
		step_state = 0U;

	/* 锁定转子时记录 Iq 阶跃响应，用于分析电流环带宽。 */
	if (step_state == 1U) {
		uint16_t n = step_n;
		float ref = (n < FOC_STEP_PRE) ? step_base
					       : (step_base + step_amp);

		foc_current(0.0f, ref, encoder.phase, 0.0f);
		if (n < FOC_STEP_N) {
			step_buf[n][0] = FOC.Iq;
			step_buf[n][1] = ref;
			step_buf[n][2] = FOC.Vq_out;
			step_n = (uint16_t)(n + 1U);
		}
		if (step_n >= FOC_STEP_N)
			step_state = 2U;
		return;
	}

	/* 实时波形从电流环采样分频，阶跃数据单独打包。 */
	static uint16_t vofa_div = 0;

	if (step_state == 0U) {
		if (++vofa_div >= vofa_sample_decim) {
			vofa_div = 0;
			vofa_push_sample();
		}
	}

	if (!FOC.is_armed)
		return;

	/* 电感标定：在 α 轴注入正弦电压。 */
	if (FOC.calib_vinj_mode) {
		FOC.inj_phase += FOC.vinj_omega * CURRENT_MEASURE_PERIOD;
		if (FOC.inj_phase >= M_2PI)
			FOC.inj_phase -= M_2PI;

		float s = sin_f32(FOC.inj_phase);
		if (FOC.vinj_acc) {
			FOC.vinj_sum_sin += ia * s;
			FOC.vinj_sum_cos += ia * cos_f32(FOC.inj_phase);
			FOC.vinj_samples++;
		}
		foc_voltage(FOC.vinj_dc + FOC.vinj_amp * s, 0.0f, 0.0f);
		return;
	}

	/* 开环电流标定使用标定任务下发的角度。 */
	if (FOC.calib_mode) {
		if (FOC.calib_adv_angle) {
			FOC.calib_angle +=
			    FOC.calib_phase_vel * CURRENT_MEASURE_PERIOD;
			while (FOC.calib_angle >= M_2PI)
				FOC.calib_angle -= M_2PI;
			while (FOC.calib_angle < 0.0f)
				FOC.calib_angle += M_2PI;
		}
		foc_current(FOC.calib_id, FOC.calib_iq, FOC.calib_angle,
			    FOC.calib_phase_vel);
		return;
	}

	if (stage == CALIBRATION) {
		float voltage = resistance_voltage;

		if (voltage > 0.0f)
			foc_voltage(voltage, 0.0f, 0.0f);
		else
			pwm_set_duty(0.0f, 0.0f, 0.0f);
		return;
	}

	if ((stage != RUN) && (stage != ANTICOGGING))
		return;

	/* 调试: 开环固定矢量 (旁路电流环) */
	if (FOC.openloop_voltage > 0.0f) {
		foc_voltage(FOC.openloop_voltage, 0, FOC.openloop_angle);
		return;
	}

	/* ---- 无感启动链: 角度源切到状态机, 不再依赖编码器 ---- */
	if (g_sl_ready && sl_active(&g_sl)) {
		sl_state_t prev = g_sl.state;
		float nfo_phase = FOC.nfo_phase;
		float nfo_elec_vel = FOC.nfo_phase_vel;
		bool acquiring = g_sl.direct && !g_sl.acquired;
		/* 锁相后单独跟踪控制角，避免速度反馈和前馈的限加速拖慢 Park 角。 */
		static float tracked_nfo_phase;
		static float tracked_nfo_vel;
		if (prev == SL_NFO && !acquiring && isfinite(nfo_phase) &&
		    isfinite(nfo_elec_vel) && isfinite(tracked_nfo_phase) &&
		    isfinite(tracked_nfo_vel)) {
			nfo_phase = sl_track_nfo_phase(tracked_nfo_phase,
				&tracked_nfo_vel, nfo_phase, nfo_elec_vel,
				CURRENT_MEASURE_PERIOD);
		} else {
			tracked_nfo_vel = nfo_elec_vel;
		}
		tracked_nfo_phase = nfo_phase;
		if (prev == SL_NFO && !acquiring)
			foc_nfo_update_reversal_state(nfo_phase);
		bool reversal_bridge = g_nfo_reversal_active;
		sl_nfo_quality_t quality = SL_NFO_INVALID;
		float sl_nfo_phase = reversal_bridge ?
			g_nfo_reversal_phase : nfo_phase;
		float sl_nfo_vel = reversal_bridge ?
			g_nfo_reversal_elec_vel : tracked_nfo_vel;

		if (acquiring) {
			bool current_mode =
				Controller.ctrl_mode == CONTROL_MODE_CURRENT_RAMP;
			float target = current_mode ? Controller.input_current :
				Controller.input_velocity;
			float lam = Config.flux_linkage;

			g_nfo_target_direction = (target > 0.0f) - (target < 0.0f);
			bool flux_ok = foc_nfo_flux_usable(FOC.nfo_flux, lam);
			/* 差分运动已确认时允许磁链短暂超上限，防止冻结控制角引发来回摇摆。 */
			bool motion_flux_ok = nfo_startup_motion.confirmed &&
				isfinite(FOC.nfo_flux) && isfinite(lam) &&
				lam > 0.0f && FOC.nfo_flux >= 0.5f * lam &&
				FOC.nfo_flux <= 2.5f * lam;
			bool usable = nfo_has_step && isfinite(nfo_phase) &&
				isfinite(nfo_elec_vel) &&
				(flux_ok || motion_flux_ok) &&
				target * nfo_elec_vel > 0.0f;
			uint32_t max_gap = g_sl.cfg.nfo_lost_hold;

			if (usable && flux_ok && nfo_startup_motion.confirmed) {
				nfo_startup_motion_gap = 0U;
				nfo_startup_motion_seen = true;
				quality = SL_NFO_CONFIRMED;
			} else if (!nfo_startup_motion_seen ||
				   nfo_startup_motion_gap < max_gap) {
				if (nfo_startup_motion_seen)
					nfo_startup_motion_gap++;
				/* 校验中断时，拒绝可能反转转矩的相位变化。 */
				float advance = g_sl.elec_vel *
					CURRENT_MEASURE_PERIOD;
				float error = wrap_pi_fast(
					nfo_phase - g_sl.angle - advance);

				if (usable &&
				    (g_sl.elec_vel == 0.0f ||
				     target * g_sl.elec_vel > 0.0f) &&
				    fabsf(error) < 0.5f * M_PI)
					quality = SL_NFO_TRACKABLE;
			}
		} else if (reversal_bridge || foc_nfo_lockable()) {
			quality = SL_NFO_CONFIRMED;
		} else if (g_sl.direct && !g_sl.direct_proven &&
			   nfo_has_step && isfinite(nfo_phase) &&
			   isfinite(nfo_elec_vel) &&
			   foc_nfo_flux_usable(FOC.nfo_flux,
					       Config.flux_linkage) &&
			   g_nfo_target_direction * nfo_elec_vel > 0.0f) {
			quality = SL_NFO_TRACKABLE;
		}
		sl_step(&g_sl, CURRENT_MEASURE_PERIOD, quality,
			sl_nfo_phase, sl_nfo_vel);
		if (g_sl.direct && (g_sl.state == SL_FAILED ||
				    g_sl.state == SL_ABORTED))
			foc_try_start_assist();

		if (prev == SL_ALIGN && g_sl.direct && g_sl.state == SL_NFO) {
			/* 用静止角播种，保留已学习的电压偏置和 PWM 电压历史。 */
			foc_nfo_reset_estimate();
			tracked_nfo_phase = g_sl.angle;
			tracked_nfo_vel = 0.0f;
			g_nfo_speed_filt = 0.0f;
			g_nfo_hold_ticks = FOC_SL_SPEED_HOLD_TICKS;
			g_sl_closed = true;
			FOC.Iq_set = 0.0f;
			foc_trace_arm();
		} else if ((prev != SL_NFO) && (g_sl.state == SL_NFO)) {
			g_nfo_target_direction =
				g_sl.elec_vel >= 0.0f ? 1.0f : -1.0f;
			g_nfo_reversal_active = false;
			g_nfo_reversal_relock_ticks = 0U;
			g_nfo_reversal_ticks = 0U;
			foc_nfo_update_reversal_state(nfo_phase);

			/* 接管瞬间自动开始 20kHz 录波: 之后 75ms 的逐拍数据
			 * 直接落到环形缓冲, 由 0x6D 上传。手掐时机抓不到这里。 */
			foc_trace_arm();
			/* 立即换帧时保留积分电压的定子矢量。 */
			if (g_sl.cfg.angle_blend_ticks == 0U) {
				float id = FOC.current_ctrl_integral_d;
				float iq = FOC.current_ctrl_integral_q;
				float cd = cos_f32(g_sl.blend_off);
				float sd = sin_f32(g_sl.blend_off);

				FOC.current_ctrl_integral_d = id * cd + iq * sd;
				FOC.current_ctrl_integral_q =
					-id * sd + iq * cd;
			}

			g_sl_closed = false;
			g_nfo_speed_filt = M_2PI * g_sl.if_hz *
				g_sl.if_direction;
			g_nfo_hold_ticks = 0U;
		}

		if (g_sl.state == SL_NFO) {
			/* 前 15ms 冻结在 I-f 频率对应的速度上。
			 *
			 * 试过去掉这段冻结、从第 0 拍就跟踪 FOC.nfo_phase_vel,
			 * 结果更差 (电流冲到 8.4A、nvel 摆到 −1098~1597): 接管
			 * 瞬间 PLL 速度噪声最大, 直接拿去做电压前馈 ω·λ 会让
			 * 电压矢量跟着抖, 在 L=2.64µH 上立刻放大成电流冲击。
			 * 所以保留冻结 —— 它同时兼顾了"开环段结束时要有一个
			 * 已经收敛的速度值"这个需求 (开环 100ms >> 15ms)。 */
			if (g_nfo_hold_ticks < FOC_SL_SPEED_HOLD_TICKS) {
				g_nfo_hold_ticks++;
			} else {
				float spd = FOC.nfo_phase_vel;

				if (acquiring && quality == SL_NFO_INVALID)
					spd = 0.0f;
				if (!isfinite(spd))
					spd = g_nfo_speed_filt;
				float step = (spd - g_nfo_speed_filt) *
					     FOC_NFO_FEEDBACK_FILTER_ALPHA;

				step = CLAMP(step, -FOC_NFO_SPEED_SLEW,
					     FOC_NFO_SPEED_SLEW);
				g_nfo_speed_filt += step;
			}
		}

		FOC.sl_state = (float)g_sl.state;
		FOC.sl_angle_err = g_sl.angle_err;
		FOC.sl_if_hz = g_sl.if_hz;
		FOC.sl_vel_diff = g_sl.vel_diff_ema;
		FOC.sl_hold_cnt = (float)g_sl.hold_cnt;
		FOC.sl_status = (float)g_sl.status;
		FOC.sl_ticks = (float)g_sl.ticks;

		if ((g_sl.state == SL_FAILED) || (g_sl.state == SL_ABORTED)) {
			/* 启动超时/未锁相/接管后失锁: 立刻关断, 由任务层上报故障 */
			disable_bldc_pwm_output();
			FOC.is_armed = false;
			FOC.statusword.status.armed = 0;
			FOC.fault_code |= FOC_FAULT_SENSORLESS;
			FOC.statusword.errors.errors_code |=
			    (uint16_t)FOC_FAULT_SENSORLESS;
			/* 让任务层把 stage 退回 IDLE。
			 * 少了这一步, stage 会卡在 RUN: foc_sensorless_start() 里
			 * `stage == RUN` 直接返回 false, 于是**每次无感失败都必须
			 * 复位板子**才能再试 (2026-11-25 实测, 一天内 JLink 复位十
			 * 几次)。foc_fault_request 只置请求标志, 真正的状态转移由
			 * Task_FOC 执行 —— 那里才能安全调用 foc_disarm() 的
			 * taskENTER_CRITICAL, 从本 ISR 里直接调会违反 FreeRTOS 约定。
			 * 本分支只会在失败那一拍进入一次: sl_active() 对 SL_FAILED/
			 * SL_ABORTED 返回 false, 下一拍就跳过整个无感分支。 */
			foc_trace_freeze(); /* 定住失锁前最近 75ms */
			foc_fault_request(IDLE);
			return;
		}

		float sl_phase = g_sl.angle + FOC.phase_offset;
		FOC.control_phase = sl_phase;
		FOC.nfo_reversal_active = (float)g_nfo_reversal_source;
		if (sl_override_idq(&g_sl)) {
			foc_sensorless_current(sl_id_cmd(&g_sl),
					       sl_iq_cmd(&g_sl), sl_phase,
					       g_sl.elec_vel);
		} else {
			float limit = Config.current_limit;
			float iq_sl = CLAMP(FOC.Iq_set, -limit, limit);
			float iq_target = Controller.ctrl_mode ==
				CONTROL_MODE_CURRENT_RAMP ?
				Controller.input_current :
				g_sl.cfg.align_current_a;
			float id_sl;

			if (!g_sl.direct && !g_sl_closed)
				foc_if_handover_current(&id_sl, &iq_sl);
			else
				id_sl = sl_id_ref(&g_sl, iq_sl, iq_target);
			/* 电压前馈必须用滤波后的速度, 不能用 nfo_phase_vel:
			 * NFO 的 PLL 速度噪声极大 (80Hz 恒速实测 std≈128 rad/s,
			 * 尖峰到 ±1500)。前馈项 v_q += ω·λ 在 ω 尖峰时凭空多出
			 * ~0.8V, 而 L 只有 2.64µH —— 0.4V 的误差 100µs 就能拉出
			 * 11A。实测接管后 1~3ms 内必然撞 12A 硬限幅 (快照
			 * OCIQ=11.5A 而指令只有 3.3A)。 */
			float feedforward_elec_vel = g_nfo_reversal_active ?
				g_nfo_reversal_elec_vel : g_nfo_speed_filt;
			/* 接管前的速度还在验证，禁止它产生反电势前馈。 */
			if (g_sl.direct && !g_sl.acquired)
				feedforward_elec_vel = 0.0f;
			foc_sensorless_current(id_sl, iq_sl, sl_phase,
					       feedforward_elec_vel);
		}
		return;
	}

	/* 编码器以 2.5 kHz 更新，电流环为 20 kHz；按速度外推中间角度。 */
	static float phase_est;
	static uint32_t phase_seq_seen;

	if (encoder.phase_seq != phase_seq_seen) {
		/* 重同步时补偿编码器采样到发布的固定延迟。 */
		float sync_latency =
		    1.0f / (2.0f * (float)ENCODER_TASK_HZ) +
		    0.5f * CURRENT_MEASURE_PERIOD;

		phase_seq_seen = encoder.phase_seq;
		phase_est = encoder.phase + encoder.phase_vel * sync_latency;
	} else {
		phase_est += encoder.phase_vel * CURRENT_MEASURE_PERIOD;
	}
	while (phase_est >= M_2PI)
		phase_est -= M_2PI;
	while (phase_est < 0.0f)
		phase_est += M_2PI;

	float iq_set =
	    CLAMP(FOC.Iq_set, -Config.current_limit, Config.current_limit);
	float phase = phase_est + FOC.phase_offset;
	FOC.control_phase = phase;
	FOC.nfo_reversal_active = 0.0f;
	foc_current(FOC.Id_set, iq_set, phase, encoder.phase_vel);
}

void foc_init(void)
{
	foc_nfo_reset();
	FOC.fault_code = FOC_FAULT_NONE;
	FOC.statusword.status.status_code = 0;
	FOC.statusword.errors.errors_code = 0;
	FOC.Vbus = VBUS_DEFAULT;
	FOC.Vbus_filt = VBUS_DEFAULT;
	/* 默认用占空比重建 (保守): 实测电压路径要先确认分压器增益/极性 */
	FOC.vsrc_measured = 0U;
	FOC.vsrc_err = 0.0f;
	FOC.vsrc_tau = FOC_VSRC_TAU_S;
	FOC.dead_comp_ns = (float)(PWM_DEAD_TIME_NS + 140U);
	g_dead_ns_cur = FOC.dead_comp_ns;
	g_vsrc_target = 0U;
	g_vsrc_blend = 0.0f;
	FOC.vadc_frames = 0U;
	FOC.Id_set = 0;
	FOC.Iq_set = 0;
	FOC.phase_offset = 0;
	FOC.control_phase = NAN;
	FOC.nfo_reversal_active = 0.0f;
	FOC.openloop_voltage = 0;
	FOC.openloop_angle = 0;

	FOC.Vd_out = 0;
	FOC.Vq_out = 0;
	FOC.Vmag = 0;
	FOC.torque = 0;
	FOC.saturated = false;
	FOC.ff_enable = true;
	FOC.calib_mode = false;
	FOC.calib_angle = 0;
	FOC.calib_phase_vel = 0;
	FOC.calib_id = 0;
	FOC.calib_iq = 0;

	FOC.calib_vinj_mode = false;
	FOC.calib_adv_angle = false;
	FOC.vinj_omega = 0;
	FOC.vinj_amp = 0;
	FOC.vinj_dc = 0;
	FOC.inj_phase = 0;
	FOC.vinj_acc = false;
	FOC.vinj_sum_sin = 0;
	FOC.vinj_sum_cos = 0;
	FOC.vinj_samples = 0;
	FOC.current_ctrl_integral_d = 0;
	FOC.current_ctrl_integral_q = 0;
	FOC.Power_filt = 0;

	/* 从 Flash 加载的 kp/ki 若有效则直接用, 否则按带宽重算 */
	if (Config.current_kp > 0.0f && Config.current_kp < 1.0e5f &&
	    Config.current_ki >= 0.0f && Config.current_ki < 1.0e7f) {
		FOC.current_ctrl_p_gain = Config.current_kp;
		FOC.current_ctrl_i_gain = Config.current_ki;
	} else {
		FOC_update_current_ctrl_gain(Config.current_ctrl_bw);
	}
	FOC.adc_ready = false;
	FOC.adc_current_frames = 0U;
	FOC.adc_current_missed = 0U;
	FOC.adc_voltage_frames = 0U;
	FOC.adc_voltage_missed = 0U;
	FOC.adc_ibus_frames = 0U;
	FOC.adc_ibus_missed = 0U;
	adc1_init();
	if (!foc_adc_midpoint()) {
		FOC.fault_code |= FOC_FAULT_ADC;
		FOC.statusword.errors.adc_fault = 1;
	}
	adc_callback_set(foc_adc_callback);
}
