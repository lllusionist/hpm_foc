#include "foc_ctrl.h"
#include "config.h"
#include "encoder.h"
#include "foc_task.h"
#include "nfo.h"
#include "position_profile.h"
#include "sensorless.h"
#include <stdio.h>

tController Controller;

#define CTRL_PERIOD (1.0f / 5000.0f) // Task_FOC 周期 (5kHz)
#define POSITION_PROFILE_JERK_RAMP_S 0.05f

// 低速摩擦前馈与速度增益调度; 电流值来自 Config 随电机档位变化
// ENGAGE/RELEASE 速度阈值保持固定 (与电机无关)
#define FRICTION_FF_ENGAGE_VEL 0.010f
#define FRICTION_FF_RELEASE_VEL 0.050f
#define VEL_BOOST_GAIN 1.0f
#define VEL_BOOST_FULL_VEL 0.5f
#define VEL_BOOST_END_VEL 1.0f
/* NFO 角度和估速都受电压模型误差影响。降低速度 PI 带宽，避免
 * 速度纹波经 Iq 给定反馈到电流环，放大磁链和角度纹波。 */
#define NFO_VEL_KP_SCALE (1.0f / 3.0f)
#define NFO_VEL_KI_SCALE 0.30f
#define NFO_REGEN_VOLTAGE_MARGIN_V 1.0f
/* 接管后较慢地增加电流，给估速和限速留出响应时间。 */
#define NFO_IF_CURRENT_RAMP_LIMIT_A_S 10.0f

static bool friction_boost;
static bool friction_ff_en = true;
static bool nfo_reversal_was_active;
static float nfo_speed_capture_direction;
static float nfo_reversal_ramp_direction;
static float nfo_reversal_load_iq;
static position_profile_t motion_profile;

static void reset_position_profile(float position)
{
	float velocity = MIN(Config.profile_velocity, Config.velocity_limit);
	position_profile_limits_t limits = {
		.velocity = velocity * M_2PI,
		.acceleration = Config.profile_accel * M_2PI,
		.deceleration = Config.profile_decel * M_2PI,
		.jerk = MIN(Config.profile_accel, Config.profile_decel) *
			(M_2PI / POSITION_PROFILE_JERK_RAMP_S),
	};

	position_profile_reset(&motion_profile, position, limits);
}

static float track_position_profile(float velocity)
{
	float position = (float)encoder.count_aligned * (M_2PI / ENCODER_CPR_F);
	float limit = motion_profile.limits.velocity * (1.0f / M_2PI);
	float error, velocity_ref;
	bool reached = false;

	position_profile_set_target(&motion_profile, Controller.input_position);
	position_profile_step(&motion_profile, CTRL_PERIOD);

	Controller.pos_setpoint = motion_profile.reference.position;
	Controller.vel_setpoint = motion_profile.reference.velocity *
				 (1.0f / M_2PI);
	Controller.cur_setpoint = 0.0f;

	if (!position_profile_active(&motion_profile) &&
	    fabsf(velocity) < Config.target_velcity_window) {
		float target_error = position_profile_wrap_angle(
		    motion_profile.target - position);

		reached = fabsf(target_error) < Config.target_position_window;
	}
	Controller.target_reached = reached;

	error = position_profile_wrap_angle(Controller.pos_setpoint - position);
	velocity_ref = Controller.vel_setpoint + Config.pos_p_gain * error;
	if (!(limit > 0.0f) || !isfinite(limit))
		return 0.0f;
	return CLAMP(velocity_ref, -limit, limit);
}

static const char *profile_name(int32_t p)
{
	if (p == MOTOR_PROFILE_5210)
		return "5210";
	if (p == MOTOR_PROFILE_2312)
		return "2312";
	return "4310";
}

void CONTROLLER_update_input_pos_filter_gain(float bw)
{
	float bandwidth = bw * M_2PI;
	Controller.input_pos_filter_ki = 2.0f * bandwidth;
	Controller.input_pos_filter_kp =
	    0.25f * SQ(Controller.input_pos_filter_ki);
}

void CONTROLLER_init(void)
{
	Controller.ctrl_mode = (tControlMode)Config.default_op_mode;
	Controller.target_reached = false;

	Controller.op_mode_pending = false;
	Controller.home_pending = false;
	Controller.config_cmd_pending = 0;
	Controller.motor_profile_pending = -1;

	CONTROLLER_update_input_pos_filter_gain(Config.position_filter_bw);
}

void CONTROLLER_reset(void)
{
	taskENTER_CRITICAL();

	float th_meas =
	    (float)encoder.count_aligned * (6.2831853f / ENCODER_CPR_F);

	Controller.input_position = th_meas;
	Controller.input_velocity = 0.0f;
	Controller.input_current = 0.0f;

	/* 指令缓冲 (input_*_buffer) 代表"用户最后一次命令", 不属于内部状态,
	 * 复位时不能清掉 —— 进入 RUN 的那一拍要靠 apply_pending_inputs()
	 * 把它取出来。若在这里清零, "先给速度/电流再使能"这种最自然的用法
	 * 永远拿到 0 给定 (实测无感接管后速度环以 0 给定对 7rps 反向出力)。
	 * 全局 Controller 静态零初始化, 无需在此清缓存。 */
	Controller.pos_setpoint = th_meas;
	Controller.vel_setpoint = 0.0f;
	Controller.cur_setpoint = 0.0f;
	if (Controller.ctrl_mode == CONTROL_MODE_POSITION_PROFILE)
		reset_position_profile(th_meas);

	Controller.vel_integrator = 0;
	nfo_reversal_was_active = false;
	nfo_speed_capture_direction = 0.0f;
	nfo_reversal_ramp_direction = 0.0f;
	nfo_reversal_load_iq = 0.0f;

	friction_boost = false;

	Controller.input_updated = false;
	Controller.target_reached = false;

	FOC.current_ctrl_integral_d = 0;
	FOC.current_ctrl_integral_q = 0;

	taskEXIT_CRITICAL();
}

int CONTROLLER_set_op_mode(tControlMode mode)
{
	/* 模式切换由任务层延后执行, 而用户往往紧接着就下发指令
	 * (典型顺序: 设模式 -> 给速度 -> 使能)。CONTROLLER_reset() 会清空
	 * 指令缓冲, 于是"先给速度再使能"拿到的永远是 0 给定 —— 实测无感
	 * 接管后速度环以给定 0 对实际 7 rps 反向出力, 把电机刹停。
	 * 缓冲代表"用户最后一次命令", 不属于内部状态, 跨模式切换应保留。 */
	float vbuf;
	float ibuf;
	float pbuf;

	if (foc_sensorless_active() && !foc_sensorless_mode_allowed(mode))
		return -1;

	if (mode == CONTROL_MODE_POSITION_PROFILE &&
	    Controller.ctrl_mode == CONTROL_MODE_POSITION_PROFILE)
		return 0;

	vbuf = Controller.input_velocity_buffer;
	ibuf = Controller.input_current_buffer;
	pbuf = Controller.input_position_buffer;

	Controller.ctrl_mode = mode;
	CONTROLLER_reset();

	Controller.input_velocity_buffer = vbuf;
	Controller.input_current_buffer = ibuf;
	Controller.input_position_buffer = pbuf;

	return 0;
}

int CONTROLLER_set_home(void)
{
	int ret = 0;

	if (foc_get_stage() == IDLE) {
		taskENTER_CRITICAL();
		encoder.shadow_count = 0;
		taskEXIT_CRITICAL();
	} else if (foc_get_stage() == RUN) {
		/* pos_setpoint 和位置误差都用 count_aligned 换算 (单圈弧度),
		 * 不能用 encoder.pos (多圈圈数, 单位不同, L8 修复) */
		float th_meas =
		    (float)encoder.count_aligned * (6.2831853f / ENCODER_CPR_F);
		float pos_err = Controller.pos_setpoint - th_meas;
		bool profile_mode =
		    Controller.ctrl_mode == CONTROL_MODE_POSITION_PROFILE;

		if (profile_mode && position_profile_active(&motion_profile))
			return -1;

		while (pos_err > M_PI)
			pos_err -= M_2PI;
		while (pos_err < -M_PI)
			pos_err += M_2PI;

		if ((ABS(encoder.vel) < 0.5f) && (ABS(pos_err) < 0.01f)) {
			taskENTER_CRITICAL();

			encoder.shadow_count = 0;
			encoder.pos = 0;
			encoder.pll_pos = (float)encoder.count_aligned;
			encoder.pll_vel = 0;
			encoder.count_in_cpr_prev = encoder.count_in_cpr;

			if (!profile_mode) {
				Controller.input_position = 0;
				Controller.input_position_buffer = 0;
				Controller.pos_setpoint = 0;
				Controller.vel_setpoint = 0;
				Controller.cur_setpoint = 0;
			}

			taskEXIT_CRITICAL();
		} else {
			ret = -1;
		}
	} else {
		ret = -1;
	}

	return ret;
}

// 命令写入缓冲后立即锁存 (USB/CAN 调用); 状态不满足则只存缓冲
void CONTROLLER_sync_callback(void)
{
	if (foc_get_stage() != RUN)
		return;

	switch (Controller.ctrl_mode) {
	case CONTROL_MODE_CURRENT_RAMP:
		Controller.input_current = Controller.input_current_buffer;
		break;

	case CONTROL_MODE_VELOCITY_RAMP:
		Controller.input_velocity = Controller.input_velocity_buffer;
		break;

	case CONTROL_MODE_POSITION_FILTER:
	case CONTROL_MODE_POSITION_PROFILE:
		Controller.input_position = Controller.input_position_buffer;
		break;

	default:
		break;
	}

	Controller.target_reached = false;
}

/* 使能瞬间把使能前下发的指令补上.
 * sync_callback 在非 RUN 时直接 return, 只写缓冲; 若之后没有时机取出,
 * "先给速度再使能"这种最自然的用法拿到的就是 0 给定 —— 实测接管后速度环
 * 以给定 0 对实际 7 rps 反向出力, 把电机刹停。位置模式不补取, 避免使能
 * 瞬间朝旧目标运动。
 *
 * 必须由 FSM 在 CONTROLLER_reset() 之后调用: 之前把它放在 CONTROLLER_loop
 * 里按 stage 边沿触发, 与 FSM 的 reset 存在竞争 —— 若 reset 后执行,
 * 刚补上的给定又会被清零 (实测台架仍拿到 0 给定)。 */
void CONTROLLER_apply_pending(void)
{
	Controller.input_current = Controller.input_current_buffer;
	Controller.input_velocity = Controller.input_velocity_buffer;
	if ((Controller.ctrl_mode == CONTROL_MODE_POSITION_FILTER) ||
	    (Controller.ctrl_mode == CONTROL_MODE_POSITION_PROFILE))
		Controller.input_position = Controller.input_position_buffer;
	Controller.target_reached = false;
}

// 5 kHz 外环生成电流给定；电流环在 ADC 中断中执行。
void CONTROLLER_loop(void)
{
	tFSMState stage = foc_get_stage();

	if (Controller.enable_refused_pending) {
		Controller.enable_refused_pending = false;
		printf("enable refused: not calibrated\n");
	}

	// 在任务上下文处理从中断延后的请求。
	if ((stage == IDLE) || (stage == RUN)) {
		if (Controller.op_mode_pending) {
			Controller.op_mode_pending = false;
			CONTROLLER_set_op_mode(Controller.op_mode_req);
		}
		if (Controller.home_pending) {
			Controller.home_pending = false;
			CONTROLLER_set_home();
		}
	}

	// 仅在失能时切换电机配置档。
	if (Controller.motor_profile_pending >= 0) {
		int32_t p = Controller.motor_profile_pending;
	Controller.motor_profile_pending = -1;
	Controller.enable_refused_pending = false;
		if (FOC.is_armed || stage == CALIBRATION) {
			printf("motor profile: drive busy, refused\n");
		} else {
			CONFIG_apply_motor_profile(p);
			FOC_update_current_ctrl_gain(Config.current_ctrl_bw);
			uint8_t r = CONFIG_save_to_flash();
			printf("motor profile: %s flash=%s, run 0x27\n",
			       profile_name(p), r == 0U ? "ok" : "fail");
		}
	}

	if (Controller.config_cmd_pending != 0U) {
		uint8_t cmd = Controller.config_cmd_pending;
		Controller.config_cmd_pending = 0;
		if (FOC.is_armed || stage == CALIBRATION) {
			printf("cfg cmd: drive busy, refused\n");
		} else if (cmd == 1U) {
			printf("cfg save: %s\n",
			       (CONFIG_save_to_flash() == 0) ? "ok" : "fail");
		} else if (cmd == 2U) {
			config_init();
			FOC_update_current_ctrl_gain(Config.current_ctrl_bw);
			CONFIG_save_to_flash();
			printf("cfg reset (profile=%ld, bw=%.0fHz)\n",
			       (long)Config.motor_profile,
			       (double)Config.current_ctrl_bw);
		}
	}

	if (Controller.ctrl_mode == CONTROL_MODE_POSITION_PROFILE &&
	    ((stage != RUN) || !FOC.is_armed)) {
		Controller.vel_setpoint = 0.0f;
		Controller.target_reached = false;
		return;
	}
	if ((stage != RUN) && (stage != ANTICOGGING))
		return;

	/* 无感预定位 / I-f 阶段由 ADC 中断给定电流。速度环积分在启动时清零，
	 * 此处提前返回，避免被抢占后覆盖 ADC 接管时发布的积分和 Iq 给定。 */
	if (foc_sensorless_override_idq()) {
		/* 速度给定必须跟随实际转速: 本函数在覆盖分支提前返回, 上面的
		 * 速度斜坡不会执行, 给定会一直停在 0。接管瞬间就变成
		 * "给定 0 vs 实际 5.7 rps", 速度环反向出力把电机拖停, 磁链随之
		 * 崩溃 (2026-11-25 实测 flux 掉到 0.001 mWb)。
		 *
		 * 这里必须用 I-f 频率换算的转速, 不能用 encoder.vel: 无感启动
		 * 时编码器可能根本没接, encoder.vel 为 0 或陈旧值, 又会退回
		 * "给定 0"。foc_sensorless_speed_rps() 在 ALIGN/I-f/HANDOVER
		 * 阶段直接返回 if_hz/极对数, 与转子实际转速一致。 */
		Controller.vel_setpoint = foc_sensorless_speed_rps();
		Controller.cur_setpoint = 0.0f;
		Controller.target_reached = false;
		FOC.Id_set = 0.0f;
		return;
	}

	/* 速度反馈: 编码器; NFO 接管后改用观测器电角速度 / 极对数 */
	bool nfo_active = foc_sensorless_nfo_active();
	bool nfo_current_mode = nfo_active &&
		Controller.ctrl_mode == CONTROL_MODE_CURRENT_RAMP;
	bool nfo_reversal = nfo_active && foc_sensorless_reversal_active();
	float vel_meas = encoder.vel; // rps
	if (nfo_active)
		vel_meas = foc_sensorless_speed_rps();
	bool nfo_reversal_just_ended =
		!nfo_reversal && nfo_reversal_was_active;
	nfo_reversal_was_active = nfo_reversal;
	float velocity_target = CLAMP(Controller.input_velocity,
		-Config.velocity_limit, Config.velocity_limit);
	if (Controller.ctrl_mode == CONTROL_MODE_VELOCITY_RAMP &&
	    foc_sensorless_nfo_acquiring()) {
		float limit = fminf(foc_sensorless_align_current(),
				    Config.current_limit);
		float target = velocity_target == 0.0f ? 0.0f :
			copysignf(limit, velocity_target);
		float iq = CLAMP(FOC.Iq_set, -limit, limit);
		float step = CTRL_PERIOD * fabsf(Config.current_ramp_rate);

		/* 尚无可信速度，先以受限电流起转，锁相后接续给定。 */
		iq += CLAMP(target - iq, -step, step);
		nfo_speed_capture_direction = (target > 0.0f) - (target < 0.0f);
		Controller.vel_setpoint = vel_meas;
		Controller.vel_integrator = iq;
		Controller.cur_setpoint = 0.0f;
		Controller.target_reached = false;
		FOC.Id_set = 0.0f;
		FOC.Iq_set = iq;
		return;
	}
	if (!nfo_active || Controller.ctrl_mode != CONTROL_MODE_VELOCITY_RAMP ||
	    velocity_target * nfo_speed_capture_direction <= 0.0f)
		nfo_speed_capture_direction = 0.0f;

	bool start_reversal_ramp = false;
	if (!nfo_active || Controller.ctrl_mode != CONTROL_MODE_VELOCITY_RAMP ||
	    velocity_target == 0.0f) {
		nfo_reversal_ramp_direction = 0.0f;
	} else if (nfo_reversal &&
		   velocity_target * nfo_reversal_ramp_direction <= 0.0f) {
		/* 从本拍实测速度开始，避免继承旧轨迹在零速附近的滞后。 */
		nfo_reversal_ramp_direction = copysignf(1.0f, velocity_target);
		float running_iq = FOC.Iq_filt * copysignf(1.0f, vel_meas);
		nfo_reversal_load_iq = CLAMP(running_iq, 0.0f,
			fminf(0.5f * Config.calib_current, Config.current_limit));
		Controller.vel_setpoint = vel_meas;
		start_reversal_ramp = true;
	}
	bool nfo_reversal_ramp = nfo_reversal_ramp_direction != 0.0f;
	float vel_des = 0.0f;
	bool nfo_settling = foc_sensorless_nfo_settling();

	switch (Controller.ctrl_mode) {
	case CONTROL_MODE_CURRENT_RAMP: {
		float target = Controller.input_current;
		float current = Controller.cur_setpoint;
		float rate = fabsf(Config.current_ramp_rate);
		float max_step;

		if (foc_sensorless_nfo_after_if()) {
			/* 反向给定先到零，避免单拍跨零绕过加流限速。 */
			if (target * current < 0.0f)
				target = 0.0f;
			if (fabsf(target) > fabsf(current))
				rate = fminf(rate,
					     NFO_IF_CURRENT_RAMP_LIMIT_A_S);
		}
		max_step = CTRL_PERIOD * rate;
		Controller.cur_setpoint += CLAMP(target - current,
						 -max_step, max_step);
	} break;

	case CONTROL_MODE_VELOCITY_RAMP: {
		if (nfo_settling && !nfo_reversal_ramp) {
			/* override_idq 在 I-f 阶段一直把 vel_setpoint 跟到 I-f 频率。
			 * 接管后保留该值 200ms，让速度 PI 维持接管转速，并暂停目标斜坡
			 * 与加速度前馈。稳定期结束后再从这个给定平滑转向用户目标。 */
			Controller.cur_setpoint = 0.0f;
		} else {
			float max_step_size =
			    ABS(CTRL_PERIOD * Config.velocity_ramp_rate);
			/* 从 I-f 接管速度转向低速给定时，急减速会把转子
			 * 制动到观测下限以下。NFO 以较慢的轨迹跟踪新给定。 */
			if (nfo_active && !nfo_reversal_ramp)
				max_step_size = MIN(max_step_size,
					CTRL_PERIOD *
					SL_VELOCITY_RAMP_LIMIT_RPS_S);
			/* 换向保持同一斜率穿过零速，观测器提前重锁也不改变轨迹。 */
			float goal = nfo_reversal_ramp ? velocity_target :
				Controller.input_velocity;
			if (nfo_speed_capture_direction != 0.0f) {
				float direction = nfo_speed_capture_direction;
				float speed = fminf(fabsf(velocity_target),
						    direction * vel_meas);
				float reference =
					direction * Controller.vel_setpoint;

				/* 直启加速较快时，参考跟随当前转速。 */
				Controller.vel_setpoint =
					direction * fmaxf(reference, speed);
				goal = velocity_target;
			}
			float full_step = goal - Controller.vel_setpoint;
			float step = CLAMP(full_step, -max_step_size, max_step_size);
			Controller.vel_setpoint = fabsf(full_step) <= max_step_size ?
				goal : Controller.vel_setpoint + step;
			Controller.cur_setpoint =
			    Config.current_ff_gain * (step / CTRL_PERIOD);
		}

		if (!nfo_settling && !Controller.target_reached) {
			if (ABS(Controller.input_velocity - vel_meas) <
			    Config.target_velcity_window) {
				Controller.target_reached = true;
			}
		}
	} break;

	case CONTROL_MODE_POSITION_PROFILE:
		vel_des = track_position_profile(vel_meas);
		break;

	case CONTROL_MODE_POSITION_FILTER: {
		// 单圈机械角 (用对齐计数, 零位与校准一致), 单位 rad
		float th_meas =
		    (float)encoder.count_aligned * (6.2831853f / ENCODER_CPR_F);
		float perr = Controller.input_position - th_meas;
		while (perr > 3.14159265f)
			perr -= 6.2831853f; // 最短路径卷绕到 [-π, π]
		while (perr < -3.14159265f)
			perr += 6.2831853f;

		Controller.cur_setpoint = 0.0f;
		Controller.vel_setpoint = 0.0f;
		Controller.pos_setpoint = th_meas;
		vel_des = Config.pos_p_gain * perr; // 位置 P -> 速度目标

		if (!Controller.target_reached) {
			if (ABS(perr) < Config.target_position_window)
				Controller.target_reached = true;
		}
	} break;

	default:
		break;
	}

	// 速度模式用轨迹速度; 位置模式的 vel_des 已在上面按单圈角度 P 给出
	if (Controller.ctrl_mode < CONTROL_MODE_POSITION_FILTER)
		vel_des = Controller.vel_setpoint;

	// 速度限幅
	vel_des =
	    CLAMP(vel_des, -Config.velocity_limit, +Config.velocity_limit);

	// 速度环 PI
	const float current_limit = Config.current_limit;
	float iq_set = Controller.cur_setpoint;

	float vel_kp = Config.vel_p_gain;
	float vel_ki = Config.vel_i_gain;
	bool low_speed_assist = (foc_get_stage() != ANTICOGGING);

	if (Controller.ctrl_mode >= CONTROL_MODE_VELOCITY_RAMP) {
		// 低速时调度速度环增益。
		float av = fabsf(vel_meas);
		float boost = 1.0f;
		if (low_speed_assist) {
			if (av < VEL_BOOST_FULL_VEL)
				boost = VEL_BOOST_GAIN;
			else if (av < VEL_BOOST_END_VEL)
				boost = 1.0f + (VEL_BOOST_GAIN - 1.0f) *
						   (VEL_BOOST_END_VEL - av) /
						   (VEL_BOOST_END_VEL -
						    VEL_BOOST_FULL_VEL);
		}
		vel_kp *= boost;
		vel_ki *= boost;
		if (nfo_active) {
			vel_kp *= nfo_reversal ? 1.0f : NFO_VEL_KP_SCALE;
			vel_ki *= NFO_VEL_KI_SCALE;
		}

		float v_err = vel_des - vel_meas;
		if (start_reversal_ramp) {
			/* 第一拍就按新速度误差制动，不延续旧方向的转矩。 */
			Controller.vel_integrator = 0.0f;
		} else if (nfo_reversal_just_ended) {
			/* 重锁返回 NFO 时保持转矩连续。 */
			Controller.vel_integrator = CLAMP(
				FOC.Iq - iq_set - vel_kp * v_err,
				-current_limit, current_limit);
		}
		float integral = Controller.vel_integrator +
				 (vel_ki * CTRL_PERIOD) * v_err;
		/* 按 TI 顺序先限幅积分，再合成总电流给定。 */
		Controller.vel_integrator =
		    CLAMP(integral, -current_limit, current_limit);
		iq_set += vel_kp * v_err;
		iq_set += Controller.vel_integrator;
	} else {
		float fast_speed = nfo_current_mode ?
			foc_sensorless_fast_speed_rps() : vel_meas;
		/* 速度反馈的斜率限制会滞后于空载加速，限速也看 PLL 估速。 */
		float iq_max = (Config.velocity_limit -
			fmaxf(vel_meas, fast_speed)) * Config.vel_p_gain;
		float iq_min = (-Config.velocity_limit -
			fminf(vel_meas, fast_speed)) * Config.vel_p_gain;

		iq_set = CLAMP(iq_set, iq_min, iq_max);
		Controller.vel_integrator = 0.0f;
	}

	// 根据静摩擦或动摩擦补偿前馈电流，USB 0x2B 可在线关闭。
	if (friction_ff_en &&
	    (Controller.ctrl_mode >= CONTROL_MODE_VELOCITY_RAMP) &&
	    low_speed_assist) {
		float av = fabsf(vel_meas);
		if (av < FRICTION_FF_ENGAGE_VEL)
			friction_boost = true;
		else if (av > FRICTION_FF_RELEASE_VEL)
			friction_boost = false;

		float ff =
		    friction_boost ? Config.friction_break_a
				   : Config.friction_move_a;
		if (nfo_reversal_ramp && foc_sensorless_reversal_uses_encoder() &&
		    Config.pole_pairs > 0) {
			/* 进入零速区后，把原方向的运行电流幅值作为新方向
			 * 的摩擦前馈。过零时补足静摩擦，重锁时由速度 PI 接续。 */
			float low_speed = NFO_PLL_MIN_ELECTRICAL_HZ /
				(float)Config.pole_pairs;
			float crossing = CLAMP(1.0f +
				nfo_reversal_ramp_direction * vel_meas / low_speed,
				0.0f, 1.0f);
			float reference_crossing = CLAMP(1.0f +
				nfo_reversal_ramp_direction * vel_des / low_speed,
				0.0f, 1.0f);
			float near_zero = CLAMP(1.0f - av / low_speed, 0.0f, 1.0f);
			float load_iq = fminf(nfo_reversal_load_iq *
				(1.0f + 0.5f * near_zero), 0.5f * Config.calib_current);

			ff += crossing * reference_crossing * load_iq;
		}
		float speed_for_ff = nfo_reversal_ramp ? velocity_target : vel_des;
		if (speed_for_ff > FRICTION_FF_ENGAGE_VEL)
			iq_set += ff;
		else if (speed_for_ff < -FRICTION_FF_ENGAGE_VEL)
			iq_set -= ff;
	}

	// 对齿槽补偿表相邻点线性插值。
	if (!nfo_active &&
	    (Controller.ctrl_mode >= CONTROL_MODE_VELOCITY_RAMP) &&
	    Config.anticogging_enable && Config.cogging_map_valid &&
	    (foc_get_stage() != ANTICOGGING)) {
		float fidx = (float)COGGING_MAP_NUM *
			     (float)encoder.count_aligned / ENCODER_CPR_F;
		int i0 = (int)fidx;
		float frac = fidx - (float)i0;
		if (i0 >= (int)COGGING_MAP_NUM)
			i0 = 0;
		int i1 = (i0 + 1 < (int)COGGING_MAP_NUM) ? i0 + 1 : 0;
		float cg = (1.0f - frac) * (float)Config.cogging_map[i0] +
			   frac * (float)Config.cogging_map[i1];
		iq_set += cg / COGGING_SCALE;
	}

	if (nfo_speed_capture_direction != 0.0f) {
		float direction = nfo_speed_capture_direction;
		float margin = fabsf(velocity_target) - direction * vel_meas;
		float limit = fminf(current_limit,
				   Config.vel_p_gain * fmaxf(margin, 0.0f));
		float limited_iq = direction * CLAMP(direction * iq_set,
						     0.0f, limit);

		/* 按剩余速度裕量退出起转转矩，并用实际可给的电流回算积分。 */
		Controller.vel_integrator = CLAMP(
			Controller.vel_integrator + (limited_iq - iq_set),
			-current_limit, current_limit);
		iq_set = limited_iq;
		if (Controller.vel_setpoint == velocity_target)
			nfo_speed_capture_direction = 0.0f;
	}

	if ((nfo_reversal_ramp || nfo_current_mode) && iq_set * vel_meas < 0.0f) {
		/* 回馈抬高母线电压时，在过压保护点之前收小制动电流。 */
		float headroom = (Config.protect_over_voltage - FOC.Vbus) /
			NFO_REGEN_VOLTAGE_MARGIN_V;
		float brake_limit = current_limit * CLAMP(headroom, 0.0f, 1.0f);
		float limited_iq = CLAMP(iq_set, -brake_limit, brake_limit);

		if (nfo_reversal_ramp) {
			Controller.vel_integrator = CLAMP(
				Controller.vel_integrator + (limited_iq - iq_set),
				-current_limit, current_limit);
		}
		iq_set = limited_iq;
	}
	if (nfo_reversal_ramp && !nfo_reversal &&
	    Controller.vel_setpoint == velocity_target)
		nfo_reversal_ramp_direction = 0.0f;

	FOC.Id_set = 0.0f;
	FOC.Iq_set = CLAMP(iq_set, -current_limit, current_limit);
}

// 读取摩擦前馈开关状态，供标定流程保存和恢复。
uint8_t CONTROLLER_get_friction_ff(void)
{
	return friction_ff_en ? 1U : 0U;
}

void CONTROLLER_set_friction_ff(uint8_t en)
{
	friction_ff_en = (en != 0U);
	if (!friction_ff_en)
		friction_boost = false;
}
