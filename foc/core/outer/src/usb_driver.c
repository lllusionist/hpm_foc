#include "usb_driver.h"
#include "util.h"
#include "foc_task.h"
#include "foc_ctrl.h"
#include "vofa.h"

#define CURRENT_LIMIT_MIN_A 0.5f
#define CURRENT_LIMIT_PHASE_RATIO 0.9f
#define PHASE_OC_MIN_A 0.6f
#define IBUS_OC_MIN_A 0.1f
/* 5 mΩ × 20，3.3 V 居中采样的名义量程为 ±16.5 A。 */
#define CURRENT_PROTECTION_MAX_A 16.0f

/* 把参数钳到 [lo, hi]; 调用前已保证 v 有限 */
static float clampf(float v, float lo, float hi)
{
	if (v < lo)
		return lo;
	if (v > hi)
		return hi;
	return v;
}

void USB_parse_frame(const UsbFrame *frame)
{
	uint8_t id = frame->id;
	float value;

	/* 掩码是原始位域，任意 32 位模式都有效。 */
	if (id == USB_CMD_VOFA_MASK_LO || id == USB_CMD_VOFA_MASK_HI) {
		vofa_set_channel_mask(id == USB_CMD_VOFA_MASK_HI,
				      usb_frame_payload(frame));
		return;
	}

	/* 非有限的浮点参数不能参与限幅或整数转换。 */
	if (!usb_frame_float(frame, &value))
		return;

	switch (id) {
	case USB_CMD_HEARTBEAT:
		foc_heartbeat_from_isr();
		break;

	// 配置持久化 (延迟到任务里执行: 擦写要关中断几十 ms)
	case USB_CMD_SAVE_CONFIG:
		Controller.config_cmd_pending = 1;
		break;

	case USB_CMD_RESET_ALL_CONFIG:
		Controller.config_cmd_pending = 2;
		break;

	// 中断里只记请求, 由 1kHz 控制任务执行
	case USB_CMD_SET_OP_MODE: {
		tControlMode mode;

		if (value < 0.0f || value > CONTROL_MODE_POSITION_PROFILE)
			break;
		mode = (tControlMode)value;
		if (value != (float)mode)
			break;
		if (foc_sensorless_active() &&
		    !foc_sensorless_mode_allowed(mode))
			break;
		Controller.op_mode_req = mode;
		Controller.op_mode_pending = true;
		Config.default_op_mode = mode;
		break;
	}

	case USB_CMD_CALIB_START:
		foc_request_stage(CALIBRATION);
		break;

	case USB_CMD_STEP_BASE:
		FOC_step_set_base(value);
		break;

	case USB_CMD_STEP_TEST:
		// 40kHz 电流阶跃测试 (锁转子; 采完由 vofa 任务整包回传)
		FOC_step_start(value);
		break;

	case USB_CMD_SET_TORQUE: {
		float current = clampf(value, -Config.current_limit,
				       Config.current_limit);

		if (Config.invert_motor_dir)
			Controller.input_current_buffer = -current;
		else
			Controller.input_current_buffer = current;
		CONTROLLER_sync_callback();
		break;
	}

	case USB_CMD_SET_VELOCITY: {
		float velocity = clampf(value, -Config.velocity_limit,
					Config.velocity_limit);

		if (Config.invert_motor_dir)
			Controller.input_velocity_buffer = -velocity;
		else
			Controller.input_velocity_buffer = velocity;
		CONTROLLER_sync_callback();
		break;
	}

	case USB_CMD_SET_POSITION: {
		float position = clampf(value, -M_PI, M_PI);

		if (Config.invert_motor_dir)
			Controller.input_position_buffer = -position;
		else
			Controller.input_position_buffer = position;
		CONTROLLER_sync_callback();
		break;
	}

	case USB_CMD_MOTOR_ENABLE:
		if (!Config.calib_valid) {
			/* 本函数在 USB 中断里执行, 不能 printf (阻塞 UART + 中断不可嵌套),
			 * 置标志由 FOC 任务打印 */
			Controller.enable_refused_pending = true;
			break;
		}
		foc_request_stage(RUN);
		break;

	case USB_CMD_MOTOR_DISABLE:
		foc_clear_fault_req(); /* 允许下一次使能 */
		foc_request_stage(IDLE);
		break;

	/* 无感启动: 内部完成 失能检查 -> 状态机启动 -> NFO 重播种 -> 请求 RUN.
	 * 自动校准模式看 calib_valid; 手动填参无感模式看参数是否合法就绪. */
	case USB_CMD_SENSORLESS_START:
	case USB_CMD_SENSORLESS_START_IF:
		if (!foc_sensorless_params_ready()) {
			Controller.enable_refused_pending = true;
			break;
		}
		(void)foc_sensorless_start(id == USB_CMD_SENSORLESS_START_IF);
		break;

	case USB_CMD_SENSORLESS_ABORT:
		foc_sensorless_abort();
		break;

	/* 无感参数在线调整: 只能在 IDLE 时改, 改完重算状态机 */
	case USB_CMD_SL_ALIGN_CURRENT:
		(void)foc_sensorless_set_param(0, value);
		break;
	case USB_CMD_SL_IF_CURRENT:
		(void)foc_sensorless_set_param(1, value);
		break;
	case USB_CMD_SL_IF_START_HZ:
		(void)foc_sensorless_set_param(2, value);
		break;
	case USB_CMD_SL_IF_RAMP:
		(void)foc_sensorless_set_param(3, value);
		break;
	case USB_CMD_SL_HANDOVER_HZ:
		(void)foc_sensorless_set_param(4, value);
		break;
	case USB_CMD_SL_HANDOVER_ANGLE:
		(void)foc_sensorless_set_param(5, value);
		break;
	case USB_CMD_SL_TIMEOUT:
		(void)foc_sensorless_set_param(6, value);
		break;
	case USB_CMD_SL_ALIGN_TIME:
		(void)foc_sensorless_set_param(7, value);
		break;
	case USB_CMD_SL_HANDOVER_CURRENT:
		(void)foc_sensorless_set_param(8, value);
		break;
	case USB_CMD_SL_TAPER_HZ:
		(void)foc_sensorless_set_param(9, value);
		break;

	/* 故障锁存后必须先禁用再发 0x26 清除, 才能重新使能 */
	case USB_CMD_CLEAR_FAULT:
		foc_request_fault_clear();
		break;

	case USB_CMD_SET_HOME:
		Controller.home_pending = true;
		break;

	// 在线调电流环 PI
	case USB_CMD_SET_CUR_KP:
		value = clampf(value, 0.0f, 1.0e5f);
		FOC.current_ctrl_p_gain = value;
		Config.current_kp = value;
		break;

	case USB_CMD_SET_CUR_KI:
		value = clampf(value, 0.0f, 1.0e7f);
		FOC.current_ctrl_i_gain = value;
		Config.current_ki = value;
		break;

	case USB_CMD_SET_MOTOR_PROFILE:
		value = clampf(value, 0.0f, (float)MOTOR_PROFILE_MAX);
		Controller.motor_profile_pending = (int32_t)(value + 0.5f);
		break;

	case USB_CMD_SET_CUR_BW:
		value = clampf(value, 50.0f, 2000.0f);
		Config.current_ctrl_bw = value;
		FOC_update_current_ctrl_gain(value);
		break;

	case USB_CMD_SET_VEL_KP:
		Config.vel_p_gain = clampf(value, 0.0f, 100.0f);
		break;

	case USB_CMD_SET_VEL_KI:
		Config.vel_i_gain = clampf(value, 0.0f, 10000.0f);
		break;

	case USB_CMD_SET_POS_KP:
		Config.pos_p_gain = clampf(value, 0.0f, 1000.0f);
		break;

	/* 电压阈值限制在 16:1 分压的可测范围内。 */
	case USB_CMD_SET_UNDER_VOLTAGE:
		Config.protect_under_voltage = clampf(value, 0.0f, 52.0f);
		break;

	case USB_CMD_SET_OVER_VOLTAGE:
		Config.protect_over_voltage = clampf(value, 0.0f, 52.0f);
		break;

	case USB_CMD_GET_CONFIG:
		vofa_request_config();
		break;

	case USB_CMD_GET_STATUSWORD:
		vofa_request_statusword();
		break;

	case USB_CMD_VOFA_MASK_RESET:
		vofa_reset_channel_mask();
		break;
	case USB_CMD_VOFA_FAST:
		vofa_set_fast_sampling(value > 0.5f);
		break;

	case USB_CMD_SET_VSRC:
		foc_set_vsrc_measured(value > 0.5f ? 1U : 0U);
		break;

	case USB_CMD_SET_VSRC_TAU:
		foc_set_vsrc_tau(value * 1e-3f); /* 上传单位 ms, 内部存秒 */
		break;

	case USB_CMD_SET_FLUX_LINKAGE:
		(void)foc_set_flux_linkage(value * 1e-3f); /* 上传单位 mWb */
		break;

	case USB_CMD_SET_DEAD_NS:
		foc_set_dead_comp_ns(value);
		break;

	case USB_CMD_SET_CURRENT_LIMIT: {
		float hi = Config.protect_over_current * CURRENT_LIMIT_PHASE_RATIO;

		if (hi < CURRENT_LIMIT_MIN_A)
			break;
		Config.current_limit = clampf(value, CURRENT_LIMIT_MIN_A, hi);
		break;
	}

	case USB_CMD_SET_IBUS_OC:
		Config.protect_i_bus_max = clampf(value,
			IBUS_OC_MIN_A, CURRENT_PROTECTION_MAX_A);
		break;

	case USB_CMD_SET_PHASE_OC: {
		float limit = clampf(value,
			PHASE_OC_MIN_A, CURRENT_PROTECTION_MAX_A);

		/* 降低相过流阈值时先收紧电流给定，保留过流余量。 */
		Config.current_limit = fminf(Config.current_limit,
			limit * CURRENT_LIMIT_PHASE_RATIO);
		Config.protect_over_current = limit;
		break;
	}

	case USB_CMD_TRACE_ARM:
		foc_trace_arm();
		break;

	case USB_CMD_TRACE_DUMP:
		vofa_request_trace();
		break;

	case USB_CMD_SL_OPENLOOP:
		foc_sensorless_set_openloop_ticks(value);
		break;

	case USB_CMD_SL_OPENLOOP_IQ:
		foc_sensorless_set_openloop_iq(value);
		break;

	// A/B 调试开关: 本函数在 USB 中断里跑, 不打 printf
	case USB_CMD_SET_ANTICOG:
		Config.anticogging_enable = value > 0.5f;
		break;

	case USB_CMD_SET_FRICTION_FF:
		CONTROLLER_set_friction_ff(value > 0.5f);
		break;

	case USB_CMD_DUMP_COGGING:
		cogging_dump_request();
		break;

	case USB_CMD_ANTICOGGING_START:
		anticogging_set_method(0U);
		foc_request_stage(ANTICOGGING);
		break;

	case USB_CMD_ANTICOGGING_SWEEP:
		anticogging_set_method(1U);
		foc_request_stage(ANTICOGGING);
		break;

	case USB_CMD_SET_PARAM_MODE:
		(void)foc_set_param_mode(value > 0.5f ? PARAM_MODE_MANUAL :
							PARAM_MODE_AUTO_CALIB);
		break;

	case USB_CMD_SET_POLE_PAIRS:
		(void)foc_set_pole_pairs(
		    (value >= 0.5f && value <= 40.5f) ? (int32_t)(value + 0.5f) : 0);
		break;

	case USB_CMD_SET_PHASE_RESISTANCE:
		(void)foc_set_phase_resistance(value);
		break;

	case USB_CMD_SET_PHASE_INDUCTANCE:
		(void)foc_set_phase_inductance(value);
		break;

	case USB_CMD_SET_VELOCITY_LIMIT:
		(void)foc_set_velocity_limit(value);
		break;

	case USB_CMD_SET_VEL_RAMP:
		if (value > 0.0f)
			Config.velocity_ramp_rate = clampf(value, 0.1f, 1.0e6f);
		break;

	case USB_CMD_SET_CUR_RAMP:
		if (value > 0.0f)
			Config.current_ramp_rate = clampf(value, 0.1f, 1.0e6f);
		break;

	default:
		break;
	}
}
