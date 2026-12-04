#include "vofa.h"
#include "cdc_acm.h"
#include "foc_ctrl.h"
#include "foc_task.h"
#include "config.h"
#include "position_profile.h"
#include "math.h"
#include "stdio.h"
#include "string.h"

uint8_t send_buf[MAX_BUFFER_SIZE];

#define VOFA_RING 64
#define VOFA_FAST_SAMPLE_DECIM (PWM_FREQ_HZ / VOFA_FAST_SAMPLE_RATE_HZ)
_Static_assert(PWM_FREQ_HZ % VOFA_FAST_SAMPLE_RATE_HZ == 0U,
	       "VOFA fast rate must divide the PWM frequency");

volatile uint16_t vofa_sample_decim = VOFA_SAMPLE_DECIM;
static volatile bool vofa_fast_requested;
static volatile uint16_t vofa_head = 0;
static volatile uint16_t vofa_tail = 0;
static volatile uint16_t vofa_queue_high_water = 0;
static volatile uint32_t vofa_queue_drop_count = 0;
static volatile uint32_t vofa_wave_tx_ok_count = 0;
static volatile uint32_t vofa_wave_tx_reject_count = 0;
static volatile uint32_t vofa_task_loop_count = 0;
static volatile uint32_t vofa_wave_send_call_count = 0;

/* 读取设备参数的请求标志 (由 USB 命令置位, 在 vofa 任务包边界发出, 避免拆包) */
static volatile uint8_t cfg_dump_req = 0;
/* 读取标准状态字的请求标志 (0x62) */
static volatile uint8_t sw_dump_req = 0;
/* 20kHz 环形录波上传请求 (0x6D 置位) */
static volatile uint8_t trace_dump_req = 0;

static uint16_t vofa_queue_depth(uint16_t head, uint16_t tail)
{
	if (head >= tail)
		return (uint16_t)(head - tail);
	return (uint16_t)(VOFA_RING - tail + head);
}

void vofa_request_trace(void)
{
	trace_dump_req = 1;
}

void vofa_request_config(void)
{
	cfg_dump_req = 1;
}

void vofa_request_statusword(void)
{
	sw_dump_req = 1;
}

/* 以一行 ASCII 回传驱动状态和启动诊断。 */
static bool vofa_send_statusword(void)
{
	static char line[512];
	uint16_t head = vofa_head;
	uint16_t tail = vofa_tail;
	uint16_t queue_depth = vofa_queue_depth(head, tail);

	/* target_reached 属 Controller 语义, 发送时动态同步 (不跨层维护) */
	FOC.statusword.status.target_reached = Controller.target_reached ? 1 : 0;

	int n = snprintf(
	    line, sizeof(line),
	    "$FOCSW,STATUS=0x%04X,ERRORS=0x%04X,ARM=%d,ON=%d,REACH=%d,"
	    "STAGE=%d,ADC=%d,ADCFR=%lu,SL=%d,START=%ld,HBCNT=%lu,HBAGE=%lu,"
	    "SLHZ=%.2f,VH=%u,VT=%u,VQ=%u,VQMAX=%u,VDROP=%lu,"
	    "VTXOK=%lu,VTXFAIL=%lu,VLOOP=%lu,VSEND=%lu,TREQ=%u,"
	    "STEP=%u,TRACE=%u,ADCTRIP=%lu\n",
	    FOC.statusword.status.status_code, FOC.statusword.errors.errors_code,
	    (int)FOC.statusword.status.armed, (int)FOC.statusword.status.switched_on,
	    (int)FOC.statusword.status.target_reached, (int)foc_get_stage(),
	    (int)FOC.adc_ready, (unsigned long)FOC.adc_current_frames,
	    (int)FOC.sl_state, (long)foc_sensorless_start_result(),
	    (unsigned long)foc_heartbeat_count(),
	    (unsigned long)foc_heartbeat_age_ms(),
	    (double)FOC.sl_if_hz, (unsigned)head, (unsigned)tail,
	    (unsigned)queue_depth, (unsigned)vofa_queue_high_water,
	    (unsigned long)vofa_queue_drop_count,
	    (unsigned long)vofa_wave_tx_ok_count,
	    (unsigned long)vofa_wave_tx_reject_count,
	    (unsigned long)vofa_task_loop_count,
	    (unsigned long)vofa_wave_send_call_count,
	    (unsigned)trace_dump_req,
	    (unsigned)FOC_step_state(), (unsigned)foc_trace_state(),
	    (unsigned long)foc_adc_trip_sources());
	if (n <= 0 || n >= (int)sizeof(line) - 1)
		return false;
	return cdc_acm_transmit((const uint8_t *)line, (uint16_t)n);
}

/* 以一行 ASCII 回传当前参数: $FOCFG,KEY=VAL,...\n */
static bool vofa_send_config(void)
{
	static char line[MAX_BUFFER_SIZE];
	foc_phase_trip_t trip;
	int appended;
	int n = snprintf(
	    line, sizeof(line),
	    /* 相电压诊断放在最前面: VOFA 二进制流里偶发的 0x0A 会截断
	     * ASCII 行, 放末尾就永远读不到。 */
	    "$FOCFG,VAR=%u,VBR=%u,VCR=%u,VAM=%.0f,VBM=%.0f,VCM=%.0f,"
	    "CLIM=%.5g,IBUSOC=%.5g,PHASEOC=%.5g,VLIM=%.5g,"
	    "POSKP=%.5g,VELKP=%.5g,VELKI=%.5g,"
	    "CURBW=%.5g,CURKP=%.5g,CURKI=%.5g,UV=%.5g,OV=%.5g,"
	    "OP=%ld,INV=%ld,PP=%ld,TW=%.5g,PW=%.5g,VRR=%.5g,CRR=%.5g,"
	    "PFBW=%.5g,CAL=%ld,PMODE=%ld,R=%.5g,L=%.5g,LAM=%.5g,COG=%ld,"
	    "PROF=%ld,VSRC=%ld,VERR=%.5g,NFOI=1,IFHZ=%.9g,"
	    "IFCUR=%.9g,IFHOLD=%.9g,VFS=%lu,VFAST=%lu",
	    (unsigned)FOC.va_raw, (unsigned)FOC.vb_raw, (unsigned)FOC.vc_raw,
	    FOC.Va_midpoint, FOC.Vb_midpoint, FOC.Vc_midpoint,
	    Config.current_limit, Config.protect_i_bus_max,
	    Config.protect_over_current, Config.velocity_limit, Config.pos_p_gain,
	    Config.vel_p_gain, Config.vel_i_gain, Config.current_ctrl_bw,
	    Config.current_kp, Config.current_ki, Config.protect_under_voltage,
	    Config.protect_over_voltage, (long)Controller.ctrl_mode,
	    (long)Config.invert_motor_dir, (long)Config.pole_pairs,
	    Config.target_velcity_window, Config.target_position_window,
	    Config.velocity_ramp_rate, Config.current_ramp_rate,
	    Config.position_filter_bw, (long)Config.calib_valid,
	    (long)Config.param_mode,
	    Config.phase_resistance, Config.phase_inductance,
	    Config.flux_linkage, (long)Config.cogging_map_valid,
	    (long)Config.motor_profile, (long)FOC.vsrc_measured, FOC.vsrc_err,
	    (double)foc_sensorless_if_handover_hz(),
	    (double)foc_sensorless_if_current_a(),
	    (double)foc_sensorless_if_handover_current_a(),
	    (unsigned long)(PWM_FREQ_HZ / vofa_sample_decim),
	    (unsigned long)(cdc_acm_is_high_speed() ? VOFA_FAST_SAMPLE_RATE_HZ : 0U));
	if (n <= 0 || n >= (int)sizeof(line) - 1)
		return false;
	if (foc_read_phase_trip(&trip)) {
		appended = snprintf(
		    line + n, sizeof(line) - (size_t)n,
		    ",OCIA=%.5g,OCIB=%.5g,OCIC=%.5g,OCLIM=%.5g,"
		    "OCPROF=%ld,OCFR=%lu,OCVR=%.5g,OCVL=%.5g,"
		    "OCID=%.5g,OCIQ=%.5g,OCIQC=%.5g,OCVD=%.5g,OCVQ=%.5g,"
		    "OCINTD=%.5g,OCINTQ=%.5g,OCANG=%.5g",
		    trip.ia, trip.ib, trip.ic, trip.limit,
		    (long)trip.motor_profile,
		    (unsigned long)trip.frames_since_arm,
		    trip.resistance_voltage, trip.inductance_amplitude,
		    trip.id, trip.iq, trip.iq_cmd, trip.vd, trip.vq,
		    trip.int_d, trip.int_q, trip.angle);
		if (appended > 0 && appended < (int)sizeof(line) - n - 1)
			n += appended;
	}
	line[n++] = '\n';
	return cdc_acm_transmit((const uint8_t *)line, (uint16_t)n);
}

/* 批量发送 */
/* USB CDC 约 1000 包/s: ADC 分频采样入环形缓冲, 任务每 1ms 打包,
 * 有效采样率与 USB 包率解耦 */
#define VOFA_NCH 54
#define VOFA_BATCH_MAX (MAX_BUFFER_SIZE / (VOFA_NCH * 4 + 4))

static float vofa_ring[VOFA_RING][VOFA_NCH];

/* 按需上传通道掩码 (参考 dev_v1.1 的做法).
 * 通道数到 49 时, 200Hz x 49ch x 4B = 39kB/s 已经把 USB CDC 撑爆:
 * 实测台架录波从 200fps 掉到 6~20fps 并在 10s 后彻底断流, 等于看不
 * 到任何故障现场。发送时按掩码裁剪通道, ISR 仍然采集全量快照。
 * 分两个 32 位半区, 避免 64 位变量在 USB 中断与发送任务之间撕裂。 */
static volatile uint32_t vofa_mask_lo = 0xFFFFFFFFu;
static volatile uint32_t vofa_mask_hi = 0xFFFFFFFFu;

void vofa_set_channel_mask(uint8_t part, uint32_t bits)
{
	if (part == 0U)
		vofa_mask_lo = bits;
	else
		vofa_mask_hi = bits;
}

void vofa_reset_channel_mask(void)
{
	vofa_mask_lo = 0xFFFFFFFFu;
	vofa_mask_hi = 0xFFFFFFFFu;
	vofa_fast_requested = false;
}

void vofa_set_fast_sampling(bool enabled)
{
	vofa_fast_requested = enabled;
	vofa_request_config();
}

uint32_t vofa_get_channel_mask(uint8_t part)
{
	return (part == 0U) ? vofa_mask_lo : vofa_mask_hi;
}

bool vofa_transmit(uint8_t *buf, uint16_t len)
{
	return cdc_acm_transmit(buf, len);
}

static void vofa_snapshot(float *d)
{
	float pos_actual = (float)encoder.count_aligned * (M_2PI / ENCODER_CPR_F);
	float pos_target = NAN;
	float pos_error = NAN;
	/* 有感运行时电流环实际采用经同步延迟补偿的 20kHz 外推角 control_phase,
	 * 避免原始 2.5kHz 编码器采样滞后造成波形与 NFO 差 ~0.4 rad. */
	float phase = encoder.phase;
	float nfo_phase = FOC.nfo_phase;

	if (FOC.is_armed && (foc_get_stage() == RUN) &&
	    !foc_sensorless_active() && isfinite(FOC.control_phase))
		phase = FOC.control_phase;
	if (isfinite(phase)) {
		while (phase < 0.0f)
			phase += M_2PI;
		while (phase >= M_2PI)
			phase -= M_2PI;
	}
	if (isfinite(nfo_phase)) {
		while (nfo_phase < 0.0f)
			nfo_phase += M_2PI;
		while (nfo_phase >= M_2PI)
			nfo_phase -= M_2PI;
	}

	if (FOC.is_armed && foc_get_stage() == RUN) {
		if (Controller.ctrl_mode == CONTROL_MODE_POSITION_FILTER)
			pos_target = Controller.input_position;
		else if (Controller.ctrl_mode == CONTROL_MODE_POSITION_PROFILE)
			pos_target = Controller.pos_setpoint;
	}
	if (isfinite(pos_target)) {
		/* 用位置环的角度差，保留跨圈时的最短路径方向。 */
		pos_error = position_profile_wrap_angle(pos_target - pos_actual);
		pos_target = position_profile_wrap_angle(pos_target);
	}
	if (pos_actual > M_PI)
		pos_actual -= M_2PI;

	/* A 相电流 (A) */
	d[0] = (FOC.Ia - FOC.Ia_midpoint) * FOC_CURRENT_SCALE;
	/* B 相电流 (A) */
	d[1] = (FOC.Ib - FOC.Ib_midpoint) * FOC_CURRENT_SCALE;
	/* C 相电流 (A) */
	d[2] = (FOC.Ic - FOC.Ic_midpoint) * FOC_CURRENT_SCALE;
	d[3] = FOC.Id;			     /* d 轴电流反馈 */
	d[4] = FOC.Iq;			     /* q 轴电流反馈 */
	d[5] = FOC.Iq_set;		     /* q 轴电流目标 */
	d[6] = Controller.vel_setpoint;	     /* 速度环目标 (rps) */
	d[7] = encoder.vel;		     /* 速度反馈 (rps) */
	d[8] = FOC.torque;		     /* 转矩估算 (N·m) */
	d[9] = FOC.Vbus_filt;		     /* 母线电压 (V) */
	d[10] = FOC.Vmag;		     /* 指令电压幅值 (V) */
	d[11] = FOC.saturated ? 1.0f : 0.0f; /* 电压饱和标志 */
	d[12] = FOC.Vd_out;		     /* d 轴指令电压 (V) */
	d[13] = FOC.Vq_out;		     /* q 轴指令电压 (V) */
	d[14] = phase;			     /* 电角度 (rad) */
	d[15] = encoder.phase_vel;	     /* 电角速度 (rad/s) */
	d[16] = FOC.isum;		     /* 三相电流和 (A), 恒应≈0 */
	d[17] = FOC.Va;			     /* A 相电压 (V) */
	d[18] = FOC.Vb;			     /* B 相电压 (V) */
	d[19] = FOC.Vc;			     /* C 相电压 (V) */
	d[20] = (float)FOC.statusword.errors.errors_code; /* 故障位掩码 */
	d[21] = FOC.Ibus_filt;		     /* 母线电流 (A) */
	d[22] = pos_target;		     /* 机械目标角 (rad) */
	d[23] = pos_actual;		     /* 机械实际角 (rad) */
	d[24] = pos_error;		     /* 跟随误差 (rad) */
	d[25] = nfo_phase;		     /* NFO+PLL 估算电角度 (rad) */
	d[26] = FOC.nfo_phase_vel;	 /* NFO+PLL 估算电角速度 (rad/s) */
	d[27] = FOC.nfo_phase_error;	 /* NFO角度减编码器角度 (rad) */
	d[28] = FOC.nfo_flux;	     /* NFO估算磁链幅值 (Wb) */
	d[29] = FOC.nfo_valid;	     /* NFO有效且与编码器角度一致 */
	d[30] = FOC.nfo_flux_phase; /* NLFO磁链向量原始角度 (rad) */
	d[31] = FOC.nfo_valpha;	    /* NFO输入α轴电压 (V) */
	d[32] = FOC.nfo_vbeta;	    /* NFO输入β轴电压 (V) */
	d[33] = FOC.duty_a_base;    /* 补偿前A相基准占空比 */
	d[34] = FOC.duty_b_base;    /* 补偿前B相基准占空比 */
	d[35] = FOC.duty_c_base;    /* 补偿前C相基准占空比 */
	d[36] = FOC.duty_a_comp;    /* 补偿后A相实际占空比 */
	d[37] = FOC.duty_b_comp;    /* 补偿后B相实际占空比 */
	d[38] = FOC.duty_c_comp;    /* 补偿后C相实际占空比 */
	d[39] = FOC.sl_state;       /* 无感状态机状态 0=IDLE 1=ALIGN 2=IF 3=HAND 4=NFO */
	d[40] = FOC.sl_angle_err;   /* |NFO角 - I-f强制角| (rad), 接管判据 */
	d[41] = FOC.sl_if_hz;       /* 当前 I-f 电频率 (Hz) */
	d[42] = FOC.sl_vel_diff;    /* NFO 电角速度与 I-f 强制角速度之差的平滑值 */
	d[43] = FOC.sl_hold_cnt;    /* 接管判据连续满足拍数 */
	d[44] = FOC.sl_status;      /* 状态机失败原因 0正常 3超时 4未锁相 5失锁 */
	d[45] = FOC.sl_ticks;       /* 状态机累计拍数 */
	d[46] = FOC.adc_pp[0];      /* Ia 采样峰峰值 (A, 200ms 窗口) */
	d[47] = FOC.adc_pp[1];      /* Ib 采样峰峰值 (A) */
	d[48] = FOC.adc_pp[2];      /* Ic 采样峰峰值 (A) */
	d[49] = FOC.vsrc_err;       /* 实测电压 与 占空比重建 的 αβ 差值 (V) */
	d[50] = (float)FOC.vsrc_measured; /* 观测器电压来源 0=重建 1=实测 */
	float nfo_vel = (Config.pole_pairs > 0 && isfinite(FOC.nfo_phase_vel)) ?
		(FOC.nfo_phase_vel / (M_2PI * (float)Config.pole_pairs)) :
		NAN;
	d[51] = FOC.control_phase;       /* 电流环实际控制角 (rad) */
	d[52] = FOC.nfo_reversal_active; /* 桥接角来源 0关1编码器2NFO3模型 */
	d[53] = nfo_vel;		 /* NFO+PLL估算转速 (rps) */
}

/* 由 ADC 中断按分频调用 */
void vofa_push_sample(void)
{
	uint16_t next = (uint16_t)((vofa_head + 1U) % VOFA_RING);

	if (next == vofa_tail) {
		/* 缓冲满: 丢弃本次最新样本 (不动 tail), 保留 ISR 只操作 head.
		 * 原来是丢最旧 (修改 tail), ISR 和任务两个写者会竞争 tail */
		vofa_queue_drop_count++;
		return;
	}

	vofa_snapshot(vofa_ring[vofa_head]);
	vofa_head = next;
	uint16_t queue_depth = vofa_queue_depth(next, vofa_tail);
	if (queue_depth > vofa_queue_high_water)
		vofa_queue_high_water = queue_depth;
}

static uint8_t *vofa_pack(uint8_t *p, const float *d)
{
	uint32_t lo = vofa_mask_lo;
	uint32_t hi = vofa_mask_hi;
	uint32_t i;

	for (i = 0; i < VOFA_NCH; i++) {
		uint32_t sel = (i < 32U) ? ((lo >> i) & 1U) :
					   ((hi >> (i - 32U)) & 1U);

		if (sel == 0U)
			continue;
		memcpy(p, &d[i], 4);
		p += 4;
	}

	*p++ = 0x00;
	*p++ = 0x00;
	*p++ = 0x80;
	*p++ = 0x7f;

	return p;
}

void vofa_send(void)
{
	uint8_t *p = send_buf;
	uint16_t head = vofa_head;
	uint16_t next_tail = vofa_tail;
	uint16_t n = 0;
	vofa_wave_send_call_count++;

	while ((next_tail != head) && (n < VOFA_BATCH_MAX)) {
		p = vofa_pack(p, vofa_ring[next_tail]);
		next_tail = (uint16_t)((next_tail + 1U) % VOFA_RING);
		n++;
	}

	if (n > 0U) {
		if (vofa_transmit(send_buf, (uint16_t)(p - send_buf))) {
			vofa_tail = next_tail;
			vofa_wave_tx_ok_count++;
		} else {
			/* CDC 端点忙时保留队列, 避免成功状态看似正常但波形被静默丢弃。 */
			vofa_wave_tx_reject_count++;
		}
	}
}

#define VOFA_PERIOD_MS 1 /* USB 发包周期 (ms): 1 = 1kHz */
#define VOFA_TASK_PRIORITY 16U /* 高于 FOC(15), 低于编码器(20) */

/* 电流阶跃数据整包上传: "$STEP,FS=..,N=..,CH=3,PRE=..\n" + n*3 个 float.
 * 分块发送并留间隔, 避免 CDC 上一次没发完就丢包. */
static void vofa_dump_step(void)
{
	char hdr[64];
	uint16_t n = FOC_step_count();
	const uint8_t *p = (const uint8_t *)FOC_step_data();
	uint32_t remaining = (uint32_t)n * 3U * 4U;
	int len = snprintf(hdr, sizeof(hdr),
			   "$STEP,FS=%lu,N=%u,CH=3,PRE=%u\n",
			   (unsigned long)PWM_FREQ_HZ, (unsigned)n,
			   (unsigned)FOC_step_pre());

	if (len > 0)
		vofa_transmit((uint8_t *)hdr, (uint16_t)len);
	vTaskDelay(pdMS_TO_TICKS(5));
	while (remaining > 0U) {
		uint32_t chunk = (remaining > 1024U) ? 1024U : remaining;

		vofa_transmit((uint8_t *)p, (uint16_t)chunk);
		p += chunk;
		remaining -= chunk;
		vTaskDelay(pdMS_TO_TICKS(5));
	}
	FOC_step_clear();
}

static void vofa_dump_trace(void)
{
	char hdr[72];
	uint16_t n = foc_trace_count();
	const uint8_t *p = (const uint8_t *)foc_trace_data();
	uint32_t remaining = (uint32_t)n * FOC_TRACE_NCH * 4U;
	int len = snprintf(hdr, sizeof(hdr),
			   "$TRACE,FS=%lu,N=%u,CH=%u,NCH=%u,START=%u\n",
			   (unsigned long)PWM_FREQ_HZ, (unsigned)n,
			   (unsigned)(FOC_TRACE_NCH * 4U),
			   (unsigned)FOC_TRACE_NCH,
			   (unsigned)foc_trace_start());

	if (len > 0)
		vofa_transmit((uint8_t *)hdr, (uint16_t)len);
	vTaskDelay(pdMS_TO_TICKS(5));
	while (remaining > 0U) {
		uint32_t chunk = (remaining > 1024U) ? 1024U : remaining;

		vofa_transmit((uint8_t *)p, (uint16_t)chunk);
		p += chunk;
		remaining -= chunk;
		vTaskDelay(pdMS_TO_TICKS(5));
	}
	foc_trace_clear();
}

static void Vofa_task(void *argument)
{
	(void)argument;

	for (;;) {
		/* 遥测是尽力而为。错过周期后直接进入下一周期，不补跑历史周期。 */
		vTaskDelay(pdMS_TO_TICKS(VOFA_PERIOD_MS));
		vofa_task_loop_count++;
		uint8_t st = FOC_step_state();
		uint16_t decim = vofa_fast_requested && cdc_acm_is_high_speed() ?
			VOFA_FAST_SAMPLE_DECIM : VOFA_SAMPLE_DECIM;

		if (decim != vofa_sample_decim) {
			/* ISR 负责写入。切换采样间隔时丢弃留在队列里的旧帧。 */
			taskENTER_CRITICAL();
			vofa_tail = vofa_head;
			vofa_sample_decim = decim;
			taskEXIT_CRITICAL();
			vofa_request_config();
		}

		if (st == 2U) { /* 阶跃采完: 优先上传, 期间不发波形 */
			vofa_dump_step();
			continue;
		}
		/* 20kHz 录波上传: 48KB, 会占用 CDC 约 250ms, 期间不发波形 */
		if (trace_dump_req) {
			trace_dump_req = 0;
			if (foc_trace_state() != 0U) {
				vofa_dump_trace();
			}
			continue;
		}
		/* 波形和参数回读共用 IN 端点，回包成功前保留请求。 */
		if (cfg_dump_req) {
			cfg_dump_req = 0;
			if (!vofa_send_config())
				cfg_dump_req = 1;
			continue;
		}
		if (sw_dump_req) {
			sw_dump_req = 0;
			if (!vofa_send_statusword())
				sw_dump_req = 1;
			continue;
		}
		if (st == 0U)
			vofa_send();
	}
}

void vofa_start(void)
{
	if (xTaskCreate(Vofa_task, "vofa", 512, NULL, VOFA_TASK_PRIORITY,
			NULL) != pdPASS) {
		printf("vofa task create fail\n");
		while (1) {
		}
	}
}
