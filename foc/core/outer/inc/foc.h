#ifndef __FOC_H__
#define __FOC_H__

#include "hpm_common.h"
#include "sys.h"
#include "util.h"
#include "tim.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include "config.h"

#define FOC_CURRENT_SHUNT_OHM (0.005f)
#define FOC_CURRENT_AMP_GAIN (20.0f)
#define FOC_CURRENT_SCALE \
	((3.3f / 65536.0f) / (FOC_CURRENT_SHUNT_OHM * FOC_CURRENT_AMP_GAIN))

#define FOC_IBUS_SHUNT_OHM (0.005f)
#define FOC_IBUS_AMP_GAIN (20.0f)
#define FOC_IBUS_SCALE \
	((3.3f / 65536.0f) / (FOC_IBUS_SHUNT_OHM * FOC_IBUS_AMP_GAIN))

/* VBUS 分压 = 16:1, 与相电压 (21:1) 不是同一个网络。
 *
 * 2026-11-25 12:38 台架实测判定: 同一母线电压下,
 *   旧固件 (16:1) 读 24.30 V, 新固件 (21:1) 读 31.89 V,
 *   31.89 / 24.30 = 1.3125 = 21/16 精确吻合 -> 16:1 才是对的。
 * (24 V 母线读 24.3 V 也直接说明 16:1 正确。)
 *
 * 注意: 之前按"用户说 VBUS 也是 21:1"改成 21, 结果 Vbus 高估 31%,
 * 会连带把 SVPWM 的 1.5/Vbus 归一化做小 24% (实际输出电压偏低)、
 * 过压保护门限抬高。已回退到 16。
 * 相电压那一路 (10k+10k+1k + C75 1µF) 的 21:1 由原理图确认, 保持不变。 */
#define FOC_VBUS_DIVIDER (16.0f)

/* VA/VB/VC 分压网络 (原理图 2026-11-25 核对):
 *   相端 -- R84 10kΩ -- R91 10kΩ -- VA -- R99 1kΩ -- GND
 *   VA 另有 D15 钳位到 VCC3V3, C75 1µF 对地滤波。
 * 分压比 = (10k + 10k + 1k) / 1k = 21. 原值 16 是把 VBUS 的比值照抄过来,
 * 会让三相电压读数偏低 16/21 = 24%, 实测电压路径与遥测都受影响。
 * 等效源阻抗 = 20k ∥ 1k = 952Ω, τ = 952Ω × 1µF = 0.952ms, fc ≈ 167Hz
 * —— 该 RC 在电机工作频段有明显幅相衰减, 见 tools/foc_vsrc_rc_eval.py。 */
#define FOC_VPHASE_DIVIDER (21.0f)

/* 相电压 RC 的时间常数: R_eq = 20k ∥ 1k = 952Ω, C = 1µF → 0.952 ms。
 * 观测器若用实测电压, 必须做正交补偿 v_true = v·(1 + jωτ), 否则
 * 8 rps(112Hz) 时电压滞后 34°, NFO 角差同样 34° (离线仿真 34.9°)。
 * 电容容差通常 ±10~20%, 用 USB 0x68 在线扫 τ 标定后再固化。 */
#define FOC_VSRC_TAU_S (0.952e-3f)

/* 开环电压通道 (FOC_voltage: R/L 标定 + 电感注入) 里的死区补偿开关.
 *
 * 实验结论 (2026-11-17, 5210, 已定论): 补偿的方向原来是**反的**, 它在叠加畸变
 * 而不是抵消. 用 0x27 的 R 段打印的 Voff = ures - I*R 做 A/B:
 *   补偿开: Voff = 0.244V,  L 标定 24.8µH, Kp = 0.047
 *   补偿关: Voff = 0.133V,  L 标定 11.9µH, Kp = 0.0225
 * 差值 0.111V ≈ 补偿量 0.096V -> 符号反了. 现在两处补偿 (FOC_voltage 与
 * FOC_current 的给定前馈) 都已改成减号, 且 DT_DEAD_NS 按实测 0.133V 调到 +140ns.
 * 预期下一次 0x27: Voff ≈ 0, L ≈ 12µH, Kp ≈ 0.0225.
 * 这个开关留着做回归: 改成 0 就能再测一遍 Voff, 平时必须是 1. */
#define DT_COMP_IN_VOLTAGE 1

/* 故障码：位掩码，可多故障并发（借鉴 dgm 的位域状态字设计）。
 * 每个故障占一个 bit，用 |= 置位、& 判断，避免多故障同时发生时被覆盖。 */
#define FOC_FAULT_NONE (0x0000u)
#define FOC_FAULT_PHASE_OC (1u << 0)     /* 相过流 (5kHz 任务检测) */
#define FOC_FAULT_OVER_VOLTAGE (1u << 1) /* 母线过压 */
#define FOC_FAULT_UNDER_VOLTAGE (1u << 2) /* 母线欠压 */
#define FOC_FAULT_ADC (1u << 3)          /* ADC / 采样异常 */
#define FOC_FAULT_IBUS_OC (1u << 4)      /* 母线过流 */
#define FOC_FAULT_PHASE_OC_ISR (1u << 5) /* 相过流硬限幅 (20kHz ISR 检测) */
#define FOC_FAULT_ENCODER (1u << 6)      /* 编码器停更或错误率过高 */
#define FOC_FAULT_SENSORLESS (1u << 7)   /* 无感启动超时/未锁相/接管后失锁 */

typedef struct {
	float ia;
	float ib;
	float ic;
	float limit;
	float resistance_voltage;
	float inductance_amplitude;
	int32_t motor_profile;
	uint32_t frames_since_arm;
	/* 电流环内部状态快照: 区分"环输出打满(自激)"还是"反馈丢了" */
	float id;     /* 上一拍实测 d 轴电流 (A) */
	float iq;     /* 上一拍实测 q 轴电流 (A) */
	float iq_cmd; /* 上一拍 iq 给定 (A) */
	float vd;     /* 上一拍输出电压 d (V) */
	float vq;     /* 上一拍输出电压 q (V) */
	float int_d;  /* 上一拍 d 轴积分项 (V) */
	float int_q;  /* 上一拍 q 轴积分项 (V) */
	float angle;  /* 上一拍电角度 (rad) */
	float kp;
	float ki;
} foc_phase_trip_t;

/* 标准状态字（借鉴 dgm 的 tMCStatusword，CiA 402 极简子集）：
 * 状态位与错误位分离，各自可用整体字段按字节收发，也可按 bit 读写。 */
typedef struct {
	union {
		uint16_t status_code;
		struct {
			uint16_t switched_on : 1;    /* 电机已使能 */
			uint16_t target_reached : 1; /* 控制目标到位 */
			uint16_t armed : 1;          /* PWM 已使能 (foc_arm) */
			uint16_t reserved : 13;
		};
	} status;

	union {
		uint16_t errors_code;
		struct {
			uint16_t phase_oc : 1;      /* 相过流 */
			uint16_t over_voltage : 1;  /* 母线过压 */
			uint16_t under_voltage : 1; /* 母线欠压 */
			uint16_t adc_fault : 1;     /* ADC 采样异常 */
			uint16_t ibus_oc : 1;       /* 母线过流 */
			uint16_t encoder_fault : 1; /* 编码器停更 */
			uint16_t reserved2 : 10;
		};
	} errors;
} foc_statusword_t;

typedef struct {

	volatile bool is_armed;
	volatile uint32_t fault_code; /* 位掩码, 0=正常, 见 FOC_FAULT_* */
	volatile foc_statusword_t statusword; /* 标准状态字 (状态+错误分离) */
	volatile bool adc_ready;
	volatile uint32_t adc_current_frames;
	volatile uint32_t adc_current_missed;
	volatile uint32_t adc_voltage_frames;
	volatile uint32_t adc_voltage_missed;
	volatile uint32_t adc_ibus_frames;
	volatile uint32_t adc_ibus_missed;

	volatile float Ia;
	volatile float Ib;
	volatile float Ic;
	volatile float Ibus;
	volatile float Ibus_filt;

	volatile float Ia_midpoint;
	volatile float Ib_midpoint;
	volatile float Ic_midpoint;
	volatile float Ibus_midpoint;

	volatile float Va_midpoint;
	volatile float Vb_midpoint;
	volatile float Vc_midpoint;

	volatile float Va;
	volatile float Vb;
	volatile float Vc;
	volatile float Vbus;
	volatile float Vbus_filt;

	/* 相电压原始码值: 由 PWM 同步硬件触发采集, ADC0 ISR 读取"上一 PWM
	 * 周期已完成"的 ADC1 帧后发布, 供电流环换算成 αβ 电压喂观测器。
	 * 因为 ADC1 队列比 ADC0 电流队列多一路, 该快照固定滞后电流一个
	 * PWM 周期 (50µs), 不是严格同一时刻。FOC.Va/Vb/Vc 是 1kHz 任务
	 * 换算的慢量, 只用于遥测/保护, 不能拿去做观测器输入。 */
	volatile uint16_t va_raw;
	volatile uint16_t vb_raw;
	volatile uint16_t vc_raw;
	volatile uint16_t vbus_raw;
	volatile uint32_t vadc_frames;	/* 相电压帧计数 (判断队列是否在跑) */
	volatile uint8_t vsrc_measured; /* 1=观测器用实测相电压, 0=占空比重建 */
	volatile float vsrc_err;	/* 补偿后实测 vs 重建的 αβ 差 (V), 诊断用 */
	volatile float vsrc_tau;	/* 实测电压 RC 补偿时间常数 (s), 0x68 可调 */
	volatile float dead_comp_ns;	/* 死区补偿等效时间 (ns), 0x6A 可调 */

	volatile float Iq;
	volatile float Iq_filt;
	volatile float Id;
	volatile float Id_filt;

	volatile float Id_set; /* d 轴电流目标 (A) */
	volatile float Iq_set; /* q 轴电流目标 (A) */

	volatile float phase_offset; /* 调试用: 电角度附加偏移 (rad) */

	/* 调试用: 开环固定电压矢量 (>0 时旁路电流环, 直接输出该矢量) */
	volatile float openloop_voltage; /* 幅值 (V) */
	volatile float openloop_angle;	 /* 电角度 (rad) */

	volatile float current_ctrl_integral_d; /* 电流环 d 轴积分项 */
	volatile float current_ctrl_integral_q; /* 电流环 q 轴积分项 */

	volatile float
	    current_ctrl_p_gain; /* 电流环 P (上位机 USB 命令可在线改) */
	volatile float current_ctrl_i_gain; /* 电流环 I */

	volatile float Vd_out;	 /* 电流环输出电压 d 分量 (V) */
	volatile float Vq_out;	 /* 电流环输出电压 q 分量 (V) */
	volatile float Vmag;	 /* 指令电压幅值 |V| (V) */
	volatile bool saturated; /* 电压饱和标志 */
	volatile bool ff_enable; /* 反电势前馈/解耦使能 (调试用) */

	volatile float nfo_phase;       /* NFO+PLL 并行估算电角度 (rad) */
	volatile float nfo_phase_vel;   /* NFO+PLL 并行估算电角速度 (rad/s) */
	volatile float nfo_phase_error; /* NFO角度减编码器角度 (rad) */
	volatile float nfo_flux;        /* NFO估算磁链幅值 (Wb) */
	volatile float nfo_valid;       /* NFO有效且与编码器角度相差不超过0.20rad */
	volatile float nfo_flux_phase;  /* NLFO磁链向量原始角度 (rad), 未经PLL */
	volatile float control_phase;   /* 当前送入电流环的电角度 (rad) */
	volatile float nfo_reversal_active; /* 桥接角来源 0=关闭 1=编码器 2=NFO 3=模型 */

	/* NFO 诊断遥测: 观测器实际收到的 αβ 电压 (由补偿前基准占空比重建),
	 * 以及补偿前/后的 PWM 占空比, 用于验证死区补偿没有混入电机端电压模型。 */
	volatile float nfo_valpha;   /* NFO 输入 α 轴电压 (V) */
	volatile float nfo_vbeta;    /* NFO 输入 β 轴电压 (V) */
	volatile float duty_a_base;  /* 补偿前 A 相基准占空比 (已钳位 0~0.96) */
	volatile float duty_b_base;  /* 补偿前 B 相基准占空比 */
	volatile float duty_c_base;  /* 补偿前 C 相基准占空比 */
	volatile float duty_a_comp;  /* 补偿后 A 相实际占空比 (含死区补偿) */
	volatile float duty_b_comp;  /* 补偿后 B 相实际占空比 */
	volatile float duty_c_comp;  /* 补偿后 C 相实际占空比 */

	/* 无感启动遥测 */
	volatile float sl_state;     /* sensorless 状态机状态 (sl_state_t) */
	volatile float sl_angle_err; /* |NFO角 - I-f强制角| (rad), 接管判据 */
	volatile float sl_if_hz;     /* 当前 I-f 电频率 (Hz) */
	volatile float sl_vel_diff;  /* NFO 电角速度 - I-f 强制角速度 的平滑值 */
	volatile float sl_hold_cnt;  /* 接管判据连续满足拍数 */
	volatile float sl_status;    /* 状态机失败原因 (sl_status_t) */
	volatile float sl_ticks;     /* 状态机累计拍数 (用于判断超时) */

	/* ADC 采样峰峰值诊断 (A): ISR 按 200ms 窗口统计原始码值的 min/max.
	 * 遥测只有 200 Hz, 直接用遥测波形量不出来 (20 kHz 的噪声峰值会被漏掉),
	 * 所以统计必须在固件里按满速做。 */
	volatile float adc_pp[3];

	volatile float Power_filt; /* 功率 (W) */
	volatile float torque;	   /* 转矩估算 (N·m) */

	volatile float isum;

	/* 校准用: 开环电流模式 (校准任务下发角度, 中断里跑电流环) */
	volatile bool calib_mode;
	volatile float calib_angle;	/* 电角度 (rad) */
	volatile float calib_phase_vel;
	/* 1 = 由电流环中断按 calib_phase_vel 推进 calib_angle (磁链标定用):
	 * 1kHz 推进在 500rad/s 时会有 29° 阶梯误差, d 轴电压被拉偏 */
	volatile bool calib_adv_angle; /* 电角速度 (rad/s) */
	volatile float calib_id;	/* d 轴目标 (A) */
	volatile float calib_iq;	/* q 轴目标 (A) */

	/* 校准用: α 轴正弦电压注入 (电感测量, 解调累加在中断里做) */
	volatile bool calib_vinj_mode;
	volatile float vinj_omega; /* 注入角频率 (rad/s) */
	volatile float vinj_amp;   /* 正弦幅值 (V) */
	volatile float vinj_dc;	   /* 直流偏置 (V) */
	volatile float inj_phase;  /* 注入相位, 中断里推进 */
	volatile bool vinj_acc;	   /* 使能解调累加 */
	volatile float vinj_sum_sin;
	volatile float vinj_sum_cos;
	volatile uint32_t vinj_samples;

} foc_data_t;

extern volatile foc_data_t FOC;

bool foc_adc_midpoint(void);
bool foc_read_phase_trip(foc_phase_trip_t *trip);
void foc_update_voltages(void);
void FOC_update_current_ctrl_gain(float bw);
void foc_set_resistance_voltage(float voltage);
void foc_arm(void);
void foc_disarm(void);
void foc_init(void);

/* ---- 无感启动 (sensorless) ----
 * 静态预定位后可直接由 NFO 起转，或先经 I-f 升频再由 NFO 接管。
 * 编码器可在换向时桥接，停更保护在无感运行期间豁免。
 * 要求: 调用前电机必须处于失能/非 RUN 状态, 由本函数内部拉起。 */
bool foc_sensorless_start(bool use_if);
float foc_sensorless_if_handover_hz(void);
float foc_sensorless_if_current_a(void);
float foc_sensorless_if_handover_current_a(void);
/* 最近一次无感启动请求结果: 0=已接受, 1=未初始化, 2=已使能,
 * 3=状态机拒绝启动, 4=模式不支持, 5=RUN 请求拒绝,
 * 6=I-f 给定或限速无效, 10+FSM状态=当前阶段不能启动, -1=尚无请求。 */
int32_t foc_sensorless_start_result(void);
/* 中止无感链并回到编码器角度源 (不改变使能状态)。 */
void foc_sensorless_abort(void);
/* 无感链是否在运行 (含 NFO)。 */
bool foc_sensorless_active(void);
/* 是否处于预定位/I-f 阶段 (此阶段 Id/Iq 由状态机直接给定)。 */
bool foc_sensorless_override_idq(void);
/* NFO 是否已接管角度。 */
bool foc_sensorless_nfo_active(void);
bool foc_sensorless_nfo_after_if(void);
bool foc_sensorless_nfo_acquiring(void);
float foc_sensorless_align_current(void);
/* NFO 速度方向切换的低速过零窗口是否启用。 */
bool foc_sensorless_reversal_active(void);
bool foc_sensorless_reversal_uses_encoder(void);
/* 接管后是否还处在"稳定期" (前 200ms): 此时应保持 I-f 转速、
 * 不做加速度前馈, 等观测器在 NFO 帧收敛后再加速。 */
bool foc_sensorless_nfo_settling(void);
float foc_sensorless_id_cmd(void);
float foc_sensorless_iq_cmd(void);
/* NFO 接管后的机械转速 (rps), 供速度环做反馈。 */
float foc_sensorless_speed_rps(void);
/* 电流模式限速用的 PLL 机械转速 (rps)，无可信估速时返回 NAN。 */
float foc_sensorless_fast_speed_rps(void);

/* 观测器的电压来源: 0 = 按占空比重建 (默认), 1 = PWM 同步实测相电压。
 * 运行时切换 (不写 Flash, 避免动配置版本导致标定失效)。 */
void foc_set_vsrc_measured(uint8_t on);
uint8_t foc_get_vsrc_measured(void);
/* 实测相电压 RC 补偿时间常数 (秒), 限幅 0.2~3 ms。台架用 0x68 扫 τ。 */
void foc_set_vsrc_tau(float tau_s);
/* 死区补偿等效时间 (ns), 限幅 0~2000。默认 PWM_DEAD_TIME_NS + 140。
 * 低电感电机对死区敏感, 台架用 0x6A 微调, 不用重烧。 */
void foc_set_dead_comp_ns(float ns);
/* 在线设置磁链 λ(Wb): 只在失能时允许, 会复位观测器以重建 λ²/1/λ/径向增益。
 * 调好后再发 0x3F 保存到 Flash。 */
bool foc_set_flux_linkage(float wb);
/* 参数来源模式 (0=自动校准, 1=手动填参无感) 及电机本体参数在线设置 (仅失能时允许) */
bool foc_set_param_mode(int32_t mode);
bool foc_set_pole_pairs(int32_t pp);
bool foc_set_phase_resistance(float ohm);
bool foc_set_phase_inductance(float henry);
bool foc_set_velocity_limit(float rps);
bool foc_motor_params_valid(void);
bool foc_sensorless_params_ready(void);
/* 在线调整无感参数 (仅在 IDLE 时允许, 运行中修改返回 false).
 * id: 0=预定位电流 1=I-f 电流 2=I-f 起始频率 3=升频速率
 *     4=接管频率 5=接管转速容差 6=超时拍数 7=预定位时间 */
bool foc_sensorless_set_param(uint8_t id, float value);
/* 0x6E 设置调试电流阶段的截止拍数，默认 0 表示关闭调试阶段。 */
void foc_sensorless_set_openloop_ticks(float ticks);
/* 开环段固定的 Iq (A), 默认 0.6。开环段没有速度反馈, 这个值要接近
 * 实际负载转矩电流, 否则 100ms 内会明显掉速或超速。0x6F 在线调。 */
void foc_sensorless_set_openloop_iq(float amp);
/* ADC 中断回调: 由 adc.c 以原始码值调用, 不再直接写 FOC 结构体 */
void foc_adc_callback(uint16_t ia_raw, uint16_t ib_raw, uint16_t ic_raw);

/* 电流阶跃测试 (临时调试): 40kHz 注入 Iq 阶跃并记录响应 */
void FOC_step_set_base(float base); /* 偏置电流 (小信号阶跃用) */
void FOC_step_start(float amp);
uint8_t FOC_step_state(void);	 /* 0=空闲 1=采集中 2=采完待发 */

/* ===== 20 kHz 环形录波 (2026-11-25) =====
 * 为什么需要: 200 Hz 遥测在接管后 145 ms 里只有 29 个点, 而观测器自激的
 * 时间尺度就是几拍。台架已经看到"编码器稳在 8 rps 而 nfo_phase_vel 在
 * 409~1081 之间振荡", 但看不到是哪一拍开始发散的。
 *
 * 用法: 进入 SL_NFO 时自动 arm; 也可 0x6C 手动 arm 抓 I-f。
 * 环形覆盖最近 FOC_TRACE_LEN 拍，失能或保护关断时冻结，由 0x6D 上传。
 *
 * 通道 (12 个, 都是逐拍记录):
 *   0 控制角 sl_angle      1 NFO 相位        2 编码器相位
 *   3 i_alpha              4 i_beta          5 观测器输入 v_alpha
 *   6 观测器输入 v_beta    7 nfo_phase_vel
 *   8 NFO 速度反馈       9 NFO 失锁判定转速
 *  10 估计磁链幅值      11 连续失效拍数
 * 角度一律用 rad, 上位机自己转, 不做任何压缩 —— 压缩会让"是电压跳了还是
 * 角度跳了"这种问题重新变成猜。 */
#define FOC_TRACE_NCH 12U
#define FOC_TRACE_LEN 1500U /* 75 ms @ 20 kHz */

void foc_trace_arm(void);
/* 定住环形缓冲: 状态机判失锁时调用, 之后缓冲内容不再变化,
 * 保证 dump 出来的是"失锁前最近 FOC_TRACE_LEN 拍"。 */
void foc_trace_freeze(void);
void foc_trace_clear(void);
uint8_t foc_trace_state(void);	 /* 0=空闲 1=采集中 2=采满待发 */
uint16_t foc_trace_count(void);	 /* 有效拍数 (≤ FOC_TRACE_LEN) */
/* 最旧样本在缓冲里的下标 (绕圈后非 0), 上位机按此 roll 还原时间顺序 */
uint16_t foc_trace_start(void);
const float *foc_trace_data(void); /* FOC_TRACE_LEN × FOC_TRACE_NCH */
uint16_t FOC_step_count(void);	 /* 每通道采样点数 */
uint16_t FOC_step_pre(void);	 /* 阶跃前预置点数 */
const float *FOC_step_data(void); /* [Iq, ref, Vq] * count */
void FOC_step_clear(void);

#endif /* __FOC_H__ */
