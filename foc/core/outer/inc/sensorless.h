#ifndef __SENSORLESS_H__
#define __SENSORLESS_H__

#include <stdbool.h>
#include <stdint.h>

/* 无感状态机。静态预定位后可以尝试直接启动或 I-f 升频。
 *
 * 设计约束 (见 docs/FOC_ROADMAP.md 阶段 2):
 *  - 静止时反电势为零, NFO 无法凭空收敛, 所以必须先给转子一个已知角;
 *  - I-f 期间电流闭环、角度开环, 转子被"拖着"同步旋转;
 *  - 接管判据使用磁链质量和 NFO/I-f 转速一致性。
 *    I-f 强制角相对真实转子角含负载角偏移，角差只用于诊断和过渡。
 *
 * 本模块只做决策, 不做 IO: 输出控制角/电角速度/Id/Iq 给定, 由调用者喂给
 * 电流环。纯函数式, 可在宿主机上完整测试。 */

#define SL_TWO_PI 6.283185307179586f
#define SL_VELOCITY_RAMP_LIMIT_RPS_S 5.0f
#define SL_NFO_GRACE_S 0.20f
#define SL_DIRECT_START_TIMEOUT_S 1.50f
#define SL_IF_HANDOVER_DEFAULT_HZ 80.0f
#define SL_IF_CURRENT_DEFAULT_A 5.0f
#define SL_IF_HANDOVER_CURRENT_DEFAULT_A 1.5f

typedef enum {
	SL_IDLE = 0,	/* 未启动, 角度源仍是编码器 */
	SL_ALIGN,	/* 预定位: 固定矢量把转子拉住 */
	SL_IF_RAMP,	/* I-f 强拖升频 */
	SL_HANDOVER,	/* 已达接管频率, 等 NFO 锁相 */
	SL_NFO,		/* NFO 闭环接管 */
	SL_ABORTED,	/* 运行中丢失 NFO, 需上层立即失能 */
	SL_FAILED,	/* 启动失败 (超时/未锁相) */
} sl_state_t;

typedef enum {
	SL_OK = 0,
	SL_ERR_NULL,
	SL_ERR_PARAM,
	SL_ERR_TIMEOUT,	  /* I-f 阶段超时 */
	SL_ERR_NO_LOCK,	  /* 接管尝试次数用尽仍未锁相 */
	SL_ERR_NFO_LOST,  /* 接管后 NFO 失效 */
} sl_status_t;

typedef enum {
	SL_NFO_INVALID = 0,
	SL_NFO_CONFIRMED,
	SL_NFO_TRACKABLE,
} sl_nfo_quality_t;

typedef struct {
	float align_current_a;	  /* 预定位电流 (A) */
	float align_time_s;	  /* 预定位时间 (s) */
	float if_current_a;	  /* I-f 强拖电流 (A) */
	float handover_current_a; /* 显式启用调试降流时的终点电流 (A) */
	float handover_taper_hz; /* 调试降流窗口 (Hz)，0 表示持流到锁相 */
	float if_start_hz;	  /* I-f 起始电频率 (Hz) */
	float if_ramp_hz_per_s;	  /* I-f 升频速率 (Hz/s) */
	float handover_hz;	  /* 尝试接管的电频率 (Hz) */
	/* 接管判据: NFO 电角速度 与 I-f 强制电角速度之差容许值 (rad/s).
	 *
	 * 注意不能比对"角度": I-f 阶段给的是纯 q 轴电流, 电流矢量位于
	 * 强制角+90°, 空载时负载角只有几度, 于是转子真实稳定点就在
	 * 强制角+83° 附近 (实测 88°)。这个偏移是正确物理, 不是误差,
	 * 用角度做判据会永远不成立 (2026-11-25 台架实证)。 */
	float handover_vel_tol;
	uint32_t handover_hold;	  /* 接管判据连续满足的拍数 */
	uint32_t handover_tries;  /* 允许的接管尝试窗口数 */
	uint32_t if_timeout_ticks; /* I-f 阶段总超时 (拍) */
	uint32_t nfo_lost_hold;	  /* 接管后连续多少拍失效才判失锁 (去抖) */
	/* 接管后 d 轴电流给定从 I-f 电流衰减到 0 所需拍数.
	 * 切换瞬间物理电流几乎全在 d 轴 (I-f 给的是 q, 但转子稳定点比强制角
	 * 超前约 90°, 换到 NFO 帧后就成了 d 轴电流). 若立刻把 Id 给定置 0,
	 * 0.2V 的 d 轴电压缺口在 2.6µH 上几拍就能拉起 >12A, 实测直接过流跳闸. */
	uint32_t id_blend_ticks;
	/* 参考系过渡拍数。0 时立即换帧并旋转 PI 积分。 */
	uint32_t angle_blend_ticks;
} sl_cfg_t;

typedef struct {
	sl_cfg_t cfg;
	sl_state_t state;
	sl_status_t status;
	float t_s;	  /* 当前状态内计时 (s) */
	float ticks_f;	  /* 当前状态内累计时间 (s), 与 t_s 同步 */
	float angle;	  /* 输出控制角 (rad, [0,2pi)) */
	float elec_vel;	  /* 输出电角速度 (rad/s) */
	float if_hz;	  /* 当前 I-f 电频率幅值 (Hz) */
	float if_direction; /* I-f 的转向，+1 或 -1 */
	float if_angle; /* 交接期间延续的 I-f 电角度 */
	float angle_err;  /* 最近一次 |NFO角 - I-f角| (rad) */
	uint32_t ticks;	  /* I-f 阶段总拍数 */
	uint32_t hold_cnt;
	uint32_t tries;
	uint32_t lost_cnt; /* 接管后连续失效拍数 */
	uint32_t nfo_ticks; /* 接管后经过的拍数 */
	bool direct;
	bool acquired;
	bool direct_proven; /* 已连续确认直启锁相，退出启动恢复窗口 */
	float assist_iq;
	float assist_target_iq;
	float assist_ramp_a_per_s;
	/* 接管瞬间的 d 轴电流基数 (A): I-f 帧的 q 轴电流换到 NFO 帧后
	 * 落在 d 轴上, 大小 = if_current * sin(帧差)。由 sl_id_ref() 乘上
	 * sl_id_blend() 得到实际 Id 给定。 */
	float id_base;
	float blend_off;    /* 接管瞬间 NFO 帧与 I-f 帧的角度差 (rad), 用于平滑过渡 */
	/* NFO 电角速度与 I-f 强制角速度之差的平滑值.
	 * NFO 的 PLL 速度输出噪声极大 (2026-11-25 实测: 80Hz 恒速下在
	 * 345~709 rad/s 间跳, 真值 503), 必须平滑后才能用作接管判据. */
	float vel_diff_ema;
} sl_t;

/* 默认参数: 面向 5210 (14 对极) 台架. */
void sl_default_config(sl_cfg_t *cfg);

bool sl_init(sl_t *sl, const sl_cfg_t *cfg);

/* 从 IDLE 启动; 其它状态调用无效 (返回 false). */
bool sl_start(sl_t *sl);
bool sl_start_if(sl_t *sl, bool reverse);
bool sl_start_direct(sl_t *sl);
/* 直启超时或初次锁相不稳时，接续上一拍 q 轴电流启动一次 I-f。 */
bool sl_start_assist(sl_t *sl, float iq, float target, float ramp_a_per_s);

/* 中止并回到 IDLE, 保留配置. */
void sl_abort(sl_t *sl);

/* 状态机是否在运行 (含 NFO), 用于豁免编码器停更故障. */
bool sl_active(const sl_t *sl);

/* 是否需要覆盖 Id/Iq 给定 (预定位 / I-f / 接管等待阶段). */
bool sl_override_idq(const sl_t *sl);

float sl_id_cmd(const sl_t *sl);
float sl_iq_cmd(const sl_t *sl);
float sl_if_hold_iq(const sl_t *sl);
/* 接管后 d 轴电流给定系数: 1 -> 0 (线性衰减), 用于无扰切换 */
float sl_id_blend(const sl_t *sl);
/* 接管后的有符号 d 轴电流；直启时随 q 轴给定增长而退让。 */
float sl_id_ref(const sl_t *sl, float iq_ref, float iq_target);

/* 跟踪已锁相的 PLL 角度。输入为有限值，dt 为电流环周期。 */
float sl_track_nfo_phase(float phase, float *elec_vel, float pll_phase,
			 float pll_elec_vel, float dt);

/* 直启锁相前，nfo_valid 表示磁链转动可跟踪，锁相另有速度门槛。 */
void sl_step(sl_t *sl, float dt, sl_nfo_quality_t quality, float nfo_phase,
	     float nfo_elec_vel);

#endif /* __SENSORLESS_H__ */
