#ifndef __NFO_TAKEOVER_H__
#define __NFO_TAKEOVER_H__

#include <stdbool.h>
#include <stdint.h>

/*
 * NFO 闭环接管状态机 (编码器 <-> NFO 观测器角度源切换)。
 *
 * 这是一个纯状态机模块, 不依赖任何硬件, 可在宿主机上做契约测试。
 * 它与 NFO 观测器同拍调用 (当前为 40kHz 电流环), 输入观测器自身有效位、
 * NFO/编码器角差与两侧速度, 输出本拍应使用的角度来源。
 *
 * 设计要点:
 *  - 迟滞 (hysteresis): 接管角差门限 engage_err_rad 比失锁门限
 *    disengage_err_rad 更紧, 接管电频率门限 engage_hz 比失锁门限
 *    disengage_hz 更高, 避免在门限附近来回抖。
 *  - 去抖: 连续 engage_confirm 拍达标才接管, 连续 disengage_confirm 拍
 *    失锁才回退 (失锁回退更快, 保证安全)。
 *  - 正反向对称: 速度门限取 |nfo_phase_vel|, 角差取 |phase_error|。
 *  - 故障安全: 任何输入非有限或未初始化时, 一律回退到编码器。
 *
 * 注意: 本模块只做"选哪个角度源", 不包含无感启动 (预定位 / I-f 强拖)。
 * 低速无感启动是独立功能, 不在本状态机职责内。
 */

/* 参考默认参数 (最终取值由 init 传入, 这些只是文档化的推荐值)。
 * 样本数按 40kHz 电流环拍换算: ENGAGE_CONFIRM 400 = 10ms,
 * DISENGAGE_CONFIRM 40 = 1ms。 */
#define NFO_TAKEOVER_ENGAGE_HZ 12.0f
#define NFO_TAKEOVER_DISENGAGE_HZ 10.0f
#define NFO_TAKEOVER_ENGAGE_ERR_RAD 0.20f
#define NFO_TAKEOVER_DISENGAGE_ERR_RAD 0.30f
#define NFO_TAKEOVER_SPEED_ERR_RAD_S 12.566370614359172f /* 2 Hz 电频率 */
#define NFO_TAKEOVER_ENGAGE_CONFIRM 400U
#define NFO_TAKEOVER_DISENGAGE_CONFIRM 40U

typedef enum {
	NFO_SRC_ENCODER = 0, /* 控制角度来自编码器 (安全默认) */
	NFO_SRC_NFO = 1,     /* 控制角度来自 NFO 观测器 */
} nfo_angle_source_t;

typedef struct {
	/* ---- 配置 (nfo_takeover_init 写入, reset 保留) ---- */
	float engage_hz;	  /* 接管电频率门限 (Hz) */
	float disengage_hz;	  /* 失锁电频率门限 (Hz) */
	float engage_err_rad;	  /* 接管角差门限 (rad), |误差|<= 此值才接管 */
	float disengage_err_rad;  /* 失锁角差门限 (rad), |误差|> 此值才回退 */
	float speed_err_rad_s;	  /* NFO/编码器速度差失锁判据 (rad/s) */
	uint32_t engage_confirm;   /* 连续达标样本数才接管 */
	uint32_t disengage_confirm;/* 连续失锁样本数才回退 */

	/* ---- 运行时状态 (reset 清空) ---- */
	nfo_angle_source_t source;
	uint32_t engage_count;
	uint32_t disengage_count;
	bool initialized;

	/* ---- 遥测 ---- */
	uint32_t engage_events;   /* 累计接管次数 */
	uint32_t fallback_events; /* 累计回退次数 */
	float last_phase_error;	  /* 最近一次角差 (rad), 诊断用 */
} nfo_takeover_t;

/* 初始化。参数约束: engage_hz >= disengage_hz > 0,
 * disengage_err_rad >= engage_err_rad >= 0, speed_err_rad_s >= 0,
 * 两个确认样本数 >= 1, 且所有 float 必须有限。不满足返回 false。 */
bool nfo_takeover_init(nfo_takeover_t *t, float engage_hz, float disengage_hz,
		       float engage_err_rad, float disengage_err_rad,
		       float speed_err_rad_s, uint32_t engage_confirm,
		       uint32_t disengage_confirm);

/* 每拍调用一次。phase_error 为 NFO 角度减编码器角度, 内部会卷绕到
 * [-pi, pi]。nfo_phase_vel / encoder_phase_vel 为电角速度 (rad/s)。
 * 返回本拍选定的角度来源。 */
nfo_angle_source_t nfo_takeover_step(nfo_takeover_t *t, bool observer_valid,
				     float phase_error, float nfo_phase_vel,
				     float encoder_phase_vel);

/* 复位运行时状态 (source 回到 ENCODER, 计数器/事件清零), 保留配置。 */
void nfo_takeover_reset(nfo_takeover_t *t);

#endif /* __NFO_TAKEOVER_H__ */
