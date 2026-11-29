#ifndef __NFO_H__
#define __NFO_H__

#include <stdbool.h>
#include <stdint.h>

#define NFO_PLL_DIVIDER 4U
/* PLL 相位积分使用滤波后的瞬时速度，失锁判据使用更平滑的转速。 */
#define NFO_PLL_SPEED_FILTER_HZ 200.0f
#define NFO_LOCK_SPEED_FILTER_HZ 4.0f
#define NFO_PLL_MIN_ELECTRICAL_HZ 10.0f

/* PLL 自然频率: 保持 45Hz。
 *
 * 2026-11-25 试过降到 20/25Hz 来压噪声 (标定仿真显示 err std 能从 5.4°
 * 降到 1.3~1.9°), 但宿主 nfo_test 的 accel-decel 场景立刻失守
 * (angle_max 0.061 > 门限 0.050) —— 带宽降低必然牺牲加速跟踪。
 * 观测器本身要保持全速域通用, 所以这里不动; 相位噪声改在控制侧用
 * 每拍角增量限幅抑制 (见 sensorless.c SL_NFO 分支)。 */
#define NFO_PLL_NATURAL_HZ 45.0f

/* 低电频率下保留较弱的磁链幅值校正，使偏置下的失效判据仍能工作。 */
#define NFO_RADIAL_BANDWIDTH_HZ 1.0f

typedef struct {
	float resistance;
	float inductance;
	float flux_linkage;
	float flux_squared;
	float flux_inverse;
	float radial_gain;
	float integrator_gain;
	float period;
	float speed_limit;
	float pll_dt;
	float pll_kp;
	float pll_ki;
	float pll_speed_filter_gain;
	float pll_lock_speed_gain;
	float flux_alpha;
	float flux_beta;
	float derivative_alpha;
	float derivative_beta;
	float phase;
	float phase_vel;
	float lock_speed;
	float pll_integral;
	float flux_magnitude;
	float cosine;
	float sine;
	uint8_t pll_divider;
	bool initialized;
	bool valid;
	bool reversal_active;
} nfo_t;

typedef struct {
	float alpha;
	float beta;
} nfo_vector_t;

typedef struct {
	nfo_vector_t previous_current;
	nfo_vector_t flux_delta;
	nfo_vector_t start_model_flux;
	nfo_vector_t previous_delta;
	nfo_vector_t previous_model_delta;
	uint32_t ticks;
	bool initialized;
	bool have_previous_delta;
	bool confirmed;
} nfo_motion_t;

/* Inputs use SI units. Seed the stator-flux state with a known electrical angle. */
bool nfo_init(nfo_t *observer, float resistance, float inductance,
	      float flux_linkage, float period, float max_electrical_speed,
	      float seed_phase, float seed_phase_vel,
	      float voltage_alpha, float voltage_beta,
	      float current_alpha, float current_beta);

/* Voltage is the average alpha/beta voltage applied since the previous sample. */
bool nfo_step(nfo_t *observer, float voltage_alpha, float voltage_beta,
	      float current_alpha, float current_beta);

void nfo_reset(nfo_t *observer);

void nfo_motion_reset(nfo_motion_t *motion);

/* Each pair of equal windows separates rotor-flux changes from DC bias. */
void nfo_motion_step(nfo_motion_t *motion, const nfo_t *observer,
		     uint32_t window_ticks, float voltage_alpha,
		     float voltage_beta,
		     float current_alpha, float current_beta);

#endif
