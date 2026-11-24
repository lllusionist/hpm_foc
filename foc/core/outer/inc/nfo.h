#ifndef __NFO_H__
#define __NFO_H__

#include <stdbool.h>
#include <stdint.h>

#define NFO_PLL_DIVIDER 4U
#define NFO_PLL_SPEED_FILTER_HZ 200.0f
#define NFO_PLL_MIN_ELECTRICAL_HZ 10.0f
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
	float flux_alpha;
	float flux_beta;
	float derivative_alpha;
	float derivative_beta;
	float phase;
	float phase_vel;
	float pll_integral;
	float flux_magnitude;
	float cosine;
	float sine;
	uint8_t pll_divider;
	bool initialized;
	bool valid;
} nfo_t;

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

#endif
