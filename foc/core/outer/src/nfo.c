/*
 * Nonlinear flux observer adapted from SguanFOC Library v3.1.0 NLFO.
 * Copyright (c) 2026 星必尘Sguan <3464647102@qq.com>
 * SPDX-License-Identifier: MIT
 * The full MIT notice is in foc/third_party/licenses/SguanFOC-NLFO-MIT.txt.
 */
#include "nfo.h"

#include <math.h>
#include <string.h>

/* 查表插值的三角函数 (util.c), 比 libm 的 sinf/cosf 快约一个数量级。
 * 固件里由 util.c 提供强定义; 宿主机契约测试只链接 nfo.c, 用下面的
 * weak fallback (等价 libm), 这样本模块保持可独立测试。
 * 不用 include "util.h": 它依赖 HPM 硬件头文件。 */
__attribute__((weak)) float sin_f32(float x)
{
	return sinf(x);
}

__attribute__((weak)) float cos_f32(float x)
{
	return cosf(x);
}

#define NFO_TWO_PI 6.2831853071795864769f
#define NFO_PI 3.14159265358979323846f
/* PLL 自然频率与径向环带宽统一定义在 nfo.h。
 * 2026-11-25 这里是第二份 `#define NFO_PLL_NATURAL_HZ 45.0f`, 会把头文件里
 * 改过的值静默覆盖掉 —— 改参数只在 nfo.h 改一处, 否则调参与编译结果不符。 */
#define NFO_PLL_DAMPING 0.70710678118f
#define NFO_MIN_FLUX_LINKAGE_WB 1.0e-9f
#define NFO_RADIAL_BOOST_START_HZ 8.0f
#define NFO_RADIAL_BOOST_FULL_HZ 24.0f
#define NFO_RADIAL_RUN_BANDWIDTH_HZ 8.0f
#define NFO_RADIAL_REVERSAL_BANDWIDTH_HZ 12.0f

static float wrap_phase(float phase)
{
	if (phase >= NFO_PI)
		phase -= NFO_TWO_PI;
	else if (phase < -NFO_PI)
		phase += NFO_TWO_PI;
	return phase;
}

static float clamp(float value, float low, float high)
{
	if (value < low)
		return low;
	if (value > high)
		return high;
	return value;
}

void nfo_reset(nfo_t *observer)
{
	if (observer)
		memset(observer, 0, sizeof(*observer));
}

bool nfo_init(nfo_t *observer, float resistance, float inductance,
	      float flux_linkage, float period, float max_electrical_speed,
	      float seed_phase, float seed_phase_vel,
	      float voltage_alpha, float voltage_beta,
	      float current_alpha, float current_beta)
{
	if (!observer)
		return false;

	nfo_reset(observer);
	if (!isfinite(resistance) || resistance <= 0.0f ||
	    !isfinite(inductance) || inductance <= 0.0f ||
	    !isfinite(flux_linkage) || flux_linkage <= NFO_MIN_FLUX_LINKAGE_WB ||
	    !isfinite(period) || period <= 0.0f ||
	    !isfinite(max_electrical_speed) || max_electrical_speed <= 0.0f ||
	    !isfinite(seed_phase) || !isfinite(seed_phase_vel) ||
	    !isfinite(voltage_alpha) || !isfinite(voltage_beta) ||
	    !isfinite(current_alpha) || !isfinite(current_beta))
		return false;

	observer->resistance = resistance;
	observer->inductance = inductance;
	observer->flux_linkage = flux_linkage;
	observer->flux_squared = flux_linkage * flux_linkage;
	observer->flux_inverse = 1.0f / flux_linkage;
	observer->radial_gain = (NFO_TWO_PI * NFO_RADIAL_BANDWIDTH_HZ) /
			 (2.0f * observer->flux_squared);
	observer->integrator_gain = 0.5f * period;
	observer->period = period;
	observer->speed_limit = max_electrical_speed;
	observer->pll_dt = (float)NFO_PLL_DIVIDER * period;
	float natural_frequency = NFO_TWO_PI * NFO_PLL_NATURAL_HZ;
	observer->pll_kp = 2.0f * NFO_PLL_DAMPING * natural_frequency;
	observer->pll_ki = natural_frequency * natural_frequency;
	float speed_filter_tau = 1.0f / (NFO_TWO_PI * NFO_PLL_SPEED_FILTER_HZ);
	observer->pll_speed_filter_gain = observer->pll_dt /
		(speed_filter_tau + observer->pll_dt);
	float lock_speed_tau = 1.0f / (NFO_TWO_PI * NFO_LOCK_SPEED_FILTER_HZ);
	observer->pll_lock_speed_gain = observer->pll_dt /
		(lock_speed_tau + observer->pll_dt);

	float cosine = cosf(seed_phase);
	float sine = sinf(seed_phase);
	observer->flux_alpha = inductance * current_alpha + flux_linkage * cosine;
	observer->flux_beta = inductance * current_beta + flux_linkage * sine;
	observer->derivative_alpha = voltage_alpha - resistance * current_alpha;
	observer->derivative_beta = voltage_beta - resistance * current_beta;
	observer->phase = wrap_phase(seed_phase);
	observer->phase_vel = clamp(seed_phase_vel,
				    -max_electrical_speed, max_electrical_speed);
	observer->lock_speed = observer->phase_vel;
	observer->pll_integral = observer->phase_vel;
	observer->cosine = cosine;
	observer->sine = sine;
	observer->flux_magnitude = flux_linkage;
	observer->initialized = true;
	observer->valid = fabsf(observer->phase_vel) >=
			   NFO_TWO_PI * NFO_PLL_MIN_ELECTRICAL_HZ;
	return true;
}

bool nfo_step(nfo_t *observer, float voltage_alpha, float voltage_beta,
	      float current_alpha, float current_beta)
{
	if (!observer || !observer->initialized || !isfinite(voltage_alpha) ||
	    !isfinite(voltage_beta) || !isfinite(current_alpha) ||
	    !isfinite(current_beta)) {
		if (observer)
			observer->valid = false;
		return false;
	}

	float current_flux_alpha = observer->inductance * current_alpha;
	float current_flux_beta = observer->inductance * current_beta;
	float magnet_flux_alpha = observer->flux_alpha - current_flux_alpha;
	float magnet_flux_beta = observer->flux_beta - current_flux_beta;
	float radial_error = observer->flux_squared -
		(magnet_flux_alpha * magnet_flux_alpha +
		 magnet_flux_beta * magnet_flux_beta);
	/* Sguan NLFO 的径向校正随磁链参数缩放。电频率升高后增强校正，
	 * 抑制 5210 的占空比重建残差逐渐积成固定的磁链偏移。 */
	float radial_boost = (fabsf(observer->pll_integral) -
		NFO_TWO_PI * NFO_RADIAL_BOOST_START_HZ) /
		(NFO_TWO_PI * (NFO_RADIAL_BOOST_FULL_HZ - NFO_RADIAL_BOOST_START_HZ));
	float radial_gain;
	if (observer->reversal_active) {
		radial_gain = observer->radial_gain *
			(NFO_RADIAL_REVERSAL_BANDWIDTH_HZ /
			 NFO_RADIAL_BANDWIDTH_HZ);
	} else {
		radial_gain = observer->radial_gain * (1.0f +
			(NFO_RADIAL_RUN_BANDWIDTH_HZ /
			 NFO_RADIAL_BANDWIDTH_HZ - 1.0f) *
			clamp(radial_boost, 0.0f, 1.0f));
	}
	float derivative_alpha = voltage_alpha - observer->resistance * current_alpha +
		radial_gain * magnet_flux_alpha * radial_error;
	float derivative_beta = voltage_beta - observer->resistance * current_beta +
		radial_gain * magnet_flux_beta * radial_error;
	float flux_alpha = observer->flux_alpha + observer->integrator_gain *
		(derivative_alpha + observer->derivative_alpha);
	float flux_beta = observer->flux_beta + observer->integrator_gain *
		(derivative_beta + observer->derivative_beta);

	if (!isfinite(flux_alpha) || !isfinite(flux_beta) ||
	    !isfinite(derivative_alpha) || !isfinite(derivative_beta)) {
		observer->valid = false;
		return false;
	}

	observer->flux_alpha = flux_alpha;
	observer->flux_beta = flux_beta;
	observer->derivative_alpha = derivative_alpha;
	observer->derivative_beta = derivative_beta;
	magnet_flux_alpha = flux_alpha - current_flux_alpha;
	magnet_flux_beta = flux_beta - current_flux_beta;
	observer->flux_magnitude = sqrtf(magnet_flux_alpha * magnet_flux_alpha +
					  magnet_flux_beta * magnet_flux_beta);
	observer->cosine = magnet_flux_alpha * observer->flux_inverse;
	observer->sine = magnet_flux_beta * observer->flux_inverse;
	if (!isfinite(observer->flux_magnitude) ||
	    !isfinite(observer->cosine) || !isfinite(observer->sine)) {
		observer->valid = false;
		return false;
	}
	if (++observer->pll_divider >= NFO_PLL_DIVIDER) {
		observer->pll_divider = 0U;
		float sine_phase = sin_f32(observer->phase);
		float cosine_phase = cos_f32(observer->phase);
		float error = observer->sine * cosine_phase -
			      observer->cosine * sine_phase;
		float integral = observer->pll_integral +
			observer->pll_ki * observer->pll_dt * error;
		observer->pll_integral = clamp(integral, -observer->speed_limit,
					       observer->speed_limit);
		float speed = observer->pll_integral + observer->pll_kp * error;
		float speed_limited = clamp(speed, -observer->speed_limit,
					    observer->speed_limit);
		observer->phase_vel -= observer->pll_speed_filter_gain *
			(observer->phase_vel - speed_limited);
		observer->lock_speed += observer->pll_lock_speed_gain *
			(observer->phase_vel - observer->lock_speed);
	}

	observer->phase = wrap_phase(observer->phase +
				     observer->phase_vel * observer->period);
	float minimum_flux = 0.5f * observer->flux_linkage;
	float maximum_flux = 1.5f * observer->flux_linkage;
	observer->valid = observer->flux_magnitude >= minimum_flux &&
			   observer->flux_magnitude <= maximum_flux &&
			   fabsf(observer->phase_vel) >=
			   NFO_TWO_PI * NFO_PLL_MIN_ELECTRICAL_HZ;
	return true;
}
