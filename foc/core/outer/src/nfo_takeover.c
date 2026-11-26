/*
 * NFO 闭环接管状态机 (编码器 <-> NFO 角度源切换)。
 * 纯逻辑模块, 不依赖硬件, 可宿主机契约测试。实现见 nfo_takeover.h。
 */
#include "nfo_takeover.h"

#include <math.h>
#include <string.h>

#define NFO_TWO_PI 6.2831853071795864769f
#define NFO_PI 3.14159265358979323846f

/* 卷绕到 [-pi, pi]。 */
static float wrap_error(float error)
{
	if (error >= NFO_PI)
		error -= NFO_TWO_PI;
	else if (error < -NFO_PI)
		error += NFO_TWO_PI;
	return error;
}

bool nfo_takeover_init(nfo_takeover_t *t, float engage_hz, float disengage_hz,
		       float engage_err_rad, float disengage_err_rad,
		       float speed_err_rad_s, uint32_t engage_confirm,
		       uint32_t disengage_confirm)
{
	if (!t)
		return false;
	if (!isfinite(engage_hz) || !isfinite(disengage_hz) ||
	    engage_hz < disengage_hz || disengage_hz <= 0.0f)
		return false;
	if (!isfinite(engage_err_rad) || !isfinite(disengage_err_rad) ||
	    engage_err_rad < 0.0f || disengage_err_rad < engage_err_rad)
		return false;
	if (!isfinite(speed_err_rad_s) || speed_err_rad_s < 0.0f)
		return false;
	if (engage_confirm < 1U || disengage_confirm < 1U)
		return false;

	t->engage_hz = engage_hz;
	t->disengage_hz = disengage_hz;
	t->engage_err_rad = engage_err_rad;
	t->disengage_err_rad = disengage_err_rad;
	t->speed_err_rad_s = speed_err_rad_s;
	t->engage_confirm = engage_confirm;
	t->disengage_confirm = disengage_confirm;

	t->source = NFO_SRC_ENCODER;
	t->engage_count = 0U;
	t->disengage_count = 0U;
	t->initialized = true;
	t->engage_events = 0U;
	t->fallback_events = 0U;
	t->last_phase_error = 0.0f;
	return true;
}

nfo_angle_source_t nfo_takeover_step(nfo_takeover_t *t, bool observer_valid,
				     float phase_error, float nfo_phase_vel,
				     float encoder_phase_vel)
{
	if (!t || !t->initialized || !isfinite(phase_error) ||
	    !isfinite(nfo_phase_vel) || !isfinite(encoder_phase_vel)) {
		/* 输入异常: 故障安全, 直接回退编码器并清零计数。 */
		if (t) {
			t->source = NFO_SRC_ENCODER;
			t->engage_count = 0U;
			t->disengage_count = 0U;
		}
		return NFO_SRC_ENCODER;
	}

	float error = wrap_error(phase_error);
	float abs_error = fabsf(error);
	float abs_nfo_vel = fabsf(nfo_phase_vel);
	float speed_diff = fabsf(nfo_phase_vel - encoder_phase_vel);
	float engage_speed = NFO_TWO_PI * t->engage_hz;
	float disengage_speed = NFO_TWO_PI * t->disengage_hz;

	t->last_phase_error = error;

	if (t->source == NFO_SRC_ENCODER) {
		/* 接管判据: 观测器有效 + 速度达标 + 角差达标 + 速度一致。 */
		bool candidate = observer_valid &&
			abs_nfo_vel >= engage_speed &&
			abs_error <= t->engage_err_rad &&
			speed_diff <= t->speed_err_rad_s;
		if (candidate) {
			t->disengage_count = 0U;
			if (t->engage_count < t->engage_confirm)
				t->engage_count++;
			if (t->engage_count >= t->engage_confirm) {
				t->source = NFO_SRC_NFO;
				t->engage_events++;
			}
		} else {
			t->engage_count = 0U;
		}
	} else {
		/* 失锁判据: 观测器失效 / 速度过低 / 角差过大 / 速度不一致。 */
		bool lost = !observer_valid ||
			abs_nfo_vel < disengage_speed ||
			abs_error > t->disengage_err_rad ||
			speed_diff > t->speed_err_rad_s;
		if (lost) {
			t->engage_count = 0U;
			if (t->disengage_count < t->disengage_confirm)
				t->disengage_count++;
			if (t->disengage_count >= t->disengage_confirm) {
				t->source = NFO_SRC_ENCODER;
				t->fallback_events++;
			}
		} else {
			t->disengage_count = 0U;
		}
	}

	return t->source;
}

void nfo_takeover_reset(nfo_takeover_t *t)
{
	if (!t)
		return;

	/* 保留配置字段, 其余运行时状态与计数器清零。 */
	float engage_hz = t->engage_hz;
	float disengage_hz = t->disengage_hz;
	float engage_err = t->engage_err_rad;
	float disengage_err = t->disengage_err_rad;
	float speed_err = t->speed_err_rad_s;
	uint32_t engage_confirm = t->engage_confirm;
	uint32_t disengage_confirm = t->disengage_confirm;
	bool initialized = t->initialized;

	memset(t, 0, sizeof(*t));
	t->engage_hz = engage_hz;
	t->disengage_hz = disengage_hz;
	t->engage_err_rad = engage_err;
	t->disengage_err_rad = disengage_err;
	t->speed_err_rad_s = speed_err;
	t->engage_confirm = engage_confirm;
	t->disengage_confirm = disengage_confirm;
	t->initialized = initialized;
}
