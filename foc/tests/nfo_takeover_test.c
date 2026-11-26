#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "nfo_takeover.h"

#define TWO_PI 6.283185307179586f

/* 测试参数: engage=12Hz, disengage=10Hz, 角差 0.20/0.30 rad,
 * 速度差 2Hz, 去抖 5/3 拍。 */
#define GOOD_VEL 100.0f      /* 高于 12Hz 门限 (≈75.4 rad/s) */
#define HYSTERESIS_VEL 70.0f /* 10Hz(62.8) 与 12Hz(75.4) 之间 */
#define LOW_VEL 55.0f        /* 低于 10Hz 门限 */

static nfo_takeover_t make(void)
{
	nfo_takeover_t t;

	assert(nfo_takeover_init(&t, 12.0f, 10.0f, 0.20f, 0.30f,
				 TWO_PI * 2.0f, 5U, 3U));
	return t;
}

static void run(nfo_takeover_t *t, bool valid, float error, float nfo_vel,
		float enc_vel, unsigned int count)
{
	for (unsigned int i = 0U; i < count; ++i)
		nfo_takeover_step(t, valid, error, nfo_vel, enc_vel);
}

static void check_init_validation(void)
{
	nfo_takeover_t t;

	assert(!nfo_takeover_init(NULL, 12.0f, 10.0f, 0.2f, 0.3f,
				  TWO_PI, 5U, 3U));
	/* 合法参数应初始化成功, 且起始为编码器源 */
	assert(nfo_takeover_init(&t, 12.0f, 10.0f, 0.2f, 0.3f,
				 TWO_PI, 5U, 3U));
	assert(t.initialized);
	assert(t.source == NFO_SRC_ENCODER);
	/* engage_hz < disengage_hz */
	assert(!nfo_takeover_init(&t, 9.0f, 10.0f, 0.2f, 0.3f,
				  TWO_PI, 5U, 3U));
	/* disengage_hz <= 0 */
	assert(!nfo_takeover_init(&t, 12.0f, 0.0f, 0.2f, 0.3f,
				  TWO_PI, 5U, 3U));
	/* disengage_err < engage_err */
	assert(!nfo_takeover_init(&t, 12.0f, 10.0f, 0.3f, 0.2f,
				  TWO_PI, 5U, 3U));
	/* 负角差门限 */
	assert(!nfo_takeover_init(&t, 12.0f, 10.0f, -0.1f, 0.3f,
				  TWO_PI, 5U, 3U));
	/* 负速度差门限 */
	assert(!nfo_takeover_init(&t, 12.0f, 10.0f, 0.2f, 0.3f,
				 -1.0f, 5U, 3U));
	/* 零确认样本数 */
	assert(!nfo_takeover_init(&t, 12.0f, 10.0f, 0.2f, 0.3f,
				  TWO_PI, 0U, 3U));
	assert(!nfo_takeover_init(&t, 12.0f, 10.0f, 0.2f, 0.3f,
				  TWO_PI, 5U, 0U));
	/* NaN 参数 */
	assert(!nfo_takeover_init(&t, NAN, 10.0f, 0.2f, 0.3f,
				  TWO_PI, 5U, 3U));
}

static void check_no_takeover_when_invalid(void)
{
	nfo_takeover_t t = make();

	/* 观测器无效: 永不接管 */
	run(&t, false, 0.0f, GOOD_VEL, GOOD_VEL, 100U);
	assert(t.source == NFO_SRC_ENCODER);
	assert(t.engage_events == 0U);
	assert(t.fallback_events == 0U);
}

static void check_no_takeover_at_low_speed(void)
{
	nfo_takeover_t t = make();

	/* 速度在迟滞带内 (10~12Hz): 未接管 */
	run(&t, true, 0.0f, HYSTERESIS_VEL, HYSTERESIS_VEL, 100U);
	assert(t.source == NFO_SRC_ENCODER);
}

static void check_no_takeover_on_angle_error(void)
{
	nfo_takeover_t t = make();

	/* 角差 0.25 rad > 接管门限 0.20 */
	run(&t, true, 0.25f, GOOD_VEL, GOOD_VEL, 100U);
	assert(t.source == NFO_SRC_ENCODER);
}

static void check_no_takeover_on_speed_mismatch(void)
{
	nfo_takeover_t t = make();

	/* 速度差 20 rad/s > 12.57 门限 */
	run(&t, true, 0.0f, GOOD_VEL, GOOD_VEL - 20.0f, 100U);
	assert(t.source == NFO_SRC_ENCODER);
}

static void check_takeover_after_confirm(void)
{
	nfo_takeover_t t = make();

	run(&t, true, 0.0f, GOOD_VEL, GOOD_VEL, 5U);
	assert(t.source == NFO_SRC_NFO);
	assert(t.engage_events == 1U);
	assert(t.fallback_events == 0U);
}

static void check_no_premature_takeover(void)
{
	nfo_takeover_t t = make();

	run(&t, true, 0.0f, GOOD_VEL, GOOD_VEL, 4U);
	assert(t.source == NFO_SRC_ENCODER);
	assert(t.engage_events == 0U);
}

static void check_engage_count_resets_on_bad_sample(void)
{
	nfo_takeover_t t = make();

	/* 4 拍达标后 1 拍失败, 计数应清零, 再 4 拍达标仍不接管 */
	run(&t, true, 0.0f, GOOD_VEL, GOOD_VEL, 4U);
	run(&t, true, 0.25f, GOOD_VEL, GOOD_VEL, 1U);
	run(&t, true, 0.0f, GOOD_VEL, GOOD_VEL, 4U);
	assert(t.source == NFO_SRC_ENCODER);
}

static nfo_takeover_t engaged(void)
{
	nfo_takeover_t t = make();

	run(&t, true, 0.0f, GOOD_VEL, GOOD_VEL, 5U);
	assert(t.source == NFO_SRC_NFO);
	return t;
}

static void check_fallback_on_observer_invalid(void)
{
	nfo_takeover_t t = engaged();

	run(&t, false, 0.0f, GOOD_VEL, GOOD_VEL, 3U);
	assert(t.source == NFO_SRC_ENCODER);
	assert(t.fallback_events == 1U);
}

static void check_fallback_on_angle_error(void)
{
	nfo_takeover_t t = engaged();

	/* 角差 0.40 rad > 失锁门限 0.30 */
	run(&t, true, 0.40f, GOOD_VEL, GOOD_VEL, 3U);
	assert(t.source == NFO_SRC_ENCODER);
	assert(t.fallback_events == 1U);
}

static void check_fallback_on_low_speed(void)
{
	nfo_takeover_t t = engaged();

	run(&t, true, 0.0f, LOW_VEL, LOW_VEL, 3U);
	assert(t.source == NFO_SRC_ENCODER);
	assert(t.fallback_events == 1U);
}

static void check_fallback_on_speed_mismatch(void)
{
	nfo_takeover_t t = engaged();

	run(&t, true, 0.0f, GOOD_VEL, GOOD_VEL - 20.0f, 3U);
	assert(t.source == NFO_SRC_ENCODER);
	assert(t.fallback_events == 1U);
}

static void check_single_glitch_does_not_fallback(void)
{
	nfo_takeover_t t = engaged();

	/* 1 拍失锁 (< 3 拍确认): 不应回退 */
	nfo_takeover_step(&t, false, 0.0f, GOOD_VEL, GOOD_VEL);
	assert(t.source == NFO_SRC_NFO);
	/* 恢复后继续保持 */
	nfo_takeover_step(&t, true, 0.0f, GOOD_VEL, GOOD_VEL);
	assert(t.source == NFO_SRC_NFO);
	assert(t.fallback_events == 0U);
}

static void check_hysteresis_band_stays_engaged(void)
{
	nfo_takeover_t t = engaged();

	/* 速度 70 rad/s 在迟滞带内 (>10Hz), 不应触发失锁 */
	run(&t, true, 0.0f, HYSTERESIS_VEL, HYSTERESIS_VEL, 100U);
	assert(t.source == NFO_SRC_NFO);
	assert(t.fallback_events == 0U);
}

static void check_reverse_direction(void)
{
	nfo_takeover_t t = make();

	/* 反向 (-100 rad/s) 应与正向对称 */
	run(&t, true, 0.0f, -GOOD_VEL, -GOOD_VEL, 5U);
	assert(t.source == NFO_SRC_NFO);
	assert(t.engage_events == 1U);

	/* 反向低速 (< 10Hz 幅值) 应回退 */
	run(&t, true, 0.0f, -LOW_VEL, -LOW_VEL, 3U);
	assert(t.source == NFO_SRC_ENCODER);
	assert(t.fallback_events == 1U);
}

static void check_phase_error_wrap(void)
{
	nfo_takeover_t t = make();

	/* 6.0 rad 卷绕到约 -0.283 rad (|.|>0.20), 不应接管 */
	run(&t, true, 6.0f, GOOD_VEL, GOOD_VEL, 100U);
	assert(t.source == NFO_SRC_ENCODER);

	/* 2*pi - 0.05 卷绕到 -0.05 rad, 应接管 */
	nfo_takeover_t t2 = make();
	run(&t2, true, TWO_PI - 0.05f, GOOD_VEL, GOOD_VEL, 5U);
	assert(t2.source == NFO_SRC_NFO);
}

static void check_invalid_input_falls_back(void)
{
	nfo_takeover_t t = engaged();

	/* NaN 角差: 故障安全回退 */
	nfo_takeover_step(&t, true, NAN, GOOD_VEL, GOOD_VEL);
	assert(t.source == NFO_SRC_ENCODER);

	/* NaN 速度: 同样回退 */
	nfo_takeover_t t2 = engaged();
	nfo_takeover_step(&t2, true, 0.0f, NAN, GOOD_VEL);
	assert(t2.source == NFO_SRC_ENCODER);
}

static void check_reset_preserves_config(void)
{
	nfo_takeover_t t = engaged();

	nfo_takeover_reset(&t);
	assert(t.source == NFO_SRC_ENCODER);
	assert(t.engage_events == 0U);
	assert(t.fallback_events == 0U);
	assert(t.initialized);
	/* 配置保留 */
	assert(t.engage_hz == 12.0f);
	assert(t.disengage_hz == 10.0f);
	assert(t.engage_err_rad == 0.20f);
	assert(t.disengage_err_rad == 0.30f);
	assert(t.engage_confirm == 5U);
	assert(t.disengage_confirm == 3U);

	/* 复位后可再次接管 */
	run(&t, true, 0.0f, GOOD_VEL, GOOD_VEL, 5U);
	assert(t.source == NFO_SRC_NFO);
}

static void check_uninitialized_step(void)
{
	nfo_takeover_t t = {0};

	assert(nfo_takeover_step(&t, true, 0.0f, GOOD_VEL, GOOD_VEL) ==
	       NFO_SRC_ENCODER);
	assert(nfo_takeover_step(NULL, true, 0.0f, GOOD_VEL, GOOD_VEL) ==
	       NFO_SRC_ENCODER);
}

int main(void)
{
	setvbuf(stdout, NULL, _IONBF, 0);
	check_init_validation();
	check_no_takeover_when_invalid();
	check_no_takeover_at_low_speed();
	check_no_takeover_on_angle_error();
	check_no_takeover_on_speed_mismatch();
	check_takeover_after_confirm();
	check_no_premature_takeover();
	check_engage_count_resets_on_bad_sample();
	check_fallback_on_observer_invalid();
	check_fallback_on_angle_error();
	check_fallback_on_low_speed();
	check_fallback_on_speed_mismatch();
	check_single_glitch_does_not_fallback();
	check_hysteresis_band_stays_engaged();
	check_reverse_direction();
	check_phase_error_wrap();
	check_invalid_input_falls_back();
	check_reset_preserves_config();
	check_uninitialized_step();
	printf("nfo_takeover_test: all checks passed\n");
	return 0;
}
