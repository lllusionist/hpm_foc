/* 无感启动状态机契约测试 (宿主机 gcc).
 * 编译: gcc -std=c11 -O2 -Wall -Wextra -Werror -I../core/outer/inc \
 *            sensorless_test.c ../core/outer/src/sensorless.c \
 *            ../core/outer/src/nfo.c -lm
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "nfo.h"
#include "sensorless.h"

#define DT (1.0f / 20000.0f)
#define PI_F 3.14159265358979f

static int near(float a, float b)
{
	return fabsf(a - b) < 1e-5f;
}

static float wrap2pi(float p)
{
	while (p >= SL_TWO_PI)
		p -= SL_TWO_PI;
	while (p < 0.0f)
		p += SL_TWO_PI;
	return p;
}

static sl_t make_default(void)
{
	sl_t sl;
	sl_cfg_t cfg;

	sl_default_config(&cfg);
	assert(sl_init(&sl, &cfg));
	return sl;
}

/* 推进到 HANDOVER 状态 (最多 20 万拍, 正常约 60k). */
static void drive_to_handover(sl_t *sl)
{
	uint32_t guard = 0;

	while ((sl->state == SL_ALIGN) || (sl->state == SL_IF_RAMP)) {
		sl_step(sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
		if (++guard > 400000U)
			break;
	}
}

/* 直接跑到 NFO 接管完成. */
static void enter_nfo(sl_t *sl)
{
	uint32_t n;

	assert(sl_start(sl));
	drive_to_handover(sl);
	for (n = 0; n < sl->cfg.handover_hold + 10U; n++) {
		sl_step(sl, DT, SL_NFO_CONFIRMED, sl->angle + 0.02f,
			SL_TWO_PI * 80.0f);
		if (sl->state == SL_NFO)
			break;
	}
	assert(sl->state == SL_NFO);
	assert(sl->lost_cnt == 0U);
}

static void test_param_validation(void)
{
	sl_t sl;
	sl_cfg_t cfg;

	sl_default_config(&cfg);
	assert(!sl_init(NULL, &cfg));
	assert(!sl_init(&sl, NULL));

#define REJECT(mutate)               \
	do {                         \
		sl_cfg_t bad = cfg;  \
		mutate;              \
		assert(!sl_init(&sl, &bad)); \
	} while (0)

	REJECT(bad.align_current_a = 0.0f);
	REJECT(bad.align_time_s = 0.0f);
	REJECT(bad.if_current_a = 0.0f);
	REJECT(bad.if_start_hz = 0.0f);
	REJECT(bad.if_ramp_hz_per_s = 0.0f);
	REJECT(bad.handover_hz = bad.if_start_hz);
	REJECT(bad.handover_hz = bad.if_start_hz * 0.5f);
	REJECT(bad.handover_vel_tol = 0.0f);
	REJECT(bad.handover_hold = 0U);
	REJECT(bad.handover_tries = 0U);
	REJECT(bad.if_timeout_ticks = 0U);
	REJECT(bad.nfo_lost_hold = 0U);
	REJECT(bad.id_blend_ticks = 0U);
	REJECT(bad.handover_current_a = 0.0f);
	REJECT(bad.handover_current_a = -1.0f);
	REJECT(bad.handover_current_a = bad.if_current_a * 1.5f);
	REJECT(bad.handover_taper_hz = -1.0f);
	REJECT(bad.handover_taper_hz = bad.handover_hz);
	REJECT(bad.align_current_a = NAN);
#undef REJECT

	assert(sl_init(&sl, &cfg));
	assert(sl.state == SL_IDLE);
	assert(!sl_active(&sl));
	assert(!sl_override_idq(&sl));
}

static void test_start_only_from_idle(void)
{
	sl_t sl = make_default();

	assert(sl_start(&sl));
	assert(sl.state == SL_ALIGN);
	assert(!sl_start(&sl)); /* 已在运行, 不可重复启动 */
	assert(sl_active(&sl));
	assert(sl_override_idq(&sl));
	assert(near(sl_id_cmd(&sl), sl.cfg.align_current_a));
	assert(near(sl_iq_cmd(&sl), 0.0f));

	sl_abort(&sl);
	assert(sl.state == SL_IDLE);
	assert(sl_start(&sl));
}

static void test_align_holds_angle(void)
{
	sl_t sl = make_default();
	uint32_t n, half, guard = 0;

	assert(sl_start(&sl));
	half = (uint32_t)(0.5f * sl.cfg.align_time_s / DT);

	/* 预定位前半段: 角度锁死为 0, 电角速度为 0. */
	for (n = 0; n < half; n++) {
		sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
		assert(sl.state == SL_ALIGN);
		assert(near(sl.angle, 0.0f));
		assert(near(sl.elec_vel, 0.0f));
	}

	/* 跑完剩余预定位时间后进入 I-f, 起始频率正确. */
	while ((sl.state == SL_ALIGN) && (guard++ < 40000U))
		sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
	assert(sl.state == SL_IF_RAMP);
	assert(near(sl.if_hz, sl.cfg.if_start_hz));
	assert(near(sl.elec_vel, SL_TWO_PI * sl.cfg.if_start_hz));
	assert(near(sl_id_cmd(&sl), 0.0f));
	assert(near(sl_iq_cmd(&sl), sl.cfg.if_current_a));
}

static void test_align_time_edges(void)
{
	sl_t sl = make_default();
	uint32_t steps = 0;
	uint32_t need;

	assert(sl_start(&sl));
	need = (uint32_t)(sl.cfg.align_time_s / DT + 0.5f);

	while ((sl.state == SL_ALIGN) && (steps < 40000U)) {
		sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
		steps++;
	}
	assert(sl.state == SL_IF_RAMP);
	/* 浮点累加有误差, 允许几拍偏差 */
	assert(steps + 3U >= need);
	assert(steps <= need + 3U);
}

static void test_if_ramp_frequency_and_angle(void)
{
	sl_t sl = make_default();
	uint32_t n;
	float elapsed_hz;

	assert(sl_start(&sl));
	/* 先越过预定位 */
	for (n = 0; n < 40000U; n++) {
		sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
		if (sl.state == SL_IF_RAMP)
			break;
	}
	assert(sl.state == SL_IF_RAMP);

	elapsed_hz = sl.if_hz;
	for (n = 0; n < 2000U; n++) {
		sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
		assert(sl.angle >= 0.0f);
		assert(sl.angle < SL_TWO_PI);
		assert(sl.if_hz >= elapsed_hz);
		assert(sl.state == SL_IF_RAMP || sl.state == SL_HANDOVER);
	}
	/* 0.1 s 应升 ramp*0.1 Hz */
	assert(fabsf((sl.if_hz - sl.cfg.if_start_hz) -
		     sl.cfg.if_ramp_hz_per_s * 0.1f) < 0.2f);
	assert(near(sl.elec_vel, SL_TWO_PI * sl.if_hz));
}

static void test_handover_reaches_nfo(void)
{
	sl_t sl = make_default();
	uint32_t n;

	assert(sl_start_if(&sl, false));
	drive_to_handover(&sl);
	assert(sl.state == SL_HANDOVER);
	assert(sl_override_idq(&sl));
	assert(near(sl.if_hz, sl.cfg.handover_hz));

	/* NFO 角紧贴 I-f 角, 连续满足 hold 拍后接管. */
	for (n = 0; n < sl.cfg.handover_hold + 10U; n++) {
		float nfo_phase = sl.angle + 0.05f;
		float nfo_vel = SL_TWO_PI * sl.cfg.handover_hz;

		sl_step(&sl, DT, SL_NFO_CONFIRMED, nfo_phase, nfo_vel);
		if (sl.state == SL_NFO)
			break;
	}
	assert(sl.state == SL_NFO);
	assert(!sl_override_idq(&sl)); /* NFO 阶段交给速度环 */
	assert(sl_active(&sl));
}

static void test_reverse_if_ramp_and_handover(void)
{
	sl_t sl = make_default();
	uint32_t n;
	float vel;
	float initial_angle;

	assert(sl_start_if(&sl, true));
	assert(sl.state == SL_ALIGN);
	assert(!sl_start_if(&sl, false));
	for (n = 0; n < 40000U && sl.state == SL_ALIGN; n++)
		sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
	assert(sl.state == SL_IF_RAMP);
	assert(near(sl_iq_cmd(&sl), -sl.cfg.if_current_a));
	initial_angle = sl.angle;
	sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
	assert(sl.elec_vel < 0.0f);
	assert(near(sl.angle, wrap2pi(initial_angle + sl.elec_vel * DT)));

	drive_to_handover(&sl);
	assert(sl.state == SL_HANDOVER);
	assert(near(sl_iq_cmd(&sl), -sl.cfg.if_current_a));
	vel = sl.elec_vel;
	assert(near(vel, -SL_TWO_PI * sl.cfg.handover_hz));
	/* 反向观测速度即使落在容差内也不能接管。 */
	sl.cfg.handover_vel_tol = -3.0f * vel;
	for (n = 0; n < sl.cfg.handover_hold; n++)
		sl_step(&sl, DT, SL_NFO_CONFIRMED, sl.angle + 0.05f, -vel);
	assert(sl.state == SL_HANDOVER && sl.hold_cnt == 0U);

	for (n = 0; n < sl.cfg.handover_hold; n++)
		sl_step(&sl, DT, SL_NFO_CONFIRMED, sl.angle + 0.05f, vel);
	assert(sl.state == SL_NFO && near(sl.elec_vel, vel));
	assert(near(sl.id_base,
		    -sl.cfg.if_current_a * sinf(sl.blend_off)));
}

static void test_nfo_tracks_phase_and_velocity(void)
{
	sl_t sl = make_default();
	uint32_t n;

	enter_nfo(&sl);

	/* 接管后参考系在 id_blend_ticks 内从 I-f 帧平滑过渡到 NFO 帧,
	 * 过渡结束后应完全跟随 NFO 角与角速度。 */
	for (n = 0; n < sl.cfg.id_blend_ticks + 10U; n++)
		sl_step(&sl, DT, SL_NFO_CONFIRMED, 1.234f, 500.0f);
	assert(near(sl.angle, wrap2pi(1.234f)));
	assert(near(sl.elec_vel, 500.0f));
}

static void test_handover_angle_jumps_immediately(void)
{
	sl_t sl;
	sl_cfg_t cfg;
	uint32_t n;

	/* 显式要求"立即跳帧"(调用者负责旋转 PI 积分) */
	sl_default_config(&cfg);
	cfg.angle_blend_ticks = 0U;
	assert(sl_init(&sl, &cfg));
	assert(sl_start(&sl));
	drive_to_handover(&sl);
	for (n = 0; n < sl.cfg.handover_hold + 10U; n++) {
		sl_step(&sl, DT, SL_NFO_CONFIRMED, 2.0f, SL_TWO_PI * 80.0f);
		if (sl.state == SL_NFO)
			break;
	}
	assert(sl.state == SL_NFO);
	assert(near(sl.angle, wrap2pi(2.0f)));
	assert(sl.cfg.angle_blend_ticks == 0U);
}

/* 默认配置必须启用平滑旋转: 一步跳变会在单拍上让电压矢量错位 90°,
 * 实测直接触发 12A 相过流。 */
static void test_default_uses_angle_blend(void)
{
	sl_t sl = make_default();

	assert(sl.cfg.angle_blend_ticks > 0U);
	assert(sl.cfg.angle_blend_ticks <= 4000U);
	(void)sl;
}

static void test_handover_angle_blend_when_configured(void)
{
	sl_t sl;
	sl_cfg_t cfg;
	uint32_t n;
	float before, jump;

	sl_default_config(&cfg);
	cfg.angle_blend_ticks = 4000U; /* 显式启用平滑过渡 (对照用) */
	assert(sl_init(&sl, &cfg));
	assert(sl_start(&sl));
	drive_to_handover(&sl);
	for (n = 0; n < cfg.handover_hold + 10U; n++) {
		sl_step(&sl, DT, SL_NFO_CONFIRMED, 2.0f, SL_TWO_PI * 80.0f);
		if (sl.state == SL_NFO)
			break;
	}
	assert(sl.state == SL_NFO);

	/* 过渡期间单拍只能走一点点, 不能跳到 NFO 角 */
	before = sl.angle;
	sl_step(&sl, DT, SL_NFO_CONFIRMED, 2.0f, SL_TWO_PI * 80.0f);
	jump = sl.angle - before;
	if (jump > PI_F)
		jump -= SL_TWO_PI;
	if (jump < -PI_F)
		jump += SL_TWO_PI;
	assert(fabsf(jump) < 0.06f);
}

static void test_handover_rejects_speed_mismatch(void)
{
	sl_t sl;
	sl_cfg_t cfg;
	uint32_t n;

	sl_default_config(&cfg);
	cfg.handover_tries = 2U; /* 缩短测试时长 */
	assert(sl_init(&sl, &cfg));
	assert(sl_start(&sl));
	drive_to_handover(&sl);

	/* 角度看起来正常, 但 NFO 转速与 I-f 强制转速差 200 rad/s:
	 * 说明观测器没锁到转子上, 必须拒绝接管。 */
	for (n = 0; n < 60000U; n++) {
		sl_step(&sl, DT, SL_NFO_CONFIRMED, sl.angle + 0.02f,
			SL_TWO_PI * 80.0f + 200.0f);
		if (sl.state == SL_FAILED)
			break;
	}
	assert(sl.state == SL_FAILED);
	assert(sl.status == SL_ERR_NO_LOCK);
	assert(!sl_active(&sl));
	assert(!sl_override_idq(&sl));
}

static void test_handover_rejects_big_error(void)
{
	sl_t sl;
	sl_cfg_t cfg;
	uint32_t n;

	sl_default_config(&cfg);
	cfg.handover_tries = 2U;
	assert(sl_init(&sl, &cfg));
	assert(sl_start(&sl));
	drive_to_handover(&sl);

	/* 角度偏 1 rad 但转速一致: 按新判据应当允许接管
	 * (I-f 阶段转子与强制角本就相差约 90°, 不能按角度拒绝)。 */
	for (n = 0; n < sl.cfg.handover_hold + 10U; n++) {
		sl_step(&sl, DT, SL_NFO_CONFIRMED, sl.angle + 1.0f,
			SL_TWO_PI * 80.0f);
		if (sl.state == SL_NFO)
			break;
	}
	assert(sl.state == SL_NFO);
	assert(sl.angle_err > 0.5f);
}

static void test_handover_requires_valid(void)
{
	sl_t sl;
	sl_cfg_t cfg;
	uint32_t n;

	sl_default_config(&cfg);
	cfg.handover_tries = 2U;
	assert(sl_init(&sl, &cfg));
	assert(sl_start(&sl));
	drive_to_handover(&sl);

	/* 角差很小但 valid=0, 不应接管. */
	for (n = 0; n < 60000U; n++) {
		sl_step(&sl, DT, SL_NFO_INVALID, sl.angle, SL_TWO_PI * 80.0f);
		if (sl.state == SL_FAILED)
			break;
	}
	assert(sl.state == SL_FAILED);
	assert(sl.status == SL_ERR_NO_LOCK);
}

static void test_nfo_loss_debounced(void)
{
	sl_t sl = make_default();
	uint32_t n;
	float angle_before;

	enter_nfo(&sl);

	/* 单拍失效不跳闸, 角度按上一拍电角速度惯性外推 */
	angle_before = sl.angle;
	sl_step(&sl, DT, SL_NFO_INVALID, NAN, NAN);
	assert(sl.state == SL_NFO);
	assert(sl.lost_cnt == 1U);
	assert(!near(sl.angle, angle_before));

	/* 立刻恢复则清零计数 */
	sl_step(&sl, DT, SL_NFO_CONFIRMED, 0.5f, 400.0f);
	assert(sl.state == SL_NFO);
	assert(sl.lost_cnt == 0U);

	/* 连续失效达到门限才判失锁 */
	for (n = 0; n < sl.cfg.nfo_lost_hold; n++)
		sl_step(&sl, DT, SL_NFO_INVALID, NAN, NAN);
	assert(sl.state == SL_ABORTED);
	assert(sl.status == SL_ERR_NFO_LOST);
	assert(!sl_active(&sl));

	/* 失效后必须由上层失能并 abort, 状态不可自行恢复 */
	sl_step(&sl, DT, SL_NFO_CONFIRMED, 0.5f, 100.0f);
	assert(sl.state == SL_ABORTED);
	sl_abort(&sl);
	assert(sl.state == SL_IDLE);
}

static void test_if_timeout(void)
{
	sl_t sl;
	sl_cfg_t cfg;
	uint32_t n;

	sl_default_config(&cfg);
	cfg.if_ramp_hz_per_s = 0.5f;	/* 极慢升频, 永远到不了接管 */
	cfg.if_timeout_ticks = 4000U;	/* 0.2 s 后超时 */
	assert(sl_init(&sl, &cfg));
	assert(sl_start(&sl));

	for (n = 0; n < 20000U; n++) {
		sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
		if (sl.state == SL_FAILED)
			break;
	}
	assert(sl.state == SL_FAILED);
	assert(sl.status == SL_ERR_TIMEOUT);
}

static void test_abort_clears_runtime(void)
{
	sl_t sl = make_default();

	enter_nfo(&sl);

	sl_abort(&sl);
	assert(sl.state == SL_IDLE);
	assert(near(sl.angle, 0.0f));
	assert(near(sl.elec_vel, 0.0f));
	assert(near(sl.if_hz, 0.0f));
	assert(sl.ticks == 0U);
	/* 配置必须保留 */
	assert(near(sl.cfg.handover_hz, 80.0f));
	assert(sl_start(&sl));
}

static void test_id_blend_decays(void)
{
	sl_t sl = make_default();
	uint32_t n;

	enter_nfo(&sl);
	assert(near(sl_id_blend(&sl), 1.0f));

	for (n = 0; n < sl.cfg.angle_blend_ticks; n++)
		sl_step(&sl, DT, SL_NFO_CONFIRMED, 0.5f, SL_TWO_PI * 80.0f);
	assert(near(sl_id_blend(&sl), 1.0f));

	for (n = 0; n < sl.cfg.id_blend_ticks / 2U; n++)
		sl_step(&sl, DT, SL_NFO_CONFIRMED, 0.5f, SL_TWO_PI * 80.0f);
	assert(sl_id_blend(&sl) > 0.4f);
	assert(sl_id_blend(&sl) < 0.6f);

	for (n = 0; n < sl.cfg.id_blend_ticks; n++)
		sl_step(&sl, DT, SL_NFO_CONFIRMED, 0.5f, SL_TWO_PI * 80.0f);
	assert(near(sl_id_blend(&sl), 0.0f));
	assert(near(sl_id_blend(NULL), 0.0f));
}

static void test_dt_guard(void)
{
	sl_t sl = make_default();

	assert(sl_start(&sl));
	sl_step(&sl, 0.0f, SL_NFO_INVALID, 0.0f, 0.0f);
	assert(sl.state == SL_ALIGN);
	sl_step(&sl, -1.0f, SL_NFO_INVALID, 0.0f, 0.0f);
	assert(sl.state == SL_ALIGN);
	sl_step(&sl, NAN, SL_NFO_INVALID, 0.0f, 0.0f);
	assert(sl.state == SL_ALIGN);
	sl_step(NULL, DT, SL_NFO_INVALID, 0.0f, 0.0f); /* 不得崩溃 */
}

static void test_idle_outputs_are_safe(void)
{
	sl_t sl = make_default();

	assert(near(sl_id_cmd(&sl), 0.0f));
	assert(near(sl_iq_cmd(&sl), 0.0f));
	assert(sl_id_cmd(NULL) == 0.0f);
	assert(sl_iq_cmd(NULL) == 0.0f);
	assert(!sl_active(NULL));
	assert(!sl_override_idq(NULL));
	sl_abort(NULL); /* 不得崩溃 */
}

/* 接管瞬间必须记录两帧角度差: 调用者要靠它把 PI 积分按 -Δ 旋转.
 * 该值若为 0 (曾经的实现把 angle 先覆盖再相减), 无扰切换退化成空操作,
 * 电压矢量跳变 -> 相电流冲到 9~10A (台架实测过流跳闸)。 */
static void test_handover_records_frame_delta(void)
{
	sl_t sl = make_default();
	uint32_t n;
	float nph = 2.0f;
	float if_angle = 0.0f;
	float delta;

	assert(sl_start(&sl));
	drive_to_handover(&sl);

	for (n = 0; n < sl.cfg.handover_hold + 10U; n++) {
		if_angle = sl.angle; /* 本拍 sl_step 内还会再前进一拍 */
		sl_step(&sl, DT, SL_NFO_CONFIRMED, nph, SL_TWO_PI * 80.0f);
		if (sl.state == SL_NFO)
			break;
	}
	assert(sl.state == SL_NFO);

	/* 接管那一拍的 I-f 帧角 = 上一拍角 + 电角速度*dt */
	if_angle += SL_TWO_PI * 80.0f * DT;
	delta = nph - if_angle;
	while (delta > PI_F)
		delta -= SL_TWO_PI;
	while (delta < -PI_F)
		delta += SL_TWO_PI;

	assert(near(sl.blend_off, delta));
	assert(near(sl.if_angle, wrap2pi(if_angle)));
	assert(fabsf(sl.blend_off) > 0.5f); /* 实测约 88° */

	/* Id 基数 = I·sin(Δ): 物理电流位于 I-f 帧 q 轴, 换帧后落到 d 轴 */
	assert(fabsf(sl.id_base) > 0.5f);
	sl_step(&sl, DT, SL_NFO_CONFIRMED, nph, SL_TWO_PI * 80.0f);
	assert(near(sl.if_angle, wrap2pi(if_angle + SL_TWO_PI * 80.0f * DT)));
}

static void test_handover_retains_start_current(void)
{
	for (int direction = -1; direction <= 1; direction += 2) {
		sl_t sl = make_default();
		sl.cfg.if_current_a = 10.0f;
		assert(sl_start_if(&sl, direction < 0));
		drive_to_handover(&sl);
		for (unsigned i = 0; i < sl.cfg.handover_hold; ++i) {
			assert(sl.state == SL_HANDOVER);
			assert(near(sl_iq_cmd(&sl), direction * 10.0f));
			sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
		}
	}
}

static void test_assist_recovers_startup_only(void)
{
	for (int direction = -1; direction <= 1; direction += 2) {
		sl_t sl = make_default();
		float retained = direction * 2.8f;
		float boost = direction * 3.0f;
		float phase;

		assert(sl_start_direct(&sl));
		assert(!sl_start_assist(&sl, retained, boost, 10.0f));
		sl_step(&sl, sl.cfg.align_time_s, SL_NFO_INVALID, 0, 0);
		sl_step(&sl, SL_DIRECT_START_TIMEOUT_S, SL_NFO_INVALID, 0, 0);
		assert(sl.state == SL_FAILED && sl.status == SL_ERR_NO_LOCK);
		phase = sl.angle;
		assert(sl_start_assist(&sl, retained, boost, 10.0f));
		assert(sl.state == SL_IF_RAMP && sl.status == SL_OK);
		assert(near(sl.angle, phase) && near(sl_iq_cmd(&sl), retained));
		assert(!sl_start_assist(&sl, retained, boost, 10.0f));
		drive_to_handover(&sl);
		assert(near(sl_iq_cmd(&sl), boost));
		assert(sl.elec_vel * direction > 0.0f);

		sl_abort(&sl);
		assert(sl_start_direct(&sl));
		sl.state = SL_ABORTED;
		sl.status = SL_ERR_NFO_LOST;
		assert(!sl_start_assist(&sl, retained, 0.0f, 10.0f));
		assert(sl_start_assist(&sl, retained, boost, 10.0f));
		sl_abort(&sl);
		assert(sl_start_direct(&sl));
		sl_step(&sl, sl.cfg.align_time_s, SL_NFO_INVALID, 0, 0);
		phase = sl.angle;
		for (unsigned i = 0; i < sl.cfg.handover_hold; i++) {
			phase += direction * 180.0f * DT;
			sl_step(&sl, DT, SL_NFO_CONFIRMED, phase,
				direction * 180.0f);
		}
		assert(sl.acquired && !sl.direct_proven);
		for (unsigned i = 0; i < (unsigned)(SL_NFO_GRACE_S / DT) + 1;
		     i++) {
			phase += direction * 180.0f * DT;
			sl_step(&sl, DT, SL_NFO_CONFIRMED, phase,
				direction * 180.0f);
		}
		assert(sl.direct_proven);
		sl.state = SL_ABORTED;
		sl.status = SL_ERR_NFO_LOST;
		assert(!sl_start_assist(&sl, retained, boost, 10.0f));
	}
}

static void test_direct_partial_lock_keeps_start_deadline(void)
{
	sl_t sl = make_default();
	const float speed = 180.0f;
	float phase;

	assert(sl_start_direct(&sl));
	sl_step(&sl, sl.cfg.align_time_s, SL_NFO_INVALID, 0, 0);
	phase = sl.angle;
	for (unsigned i = 0; i < sl.cfg.handover_hold; i++) {
		phase += speed * DT;
		sl_step(&sl, DT, SL_NFO_CONFIRMED, phase, speed);
	}
	assert(sl.acquired && !sl.direct_proven);
	while (sl.state == SL_NFO && sl.t_s < SL_DIRECT_START_TIMEOUT_S) {
		phase += speed * DT;
		sl_step(&sl, DT, SL_NFO_INVALID, phase, speed);
		phase += speed * DT;
		sl_step(&sl, DT, SL_NFO_CONFIRMED, phase, speed);
	}
	assert(sl.state == SL_FAILED && sl.status == SL_ERR_NO_LOCK);
}

static void test_direct_grace_tracks_trackable_dip_without_aborting(void)
{
	for (int direction = -1; direction <= 1; direction += 2) {
		sl_t sl = make_default();
		const float fast = direction * 180.0f;
		const float dip = direction * 35.0f;
		float phase;

		sl.cfg.align_time_s = DT;
		assert(sl_start_direct(&sl));
		sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
		phase = sl.angle;
		for (unsigned i = 0; i < sl.cfg.handover_hold; i++) {
			phase += fast * DT;
			sl_step(&sl, DT, SL_NFO_CONFIRMED, phase, fast);
		}
		assert(sl.acquired && !sl.direct_proven);

		for (unsigned i = 0; i < sl.cfg.nfo_lost_hold + 100U; i++) {
			phase += dip * DT;
			sl_step(&sl, DT, SL_NFO_TRACKABLE, phase, dip);
			assert(sl.state == SL_NFO);
			assert(sl.hold_cnt == 0U);
		}
		assert(fabsf(remainderf(sl.angle - phase, SL_TWO_PI)) < 0.01f);
		assert(near(sl.elec_vel, dip));

		for (unsigned i = 0; i < (unsigned)(SL_NFO_GRACE_S / DT) + 1U;
		     i++) {
			phase += fast * DT;
			sl_step(&sl, DT, SL_NFO_CONFIRMED, phase, fast);
		}
		assert(sl.direct_proven);
	}
}

static void test_assist_seeds_if_hz_from_running_direction(void)
{
	sl_t sl = make_default();
	const float seed_hz = 20.0f;

	assert(sl_start_direct(&sl));
	sl_step(&sl, sl.cfg.align_time_s, SL_NFO_INVALID, 0.0f, 0.0f);
	sl.state = SL_ABORTED;
	sl.status = SL_ERR_NFO_LOST;
	sl.elec_vel = SL_TWO_PI * seed_hz;
	assert(sl_start_assist(&sl, 2.5f, 3.0f, 50.0f));
	assert(sl.state == SL_IF_RAMP);
	assert(near(sl.if_hz, seed_hz));
}

/* 显式选择旧降流窗口的调试工具仍可复现对应过程。 */
static void test_handover_current_tapers(void)
{
	sl_t sl = make_default();
	uint32_t n = 0;
	float at_start, at_end;

	sl.cfg.handover_taper_hz = 20.0f;
	assert(sl_start(&sl));
	/* 预定位 + 升频, 直到频率进入降流区 */
	while (sl.state != SL_IF_RAMP || sl.if_hz < sl.cfg.handover_hz -
						  sl.cfg.handover_taper_hz) {
		assert(sl_iq_cmd(&sl) <= sl.cfg.if_current_a + 1e-4f);
		sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
		if (++n > 400000U)
			break;
	}
	assert(sl.state == SL_IF_RAMP);
	at_start = sl_iq_cmd(&sl);
	assert(at_start > 0.9f * sl.cfg.if_current_a);

	/* 继续升到接管频率: 电流应已降到 handover_current_a */
	while (sl.state == SL_IF_RAMP && n++ < 400000U)
		sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
	assert(sl.state == SL_HANDOVER);
	at_end = sl_iq_cmd(&sl);
	assert(near(at_end, sl.cfg.handover_current_a));
	assert(at_end < at_start);
}

static void test_phase_tracks_above_original_step_limit(void)
{
	sl_cfg_t cfg;
	sl_t sl;
	float phase = 0.0f;
	const float speed = SL_TWO_PI * 14.0f * 15.0f;

	sl_default_config(&cfg);
	assert(sl_init(&sl, &cfg));
	sl.state = SL_NFO;
	for (unsigned int i = 0; i < 100U; i++) {
		phase = fmodf(phase + speed * DT, SL_TWO_PI);
		sl_step(&sl, DT, SL_NFO_CONFIRMED, phase, speed);
	}
	assert(fabsf(remainderf(phase - sl.angle, SL_TWO_PI)) < 0.01f);
}

static void test_locked_nfo_phase_tracks_load_deceleration(void)
{
	/* Replay the pre-fault deceleration rate on the 14-pole-pair motor. */
	const float deceleration = SL_TWO_PI * 14.0f * 264.0f;

	for (int direction = -1; direction <= 1; direction += 2) {
		sl_t sl = make_default();
		float pll_phase = 0.0f;
		float tracked_phase = 0.0f;
		float pll_speed = direction * SL_TWO_PI * 14.0f * 14.7f;
		float tracked_speed = pll_speed;
		float peak_phase_error = 0.0f;

		sl.state = SL_NFO;
		sl.direct = true;
		sl.acquired = true;
		for (unsigned int i = 0; i < 600U; ++i) {
			pll_speed -= direction * deceleration * DT;
			pll_phase = wrap2pi(pll_phase + pll_speed * DT);
			tracked_phase = sl_track_nfo_phase(tracked_phase,
				&tracked_speed, pll_phase, pll_speed, DT);
			sl_step(&sl, DT, SL_NFO_CONFIRMED, tracked_phase,
				tracked_speed);
			float error = fabsf(remainderf(pll_phase - sl.angle,
				SL_TWO_PI));

			peak_phase_error = fmaxf(peak_phase_error, error);
		}
		assert(sl.state == SL_NFO);
		assert(peak_phase_error < 0.20f);
	}
}

static void test_locked_nfo_phase_rejects_single_sample_spike(void)
{
	float tracked_speed = 500.0f;
	float phase = sl_track_nfo_phase(0.0f, &tracked_speed,
					2.0f, 1500.0f, DT);

	assert(tracked_speed < 550.0f);
	assert(fabsf(phase - tracked_speed * DT) <= 0.010001f);
}

static void test_direct_start_tracks_both_directions(void)
{
	for (int direction = -1; direction <= 1; direction += 2) {
		sl_cfg_t cfg;
		sl_t sl;
		const float speed = direction * 80.0f;
		float phase;

		sl_default_config(&cfg);
		cfg.align_time_s = 2.0f * DT;
		assert(sl_init(&sl, &cfg));
		assert(sl_start_direct(&sl));
		sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
		assert(sl.state == SL_ALIGN);
		phase = sl.angle;
		sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
		assert(sl.state == SL_NFO);
		assert(sl_id_ref(&sl, 0.0f, 3.0f) == cfg.align_current_a);
		assert(near(sl_id_ref(&sl, direction * 2.4f, 3.0f), 0.6f));
		assert(sl_id_ref(&sl, direction * 3.0f, 3.0f) == 0.0f);
		assert(near(sl_id_ref(&sl, direction, direction * 2.0f), 1.5f));
		assert(sl_id_ref(&sl, direction * 2.0f, direction * 2.0f) ==
		       0.0f);
		assert(near(sl_id_ref(&sl, direction * 2.0f, 6.0f), 1.0f));
		for (int i = 0; i < 100; ++i)
			sl_step(&sl, DT, SL_NFO_INVALID, phase + 1.0f, 0.0f);
		assert(!sl.acquired && sl.angle == phase);
		for (uint32_t i = 0; i < cfg.handover_hold; ++i) {
			phase += speed * DT;
			sl_step(&sl, DT, SL_NFO_CONFIRMED, phase, speed);
		}
		assert(sl.acquired && sl.elec_vel == speed);
		assert(fabsf(remainderf(sl.angle - phase, SL_TWO_PI)) < 0.01f);
	}
}

static void test_direct_start_times_out_without_lock(void)
{
	sl_cfg_t cfg;
	sl_t sl;

	sl_default_config(&cfg);
	cfg.align_time_s = DT;
	assert(sl_init(&sl, &cfg));
	assert(sl_start_direct(&sl));
	sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
	for (uint32_t i = 0; i < (uint32_t)(2.0f / DT); ++i)
		sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
	assert(sl.state == SL_FAILED && sl.status == SL_ERR_NO_LOCK);
}

static void test_direct_start_tracks_speed_before_lock(void)
{
	for (int direction = -1; direction <= 1; direction += 2) {
		sl_t sl = make_default();
		const float speed = direction * 240.0f;
		float phase;

		sl.cfg.align_time_s = DT;
		assert(sl_start_direct(&sl));
		sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
		phase = sl.angle;
		for (uint32_t tick = 1U; tick < sl.cfg.handover_hold; ++tick) {
			phase += speed * DT;
			sl_step(&sl, DT, SL_NFO_CONFIRMED, phase, speed);
		}
		assert(!sl.acquired);
		assert(fabsf(remainderf(sl.angle - phase, SL_TWO_PI)) < 0.01f);
	}
}

static void test_direct_start_tracks_motion_below_lock_speed(void)
{
	for (int direction = -1; direction <= 1; direction += 2) {
		sl_t sl = make_default();
		const float lock_speed = SL_TWO_PI * NFO_PLL_MIN_ELECTRICAL_HZ;
		const float slow_speed = (float)direction * 0.45f * lock_speed;
		const float run_speed = (float)direction * 1.2f * lock_speed;
		float phase;
		float seed;
		uint32_t tick;

		sl.cfg.align_time_s = DT;
		assert(sl_start_direct(&sl));
		sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
		assert(sl.state == SL_NFO);
		seed = phase = sl.angle;
		for (tick = 0U; tick < 2U * sl.cfg.handover_hold; tick++) {
			phase += slow_speed * DT;
			sl_step(&sl, DT, SL_NFO_CONFIRMED, phase, slow_speed);
		}
		assert(!sl.acquired && sl.hold_cnt == 0U);
		assert(fabsf(remainderf(sl.angle - seed, SL_TWO_PI)) > 0.1f);

		for (tick = 0U; tick < sl.cfg.handover_hold; tick++) {
			phase += run_speed * DT;
			sl_step(&sl, DT, SL_NFO_CONFIRMED, phase, run_speed);
		}
		assert(sl.acquired && sl.state == SL_NFO);
	}
}

static void test_direct_start_predicts_through_motion_dropout(void)
{
	for (int direction = -1; direction <= 1; direction += 2) {
		sl_t sl = make_default();
		const float speed = direction * 240.0f;
		const float dt = DT;
		float phase;

		sl.cfg.align_time_s = dt;
		assert(sl_start_direct(&sl));
		sl_step(&sl, dt, SL_NFO_INVALID, 0.0f, 0.0f);
		phase = sl.angle + speed * dt;
		sl_step(&sl, dt, SL_NFO_CONFIRMED, phase, speed);
		for (uint32_t tick = 0; tick < sl.cfg.handover_hold; ++tick)
			sl_step(&sl, dt, SL_NFO_INVALID, phase - 2.0f, -speed);
		float displacement = remainderf(sl.angle - phase, SL_TWO_PI);
		float predicted = speed * dt * (sl.cfg.handover_hold + 1U) *
			0.5f;

		assert(fabsf(displacement - predicted) < 0.01f);
		assert(!sl.acquired && sl.hold_cnt == 0);
		assert(sl.elec_vel == 0.0f);
		phase = sl.angle;
		sl_step(&sl, dt, SL_NFO_INVALID, phase - 2.0f, -speed);
		assert(sl.angle == phase);
	}
}

static void test_direct_start_tracks_without_counting_toward_lock(void)
{
	sl_t sl = make_default();
	const float speed = 240.0f;
	float phase;

	sl.cfg.align_time_s = DT;
	assert(sl_start_direct(&sl));
	sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
	phase = sl.angle;
	for (uint32_t tick = 0; tick < sl.cfg.handover_hold; ++tick) {
		phase += speed * DT;
		sl_step(&sl, DT, SL_NFO_TRACKABLE, phase, speed);
	}
	assert(fabsf(remainderf(sl.angle - phase, SL_TWO_PI)) < 0.01f);
	assert(!sl.acquired && sl.hold_cnt == 0);
}

/* An ideal current loop drives a 14-pole-pair SPMSM. Terminal voltage comes
 * from Lee (1) over each sample interval, with a DC reconstruction error. */
static void test_direct_start_motion_model(float target_iq, bool blocked,
					   double align_error, double load)
{
	const double resistance = 0.023081;
	const double inductance = 5.3011e-6;
	const double flux = 0.00069039;
	const double pole_pairs = 14.0;
	const double inertia = 2.0e-5;
	const double sign = copysign(1.0, target_iq);
	const double voltage_bias_a = -0.022;
	const double voltage_bias_b = sign * 0.070;
	const double min_speed = SL_TWO_PI * NFO_PLL_MIN_ELECTRICAL_HZ;
	double dc_a = blocked ? 0.0 : 0.9 * voltage_bias_a;
	double dc_b = blocked ? 0.0 : 0.9 * voltage_bias_b;
	double seed, rotor_phase, rotor_speed = 0.0, iq = 0.0;
	double previous_ia, previous_ib;
	unsigned int closed_ticks = 0U;
	bool pll_crossed_min_speed = false;
	bool tracked_below_lock_speed = false;
	sl_t sl = make_default();
	nfo_t observer;
	nfo_motion_t motion = { 0 };

	sl.cfg.align_time_s = DT;
	assert(sl_start_direct(&sl));
	sl_step(&sl, DT, SL_NFO_INVALID, 0.0f, 0.0f);
	assert(sl.state == SL_NFO);
	seed = sl.angle;
	rotor_phase = seed + align_error * sign;
	previous_ia = sl.cfg.align_current_a * cos(seed);
	previous_ib = sl.cfg.align_current_a * sin(seed);
	assert(nfo_init(&observer, resistance, inductance, flux, DT, 3500.0f,
		seed, 0.0f, resistance * previous_ia + voltage_bias_a - dc_a,
		resistance * previous_ib + voltage_bias_b - dc_b,
		previous_ia, previous_ib));
	nfo_motion_step(&motion, &observer, sl.cfg.handover_hold / 2U,
		0.0f, 0.0f, previous_ia, previous_ib);

	for (unsigned int i = 0; i < 32000U && sl.state == SL_NFO; ++i) {
		double id;
		double ia, ib, torque, next_phase, va, vb;
		bool flux_usable;
		bool phase_usable;

		iq = sign * fmin(fabs(target_iq), fabs(iq) + 200.0 * DT);
		id = sl_id_ref(&sl, (float)iq, target_iq);
		ia = id * cos(sl.angle) - iq * sin(sl.angle);
		ib = id * sin(sl.angle) + iq * cos(sl.angle);
		torque = 1.5 * pole_pairs * flux *
			(-ia * sin(rotor_phase) + ib * cos(rotor_phase)) -
			0.00001 * rotor_speed;
		if (!blocked && (fabs(rotor_speed) >= 1e-4 ||
				 fabs(torque) > load))
			rotor_speed += pole_pairs * DT / inertia *
				(torque - copysign(load,
					fabs(rotor_speed) < 1e-4 ? torque :
					rotor_speed));
		next_phase = rotor_phase + rotor_speed * DT;
		va = resistance * 0.5 * (ia + previous_ia) +
			inductance * (ia - previous_ia) / DT + voltage_bias_a +
			flux * (cos(next_phase) - cos(rotor_phase)) / DT;
		vb = resistance * 0.5 * (ib + previous_ib) +
			inductance * (ib - previous_ib) / DT + voltage_bias_b +
			flux * (sin(next_phase) - sin(rotor_phase)) / DT;
		if (sl.acquired) {
			dc_a += SL_TWO_PI * DT * (va - resistance * ia - dc_a);
			dc_b += SL_TWO_PI * DT * (vb - resistance * ib - dc_b);
		}
		assert(nfo_step(&observer, va - dc_a, vb - dc_b, ia, ib));
		nfo_motion_step(&motion, &observer, sl.cfg.handover_hold / 2U,
			va, vb, ia, ib);
		flux_usable = observer.flux_magnitude >= 0.5 * flux &&
			      observer.flux_magnitude <= 1.8 * flux;
		phase_usable = flux_usable &&
			       fabsf(observer.phase_vel) >= min_speed;
		if (!sl.acquired) {
			pll_crossed_min_speed |= phase_usable &&
				sign * observer.phase_vel > 0.0;
			phase_usable = flux_usable && motion.confirmed &&
				sign * observer.phase_vel > 0.0;
		}
		sl_nfo_quality_t quality = phase_usable ? SL_NFO_CONFIRMED :
			SL_NFO_INVALID;
		sl_step(&sl, DT, quality, observer.phase,
			observer.phase_vel);
		if (!sl.acquired && phase_usable &&
		    fabsf(observer.phase_vel) < min_speed && sl.angle != seed)
			tracked_below_lock_speed = true;
		rotor_phase = next_phase;
		previous_ia = ia;
		previous_ib = ib;
		if (blocked)
			assert(sl.angle == seed);
		if (sl.acquired && ++closed_ticks >= 800U)
			break;
	}
	assert(pll_crossed_min_speed);
	if (blocked) {
		assert(!sl.acquired);
		assert(sl.state == SL_FAILED && sl.status == SL_ERR_NO_LOCK);
	} else {
		assert(sl.acquired && sl.state == SL_NFO && sl.status == SL_OK);
		assert(sign * rotor_speed >= min_speed);
		if (align_error != 0.0)
			assert(tracked_below_lock_speed);
	}
}

int main(void)
{
	test_direct_start_tracks_both_directions();
	test_direct_start_times_out_without_lock();
	test_direct_start_tracks_speed_before_lock();
	test_direct_start_tracks_motion_below_lock_speed();
	test_direct_start_predicts_through_motion_dropout();
	test_direct_start_tracks_without_counting_toward_lock();
	test_direct_start_motion_model(6.0f, true, 0.0, 0.030);
	test_direct_start_motion_model(-6.0f, true, 0.0, 0.030);
	test_direct_start_motion_model(1.6f, false, 0.0, 0.008);
	test_direct_start_motion_model(-1.6f, false, 0.0, 0.008);
	test_direct_start_motion_model(6.0f, false, 0.0, 0.030);
	test_direct_start_motion_model(-6.0f, false, 0.0, 0.030);
	/* 复现台架 3 A 起转、预定位后约 0.64 rad 的电角误差。 */
	test_direct_start_motion_model(3.0f, false, 0.644, 0.014);
	test_direct_start_motion_model(-3.0f, false, 0.644, 0.014);
	test_direct_start_motion_model(3.0f, true, 0.644, 0.014);
	test_direct_start_motion_model(-3.0f, true, 0.644, 0.014);
	test_phase_tracks_above_original_step_limit();
	test_locked_nfo_phase_tracks_load_deceleration();
	test_locked_nfo_phase_rejects_single_sample_spike();
	test_param_validation();
	test_start_only_from_idle();
	test_align_holds_angle();
	test_align_time_edges();
	test_if_ramp_frequency_and_angle();
	test_handover_reaches_nfo();
	test_reverse_if_ramp_and_handover();
	test_nfo_tracks_phase_and_velocity();
	test_default_uses_angle_blend();
	test_handover_angle_jumps_immediately();
	test_handover_angle_blend_when_configured();
	test_handover_rejects_speed_mismatch();
	test_handover_rejects_big_error();
	test_handover_requires_valid();
	test_nfo_loss_debounced();
	test_if_timeout();
	test_abort_clears_runtime();
	test_id_blend_decays();
	test_handover_records_frame_delta();
	test_handover_retains_start_current();
	test_assist_recovers_startup_only();
	test_direct_partial_lock_keeps_start_deadline();
	test_direct_grace_tracks_trackable_dip_without_aborting();
	test_assist_seeds_if_hz_from_running_direction();
	test_handover_current_tapers();
	test_dt_guard();
	test_idle_outputs_are_safe();
	printf("sensorless: all contract tests passed\n");
	return 0;
}
