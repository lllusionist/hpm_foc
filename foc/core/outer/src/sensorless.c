#include "sensorless.h"
#include "nfo.h"

#include <math.h>
#include <stddef.h>

/* 接管等待窗口，超时后记一次失败尝试。 */
#define SL_HANDOVER_WINDOW_S 0.5f

/* 转速差一阶平滑系数 (20 kHz 下 alpha=0.005 约等于 10 ms 时间常数) */
#define SL_VEL_DIFF_ALPHA 0.005f
#define SL_VEL_DIFF_INVALID 1.0e9f
#define SL_DIRECT_ALIGN_FIRST_END 0.30f
#define SL_DIRECT_ALIGN_BLEND_END 0.55f
/* 静止定位避开相电流恰好过零的两个坐标轴。 */
#define SL_DIRECT_ALIGN_PHASE_RAD (SL_TWO_PI / 24.0f)

static float wrap_2pi(float phase)
{
	while (phase >= SL_TWO_PI)
		phase -= SL_TWO_PI;
	while (phase < 0.0f)
		phase += SL_TWO_PI;
	return phase;
}

/* 折算到 (-pi, pi], 用于比较两个角度. */
static float wrap_pi(float delta)
{
	while (delta > 0.5f * SL_TWO_PI)
		delta -= SL_TWO_PI;
	while (delta < -0.5f * SL_TWO_PI)
		delta += SL_TWO_PI;
	return delta;
}

void sl_default_config(sl_cfg_t *cfg)
{
	if (!cfg)
		return;

	/* 5210: R=39mΩ, L=2.6µH, λ=0.836mWb, 14 对极.
	 *
	 * 电流取值依据 (2026-11-25 台架实测):
	 *  - 3 rps 稳态 Iq 就要 0.72 A, 说明空载阻力约 0.7 A 等效。
	 *    首轮用 1.0 A 强拖, 扣除阻力后几乎没有加速余量 -> 转子跟不上,
	 *    I-f 打滑 (编码器实测 vel 仅 ±0.7 rps, 而 I-f 已到 80 Hz=5.7 rps)。
	 *    因此 I-f 取 3.0 A, 净加速转矩约 3 倍阻力, 远低于 8 A 限幅。
	 *  - 两段静止预定位用 3.0 A，给停在齿槽位置的转子留出力矩余量。
	 *  - 升频 15 Hz/s (电) = 1.07 rps/s, 转子有充足时间跟随。
	 *  - I-f 80 Hz 电频率 = 5.7 rps; 实测该转速 NFO 有效率 92.9%
	 *    (8 rps 达 99.9%), 故在此尝试接管。 */
	cfg->align_current_a = 3.0f;
	cfg->align_time_s = 0.80f;
	cfg->if_current_a = SL_IF_CURRENT_DEFAULT_A;
	cfg->handover_current_a = SL_IF_HANDOVER_CURRENT_DEFAULT_A;
	/* 对拖实测在固定降流段先停转，I-f 默认保留电流至锁相。 */
	cfg->handover_taper_hz = 0.0f;
	cfg->if_start_hz = 2.0f;
	cfg->if_ramp_hz_per_s = 80.0f;
	cfg->handover_hz = SL_IF_HANDOVER_DEFAULT_HZ;
	/* 转速一致性容差 2π*5 Hz: NFO 电角速度与 I-f 强制角速度之差.
	 * 实测接管时 NFO 479 vs I-f 503 rad/s (差 24), 24 < 31.4 通过. */
	cfg->handover_vel_tol = 31.4159f;
	/* 7.5 ms 连续满足才接管: EMA 已平滑, 时间够短也能防"偶然重合" */
	cfg->handover_hold = 150U;
	cfg->handover_tries = 10U;	  /* 10 x 0.5 s = 5 s */
	cfg->if_timeout_ticks = 400000U; /* 20 kHz 下 20 s */
	/* 接管后允许 20 ms 的观测器抖动: 角度切换会让磁链估计短暂偏移 */
	cfg->nfo_lost_hold = 400U;
	/* 200 ms 把 d 轴电流从 I-f 电流衰减到 0, 避免接管瞬间电压缺口过流 */
	cfg->id_blend_ticks = 4000U;
	/* 参考系在约 20ms 内平滑旋转到 NFO 帧 (20kHz 下 400 拍).
	 * 实测一步跳变会让单拍电压矢量错位 90°, 在 L=2.64µH 上直接撞
	 * 12A 硬限幅; 而 20ms 的旋转对 300Hz 电流环是慢变量, 对机械时间
	 * 常数 (J=2e-5) 又短到转子来不及失步。 */
	/* 200 拍 @20kHz = 10ms。原值 400 是按 40kHz 定的 10ms, 换成 20kHz
	 * 后实际变成 20ms —— 参考系过渡期间转矩几乎不出力, 时间翻倍会让
	 * 转子在接管瞬间冲高 (实测 5.7 -> 14.2 rps) 然后失锁。 */
	cfg->angle_blend_ticks = 200U;
}

bool sl_init(sl_t *sl, const sl_cfg_t *cfg)
{
	if (!sl || !cfg)
		return false;
	if (!isfinite(cfg->align_current_a) || cfg->align_current_a <= 0.0f ||
	    !isfinite(cfg->align_time_s) || cfg->align_time_s <= 0.0f ||
	    !isfinite(cfg->if_current_a) || cfg->if_current_a <= 0.0f ||
	    !isfinite(cfg->handover_current_a) ||
	    cfg->handover_current_a <= 0.0f ||
	    cfg->handover_current_a > cfg->if_current_a ||
	    !isfinite(cfg->handover_taper_hz) ||
	    (cfg->handover_taper_hz < 0.0f) ||
	    (cfg->handover_hz - cfg->handover_taper_hz <= cfg->if_start_hz) ||
	    !isfinite(cfg->if_start_hz) || cfg->if_start_hz <= 0.0f ||
	    !isfinite(cfg->if_ramp_hz_per_s) || cfg->if_ramp_hz_per_s <= 0.0f ||
	    !isfinite(cfg->handover_hz) ||
	    cfg->handover_hz <= cfg->if_start_hz ||
	    !isfinite(cfg->handover_vel_tol) || cfg->handover_vel_tol <= 0.0f ||
	    cfg->handover_hold == 0U || cfg->handover_tries == 0U ||
	    cfg->if_timeout_ticks == 0U || cfg->nfo_lost_hold == 0U ||
	    cfg->id_blend_ticks == 0U)
		return false;

	sl->cfg = *cfg;
	sl->state = SL_IDLE;
	sl->status = SL_OK;
	sl->t_s = 0.0f;
	sl->ticks_f = 0.0f;
	sl->angle = 0.0f;
	sl->elec_vel = 0.0f;
	sl->if_hz = 0.0f;
	sl->angle_err = 0.0f;
	sl->ticks = 0U;
	sl->hold_cnt = 0U;
	sl->tries = 0U;
	sl->lost_cnt = 0U;
	sl->nfo_ticks = 0U;
	sl->direct = false;
	sl->if_direction = 1.0f;
	sl->if_angle = 0.0f;
	sl->acquired = false;
	sl->direct_proven = false;
	sl->assist_target_iq = 0.0f;
	sl->id_base = 0.0f;
	sl->blend_off = 0.0f;
	sl->vel_diff_ema = SL_VEL_DIFF_INVALID;
	return true;
}

bool sl_start(sl_t *sl)
{
	if (!sl || (sl->state != SL_IDLE))
		return false;

	sl->state = SL_ALIGN;
	sl->status = SL_OK;
	sl->t_s = 0.0f;
	sl->ticks_f = 0.0f;
	sl->ticks = 0U;
	sl->hold_cnt = 0U;
	sl->tries = 0U;
	sl->lost_cnt = 0U;
	sl->nfo_ticks = 0U;
	sl->direct = false;
	sl->if_direction = 1.0f;
	sl->if_angle = 0.0f;
	sl->acquired = false;
	sl->direct_proven = false;
	sl->assist_target_iq = 0.0f;
	sl->id_base = 0.0f;
	sl->blend_off = 0.0f;
	sl->vel_diff_ema = SL_VEL_DIFF_INVALID;
	sl->angle = 0.0f;
	sl->elec_vel = 0.0f;
	sl->if_hz = 0.0f;
	sl->angle_err = 0.0f;
	return true;
}

bool sl_start_if(sl_t *sl, bool reverse)
{
	if (!sl_start(sl))
		return false;
	sl->if_direction = reverse ? -1.0f : 1.0f;
	return true;
}

bool sl_start_direct(sl_t *sl)
{
	if (!sl_start(sl))
		return false;
	sl->direct = true;
	return true;
}

void sl_abort(sl_t *sl)
{
	if (!sl)
		return;

	sl->state = SL_IDLE;
	sl->status = SL_OK;
	sl->t_s = 0.0f;
	sl->ticks_f = 0.0f;
	sl->ticks = 0U;
	sl->hold_cnt = 0U;
	sl->tries = 0U;
	sl->lost_cnt = 0U;
	sl->nfo_ticks = 0U;
	sl->direct = false;
	sl->if_direction = 1.0f;
	sl->if_angle = 0.0f;
	sl->acquired = false;
	sl->direct_proven = false;
	sl->assist_target_iq = 0.0f;
	sl->id_base = 0.0f;
	sl->blend_off = 0.0f;
	sl->vel_diff_ema = SL_VEL_DIFF_INVALID;
	sl->if_hz = 0.0f;
	sl->angle = 0.0f;
	sl->elec_vel = 0.0f;
	sl->angle_err = 0.0f;
}

bool sl_active(const sl_t *sl)
{
	if (!sl)
		return false;

	return sl->state == SL_ALIGN || sl->state == SL_IF_RAMP ||
	       sl->state == SL_HANDOVER || sl->state == SL_NFO;
}

bool sl_override_idq(const sl_t *sl)
{
	if (!sl)
		return false;

	return sl->state == SL_ALIGN || sl->state == SL_IF_RAMP ||
	       sl->state == SL_HANDOVER;
}

float sl_if_hold_iq(const sl_t *sl)
{
	float current;

	if (sl->assist_target_iq != 0.0f)
		return sl->assist_iq;
	current = sl->cfg.handover_taper_hz > 0.0f ?
		sl->cfg.handover_current_a : sl->cfg.if_current_a;

	return sl->if_direction * current;
}

static float sl_if_current_now(const sl_t *sl)
{
	float start_hz;
	float k;
	float current;

	if (sl->state == SL_HANDOVER)
		return sl_if_hold_iq(sl);
	if (sl->state != SL_IF_RAMP)
		return 0.0f;
	if (sl->assist_target_iq != 0.0f || sl->cfg.handover_taper_hz == 0.0f)
		return sl_if_hold_iq(sl);

	start_hz = sl->cfg.handover_hz - sl->cfg.handover_taper_hz;
	if (sl->if_hz <= start_hz)
		return sl->if_direction * sl->cfg.if_current_a;

	k = (sl->if_hz - start_hz) / sl->cfg.handover_taper_hz;
	if (k > 1.0f)
		k = 1.0f;
	current = sl->cfg.if_current_a +
		  (sl->cfg.handover_current_a - sl->cfg.if_current_a) * k;
	return sl->if_direction * current;
}

/* 在固定坐标系把电流从 q 轴转移到 d 轴，避开单一静态方向的死点。 */
static float sl_direct_align_blend(const sl_t *sl)
{
	float progress = sl->t_s / sl->cfg.align_time_s;
	float blend = (progress - SL_DIRECT_ALIGN_FIRST_END) /
		      (SL_DIRECT_ALIGN_BLEND_END - SL_DIRECT_ALIGN_FIRST_END);

	return fminf(fmaxf(blend, 0.0f), 1.0f);
}

float sl_id_cmd(const sl_t *sl)
{
	if (!sl || sl->state != SL_ALIGN)
		return 0.0f;
	if (sl->direct)
		return sl->cfg.align_current_a * sl_direct_align_blend(sl);
	return sl->cfg.align_current_a;
}

float sl_iq_cmd(const sl_t *sl)
{
	if (!sl)
		return 0.0f;
	if (sl->state == SL_ALIGN)
		return sl->direct ? sl->cfg.align_current_a *
			(1.0f - sl_direct_align_blend(sl)) : 0.0f;
	return sl_if_current_now(sl);
}

float sl_id_ref(const sl_t *sl, float iq_ref, float iq_target)
{
	if (!sl)
		return 0.0f;

	float id = sl->id_base;

	/* 直启时，转矩电流达到给定后释放预定位电流。 */
	if (sl->direct) {
		float iq = fabsf(iq_ref);
		float target = fabsf(iq_target);

		if (target > 0.0f && target < id)
			iq *= id / target;
		id = fmaxf(id - iq, 0.0f);
	}
	return id * sl_id_blend(sl);
}

float sl_id_blend(const sl_t *sl)
{
	float blend;

	if (!sl)
		return 0.0f;
	if (sl->state != SL_NFO)
		return 1.0f;
	uint32_t delay = sl->direct ? 0U : sl->cfg.angle_blend_ticks;
	uint32_t ticks = sl->nfo_ticks > delay ? sl->nfo_ticks - delay : 0U;

	blend = 1.0f - (float)ticks / (float)sl->cfg.id_blend_ticks;
	return (blend > 0.0f) ? blend : 0.0f;
}

/* 接管后豁免"质量判据"的时间 (s)。
 * 参考系从 I-f 帧跳到 NFO 帧时, 电流矢量要物理旋转过去, 磁链估计会被
 * 冲偏; 这期间若按磁链带判失锁, 接管后 37ms 就跳闸 (2026-11-25 实测)。
 * 200ms 足够观测器重新收敛, 之后恢复质量判据, 用来兜住
 * "角度/速度都是有限值、但观测已经失效"的情况。 */
static void sl_enter_if(sl_t *sl)
{
	sl->state = SL_IF_RAMP;
	sl->t_s = 0.0f;
	sl->ticks_f = 0.0f;
	sl->if_hz = sl->cfg.if_start_hz;
	sl->elec_vel = SL_TWO_PI * sl->if_hz * sl->if_direction;
	sl->hold_cnt = 0U;
}

bool sl_start_assist(sl_t *sl, float iq, float target, float ramp_a_per_s)
{
	if (!sl || !sl->direct || sl->direct_proven ||
	    (sl->state != SL_FAILED && sl->state != SL_ABORTED) ||
	    !isfinite(iq) || !isfinite(target) || target == 0.0f ||
	    !isfinite(ramp_a_per_s) || ramp_a_per_s <= 0.0f)
		return false;

	float seed_hz = (isfinite(sl->elec_vel) && sl->elec_vel * target > 0.0f) ?
		fabsf(sl->elec_vel) / SL_TWO_PI : 0.0f;
	sl->direct = false;
	sl->acquired = false;
	sl->if_direction = copysignf(1.0f, target);
	sl->assist_iq = iq;
	sl->assist_target_iq = target;
	sl->assist_ramp_a_per_s = ramp_a_per_s;
	sl->ticks = 0U;
	sl->status = SL_OK;
	sl_enter_if(sl);
	if (seed_hz > sl->if_hz) {
		float max_hz = 0.9f * sl->cfg.handover_hz;

		sl->if_hz = (seed_hz < max_hz) ? seed_hz : max_hz;
		sl->elec_vel = SL_TWO_PI * sl->if_hz * sl->if_direction;
	}
	return true;
}

/* 限制控制角跳变。高速时在正常每拍转角之外保留少量校正余量。 */
#define SL_MAX_PHASE_STEP 0.06f
#define SL_PHASE_CORRECTION_STEP 0.01f
/* 20 kHz 下约 2 ms，滤掉短时速度纹波并保留负载阶跃时的角度响应。 */
#define SL_NFO_PHASE_FILTER_ALPHA 0.025f
#define SL_DIRECT_PHASE_STEP 0.006f

float sl_track_nfo_phase(float phase, float *elec_vel, float pll_phase,
			 float pll_elec_vel, float dt)
{
	*elec_vel += SL_NFO_PHASE_FILTER_ALPHA * (pll_elec_vel - *elec_vel);
	float predicted = wrap_pi(phase + *elec_vel * dt);
	float error = wrap_pi(pll_phase - predicted);
	float correction = SL_NFO_PHASE_FILTER_ALPHA * error;

	if (correction > SL_PHASE_CORRECTION_STEP)
		correction = SL_PHASE_CORRECTION_STEP;
	else if (correction < -SL_PHASE_CORRECTION_STEP)
		correction = -SL_PHASE_CORRECTION_STEP;
	return wrap_pi(predicted + correction);
}

void sl_step(sl_t *sl, float dt, sl_nfo_quality_t quality, float nfo_phase,
	     float nfo_elec_vel)
{
	bool nfo_valid = quality == SL_NFO_CONFIRMED;

	if (!sl || !isfinite(dt) || dt <= 0.0f)
		return;

	switch (sl->state) {
	case SL_ALIGN:
		sl->t_s += dt;
		sl->ticks_f += dt;
		sl->ticks++;
		/* 固定矢量: 角度不动, 电角速度为 0. */
		sl->angle = sl->direct ? SL_DIRECT_ALIGN_PHASE_RAD : 0.0f;
		sl->elec_vel = 0.0f;
		if (sl->t_s >= sl->cfg.align_time_s) {
			if (sl->direct) {
				sl->state = SL_NFO;
				sl->t_s = 0.0f;
				sl->id_base = sl->cfg.align_current_a;
			} else {
				sl_enter_if(sl);
			}
		}
		break;

	case SL_IF_RAMP:
	case SL_HANDOVER: {
		sl->t_s += dt;
		sl->ticks_f += dt;
		sl->ticks++;
		if (sl->assist_target_iq != 0.0f) {
			float diff = sl->assist_target_iq - sl->assist_iq;
			float step = sl->assist_ramp_a_per_s * dt;

			sl->assist_iq += fminf(fmaxf(diff, -step), step);
		}

		if (sl->state == SL_IF_RAMP) {
			sl->if_hz += sl->cfg.if_ramp_hz_per_s * dt;
			if (sl->if_hz >= sl->cfg.handover_hz) {
				sl->if_hz = sl->cfg.handover_hz;
				sl->state = SL_HANDOVER;
				sl->hold_cnt = 0U;
				sl->vel_diff_ema = SL_VEL_DIFF_INVALID;
				sl->t_s = 0.0f;
			}
		}

		sl->elec_vel = SL_TWO_PI * sl->if_hz * sl->if_direction;
		sl->angle = wrap_2pi(sl->angle + sl->elec_vel * dt);

		if (sl->state == SL_HANDOVER) {
			bool locked = false;

			if (isfinite(nfo_phase)) {
				/* 仅作遥测: 该角度差包含 I-f 的 q 轴电流偏置,
				 * 约为 90°-负载角, 不能作为接管判据 */
				float err = wrap_pi(nfo_phase - sl->angle);
				sl->angle_err = fabsf(err);
			} else {
				sl->angle_err = INFINITY;
			}

			if (nfo_valid && isfinite(nfo_phase) &&
			    isfinite(nfo_elec_vel) &&
			    nfo_elec_vel * sl->if_direction > 0.0f) {
				/* 必须用有符号差值再平滑:
				 * nfo_elec_vel 噪声 std≈128 rad/s, 若先取绝对值,
				 * "平均绝对偏差" 恒为 ~114 rad/s (∝噪声std), 判据
				 * 永远不可能达标 (2026-11-25 台架实证). */
				float dv = nfo_elec_vel - sl->elec_vel;

				/* 首个有效样本直接用于初始化, 避免从 0 缓慢爬升
				 * 造成"假通过" */
				if (sl->vel_diff_ema > 1.0e8f)
					sl->vel_diff_ema = dv;
				else
					sl->vel_diff_ema +=
					    (dv - sl->vel_diff_ema) *
					    SL_VEL_DIFF_ALPHA;

				locked = fabsf(sl->vel_diff_ema) <=
					 sl->cfg.handover_vel_tol;
			}
			/* 观测器偶发失效时不重置 EMA: 否则判据反复归零,
			 * 永远攒不满连续满足拍数 (2026-11-25 台架实证) */

			if (locked) {
				if (++sl->hold_cnt >= sl->cfg.handover_hold) {
					sl->state = SL_NFO;
					sl->status = SL_OK;
					/* 必须在覆盖 angle 之前算两帧差, 否则
					 * wrap_pi(nfo_phase - sl->angle) 恒为 0,
					 * 调用者的 "PI 积分按 -Δ 旋转" 退化成空操作,
					 * 参考系跳变无补偿 → 电压矢量跳变 → 过流。
					 * (2026-11-25 复查发现, 之前台架持续过流的主因) */
					sl->blend_off = wrap_pi(nfo_phase - sl->angle);
					sl->if_angle = sl->angle;
					/* 物理电流此刻位于 I-f 帧 q 轴 (强制角+90°), 换到
					 * NFO 帧后落在 (90°-Δ) 处, 即 d 轴分量
					 * = I·sin(Δ), q 轴分量 = I·cos(Δ)。所以 Id 的起始
					 * 基数应取 I·sin(Δ) 而不是 I 本身。 */
					sl->id_base = sl_if_hold_iq(sl) *
						sinf(sl->blend_off);
					/* angle_blend_ticks=0: 立即跳到 NFO 帧,
					 * 由调用者在同一拍把 PI 积分按 -Δ 旋转,
					 * 使物理电压矢量连续。
					 * 非 0: 保留当前 (I-f) 帧角, 由 NFO 分支
					 * 按 Δ*(1-k) 平滑收上去。 */
					if (sl->cfg.angle_blend_ticks == 0U)
						sl->angle = wrap_2pi(nfo_phase);
					sl->elec_vel = nfo_elec_vel;
					sl->hold_cnt = 0U;
					sl->lost_cnt = 0U;
					sl->nfo_ticks = 0U;
					sl->vel_diff_ema = SL_VEL_DIFF_INVALID;
					sl->t_s = 0.0f;
					break;
				}
			} else {
				sl->hold_cnt = 0U;
			}

			if (sl->t_s >= SL_HANDOVER_WINDOW_S) {
				sl->t_s = 0.0f;
				if (++sl->tries > sl->cfg.handover_tries) {
					sl->state = SL_FAILED;
					sl->status = SL_ERR_NO_LOCK;
				}
			}
		}

		if ((sl->state != SL_NFO) &&
		    (sl->ticks > sl->cfg.if_timeout_ticks)) {
			sl->state = SL_FAILED;
			sl->status = SL_ERR_TIMEOUT;
		}
	} break;

	case SL_NFO:
		sl->t_s += dt;
		if (sl->direct && sl->acquired && !sl->direct_proven) {
			if (!nfo_valid) {
				sl->hold_cnt = 0U;
			} else if ((float)++sl->hold_cnt * dt >=
				   SL_NFO_GRACE_S) {
				sl->direct_proven = true;
				sl->hold_cnt = 0U;
			}
		}
		if (sl->direct && !sl->direct_proven &&
		    sl->t_s >= SL_DIRECT_START_TIMEOUT_S) {
			sl->state = SL_FAILED;
			sl->status = SL_ERR_NO_LOCK;
			break;
		}
		if (!sl->direct && sl->nfo_ticks < sl->cfg.angle_blend_ticks)
			sl->if_angle = wrap_2pi(sl->if_angle +
				SL_TWO_PI * sl->if_hz * sl->if_direction * dt);
		/* 零速时先按预定位播种的角度闭环。须在限时内按目标方向
		 * 达到可观测速度，以免未起转时持续给堵转电流。 */
		if (sl->direct && !sl->acquired) {
			if (nfo_valid && isfinite(nfo_phase) &&
			    isfinite(nfo_elec_vel) &&
			    fabsf(nfo_elec_vel) >=
				SL_TWO_PI * NFO_PLL_MIN_ELECTRICAL_HZ)
				sl->hold_cnt++;
			else
				sl->hold_cnt = 0U;
			if (sl->hold_cnt >= sl->cfg.handover_hold) {
				sl->acquired = true;
				sl->hold_cnt = 0U;
			}
			/* 校验中断时，沿最后可信速度预测，再衰减到零。 */
			if (!sl->acquired && quality == SL_NFO_INVALID &&
			    isfinite(nfo_phase) &&
			    isfinite(nfo_elec_vel)) {
				if (sl->lost_cnt < sl->cfg.handover_hold) {
					uint32_t ticks = sl->cfg.handover_hold;
					float step = sl->elec_vel * dt;

					ticks -= sl->lost_cnt++;
					sl->angle = wrap_2pi(sl->angle + step);
					sl->elec_vel *=
						(float)(ticks - 1U) / ticks;
				}
				if (sl->nfo_ticks < UINT32_MAX)
					sl->nfo_ticks++;
				break;
			}
		}
		/* 1) 数值有效性: 单拍异常不跳闸, 期间按上一拍电角速度惯性外推 */
		if (!isfinite(nfo_phase) || !isfinite(nfo_elec_vel)) {
			sl->angle = wrap_2pi(sl->angle + sl->elec_vel * dt);
			if (++sl->lost_cnt >= sl->cfg.nfo_lost_hold) {
				sl->state = SL_ABORTED;
				sl->status = SL_ERR_NFO_LOST;
			}
			break;
		}
		/* 2) 质量有效性: 数值都有限, 但观测器可能已经失效 —— 磁链跑出
		 * 0.5~1.8λ、或转速跌出观测范围时, angle/vel 仍是有限值, 只看
		 * isfinite 会继续把错误角度送去控制 (电流全落在 d 轴, 堵转发热)。
		 * 接管后的前 SL_NFO_GRACE_S 秒豁免: 参考系切换会把磁链冲偏,
		 * 那期间按质量判据会立刻跳闸; 稳定之后再启用。 */
		if ((sl->acquired ||
		     (!sl->direct && (float)sl->nfo_ticks * dt > SL_NFO_GRACE_S)) &&
		    !nfo_valid) {
			/* 启动稳态窗口允许短暂低速回落继续跟踪相位，避免盲目外推甩飞。 */
			if (sl->direct && !sl->direct_proven &&
			    quality == SL_NFO_TRACKABLE &&
			    isfinite(nfo_phase) && isfinite(nfo_elec_vel)) {
				/* Keep tracking observed phase during grace dip. */
			} else {
				sl->angle = wrap_2pi(sl->angle +
						     sl->elec_vel * dt);
				if (++sl->lost_cnt >= sl->cfg.nfo_lost_hold) {
					sl->state = SL_ABORTED;
					sl->status = SL_ERR_NFO_LOST;
				}
				break;
			}
		}
		sl->lost_cnt = 0U;
		if (sl->nfo_ticks < UINT32_MAX)
			sl->nfo_ticks++;
		/* 参考系过渡: angle_blend_ticks=0 时立即跳到 NFO 帧,
		 * 由 foc.c 在同一拍旋转 PI 积分保持电压矢量连续 */
		{
			float k = 1.0f;
			float prev = sl->angle;
			float target;
			float d;
			float phase_step_limit;

			if (sl->cfg.angle_blend_ticks != 0U) {
				k = (float)sl->nfo_ticks /
				    (float)sl->cfg.angle_blend_ticks;
				if (k > 1.0f)
					k = 1.0f;
			}
			target = wrap_2pi(nfo_phase -
					  sl->blend_off * (1.0f - k));
			/* 高速时给正常相位增量留出空间，只限制额外校正。 */
			phase_step_limit = fmaxf(SL_MAX_PHASE_STEP,
				fabsf(nfo_elec_vel) * dt +
				SL_PHASE_CORRECTION_STEP);
			if (sl->direct && !sl->acquired)
				phase_step_limit = fabsf(nfo_elec_vel) * dt +
					SL_DIRECT_PHASE_STEP;
			d = wrap_pi(target - prev);
			if (d > phase_step_limit)
				d = phase_step_limit;
			else if (d < -phase_step_limit)
				d = -phase_step_limit;
			sl->angle = wrap_2pi(prev + d);
		}
		sl->elec_vel = nfo_elec_vel;
		sl->ticks_f += dt;
		break;

	default:
		break;
	}
}
