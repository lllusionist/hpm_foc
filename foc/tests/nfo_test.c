#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "nfo.h"

#define SAMPLE_HZ 40000U
#define SAMPLE_PERIOD (1.0f / SAMPLE_HZ)
#define TWO_PI 6.28318530718f
#define PHASE_MATCH_LIMIT_RAD 0.20f

typedef struct {
	float resistance;
	float inductance;
	float flux;
} motor_model_t;

typedef struct {
	float resistance_scale;
	float inductance_scale;
	float flux_scale;
	float voltage_noise;
	float current_noise;
	float voltage_bias_alpha;
	float voltage_bias_beta;
	float voltage_scale;
	float current_scale;
	float voltage_quantization;
	float current_quantization;
	float encoder_angle_offset;
	float encoder_angle_noise;
	float seed_angle_error;
	float seed_speed_scale;
	unsigned int missed_step_at;
	unsigned int missed_step_count;
} simulation_conditions_t;

typedef enum {
	SIM_CONSTANT,
	SIM_ACCEL_DECEL,
	SIM_REVERSAL,
	SIM_LOAD_STEP,
} simulation_profile_t;

typedef struct {
	float max_angle_error;
	float rms_angle_error;
	float max_relative_speed_error;
	float max_relative_flux_error;
	float valid_fraction;
	float observer_valid_fraction;
	float low_speed_angle_max;
	float low_speed_valid_fraction;
	float reverse_recovery_ms;
	unsigned int step_failures;
	unsigned int observer_valid_angle_mismatches;
	unsigned int published_valid_angle_violations;
	unsigned int missed_steps;
} simulation_result_t;

static const motor_model_t motor_5210 = {
	.resistance = 0.039164f,
	.inductance = 2.6401e-6f,
	.flux = 0.00068635f,
};

static float angle_error(float angle, float reference)
{
	return remainderf(angle - reference, TWO_PI);
}

static float simulation_speed(simulation_profile_t profile, float time,
			      float frequency_hz)
{
	float frequency = frequency_hz;
	if (profile == SIM_ACCEL_DECEL) {
		if (time < 0.4f)
			frequency = 20.0f + 200.0f * time;
		else if (time < 0.6f)
			frequency = 100.0f;
		else
			frequency = 100.0f - 200.0f * (time - 0.6f);
	} else if (profile == SIM_REVERSAL) {
		if (time < 0.2f)
			frequency = 80.0f;
		else if (time < 0.8f)
			frequency = 80.0f - (160.0f / 0.6f) * (time - 0.2f);
		else
			frequency = -80.0f;
	}
	return TWO_PI * frequency;
}

static float simulation_current(simulation_profile_t profile, float time)
{
	if (profile == SIM_LOAD_STEP && time >= 0.4f)
		return 2.0f + fminf(3.0f, (time - 0.4f) * 600.0f);
	return 2.0f;
}

static float random_unit(unsigned int *state)
{
	*state ^= *state << 13;
	*state ^= *state >> 17;
	*state ^= *state << 5;
	return (float)(*state & 0xffffU) * (2.0f / 65535.0f) - 1.0f;
}

static float quantize(float value, float step)
{
	if (step <= 0.0f)
		return value;
	return roundf(value / step) * step;
}

static bool observer_is_valid_at_frequency(float electrical_hz)
{
	nfo_t observer;
	float omega = TWO_PI * electrical_hz;
	float phase = 1.1f;
	float current_alpha = -2.0f * sinf(phase);
	float current_beta = 2.0f * cosf(phase);
	float voltage_alpha = motor_5210.resistance * current_alpha -
		omega * motor_5210.flux * sinf(phase);
	float voltage_beta = motor_5210.resistance * current_beta +
		omega * motor_5210.flux * cosf(phase);
	assert(nfo_init(&observer, motor_5210.resistance,
			 motor_5210.inductance, motor_5210.flux,
			 SAMPLE_PERIOD, TWO_PI * 600.0f, phase, omega,
			 voltage_alpha, voltage_beta,
			 current_alpha, current_beta));
	return observer.valid;
}

static void check_validity_threshold(void)
{
	assert(!observer_is_valid_at_frequency(9.9f));
	assert(observer_is_valid_at_frequency(10.1f));
}

static void check_simulation_quality(const simulation_result_t *result,
				     float max_angle_error,
				     float max_rms_angle_error,
				     float max_speed_error,
				     float max_flux_error,
				     float min_parallel_valid_fraction)
{
	assert(result->step_failures == 0U);
	assert(result->published_valid_angle_violations == 0U);
	assert(result->max_angle_error < max_angle_error);
	assert(result->rms_angle_error < max_rms_angle_error);
	assert(result->max_relative_speed_error < max_speed_error);
	assert(result->max_relative_flux_error < max_flux_error);
	assert(result->valid_fraction >= min_parallel_valid_fraction);
}

/* Ideal alpha-beta PMSM data model. It omits PWM saturation, dead time,
 * ADC quantization and mechanics. The load case ramps the q-axis current. */
static simulation_result_t run_simulation(
	const char *name, simulation_profile_t profile, float frequency_hz,
	float duration, const simulation_conditions_t *conditions)
{
	float phase = 1.1f;
	float omega = simulation_speed(profile, 0.0f, frequency_hz);
	float iq = simulation_current(profile, 0.0f);
	float i_alpha = -iq * sinf(phase);
	float i_beta = iq * cosf(phase);
	float derivative_i_alpha = -iq * omega * cosf(phase);
	float derivative_i_beta = -iq * omega * sinf(phase);
	float true_voltage_alpha = motor_5210.resistance * i_alpha +
		motor_5210.inductance * derivative_i_alpha -
		omega * motor_5210.flux * sinf(phase);
	float true_voltage_beta = motor_5210.resistance * i_beta +
		motor_5210.inductance * derivative_i_beta +
		omega * motor_5210.flux * cosf(phase);
	unsigned int random_state = 0x39ac71U;
	float current_noise = fabsf(conditions->current_noise);
	float voltage_noise = fabsf(conditions->voltage_noise);
	float measured_i_alpha = quantize(
		i_alpha * conditions->current_scale +
		current_noise * random_unit(&random_state),
		conditions->current_quantization);
	float measured_i_beta = quantize(
		i_beta * conditions->current_scale +
		current_noise * random_unit(&random_state),
		conditions->current_quantization);
	float measured_voltage_alpha = quantize(
		true_voltage_alpha * conditions->voltage_scale +
		conditions->voltage_bias_alpha +
		voltage_noise * random_unit(&random_state),
		conditions->voltage_quantization);
	float measured_voltage_beta = quantize(
		true_voltage_beta * conditions->voltage_scale +
		conditions->voltage_bias_beta +
		voltage_noise * random_unit(&random_state),
		conditions->voltage_quantization);

	nfo_t observer;
	bool initialized = nfo_init(
		&observer, motor_5210.resistance * conditions->resistance_scale,
		motor_5210.inductance * conditions->inductance_scale,
		motor_5210.flux * conditions->flux_scale, SAMPLE_PERIOD,
		TWO_PI * 600.0f,
		phase + conditions->encoder_angle_offset +
			conditions->seed_angle_error,
		omega * conditions->seed_speed_scale,
		measured_voltage_alpha, measured_voltage_beta,
		measured_i_alpha, measured_i_beta);
	assert(initialized);

	unsigned int sample_count = (unsigned int)(duration * SAMPLE_HZ);
	unsigned int valid_count = 0U;
	unsigned int observer_valid_count = 0U;
	unsigned int active_count = 0U;
	unsigned int low_speed_count = 0U;
	unsigned int low_speed_valid_count = 0U;
	unsigned int step_failures = 0U;
	unsigned int observer_valid_angle_mismatches = 0U;
	unsigned int published_valid_angle_violations = 0U;
	unsigned int missed_steps = 0U;
	float max_angle_error = 0.0f;
	float sum_angle_squared = 0.0f;
	float max_relative_speed_error = 0.0f;
	float max_relative_flux_error = 0.0f;
	float low_speed_angle_max = 0.0f;
	float reverse_recovery_ms = -1.0f;
	float reverse_active_since = -1.0f;
	unsigned int reverse_valid_run = 0U;

	for (unsigned int k = 0U; k < sample_count; ++k) {
		float time = (float)k * SAMPLE_PERIOD;
		float next_time = time + SAMPLE_PERIOD;
		float next_omega = simulation_speed(profile, next_time, frequency_hz);
		float midpoint_omega = 0.5f * (omega + next_omega);
		float next_phase = phase + midpoint_omega * SAMPLE_PERIOD;
		float midpoint_phase = phase + 0.5f * midpoint_omega * SAMPLE_PERIOD;
		float next_iq = simulation_current(profile, next_time);
		float next_i_alpha = -next_iq * sinf(next_phase);
		float next_i_beta = next_iq * cosf(next_phase);
		float next_voltage_alpha = motor_5210.resistance * next_i_alpha +
			motor_5210.inductance * (next_i_alpha - i_alpha) /
			SAMPLE_PERIOD - midpoint_omega * motor_5210.flux *
			sinf(midpoint_phase);
		float next_voltage_beta = motor_5210.resistance * next_i_beta +
			motor_5210.inductance * (next_i_beta - i_beta) /
			SAMPLE_PERIOD + midpoint_omega * motor_5210.flux *
			cosf(midpoint_phase);
		float next_measured_i_alpha = quantize(
			next_i_alpha * conditions->current_scale +
			current_noise * random_unit(&random_state),
			conditions->current_quantization);
		float next_measured_i_beta = quantize(
			next_i_beta * conditions->current_scale +
			current_noise * random_unit(&random_state),
			conditions->current_quantization);
		float measured_next_voltage_alpha = quantize(
			next_voltage_alpha * conditions->voltage_scale +
			conditions->voltage_bias_alpha +
			voltage_noise * random_unit(&random_state),
			conditions->voltage_quantization);
		float measured_next_voltage_beta = quantize(
			next_voltage_beta * conditions->voltage_scale +
			conditions->voltage_bias_beta +
			voltage_noise * random_unit(&random_state),
			conditions->voltage_quantization);
		bool skipped = k >= conditions->missed_step_at &&
			k < conditions->missed_step_at + conditions->missed_step_count;
		bool step_ok = true;
		if (skipped) {
			missed_steps++;
		} else {
			step_ok = nfo_step(&observer, measured_next_voltage_alpha,
					   measured_next_voltage_beta,
					   next_measured_i_alpha,
					   next_measured_i_beta);
		}
		if (!step_ok) {
			step_failures++;
			continue;
		}

		phase = remainderf(next_phase, TWO_PI);
		omega = next_omega;
		i_alpha = next_i_alpha;
		i_beta = next_i_beta;
		float phase_error = angle_error(observer.phase, phase);
		float absolute_angle_error = fabsf(phase_error);
		max_angle_error = fmaxf(max_angle_error, absolute_angle_error);
		float encoder_phase = phase + conditions->encoder_angle_offset +
			conditions->encoder_angle_noise * random_unit(&random_state);
		float encoder_phase_error =
			angle_error(observer.phase, encoder_phase);
		bool encoder_phase_matches = fabsf(encoder_phase_error) <=
			PHASE_MATCH_LIMIT_RAD;
		bool reference_speed_valid = fabsf(omega) >=
			TWO_PI * NFO_PLL_MIN_ELECTRICAL_HZ;
		bool published_valid = observer.valid && reference_speed_valid &&
			encoder_phase_matches;
		if (observer.valid && !encoder_phase_matches)
			observer_valid_angle_mismatches++;
		if (published_valid && !encoder_phase_matches)
			published_valid_angle_violations++;
		float speed_denominator = fmaxf(fabsf(omega), TWO_PI * 10.0f);
		float relative_speed_error = fabsf(observer.phase_vel - omega) /
			speed_denominator;
		max_relative_speed_error = fmaxf(max_relative_speed_error,
						 relative_speed_error);
		float relative_flux_error = fabsf(observer.flux_magnitude -
						  motor_5210.flux) /
			motor_5210.flux;
		max_relative_flux_error = fmaxf(max_relative_flux_error,
						 relative_flux_error);
		if (fabsf(omega) >= TWO_PI * NFO_PLL_MIN_ELECTRICAL_HZ) {
			active_count++;
			sum_angle_squared += phase_error * phase_error;
			if (observer.valid)
				observer_valid_count++;
			if (published_valid)
				valid_count++;
			if (profile == SIM_REVERSAL && omega <
			    -TWO_PI * NFO_PLL_MIN_ELECTRICAL_HZ) {
				if (reverse_active_since < 0.0f)
					reverse_active_since = next_time;
				if (published_valid)
					reverse_valid_run++;
				else
					reverse_valid_run = 0U;
				if (reverse_recovery_ms < 0.0f &&
				    reverse_valid_run >= SAMPLE_HZ / 200U)
					reverse_recovery_ms =
						1000.0f * ((next_time -
						(float)(SAMPLE_HZ / 200U - 1U) *
						 SAMPLE_PERIOD) - reverse_active_since);
			}
		} else {
			low_speed_count++;
			low_speed_angle_max = fmaxf(low_speed_angle_max,
						    absolute_angle_error);
			if (published_valid)
				low_speed_valid_count++;
		}
	}

	simulation_result_t result = {
		.max_angle_error = max_angle_error,
		.rms_angle_error = active_count > 0U ?
			sqrtf(sum_angle_squared / (float)active_count) : 0.0f,
		.max_relative_speed_error = max_relative_speed_error,
		.max_relative_flux_error = max_relative_flux_error,
		.valid_fraction = active_count > 0U ?
			(float)valid_count / (float)active_count : 0.0f,
		.observer_valid_fraction = active_count > 0U ?
			(float)observer_valid_count / (float)active_count : 0.0f,
		.low_speed_angle_max = low_speed_angle_max,
		.low_speed_valid_fraction = low_speed_count > 0U ?
			(float)low_speed_valid_count / (float)low_speed_count : 0.0f,
		.reverse_recovery_ms = reverse_recovery_ms,
		.step_failures = step_failures,
		.observer_valid_angle_mismatches =
			observer_valid_angle_mismatches,
		.published_valid_angle_violations =
			published_valid_angle_violations,
		.missed_steps = missed_steps,
	};
	printf("%s angle_max=%.4f rad angle_rms=%.4f rad speed_rel_max=%.3f "
	       "flux_rel_max=%.3f observer_valid=%.1f%% "
	       "parallel_valid=%.1f%% low_speed_valid=%.1f%% "
	       "low_speed_angle_max=%.3f rad reverse_recovery=%.2fms "
	       "step_failures=%u missed_steps=%u observer_mismatch=%u "
	       "published_valid_violations=%u\n",
	       name, result.max_angle_error, result.rms_angle_error,
	       result.max_relative_speed_error, result.max_relative_flux_error,
	       100.0f * result.observer_valid_fraction,
	       100.0f * result.valid_fraction,
	       100.0f * result.low_speed_valid_fraction,
	       result.low_speed_angle_max, result.reverse_recovery_ms,
	       result.step_failures, result.missed_steps,
	       result.observer_valid_angle_mismatches,
	       result.published_valid_angle_violations);
	return result;
}

static void generate_voltage(const motor_model_t *motor, float omega, float iq,
			     float old_phase, float midpoint,
			     float *i_alpha, float *i_beta,
			     float *v_alpha, float *v_beta)
{
	float phase = old_phase + omega * SAMPLE_PERIOD;
	i_alpha[0] = -iq * sinf(phase);
	i_beta[0] = iq * cosf(phase);
	v_alpha[0] = motor->resistance * i_alpha[0] +
		motor->inductance * (i_alpha[0] + iq * sinf(old_phase)) / SAMPLE_PERIOD -
		omega * motor->flux * sinf(midpoint);
	v_beta[0] = motor->resistance * i_beta[0] +
		motor->inductance * (i_beta[0] - iq * cosf(old_phase)) / SAMPLE_PERIOD +
		omega * motor->flux * cosf(midpoint);
}

static void check_constant_speed(float rpm, float current)
{
	float omega = TWO_PI * (rpm / 60.0f) * 14.0f;
	float phase = 1.1f;
	float midpoint = phase - 0.5f * omega * SAMPLE_PERIOD;
	float initial_i_alpha = -current * sinf(phase);
	float initial_i_beta = current * cosf(phase);
	float initial_v_alpha, initial_v_beta;
	float sample_i_alpha, sample_i_beta;
	generate_voltage(&motor_5210, omega, current,
			  phase - omega * SAMPLE_PERIOD, midpoint,
			  &sample_i_alpha, &sample_i_beta,
			  &initial_v_alpha, &initial_v_beta);

	nfo_t observer;
	assert(nfo_init(&observer, motor_5210.resistance, motor_5210.inductance,
			motor_5210.flux, SAMPLE_PERIOD, TWO_PI * 600.0f,
			phase, omega, initial_v_alpha, initial_v_beta,
			initial_i_alpha, initial_i_beta));

	unsigned int valid_samples = 0U;
	float max_phase_error = 0.0f;
	for (unsigned int k = 0U; k < 2U * SAMPLE_HZ; ++k) {
		midpoint = phase + 0.5f * omega * SAMPLE_PERIOD;
		float i_alpha, i_beta, v_alpha, v_beta;
		generate_voltage(&motor_5210, omega, current, phase, midpoint,
				  &i_alpha, &i_beta, &v_alpha, &v_beta);
		phase += omega * SAMPLE_PERIOD;
		phase = remainderf(phase, TWO_PI);
		assert(nfo_step(&observer, v_alpha, v_beta, i_alpha, i_beta));
		if (k >= SAMPLE_HZ && observer.valid) {
			valid_samples++;
			max_phase_error = fmaxf(max_phase_error,
						fabsf(angle_error(observer.phase, phase)));
		}
	}

	assert(valid_samples == SAMPLE_HZ);
	assert(max_phase_error < 0.08f);
	assert(fabsf(observer.phase_vel - omega) < 0.02f * fabsf(omega));
	assert(fabsf(observer.flux_magnitude - motor_5210.flux) < 0.08f * motor_5210.flux);
}

static void measure_low_speed_flux_with_voltage_bias(bool reversal_active,
						      float *minimum,
						      float *maximum)
{
	const float current = 2.0f;
	const float omega = TWO_PI * 8.0f;
	const float voltage_bias_alpha = 0.050f;
	const float voltage_bias_beta = -0.025f;
	float phase = 0.37f;
	float midpoint = phase + 0.5f * omega * SAMPLE_PERIOD;
	float i_alpha, i_beta, v_alpha, v_beta;
	nfo_t observer;

	generate_voltage(&motor_5210, omega, current, phase, midpoint,
			 &i_alpha, &i_beta, &v_alpha, &v_beta);
	assert(nfo_init(&observer, motor_5210.resistance,
			motor_5210.inductance, motor_5210.flux,
			SAMPLE_PERIOD, TWO_PI * 600.0f, phase, omega,
			v_alpha + voltage_bias_alpha,
			v_beta + voltage_bias_beta, i_alpha, i_beta));
	observer.reversal_active = reversal_active;
	*minimum = motor_5210.flux;
	*maximum = motor_5210.flux;

	for (unsigned int k = 0U; k < SAMPLE_HZ; ++k) {
		midpoint = phase + 0.5f * omega * SAMPLE_PERIOD;
		generate_voltage(&motor_5210, omega, current, phase, midpoint,
				 &i_alpha, &i_beta, &v_alpha, &v_beta);
		phase = remainderf(phase + omega * SAMPLE_PERIOD, TWO_PI);
		assert(nfo_step(&observer, v_alpha + voltage_bias_alpha,
				v_beta + voltage_bias_beta, i_alpha, i_beta));
		if (k >= SAMPLE_HZ / 20U) {
			*minimum = fminf(*minimum, observer.flux_magnitude);
			*maximum = fmaxf(*maximum, observer.flux_magnitude);
		}
	}
}

static void check_reversal_radial_correction(void)
{
	float normal_minimum, normal_maximum;
	float reversal_minimum, reversal_maximum;

	measure_low_speed_flux_with_voltage_bias(false, &normal_minimum,
						 &normal_maximum);
	measure_low_speed_flux_with_voltage_bias(true, &reversal_minimum,
						 &reversal_maximum);

	assert(normal_maximum > 1.8f * motor_5210.flux);
	assert(reversal_minimum > 0.5f * motor_5210.flux);
	assert(reversal_maximum < 1.8f * motor_5210.flux);
}

static void check_running_lock_speed(void)
{
	const float normal_speed = TWO_PI * 14.0f;
	const float minimum_speed = TWO_PI * NFO_PLL_MIN_ELECTRICAL_HZ;
	const float current = 0.8f;
	float phase = 0.0f;
	nfo_t observer;

	assert(nfo_init(&observer, motor_5210.resistance, motor_5210.inductance,
			motor_5210.flux, SAMPLE_PERIOD, TWO_PI * 600.0f,
			phase, normal_speed, 0.0f,
			motor_5210.resistance * current + normal_speed * motor_5210.flux,
			0.0f, current));

	/* The bench fault at 1 rps recorded 20 ms below the instantaneous
	 * speed threshold while the rotor recovered within an electrical turn. */
	const unsigned int dip_start = SAMPLE_HZ / 4U;
	const unsigned int dip_end = dip_start + 33U * SAMPLE_HZ / 1000U;
	const unsigned int stop = SAMPLE_HZ / 2U;
	const unsigned int lost_hold = SAMPLE_HZ / 50U;
	unsigned int raw_below = 0U;
	unsigned int filtered_below = 0U;
	unsigned int stopped_below = 0U;
	for (unsigned int k = 0U; k < stop + SAMPLE_HZ / 10U; ++k) {
		float omega = normal_speed;
		if (k >= stop)
			omega = 0.0f;
		else if (k >= dip_start && k < dip_end)
			omega = TWO_PI * 7.0f;

		float i_alpha, i_beta, v_alpha, v_beta;
		float midpoint = phase + 0.5f * omega * SAMPLE_PERIOD;
		generate_voltage(&motor_5210, omega, current, phase, midpoint,
				 &i_alpha, &i_beta, &v_alpha, &v_beta);
		phase = remainderf(phase + omega * SAMPLE_PERIOD, TWO_PI);
		assert(nfo_step(&observer, v_alpha, v_beta, i_alpha, i_beta));

		if (k < stop && fabsf(observer.phase_vel) < minimum_speed)
			raw_below++;
		if (k < stop && fabsf(observer.lock_speed) < minimum_speed)
			filtered_below++;
		if (k >= stop && fabsf(observer.lock_speed) < minimum_speed)
			stopped_below++;
	}

	assert(raw_below >= lost_hold);
	assert(filtered_below < lost_hold);
	assert(stopped_below >= lost_hold);
}

typedef struct {
	float mean_flux;
	float max_phase_error;
	float observer_valid_fraction;
	float parallel_valid_fraction;
} q_axis_bias_result_t;

/* Model the voltage error left when the PWM dead-time correction is included
 * in the observer input but the physical inverter dead time is omitted. */
static q_axis_bias_result_t simulate_q_axis_voltage_bias(
	float electrical_hz, float q_axis_bias, bool reverse)
{
	const float actual_flux = 0.000823f;
	float direction = reverse ? -1.0f : 1.0f;
	float omega = TWO_PI * electrical_hz * direction;
	float signed_bias = q_axis_bias * direction;
	float phase = 0.7f;
	float current_alpha = -2.0f * sinf(phase);
	float current_beta = 2.0f * cosf(phase);
	float voltage_alpha = motor_5210.resistance * current_alpha -
		omega * actual_flux * sinf(phase) - signed_bias * sinf(phase);
	float voltage_beta = motor_5210.resistance * current_beta +
		omega * actual_flux * cosf(phase) + signed_bias * cosf(phase);
	nfo_t observer;
	assert(nfo_init(&observer, motor_5210.resistance,
			motor_5210.inductance, motor_5210.flux,
			SAMPLE_PERIOD, TWO_PI * 600.0f, phase, omega,
			voltage_alpha, voltage_beta,
			current_alpha, current_beta));

	unsigned int observer_valid_count = 0U;
	unsigned int parallel_valid_count = 0U;
	float max_phase_error = 0.0f;
	float flux_sum = 0.0f;
	const unsigned int measured_samples = SAMPLE_HZ;
	for (unsigned int k = 0U; k < 2U * SAMPLE_HZ; ++k) {
		phase = remainderf(phase + omega * SAMPLE_PERIOD, TWO_PI);
		float next_alpha = -2.0f * sinf(phase);
		float next_beta = 2.0f * cosf(phase);
		float derivative_alpha = (next_alpha - current_alpha) /
			SAMPLE_PERIOD;
		float derivative_beta = (next_beta - current_beta) /
			SAMPLE_PERIOD;
		voltage_alpha = motor_5210.resistance * next_alpha +
			motor_5210.inductance * derivative_alpha -
			omega * actual_flux * sinf(phase) - signed_bias * sinf(phase);
		voltage_beta = motor_5210.resistance * next_beta +
			motor_5210.inductance * derivative_beta +
			omega * actual_flux * cosf(phase) + signed_bias * cosf(phase);
		assert(nfo_step(&observer, voltage_alpha, voltage_beta,
				next_alpha, next_beta));
		current_alpha = next_alpha;
		current_beta = next_beta;

		if (k >= SAMPLE_HZ) {
			float phase_error = fabsf(angle_error(observer.phase, phase));
			if (phase_error > max_phase_error)
				max_phase_error = phase_error;
			flux_sum += observer.flux_magnitude;
			observer_valid_count += observer.valid ? 1U : 0U;
			parallel_valid_count += observer.valid &&
				fabsf(phase_error) <= PHASE_MATCH_LIMIT_RAD ? 1U : 0U;
		}
	}

	q_axis_bias_result_t result = {
		.mean_flux = flux_sum / (float)measured_samples,
		.max_phase_error = max_phase_error,
		.observer_valid_fraction = (float)observer_valid_count /
			(float)measured_samples,
		.parallel_valid_fraction = (float)parallel_valid_count /
			(float)measured_samples,
	};
	return result;
}

static void check_deadtime_voltage_bias_signature(void)
{
	const float frequencies[] = {56.0f, 70.0f};
	for (unsigned int i = 0U;
	     i < sizeof(frequencies) / sizeof(frequencies[0]); ++i) {
		for (unsigned int reverse = 0U; reverse < 2U; ++reverse) {
			q_axis_bias_result_t no_bias =
				simulate_q_axis_voltage_bias(
					frequencies[i], 0.0f, reverse != 0U);
			q_axis_bias_result_t deadtime_bias =
				simulate_q_axis_voltage_bias(
					frequencies[i], 0.136f, reverse != 0U);
			assert(no_bias.observer_valid_fraction > 0.99f);
			assert(no_bias.parallel_valid_fraction > 0.99f);
			assert(fabsf(no_bias.mean_flux - 0.000823f) < 0.00002f);
			assert(deadtime_bias.mean_flux >
			       1.5f * motor_5210.flux);
			assert(deadtime_bias.max_phase_error <
			       PHASE_MATCH_LIMIT_RAD);
			assert(deadtime_bias.observer_valid_fraction < 0.01f);
			assert(deadtime_bias.parallel_valid_fraction < 0.01f);
		}
	}
}

static void check_invalid_parameters(void)
{
	nfo_t observer = {0};
	assert(!nfo_init(&observer, 0.04f, 2.6e-6f, 0.0f, SAMPLE_PERIOD,
			  1000.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f));
	assert(!observer.initialized);
	assert(!nfo_init(&observer, 0.04f, NAN, 0.0007f, SAMPLE_PERIOD,
			  1000.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f));
	assert(!nfo_step(&observer, 0.0f, 0.0f, 0.0f, 0.0f));
	assert(!nfo_init(NULL, 0.04f, 2.6e-6f, 0.0007f,
			 SAMPLE_PERIOD, 1000.0f, 0.0f, 0.0f,
			 0.0f, 0.0f, 0.0f, 0.0f));
}

static void check_observer_lifecycle(void)
{
	nfo_t observer;
	float omega = TWO_PI * 100.0f;
	float phase = 0.7f;
	float current_alpha = -2.0f * sinf(phase);
	float current_beta = 2.0f * cosf(phase);
	float voltage_alpha = motor_5210.resistance * current_alpha -
		omega * motor_5210.flux * sinf(phase);
	float voltage_beta = motor_5210.resistance * current_beta +
		omega * motor_5210.flux * cosf(phase);

	assert(nfo_init(&observer, motor_5210.resistance,
			 motor_5210.inductance, motor_5210.flux,
			 SAMPLE_PERIOD, TWO_PI * 600.0f, phase, omega,
			 voltage_alpha, voltage_beta,
			 current_alpha, current_beta));
	assert(!nfo_step(&observer, NAN, voltage_beta,
			  current_alpha, current_beta));
	assert(!observer.valid);
	assert(nfo_step(&observer, voltage_alpha, voltage_beta,
			 current_alpha, current_beta));
	assert(isfinite(observer.phase));
	assert(isfinite(observer.phase_vel));
	assert(isfinite(observer.flux_magnitude));
	nfo_reset(&observer);
	assert(!observer.initialized);
	assert(!observer.valid);
	assert(!nfo_step(&observer, voltage_alpha, voltage_beta,
			  current_alpha, current_beta));
	assert(nfo_init(&observer, motor_5210.resistance,
			 motor_5210.inductance, motor_5210.flux,
			 SAMPLE_PERIOD, TWO_PI * 600.0f, phase, omega,
			 voltage_alpha, voltage_beta,
			 current_alpha, current_beta));
}

int main(void)
{
	setvbuf(stdout, NULL, _IONBF, 0);
	check_invalid_parameters();
	check_observer_lifecycle();
	check_validity_threshold();
	check_constant_speed(450.0f, 3.0f);
	check_constant_speed(-450.0f, -3.0f);
	check_running_lock_speed();
	check_reversal_radial_correction();
	check_deadtime_voltage_bias_signature();
	simulation_conditions_t ideal = {
		.resistance_scale = 1.0f,
		.inductance_scale = 1.0f,
		.flux_scale = 1.0f,
		.voltage_scale = 1.0f,
		.current_scale = 1.0f,
		.seed_speed_scale = 1.0f,
	};
	simulation_conditions_t quantized = ideal;
	quantized.voltage_quantization = 24.0f / 3125.0f;
	quantized.current_quantization = 3.3f /
		(65536.0f * 0.005f * 20.0f);
	simulation_conditions_t sensor_noise = ideal;
	sensor_noise.voltage_noise = 0.05f;
	sensor_noise.current_noise = 0.01f;
	simulation_conditions_t seed_offset = ideal;
	seed_offset.seed_angle_error = 0.2617994f;
	seed_offset.seed_speed_scale = 0.7f;
	simulation_conditions_t encoder_offset = ideal;
	encoder_offset.encoder_angle_offset = 0.25f;
	simulation_conditions_t encoder_noise = ideal;
	encoder_noise.encoder_angle_noise = 0.03f;
	simulation_conditions_t resistance_plus = ideal;
	resistance_plus.resistance_scale = 1.2f;
	simulation_conditions_t resistance_minus = ideal;
	resistance_minus.resistance_scale = 0.8f;
	simulation_conditions_t inductance_plus = ideal;
	inductance_plus.inductance_scale = 1.2f;
	simulation_conditions_t inductance_minus = ideal;
	inductance_minus.inductance_scale = 0.8f;
	simulation_conditions_t flux_plus = ideal;
	flux_plus.flux_scale = 1.2f;
	simulation_conditions_t flux_minus = ideal;
	flux_minus.flux_scale = 0.8f;
	simulation_conditions_t voltage_gain_error = ideal;
	voltage_gain_error.voltage_scale = 1.01f;
	simulation_conditions_t one_missed_step = ideal;
	one_missed_step.missed_step_at = SAMPLE_HZ / 4U;
	one_missed_step.missed_step_count = 1U;
	simulation_conditions_t three_missed_steps = ideal;
	three_missed_steps.missed_step_at = SAMPLE_HZ / 4U;
	three_missed_steps.missed_step_count = 3U;

	simulation_result_t ramp = run_simulation(
		"accel-decel", SIM_ACCEL_DECEL, 0.0f, 1.0f, &ideal);
	simulation_result_t reversal = run_simulation(
		"forward-reverse", SIM_REVERSAL, 0.0f, 1.0f, &ideal);
	simulation_result_t loaded = run_simulation(
		"load-step", SIM_LOAD_STEP, 100.0f, 1.0f, &ideal);
	simulation_conditions_t residual_voltage = ideal;
	residual_voltage.voltage_bias_alpha = 0.002f;
	residual_voltage.voltage_bias_beta = -0.002f;
	simulation_result_t running_with_bias = run_simulation(
		"70Hz-load-step-2mV-bias", SIM_LOAD_STEP, 70.0f, 1.0f,
		&residual_voltage);
	assert(running_with_bias.step_failures == 0U);
	assert(running_with_bias.max_angle_error < 0.22f);
	assert(running_with_bias.valid_fraction > 0.98f);
	simulation_result_t quantization = run_simulation(
		"ADC-PWM-quantization", SIM_CONSTANT, 100.0f, 0.5f,
		&quantized);
	const float alpha_voltage_biases[] = {
		0.001f, 0.002f, 0.005f, 0.010f,
		0.020f, 0.050f, 0.100f,
	};
	simulation_result_t voltage_bias_results[
		sizeof(alpha_voltage_biases) / sizeof(alpha_voltage_biases[0])];
	for (unsigned int i = 0U;
	     i < sizeof(alpha_voltage_biases) / sizeof(alpha_voltage_biases[0]);
	     ++i) {
		simulation_conditions_t voltage_bias = ideal;
		voltage_bias.voltage_bias_alpha = alpha_voltage_biases[i];
		voltage_bias.voltage_bias_beta = -alpha_voltage_biases[i];
		char scenario[40];
		snprintf(scenario, sizeof(scenario), "voltage-bias-%.0fmV",
			 1000.0f * alpha_voltage_biases[i]);
		voltage_bias_results[i] = run_simulation(
			scenario, SIM_CONSTANT, 100.0f, 0.5f, &voltage_bias);
	}
	simulation_result_t noisy = run_simulation(
		"sensor-noise", SIM_CONSTANT, 100.0f, 0.5f, &sensor_noise);
	simulation_result_t seed_error = run_simulation(
		"seed-offset-15deg-speed-30pct", SIM_CONSTANT, 100.0f,
		0.5f, &seed_offset);
	simulation_result_t encoder_bias = run_simulation(
		"encoder-common-offset-0.25rad", SIM_CONSTANT, 100.0f,
		0.5f, &encoder_offset);
	simulation_result_t encoder_jitter = run_simulation(
		"encoder-angle-noise", SIM_CONSTANT, 100.0f, 0.5f,
		&encoder_noise);
	simulation_result_t resistance_error = run_simulation(
		"R-plus-20pct", SIM_CONSTANT, 100.0f, 0.5f,
		&resistance_plus);
	simulation_result_t resistance_low = run_simulation(
		"R-minus-20pct", SIM_CONSTANT, 100.0f, 0.5f,
		&resistance_minus);
	simulation_result_t inductance_error = run_simulation(
		"L-plus-20pct", SIM_CONSTANT, 100.0f, 0.5f,
		&inductance_plus);
	simulation_result_t inductance_low = run_simulation(
		"L-minus-20pct", SIM_CONSTANT, 100.0f, 0.5f,
		&inductance_minus);
	simulation_result_t flux_error = run_simulation(
		"flux-plus-20pct", SIM_CONSTANT, 100.0f, 0.5f,
		&flux_plus);
	simulation_result_t flux_low = run_simulation(
		"flux-minus-20pct", SIM_CONSTANT, 100.0f, 0.5f,
		&flux_minus);
	simulation_result_t bus_gain_error = run_simulation(
		"voltage-scale-plus-1pct", SIM_CONSTANT, 100.0f, 0.5f,
		&voltage_gain_error);
	simulation_result_t reverse_noise = run_simulation(
		"reverse-noise", SIM_REVERSAL, 0.0f, 1.0f, &sensor_noise);
	simulation_result_t low_speed_noise = run_simulation(
		"12Hz-noise", SIM_CONSTANT, 12.0f, 0.5f, &sensor_noise);
	simulation_result_t low_speed_load_10hz = run_simulation(
		"10.1Hz-load-step-2to5A", SIM_LOAD_STEP, 10.1f, 1.0f, &ideal);
	simulation_result_t low_speed_load_12hz = run_simulation(
		"12Hz-load-step-2to5A", SIM_LOAD_STEP, 12.0f, 1.0f, &ideal);
	simulation_result_t low_speed_load_20hz = run_simulation(
		"20Hz-load-step-2to5A", SIM_LOAD_STEP, 20.0f, 1.0f, &ideal);
	simulation_result_t low_speed_load_noise_10hz = run_simulation(
		"10.1Hz-loaded-noise", SIM_LOAD_STEP, 10.1f, 1.0f,
		&sensor_noise);
	simulation_result_t low_speed_load_noise_12hz = run_simulation(
		"12Hz-loaded-noise", SIM_LOAD_STEP, 12.0f, 1.0f,
		&sensor_noise);
	simulation_result_t low_speed_load_noise_20hz = run_simulation(
		"20Hz-loaded-noise", SIM_LOAD_STEP, 20.0f, 1.0f,
		&sensor_noise);
	simulation_conditions_t low_speed_voltage_bias = ideal;
	low_speed_voltage_bias.voltage_bias_alpha = 0.001f;
	low_speed_voltage_bias.voltage_bias_beta = -0.001f;
	simulation_result_t low_speed_load_bias_10hz = run_simulation(
		"10.1Hz-loaded-1mV-bias", SIM_LOAD_STEP, 10.1f, 1.0f,
		&low_speed_voltage_bias);
	simulation_result_t low_speed_load_bias_12hz = run_simulation(
		"12Hz-loaded-1mV-bias", SIM_LOAD_STEP, 12.0f, 1.0f,
		&low_speed_voltage_bias);
	simulation_result_t low_speed_load_bias_20hz = run_simulation(
		"20Hz-loaded-1mV-bias", SIM_LOAD_STEP, 20.0f, 1.0f,
		&low_speed_voltage_bias);
	simulation_result_t near_gate_noise = run_simulation(
		"10.1Hz-noise", SIM_CONSTANT, 10.1f, 0.5f, &sensor_noise);
	simulation_result_t mid_speed_noise = run_simulation(
		"20Hz-noise", SIM_CONSTANT, 20.0f, 0.5f, &sensor_noise);
	simulation_result_t thirty_hz_noise = run_simulation(
		"30Hz-noise", SIM_CONSTANT, 30.0f, 0.5f, &sensor_noise);
	simulation_result_t missed_one = run_simulation(
		"one-missed-NFO-step", SIM_CONSTANT, 100.0f, 0.5f,
		&one_missed_step);
	simulation_result_t missed_three = run_simulation(
		"three-missed-NFO-steps", SIM_CONSTANT, 100.0f, 0.5f,
		&three_missed_steps);
	simulation_result_t standstill = run_simulation(
		"standstill", SIM_CONSTANT, 0.0f, 0.1f, &ideal);

	check_simulation_quality(&ramp, 0.05f, 0.03f, 0.03f, 0.03f, 0.98f);
	check_simulation_quality(&reversal, 0.06f, 0.03f, 0.03f, 0.03f, 0.98f);
	check_simulation_quality(&loaded, 0.04f, 0.02f, 0.02f, 0.03f, 0.98f);
	check_simulation_quality(&quantization, 0.08f, 0.03f,
				 0.05f, 0.08f, 0.98f);
	check_simulation_quality(&noisy, 0.25f, 0.10f,
				 0.25f, 0.27f, 0.95f);
	check_simulation_quality(&seed_error, 0.55f, 0.12f,
				 0.35f, 0.30f, 0.95f);
	check_simulation_quality(&encoder_jitter, 0.04f, 0.02f,
				 0.02f, 0.03f, 0.95f);
	check_simulation_quality(&resistance_error, 0.10f, 0.03f,
				 0.05f, 0.10f, 0.98f);
	check_simulation_quality(&resistance_low, 0.10f, 0.03f,
				 0.05f, 0.10f, 0.98f);
	check_simulation_quality(&inductance_error, 0.03f, 0.02f,
				 0.02f, 0.03f, 0.98f);
	check_simulation_quality(&inductance_low, 0.03f, 0.02f,
				 0.02f, 0.03f, 0.98f);
	check_simulation_quality(&flux_error, 0.20f, 0.08f,
				 0.17f, 0.22f, 0.98f);
	check_simulation_quality(&flux_low, 0.25f, 0.07f,
				 0.23f, 0.21f, 0.95f);
	check_simulation_quality(&bus_gain_error, 0.10f, 0.04f,
				 0.10f, 0.10f, 0.98f);
	check_simulation_quality(&reverse_noise, 0.45f, 0.15f,
				 0.50f, 0.30f, 0.75f);
	check_simulation_quality(&low_speed_noise, 0.30f, 0.12f,
				 0.40f, 0.30f, 0.75f);
	check_simulation_quality(&low_speed_load_10hz, 0.01f, 0.005f,
				 0.02f, 0.01f, 0.98f);
	check_simulation_quality(&low_speed_load_12hz, 0.01f, 0.005f,
				 0.02f, 0.01f, 0.98f);
	check_simulation_quality(&low_speed_load_20hz, 0.01f, 0.005f,
				 0.02f, 0.01f, 0.98f);
	check_simulation_quality(&low_speed_load_noise_10hz, 0.30f, 0.12f,
				 0.60f, 0.30f, 0.45f);
	check_simulation_quality(&low_speed_load_noise_12hz, 0.30f, 0.12f,
				 0.60f, 0.30f, 0.80f);
	check_simulation_quality(&low_speed_load_noise_20hz, 0.36f, 0.13f,
				 0.50f, 0.30f, 0.85f);
	check_simulation_quality(&missed_one, 0.10f, 0.04f,
				 0.10f, 0.10f, 0.95f);
	check_simulation_quality(&missed_three, 0.15f, 0.06f,
				 0.20f, 0.15f, 0.90f);
	assert(missed_one.missed_steps == 1U);
	assert(missed_three.missed_steps == 3U);
	assert(low_speed_load_10hz.step_failures == 0U);
	assert(low_speed_load_12hz.step_failures == 0U);
	assert(low_speed_load_20hz.step_failures == 0U);
	assert(low_speed_load_noise_10hz.step_failures == 0U);
	assert(low_speed_load_noise_12hz.step_failures == 0U);
	assert(low_speed_load_noise_20hz.step_failures == 0U);
	assert(low_speed_load_bias_10hz.step_failures == 0U);
	assert(low_speed_load_bias_12hz.step_failures == 0U);
	assert(low_speed_load_bias_20hz.step_failures == 0U);
	assert(low_speed_load_bias_10hz.published_valid_angle_violations == 0U);
	assert(low_speed_load_bias_12hz.published_valid_angle_violations == 0U);
	assert(low_speed_load_bias_20hz.published_valid_angle_violations == 0U);
	assert(low_speed_load_bias_10hz.valid_fraction < 0.20f);
	assert(low_speed_load_bias_12hz.valid_fraction < 0.60f);
	assert(low_speed_load_bias_20hz.max_angle_error < 0.16f);
	assert(low_speed_load_bias_20hz.valid_fraction > 0.98f);
	assert(standstill.step_failures == 0U);
	assert(standstill.low_speed_valid_fraction == 0.0f);
	assert(encoder_bias.max_angle_error > 0.24f);
	assert(encoder_bias.valid_fraction < 0.50f);
	assert(voltage_bias_results[0].step_failures == 0U);
	assert(voltage_bias_results[1].step_failures == 0U);
	assert(voltage_bias_results[2].step_failures == 0U);
	assert(voltage_bias_results[3].step_failures == 0U);
	assert(voltage_bias_results[4].step_failures == 0U);
	assert(voltage_bias_results[5].step_failures == 0U);
	assert(voltage_bias_results[6].step_failures == 0U);
	assert(voltage_bias_results[0].max_angle_error < 0.15f);
	assert(voltage_bias_results[4].valid_fraction < 0.20f);
	assert(voltage_bias_results[5].valid_fraction < 0.05f);
	assert(near_gate_noise.published_valid_angle_violations == 0U);
	assert(mid_speed_noise.max_angle_error < PHASE_MATCH_LIMIT_RAD);
	assert(thirty_hz_noise.max_angle_error < PHASE_MATCH_LIMIT_RAD);
	assert(reversal.low_speed_angle_max < 0.10f);
	assert(reversal.low_speed_valid_fraction == 0.0f);
	assert(reversal.reverse_recovery_ms >= 0.0f);
	return 0;
}
