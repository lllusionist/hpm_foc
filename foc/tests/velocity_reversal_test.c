#include "foc_ctrl.h"
#include "encoder.h"
#include "foc_task.h"

#include <assert.h>

tConfig Config;
volatile foc_data_t FOC;
volatile tEncoder encoder;

static float measured_speed;
static bool reversal_bridge;
static bool encoder_bridge;

tFSMState foc_get_stage(void) { return RUN; }
bool foc_sensorless_active(void) { return true; }
bool foc_sensorless_nfo_active(void) { return true; }
bool foc_sensorless_nfo_acquiring(void) { return false; }
bool foc_sensorless_nfo_settling(void) { return false; }
bool foc_sensorless_override_idq(void) { return false; }
bool foc_sensorless_reversal_active(void) { return reversal_bridge; }
bool foc_sensorless_reversal_uses_encoder(void) { return encoder_bridge; }
float foc_sensorless_speed_rps(void) { return measured_speed; }
void CONFIG_apply_motor_profile(int32_t profile) { (void)profile; }
uint8_t CONFIG_save_to_flash(void) { return 0U; }
void config_init(void) {}
void FOC_update_current_ctrl_gain(float bw) { (void)bw; }

static void prepare(float direction)
{
	Config = (tConfig){
		.current_limit = 8.0f,
		.velocity_limit = 40.0f,
		.velocity_ramp_rate = 50.0f,
		.protect_over_voltage = 28.0f,
		.vel_p_gain = 0.66f,
		.vel_i_gain = 20.8f,
		.friction_break_a = 0.12f,
		.friction_move_a = 0.08f,
	};
	FOC = (foc_data_t){.is_armed = true, .Vbus = 24.0f};
	Controller = (tController){
		.ctrl_mode = CONTROL_MODE_VELOCITY_RAMP,
		.motor_profile_pending = -1,
	};
	CONTROLLER_reset();
	CONTROLLER_set_friction_ff(true);
	measured_speed = 3.0f * direction;
	Controller.input_velocity = measured_speed;
	Controller.vel_setpoint = measured_speed;
	Controller.vel_integrator = 1.1f * direction;
	FOC.Iq = 1.2f * direction;
	FOC.Iq_set = FOC.Iq;
	reversal_bridge = false;
	encoder_bridge = false;
}

static void check_linear_reversal(float direction)
{
	prepare(direction);
	reversal_bridge = true;
	Controller.input_velocity = -3.0f * direction;
	for (unsigned tick = 1U; tick <= 610U; ++tick) {
		/* The phase observer can relock before the speed ramp finishes. */
		if (tick == 490U)
			reversal_bridge = false;
		CONTROLLER_loop();
		if (tick == 1U)
			assert(FOC.Iq_set * direction < 0.0f);
		float expected = fmaxf(-3.0f, 3.0f - 0.01f * tick);
		assert(fabsf(Controller.vel_setpoint - expected * direction) < 0.0001f);
		measured_speed = Controller.vel_setpoint;
		FOC.Iq = FOC.Iq_set;
	}

	/* The next same-direction change uses the normal NFO rate again. */
	Controller.input_velocity = -4.0f * direction;
	CONTROLLER_loop();
	assert(fabsf(Controller.vel_setpoint + 3.001f * direction) < 0.0001f);
}

static void check_regenerative_braking(float direction)
{
	prepare(direction);
	reversal_bridge = true;
	Controller.input_velocity = -3.0f * direction;
	for (unsigned tick = 0U; tick < 120U; ++tick)
		CONTROLLER_loop();
	assert(FOC.Iq_set * direction < -0.8f);
	FOC.Vbus = 27.95f;
	CONTROLLER_loop();
	assert(FOC.Iq_set * direction <= 0.0f && fabsf(FOC.Iq_set) <= 0.41f);
	FOC.Vbus = 28.0f;
	CONTROLLER_loop();
	assert(FOC.Iq_set == 0.0f);
}

static void check_retarget_during_reversal(void)
{
	prepare(1.0f);
	reversal_bridge = true;
	measured_speed = 2.35f;
	Controller.input_velocity = -3.0f;
	CONTROLLER_loop();
	assert(fabsf(Controller.vel_setpoint - 2.34f) < 0.0001f);
	assert(FOC.Iq_set < 0.0f);

	measured_speed = -1.0f;
	Controller.input_velocity = 3.0f;
	CONTROLLER_loop();
	assert(fabsf(Controller.vel_setpoint + 0.99f) < 0.0001f);
	assert(FOC.Iq_set > 0.0f);
}

static float zero_crossing_current(bool use_encoder)
{
	prepare(1.0f);
	Config.pole_pairs = 14;
	Config.calib_current = 3.0f;
	FOC.Iq_filt = 0.8f;
	reversal_bridge = true;
	encoder_bridge = use_encoder;
	Controller.input_velocity = -3.0f;
	for (unsigned tick = 0U; tick < 310U && Controller.vel_setpoint > 0.0f;
	     ++tick) {
		measured_speed = Controller.vel_setpoint;
		CONTROLLER_loop();
	}
	assert(Controller.vel_setpoint <= 0.0f);
	measured_speed = 0.0f;
	CONTROLLER_loop();
	return FOC.Iq_set;
}

static void check_nfo_current_control(float direction)
{
	prepare(direction);
	Config.current_ramp_rate = 200.0f;
	Controller.ctrl_mode = CONTROL_MODE_CURRENT_RAMP;
	Controller.input_velocity = -25.0f * direction;
	Controller.input_current_buffer = 1.5f * direction;
	CONTROLLER_sync_callback();
	CONTROLLER_loop();
	assert(fabsf(FOC.Iq_set - 0.04f * direction) < 0.0001f);
	assert(Controller.vel_integrator == 0.0f);
	for (unsigned tick = 0U; tick < 40U; ++tick)
		CONTROLLER_loop();
	assert(fabsf(FOC.Iq_set - 1.5f * direction) < 0.0001f);

	/* Negative torque can brake while the rotor still turns forward. */
	Controller.input_current_buffer = -1.5f * direction;
	CONTROLLER_sync_callback();
	for (unsigned tick = 0U; tick < 80U; ++tick)
		CONTROLLER_loop();
	assert(fabsf(FOC.Iq_set + 1.5f * direction) < 0.0001f);
	FOC.Vbus = 27.95f;
	CONTROLLER_loop();
	assert(FOC.Iq_set * direction < 0.0f && fabsf(FOC.Iq_set) <= 0.41f);
	assert(Controller.vel_integrator == 0.0f);
}

int main(void)
{
	check_linear_reversal(1.0f);
	check_linear_reversal(-1.0f);
	check_regenerative_braking(1.0f);
	check_regenerative_braking(-1.0f);
	check_retarget_during_reversal();
	float iq_with_encoder = zero_crossing_current(true);
	float iq_with_model = zero_crossing_current(false);
	assert(iq_with_encoder < iq_with_model - 0.8f);
	check_nfo_current_control(1.0f);
	check_nfo_current_control(-1.0f);
	return 0;
}
