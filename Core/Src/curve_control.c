#include "curve_control.h"

#define CURVE_CENTER_POSITION  3.5f
#define CURVE_MAX_ACTIVE       6U

float curve_clamp_float(float value, float minimum, float maximum)
{
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
}

bool curve_line_position(const uint8_t sensors[8], float *position)
{
  uint8_t count = 0U;
  uint8_t groups = 0U;
  uint16_t sum = 0U;

  for (uint8_t i = 0U; i < 8U; i++) {
    if (sensors[i] == 0U) continue;
    count++;
    sum += i;
    if ((i == 0U) || (sensors[i - 1U] == 0U)) groups++;
  }

  if ((count == 0U) || (count > CURVE_MAX_ACTIVE) || (groups != 1U)) {
    return false;
  }
  *position = (float)sum / (float)count;
  return true;
}

void curve_pid_reset(curve_pid_state_t *state)
{
  state->integral = 0.0f;
  state->previous_error = 0.0f;
  state->derivative_filtered = 0.0f;
  state->previous_error_valid = false;
}

curve_output_t curve_pid_step(curve_pid_state_t *state, float line_position,
                              float dt_s)
{
  float error = line_position - CURVE_CENTER_POSITION;
  float derivative = 0.0f;

  if (dt_s > 0.0f) {
    state->integral = curve_clamp_float(state->integral + error * dt_s,
                                        -CURVE_PID_INTEGRAL_LIMIT,
                                        CURVE_PID_INTEGRAL_LIMIT);
    if (state->previous_error_valid) {
      derivative = (error - state->previous_error) / dt_s;
    }
  }
  state->derivative_filtered +=
      CURVE_D_FILTER * (derivative - state->derivative_filtered);

  float abs_error = (error < 0.0f) ? -error : error;
  float steering = curve_clamp_float(
      (CURVE_LINE_KP * error) +
      (CURVE_LINE_CURVE_KP * error * abs_error) +
      (CURVE_LINE_KI * state->integral) +
      (CURVE_LINE_KD * state->derivative_filtered),
      -CURVE_CORRECTION_LIMIT, CURVE_CORRECTION_LIMIT);

  float edge_ratio = curve_clamp_float(abs_error / CURVE_CENTER_POSITION,
                                       0.0f, 1.0f);
  float base_duty = CURVE_BASE_DUTY - (CURVE_SPEED_DROP * edge_ratio);

  state->previous_error = error;
  state->previous_error_valid = true;

  return (curve_output_t){
    .error = error,
    .base_duty = base_duty,
    .steering = steering,
    .left_target = curve_clamp_float(base_duty + steering, 0.0f, CURVE_MAX_DUTY),
    .right_target = curve_clamp_float(base_duty - steering, 0.0f, CURVE_MAX_DUTY)
  };
}

bool curve_encoder_trim_allowed(float line_error)
{
  float abs_error = (line_error < 0.0f) ? -line_error : line_error;
  return abs_error <= CURVE_ENCODER_TRIM_MAX_ERROR;
}

void curve_encoder_trim_reset(curve_encoder_state_t *state, float *correction)
{
  state->integral = 0.0f;
  state->previous_error = 0.0f;
  if (correction != 0) *correction = 0.0f;
}

void curve_encoder_trim_update(curve_encoder_state_t *state,
                               float *correction, float line_error,
                               float target_duty, float base_duty,
                               float target_rpm, float feedback_rpm,
                               float dt_s, float kp, float ki, float kd,
                               float output_limit)
{
  if (!curve_encoder_trim_allowed(line_error)) {
    curve_encoder_trim_reset(state, correction);
    return;
  }

  if ((dt_s <= 0.0f) || (dt_s > 0.2f)) dt_s = 0.01f;

  float target = (base_duty > 0.0f) ? (target_rpm * target_duty / base_duty) : 0.0f;
  float error = target - feedback_rpm;
  state->integral = curve_clamp_float(state->integral + error * dt_s,
                                      -CURVE_ENCODER_INTEGRAL_LIMIT,
                                      CURVE_ENCODER_INTEGRAL_LIMIT);
  float derivative = (error - state->previous_error) / dt_s;
  state->previous_error = error;

  *correction = curve_clamp_float((kp * error) +
                                  (ki * state->integral) +
                                  (kd * derivative),
                                  -output_limit, output_limit);
}
