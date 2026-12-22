#ifndef CURVE_CONTROL_H_
#define CURVE_CONTROL_H_

#include <stdbool.h>
#include <stdint.h>

/* Adaptive curve-carving line-following parameters (zero HAL dependencies). */
#define CURVE_BASE_DUTY           85.0f
#define CURVE_SPEED_DROP          25.0f
#define CURVE_MAX_DUTY            100.0f
#define CURVE_CORRECTION_LIMIT    45.0f

#define CURVE_LINE_KP             5.0f
#define CURVE_LINE_CURVE_KP       2.5f
#define CURVE_LINE_KI             0.04f
#define CURVE_LINE_KD             1.27f
#define CURVE_PID_INTEGRAL_LIMIT  10.0f
#define CURVE_D_FILTER            0.25f

typedef struct {
  float integral;
  float previous_error;
  float derivative_filtered;
  bool previous_error_valid;
} curve_pid_state_t;

typedef struct {
  float error;
  float base_duty;
  float steering;
  float left_target;
  float right_target;
} curve_output_t;

float curve_clamp_float(float value, float minimum, float maximum);
bool curve_line_position(const uint8_t sensors[8], float *position);
void curve_pid_reset(curve_pid_state_t *state);
curve_output_t curve_pid_step(curve_pid_state_t *state, float line_position,
                              float dt_s);

#endif /* CURVE_CONTROL_H_ */
