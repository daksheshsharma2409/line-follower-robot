/* PC tests for curve position and adaptive steering math. Run from project root:
 *   cc -std=c11 -Wall -Wextra -ICore/Inc Tests/test_curve_control.c \
 *      Core/Src/curve_control.c -lm -o /tmp/test_curve_control && /tmp/test_curve_control
 */
#include "curve_control.h"

#include <math.h>
#include <stdio.h>

static int failures = 0;

static void check(const char *name, bool ok)
{
  if (!ok) failures++;
  printf("%s %s\n", ok ? "ok  " : "FAIL", name);
}

static bool near(float a, float b)
{
  return fabsf(a - b) < 0.001f;
}

static void pattern_to_sensors(const char *pattern, uint8_t sensors[8])
{
  for (int i = 0; i < 8; i++) sensors[i] = (uint8_t)(pattern[i] == '1');
}

int main(void)
{
  uint8_t sensors[8];
  float pos = -1.0f;

  pattern_to_sensors("00011000", sensors);
  check("centered 2-sensor line valid", curve_line_position(sensors, &pos) && near(pos, 3.5f));

  pattern_to_sensors("11111100", sensors);
  check("steep 6-sensor bend valid", curve_line_position(sensors, &pos) && near(pos, 2.5f));

  pattern_to_sensors("11111110", sensors);
  pos = 42.0f;
  check("7-sensor bar rejected without overwriting pos",
        !curve_line_position(sensors, &pos) && near(pos, 42.0f));

  pattern_to_sensors("10000001", sensors);
  check("split group rejected", !curve_line_position(sensors, &pos));

  pattern_to_sensors("00000000", sensors);
  check("all white rejected", !curve_line_position(sensors, &pos));

  curve_pid_state_t state = {0};
  curve_output_t out = curve_pid_step(&state, 3.5f, 0.01f);
  check("centered error is zero and base duty stays 85",
        near(out.error, 0.0f) && near(out.base_duty, 85.0f) &&
        near(out.left_target, 85.0f) && near(out.right_target, 85.0f));

  curve_pid_reset(&state);
  out = curve_pid_step(&state, 3.0f, 0.01f);
  check("near-center step steers gently left without big slowdown",
        near(out.error, -0.5f) && (fabsf(out.steering) < 6.0f) &&
        (out.base_duty > 80.0f) && (out.left_target < out.right_target));

  curve_pid_reset(&state);
  out = curve_pid_step(&state, 0.0f, 0.01f);
  check("far-left edge slows to 60 and carves at 15/100",
        near(out.base_duty, 60.0f) && near(out.steering, -45.0f) &&
        near(out.left_target, 15.0f) && near(out.right_target, 100.0f));

  curve_pid_reset(&state);
  out = curve_pid_step(&state, 7.0f, 0.01f);
  check("far-right edge slows to 60 and carves at 100/15",
        near(out.base_duty, 60.0f) && near(out.steering, 45.0f) &&
        near(out.left_target, 100.0f) && near(out.right_target, 15.0f));

  /* Medium ~45-degree bend (position 1.5, error -2.0) carves around ~91/51. */
  curve_pid_reset(&state);
  out = curve_pid_step(&state, 1.5f, 0.01f);
  check("medium bend slows smoothly and widens wheel differential",
        (out.base_duty > 69.0f) && (out.base_duty < 72.0f) &&
        (out.left_target < 55.0f) && (out.right_target > 88.0f));

  /* Integral clamp and non-positive dt guard stay finite and bounded. */
  for (int i = 0; i < 1000; i++) {
    out = curve_pid_step(&state, 7.0f, 0.05f);
  }
  out = curve_pid_step(&state, 7.0f, 0.0f);
  check("integral clamped and outputs stay within [0, 100]",
        (state.integral <= 10.001f) && (state.integral >= -10.001f) &&
        (out.left_target >= 0.0f) && (out.left_target <= 100.0f) &&
        (out.right_target >= 0.0f) && (out.right_target <= 100.0f));

  curve_pid_reset(&state);
  check("reset clears all PID state",
        near(state.integral, 0.0f) && near(state.previous_error, 0.0f) &&
        near(state.derivative_filtered, 0.0f) && !state.previous_error_valid);

  /* Encoder trim is active when near straight, cleared on curves to avoid windup/skew. */
  check("encoder trim allowed within 1 sensor of center",
        curve_encoder_trim_allowed(0.0f) && curve_encoder_trim_allowed(-1.0f) &&
        curve_encoder_trim_allowed(1.0f) && !curve_encoder_trim_allowed(-1.5f) &&
        !curve_encoder_trim_allowed(2.0f));

  curve_encoder_state_t enc = {0};
  float trim = 0.0f;
  curve_encoder_trim_update(&enc, &trim, 0.5f, 85.0f, 85.0f, 120.0f, 100.0f,
                            0.1f, 0.020f, 0.010f, 0.0f, 35.0f);
  check("straight mismatch produces positive encoder trim and integral",
        (trim > 0.0f) && (enc.integral > 0.0f));

  curve_encoder_trim_update(&enc, &trim, -3.5f, 15.0f, 85.0f, 120.0f, 120.0f,
                            0.1f, 0.020f, 0.010f, 0.0f, 35.0f);
  check("curve clears encoder trim and integral so crossings start straight",
        near(trim, 0.0f) && near(enc.integral, 0.0f) &&
        near(enc.previous_error, 0.0f));

  printf("%d failure(s)\n", failures);
  return failures == 0 ? 0 : 1;
}
