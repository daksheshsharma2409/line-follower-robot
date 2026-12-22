#include "junction.h"

#define SENSOR_COUNT 8U
#define HALF_COUNT   4U

static uint8_t count_black(const uint8_t sensors[8])
{
  uint8_t total = 0U;

  for (uint8_t i = 0U; i < SENSOR_COUNT; i++) {
    if (sensors[i] != 0U) total++;
  }
  return total;
}

/* Crossing bars light at least 3 sensors on each half simultaneously, whereas
 * steep single-sided curves up to ~60 degrees stay concentrated on one side. */
static bool is_crossing_bar(const uint8_t sensors[8])
{
  uint8_t left_count = 0U;
  uint8_t right_count = 0U;

  for (uint8_t i = 0U; i < HALF_COUNT; i++) {
    if (sensors[i] != 0U) left_count++;
    if (sensors[HALF_COUNT + i] != 0U) right_count++;
  }
  return (left_count >= 3U) && (right_count >= 3U);
}

/* A single narrow line under the array, not just touching an outer sensor. */
static bool line_ahead(const uint8_t sensors[8])
{
  uint8_t count = 0U;
  uint8_t groups = 0U;
  bool inner = false;

  for (uint8_t i = 0U; i < SENSOR_COUNT; i++) {
    if (sensors[i] == 0U) continue;
    count++;
    if ((i == 0U) || (sensors[i - 1U] == 0U)) groups++;
    if ((i > 0U) && (i < (SENSOR_COUNT - 1U))) inner = true;
  }
  return inner && (groups == 1U) && (count <= HALF_COUNT);
}

static junction_t enter(junction_state_t state, uint32_t now_ms, uint32_t travel)
{
  return (junction_t){
    .state = state, .state_start_ms = now_ms, .bar_end_travel = travel
  };
}

static junction_t enter_recovery(junction_state_t state, uint32_t now_ms,
                                 uint32_t travel)
{
  junction_t next = enter(state, now_ms, travel);
  next.turn_start_travel = travel;
  next.line_cleared = true;
  return next;
}

/* Which side of centre the line is on, or NONE if it is roughly central. */
static junction_side_t line_side(const uint8_t sensors[8])
{
  int32_t offset = 0;  /* Twice the distance from centre, summed. */
  int32_t count = 0;

  for (int32_t i = 0; i < (int32_t)SENSOR_COUNT; i++) {
    if (sensors[i] == 0U) continue;
    offset += (2 * i) - ((int32_t)SENSOR_COUNT - 1);
    count++;
  }
  /* At least one sensor spacing off centre. */
  if (offset <= (-2 * count)) return (count > 0) ? JUNCTION_SIDE_LEFT : JUNCTION_SIDE_NONE;
  if (offset >= (2 * count)) return JUNCTION_SIDE_RIGHT;
  return JUNCTION_SIDE_NONE;
}

static uint8_t count_up(uint8_t samples)
{
  return (samples < UINT8_MAX) ? (uint8_t)(samples + 1U) : samples;
}

static junction_t crossing_step(junction_t current, const uint8_t sensors[8],
                                uint32_t now_ms, uint32_t travel)
{
  junction_t next = current;

  if ((uint32_t)(now_ms - current.state_start_ms) >= JUNCTION_CROSSING_TIMEOUT_MS) {
    return enter(JUNCTION_STOPPED, now_ms, travel);
  }

  if (is_crossing_bar(sensors) || (count_black(sensors) > HALF_COUNT)) {
    next.ahead_samples = 0U;
    next.bar_end_travel = travel;
    return next;
  }

  next.ahead_samples = line_ahead(sensors) ? count_up(current.ahead_samples) : 0U;
  if (next.ahead_samples >= JUNCTION_AHEAD_SAMPLES) {
    return enter(JUNCTION_FOLLOW, now_ms, travel);
  }
  if ((next.ahead_samples == 0U) &&
      ((uint32_t)(travel - current.bar_end_travel) >= JUNCTION_ADVANCE_COUNTS)) {
    return enter(JUNCTION_STOPPED, now_ms, travel);
  }
  return next;
}

static junction_t turn_step(junction_t current, const uint8_t sensors[8],
                            uint32_t now_ms, uint32_t travel)
{
  uint32_t elapsed_ms = now_ms - current.state_start_ms;
  bool turning_left = current.state == JUNCTION_TURN_LEFT;
  /* Hand control back to PID as soon as the line re-enters S2..S4 (left) or
   * S5..S7 (right) so the robot curves onto it smoothly without overshooting. */
  bool found = turning_left ?
      ((sensors[1] != 0U) || (sensors[2] != 0U) || (sensors[3] != 0U)) :
      ((sensors[4] != 0U) || (sensors[5] != 0U) || (sensors[6] != 0U));

  if (elapsed_ms >= JUNCTION_TURN_TIMEOUT_MS) {
    return enter(JUNCTION_STOPPED, now_ms, travel);
  }
  if (found && current.line_cleared) {
    junction_t next = enter(JUNCTION_FOLLOW, now_ms, travel);
    /* If the line slips away again, keep turning the same way. */
    next.last_side = turning_left ? JUNCTION_SIDE_LEFT : JUNCTION_SIDE_RIGHT;
    next.last_side_ms = now_ms;
    return next;
  }
  return current;
}

static junction_t follow_step(junction_t current, const uint8_t sensors[8],
                              uint32_t now_ms, uint32_t travel)
{
  if (is_crossing_bar(sensors)) {
    return crossing_step(enter(JUNCTION_CROSSING, now_ms, travel),
                         sensors, now_ms, travel);
  }

  junction_t next = current;
  bool white = true;
  for (uint8_t i = 0U; i < SENSOR_COUNT; i++) {
    if (sensors[i] != 0U) white = false;
  }

  if (!white) {
    junction_side_t side = line_side(sensors);
    next.lost_samples = 0U;
    if (side != JUNCTION_SIDE_NONE) {
      next.last_side = side;
      next.last_side_ms = now_ms;
    }
    return next;
  }

  next.lost_samples = count_up(current.lost_samples);
  if ((next.lost_samples == JUNCTION_LOST_SAMPLES) &&
      (current.last_side != JUNCTION_SIDE_NONE) &&
      ((uint32_t)(now_ms - current.last_side_ms) <= JUNCTION_SIDE_MEMORY_MS)) {
    return enter_recovery((current.last_side == JUNCTION_SIDE_LEFT) ?
                          JUNCTION_TURN_LEFT : JUNCTION_TURN_RIGHT,
                          now_ms, travel);
  }
  return next;
}

junction_t junction_step(junction_t current, const uint8_t sensors[8],
                         uint32_t now_ms, uint32_t travel)
{
  switch (current.state) {
    case JUNCTION_CROSSING:
      return crossing_step(current, sensors, now_ms, travel);

    case JUNCTION_TURN_LEFT:
    case JUNCTION_TURN_RIGHT:
      return turn_step(current, sensors, now_ms, travel);

    case JUNCTION_STOPPED:
      return line_ahead(sensors) ? enter(JUNCTION_FOLLOW, now_ms, travel) : current;

    case JUNCTION_FOLLOW:
    default:
      return follow_step(current, sensors, now_ms, travel);
  }
}
