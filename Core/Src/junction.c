#include "junction.h"

#define SENSOR_COUNT 8U
#define HALF_COUNT   4U

static bool all_black(const uint8_t sensors[8], uint8_t first, uint8_t count)
{
  for (uint8_t i = first; i < (uint8_t)(first + count); i++) {
    if (sensors[i] == 0U) return false;
  }
  return true;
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

static junction_t enter_turn(junction_state_t state, uint32_t min_counts,
                             uint32_t now_ms, uint32_t travel)
{
  junction_t next = enter(state, now_ms, travel);
  next.turn_start_travel = travel;
  next.turn_min_counts = min_counts;
  next.line_cleared = min_counts == 0U;  /* Recovery starts with no line. */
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

static junction_state_t choose_turn(junction_t junction)
{
  bool left = junction.left_samples >= JUNCTION_ARM_SAMPLES;
  bool right = junction.right_samples >= JUNCTION_ARM_SAMPLES;

  if (left && right) return JUNCTION_T_TURN;
  if (left) return JUNCTION_TURN_LEFT;
  if (right) return JUNCTION_TURN_RIGHT;
  return JUNCTION_STOPPED;
}

static junction_t crossing_step(junction_t current, const uint8_t sensors[8],
                                uint32_t now_ms, uint32_t travel)
{
  junction_t next = current;
  bool left_arm = all_black(sensors, 0U, HALF_COUNT);
  bool right_arm = all_black(sensors, HALF_COUNT, HALF_COUNT);

  if ((uint32_t)(now_ms - current.state_start_ms) >= JUNCTION_CROSSING_TIMEOUT_MS) {
    return enter(JUNCTION_STOPPED, now_ms, travel);
  }

  if (left_arm || right_arm) {
    if (left_arm) next.left_samples = count_up(current.left_samples);
    if (right_arm) next.right_samples = count_up(current.right_samples);
    next.ahead_samples = 0U;
    next.bar_end_travel = travel;

    /* Only one half black: a corner. Turn here, do not drive past the line. */
    if ((next.left_samples == 0U) || (next.right_samples == 0U)) {
      if ((next.left_samples + next.right_samples) >= JUNCTION_HALF_SAMPLES) {
        return enter_turn(choose_turn(next), JUNCTION_TURN_MIN_COUNTS,
                          now_ms, travel);
      }
    }
    return next;
  }

  next.ahead_samples = line_ahead(sensors) ? count_up(current.ahead_samples) : 0U;
  if (next.ahead_samples >= JUNCTION_AHEAD_SAMPLES) {
    return enter(JUNCTION_FOLLOW, now_ms, travel);
  }
  /* Never turn while a possible line ahead is still being confirmed. */
  if ((next.ahead_samples == 0U) &&
      ((uint32_t)(travel - current.bar_end_travel) >= JUNCTION_ADVANCE_COUNTS)) {
    return enter_turn(choose_turn(next), JUNCTION_TURN_MIN_COUNTS, now_ms, travel);
  }
  return next;
}

static junction_t turn_step(junction_t current, const uint8_t sensors[8],
                            uint32_t now_ms, uint32_t travel)
{
  uint32_t elapsed_ms = now_ms - current.state_start_ms;
  /* The line sweeps in from the turning side. A corner turn runs until the
   * line reaches the far side of centre, or it ends about 10 degrees short.
   * Recovery (no minimum turn) is a small correction, so it stops earlier. */
  bool corner = current.turn_min_counts > 0U;
  bool left_of_centre = (sensors[2] != 0U) || (sensors[3] != 0U);
  bool right_of_centre = (sensors[4] != 0U) || (sensors[5] != 0U);
  bool turning_left = current.state == JUNCTION_TURN_LEFT;
  bool found = (turning_left == corner) ? right_of_centre : left_of_centre;

  if (elapsed_ms >= JUNCTION_TURN_TIMEOUT_MS) {
    return enter(JUNCTION_STOPPED, now_ms, travel);
  }
  if (!found && !current.line_cleared) {
    junction_t next = current;
    next.line_cleared = true;
    return next;
  }
  if (found && current.line_cleared &&
      ((uint32_t)(travel - current.turn_start_travel) >= current.turn_min_counts)) {
    junction_t next = enter(JUNCTION_FOLLOW, now_ms, travel);
    /* If the line slips away again, keep turning the same way. */
    next.last_side = (current.state == JUNCTION_TURN_LEFT) ?
        JUNCTION_SIDE_LEFT : JUNCTION_SIDE_RIGHT;
    next.last_side_ms = now_ms;
    return next;
  }
  return current;
}

static junction_t follow_step(junction_t current, const uint8_t sensors[8],
                              uint32_t now_ms, uint32_t travel)
{
  if (all_black(sensors, 0U, HALF_COUNT) ||
      all_black(sensors, HALF_COUNT, HALF_COUNT)) {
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
    return enter_turn((current.last_side == JUNCTION_SIDE_LEFT) ?
                      JUNCTION_TURN_LEFT : JUNCTION_TURN_RIGHT,
                      0U, now_ms, travel);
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
