#ifndef JUNCTION_H_
#define JUNCTION_H_

#include <stdbool.h>
#include <stdint.h>

/*
 * Junction logic for 90-degree corners and grid crossings.
 * No HAL calls in here, so it also builds and runs on a PC (see Tests/).
 *
 *   Array sees                Action
 *   left half black           stop the left wheel and swing left at once
 *   right half black          stop the right wheel and swing right at once
 *   both halves black         straight on if the line continues (grid, +),
 *                             otherwise swing towards JUNCTION_T_TURN
 *
 * If the line slips off one side of the array, the robot swings towards that
 * side until it is back. This also finishes a corner that was cut short.
 */

/* ---- Tune these on the robot -------------------------------------------- */

/* Samples (10 ms each) with only one half black before turning. Long enough to
 * tell a corner from a full crossing reached at a slight angle. */
#define JUNCTION_HALF_SAMPLES         3U

/* Encoder counts to drive past a full black bar before deciding that there is
 * no line ahead (T-junction). */
#define JUNCTION_ADVANCE_COUNTS       3U

/* Turn taken at a T-junction: JUNCTION_TURN_LEFT or JUNCTION_TURN_RIGHT. */
#define JUNCTION_T_TURN              JUNCTION_TURN_LEFT

/* ---- Rarely need changing ----------------------------------------------- */

#define JUNCTION_ARM_SAMPLES          2U  /* Samples that confirm a side arm. */
#define JUNCTION_AHEAD_SAMPLES        5U  /* Samples that confirm a line ahead. */
#define JUNCTION_CROSSING_TIMEOUT_MS  1000U
#define JUNCTION_TURN_MIN_COUNTS      6U    /* Ignore the line until a corner turn
                                             * has turned this far. */
#define JUNCTION_LOST_SAMPLES         2U    /* White samples that mean "line lost". */
#define JUNCTION_SIDE_MEMORY_MS       500U  /* How long the exit side is trusted. */
#define JUNCTION_TURN_TIMEOUT_MS      1500U

typedef enum {
  JUNCTION_FOLLOW = 0,   /* Normal PID line following. */
  JUNCTION_CROSSING,     /* On or just past a bar: drive straight and decide. */
  JUNCTION_TURN_LEFT,    /* Swing left until the new line is found. */
  JUNCTION_TURN_RIGHT,   /* Swing right until the new line is found. */
  JUNCTION_STOPPED       /* Gave up: wait to be put back on a line. */
} junction_state_t;

typedef enum {
  JUNCTION_SIDE_NONE = 0,
  JUNCTION_SIDE_LEFT,
  JUNCTION_SIDE_RIGHT
} junction_side_t;

typedef struct {
  junction_state_t state;
  uint32_t state_start_ms;
  uint32_t bar_end_travel;
  uint8_t left_samples;
  uint8_t right_samples;
  uint8_t ahead_samples;
  uint8_t lost_samples;
  uint32_t turn_start_travel;
  uint32_t turn_min_counts;
  bool line_cleared;           /* The old line has left the centre sensors. */
  junction_side_t last_side;   /* Side the line was last seen on. */
  uint32_t last_side_ms;
} junction_t;

/* Call once per control period. sensors[0] = S1 = left, 1 = black.
 * travel is a running encoder count. Returns the updated junction. */
junction_t junction_step(junction_t current, const uint8_t sensors[8],
                         uint32_t now_ms, uint32_t travel);

#endif /* JUNCTION_H_ */
