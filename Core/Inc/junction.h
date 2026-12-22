#ifndef JUNCTION_H_
#define JUNCTION_H_

#include <stdbool.h>
#include <stdint.h>

/*
 * Crossing and line-recovery state machine.
 * No HAL calls in here, so it also builds and runs on a PC (see Tests/).
 *
 *   Array sees                     Action
 *   both halves black (>=3 each)   drive straight until line_ahead resumes,
 *                                  or stop if no line reappears
 *   single-half curve              stay in JUNCTION_FOLLOW for smooth carving
 *   all white after edge bias      roll-arc recover toward last_side until the
 *                                  line re-enters S2..S4 (left) or S5..S7 (right)
 */

/* ---- Tune these on the robot -------------------------------------------- */

/* Encoder counts to drive past a crossing bar before stopping if no line
 * appears ahead. */
#define JUNCTION_ADVANCE_COUNTS       3U

/* ---- Rarely need changing ----------------------------------------------- */

#define JUNCTION_AHEAD_SAMPLES        3U  /* Samples that confirm a line ahead. */
#define JUNCTION_CROSSING_TIMEOUT_MS  1000U
#define JUNCTION_LOST_SAMPLES         2U    /* White samples that mean "line lost". */
#define JUNCTION_SIDE_MEMORY_MS       500U  /* How long the exit side is trusted. */
#define JUNCTION_TURN_TIMEOUT_MS      1500U

typedef enum {
  JUNCTION_FOLLOW = 0,   /* Normal curve-carving PID line following. */
  JUNCTION_CROSSING,     /* On or just past a crossing bar: drive straight. */
  JUNCTION_TURN_LEFT,    /* Soft rolling-arc left recovery until line returns. */
  JUNCTION_TURN_RIGHT,   /* Soft rolling-arc right recovery until line returns. */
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
  bool line_cleared;           /* True once recovery starts from white. */
  junction_side_t last_side;   /* Side the line was last seen on. */
  uint32_t last_side_ms;
} junction_t;

/* Call once per control period. sensors[0] = S1 = left, 1 = black.
 * travel is a running encoder count. Returns the updated junction. */
junction_t junction_step(junction_t current, const uint8_t sensors[8],
                         uint32_t now_ms, uint32_t travel);

#endif /* JUNCTION_H_ */
