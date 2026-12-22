/* PC tests for the junction logic. Run from the project root:
 *   cc -std=c11 -Wall -Wextra -ICore/Inc Tests/test_junction.c \
 *      Core/Src/junction.c -o /tmp/test_junction && /tmp/test_junction
 */
#include "junction.h"

#include <stdio.h>

#define TICK_MS 10U

static int failures = 0;

typedef struct {
  junction_t junction;
  uint32_t now;
  uint32_t travel;
} rig_t;

/* Feed one pattern ("00011000", S1 first) for a number of 10 ms ticks. */
static rig_t feed(rig_t rig, const char *pattern, uint32_t ticks,
                  uint32_t counts_per_tick)
{
  uint8_t sensors[8];
  for (int i = 0; i < 8; i++) sensors[i] = (uint8_t)(pattern[i] == '1');
  for (uint32_t t = 0U; t < ticks; t++) {
    rig.now += TICK_MS;
    rig.travel += counts_per_tick;
    rig.junction = junction_step(rig.junction, sensors, rig.now, rig.travel);
  }
  return rig;
}

static void expect(const char *name, rig_t rig, junction_state_t want)
{
  bool ok = rig.junction.state == want;
  if (!ok) failures++;
  printf("%s %s (state %d, want %d)\n", ok ? "ok  " : "FAIL", name,
         (int)rig.junction.state, (int)want);
}

static rig_t past_bar(const char *bar, const char *after)
{
  rig_t rig = feed((rig_t){0}, "00011000", 5U, 1U);
  rig = feed(rig, bar, 5U, 1U);
  return feed(rig, after, JUNCTION_ADVANCE_COUNTS + JUNCTION_AHEAD_SAMPLES, 1U);
}

int main(void)
{
  rig_t rig;
  const char *const line_patterns[] = {
    "00011000", "11000000", "11100000", "00000111", "00000001", "00111100"
  };
  for (unsigned i = 0U; i < sizeof line_patterns / sizeof line_patterns[0]; i++)
    expect(line_patterns[i], feed((rig_t){0}, line_patterns[i], 20U, 1U),
           JUNCTION_FOLLOW);
  expect("white alone leaves the main loop in charge",
         feed((rig_t){0}, "00000000", 20U, 1U), JUNCTION_FOLLOW);

  expect("left half starts a crossing",
         feed((rig_t){0}, "11111000", 1U, 1U), JUNCTION_CROSSING);
  expect("right half starts a crossing",
         feed((rig_t){0}, "00001111", 1U, 1U), JUNCTION_CROSSING);
  expect("full array starts a crossing",
         feed((rig_t){0}, "11111111", 1U, 1U), JUNCTION_CROSSING);
  expect("skewed bar 01111110 starts a crossing",
         feed((rig_t){0}, "01111110", 1U, 1U), JUNCTION_CROSSING);

  expect("left corner", past_bar("11111000", "00000000"), JUNCTION_TURN_LEFT);
  expect("right corner", past_bar("00011111", "00000000"), JUNCTION_TURN_RIGHT);
  expect("T-junction", past_bar("11111111", "00000000"), JUNCTION_T_TURN);
  expect("grid crossing", past_bar("11111111", "00011000"), JUNCTION_FOLLOW);

  /* Brief half-black curve that narrows back to a line returns smoothly. */
  rig = feed((rig_t){0}, "11110000", 2U, 1U);
  expect("brief half-black stays in confirmation", rig, JUNCTION_CROSSING);
  rig = feed(rig, "01100000", JUNCTION_AHEAD_SAMPLES, 1U);
  expect("curve narrowing back to line returns to follow", rig, JUNCTION_FOLLOW);

  /* Skewed crossing with trailing wide edge exits cleanly to follow. */
  rig = feed((rig_t){0}, "11111000", 2U, 1U);
  rig = feed(rig, "11111110", 2U, 1U);
  rig = feed(rig, "00111111", 2U, 1U);
  rig = feed(rig, "00011111", 2U, 1U);
  expect("skewed trailing crossing stays in crossing", rig, JUNCTION_CROSSING);
  rig = feed(rig, "00011000", JUNCTION_AHEAD_SAMPLES, 1U);
  expect("skewed trailing crossing returns to follow", rig, JUNCTION_FOLLOW);

  rig = feed((rig_t){0}, "11111000", JUNCTION_HALF_SAMPLES - 1U, 1U);
  expect("half black is confirmed first", rig, JUNCTION_CROSSING);
  expect("left half black turns left on the spot", feed(rig, "11111000", 1U, 1U),
         JUNCTION_TURN_LEFT);
  expect("right half black turns right on the spot",
         feed((rig_t){0}, "00011111", JUNCTION_HALF_SAMPLES, 1U),
         JUNCTION_TURN_RIGHT);

  rig = feed((rig_t){0}, "11111000", JUNCTION_HALF_SAMPLES - 1U, 1U);
  rig = feed(rig, "11111111", 3U, 1U);
  rig = feed(rig, "00001111", 3U, 1U);
  rig = feed(rig, "00000000", JUNCTION_ADVANCE_COUNTS + 1U, 1U);
  expect("T-junction reached at an angle", rig, JUNCTION_T_TURN);

  rig = feed((rig_t){0}, "00011111", JUNCTION_HALF_SAMPLES - 1U, 1U);
  rig = feed(rig, "11111111", 1U, 1U);
  rig = feed(rig, "00000000", JUNCTION_ADVANCE_COUNTS + 1U, 1U);
  expect("one noisy sample does not add an arm", rig, JUNCTION_TURN_RIGHT);

  rig = feed((rig_t){0}, "11111111", 5U, 1U);
  rig = feed(rig, "00011000", 2U, 1U);
  rig = feed(rig, "00000000", JUNCTION_ADVANCE_COUNTS + 1U, 1U);
  expect("bar edge is not mistaken for a line ahead", rig, JUNCTION_T_TURN);

  rig = past_bar("11111000", "00000000");
  rig = feed((rig_t){0}, "11111000", JUNCTION_HALF_SAMPLES, 1U);
  rig = feed(rig, "00000000", 1U, 1U);
  expect("line ignored until the turn has gone far enough",
         feed(rig, "00011000", 2U, 1U), JUNCTION_TURN_LEFT);
  expect("old line ignored until it has left the centre",
         feed(feed((rig_t){0}, "11111000", JUNCTION_HALF_SAMPLES, 1U),
              "00011000", 30U, 1U), JUNCTION_TURN_LEFT);
  rig = feed(rig, "00000000", 20U, 1U);
  rig = feed(rig, "11000000", 3U, 1U);
  expect("pivot continues while line is at the edge", rig, JUNCTION_TURN_LEFT);
  rig = feed(rig, "00110000", 2U, 1U);
  expect("left pivot continues just short of centre", rig, JUNCTION_TURN_LEFT);
  expect("left pivot ends at the centre", feed(rig, "00011000", 1U, 1U),
         JUNCTION_FOLLOW);

  rig = feed(past_bar("00011111", "00000000"), "00000000", 20U, 1U);
  rig = feed(rig, "00001100", 2U, 1U);
  expect("right pivot continues just short of centre", rig, JUNCTION_TURN_RIGHT);
  expect("right pivot ends at the centre", feed(rig, "00011000", 1U, 1U),
         JUNCTION_FOLLOW);

  rig = feed(past_bar("11111000", "00000000"), "00000000", 200U, 1U);
  expect("pivot that finds nothing stops", rig, JUNCTION_STOPPED);
  expect("stays stopped on white", feed(rig, "00000000", 50U, 0U),
         JUNCTION_STOPPED);
  expect("stays stopped on black", feed(rig, "11111111", 50U, 0U),
         JUNCTION_STOPPED);
  expect("resumes on a line", feed(rig, "00011000", 5U, 0U), JUNCTION_FOLLOW);

  expect("endless black stops", feed((rig_t){0}, "11111111", 150U, 1U),
         JUNCTION_STOPPED);
  rig = feed((rig_t){0}, "11111111", 5U, 0U);
  expect("dead encoders stop instead of driving off",
         feed(rig, "00000000", 150U, 0U), JUNCTION_STOPPED);

  rig = feed(feed((rig_t){0}, "00011000", 5U, 1U), "11000000", 2U, 1U);
  expect("line lost on the left pivots left", feed(rig, "00000000", 2U, 1U),
         JUNCTION_TURN_LEFT);
  expect("a single white sample is not a lost line",
         feed(rig, "00000000", 1U, 1U), JUNCTION_FOLLOW);
  rig = feed(feed(rig, "00000000", 2U, 1U), "10000000", 1U, 1U);
  expect("recovery stays active on outer edge S1", rig, JUNCTION_TURN_LEFT);
  expect("left recovery ends as soon as S2..S4 see line",
         feed(rig, "01000000", 1U, 1U), JUNCTION_FOLLOW);
  rig = feed(feed((rig_t){0}, "00011000", 5U, 1U), "00000011", 2U, 1U);
  expect("line lost on the right pivots right", feed(rig, "00000000", 2U, 1U),
         JUNCTION_TURN_RIGHT);
  expect("right recovery ends as soon as S5..S7 see line",
         feed(feed(rig, "00000000", 2U, 1U), "00000010", 1U, 1U),
         JUNCTION_FOLLOW);
  rig = feed(rig, "00011000", 60U, 1U);
  expect("line that ends at the centre does not pivot",
         feed(rig, "00000000", 20U, 1U), JUNCTION_FOLLOW);

  rig = feed(past_bar("11111000", "00000000"), "00000000",
             JUNCTION_TURN_MIN_COUNTS, 1U);
  rig = feed(rig, "00011000", 1U, 1U);
  expect("corner cut short resumes turning left", feed(rig, "00000000", 2U, 1U),
         JUNCTION_TURN_LEFT);

  rig = feed((rig_t){0}, "11111111", 5U, 1U);
  rig = feed(rig, "00011000", 3U, JUNCTION_ADVANCE_COUNTS);
  expect("no turn while a line ahead is being confirmed", rig, JUNCTION_CROSSING);
  expect("line ahead then confirmed", feed(rig, "00011000", 2U, 1U),
         JUNCTION_FOLLOW);

  rig = (rig_t){.now = UINT32_MAX - 40U, .travel = UINT32_MAX - 7U};
  rig = feed(rig, "11111000", 5U, 1U);
  rig = feed(rig, "00000000", JUNCTION_ADVANCE_COUNTS + 1U, 1U);
  expect("counters may wrap", rig, JUNCTION_TURN_LEFT);

  printf("%d failure(s)\n", failures);
  return failures == 0 ? 0 : 1;
}
