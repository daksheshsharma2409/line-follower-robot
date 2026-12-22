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

  /* Single-half angled bends must stay in JUNCTION_FOLLOW (no crossing/corner). */
  const char *const curve_patterns[] = {
    "11110000", "11111000", "11111100", "00001111", "00011111", "00111111"
  };
  for (unsigned i = 0U; i < sizeof curve_patterns / sizeof curve_patterns[0]; i++)
    expect(curve_patterns[i], feed((rig_t){0}, curve_patterns[i], 20U, 1U),
           JUNCTION_FOLLOW);

  /* Two-sided bars enter JUNCTION_CROSSING (including slightly skewed bars). */
  expect("full bar starts a crossing",
         feed((rig_t){0}, "11111111", 1U, 1U), JUNCTION_CROSSING);
  expect("skewed bar 11111110 starts a crossing",
         feed((rig_t){0}, "11111110", 1U, 1U), JUNCTION_CROSSING);
  expect("skewed bar 01111111 starts a crossing",
         feed((rig_t){0}, "01111111", 1U, 1U), JUNCTION_CROSSING);
  expect("skewed bar 01111110 starts a crossing",
         feed((rig_t){0}, "01111110", 1U, 1U), JUNCTION_CROSSING);

  /* Skewed entry: 11111000 follows smoothly, then 11111110 crosses, then 00011000 exits. */
  rig = feed((rig_t){0}, "11111000", 2U, 1U);
  expect("skewed approach stays in follow before bar", rig, JUNCTION_FOLLOW);
  rig = feed(rig, "11111110", 3U, 1U);
  expect("skewed crossing enters crossing", rig, JUNCTION_CROSSING);
  rig = feed(rig, "00011000", JUNCTION_AHEAD_SAMPLES, 1U);
  expect("skewed crossing returns to follow", rig, JUNCTION_FOLLOW);

  /* Skewed trailing bar edge stays in crossing until bar clears, then follows. */
  rig = feed((rig_t){0}, "11111000", 2U, 1U);
  rig = feed(rig, "11111110", 1U, 1U);
  rig = feed(rig, "00111111", 2U, 1U);
  rig = feed(rig, "00011111", 2U, 1U);
  expect("skewed crossing stays in crossing through trailing bar",
         rig, JUNCTION_CROSSING);
  rig = feed(rig, "00011000", JUNCTION_AHEAD_SAMPLES, 1U);
  expect("skewed trailing crossing returns to follow", rig, JUNCTION_FOLLOW);

  /* Dead-end bar with no line ahead stops instead of turning 90 degrees. */
  expect("dead-end crossing stops", past_bar("11111111", "00000000"),
         JUNCTION_STOPPED);
  expect("grid crossing continues", past_bar("11111111", "00011000"),
         JUNCTION_FOLLOW);

  rig = feed((rig_t){0}, "11111111", 5U, 1U);
  rig = feed(rig, "00011000", 2U, 1U);
  rig = feed(rig, "00000000", JUNCTION_ADVANCE_COUNTS + 1U, 1U);
  expect("bar edge is not mistaken for a line ahead", rig, JUNCTION_STOPPED);

  expect("endless black stops", feed((rig_t){0}, "11111111", 150U, 1U),
         JUNCTION_STOPPED);
  rig = feed((rig_t){0}, "11111111", 5U, 0U);
  expect("dead encoders stop instead of driving off",
         feed(rig, "00000000", 150U, 0U), JUNCTION_STOPPED);

  rig = feed(feed((rig_t){0}, "11111111", 5U, 1U), "00000000",
             JUNCTION_ADVANCE_COUNTS + 1U, 1U);
  expect("stays stopped on white", feed(rig, "00000000", 50U, 0U),
         JUNCTION_STOPPED);
  expect("stays stopped on black", feed(rig, "11111111", 50U, 0U),
         JUNCTION_STOPPED);
  expect("resumes on a line", feed(rig, "00011000", 5U, 0U), JUNCTION_FOLLOW);

  /* Recovery stays active on outer edge S1/S8 alone, exits on S2..S4 / S5..S7. */
  rig = feed(feed((rig_t){0}, "00011000", 5U, 1U), "11000000", 2U, 1U);
  expect("a single white sample is not a lost line",
         feed(rig, "00000000", 1U, 1U), JUNCTION_FOLLOW);
  rig = feed(rig, "00000000", 2U, 1U);
  expect("line lost on the left recovers left", rig, JUNCTION_TURN_LEFT);
  expect("outer edge S1 keeps recovering", feed(rig, "10000000", 1U, 1U),
         JUNCTION_TURN_LEFT);
  expect("left recovery hands back on S2", feed(rig, "01000000", 1U, 1U),
         JUNCTION_FOLLOW);
  expect("left recovery ends at S3/S4", feed(rig, "00110000", 1U, 1U),
         JUNCTION_FOLLOW);
  expect("left recovery that finds nothing stops",
         feed(rig, "00000000", 200U, 1U), JUNCTION_STOPPED);

  rig = feed(feed((rig_t){0}, "00011000", 5U, 1U), "00000011", 2U, 1U);
  rig = feed(rig, "00000000", 2U, 1U);
  expect("line lost on the right recovers right", rig, JUNCTION_TURN_RIGHT);
  expect("outer edge S8 keeps recovering", feed(rig, "00000001", 1U, 1U),
         JUNCTION_TURN_RIGHT);
  expect("right recovery hands back on S7", feed(rig, "00000010", 1U, 1U),
         JUNCTION_FOLLOW);
  expect("right recovery ends at S5/S6", feed(rig, "00001100", 1U, 1U),
         JUNCTION_FOLLOW);

  rig = feed(rig, "00011000", 60U, 1U);
  expect("line that ends at the centre does not pivot",
         feed(rig, "00000000", 20U, 1U), JUNCTION_FOLLOW);

  rig = feed((rig_t){0}, "11111111", 5U, 1U);
  rig = feed(rig, "00011000", 2U, JUNCTION_ADVANCE_COUNTS);
  expect("no stop while a line ahead is being confirmed", rig, JUNCTION_CROSSING);
  expect("line ahead then confirmed", feed(rig, "00011000", JUNCTION_AHEAD_SAMPLES, 1U),
         JUNCTION_FOLLOW);

  rig = (rig_t){.now = UINT32_MAX - 40U, .travel = UINT32_MAX - 7U};
  rig = feed(rig, "11111111", 5U, 1U);
  rig = feed(rig, "00000000", JUNCTION_ADVANCE_COUNTS + 1U, 1U);
  expect("counters may wrap", rig, JUNCTION_STOPPED);

  printf("%d failure(s)\n", failures);
  return failures == 0 ? 0 : 1;
}
