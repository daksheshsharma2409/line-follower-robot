# Smooth Medium Turns (Up to ~60°) & Crossings Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Smooth out slight-to-60° turns so the robot carves curves continuously via adaptive speed and progressive steering, crosses `+` intersections cleanly, and recovers softly without brake or reverse snaps.

**Architecture:** Restrict `junction.c` so single-half angled bends stay in `JUNCTION_FOLLOW` while only two-sided bars trigger `JUNCTION_CROSSING`, and adjust line-recovery exit to hand back before center overshoot. Extract pure C11 line-position and progressive curve-PID math into `Core/Src/curve_control.c` (mirroring `junction.c` so it compiles both on host tests and in STM32CubeIDE's auto-discovered `Core/` source folder), then wire `curve_control.h` and rolling-arc recovery into `Core/Src/main.c`.

**Tech Stack:** C11/GNU11, STM32G474RE HAL (10 ms control loop, 10 kHz PWM, single-channel EXTI encoders), host `cc` unit tests.

**Spec:** [2026-12-22-smooth-medium-turns-design.md](file:///Users/Utksh/Downloads/line-follower-robot/docs/superpowers/specs/2026-12-22-smooth-medium-turns-design.md)

## Global Constraints

- Control tick remains `CONTROL_PERIOD_MS = 10U` (10 ms), encoder sampling/telemetry `100U` ms (`Core/Src/main.c`).
- IR sensor array is 8 digital inputs `S1..S8` (`sensors[0]` = leftmost, `1 = black`, `0 = white`).
- Motor PWM range is `[0.0f, 100.0f]` (`MAX_DUTY = 100.0f`) via `set_motor_duty(left, right)`.
- `Core/Src/junction.c` and `Core/Src/curve_control.c` must have **zero HAL/CMSIS includes** so host `cc -std=c11 -Wall -Wextra` compiles and tests them directly.
- Encoder RPM target continues scaling proportionally with `wheel_target / BASE_DUTY` (`ENCODER_TARGET_RPM = 120.0f`).

## Review Focus

- **Steep ~60° bend hitting 5–6 sensors on one side (`11111000`, `11111100`, `00111111`):** Must stay in `JUNCTION_FOLLOW` (never enter `JUNCTION_CROSSING`) and return a valid line position (`count <= 6U`, `groups == 1U`).
- **Slightly skewed `+` crossing (`11111000` -> `11111110` -> `00011000`):** Must wait until both halves have `>= 3U` sensors black before entering `JUNCTION_CROSSING`, drive straight across, and return to `JUNCTION_FOLLOW` cleanly.
- **Dead-end horizontal bar (`11111111` -> `00000000` past `JUNCTION_ADVANCE_COUNTS`):** Must transition to `JUNCTION_STOPPED` rather than spinning without a line ahead.
- **Tight curve slip & rolling-arc re-entry (`11000000` -> `00000000` x2 -> `10000000` -> `01100000`):** Must stay in `JUNCTION_TURN_LEFT` while only `S1` touches, then exit to `JUNCTION_FOLLOW` as soon as `S2..S4` (`sensors[1..3]`) re-acquire the line without waiting past center.
- **Split sensor pattern & PID clamping (`10000001` or `11000110`, `groups == 2`):** `curve_line_position()` must return `false`, and `curve_pid_step()` must clamp outputs strictly within `[0.0f, MAX_DUTY]` without integral windup.

---

### Task 1: Crossing-Only Bar Gate & Early Rolling-Arc Exit (`junction`)

**Files:**
- Modify: `Core/Inc/junction.h:1-79`
- Modify: `Core/Src/junction.c:1-206`
- Modify: `Tests/test_junction.c:1-168`

**Interfaces:**
- Consumes: `sensors[8]` (`0` or `1`), `now_ms`, `travel`
- Produces:
  - `junction_t junction_step(junction_t current, const uint8_t sensors[8], uint32_t now_ms, uint32_t travel);`
  - Behavior: `JUNCTION_CROSSING` triggers only when `left_count >= 3U && right_count >= 3U`; `JUNCTION_CROSSING` never branches to 90° corner turns (returns `JUNCTION_FOLLOW` on `line_ahead`, or `JUNCTION_STOPPED` on dead-end/timeout); `JUNCTION_TURN_LEFT`/`JUNCTION_TURN_RIGHT` only serve line-loss recovery (`turn_min_counts == 0U`) and exit when `sensors[1..3]` (left) or `sensors[4..6]` (right) see black.

- [ ] **Step 1: Write failing tests in `Tests/test_junction.c` for crossing-only gate, dead-end stop, and early inner-array recovery exit**

Replace the old 90°-corner / T-junction tests in `Tests/test_junction.c` with assertions covering the new track behavior (keeping line-following, grid crossing, timeouts, dead-encoder, counter-wrap, and recovery direction tests):

```c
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

/* Skewed entry: 11111000 follows smoothly, then 11111110 crosses, then 00011000 exits. */
rig = feed((rig_t){0}, "11111000", 2U, 1U);
expect("skewed approach stays in follow before bar", rig, JUNCTION_FOLLOW);
rig = feed(rig, "11111110", 3U, 1U);
expect("skewed crossing enters crossing", rig, JUNCTION_CROSSING);
rig = feed(rig, "00011000", JUNCTION_AHEAD_SAMPLES, 1U);
expect("skewed crossing returns to follow", rig, JUNCTION_FOLLOW);

/* Dead-end bar with no line ahead stops instead of turning 90 degrees. */
expect("dead-end crossing stops", past_bar("11111111", "00000000"), JUNCTION_STOPPED);
expect("grid crossing continues", past_bar("11111111", "00011000"), JUNCTION_FOLLOW);

/* Recovery stays active on outer edge S1 alone, exits as soon as S2..S4 see line. */
rig = feed(feed((rig_t){0}, "00011000", 5U, 1U), "11000000", 2U, 1U);
rig = feed(rig, "00000000", 2U, 1U);
expect("line lost on the left recovers left", rig, JUNCTION_TURN_LEFT);
expect("outer edge S1 keeps recovering", feed(rig, "10000000", 1U, 1U), JUNCTION_TURN_LEFT);
expect("left recovery hands back on S2", feed(rig, "01000000", 1U, 1U), JUNCTION_FOLLOW);

rig = feed(feed((rig_t){0}, "00011000", 5U, 1U), "00000011", 2U, 1U);
rig = feed(rig, "00000000", 2U, 1U);
expect("line lost on the right recovers right", rig, JUNCTION_TURN_RIGHT);
expect("outer edge S8 keeps recovering", feed(rig, "00000001", 1U, 1U), JUNCTION_TURN_RIGHT);
expect("right recovery hands back on S7", feed(rig, "00000010", 1U, 1U), JUNCTION_FOLLOW);
```

Also update the counter-wrap test at the bottom of `Tests/test_junction.c` so it tests a crossing + `line_ahead` or dead-end stop across `UINT32_MAX` wrap instead of expecting `JUNCTION_TURN_LEFT` from `11111000`.

- [ ] **Step 2: Run host tests to verify failure against old `junction.c`**

Run: `cc -std=c11 -Wall -Wextra -ICore/Inc Tests/test_junction.c Core/Src/junction.c -o /tmp/test_junction && /tmp/test_junction`
Expected: FAIL (`11110000` enters `JUNCTION_CROSSING` / `JUNCTION_TURN_LEFT` instead of `JUNCTION_FOLLOW`, `past_bar("11111111", "00000000")` returns `JUNCTION_TURN_LEFT` instead of `JUNCTION_STOPPED`, and `01000000` keeps `JUNCTION_TURN_LEFT` instead of `JUNCTION_FOLLOW`).

- [ ] **Step 3: Update `Core/Inc/junction.h` and `Core/Src/junction.c`**

In `Core/Inc/junction.h`:
- Update header comments to reflect: two-sided crossing bars drive straight until `line_ahead` resumes (or stop on white/timeout); single-half curves stay in `JUNCTION_FOLLOW`; line loss triggers rolling-arc recovery until the line re-enters `S2..S4` (left) or `S5..S7` (right).
- Keep `JUNCTION_AHEAD_SAMPLES` at `3U` (30 ms confirmation after a bar clears, enough to filter single-tick bar-edge noise while returning promptly to PID steering).
- Remove unused corner-only tuning (`JUNCTION_HALF_SAMPLES`, `JUNCTION_T_TURN`, `JUNCTION_ARM_SAMPLES`, `JUNCTION_TURN_MIN_COUNTS`) if no longer referenced, keeping `JUNCTION_ADVANCE_COUNTS = 3U`, `JUNCTION_CROSSING_TIMEOUT_MS = 1000U`, `JUNCTION_LOST_SAMPLES = 2U`, `JUNCTION_SIDE_MEMORY_MS = 500U`, `JUNCTION_TURN_TIMEOUT_MS = 1500U`, and keep `junction_state_t`, `junction_side_t`, `junction_t`, and `junction_step(...)` intact.

In `Core/Src/junction.c`:
- Implement `static bool is_crossing_bar(const uint8_t sensors[8])` returning `true` iff at least `3U` sensors in `0..3` AND at least `3U` sensors in `4..7` are nonzero.
- Update `crossing_step(...)`: while `is_crossing_bar(sensors)` is true, reset `ahead_samples = 0U` and `bar_end_travel = travel`; otherwise increment `ahead_samples` on `line_ahead(sensors)`, return `enter(JUNCTION_FOLLOW, ...)` when `ahead_samples >= JUNCTION_AHEAD_SAMPLES`, or return `enter(JUNCTION_STOPPED, ...)` when `ahead_samples == 0U && (uint32_t)(travel - current.bar_end_travel) >= JUNCTION_ADVANCE_COUNTS` or on `JUNCTION_CROSSING_TIMEOUT_MS`.
- Update `follow_step(...)`: enter `JUNCTION_CROSSING` only when `is_crossing_bar(sensors)` is true (single-half bends remain in `JUNCTION_FOLLOW` and update `last_side` / `last_side_ms`).
- Update `turn_step(...)`: for `JUNCTION_TURN_LEFT`, check `found = (sensors[1] != 0U) || (sensors[2] != 0U) || (sensors[3] != 0U)`; for `JUNCTION_TURN_RIGHT`, check `found = (sensors[4] != 0U) || (sensors[5] != 0U) || (sensors[6] != 0U)`. Exit immediately to `JUNCTION_FOLLOW` (preserving `last_side` / `last_side_ms`) once `found && current.line_cleared` (and stop on `JUNCTION_TURN_TIMEOUT_MS`).

- [ ] **Step 4: Run host tests to verify all checks pass**

Run: `cc -std=c11 -Wall -Wextra -ICore/Inc Tests/test_junction.c Core/Src/junction.c -o /tmp/test_junction && /tmp/test_junction && rm -f /tmp/test_junction`
Expected: `0 failure(s)` and exit code `0`.

- [ ] **Step 5: Commit Task 1**

```bash
git add Core/Inc/junction.h Core/Src/junction.c Tests/test_junction.c
git commit -m "feat: restrict junction state machine to crossings and soft recovery"
```

---

### Task 2: Pure Curve Carving & Line-Position Module (`curve_control`)

**Files:**
- Create: `Core/Inc/curve_control.h`
- Create: `Core/Src/curve_control.c`
- Create: `Tests/test_curve_control.c`

**Interfaces:**
- Consumes: `sensors[8]`, `dt_s` (`0.01f`), `curve_pid_state_t`
- Produces (`Core/Inc/curve_control.h`):
  - Constants: `CURVE_BASE_DUTY = 85.0f`, `CURVE_SPEED_DROP = 25.0f`, `CURVE_MAX_DUTY = 100.0f`, `CURVE_CORRECTION_LIMIT = 45.0f`, `CURVE_LINE_KP = 5.0f`, `CURVE_LINE_CURVE_KP = 2.5f`, `CURVE_LINE_KI = 0.04f`, `CURVE_LINE_KD = 1.27f`, `CURVE_PID_INTEGRAL_LIMIT = 10.0f`, `CURVE_D_FILTER = 0.25f`.
  - Struct `curve_pid_state_t { float integral; float previous_error; float derivative_filtered; bool previous_error_valid; }`.
  - Struct `curve_output_t { float error; float base_duty; float steering; float left_target; float right_target; }`.
  - `float curve_clamp_float(float value, float minimum, float maximum);`
  - `bool curve_line_position(const uint8_t sensors[8], float *position);` (valid when `1 <= count <= 6U && groups == 1U`).
  - `void curve_pid_reset(curve_pid_state_t *state);`
  - `curve_output_t curve_pid_step(curve_pid_state_t *state, float line_position, float dt_s);`

- [ ] **Step 1: Write failing host test suite `Tests/test_curve_control.c`**

Create `Tests/test_curve_control.c` testing:
1. `curve_line_position("00011000")` -> `true`, `position == 3.5f`.
2. `curve_line_position("11111100")` -> `true`, `position == 2.5f` (6 contiguous sensors allowed for steep bends).
3. `curve_line_position("11111110")` (`count == 7`) -> `false`; `curve_line_position("10000001")` (`groups == 2`) -> `false`; `curve_line_position("00000000")` (`count == 0`) -> `false`.
4. `curve_pid_step(&state, 3.5f, 0.01f)` -> `error == 0.0f`, `base_duty == 85.0f`, `left_target == 85.0f`, `right_target == 85.0f`.
5. `curve_pid_step(&state, 3.0f, 0.01f)` (near center `error = -0.5f`) -> gentle steering (`fabsf(out.steering) < 6.0f`, `out.base_duty > 80.0f`, `out.left_target < out.right_target`).
6. `curve_pid_step(&state, 0.0f, 0.01f)` (after resetting state, steady-state or multi-step at far-left edge `error = -3.5f`) -> `out.base_duty == 60.0f` (`85.0f - 25.0f`), `out.steering == -45.0f` (clamped at `-CURVE_CORRECTION_LIMIT`), `out.left_target == 15.0f`, `out.right_target == 100.0f` (clamped at `CURVE_MAX_DUTY`).
7. Symmetric right-edge check (`line_position = 7.0f`) -> `out.left_target == 100.0f`, `out.right_target == 15.0f`.
8. `curve_pid_reset(&state)` zeroes integral, previous error, derivative filter, and `previous_error_valid`.

- [ ] **Step 2: Run compiler to verify test fails (files not created yet)**

Run: `cc -std=c11 -Wall -Wextra -ICore/Inc Tests/test_curve_control.c Core/Src/curve_control.c -o /tmp/test_curve_control`
Expected: FAIL (`No such file or directory` for `curve_control.h` / `curve_control.c`).

- [ ] **Step 3: Implement `Core/Inc/curve_control.h` and `Core/Src/curve_control.c`**

Implement:
- `curve_clamp_float`: standard clamp.
- `curve_line_position`: counts active sensors and contiguous groups (`groups == 1U && count >= 1U && count <= 6U`), assigns `*position = (float)sum / (float)count`.
- `curve_pid_reset`: zeroes `integral`, `previous_error`, `derivative_filtered`, sets `previous_error_valid = false`.
- `curve_pid_step`:
  - `error = line_position - 3.5f`
  - `integral = clamp(integral + error * dt_s, -CURVE_PID_INTEGRAL_LIMIT, CURVE_PID_INTEGRAL_LIMIT)`
  - `derivative = previous_error_valid ? (error - previous_error) / dt_s : 0.0f`
  - `derivative_filtered += CURVE_D_FILTER * (derivative - derivative_filtered)`
  - `abs_error = (error < 0.0f) ? -error : error`
  - `steering = clamp((CURVE_LINE_KP * error) + (CURVE_LINE_CURVE_KP * error * abs_error) + (CURVE_LINE_KI * integral) + (CURVE_LINE_KD * derivative_filtered), -CURVE_CORRECTION_LIMIT, CURVE_CORRECTION_LIMIT)`
  - `base_duty = CURVE_BASE_DUTY - CURVE_SPEED_DROP * (abs_error / 3.5f)` (clamped if `abs_error > 3.5f`)
  - `left_target = clamp(base_duty + steering, 0.0f, CURVE_MAX_DUTY)`
  - `right_target = clamp(base_duty - steering, 0.0f, CURVE_MAX_DUTY)`
  - Updates `previous_error = error` and `previous_error_valid = true`.

- [ ] **Step 4: Run host tests to verify all checks pass**

Run: `cc -std=c11 -Wall -Wextra -ICore/Inc Tests/test_curve_control.c Core/Src/curve_control.c -lm -o /tmp/test_curve_control && /tmp/test_curve_control && rm -f /tmp/test_curve_control`
Expected: `0 failure(s)` and exit code `0`.

- [ ] **Step 5: Commit Task 2**

```bash
git add Core/Inc/curve_control.h Core/Src/curve_control.c Tests/test_curve_control.c
git commit -m "feat: add progressive curve steering and adaptive speed module"
```

---

### Task 3: Integrate Curve Carving & Rolling-Arc Recovery in `main.c`

**Files:**
- Modify: `Core/Src/main.c` (`#include "curve_control.h"`, constants, control loop, recovery drive)

**Interfaces:**
- Consumes: `junction_step()` from Task 1 (`Core/Inc/junction.h`), `curve_line_position()`, `curve_pid_step()`, `curve_pid_reset()`, `curve_clamp_float()`, and `CURVE_*` defines from Task 2 (`Core/Inc/curve_control.h`).

- [ ] **Step 1: Update `Core/Src/main.c` defines and prototypes**

- Add `#include "curve_control.h"`.
- Replace duplicated local `BASE_DUTY`, `MAX_DUTY`, `CORRECTION_LIMIT`, `LINE_KP`, `LINE_KI`, `LINE_KD`, `LINE_PID_INTEGRAL_LIMIT`, `LINE_D_FILTER` with aliases/references to `CURVE_*` from `curve_control.h` (or use `CURVE_*` directly) so constants have a single source of truth.
- Replace `TURN_DUTY` / `TURN_REVERSE_DUTY` and `swing_turn()` brake drive with rolling-arc recovery constants:
  - `RECOVERY_OUTSIDE_DUTY = 75.0f`
  - `RECOVERY_INSIDE_DUTY = 15.0f`
- Reduce `MIXED_PATTERN_HOLD_MS` from `200U` to `80U`.
- Remove unused `calculate_line_position`, `clamp_float`, and `swing_turn` static helpers from `Core/Src/main.c` (using `curve_line_position` and `curve_clamp_float` from `curve_control.h`).

- [ ] **Step 2: Update the control loop in `Core/Src/main.c`**

- Replace manual line PID local variables (`line_integral`, `previous_line_error`, `line_derivative_filtered`, `previous_line_error_valid`) with `static curve_pid_state_t line_pid = {0};`.
- Call `bool line_valid = curve_line_position(sensors, &line_position);`.
- In `JUNCTION_TURN_LEFT` / `JUNCTION_TURN_RIGHT`:
  - Drive a smooth forward rolling arc via `set_motor_duty(left_duty, right_duty)`:
    `left_duty = turning_left ? RECOVERY_INSIDE_DUTY : RECOVERY_OUTSIDE_DUTY;`
    `right_duty = turning_left ? RECOVERY_OUTSIDE_DUTY : RECOVERY_INSIDE_DUTY;`
- On junction/turn ticks and stop ticks, call `curve_pid_reset(&line_pid);` (and on `MIXED_PATTERN_HOLD_MS` ticks, set `line_pid.previous_error_valid = false;`).
- In normal line following (`else`), compute `curve_output_t curve = curve_pid_step(&line_pid, line_position, (float)CONTROL_PERIOD_MS / 1000.0f);`, set `line_error = curve.error`, `left_target = curve.left_target`, `right_target = curve.right_target`, and keep encoder RPM target scaling `ENCODER_TARGET_RPM * target / CURVE_BASE_DUTY`.

- [ ] **Step 3: Verify both host test suites and check `Core/Src/main.c` cleanly**

Run:
```bash
cc -std=c11 -Wall -Wextra -ICore/Inc Tests/test_junction.c Core/Src/junction.c -o /tmp/test_junction && /tmp/test_junction && \
cc -std=c11 -Wall -Wextra -ICore/Inc Tests/test_curve_control.c Core/Src/curve_control.c -lm -o /tmp/test_curve_control && /tmp/test_curve_control && \
rm -f /tmp/test_junction /tmp/test_curve_control
```
Expected: Both test suites report `0 failure(s)` and exit code `0`.

Also verify `git diff` has zero unused functions/variables or compiler warnings in `junction.c`/`curve_control.c`, and note that STM32CubeIDE must build `Core/Src/curve_control.c` and `Core/Src/junction.c` (regenerating `Debug/` makefiles).

- [ ] **Step 4: Commit Task 3**

```bash
git add Core/Src/main.c
git commit -m "feat: integrate smooth curve carving and rolling-arc recovery"
```
