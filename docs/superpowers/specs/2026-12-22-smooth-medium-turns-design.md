# Smooth Medium Turns (Up to ~60°) & Crossings Design

**Date:** 2026-12-22  
**Target Branch:** `feat/junction-turns`  
**Scope:** Small behavioral redesign across `Core/Src/main.c`, `Core/Inc/junction.h`, `Core/Src/junction.c`, and `Tests/test_junction.c`

## 1. Intent & Why

On slight-to-60° turns, the robot currently drives forward onto the bend and then snaps into a sudden sharp turn. Three mechanisms in the current firmware cause this:
1. Normal PID steering is capped at `CORRECTION_LIMIT = 15.0f` around `BASE_DUTY = 85.0f` (minimum inside wheel duty `70%`), which is too fast and too narrow a differential to carve a 45°–60° curve.
2. When an angled curve lights up 4 sensors on one half (`S1..S4` or `S5..S8`), `junction_step()` immediately enters `JUNCTION_CROSSING`, locking out steering and driving straight ahead for `50 ms` (`JUNCTION_HALF_SAMPLES = 5U`).
3. After that straight delay (or after 2 white samples in line recovery), `main.c` jumps abruptly to `-80%` inside-wheel reverse (`TURN_REVERSE_DUTY`) or full H-bridge brake (`swing_turn`).

Because the track consists of smooth curves (up to ~60°) and crossings with **no sharp 90° corners**, curves should be carved continuously by the PID controller rather than hijacked into stop-and-reverse corner pivots.

## 2. Goals, Non-Goals & Constraints

- **Goals:**
  - Smooth, continuous carving through slight-to-60° bends without straight-ahead pauses or reverse snaps.
  - Reliable straight traversal across `+` grid crossings (even when approached slightly off-angle).
  - Gentle rolling-arc recovery if a tight ~60° curve momentarily slips off the array edge.
- **Non-Goals:**
  - Sharp 90° corner reverse-pivots or T-junction turns (removed from normal half-array behavior per track layout).
- **Constraints:**
  - Existing 10 ms control period (`CONTROL_PERIOD_MS`), 100 ms encoder sampling/telemetry period, 8-channel digital IR array (`S1..S8`, `1 = black`), signed PWM duty `[-100, +100]`, and single-channel rising-edge encoders.

## 3. Approaches Considered

1. **Option 1 (Selected): Continuous curve carving + crossing-only bar gate + rolling-arc recovery.**  
   Widen differential steering and reduce forward speed proportionally with line error so bends up to ~60° carve continuously in `JUNCTION_FOLLOW`; restrict `JUNCTION_CROSSING` to patterns spanning both halves of the sensor array; replace brake/reverse turns with a smooth rolling arc on line loss.  
   *Trade-off:* Slightly more tuning constants (`CURVE_SPEED_DROP`, `LINE_CURVE_KP`, `CORRECTION_LIMIT`, `RECOVERY_*_DUTY`), but directly eliminates both understeering and sudden snaps.
2. **Option 2 (Rejected): Keep `CORRECTION_LIMIT = 15.0f` and only soften `JUNCTION_CROSSING` / `swing_turn`.**  
   Minimal PID change, but the robot would still understeer off ~60° curves at 85% / 70% duty before recovery reacts.

## 4. Proposed Design

### A. Continuous Curve Carving (`Core/Src/main.c`)
- **Adaptive curve slowdown:** Reduce effective base duty linearly with `|line_error|` (from `BASE_DUTY = 85.0f` at center down by up to `CURVE_SPEED_DROP = 25.0f` → `60.0f` at `|line_error| = 3.5f`) so the robot naturally decelerates entering steeper bends.
- **Progressive steering & wider limit:** Widen `CORRECTION_LIMIT` from `15.0f` to `45.0f` and add a progressive error term (`LINE_KP * error + LINE_CURVE_KP * error * |error|`) with a more responsive derivative filter (`LINE_D_FILTER` raised from `0.08f` to `0.25f`). Small straight-line errors (`|error| <= 1.0f`) remain calm, while outer-sensor bends smoothly drive `~100%` outside / `~15%` inside forward duty.
- **Wide single-group bends:** Allow `calculate_line_position()` to stay valid for thick/angled bends up to 6 contiguous sensors (`count <= 6U && groups == 1U`) when not spanning both outer halves, and reduce `MIXED_PATTERN_HOLD_MS` (e.g. `200U` → `80U`) so angled wide lines do not coast straight for long.

### B. Crossing-Only Bar Gate (`Core/Inc/junction.h`, `Core/Src/junction.c`)
- **Stay in `JUNCTION_FOLLOW` on single-half bends:** Do not enter `JUNCTION_CROSSING` when only one half (`S1..S4` or `S5..S8`) is black (`11110000`, `11111000`, `00001111`, `00011111`); let the curve PID steer continuously through them.
- **Crossing entry:** Enter `JUNCTION_CROSSING` only when **both halves** indicate a horizontal bar (e.g., at least 2 active sensors in `S1..S4` and at least 2 active sensors in `S5..S8` with `total_black >= 6U`). Drive straight across (`BASE_DUTY + encoder_correction`) until `line_ahead` holds for `JUNCTION_AHEAD_SAMPLES`, or stop (`JUNCTION_STOPPED`) if the bar ends in white past `JUNCTION_ADVANCE_COUNTS` or times out (`JUNCTION_CROSSING_TIMEOUT_MS`).

### C. Rolling-Arc Line Recovery (`Core/Src/main.c`, `Core/Src/junction.c`)
- If the line slips completely off one side for `JUNCTION_LOST_SAMPLES` (`2` ticks / 20 ms) within `JUNCTION_SIDE_MEMORY_MS` (`500 ms`):
  - Drive a smooth forward arc (`RECOVERY_OUTSIDE_DUTY = 75.0f`, `RECOVERY_INSIDE_DUTY = 15.0f`) via `set_motor_duty()` instead of locking the inside wheel with `swing_turn()` or reversing `-80%`.
  - Exit recovery in `turn_step()` as soon as the line re-enters toward the inner array (`sensors[1..3]` on left recovery, `sensors[4..6]` on right recovery) so PID smoothly captures the curve without overshooting past center.

## 5. Verification Plan

- Update `Tests/test_junction.c` to cover:
  - Single-half curve patterns (`11110000`, `11111000`, `00001111`, `00011111`) remaining in `JUNCTION_FOLLOW`.
  - Straight and slightly skewed `+` crossings (both halves active) entering `JUNCTION_CROSSING` and returning to `JUNCTION_FOLLOW`.
  - Line-loss recovery triggering toward `last_side` and returning cleanly when the line re-enters the inner sensors.
  - Timeouts, white dead-ends, and counter wrap safety.
- Run host unit test suite (`cc -std=c11 -Wall -Wextra -ICore/Inc Tests/test_junction.c Core/Src/junction.c`) and verify all checks pass.
