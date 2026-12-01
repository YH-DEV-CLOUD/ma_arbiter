# Troubleshooting Log / Pitfall Checklist

In reverse chronological order. New pitfalls go on top. Each entry records
**symptom -> investigation -> root cause -> fix**, because two months later I will
have forgotten it too.

---

## #007 Frequent false vibration alarms on wet and slippery surfaces

**Date**: 2026-11-08
**Symptom**: Walking 10 metres on concrete after rain (not icy), 6 downshift alarms
were triggered. User feedback: "it keeps vibrating".

**Investigation**:
1. Checked the logs first: `slip_prob` jumped between 0.30~0.62 with no sustained
   high value -> not a real slip
2. Recorded `leg_force` on its own and replayed it: the force fluctuation was indeed
   large, but that comes from the normal gait (quadruped walking inherently produces
   periodic impacts)
3. Computed the variance inside the window: with `slip_window_frames = 5` the standard
   deviation was 2.7 times that of 15 frames

**Root cause**: The sliding window was too small. 5 frames @50Hz is only 100ms, which
barely covers less than one full gait cycle (about 350ms for a trot on the platform), so
every frame was being compared against a different phase and the variance was naturally
large.

**Fix**: `slip_window_frames` raised from 5 to 15 (300ms, just about one gait cycle).
At the same time `slip_force_ratio` was raised from 1.8 to 2.4 to leave margin for the
normal gait.

**Verification**: Re-ran the same surface: downshifts dropped from 6 to 0; the icy
surface still triggers (3/3).

**Open issue**: 15 frames reacts somewhat slowly to "slip once and immediately
recover". Later we may change it to a short window for detecting sudden changes plus a
long window for detecting persistence, OR-ed together. For now we leave it as is.

---

## #006 The ASR node died but the system still reported HIGH

**Date**: 2026-11-02
**Symptom**: During integration, the ASR node was manually `kill`ed, and the robot kept
speaking and walking normally with no degradation at all. That is dangerous — speech
recognition was gone and the system still thought everything was fine.

**Investigation**:
1. Confirmed `/asr/confidence` had indeed stopped (`ros2 topic hz` gave no output)
2. Checked the arbitration node logs: no anomaly at all
3. Reading the code revealed that `last_asr_cfdc_` inside `confidence_evaluator` kept
   the last value forever and nobody ever cleared it

**Root cause**: Only value validity was checked for ASR confidence, never freshness.
This is a different thing from sensor health — health is about "is there a signal at
all", confidence is about "what does the signal say", and only the former had been
implemented.

**Fix**: Added an ASR staleness check inside `evaluate()`: if nothing updates for longer
than `asr_fresh_ns` (3 seconds), `asr_cfdc` is pulled down to `asr_floor` and
`asr(stale)` is recorded in `degraded_sensors`.

**Why 3 seconds**: People pause when speaking; a normal gap between sentences is
0.5~2 seconds. 3 seconds was chosen so that a normal pause is not mistaken for a dead
node. The value is adjustable in `io.yaml`.

---

## #005 The hysteresis state machine flip-flopped around the threshold

**Date**: 2026-10-26
**Symptom**: With a water film on the asphalt, the level switched 47 times in 30
seconds. The user said "it keeps mumbling".

**Investigation**: See section 1 of `docs/hysteresis_note.md`; not repeated here.

**Root cause**: A single threshold has no memory, so noise near the threshold
necessarily causes dithering.

**Fix**: Three layers of debouncing — majority vote window + asymmetric confirmation
periods + hysteresis band.

**Follow-up**: This change exposed a new problem, see #004.

---

## #004 Reference and production implementations disagreed on recovery frames

**Date**: 2026-10-27 (found while fixing #005)
**Symptom**: The C++ state machine needed 14 frames to go from LOW back to HIGH, the
Python version only 12. Running the same test case on both gave different results.

**Investigation**:
1. Logged frame by frame and compared: the Python version was missing the "majority
   vote window" step
2. When fixing #005 the C++ side was changed first; the Python reference only had its
   confirmation periods changed and the vote window was missed

**Root cause**: The two implementations were not kept in sync. At the time it seemed
that "the Python one is only a cross-check and does not affect the product", but if the
cross-check implementation is itself wrong then the cross-check means nothing.

**Fix**:
1. Added `_raw_window` and `_raw_eval` to the Python version
2. Fixed the assertion to 14 frames on both sides
3. Wrote "please keep this in sync with the C++ version" into the docstring of
   `test_hysteresis.py`

---

## #003 Reversed parameters in config.yaml, state machine silently rejected them

**Date**: 2026-10-18
**Symptom**: After changing the config and restarting, the robot stayed at HIGH forever
and would not drop no matter what. Nothing useful could be found in the launch window.

**Investigation**:
1. `ros2 param get /robot_arbiter slip_low_min` showed 0.045 (an extra zero)
2. Looking back at the launch output, `RCLCPP_ERROR` had actually printed, but it was
   buried under a pile of `[INFO] [xxx]: process has died`

**Root cause**: Two problems stacked — a failed parameter validation only printed ERROR
without exiting the process, which made it look like "the parameters took effect but
nothing happens"; and the error message was invisible among the noise.

**Fix**:
1. On `configure()` failure, `arbiter_node` now `throw`s from its constructor; main
   catches it, calls `rclcpp::shutdown()` and returns non-zero. Running while broken is
   more dangerous than failing to start
2. Wrote `tools/check_config.py`; run it before changing any config

---

## #002 The leg_force topic on the platform occasionally published empty messages

**Date**: 2026-10-12
**Symptom**: Occasional `std::out_of_range`, crashing roughly once every 10 minutes.

**Investigation**: After adding prints it turned out `msg->data.size()` was 0. Reading
the vendor driver source showed that it publishes one empty frame when switching to
standing mode.

**Root cause**: The callback indexed `msg->data[0..3]` directly without a size check.

**Fix**: Added `if (msg->data.size() < 4) { warn; return; }` at the start of the
callback. This has become a habit now — every callback checks the data length first.

---

## #001 IMU published all-zero frames and slip probability was pinned at maximum

**Date**: 2026-10-05
**Symptom**: For the first 5 seconds after power-on the level stayed at LOW and the
buzzer kept sounding.

**Investigation**:
1. Recorded IMU data and found the first few dozen frames had `linear_acceleration`
   entirely zero
2. `|acc| - 9.81` = 9.81, the jitter value exploded and slip probability went straight
   to 1.0

**Root cause**: The driver publishes all-zero frames during initialisation, and the
arbitration system interpreted "no data" as "acceleration is zero = free fall =
slipping". That is a semantic error.

**Fix**:
1. In `onImu`, detect all-zero frames, mark `valid = false` and keep them out of the window
2. When the window has fewer than 3 frames, `slip_prob` gets the neutral value 0.30 —
   neither 0 nor 1 (0 would mean "definitely not slipping", too optimistic; 1 is exactly
   the bug above)
