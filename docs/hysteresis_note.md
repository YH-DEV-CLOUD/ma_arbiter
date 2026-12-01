# Hysteresis State Machine — Design Notes

Last updated: 2026-11-08
Author: project team

## 1. Why hysteresis

The very first version was three plain thresholds:

```
if slip > 0.45 or asr < 0.60:  LOW
elif slip > 0.20 or asr < 0.85: MID
else:                           HIGH
```

It ran fine on dry ground, but the moment there was a water film on the asphalt
things went wrong: the slip probability dithered around 0.20, and the robot kept
flip-flopping between "speaking normally" and "asking you to confirm". In one
measurement it switched 47 times within 30 seconds. The user's exact words were
"it keeps mumbling".

The root cause is not that a threshold was picked badly — it is that **a single
threshold has no memory**. As long as the signal has noise near the threshold it
will necessarily dither; moving the threshold only moves the dithering around.

## 2. Three layers of debouncing

### 2.1 Majority voting window (3 frames)

The raw decision of each frame first enters a 3-frame queue, and the **most
conservative** entry (largest level enum value) becomes the decision for this
frame. This way a single-frame glitch (say a force spike from stepping on a small
stone) gets vetoed by its two neighbours.

Why not 5 frames: 5 frames would push the downshift latency from 60ms to 100ms,
and in a slipping scenario those 40ms are expensive. 3 frames is the balance
point found by experiment.

### 2.2 Asymmetric confirmation periods

- **Downshift 3 frames** (60ms) — prefer a false alarm over a missed one
- **Upshift 12 frames** (240ms) — recovery must be stable; it must not say "you can go" and then stop again

In code these are `HysteresisConfig::down_confirm_cycles` / `up_confirm_cycles`.
There is an assertion in `configure()`: the upshift period must be larger than the
downshift period, otherwise it is rejected outright.

### 2.3 Hysteresis band (hyst_band = 0.15)

The bar for entering HIGH is stricter than the bar for leaving HIGH:
- Entering HIGH requires `slip < 0.20 * (1 - 0.15) = 0.17`
- Leaving HIGH only requires `slip > 0.20`

This is the classic schmitt trigger idea. Inside the band is the "keep the current
state" zone.

## 3. An easy mistake: recovery is not 12 frames

Real measurements (see `test_hysteresis.py::test_recovery_is_slow`) showed that with
`up_confirm_cycles = 12`, going from LOW back to HIGH actually takes **14 frames**:

```
measured output:
frame  1 -> LOW
...
frame 13 -> LOW
frame 14 -> HIGH   <<< SWITCH
```

Two causes add up:
1. The majority vote has to fill a 3-frame window first; the first 2 frames still use the old window's decision
2. The switching frame itself is not counted (the counter is only cleared when `cnt >= need`)

So the real latency = `up_confirm_cycles + vote_window - 1` = 12 + 3 - 1 = 14 frames
= 280ms @ 50Hz.

This number was first measured in C++; the Python reference implementation
originally did not account for the vote window, so the two sides disagreed and it
took a while to find. Both sides now assert on the number 14.

**Lesson**: the reference implementation and the production implementation must be
changed together. Back then, to save time, only the C++ side was changed; the Python
side stayed wrong until the cross-check testing caught it.

## 4. How the thresholds were chosen

| Parameter | Value | Basis |
|---|---|---|
| slip_high_max | 0.20 | 12 dry-asphalt samples, p95 = 0.14, 40% margin left |
| slip_low_min | 0.45 | 12 icy-surface samples, lowest value 0.38, 0.45 chosen to avoid misses |
| asr_high_min | 0.85 | Typical ASR confidence in a quiet room is 0.88~0.95 |
| asr_low_max | 0.60 | Measured drop to 0.45~0.62 with a mask and wind noise |
| hyst_band | 0.15 | Puts the 0.18~0.22 dithering range inside the hysteresis band |
| sensor_fail_thr | 0.35 | Two of four channels lost = 0.5, three lost = 0.25, so 0.35 sits between |

These thresholds were not picked out of thin air; they were annotated on the 12
recordings mentioned above. Before changing them, re-run those 12 recordings
first — do not edit them directly.

## 5. TODO

- [ ] Should the hysteresis parameters be independent per language? Right now the
      primary and backup channels share one threshold set, but the backup language's
      confidence distribution is clearly lower (probably due to training data volume),
      so per-language calibration may be needed
- [ ] Sensor health is currently a simple count and does not consider "which channel
      matters more". Losing the IMU and losing the buzzer are not remotely the same
      severity
- [ ] During an upshift, if slipping happens again, should the counter reset or be
      kept? It currently resets, but that means on a road where it slips and then
      recovers repeatedly the state never climbs back up
