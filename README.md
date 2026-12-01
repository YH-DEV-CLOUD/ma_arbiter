# ma_arbiter — Multimodal Interaction Arbitration System for Quadruped Robots V1.0

[![ROS2](https://img.shields.io/badge/ROS2-Foxy-22314E?logo=ros)](https://docs.ros.org/en/foxy/)
[![C++](https://img.shields.io/badge/C%2B%2B-14-blue?logo=cplusplus)](https://isocpp.org/)
[![Python](https://img.shields.io/badge/Python-3.8-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![License](https://img.shields.io/badge/License-MIT-green)](#license)

An arbitration layer that sits between perception and interaction on a
quadruped robot: it turns an internal confidence estimate into a concrete
interaction policy — what to say, whether to use voice at all, how fine-grained
the command should be, and whether motion is allowed in the first place.

## Features

- **Three-level confidence arbitration** (HIGH / MID / LOW) driven by slip
  probability, ASR confidence and sensor health
- **Hysteresis state machine** with asymmetric confirmation — fast to degrade,
  slow to recover, so the robot does not flip-flop around a threshold
- **Dual-language listening** on parallel audio streams with mutual backup: if
  one language channel degrades, the other keeps the interaction alive
- **Degraded-mode announcements** — when the system is not sure it is safe, it
  says so in plain language instead of stopping silently
- **Haptic fallback** — when voice is not trustworthy, a vibration rhythm
  carries the same information
- **Separated algorithm layer** — the state machine and the evaluator are built
  as a standalone shared library (`arbiter_core`) that the ROS node links
  against, so the logic can be unit-tested and reused without a running graph

## What problem does this solve

On winter roads with low surface adhesion, a quadruped robot only adjusts its
low-level gait when it slips. The user is left confused by the robot stopping
abruptly: is there a hole ahead? Is it broken? Or is it waiting for me to speak?

This system inserts an arbitration stage between perception and interaction:
first it estimates how confident the system is about the current environment
(slip probability / ASR confidence / sensor health), and that confidence value
then decides **what to say, voice or non-voice, how fine-grained the command is,
and whether execution is allowed at all**.

In one sentence: it is not about making the robot adapt to the environment, it
is about making the interaction policy adapt to how confident the robot is
about the environment.

## Environment

| Item | Version |
|---|---|
| OS | Ubuntu 20.04 |
| ROS | ROS2 Foxy |
| Python | 3.8 |
| C++ | C++14 (gcc 9.4) |
| Hardware | Quadruped platform (IMU + foot contact force) |
| Compute | Measured on an edge compute board |

## Layout

```
ma_arbiter_ws/
├── src/
│   ├── ma_arbiter_core/        # C++ core: confidence evaluation + hysteresis state machine
│   │   ├── include/ma_arbiter/
│   │   ├── src/
│   │   ├── config/arbiter.yaml
│   │   ├── launch/
│   │   └── test/
│   ├── ma_arbiter_io/          # Python audio side: multi-language listener + degraded announcement
│   │   ├── ma_arbiter_io/
│   │   ├── config/io.yaml
│   │   ├── launch/
│   │   └── test/
│   └── ma_arbiter_msgs/        # Message definitions
└── docs/
    ├── hysteresis_note.md       # Design rationale of the hysteresis state machine
    └── troubleshooting.md       # Field notes and pitfalls
```

## Build

```bash
# Dependencies
sudo apt install ros-foxy-desktop python3-pytest
pip3 install pyyaml

cd ma_arbiter_ws
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
# Full pipeline
ros2 launch ma_arbiter_io arbiter.launch.py

# Core node only
ros2 launch ma_arbiter_core arbiter.launch.py

# When there is no local microphone
ros2 launch ma_arbiter_io arbiter.launch.py simulate:=true
```

## Test

```bash
# C++ unit tests
colcon test --packages-select ma_arbiter_core
colcon test-result --verbose

# Python unit tests
cd src/ma_arbiter_io
python3 -m pytest test/ -v

# Config self-check (always run this after editing any yaml)
python3 ma_arbiter_io/tools/check_config.py \
    ../../src/ma_arbiter_core/config/arbiter.yaml
```

Key behaviours covered by the unit tests:
- Stays at HIGH on dry ground
- Drops to LOW within 3 frames when slipping
- Recovery takes 14 frames (12 + vote window 3 - 1)
- Dithering 100 times around the threshold produces at most 1 switch
- Emergency stop bypasses hysteresis and takes effect immediately
- Reversed parameters are rejected
- A single-frame glitch does not trigger a stop
- A backup language over its threshold can trigger independently
- A stale data stream for 2 seconds is judged degraded

## Key parameters

All of them live in `src/ma_arbiter_core/config/arbiter.yaml`:

| Parameter | Default | Meaning |
|---|---|---|
| slip_high_max | 0.20 | Below this counts as high confidence |
| slip_low_min | 0.45 | Above this enters low confidence |
| asr_high_min | 0.85 | Upper bound of ASR confidence |
| asr_low_max | 0.60 | Lower bound of ASR confidence |
| hyst_band | 0.15 | Relative width of the hysteresis band |
| down_confirm_cycles | 3 | Frames required to confirm a downshift (60ms) |
| up_confirm_cycles | 12 | Frames required to confirm an upshift (actually 14 frames = 280ms) |
| sensor_fail_thr | 0.35 | Health below this counts as low |
| slip_window_frames | 15 | Sliding window for slip detection |

See section 4 of `docs/hysteresis_note.md` for how the thresholds were derived.

## Topics

| Direction | Topic | Type |
|---|---|---|
| Subscribe | /robot/imu | sensor_msgs/Imu |
| Subscribe | /robot/leg_force | std_msgs/Float32MultiArray |
| Subscribe | /robot/joint_state | sensor_msgs/JointState |
| Subscribe | /asr/confidence | std_msgs/Float32 |
| Subscribe | /asr/en/confidence, /asr/es/confidence | std_msgs/Float32 |
| Subscribe | /safe/estop | std_msgs/Bool |
| Publish | /arbiter/state | ma_arbiter_msgs/ArbitrationState |
| Publish | /arbiter/voice_cmd | std_msgs/String |
| Publish | /arbiter/haptic, /arbiter/buzzer | std_msgs/Bool |
| Publish | /tts/speak | std_msgs/String |

## Known limitations

1. No autonomous driving on public roads, no free-form conversation
2. No whole-machine cold-weather protection (battery insulation belongs to another project)
3. The confidence distribution of the backup language differs from the primary
   language; both currently share one threshold set and have not been calibrated separately
4. Sensor health is a simple count; it does not distinguish "which channel matters more"
5. The recognisability of the vibration rhythm was only validated on a small sample of 5 people

## Version

V1.0  2026-11-14  Three-level arbitration + dual-channel listening + degraded announcement

## License

MIT — see [LICENSE](LICENSE).

## Contributing

Issues and pull requests are welcome. Before sending a patch:

1. Run `python3 src/ma_arbiter_io/ma_arbiter_io/tools/check_config.py` on any
   yaml you touched.
2. Run both the C++ and the Python unit tests (see **Test** above); the two
   hysteresis test suites mirror each other on purpose and must be changed
   together.
3. Keep new comments in English.

