// hysteresis_state_machine.h
// Confidence-level hysteresis state machine — this is the core of the whole
// arbitration system.
// 2026-10-08  first version (plain thresholds back then, dithered badly)
// 2026-10-26  rewrote with hysteresis, see docs/hysteresis_note.md
//

#ifndef MA_ARBITER_HYSTERESIS_STATE_MACHINE_H_
#define MA_ARBITER_HYSTERESIS_STATE_MACHINE_H_

#include <cstdint>
#include <string>
#include <deque>
#include <mutex>

namespace ma_arbiter {

// Three levels. Do not reorder: the code below compares with >= and relies on
// the enum value order to decide which level is "more conservative".
enum class ConfLevel : uint8_t {
    LEVEL_HIGH = 0,   // confident: speak and walk normally
    LEVEL_MID  = 1,   // not very confident: short sentence + ask for confirmation
    LEVEL_LOW  = 2,   // not confident: refuse navigation, keep only the e-stop
};

// Reason for degrading. Used both for logging and for the spoken announcement.
// Exactly five. No more: extra codes turn the announcement into error codes that
// the user cannot understand.
enum class DegradeReason : uint8_t {
    REASON_NONE       = 0,
    REASON_SLIP       = 1,   // slippery surface
    REASON_ASR_LOW    = 2,   // did not catch what was said
    REASON_SENSOR     = 3,   // sensor anomaly
    REASON_OUT_OF_ODOM= 4,   // outside the traversable region
    REASON_NEED_HUMAN = 5,   // needs help from a human
};

// Input to the state machine. Note these are values already normalised to
// [0,1]; normalisation happens in confidence_evaluator, not here.
struct ConfidenceInput {
    double slip_prob   = 0.0;   // slip probability p_slip
    double asr_cfdc    = 1.0;   // ASR confidence c_asr
    double sensor_health = 1.0; // sensor health 0~1, 1 = all good
    bool   slip_event  = false; // hardware-level slip event (harder than a probability)
    bool   estop       = false; // emergency stop, highest priority, bypasses everything
    uint64_t stamp_ns  = 0;
};

// Output of the state machine.
struct ArbitrationResult {
    ConfLevel     level = ConfLevel::LEVEL_HIGH;
    ConfLevel     prev_level = ConfLevel::LEVEL_HIGH;
    DegradeReason reason = DegradeReason::REASON_NONE;
    bool          allow_nav = true;    // whether navigation commands may be executed
    bool          need_confirm = false;// MID level requires confirmation
    bool          use_voice = true;    // voice or buzzer/vibration channel
    bool          vibrate = false;
    bool          buzzer = false;
    uint32_t      cmd_granularity = 3; // 3=full route 2=single step 1=shortest phrase 0=silent
    bool          changed = false;     // whether this frame switched level
    uint64_t      stamp_ns = 0;
};

// Thresholds read from config. All units are 0~1.
struct HysteresisConfig {
    // slip probability
    double slip_high_max = 0.20;   // below this counts as high confidence
    double slip_low_min  = 0.45;   // above this enters low confidence
    // ASR confidence
    double asr_high_min  = 0.85;
    double asr_low_max   = 0.60;
    // hysteresis band width (relative), 0.15 means a 15% dead band
    double hyst_band     = 0.15;
    // how many stable cycles are required after a downshift before an upshift
    // is allowed. Too small and it flip-flops, too large and it reacts slowly.
    // NOTE: the effective recovery frame count is roughly
    //       up_confirm_cycles + majority window (3) - 1, because the vote window
    //       has to fill first and the switching frame itself is not counted.
    //       With 12 configured, 14 frames are measured @50Hz, about 280ms.
    //       See docs/hysteresis_note.md
    uint32_t up_confirm_cycles = 12;
    // downshift confirmation period. Downshifts must be fast; 3 frames is enough.
    uint32_t down_confirm_cycles = 3;
    // sensor health below this goes straight to LOW
    double sensor_fail_thr = 0.35;
    // In one sentence: upshift slowly, downshift quickly. This is a principle,
    // do not reverse it just to make debugging easier.
};

// Hysteresis state machine.
// Thread safety: there is an internal mutex, but do not call getResult() from
// inside a callback that already nests update().
class HysteresisStateMachine {
public:
    HysteresisStateMachine();
    ~HysteresisStateMachine() = default;

    // Feed parameters in from config.yaml
    bool configure(const HysteresisConfig& cfg);
    HysteresisConfig getConfig() const;

    // Call once per frame. At 50Hz one frame is 20ms.
    ArbitrationResult update(const ConfidenceInput& in);

    // Read the current state without advancing the state machine
    ArbitrationResult peek() const;

    // Reset. For tests and debugging; do not call it randomly in normal operation.
    void reset();

    // Convert enums to human-readable strings, for logging
    static const char* levelToStr(ConfLevel lv);
    static const char* reasonToStr(DegradeReason r);

    // Whether this degradation should be announced. Only announced once while
    // the same level persists.
    bool shouldAnnounce() const;

private:
    // Compute the "raw level decision" from the input, before hysteresis.
    ConfLevel rawEvaluate(const ConfidenceInput& in) const;

    // Fill the output fields from the level. Declared const because peek() uses
    // it too: it only maps fields from the level and does not modify members,
    // so it should have been const all along.
    void fillOutput(ArbitrationResult& out, ConfLevel lv, DegradeReason r) const;

    // Whether a single frame satisfies entering a level (with the hysteresis band)
    // The hyst value here is "the dead band for the current level"; upshifts and
    // downshifts use the same value in different directions.
    bool meetsHigh(const ConfidenceInput& in, bool rising) const;
    bool meetsLow(const ConfidenceInput& in, bool rising) const;
    bool meetsMid(const ConfidenceInput& in) const;

    mutable std::mutex mtx_;
    HysteresisConfig cfg_;
    ConfLevel cur_level_;
    ConfLevel pending_level_;
    DegradeReason cur_reason_;
    uint32_t pending_count_;
    uint64_t last_stamp_ns_;
    bool announced_;
    // Raw decisions of the last few frames, used for majority voting to smooth
    // out glitches.
    std::deque<ConfLevel> recent_raw_;
};

// ---- Free functions for upper layers, kept in the header so they can inline ----

// Map a raw value in [lo, hi] to a health value of 0~1.
// Values outside the range are clipped. When a sensor is offline the upper layer
// passes health=0; this function does not second-guess that.
inline double clamp01(double v) {
    if (v < 0.0) return 0.0;
    if (v > 1.0) return 1.0;
    return v;
}

// Linear interpolation mapping [in_lo, in_hi] to [0,1]; reversed (1 -> 0) also works.
// Used for cases like "smaller probability means healthier"; hi smaller than lo is
// supported as well.
inline double mapRange(double v, double in_lo, double in_hi, double out_lo, double out_hi) {
    if (in_hi == in_lo) return out_hi >= out_lo ? 1.0 : 0.0;
    double t = (v - in_lo) / (in_hi - in_lo);
    t = clamp01(t);
    return out_lo + t * (out_hi - out_lo);
}

}  // namespace ma_arbiter

#endif  // MA_ARBITER_HYSTERESIS_STATE_MACHINE_H_
