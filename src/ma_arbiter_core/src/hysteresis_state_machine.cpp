// hysteresis_state_machine.cpp
// Implementation of the hysteresis state machine. Read the header comments
// before changing anything here.

#include "ma_arbiter/hysteresis_state_machine.h"

#include <algorithm>
#include <cmath>
#include <rclcpp/rclcpp.hpp>   // only used for its logger, nothing else depends on it

namespace ma_arbiter {

namespace {
// Majority vote window: 3 frames, 2 of them agreeing is enough
constexpr size_t kRawVoteWindow = 3;
// How long the same level must persist (ns) before it counts as "stable";
// used to decide whether to repeat the announcement
constexpr uint64_t kAnnounceCooldownNs = 3000ULL * 1000ULL * 1000ULL;
}  // namespace

HysteresisStateMachine::HysteresisStateMachine()
    : cur_level_(ConfLevel::LEVEL_HIGH),
      pending_level_(ConfLevel::LEVEL_HIGH),
      cur_reason_(DegradeReason::REASON_NONE),
      pending_count_(0),
      last_stamp_ns_(0),
      announced_(false) {}

bool HysteresisStateMachine::configure(const HysteresisConfig& cfg) {
    std::lock_guard<std::mutex> lk(mtx_);

    // Parameter validation. This is where we got burned: a typo in config.yaml
    // set slip_low_min to 0.045, and the robot kept reporting low confidence on
    // dry ground. So it has to be blocked here.
    if (cfg.slip_high_max < 0.0 || cfg.slip_high_max > 1.0) {
        RCLCPP_ERROR(rclcpp::get_logger("hyst"), "[hyst] slip_high_max=%f out of range, reject", cfg.slip_high_max);
        return false;
    }
    if (cfg.slip_low_min <= cfg.slip_high_max) {
        RCLCPP_ERROR(rclcpp::get_logger("hyst"), "[hyst] slip_low_min(%.3f) must be > slip_high_max(%.3f)",
                  cfg.slip_low_min, cfg.slip_high_max);
        return false;
    }
    if (cfg.asr_low_max >= cfg.asr_high_min) {
        RCLCPP_ERROR(rclcpp::get_logger("hyst"), "[hyst] asr_low_max(%.3f) must be < asr_high_min(%.3f)",
                  cfg.asr_low_max, cfg.asr_high_min);
        return false;
    }
    if (cfg.hyst_band < 0.0 || cfg.hyst_band > 0.5) {
        RCLCPP_WARN(rclcpp::get_logger("hyst"), "[hyst] hyst_band=%.3f looks off, normally it should be 0.1~0.2", cfg.hyst_band);
        // Warning only, no rejection. While debugging we occasionally want
        // to turn hysteresis off.
    }
    if (cfg.up_confirm_cycles == 0) {
        RCLCPP_WARN(rclcpp::get_logger("hyst"), "[hyst] up_confirm_cycles=0, upshifts will dither, are you sure");
    }

    // Keep an editable copy; if the warnings above need the value fixed, change
    // this copy, not the parameter.
    HysteresisConfig applied = cfg;
    if (applied.up_confirm_cycles == 0) {
        applied.up_confirm_cycles = 1;
    }

    cfg_ = applied;
    recent_raw_.clear();
    RCLCPP_INFO(rclcpp::get_logger("hyst"), "[hyst] configured: slip_high=%.2f slip_low=%.2f asr_high=%.2f asr_low=%.2f band=%.2f up=%u down=%u",
             cfg_.slip_high_max, cfg_.slip_low_min, cfg_.asr_high_min,
             cfg_.asr_low_max, cfg_.hyst_band,
             cfg_.up_confirm_cycles, cfg_.down_confirm_cycles);
    return true;
}

HysteresisConfig HysteresisStateMachine::getConfig() const {
    std::lock_guard<std::mutex> lk(mtx_);
    return cfg_;
}

bool HysteresisStateMachine::meetsHigh(const ConfidenceInput& in, bool rising) const {
    // Upshifts are stricter (band pulled inwards), downshifts are looser (band
    // pushed outwards). That is what prevents flip-flopping around the threshold.
    double band = rising ? cfg_.hyst_band : 0.0;
    double slip_thr = cfg_.slip_high_max * (1.0 - band);
    double asr_thr  = cfg_.asr_high_min + (1.0 - cfg_.asr_high_min) * band;

    if (in.slip_event) return false;          // hard slip event, no upshift
    if (in.sensor_health < cfg_.sensor_fail_thr) return false;
    if (in.slip_prob > slip_thr) return false;
    if (in.asr_cfdc  < asr_thr)  return false;
    return true;
}

bool HysteresisStateMachine::meetsLow(const ConfidenceInput& in, bool rising) const {
    // Threshold for entering LOW. rising=true means "approaching LOW from a more
    // conservative level", which practically never happens.
    double band = rising ? cfg_.hyst_band : 0.0;
    double slip_thr = cfg_.slip_low_min * (1.0 + band);
    double asr_thr  = cfg_.asr_low_max * (1.0 - band);

    if (in.slip_event) return true;           // a hard event goes straight to LOW
    if (in.sensor_health < cfg_.sensor_fail_thr) return true;
    if (in.slip_prob >= cfg_.slip_low_min) return true;
    if (in.asr_cfdc  <= cfg_.asr_low_max)  return true;
    // Fallback: both indicators sitting near their thresholds also counts
    if (in.slip_prob >= slip_thr && in.asr_cfdc <= asr_thr) return true;
    return false;
}

bool HysteresisStateMachine::meetsMid(const ConfidenceInput& in) const {
    if (meetsLow(in, false)) return false;
    if (meetsHigh(in, false)) return false;
    return true;   // neither low nor high, therefore in between
}

ConfLevel HysteresisStateMachine::rawEvaluate(const ConfidenceInput& in) const {
    // E-stop always has the highest priority and goes straight to LOW. The upper
    // layer also checks estop separately; this is a second line of defence.
    if (in.estop) return ConfLevel::LEVEL_LOW;
    if (meetsLow(in, false)) return ConfLevel::LEVEL_LOW;
    if (meetsHigh(in, false)) return ConfLevel::LEVEL_HIGH;
    return ConfLevel::LEVEL_MID;
}

void HysteresisStateMachine::fillOutput(ArbitrationResult& out, ConfLevel lv, DegradeReason r) const {
    out.level = lv;
    out.reason = r;

    switch (lv) {
        case ConfLevel::LEVEL_HIGH:
            out.allow_nav = true;
            out.need_confirm = false;
            out.use_voice = true;
            out.vibrate = false;
            out.buzzer = false;
            out.cmd_granularity = 3;
            break;
        case ConfLevel::LEVEL_MID:
            // MID: shorter speech (reduced granularity), user confirmation
            // required, voice + light vibration
            out.allow_nav = true;
            out.need_confirm = true;
            out.use_voice = true;
            out.vibrate = true;
            out.buzzer = false;
            out.cmd_granularity = 2;
            break;
        case ConfLevel::LEVEL_LOW:
            // LOW: refuse navigation, only e-stop remains, non-voice channel
            out.allow_nav = false;
            out.need_confirm = false;
            out.use_voice = false;
            out.vibrate = true;
            out.buzzer = true;
            out.cmd_granularity = 1;
            break;
    }
}

ArbitrationResult HysteresisStateMachine::update(const ConfidenceInput& in) {
    std::lock_guard<std::mutex> lk(mtx_);

    ArbitrationResult out;
    out.prev_level = cur_level_;
    out.stamp_ns = in.stamp_ns;
    last_stamp_ns_ = in.stamp_ns;

    // E-stop does not go through hysteresis, it takes effect immediately
    if (in.estop) {
        if (cur_level_ != ConfLevel::LEVEL_LOW) {
            out.changed = true;
            cur_level_ = ConfLevel::LEVEL_LOW;
            cur_reason_ = DegradeReason::REASON_SENSOR;
            announced_ = false;
        }
        fillOutput(out, ConfLevel::LEVEL_LOW, cur_reason_);
        return out;
    }

    // Push the raw decision into the sliding window for majority voting
    recent_raw_.push_back(rawEvaluate(in));
    while (recent_raw_.size() > kRawVoteWindow) {
        recent_raw_.pop_front();
    }

    ConfLevel vote = ConfLevel::LEVEL_HIGH;
    if (recent_raw_.size() >= kRawVoteWindow) {
        // Take the most conservative one (largest enum value); prefer caution
        vote = *std::max_element(recent_raw_.begin(), recent_raw_.end());
    } else {
        vote = recent_raw_.back();
    }

    // Decide whether to switch
    if (vote == cur_level_) {
        pending_level_ = cur_level_;
        pending_count_ = 0;
        out.changed = false;
        fillOutput(out, cur_level_, cur_reason_);
        return out;
    }

    // Direction and confirmation period
    bool going_down = (static_cast<uint8_t>(vote) > static_cast<uint8_t>(cur_level_));
    uint32_t need = going_down ? cfg_.down_confirm_cycles : cfg_.up_confirm_cycles;

    if (vote != pending_level_) {
        pending_level_ = vote;
        pending_count_ = 1;
    } else {
        ++pending_count_;
    }

    if (pending_count_ >= need) {
        // Actually switch level
        cur_level_ = pending_level_;
        pending_count_ = 0;
        out.changed = true;
        announced_ = false;

        // Infer the reason from the new level; only LOW has a definite reason
        if (cur_level_ == ConfLevel::LEVEL_LOW) {
            if (in.slip_event || in.slip_prob >= cfg_.slip_low_min) {
                cur_reason_ = DegradeReason::REASON_SLIP;
            } else if (in.asr_cfdc <= cfg_.asr_low_max) {
                cur_reason_ = DegradeReason::REASON_ASR_LOW;
            } else if (in.sensor_health < cfg_.sensor_fail_thr) {
                cur_reason_ = DegradeReason::REASON_SENSOR;
            } else {
                cur_reason_ = DegradeReason::REASON_SLIP;
            }
        } else if (cur_level_ == ConfLevel::LEVEL_MID) {
            cur_reason_ = DegradeReason::REASON_SLIP;
        } else {
            cur_reason_ = DegradeReason::REASON_NONE;
        }

        RCLCPP_WARN(rclcpp::get_logger("hyst"), "[hyst] level %s -> %s (%s), slip=%.3f asr=%.3f sensor=%.2f",
                 levelToStr(out.prev_level), levelToStr(cur_level_),
                 reasonToStr(cur_reason_), in.slip_prob, in.asr_cfdc, in.sensor_health);
    }

    fillOutput(out, cur_level_, cur_reason_);
    return out;
}

ArbitrationResult HysteresisStateMachine::peek() const {
    std::lock_guard<std::mutex> lk(mtx_);
    ArbitrationResult out;
    out.prev_level = cur_level_;
    fillOutput(out, cur_level_, cur_reason_);
    out.stamp_ns = last_stamp_ns_;
    return out;
}

void HysteresisStateMachine::reset() {
    std::lock_guard<std::mutex> lk(mtx_);
    cur_level_ = ConfLevel::LEVEL_HIGH;
    pending_level_ = ConfLevel::LEVEL_HIGH;
    cur_reason_ = DegradeReason::REASON_NONE;
    pending_count_ = 0;
    announced_ = false;
    recent_raw_.clear();
    RCLCPP_INFO(rclcpp::get_logger("hyst"), "[hyst] reset to HIGH");
}

bool HysteresisStateMachine::shouldAnnounce() const {
    std::lock_guard<std::mutex> lk(mtx_);
    return !announced_;
}

const char* HysteresisStateMachine::levelToStr(ConfLevel lv) {
    switch (lv) {
        case ConfLevel::LEVEL_HIGH: return "HIGH";
        case ConfLevel::LEVEL_MID:  return "MID";
        case ConfLevel::LEVEL_LOW:  return "LOW";
    }
    return "??";
}

const char* HysteresisStateMachine::reasonToStr(DegradeReason r) {
    switch (r) {
        case DegradeReason::REASON_NONE:        return "none";
        case DegradeReason::REASON_SLIP:        return "slip";
        case DegradeReason::REASON_ASR_LOW:     return "asr_low";
        case DegradeReason::REASON_SENSOR:      return "sensor";
        case DegradeReason::REASON_OUT_OF_ODOM: return "out_of_odom";
        case DegradeReason::REASON_NEED_HUMAN:  return "need_human";
    }
    return "unknown";
}

}  // namespace ma_arbiter
