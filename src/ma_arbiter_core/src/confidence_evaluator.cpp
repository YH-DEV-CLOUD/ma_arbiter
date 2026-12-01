// confidence_evaluator.cpp
// Slip probability / voice confidence / sensor health -> fused confidence value

#include "ma_arbiter/confidence_evaluator.h"
#include "ma_arbiter/hysteresis_state_machine.h"  // reuses clamp01 / mapRange

#include <algorithm>
#include <cmath>
#include <numeric>
#include <rclcpp/rclcpp.hpp>

namespace ma_arbiter {

namespace {
constexpr size_t kMaxSensors = 8;

// Mean
double mean(const std::deque<double>& v) {
    if (v.empty()) return 0.0;
    double s = 0.0;
    for (double x : v) s += x;
    return s / static_cast<double>(v.size());
}

// Variance. Hand-written because the standard library has no direct deque
// version and pulling in boost for this alone is not worth it.
double variance(const std::deque<double>& v, double m) {
    if (v.size() < 2) return 0.0;
    double s = 0.0;
    for (double x : v) {
        double d = x - m;
        s += d * d;
    }
    return s / static_cast<double>(v.size() - 1);
}
}  // namespace

ConfidenceEvaluator::ConfidenceEvaluator()
    : last_asr_cfdc_(1.0),
      last_asr_stamp_ns_(0),
      sensor_count_(0),
      last_imu_stamp_ns_(0) {
    // Sensors to monitor by default. Names are aligned with the topics of the
    // quadruped platform.
    const char* names[] = {
        "imu", "foot_force", "joint_state", "asr",
        "lidar", "battery", "estop", "buzzer"
    };
    for (size_t i = 0; i < kMaxSensors; ++i) {
        sensor_names_[i] = names[i];
    }
    sensor_count_ = 4;   // only the first four are mandatory by default; the rest are optional
}

bool ConfidenceEvaluator::configure(const EvaluatorConfig& cfg) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (cfg.slip_window_frames < 3) {
        RCLCPP_ERROR(rclcpp::get_logger("eval"),
                     "[eval] slip_window_frames=%u too small, 3 at minimum", cfg.slip_window_frames);
        return false;
    }
    if (cfg.slip_window_frames > 200) {
        RCLCPP_WARN(rclcpp::get_logger("eval"),
                    "[eval] slip window %u frames is rather large, latency will look bad", cfg.slip_window_frames);
    }
    double wsum = cfg.w_slip + cfg.w_asr + cfg.w_sensor;
    if (wsum <= 1e-6) {
        RCLCPP_ERROR(rclcpp::get_logger("eval"), "[eval] all three weights are 0, what are you doing");
        return false;
    }
    cfg_ = cfg;
    RCLCPP_INFO(rclcpp::get_logger("eval"),
                "[eval] window=%u frames, force_ratio=%.2f, w=(%.2f,%.2f,%.2f)",
                cfg_.slip_window_frames, cfg_.slip_force_ratio,
                cfg_.w_slip, cfg_.w_asr, cfg_.w_sensor);
    return true;
}

EvaluatorConfig ConfidenceEvaluator::getConfig() const {
    std::lock_guard<std::mutex> lk(mtx_);
    return cfg_;
}

bool ConfidenceEvaluator::pushImuSample(const RawSample& s) {
    std::lock_guard<std::mutex> lk(mtx_);

    if (!s.valid) {
        // Do not spam the log; one or two such frames now and then is normal
        return false;
    }
    // Samples whose timestamp went backwards are dropped. The driver on the
    // quadruped platform occasionally republishes the previous frame.
    if (s.stamp_ns != 0 && s.stamp_ns <= last_imu_stamp_ns_) {
        RCLCPP_DEBUG(rclcpp::get_logger("eval"), "[eval] stale imu sample, drop");
        return false;
    }
    last_imu_stamp_ns_ = s.stamp_ns;

    // Sum the four foot forces as the overall support force. A single failed leg
    // is invisible this way, hence the variance is examined as well.
    double total = 0.0;
    for (int i = 0; i < 4; ++i) {
        total += std::fabs(s.foot_force[i]);
    }
    force_window_.push_back(total);
    while (force_window_.size() > cfg_.slip_window_frames) {
        force_window_.pop_front();
    }

    // IMU shake = how far the acceleration magnitude deviates from gravity plus
    // the angular velocity magnitude
    double ax = s.imu_acc[0], ay = s.imu_acc[1], az = s.imu_acc[2];
    double gx = s.imu_gyro[0], gy = s.imu_gyro[1], gz = s.imu_gyro[2];
    double acc_norm = std::sqrt(ax * ax + ay * ay + az * az);
    double shake = std::fabs(acc_norm - 9.81) + std::sqrt(gx * gx + gy * gy + gz * gz);

    imu_shake_window_.push_back(shake);
    while (imu_shake_window_.size() > cfg_.slip_window_frames) {
        imu_shake_window_.pop_front();
    }

    reportSensorAlive("imu", true, s.stamp_ns);
    return true;
}

bool ConfidenceEvaluator::pushAsrConfidence(double cfdc, uint64_t stamp_ns) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (cfdc < 0.0 || cfdc > 1.0) {
        RCLCPP_WARN(rclcpp::get_logger("eval"),
                    "[eval] asr confidence %f invalid, clamp", cfdc);
        cfdc = clamp01(cfdc);
    }
    // Voice results may arrive out of order (two streams run in parallel), so the
    // timestamp decides old versus new.
    if (stamp_ns != 0 && stamp_ns < last_asr_stamp_ns_) {
        return false;
    }
    last_asr_cfdc_ = cfdc;
    last_asr_stamp_ns_ = stamp_ns;
    reportSensorAlive("asr", true, stamp_ns);
    return true;
}

void ConfidenceEvaluator::reportSensorAlive(const std::string& name, bool alive,
                                            uint64_t stamp_ns) {
    // Internal function: the callers (pushImuSample / pushAsrConfidence) already
    // hold the lock, so it must not lock again. The publicly exposed version is
    // markSensor().
    for (size_t i = 0; i < sensor_count_; ++i) {
        if (sensor_names_[i] == name) {
            sensors_[i].alive = alive;
            sensors_[i].last_seen_ns = stamp_ns;
            return;
        }
    }
}

void ConfidenceEvaluator::markSensor(const std::string& name, bool alive,
                                     uint64_t stamp_ns) {
    std::lock_guard<std::mutex> lk(mtx_);
    reportSensorAlive(name, alive, stamp_ns);
}

double ConfidenceEvaluator::computeSlipProbability(uint64_t now_ns) const {
    if (force_window_.size() < 3) {
        // Not enough data: return a neutral value rather than 0, because 0 means
        // "certainly not slipping" which is far too optimistic.
        return 0.30;
    }

    double m = mean(force_window_);
    double var = variance(force_window_, m);

    // Relative magnitude of the force variance, plus IMU shake
    double rel_var = (m > 1e-3) ? std::sqrt(var) / m : 1.0;
    double shake = computeImuShake();

    // Both produce a 0~1 score; take the larger one (whichever is worse wins)
    double var_score = clamp01(rel_var / cfg_.slip_force_ratio);
    double shake_score = clamp01(shake / cfg_.imu_shake_thr);

    double prob = std::max(var_score, shake_score);

    // Hard event: exceptionally large shake is pushed above 0.8 so the state
    // machine drops a level immediately.
    if (shake > cfg_.imu_shake_thr * 1.5 || rel_var > cfg_.slip_force_ratio * 1.5) {
        prob = std::max(prob, 0.82);
    }
    return clamp01(prob);
}

double ConfidenceEvaluator::computeImuShake() const {
    return mean(imu_shake_window_);
}

double ConfidenceEvaluator::computeSensorHealth(uint64_t now_ns) const {
    if (sensor_count_ == 0) return 1.0;
    uint64_t timeout_ns = static_cast<uint64_t>(cfg_.sensor_timeout_ms) * 1000000ULL;

    size_t alive_cnt = 0;
    for (size_t i = 0; i < sensor_count_; ++i) {
        bool ok = sensors_[i].alive;
        if (ok && timeout_ns > 0 && now_ns > sensors_[i].last_seen_ns) {
            if (now_ns - sensors_[i].last_seen_ns > timeout_ns) {
                ok = false;
            }
        }
        if (ok) ++alive_cnt;
    }
    return static_cast<double>(alive_cnt) / static_cast<double>(sensor_count_);
}

ConfidenceEstimate ConfidenceEvaluator::evaluate(uint64_t now_ns) {
    std::lock_guard<std::mutex> lk(mtx_);

    ConfidenceEstimate est;

    // ---- 1. slip ----
    if (force_window_.size() < 3) {
        // Just started, the window is not full yet. Do not report danger here, or
        // the system alarms the moment it boots.
        est.slip_prob = 0.30;
        est.degraded_sensors.emplace_back("foot_force(warming up)");
    } else {
        est.slip_prob = computeSlipProbability(now_ns);
    }
    est.slip_event = (est.slip_prob >= 0.80);   // 0.80 and above counts as a hard event

    // ---- 2. voice ----
    // Voice results go stale: with no new result for 3 seconds the channel is
    // assumed degraded.
    // Pitfall: this was ignored at first, and when the ASR node died the system
    // kept reporting HIGH, which is dangerous.
    uint64_t asr_fresh_ns = 3000ULL * 1000000ULL;
    if (last_asr_stamp_ns_ == 0 ||
        (now_ns > last_asr_stamp_ns_ && now_ns - last_asr_stamp_ns_ > asr_fresh_ns)) {
        est.asr_cfdc = cfg_.asr_floor;
        est.degraded_sensors.emplace_back("asr(stale)");
    } else {
        est.asr_cfdc = last_asr_cfdc_;
    }

    // ---- 3. sensor health ----
    est.sensor_health = computeSensorHealth(now_ns);
    for (size_t i = 0; i < sensor_count_; ++i) {
        uint64_t timeout_ns = static_cast<uint64_t>(cfg_.sensor_timeout_ms) * 1000000ULL;
        bool dead = !sensors_[i].alive;
        if (!dead && now_ns > sensors_[i].last_seen_ns + timeout_ns) {
            dead = true;
        }
        if (dead) {
            est.degraded_sensors.emplace_back(sensor_names_[i] + "(timeout)");
        }
    }

    // ---- 4. fusion ----
    // For slip, smaller is better, so invert it
    double slip_health = 1.0 - clamp01(est.slip_prob);
    double wsum = cfg_.w_slip + cfg_.w_asr + cfg_.w_sensor;

    est.fused_kappa = (cfg_.w_slip * slip_health +
                       cfg_.w_asr  * est.asr_cfdc +
                       cfg_.w_sensor * est.sensor_health) / wsum;

    // A completely failed channel pushes kappa down directly.
    // This is a hard rule: a weighted average would dilute a single failed
    // channel, so it cannot rely on the average alone.
    if (est.sensor_health < 0.5 || est.asr_cfdc <= cfg_.asr_floor) {
        est.fused_kappa = std::min(est.fused_kappa, 0.45);
    }

    est.fused_kappa = clamp01(est.fused_kappa);
    return est;
}

void ConfidenceEvaluator::reset() {
    std::lock_guard<std::mutex> lk(mtx_);
    force_window_.clear();
    imu_shake_window_.clear();
    last_asr_cfdc_ = 1.0;
    last_asr_stamp_ns_ = 0;
    last_imu_stamp_ns_ = 0;
    for (size_t i = 0; i < kMaxSensors; ++i) {
        sensors_[i].alive = false;
        sensors_[i].last_seen_ns = 0;
    }
    RCLCPP_INFO(rclcpp::get_logger("eval"), "[eval] reset");
}

}  // namespace ma_arbiter
