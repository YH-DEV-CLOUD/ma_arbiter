// confidence_evaluator.h
// Three inputs -> one confidence value. This step makes no decision, it only
// "evaluates". Decisions live in hysteresis_state_machine; do not mix the two.
//

#ifndef MA_ARBITER_CONFIDENCE_EVALUATOR_H_
#define MA_ARBITER_CONFIDENCE_EVALUATOR_H_

#include <cstdint>
#include <deque>
#include <string>
#include <vector>
#include <mutex>

namespace ma_arbiter {

// One frame of raw sensor samples, all pulled from the topics published by the
// quadruped platform.
struct RawSample {
    double   foot_force[4] = {0.0, 0.0, 0.0, 0.0}; // four foot contact forces, N, order FL FR RL RR
    double   imu_acc[3]    = {0.0, 0.0, 0.0};      // m/s^2
    double   imu_gyro[3]   = {0.0, 0.0, 0.0};      // rad/s
    double   joint_torque[12] = {0.0};             // 12 joint torques
    uint64_t stamp_ns = 0;
    bool     valid = false;   // whether the data itself is trustworthy
};

// Evaluator configuration
struct EvaluatorConfig {
    // Slip detection: detect sudden changes in foot contact force. A larger
    // window is steadier but slower.
    // Pitfall note: 5 frames was the first attempt; on wet surfaces the variance
    // was too large, and only 15 frames became stable.
    uint32_t slip_window_frames = 15;
    // Multiple of force bursts relative to the sliding mean
    double   slip_force_ratio = 2.4;
    // IMU shake threshold; above this the attitude is considered unstable
    double   imu_shake_thr = 6.5;
    // Sensor timeout (ms); no data for longer than this counts as offline
    uint32_t sensor_timeout_ms = 300;
    // Lowest meaningful ASR confidence; below this it counts as "did not hear"
    // rather than "heard but unsure"
    double   asr_floor = 0.05;
    // Weights for the three channels; they need not sum to 1, normalisation is
    // done internally.
    double   w_slip = 0.45;
    double   w_asr  = 0.35;
    double   w_sensor = 0.20;
};

// Evaluation result
struct ConfidenceEstimate {
    double slip_prob    = 0.0;   // 0~1
    double asr_cfdc     = 1.0;
    double sensor_health = 1.0;
    double fused_kappa  = 1.0;   // weighted overall confidence, 0~1
    bool   slip_event   = false; // hard event
    std::vector<std::string> degraded_sensors;  // names of offline sensors, for logging
};

class ConfidenceEvaluator {
public:
    ConfidenceEvaluator();
    ~ConfidenceEvaluator() = default;

    bool configure(const EvaluatorConfig& cfg);
    EvaluatorConfig getConfig() const;

    // Feed one frame of IMU / foot data. Returns false when the data is invalid
    // and was dropped.
    bool pushImuSample(const RawSample& s);

    // Speech side is fed separately; the ASR node computes the confidence and
    // sends it over.
    bool pushAsrConfidence(double cfdc, uint64_t stamp_ns);

    // Sensor heartbeat. Whichever channel drops is marked here.
    // Public interface, takes the lock itself.
    void markSensor(const std::string& name, bool alive, uint64_t stamp_ns);

    // Compute once. The upper layer calls this at a fixed rate.
    ConfidenceEstimate evaluate(uint64_t now_ns);

    // Clear all windows. Used when switching scenarios.
    void reset();

private:
    // Internal unlocked version; the caller must already hold the lock.
    void reportSensorAlive(const std::string& name, bool alive, uint64_t stamp_ns);

    // Compute slip probability from foot contact force
    double computeSlipProbability(uint64_t now_ns) const;

    // Compute shake from the IMU
    double computeImuShake() const;

    // Sensor health: how much each lost channel costs
    double computeSensorHealth(uint64_t now_ns) const;

    mutable std::mutex mtx_;
    EvaluatorConfig cfg_;

    // Sliding window of foot contact force. Only the sum is stored (to judge
    // overall instability); storing 4xN would be too much.
    std::deque<double> force_window_;
    std::deque<double> imu_shake_window_;

    double last_asr_cfdc_;
    uint64_t last_asr_stamp_ns_;

    struct SensorStatus {
        bool alive = false;
        uint64_t last_seen_ns = 0;
    };
    // These channels are mandatory. Every missing one lowers the health value.
    SensorStatus sensors_[8];
    std::string sensor_names_[8];
    size_t sensor_count_;

    uint64_t last_imu_stamp_ns_;
};

}  // namespace ma_arbiter

#endif  // MA_ARBITER_CONFIDENCE_EVALUATOR_H_
