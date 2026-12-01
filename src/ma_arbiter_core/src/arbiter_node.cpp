// arbiter_node.cpp
// Arbitration main node. A 50Hz timer runs once per cycle:
// sample -> evaluate -> state machine -> dispatch
// The multi-language redundancy flag was added on 2026-11-05, see
// multi_lang_listener.py

#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <sstream>
#include <iomanip>
#include <atomic>
#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include "ma_arbiter/confidence_evaluator.h"
#include "ma_arbiter/hysteresis_state_machine.h"
#include "ma_arbiter_msgs/msg/arbitration_state.hpp"

using namespace std::chrono_literals;

namespace ma_arbiter {

class ArbiterNode : public rclcpp::Node {
public:
    ArbiterNode() : rclcpp::Node("ma_arbiter") {
        // ------- parameters -------
        // All thresholds live here, never hard-coded in logic. /config/arbiter.yaml
        // is pulled in by the launch file.
        this->declare_parameter("slip_high_max", 0.20);
        this->declare_parameter("slip_low_min", 0.45);
        this->declare_parameter("asr_high_min", 0.85);
        this->declare_parameter("asr_low_max", 0.60);
        this->declare_parameter("hyst_band", 0.15);
        this->declare_parameter("up_confirm_cycles", 12);
        this->declare_parameter("down_confirm_cycles", 3);
        this->declare_parameter("sensor_fail_thr", 0.35);
        this->declare_parameter("slip_window_frames", 15);
        this->declare_parameter("sensor_timeout_ms", 300);
        this->declare_parameter("tick_hz", 50.0);

        loadParams();

        // ------- evaluator & state machine -------
        evaluator_ = std::make_unique<ConfidenceEvaluator>();
        evaluator_->configure(eval_cfg_);

        sm_ = std::make_unique<HysteresisStateMachine>();
        if (!sm_->configure(hyst_cfg_)) {
            // Do not limp along with bad parameters; aborting beats running sick
            RCLCPP_FATAL(this->get_logger(), "state machine config rejected, abort");
            throw std::runtime_error("bad hysteresis config");
        }

        // ------- subscriptions -------
        // Native topics of the quadruped platform, names kept identical to robot_msgs
        sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/robot/imu", rclcpp::SensorDataQoS(),
            std::bind(&ArbiterNode::onImu, this, std::placeholders::_1));

        sub_joint_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/robot/joint_state", 20,
            std::bind(&ArbiterNode::onJoint, this, std::placeholders::_1));

        // Foot force. The quadruped platform has no direct force-sensor topic; it
        // is computed by the low-level driver and published on /robot/leg_force
        // in newtons.
        sub_force_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "/robot/leg_force", 20,
            std::bind(&ArbiterNode::onLegForce, this, std::placeholders::_1));

        // Confidence from the ASR node, 0~1
        sub_asr_ = this->create_subscription<std_msgs::msg::Float32>(
            "/asr/confidence", 10,
            std::bind(&ArbiterNode::onAsrConf, this, std::placeholders::_1));

        // Emergency stop button, highest priority. Latching semantics are the
        // publisher's responsibility.
        sub_estop_ = this->create_subscription<std_msgs::msg::Bool>(
            "/safe/estop", 10,
            std::bind(&ArbiterNode::onEstop, this, std::placeholders::_1));

        // ------- publishers -------
        pub_state_ = this->create_publisher<ma_arbiter_msgs::msg::ArbitrationState>(
            "/arbiter/state", 10);
        // Natural language command for the interaction layer (already clipped to
        // the current granularity)
        pub_cmd_ = this->create_publisher<std_msgs::msg::String>(
            "/arbiter/voice_cmd", 10);
        // On/off switches for the buzzer and vibration motor
        pub_haptic_ = this->create_publisher<std_msgs::msg::Bool>(
            "/arbiter/haptic", 10);
        pub_buzzer_ = this->create_publisher<std_msgs::msg::Bool>(
            "/arbiter/buzzer", 10);

        // ------- main loop -------
        double hz = this->get_parameter("tick_hz").as_double();
        if (hz < 5.0 || hz > 200.0) {
            RCLCPP_WARN(this->get_logger(), "tick_hz=%.1f is not sane, falling back to 50", hz);
            hz = 50.0;
        }
        auto period = std::chrono::milliseconds(static_cast<int>(1000.0 / hz));
        timer_ = this->create_wall_timer(period, std::bind(&ArbiterNode::tick, this));

        RCLCPP_INFO(this->get_logger(), "ma_arbiter up, tick=%d ms", static_cast<int>(period.count()));
    }

private:
    void loadParams() {
        // Pull the parameters out into the two config structures
        hyst_cfg_.slip_high_max = this->get_parameter("slip_high_max").as_double();
        hyst_cfg_.slip_low_min = this->get_parameter("slip_low_min").as_double();
        hyst_cfg_.asr_high_min = this->get_parameter("asr_high_min").as_double();
        hyst_cfg_.asr_low_max = this->get_parameter("asr_low_max").as_double();
        hyst_cfg_.hyst_band = this->get_parameter("hyst_band").as_double();
        hyst_cfg_.up_confirm_cycles = static_cast<uint32_t>(
            this->get_parameter("up_confirm_cycles").as_int());
        hyst_cfg_.down_confirm_cycles = static_cast<uint32_t>(
            this->get_parameter("down_confirm_cycles").as_int());
        hyst_cfg_.sensor_fail_thr = this->get_parameter("sensor_fail_thr").as_double();

        eval_cfg_.slip_window_frames = static_cast<uint32_t>(
            this->get_parameter("slip_window_frames").as_int());
        eval_cfg_.sensor_timeout_ms = static_cast<uint32_t>(
            this->get_parameter("sensor_timeout_ms").as_int());
    }

    uint64_t nowNs() const {
        return this->now().nanoseconds();
    }

    void onImu(const sensor_msgs::msg::Imu::SharedPtr msg) {
        if (!msg) {
            return;
        }
        // Defensive: some drivers publish an all-zero IMU frame; such a frame must
        // not be treated as valid data.
        bool all_zero = true;
        for (int i = 0; i < 3; ++i) {
            if (std::fabs(msg->linear_acceleration.x) > 1e-6 ||
                std::fabs(msg->angular_velocity.x) > 1e-6) {
                all_zero = false;
                break;
            }
        }
        if (all_zero && drop_cnt_++ % 500 == 0) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "imu all-zero frame, is the low-level driver up");
        }

        RawSample s;
        s.imu_acc[0] = msg->linear_acceleration.x;
        s.imu_acc[1] = msg->linear_acceleration.y;
        s.imu_acc[2] = msg->linear_acceleration.z;
        s.imu_gyro[0] = msg->angular_velocity.x;
        s.imu_gyro[1] = msg->angular_velocity.y;
        s.imu_gyro[2] = msg->angular_velocity.z;
        s.stamp_ns = static_cast<uint64_t>(msg->header.stamp.sec) * 1000000000ULL +
                     static_cast<uint64_t>(msg->header.stamp.nanosec);
        s.valid = !all_zero;

        // Foot force arrives on a different topic; reuse the last value here
        // instead of zeroing it.
        std::copy(std::begin(last_force_), std::end(last_force_), std::begin(s.foot_force));
        evaluator_->pushImuSample(s);
    }

    void onLegForce(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (!msg || msg->data.size() < 4) {
            // This check is mandatory. The low-level driver occasionally publishes
            // an empty message while switching states.
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                                 "leg_force msg has %zu entries, expect 4", msg->data.size());
            return;
        }
        for (int i = 0; i < 4; ++i) {
            last_force_[i] = msg->data[i];
        }
        evaluator_->markSensor("foot_force", true, nowNs());
    }

    void onJoint(const sensor_msgs::msg::JointState::SharedPtr msg) {
        if (!msg || msg->position.empty()) {
            return;
        }
        evaluator_->markSensor("joint_state", true, nowNs());
    }

    void onAsrConf(const std_msgs::msg::Float32::SharedPtr msg) {
        if (!msg) return;
        double c = static_cast<double>(msg->data);
        if (std::isnan(c) || std::isinf(c)) {
            RCLCPP_ERROR(this->get_logger(), "ASR gave NaN/inf, that stream is broken");
            return;
        }
        if (!evaluator_->pushAsrConfidence(c, nowNs())) {
            RCLCPP_DEBUG(this->get_logger(), "asr conf rejected (stale)");
        }
    }

    void onEstop(const std_msgs::msg::Bool::SharedPtr msg) {
        if (!msg) return;
        if (msg->data) {
            RCLCPP_ERROR(this->get_logger(), "ESTOP asserted");
        }
        estop_.store(msg->data);
    }

    // Clip the command text according to granularity
    std::string clipByGranularity(const std::string& full, uint32_t gran, DegradeReason r) const {
        if (gran >= 3) return full;
        if (gran == 2) {
            // Mid level: keep only the first clause. Split on the comma.
            auto pos = full.find('.');
            if (pos == std::string::npos) pos = full.find(',');
            if (pos == std::string::npos) return full;
            return full.substr(0, pos);
        }
        // Low level plus shortest phrasing: use the reason template directly,
        // never concatenate.
        switch (r) {
            case DegradeReason::REASON_SLIP:     return "Slippery surface, I have stopped";
            case DegradeReason::REASON_ASR_LOW:  return "I did not catch that";
            case DegradeReason::REASON_SENSOR:   return "I cannot see clearly, please use the emergency stop";
            case DegradeReason::REASON_NEED_HUMAN: return "Please ask someone nearby for help";
            default: return "I have stopped";
        }
    }

    void tick() {
        uint64_t t = nowNs();

        ConfidenceEstimate est = evaluator_->evaluate(t);

        ConfidenceInput in;
        in.slip_prob = est.slip_prob;
        in.asr_cfdc = est.asr_cfdc;
        in.sensor_health = est.sensor_health;
        in.slip_event = est.slip_event;
        in.estop = estop_.load();
        in.stamp_ns = t;

        ArbitrationResult res = sm_->update(in);

        if (res.changed) {
            // The offline list is printed only at this moment; printing it every
            // tick is too noisy.
            std::ostringstream oss;
            for (auto& d : est.degraded_sensors) oss << d << " ";
            RCLCPP_WARN(this->get_logger(),
                        "LEVEL %s  slip=%.2f asr=%.2f sensor=%.2f dead=[%s]",
                        HysteresisStateMachine::levelToStr(res.level),
                        est.slip_prob, est.asr_cfdc, est.sensor_health, oss.str().c_str());
        }

        publishState(res, est, t);

        // Non-voice channel
        std_msgs::msg::Bool hb, bz;
        hb.data = res.vibrate;
        bz.data = res.buzzer;
        pub_haptic_->publish(hb);
        pub_buzzer_->publish(bz);

        // Voice command. The low level sends no speech (use_voice=false) and
        // relies only on non-voice alerts.
        if (res.use_voice) {
            std_msgs::msg::String cmd;
            cmd.data = clipByGranularity(last_nav_text_, res.cmd_granularity, res.reason);
            pub_cmd_->publish(cmd);
        }
    }

    void publishState(const ArbitrationResult& res, const ConfidenceEstimate& est, uint64_t t) {
        ma_arbiter_msgs::msg::ArbitrationState m;
        m.header.stamp = this->now();
        m.level = static_cast<uint8_t>(res.level);
        m.prev_level = static_cast<uint8_t>(res.prev_level);
        m.reason = static_cast<uint8_t>(res.reason);
        m.allow_nav = res.allow_nav;
        m.need_confirm = res.need_confirm;
        m.use_voice = res.use_voice;
        m.vibrate = res.vibrate;
        m.buzzer = res.buzzer;
        m.cmd_granularity = res.cmd_granularity;
        m.slip_prob = static_cast<float>(est.slip_prob);
        m.asr_cfdc = static_cast<float>(est.asr_cfdc);
        m.sensor_health = static_cast<float>(est.sensor_health);
        m.fused_kappa = static_cast<float>(est.fused_kappa);
        m.changed = res.changed;
        pub_state_->publish(m);
    }

    // ---- members ----
    std::unique_ptr<ConfidenceEvaluator> evaluator_;
    std::unique_ptr<HysteresisStateMachine> sm_;
    EvaluatorConfig eval_cfg_;
    HysteresisConfig hyst_cfg_;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joint_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_force_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_asr_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_estop_;

    rclcpp::Publisher<ma_arbiter_msgs::msg::ArbitrationState>::SharedPtr pub_state_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_cmd_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_haptic_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_buzzer_;

    rclcpp::TimerBase::SharedPtr timer_;
    std::atomic<bool> estop_{false};
    double last_force_[4] = {0.0, 0.0, 0.0, 0.0};
    std::string last_nav_text_{"Turn left at the crossing ahead, I will take you through"};
    uint32_t drop_cnt_ = 0;
};

}  // namespace ma_arbiter

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<ma_arbiter::ArbiterNode>();
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("main"), "startup failed: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
