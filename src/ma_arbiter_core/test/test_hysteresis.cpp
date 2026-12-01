// test_hysteresis.cpp
// C++ version of the same case set as test_hysteresis.py. The two must be
// changed together.

#include <gtest/gtest.h>

#include "ma_arbiter/hysteresis_state_machine.h"

using namespace ma_arbiter;

namespace {

// Build a default config, kept consistent with config/arbiter.yaml
HysteresisConfig makeCfg() {
    HysteresisConfig c;
    c.slip_high_max = 0.20;
    c.slip_low_min = 0.45;
    c.asr_high_min = 0.85;
    c.asr_low_max = 0.60;
    c.hyst_band = 0.15;
    c.up_confirm_cycles = 12;
    c.down_confirm_cycles = 3;
    c.sensor_fail_thr = 0.35;
    return c;
}

ConfidenceInput makeInput(double slip, double asr, double sensor = 1.0,
                          bool slip_event = false) {
    ConfidenceInput in;
    in.slip_prob = slip;
    in.asr_cfdc = asr;
    in.sensor_health = sensor;
    in.slip_event = slip_event;
    in.stamp_ns = 1000;
    return in;
}

}  // namespace

TEST(Hysteresis, DryRoadStaysHigh) {
    HysteresisStateMachine sm;
    ASSERT_TRUE(sm.configure(makeCfg()));

    ArbitrationResult r;
    for (int i = 0; i < 50; ++i) {
        r = sm.update(makeInput(0.05, 0.95));
    }
    EXPECT_EQ(r.level, ConfLevel::LEVEL_HIGH);
    EXPECT_TRUE(r.allow_nav);
    EXPECT_EQ(r.cmd_granularity, 3u);
}

TEST(Hysteresis, SlipDegradesWithinConfirmCycles) {
    HysteresisStateMachine sm;
    ASSERT_TRUE(sm.configure(makeCfg()));

    ArbitrationResult r;
    for (uint32_t i = 0; i < makeCfg().down_confirm_cycles; ++i) {
        r = sm.update(makeInput(0.9, 0.9, 1.0, true));
    }
    EXPECT_EQ(r.level, ConfLevel::LEVEL_LOW);
    EXPECT_FALSE(r.allow_nav) << "the low level must not allow navigation";
    EXPECT_FALSE(r.use_voice) << "the low level should switch to the non-voice channel";
    EXPECT_TRUE(r.buzzer);
}

TEST(Hysteresis, RecoveryIsSlow) {
    HysteresisStateMachine sm;
    ASSERT_TRUE(sm.configure(makeCfg()));

    for (int i = 0; i < 5; ++i) {
        sm.update(makeInput(0.9, 0.9, 1.0, true));
    }
    ASSERT_EQ(sm.peek().level, ConfLevel::LEVEL_LOW);

    // The vote window needs 3 clean frames before raw evaluation turns HIGH,
    // and then up_confirm_cycles more to confirm it. Total: 12 + 3 - 1 = 14.
    const uint32_t kRecoverFrames = makeCfg().up_confirm_cycles + 3 - 1;

    ArbitrationResult r;
    for (uint32_t i = 0; i < kRecoverFrames - 1; ++i) {
        r = sm.update(makeInput(0.02, 0.98));
    }
    EXPECT_EQ(r.level, ConfLevel::LEVEL_LOW)
        << (kRecoverFrames - 1) << " frames should not be enough to climb back";

    r = sm.update(makeInput(0.02, 0.98));
    EXPECT_EQ(r.level, ConfLevel::LEVEL_HIGH);
}

TEST(Hysteresis, NoChatterAroundThreshold) {
    HysteresisStateMachine sm;
    ASSERT_TRUE(sm.configure(makeCfg()));

    // First push it down to MID
    for (int i = 0; i < 10; ++i) {
        sm.update(makeInput(0.30, 0.70));
    }

    int switches = 0;
    ConfLevel prev = sm.peek().level;
    for (int i = 0; i < 100; ++i) {
        double slip = (i % 2 == 0) ? 0.18 : 0.22;
        ArbitrationResult r = sm.update(makeInput(slip, 0.90));
        if (r.changed) {
            ++switches;
            (void)prev;
            prev = r.level;
        }
    }
    // A 15% hysteresis band keeps 0.18 out of HIGH (0.17 is the entry line)
    EXPECT_LE(switches, 1) << "threshold jitter caused frequent switching, hysteresis is not working";
}

TEST(Hysteresis, AsrLowDegrades) {
    HysteresisStateMachine sm;
    ASSERT_TRUE(sm.configure(makeCfg()));
    ArbitrationResult r;
    for (int i = 0; i < 5; ++i) {
        r = sm.update(makeInput(0.05, 0.40));
    }
    EXPECT_EQ(r.level, ConfLevel::LEVEL_LOW);
    EXPECT_EQ(r.reason, DegradeReason::REASON_ASR_LOW);
}

TEST(Hysteresis, SensorFailDegrades) {
    HysteresisStateMachine sm;
    ASSERT_TRUE(sm.configure(makeCfg()));
    ArbitrationResult r;
    for (int i = 0; i < 5; ++i) {
        r = sm.update(makeInput(0.05, 0.95, 0.10));
    }
    EXPECT_EQ(r.level, ConfLevel::LEVEL_LOW);
}

TEST(Hysteresis, EstopBypassesHysteresis) {
    // An emergency stop must take effect immediately, without waiting 3 frames
    HysteresisStateMachine sm;
    ASSERT_TRUE(sm.configure(makeCfg()));

    ConfidenceInput in = makeInput(0.01, 0.99);
    in.estop = true;
    ArbitrationResult r = sm.update(in);
    EXPECT_EQ(r.level, ConfLevel::LEVEL_LOW);
    EXPECT_TRUE(r.changed);
}

TEST(Hysteresis, RejectsBadConfig) {
    HysteresisStateMachine sm;
    HysteresisConfig bad = makeCfg();
    bad.slip_low_min = 0.10;   // smaller than slip_high_max, should be rejected
    EXPECT_FALSE(sm.configure(bad));
}

TEST(Hysteresis, MidLevelNeedsConfirm) {
    HysteresisStateMachine sm;
    ASSERT_TRUE(sm.configure(makeCfg()));
    ArbitrationResult r;
    for (int i = 0; i < 10; ++i) {
        r = sm.update(makeInput(0.30, 0.70));
    }
    EXPECT_EQ(r.level, ConfLevel::LEVEL_MID);
    EXPECT_TRUE(r.need_confirm) << "the mid level must require confirmation";
    EXPECT_EQ(r.cmd_granularity, 2u) << "mid level granularity should reduce to a single step";
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
