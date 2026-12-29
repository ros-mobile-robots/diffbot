// Unit tests of the wheel PID (lib/pid) on the PC, with GoogleTest. Run them with:
//   pio test -e native_googletest
#include <gtest/gtest.h>

#include <string>

#include "pid.h"

// Fixed gains and limits of these tests, independent of the robot's tuning (K_P, K_I, K_D and
// PWM_MAX in lib/config/diffbot_base_config.h), so that a change of the tuning doesn't change what
// the tests check
constexpr float TEST_KP = 0.6f;
constexpr float TEST_KI = 0.3f;
constexpr float TEST_KD = 0.5f;
constexpr float OUTPUT_LIMIT = 255.0f;  // in PWM units, like the output

// A wheel that is held back: it should turn at the target speed and hardly turns
constexpr float TARGET_RAD_S = 10.0f;
constexpr float HELD_BACK_RAD_S = 0.2f;

// Control steps after which the output for the held back wheel is at its limit. The error of
// 9.8 rad/s is added to the integral in each step, until the output is beyond its limit in step 85,
// or in step 89 with a negative I gain
constexpr int STEPS_TO_OUTPUT_LIMIT = 100;

// A speed that no wheel reaches. As a target or as a measured speed, it takes the output to its
// limit in one step, with the P part alone: 0.6 * 1000 rad/s is 600
constexpr float SPEED_BEYOND_OUTPUT_LIMIT_RAD_S = 1000.0f;

// A small difference between two speeds
constexpr float SPEED_CHANGE_RAD_S = 1.0f;

// Outputs and sums of errors are near 1000 at most, and the gains are floats
constexpr double TOLERANCE = 1e-4;

// The PID with the test's gains
class PidTest : public ::testing::Test
{
protected:
    diffbot::PID pid_{-OUTPUT_LIMIT, OUTPUT_LIMIT, TEST_KP, TEST_KI, TEST_KD};
};

TEST_F(PidTest, StateIsZeroWhenConstructed)
{
    EXPECT_EQ(pid_.proportional(), 0.0);
    EXPECT_EQ(pid_.integral(), 0.0);
    EXPECT_EQ(pid_.derivative(), 0.0);
    EXPECT_EQ(pid_.prev_error(), 0.0);
}

// In the first step, P, I and D all see the error of 1 rad/s, D because the previous error is zero
TEST_F(PidTest, FirstOutputIsTheSumOfTheThreeGainsForAnErrorOfOne)
{
    EXPECT_NEAR(pid_.compute(1.0f, 0.0f), TEST_KP + TEST_KI + TEST_KD, TOLERANCE);
}

// With all gains at 1 and an error of 4 rad/s in both steps, the output would be 4 + 4 + 4 = 12 in
// the first one. The D part alone pushes it beyond the limit of 10, so the error isn't stored. In
// the second step, the error hasn't changed. D is zero, and the output is 4 + 4 + 0 = 8
TEST_F(PidTest, IntegralWaitsWhileTheDerivativePushesTheOutputBeyondItsLimit)
{
    diffbot::PID pid(-10.0f, 10.0f, 1.0f, 1.0f, 1.0f);

    EXPECT_NEAR(pid.compute(4.0f, 0.0f), 10.0, TOLERANCE);
    EXPECT_NEAR(pid.integral(), 0.0, TOLERANCE);

    EXPECT_NEAR(pid.compute(4.0f, 0.0f), 8.0, TOLERANCE);
    EXPECT_NEAR(pid.integral(), 4.0, TOLERANCE);
}

TEST_F(PidTest, ResetClearsTheStoredState)
{
    pid_.compute(TARGET_RAD_S, HELD_BACK_RAD_S);
    // A changed error, so that the derivative isn't zero either
    pid_.compute(TARGET_RAD_S, HELD_BACK_RAD_S + SPEED_CHANGE_RAD_S);

    pid_.reset();

    EXPECT_EQ(pid_.proportional(), 0.0);
    EXPECT_EQ(pid_.integral(), 0.0);
    EXPECT_EQ(pid_.derivative(), 0.0);
    EXPECT_EQ(pid_.prev_error(), 0.0);
}

// A direction in which the wheel should turn. The tests with this parameter run once for each
struct Direction
{
    const char* name;  ///< The case's name in the test's output
    float sign;        ///< The sign of the target speed
};

class PidDirectionTest : public PidTest, public ::testing::WithParamInterface<Direction>
{
protected:
    // Runs control steps with the held back wheel until the output is at its limit
    void reachOutputLimit(diffbot::PID& pid)
    {
        for (int step = 0; step < STEPS_TO_OUTPUT_LIMIT; ++step)
            pid.compute(target_, held_back_);
    }

    const float sign_ = GetParam().sign;
    const float target_ = sign_ * TARGET_RAD_S;
    const float held_back_ = sign_ * HELD_BACK_RAD_S;
};

TEST_P(PidDirectionTest, OutputStopsAtItsLimit)
{
    EXPECT_EQ(pid_.compute(sign_ * SPEED_BEYOND_OUTPUT_LIMIT_RAD_S, 0.0f), sign_ * OUTPUT_LIMIT);
}

TEST_P(PidDirectionTest, IntegralStaysConstantAtTheOutputLimitWhileTheWheelIsTooSlow)
{
    reachOutputLimit(pid_);
    const double integral_at_limit = pid_.integral();

    for (int step = 0; step < STEPS_TO_OUTPUT_LIMIT; ++step)
        EXPECT_EQ(pid_.compute(target_, held_back_), sign_ * OUTPUT_LIMIT);

    EXPECT_EQ(pid_.integral(), integral_at_limit);
}

// With a negative I gain, the same error drives the output to the other limit
TEST_P(PidDirectionTest, IntegralStaysConstantAtTheOtherLimitWithANegativeIGain)
{
    pid_.updateConstants(TEST_KP, -TEST_KI, TEST_KD);
    reachOutputLimit(pid_);
    const double integral_at_limit = pid_.integral();

    for (int step = 0; step < STEPS_TO_OUTPUT_LIMIT; ++step)
        EXPECT_EQ(pid_.compute(target_, held_back_), -sign_ * OUTPUT_LIMIT);

    EXPECT_EQ(pid_.integral(), integral_at_limit);
}

// The gains can change while the robot drives. After a higher I gain, the stored integral alone can
// exceed the output's range. A wheel that is too fast has to reduce the integral then, although the
// output is still at its limit
TEST_P(PidDirectionTest, IntegralShrinksAtTheOutputLimitWhenTheWheelIsTooFast)
{
    reachOutputLimit(pid_);
    const double integral_at_limit = pid_.integral();
    pid_.updateConstants(TEST_KP, 2.0f * TEST_KI, TEST_KD);

    const double output = pid_.compute(target_, target_ + sign_ * SPEED_CHANGE_RAD_S);

    EXPECT_EQ(output, sign_ * OUTPUT_LIMIT);
    EXPECT_NEAR(pid_.integral(), integral_at_limit - sign_ * SPEED_CHANGE_RAD_S, TOLERANCE);
}

// With an I gain of zero, errors act through the P and D parts only. Their sum must not act later,
// when the gain is changed again
TEST_P(PidDirectionTest, IntegralStaysZeroWhileTheIGainIsZero)
{
    pid_.updateConstants(TEST_KP, 0.0f, TEST_KD);

    for (int step = 0; step < STEPS_TO_OUTPUT_LIMIT; ++step)
    {
        pid_.compute(target_, held_back_);
        ASSERT_EQ(pid_.integral(), 0.0);
    }
}

// Two messages with gains can arrive between two control steps. The first one switches the integral
// off, and the second one must not bring the old sum back
TEST_P(PidDirectionTest, IntegralIsClearedWhenTheIGainIsZeroBetweenTwoSteps)
{
    reachOutputLimit(pid_);

    pid_.updateConstants(TEST_KP, 0.0f, TEST_KD);
    EXPECT_EQ(pid_.integral(), 0.0);

    pid_.updateConstants(TEST_KP, TEST_KI, TEST_KD);
    EXPECT_EQ(pid_.integral(), 0.0);
}

// A stop: the wheel turns at its target speed when the target becomes zero. The error jumps from
// zero to the wheel's speed, against the direction of travel. Only P and D act on this error
TEST_P(PidDirectionTest, OutputHasOnlyPAndDWhenTheTargetBecomesZero)
{
    reachOutputLimit(pid_);
    pid_.compute(target_, target_);

    const double output = pid_.compute(0.0f, target_);

    EXPECT_NEAR(output, -target_ * (TEST_KP + TEST_KD), TOLERANCE);
}

// The first speed is so high that the output is at its limit. Nothing stored before the zero
// target may come back there, and nothing may be stored after it
TEST_P(PidDirectionTest, IntegralStaysZeroWhileTheTargetIsZero)
{
    reachOutputLimit(pid_);

    for (const float speed_rad_s : {SPEED_BEYOND_OUTPUT_LIMIT_RAD_S,
                                    -SPEED_BEYOND_OUTPUT_LIMIT_RAD_S, HELD_BACK_RAD_S,
                                    -HELD_BACK_RAD_S})
    {
        pid_.compute(0.0f, speed_rad_s);
        EXPECT_EQ(pid_.integral(), 0.0) << "at a wheel speed of " << speed_rad_s << " rad/s";
    }
}

// A target that changes its sign without a zero in between doesn't clear the integral. The output
// first keeps its direction, and the integral shrinks by the new error in each step
TEST_P(PidDirectionTest, IntegralShrinksStepByStepWhenTheTargetChangesItsSign)
{
    reachOutputLimit(pid_);
    const double integral_before = pid_.integral();

    const double first_output = pid_.compute(-target_, 0.0f);
    EXPECT_NEAR(pid_.integral(), integral_before - target_, TOLERANCE);
    EXPECT_GT(sign_ * first_output, 0.0);

    pid_.compute(-target_, 0.0f);
    EXPECT_NEAR(pid_.integral(), integral_before - 2 * target_, TOLERANCE);
}

TEST_P(PidDirectionTest, OutputAfterAResetIsThatOfANewPid)
{
    diffbot::PID new_pid(-OUTPUT_LIMIT, OUTPUT_LIMIT, TEST_KP, TEST_KI, TEST_KD);
    reachOutputLimit(pid_);

    pid_.reset();

    EXPECT_EQ(pid_.compute(target_, held_back_), new_pid.compute(target_, held_back_));
}

INSTANTIATE_TEST_SUITE_P(
    Directions, PidDirectionTest,
    ::testing::Values(Direction{"Forward", 1.0f}, Direction{"Backward", -1.0f}),
    [](const ::testing::TestParamInfo<Direction>& info) { return std::string(info.param.name); });

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
