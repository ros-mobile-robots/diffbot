// Unit tests of AdafruitMotorController (lib/motor_controllers/adafruit_feather_wing) on the PC,
// with GoogleTest and a stand-in for Adafruit's library (test/fakes/arduino_libraries). They check
// which calls the library gets and in which order, not what the chips do with them. Run them with:
//   pio test -e native_googletest
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include <Adafruit_MotorShield.h>

#include "adafruit_feather_wing/adafruit_feather_wing.h"

// Any port of the motor driver. The stand-in has the same motor on all of them
constexpr int MOTOR_NUMBER = 3;

// Motor commands in PWM units, from -255 to 255 on the robot. The first one drives a wheel, and the
// next one follows in the same or in the other direction
constexpr int DRIVING_PWM = 120;
constexpr int NEXT_PWM = 5;

using Calls = std::vector<std::string>;

// The library's calls as the stand-in records them
const std::string RUN_FORWARD = "run " + std::to_string(FORWARD);
const std::string RUN_BACKWARD = "run " + std::to_string(BACKWARD);
const std::string RUN_RELEASE = "run " + std::to_string(RELEASE);
const std::string FULL_OFF = "fullOff";
const std::string SET_NEXT_DUTY = "setSpeed " + std::to_string(NEXT_PWM);

class AdafruitMotorControllerTest : public ::testing::Test
{
protected:
    // Sets the motor command and returns the calls to the library that it caused
    Calls setSpeedAndCollectCalls(int value)
    {
        Adafruit_DCMotor::getCalls().clear();
        motor_controller_.setSpeed(value);
        return Adafruit_DCMotor::getCalls();
    }

    diffbot::AdafruitMotorController motor_controller_{MOTOR_NUMBER};
};

// Nothing is known about the outputs before the first command, so it always begins with a full off
TEST_F(AdafruitMotorControllerTest, RequestsFullOffFirstWhenTheFirstCommandIsForward)
{
    EXPECT_EQ(setSpeedAndCollectCalls(NEXT_PWM), (Calls{FULL_OFF, RUN_FORWARD, SET_NEXT_DUTY}));
}

TEST_F(AdafruitMotorControllerTest, RequestsFullOffFirstWhenTheFirstCommandIsBackward)
{
    EXPECT_EQ(setSpeedAndCollectCalls(-NEXT_PWM), (Calls{FULL_OFF, RUN_BACKWARD, SET_NEXT_DUTY}));
}

TEST_F(AdafruitMotorControllerTest, RequestsFullOffAndReleaseWhenTheFirstCommandIsZero)
{
    EXPECT_EQ(setSpeedAndCollectCalls(0), (Calls{FULL_OFF, RUN_RELEASE}));
}

TEST_F(AdafruitMotorControllerTest, ChangesOnlyTheDutyWhileTheDirectionStays)
{
    motor_controller_.setSpeed(DRIVING_PWM);
    EXPECT_EQ(setSpeedAndCollectCalls(NEXT_PWM), (Calls{RUN_FORWARD, SET_NEXT_DUTY}));

    motor_controller_.setSpeed(-DRIVING_PWM);
    EXPECT_EQ(setSpeedAndCollectCalls(-NEXT_PWM), (Calls{RUN_BACKWARD, SET_NEXT_DUTY}));
}

// The library writes the direction and the duty one after the other. If the direction came first,
// the motor driver could have the new direction with the old duty until the duty arrives
TEST_F(AdafruitMotorControllerTest, RequestsFullOffBeforeChangingDirection)
{
    motor_controller_.setSpeed(DRIVING_PWM);
    EXPECT_EQ(setSpeedAndCollectCalls(-NEXT_PWM), (Calls{FULL_OFF, RUN_BACKWARD, SET_NEXT_DUTY}));

    motor_controller_.setSpeed(-DRIVING_PWM);
    EXPECT_EQ(setSpeedAndCollectCalls(NEXT_PWM), (Calls{FULL_OFF, RUN_FORWARD, SET_NEXT_DUTY}));
}

TEST_F(AdafruitMotorControllerTest, RequestsFullOffAndReleaseForZero)
{
    motor_controller_.setSpeed(DRIVING_PWM);
    EXPECT_EQ(setSpeedAndCollectCalls(0), (Calls{FULL_OFF, RUN_RELEASE}));

    motor_controller_.setSpeed(-DRIVING_PWM);
    EXPECT_EQ(setSpeedAndCollectCalls(0), (Calls{FULL_OFF, RUN_RELEASE}));
}

TEST_F(AdafruitMotorControllerTest, RequestsReleaseAgainOnRepeatedZero)
{
    motor_controller_.setSpeed(0);

    EXPECT_EQ(setSpeedAndCollectCalls(0), (Calls{FULL_OFF, RUN_RELEASE}));
}

// A release counts as a direction of its own, also when the motor starts in its old direction
// again. The library's setSpeed() ends the full off, so it has to be the last call
TEST_F(AdafruitMotorControllerTest, RequestsFullOffFirstAndTheDutyLastWhenAReleasedMotorStarts)
{
    motor_controller_.setSpeed(DRIVING_PWM);
    motor_controller_.setSpeed(0);

    EXPECT_EQ(setSpeedAndCollectCalls(NEXT_PWM), (Calls{FULL_OFF, RUN_FORWARD, SET_NEXT_DUTY}));
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
