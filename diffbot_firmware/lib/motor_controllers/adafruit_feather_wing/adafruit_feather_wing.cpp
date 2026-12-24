#include "adafruit_feather_wing/adafruit_feather_wing.h"

#include <stdint.h>
#include <stdlib.h>

#include <Adafruit_MotorShield.h>


diffbot::AdafruitMotorController::AdafruitMotorController(uint8_t motor_num, uint8_t addr)
{
    motor_driver_ = Adafruit_MotorShield(addr);
    // Select which 'port' (motor pin) M1, M2, M3 or M4.
    pMotor_ = motor_driver_.getMotor(motor_num);
}

void diffbot::AdafruitMotorController::begin(uint16_t freq)
{
    motor_driver_.begin(freq);
}

void diffbot::AdafruitMotorController::setSpeed(int value)
{
    if (value == 0)
    {
        // Every zero requests both again, also when the motor is already released
        pMotor_->fullOff();
        pMotor_->run(RELEASE);
        last_run_command_ = RELEASE;
        return;
    }

    const uint8_t direction = value > 0 ? FORWARD : BACKWARD;
    if (direction != last_run_command_)
    {
        // The header says why the PWM output is off while the direction changes
        pMotor_->fullOff();
    }
    pMotor_->run(direction);
    last_run_command_ = direction;

    // The library takes the duty as a value from 0 to 255, without a sign
    pMotor_->setSpeed(abs(value));
}
