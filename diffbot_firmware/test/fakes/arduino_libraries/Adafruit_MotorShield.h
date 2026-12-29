// Stand-in for the header of Adafruit's motor shield library in the PC tests. It has the parts that
// AdafruitMotorController uses, and it records each call to a motor instead of sending it
#ifndef FAKE_ADAFRUIT_MOTOR_SHIELD_H
#define FAKE_ADAFRUIT_MOTOR_SHIELD_H

#include <stdint.h>

#include <string>
#include <vector>

// The library's values for run()
#define FORWARD 1
#define BACKWARD 2
#define RELEASE 4

class Adafruit_DCMotor
{
public:
    void run(uint8_t command) { getCalls().push_back("run " + std::to_string(command)); }
    void setSpeed(uint8_t duty) { getCalls().push_back("setSpeed " + std::to_string(duty)); }
    void fullOff() { getCalls().push_back("fullOff"); }

    // Returns the calls to all motors, in their order. A test clears the list before the call that
    // it looks at
    static std::vector<std::string>& getCalls()
    {
        static std::vector<std::string> recorded_calls;
        return recorded_calls;
    }
};

class Adafruit_MotorShield
{
public:
    explicit Adafruit_MotorShield(uint8_t = 0x60) {}
    bool begin(uint16_t = 1600) { return true; }
    Adafruit_DCMotor* getMotor(uint8_t) { return &motor_; }

private:
    Adafruit_DCMotor motor_;
};

#endif // FAKE_ADAFRUIT_MOTOR_SHIELD_H
