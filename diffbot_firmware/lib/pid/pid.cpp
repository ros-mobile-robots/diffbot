#include "pid.h"

diffbot::PID::PID(float min_val, float max_val, float kp, float ki, float kd):
    min_val_(min_val),
    max_val_(max_val),
    kp_(kp),
    ki_(ki),
    kd_(kd),
    proportional_(0),
    integral_(0),
    derivative_(0),
    prev_error_(0)
{
}

double diffbot::PID::compute(float setpoint, float measured_value)
{
    const double error = setpoint - measured_value;

    // The integral, times its gain, holds the output that keeps the wheel at its speed. At a
    // setpoint of zero, that output would keep turning the wheel. With an I gain of zero, errors
    // stored meanwhile would all act at once after the next change of the gain. The integral stays
    // at zero in both cases
    const bool uses_integral = (setpoint != 0) && (ki_ != 0);
    const double previous_integral = uses_integral ? integral_ : 0;
    const double integral_change = uses_integral ? error : 0;

    proportional_ = error;
    integral_ = previous_integral + integral_change;
    derivative_ = error - prev_error_;
    prev_error_ = error;

    const double output = (kp_ * proportional_) + (ki_ * integral_) + (kd_ * derivative_);

    // The returned output is limited to the motor driver's range. A change of the integral that
    // pushes the output further beyond that range can't increase it, and isn't kept, or the output
    // would stay at its limit for longer
    const double output_change = ki_ * integral_change;
    if ((output > max_val_ && output_change > 0) || (output < min_val_ && output_change < 0))
    {
        integral_ = previous_integral;
    }

    // Limit the output to the motor driver's range
    if (output < min_val_)
    {
        return min_val_;
    }
    if (output > max_val_)
    {
        return max_val_;
    }
    return output;
}

void diffbot::PID::updateConstants(float kp, float ki, float kd)
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;

    // compute() would clear it too, but only if a control step comes before the next gains
    if (ki_ == 0)
    {
        integral_ = 0;
    }
}

void diffbot::PID::reset()
{
    proportional_ = 0;
    integral_ = 0;
    derivative_ = 0;
    prev_error_ = 0;
}
