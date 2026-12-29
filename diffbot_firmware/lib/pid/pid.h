#ifndef PID_H
#define PID_H

namespace diffbot {

    class PID
    {
        public:
            PID(float min_val, float max_val, float kp, float ki, float kd);
            // Runs one control step and returns the motor output, limited to min_val through
            // max_val. The integral is a sum of errors, one per step. The sum:
            // - is zero while the setpoint or the I gain is zero. The P and D parts still act.
            // - doesn't take an error that would push a limited output further beyond its limit.
            // - is kept when the setpoint changes its sign.
            double compute(float setpoint, float measured_value);
            // Changes the gains for the next step. The integral is kept and gets the new weight. An
            // I gain of zero clears it at once
            void updateConstants(float kp, float ki, float kd);
            // Clears stored PID state without changing gains or output limits
            void reset();

            inline double proportional() { return proportional_; };
            inline double integral() { return integral_; };
            inline double derivative() { return derivative_; };
            inline double prev_error() { return prev_error_; };

        private:
            float min_val_;
            float max_val_;
            float kp_;
            float ki_;
            float kd_;
            double proportional_;
            double integral_;
            double derivative_;
            double prev_error_;
    };
}

#endif
