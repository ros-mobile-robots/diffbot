/*
 * Author: Franz Pucher
 */

#ifndef ADAFRUIT_MOTOR_CONTROLLER_H
#define ADAFRUIT_MOTOR_CONTROLLER_H

#include <stdint.h>

// The special bit of code in this example is the use of Arduino's Wire library. 
// Wire is a I2C library that simplifies reading and writing to the I2C bus.
#include <Wire.h>
#include <Adafruit_MotorShield.h>

#include "diffbot_base_config.h"

#include <motor_controller_interface.h>

namespace diffbot {

    /** \brief Implementation of the MotorControllerIntf for the Adafruit_MotorShield
     * 
     * Implements the abstract setSpeed method from the MotorControllerIntf
     * 
     * The class makes use of the adafruit-stepper-dc-motor-featherwing library.
     * 
     * \note for more details see
     * https://learn.adafruit.com/adafruit-stepper-dc-motor-featherwing/library-reference
     */
    class AdafruitMotorController : public MotorControllerIntf<Adafruit_MotorShield>
    {
        public:
            /** \brief Construct an \ref AdafruitMotorController for a single motor
             * 
             * Specify the motor to control \p motor_num (use 3 or 4 for diffbot).
             * Specify the i2c address to be used. The default address is 0x60 but it
             * can be changed by soldering different address switches on the bottom of
             * the PCB.
             * 
             * \param motor_num Number of the motor to control (one of 1, 2, 3, 4). Diffbot uses motors 3 and 4.
             * \param addr i2c address used to communicate with the motor driver.
             */
            AdafruitMotorController(uint8_t motor_num, uint8_t addr=0x60);

            /** \brief Initializes the communication with the motor driver
             * 
             * must be called in setup() to initialize the shield. 
             * An optional frequency parameter can be used to specify something other 
             * than the default maximum: 1.6KHz PWM frequency.
             */
            void begin(uint16_t freq = 1600);

            /** \brief Set the speed of the motor \ref pMotor_.
             * 
             * Concrete implementation of the setSpeed interface method
             * to control a single motor connected to the Adafruit_MotorShield.
             * The input parameter \p value ranges from -255 to 255.
             * Inside this method the value is mapped between 0 to 255 and 
             * the sign is used to set the direction.
             * A positive \p value results in the motor spinning forward.
             * Negative \p value rotates the motor backward and
             * a zero value stops the motor (releases the current).
             *
             * The library writes the two direction outputs and the PWM output of a motor one after
             * the other, each with its own I2C transfer. Before a new direction and for a zero
             * value, this method first switches the PWM output off, so that the old duty isn't
             * applied in the new direction. It uses the library's fullOff() for that: the
             * library's own setSpeed(0) writes the same count for on and off, which the datasheet
             * of the PCA9685, the PWM chip, advises against. The library doesn't report a failed
             * transfer, so this method can't notice one.
             * 
             * \note for more details see
             * https://learn.adafruit.com/adafruit-stepper-dc-motor-featherwing/library-reference
             * 
             * \param value positive or negative value to set the direction
             * and speed of the motor.
             */
            void setSpeed(int value) override;
            

        private:
            // Pointer to the motor that is controlled by this motor controller.
            Adafruit_DCMotor *pMotor_;
            // The last command that was passed to the motor's run(): FORWARD, BACKWARD or RELEASE.
            // It starts as RELEASE, so that the first motion calls fullOff() too. The library's
            // begin() doesn't call it
            uint8_t last_run_command_ = RELEASE;
    };

}

#endif // ADAFRUIT_MOTOR_CONTROLLER_H
