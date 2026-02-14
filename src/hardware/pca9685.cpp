#include "hardware/pca9685.hpp"

// We include the wiringPi headers here, NOT in the .hpp file. 
// This keeps wiringPi completely hidden from the rest of your program.
#include <wiringPi.h>
#include <wiringPiI2C.h>
#include <cmath>

namespace hexbot {
namespace hardware {

PCA9685::PCA9685(int deviceAddress) 
    : deviceAddress_(deviceAddress), 
      fileDescriptor_(-1), 
      isInitialized_(false) {
}

PCA9685::~PCA9685() {
    if (isInitialized_) {
        // Professional touch: When the program closes, turn off all PWM signals
        // to prevent servos from jittering or drawing unnecessary power.
        for (uint8_t i = 0; i < 16; ++i) {
            setPWM(i, 0, 0);
        }
    }
}

void PCA9685::init() {
    // wiringPiI2CSetup returns a standard Linux file descriptor
    fileDescriptor_ = wiringPiI2CSetup(deviceAddress_);
    
    if (fileDescriptor_ < 0) {
        throw std::runtime_error("Failed to initialize I2C communication with PCA9685 at address 0x" + std::to_string(deviceAddress_));
    }

    // Reset the mode register 1
    wiringPiI2CWriteReg8(fileDescriptor_, MODE1_REG, 0x00);
    isInitialized_ = true;
}

void PCA9685::setPWMFrequency(float frequency) {
    if (!isInitialized_) throw std::runtime_error("PCA9685 not initialized.");

    // Calculate the prescale value based on the oscillator clock and desired frequency
    float prescaleval = OSCILLATOR_CLOCK / (4096.0f * frequency);
    uint8_t prescale = static_cast<uint8_t>(std::round(prescaleval) - 1.0f);

    int oldmode = wiringPiI2CReadReg8(fileDescriptor_, MODE1_REG);
    int newmode = (oldmode & 0x7F) | 0x10; // sleep mode

    wiringPiI2CWriteReg8(fileDescriptor_, MODE1_REG, newmode); // go to sleep
    wiringPiI2CWriteReg8(fileDescriptor_, PRESCALE_REG, prescale); // set the prescaler
    wiringPiI2CWriteReg8(fileDescriptor_, MODE1_REG, oldmode);
    
    delay(5); // Wait for oscillator to stabilize
    
    wiringPiI2CWriteReg8(fileDescriptor_, MODE1_REG, oldmode | 0xA1); // Auto-increment mode
}

void PCA9685::setPWM(uint8_t channel, uint16_t on, uint16_t off) {
    if (!isInitialized_) throw std::runtime_error("PCA9685 not initialized.");
    if (channel > 15) throw std::invalid_argument("PCA9685 channel must be between 0 and 15.");

    // The PCA9685 expects 4 bytes per channel (ON_LOW, ON_HIGH, OFF_LOW, OFF_HIGH)
    uint8_t regBase = LED0_ON_L_REG + 4 * channel;

    wiringPiI2CWriteReg8(fileDescriptor_, regBase, on & 0xFF);
    wiringPiI2CWriteReg8(fileDescriptor_, regBase + 1, on >> 8);
    wiringPiI2CWriteReg8(fileDescriptor_, regBase + 2, off & 0xFF);
    wiringPiI2CWriteReg8(fileDescriptor_, regBase + 3, off >> 8);
}

} // namespace hardware
} // namespace hexbot