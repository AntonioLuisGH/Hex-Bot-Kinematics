#pragma once

#include "core/config.hpp"
#include "hardware/pca9685.hpp"
#include <array>
#include <memory>

namespace hexbot {
namespace core {

class Leg {
public:
    /**
     * @brief Constructs a Leg object.
     * @param id The leg index (0 to 5).
     * @param side LEFT or RIGHT.
     * @param pca Reference to the PCA9685 controller this leg is connected to.
     * @param baseChannel The first PWM channel for this leg on the PCA board (e.g., 0, 3, 6).
     */
    Leg(int id, config::LegSide side, hardware::PCA9685& pca, uint8_t baseChannel);

    // Moves the leg to a specific 3D coordinate
    void moveTo(const config::Point3D& target);

    // Directly sets the joint angles and updates the servos
    void setJointAngles(const config::JointAngles& angles);

private:
    int id_;
    config::LegSide side_;
    hardware::PCA9685& pca_;
    uint8_t baseChannel_;
    
    config::JointAngles currentAngles_;

    // Helper function to map a radian angle to a PWM pulse using our config calibrations
    uint16_t radiansToPWM(float angle, const config::ServoCalibration& calib, bool invert);
};

class Hexapod {
public:
    Hexapod();
    ~Hexapod() = default;

    // Initializes the hardware and moves legs to their resting positions
    void init();

    // High-level movement commands (We will implement the logic for these later)
    void walk(float xDirection, float yDirection);
    void turn(float angleDegrees);
    void setHeight(float heightOffset);

private:
    // We use std::unique_ptr to manage the lifecycle of our hardware controllers
    std::unique_ptr<hardware::PCA9685> pcaLeft_;
    std::unique_ptr<hardware::PCA9685> pcaRight_;

    // The 6 legs of the hexapod
    std::vector<Leg> legs_;

    float currentHeightOffset_;
};

} // namespace core
} // namespace hexbot