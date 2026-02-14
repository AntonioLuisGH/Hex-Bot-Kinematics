#include "core/hexapod.hpp"
#include "kinematics/kinematics.hpp"
#include <iostream>

namespace hexbot {
namespace core {

// --- LEG IMPLEMENTATION ---

Leg::Leg(int id, config::LegSide side, hardware::PCA9685& pca, uint8_t baseChannel)
    : id_(id), side_(side), pca_(pca), baseChannel_(baseChannel) {
    // Initialize with resting angles
    currentAngles_ = config::LEG_RESTING_ANGLES[id_];
}

void Leg::moveTo(const config::Point3D& target) {
    // 1. Calculate the required angles using Inverse Kinematics
    config::JointAngles targetAngles = kinematics::calculateInverseKinematics(target, side_);
    
    // 2. Send those angles to the servos
    setJointAngles(targetAngles);
}

void Leg::setJointAngles(const config::JointAngles& angles) {
    currentAngles_ = angles;

    // Retrieve calibration data from our config file based on the leg ID
    // Note: The original C code used a specific offset mapping [12+j] for coxa, we use a cleaner struct approach here.
    // Assuming calibrations are ordered: Leg0_Coxa, Leg0_Femur, Leg0_Tibia, Leg1_Coxa, etc.
    int calibIndexBase = id_ * 3; 

    // Calculate PWM values (Translating your 'movServo' math into clean C++)
    // Coxa
    uint16_t pwmCoxa = radiansToPWM(angles.coxa + config::PI / 2.0f, 
                                    config::SERVO_CALIBRATIONS[calibIndexBase], false);
    // Femur
    uint16_t pwmFemur = radiansToPWM(angles.femur + config::PI / 2.0f, 
                                     config::SERVO_CALIBRATIONS[calibIndexBase + 1], false);
    // Tibia (Inverted in original code: PI - q[2])
    uint16_t pwmTibia = radiansToPWM(config::PI - angles.tibia, 
                                     config::SERVO_CALIBRATIONS[calibIndexBase + 2], false);

    // Send to hardware
    pca_.setPWM(baseChannel_, 0, pwmCoxa);
    pca_.setPWM(baseChannel_ + 1, 0, pwmFemur);
    pca_.setPWM(baseChannel_ + 2, 0, pwmTibia);
}

uint16_t Leg::radiansToPWM(float angle, const config::ServoCalibration& calib, bool invert) {
    // Linear interpolation: y = (max - min) * (angle / PI) + min
    // Clamping the angle between 0 and PI to prevent breaking the servos
    float clampedAngle = std::max(0.0f, std::min(angle, config::PI));
    
    float pulse = (clampedAngle / config::PI) * (calib.maxPulse - calib.minPulse) + calib.minPulse;
    return static_cast<uint16_t>(pulse);
}

// --- HEXAPOD IMPLEMENTATION ---

Hexapod::Hexapod() : currentHeightOffset_(0.0f) {
    // Instantiate the two PCA9685 controllers using their I2C addresses
    pcaRight_ = std::make_unique<hardware::PCA9685>(0x40); // Address for Right side
    pcaLeft_  = std::make_unique<hardware::PCA9685>(0x41); // Address for Left side

    // Initialize the 6 legs.
    // Legs 0, 1, 2 are on the Right (0x40). Legs 3, 4, 5 are on the Left (0x41).
    for (int i = 0; i < 3; ++i) {
        legs_.emplace_back(i, config::LegSide::RIGHT, *pcaRight_, i * 3);
    }
    for (int i = 3; i < 6; ++i) {
        // Left side legs use channels 0, 3, 6 on the second PCA board
        legs_.emplace_back(i, config::LegSide::LEFT, *pcaLeft_, (i - 3) * 3); 
    }
}

void Hexapod::init() {
    std::cout << "Initializing Hexapod Hardware..." << std::endl;
    
    pcaRight_->init();
    pcaRight_->setPWMFrequency(50.0f); // 50Hz for standard servos

    pcaLeft_->init();
    pcaLeft_->setPWMFrequency(50.0f);

    std::cout << "Moving legs to resting positions..." << std::endl;
    for (auto& leg : legs_) {
        // Move to the resting angles defined in config.hpp
        leg.setJointAngles(config::LEG_RESTING_ANGLES[leg.id_]); // Needs getter/friend in real code or pass explicitly
    }
}

void Hexapod::setHeight(float heightOffset) {
    // Protect against setting height too high or low
    currentHeightOffset_ = std::max(config::MIN_HEIGHT_M, std::min(heightOffset, config::MAX_HEIGHT_M));
    
    // Logic to apply this Z-offset to all legs via FK/IK will go here
}

void Hexapod::walk(float xDirection, float yDirection) {
    // The complex gait loop from 'movimientos.c' will be refactored here
}

void Hexapod::turn(float angleDegrees) {
    // The complex turning loop from 'movimientos.c' will be refactored here
}

// Add to src/core/hexapod.cpp

void Hexapod::walk(float xDirection, float yDirection) {
    // 1. Calculate the magnitude (speed) and angle of the joystick
    float speed = std::sqrt(xDirection * xDirection + yDirection * yDirection);
    if (speed < 0.1f) return; // Deadzone to prevent micro-drifts
    
    float angle = std::atan2(yDirection, xDirection);
    
    // In a professional non-blocking loop, you use a clock to determine the phase of the gait
    // For demonstration, we simulate the 't' parameter you used in trayParab/trayRecta
    static float t = 0.0f;
    const float dt = 0.05f; // time step per frame
    
    t += dt;
    if (t > 1.0f) {
        t = 0.0f; // Reset step phase
        // Here you would toggle your 'aux' variable to swap which legs are lifted (Tripod Gait)
    }

    // Smooth cubic interpolation (from your original trayectorias.c)
    float s = (-2.0f * t * t * t) + (3.0f * t * t);

    // Update all 6 legs
    for (auto& leg : legs_) {
        config::Point3D targetPos = config::LEG_ORIGINS[leg.id_]; // Base position
        
        // Tripod Gait Logic (Evens move one way, Odds move the other)
        // This abstracts the massive if/else blocks you had in movAvance
        bool isSwingPhase = (leg.id_ % 2 == 0); // Simplified for example
        
        if (isSwingPhase) {
            // Parabolic Trajectory (Swing Phase - Leg is in the air)
            float advance = 0.03f; // 3cm step
            float hmax = 0.03f;    // 3cm lift
            
            targetPos.x += (advance * std::cos(angle)) * s;
            targetPos.y += (advance * std::sin(angle)) * s;
            
            // Calculate parabolic Z lift
            targetPos.z += (4.0f * hmax * (s - s * s)); // Simplification of parabola
            
        } else {
            // Rectilinear Trajectory (Stance Phase - Leg is pushing on the ground)
            float advance = 0.03f;
            targetPos.x -= (advance * std::cos(angle)) * s;
            targetPos.y -= (advance * std::sin(angle)) * s;
        }

        leg.moveTo(targetPos);
    }
}

} // namespace core
} // namespace hexbot