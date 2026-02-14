#include "kinematics/kinematics.hpp"
#include <cmath>
#include <stdexcept>

namespace hexbot {
namespace kinematics {

config::JointAngles calculateInverseKinematics(const config::Point3D& target, config::LegSide side) {
    config::JointAngles angles;

    // Using the centralized constants from config.hpp
    const float L1 = config::COXA_LENGTH_M;
    const float L2 = config::FEMUR_LENGTH_M;
    const float L3 = config::TIBIA_LENGTH_M;
    const float h1 = 0.0f; 

    // Calculate Coxa angle (q1)
    angles.coxa = std::atan2(target.x, target.y); 

    float r = std::sqrt(target.x * target.x + target.y * target.y);
    float s = 0.0f;
    float alpha = 0.0f;

    // Adjust for Left vs Right leg geometry
    if (side == config::LegSide::RIGHT) {
        s = std::sqrt(std::pow(r - L1, 2) + std::pow(target.z - h1, 2));
        alpha = std::atan2(target.z - h1, r - L1);
    } else {
        s = std::sqrt(std::pow(r - L1, 2) + std::pow(-target.z - h1, 2));
        alpha = std::atan2(-target.z - h1, r - L1);
    }

    // Protection against mathematically impossible positions (NaN errors)
    float cosb = (L2 * L2 - L3 * L3 + s * s) / (2 * s * L2);
    if (cosb < -1.0f || cosb > 1.0f) {
        // In a professional system, we don't just break; we throw an error or clamp the value.
        throw std::out_of_range("Target point is physically unreachable by the leg.");
    }

    float beta = std::atan2(std::sqrt(1.0f - cosb * cosb), cosb);
    angles.femur = alpha - beta;

    float costheta = (L2 * L2 + L3 * L3 - s * s) / (2 * L2 * L3);
    float theta = std::atan2(std::sqrt(1.0f - costheta * costheta), costheta);
    angles.tibia = config::PI - theta;

    return angles;
}

config::Point3D calculateForwardKinematics(const config::JointAngles& angles, config::LegSide side) {
    config::Point3D point;

    const float L1 = config::COXA_LENGTH_M;
    const float L2 = config::FEMUR_LENGTH_M;
    const float L3 = config::TIBIA_LENGTH_M;
    const float h1 = 0.0f;

    float s = std::sqrt(L2 * L2 + L3 * L3 - 2 * L2 * L3 * std::cos(config::PI - angles.tibia));
    
    float cosb = (L2 * L2 - L3 * L3 + s * s) / (2 * s * L2);
    float beta = std::atan2(std::sqrt(1.0f - cosb * cosb), cosb);
    float alpha = angles.femur + beta;

    if (side == config::LegSide::RIGHT) {
        point.z = h1 + s * std::sin(alpha);
    } else {
        point.z = -(h1 + s * std::sin(alpha));
    }

    point.y = (L1 * std::cos(angles.coxa) + s * std::cos(alpha) * std::cos(angles.coxa));
    point.x = (L1 * std::sin(angles.coxa) + s * std::cos(alpha) * std::sin(angles.coxa));

    return point;
}

} // namespace kinematics
} // namespace hexbot