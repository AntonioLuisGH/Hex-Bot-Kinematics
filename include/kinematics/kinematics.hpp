#pragma once

#include "core/config.hpp"
#include <vector>

namespace hexbot {
namespace kinematics {

/**
 * @brief Calculates the Joint Angles (Coxa, Femur, Tibia) needed to reach a target point.
 * @param target The target (x, y, z) coordinate relative to the leg's origin.
 * @param side Whether the leg is on the LEFT or RIGHT side of the robot.
 * @return JointAngles struct containing the required angles in radians.
 */
config::JointAngles calculateInverseKinematics(const config::Point3D& target, config::LegSide side);

/**
 * @brief Calculates the physical 3D point of the foot given the joint angles.
 * @param angles The current angles of the Coxa, Femur, and Tibia in radians.
 * @param side Whether the leg is on the LEFT or RIGHT side of the robot.
 * @return Point3D representing the (x, y, z) coordinate of the foot.
 */
config::Point3D calculateForwardKinematics(const config::JointAngles& angles, config::LegSide side);

} // namespace kinematics
} // namespace hexbot