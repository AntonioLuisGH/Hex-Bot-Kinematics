#pragma once

#include <cmath>
#include <array>

namespace hexbot {
namespace config {

// --- MATHEMATICAL CONSTANTS ---
// We use inline constexpr to ensure these are evaluated at compile time
inline constexpr float PI = 3.14159265358979323846f;

// --- PHYSICAL ROBOT DIMENSIONS ---
// Measurements in meters (Replacing L1, L2, L3 from trayectorias.c)
inline constexpr float COXA_LENGTH_M  = 0.0516f;
inline constexpr float FEMUR_LENGTH_M = 0.0724f;
inline constexpr float TIBIA_LENGTH_M = 0.1165f;

inline constexpr float MAX_HEIGHT_M = 0.06f; 
inline constexpr float MIN_HEIGHT_M = 0.02f;

// --- SERVO CALIBRATION DATA ---
// Replaces the global int posServos[18][2] from main.c
// Using std::array provides bound-checking and works beautifully in C++17
struct ServoCalibration {
    int minPulse;
    int maxPulse;
};

inline constexpr std::array<ServoCalibration, 18> SERVO_CALIBRATIONS = {{
    {80, 467}, {94, 487}, {74, 472}, {85, 485}, {80, 471}, {110, 510},
    {80, 485}, {92, 490}, {92, 486}, {100, 500}, {98, 498}, {94, 495},
    {93, 470}, {82, 485}, {102, 486}, {120, 513}, {100, 495}, {90, 470}
}};

// --- KINEMATIC DEFINITIONS ---
// Defining strong types for our coordinates instead of using float arrays
struct Point3D {
    float x;
    float y;
    float z;
};

struct JointAngles {
    float coxa;
    float femur;
    float tibia;
};

// Replaces char lado == 'D' or 'I'
enum class LegSide {
    LEFT,
    RIGHT
};

// Replaces char estado == 'C' or 'M'
enum class MovementState {
    START,
    MOVING,
    STOPPING
};

// Replaces posEjes[6][3] from main.c
inline constexpr std::array<Point3D, 6> LEG_ORIGINS = {{
    {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}
    // Note: You should update these with the actual offsets of each leg relative to the robot's center!
}};

// Replaces posInicPatas[6][3] from main.c
inline constexpr std::array<JointAngles, 6> LEG_RESTING_ANGLES = {{
    {PI / 3.0f,  -0.5236f, 2.0944f},
    {0.0f,       -0.5236f, 2.0944f},
    {-PI / 3.0f, -0.5236f, 2.0944f},
    {-PI / 3.0f, -0.5236f, 2.0944f},
    {0.0f,       -0.5236f, 2.0944f},
    {PI / 3.0f,  -0.5236f, 2.0944f}
}};

} // namespace config
} // namespace hexbot