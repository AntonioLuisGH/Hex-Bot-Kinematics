#pragma once

#include <array>
#include "core/config.hpp"

namespace hexbot {
namespace math {

// A clean, type-safe wrapper for a 4x4 matrix
struct Matrix4x4 {
    std::array<std::array<float, 4>, 4> data = {{{0}}}; // Initializes all to 0.0f
};

// --- Transformation Generators ---
// Notice how these return a Matrix4x4 directly. 
// Usage becomes: auto rotZ = createRotationZ(theta);

Matrix4x4 createRotationZ(float theta);
Matrix4x4 createRotationX(float theta);
Matrix4x4 createTranslation(float px, float py, float pz);

// --- Operations ---
Matrix4x4 multiply(const Matrix4x4& A, const Matrix4x4& B);
Matrix4x4 invert(const Matrix4x4& mat);

// Multiplies a 4x4 transformation matrix by a 3D point (assuming w=1)
config::Point3D multiplyMatrixVector(const Matrix4x4& mat, const config::Point3D& vec);

} // namespace math
} // namespace hexbot