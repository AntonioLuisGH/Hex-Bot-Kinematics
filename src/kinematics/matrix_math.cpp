#include "kinematics/matrix_math.hpp"
#include <cmath>

namespace hexbot {
namespace math {

Matrix4x4 createRotationZ(float theta) {
    Matrix4x4 mat;
    mat.data[0][0] = std::cos(theta);  mat.data[0][1] = -std::sin(theta);
    mat.data[1][0] = std::sin(theta);  mat.data[1][1] = std::cos(theta);
    mat.data[2][2] = 1.0f;
    mat.data[3][3] = 1.0f;
    return mat;
}

Matrix4x4 createRotationX(float theta) {
    Matrix4x4 mat;
    mat.data[0][0] = 1.0f;
    mat.data[1][1] = std::cos(theta);  mat.data[1][2] = -std::sin(theta);
    mat.data[2][1] = std::sin(theta);  mat.data[2][2] = std::cos(theta);
    mat.data[3][3] = 1.0f;
    return mat;
}

Matrix4x4 createTranslation(float px, float py, float pz) {
    Matrix4x4 mat;
    mat.data[0][0] = 1.0f; mat.data[0][3] = px;
    mat.data[1][1] = 1.0f; mat.data[1][3] = py;
    mat.data[2][2] = 1.0f; mat.data[2][3] = pz;
    mat.data[3][3] = 1.0f;
    return mat;
}

Matrix4x4 multiply(const Matrix4x4& A, const Matrix4x4& B) {
    Matrix4x4 result;
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            result.data[i][j] = 0;
            for (int k = 0; k < 4; k++) {
                result.data[i][j] += A.data[i][k] * B.data[k][j];
            }
        }
    }
    return result;
}

config::Point3D multiplyMatrixVector(const Matrix4x4& mat, const config::Point3D& vec) {
    config::Point3D result;
    // Assuming w = 1.0 for a standard 3D point
    result.x = mat.data[0][0] * vec.x + mat.data[0][1] * vec.y + mat.data[0][2] * vec.z + mat.data[0][3] * 1.0f;
    result.y = mat.data[1][0] * vec.x + mat.data[1][1] * vec.y + mat.data[1][2] * vec.z + mat.data[1][3] * 1.0f;
    result.z = mat.data[2][0] * vec.x + mat.data[2][1] * vec.y + mat.data[2][2] * vec.z + mat.data[2][3] * 1.0f;
    return result;
}

} // namespace math
} // namespace hexbot