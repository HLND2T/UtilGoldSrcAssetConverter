#include "CoordinateConverter.h"

#include <cmath>

namespace GoldSrcAssetConverter
{
constexpr double s_Pi            = 3.14159265358979323846;
constexpr double s_HalfTurn      = 180.0;
constexpr double s_Half          = 0.5;
constexpr double s_GLTFRotationX = -90.0;

//The largest x, y or z of a rotation still taken as rounding, a turn by 2e-12 radians: far above the rounding of
//products of rotations (about 1e-16) and far below a turn a map means (0.001 degrees gives 8.7e-6).
constexpr double s_NegligibleRotationTolerance = 1e-12;

//The factor of the cross product in RotateVector's expansion of q * v * q^-1.
constexpr double s_RotationCrossFactor = 2.0;

//Writes zero components as +0: a zero axis component times a negative sine is -0, which documents would keep.
static double PositiveZero(double value)
{
    return value == 0 ? 0.0 : value;
}

Quaternion MultiplyQuaternions(const Quaternion& a, const Quaternion& b)
{
    return {
        PositiveZero(a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y),
        PositiveZero(a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x),
        PositiveZero(a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w),
        PositiveZero(a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z),
    };
}

Quaternion InvertRotation(const Quaternion& rotation)
{
    return {PositiveZero(-rotation.x), PositiveZero(-rotation.y), PositiveZero(-rotation.z), rotation.w};
}

Quaternion NormalizeRotation(const Quaternion& rotation)
{
    const auto length = std::sqrt(rotation.x * rotation.x + rotation.y * rotation.y + rotation.z * rotation.z + rotation.w * rotation.w);

    return {PositiveZero(rotation.x / length), PositiveZero(rotation.y / length), PositiveZero(rotation.z / length), PositiveZero(rotation.w / length)};
}

Quaternion MakeAxisRotation(double angle, double axisX, double axisY, double axisZ)
{
    const auto halfAngle = angle * s_Pi / s_HalfTurn * s_Half;
    const auto sine      = std::sin(halfAngle);

    return {PositiveZero(axisX * sine), PositiveZero(axisY * sine), PositiveZero(axisZ * sine), PositiveZero(std::cos(halfAngle))};
}

Quaternion MakeGoldSrcAnglesRotation(const GoldSrcRender::Vector3& angles)
{
    const auto yaw   = MakeAxisRotation(angles.y, 0, 0, 1);
    const auto pitch = MakeAxisRotation(angles.x, 0, 1, 0);
    const auto roll  = MakeAxisRotation(angles.z, 1, 0, 0);

    return MultiplyQuaternions(MultiplyQuaternions(yaw, pitch), roll);
}

Quaternion MakeStudioBoneRotation(const GoldSrcRender::Vector3& angles)
{
    const auto sr = std::sin(angles.x * s_Half);
    const auto cr = std::cos(angles.x * s_Half);
    const auto sp = std::sin(angles.y * s_Half);
    const auto cp = std::cos(angles.y * s_Half);
    const auto sy = std::sin(angles.z * s_Half);
    const auto cy = std::cos(angles.z * s_Half);

    return {PositiveZero(sr * cp * cy - cr * sp * sy), PositiveZero(cr * sp * cy + sr * cp * sy), PositiveZero(cr * cp * sy - sr * sp * cy), PositiveZero(cr * cp * cy + sr * sp * sy)};
}

Quaternion MakeGoldSrcToGLTFRotation()
{
    return MakeAxisRotation(s_GLTFRotationX, 1, 0, 0);
}

bool IsIdentityRotation(const Quaternion& rotation)
{
    return rotation.x == 0 && rotation.y == 0 && rotation.z == 0 && rotation.w == 1;
}

bool IsNegligibleRotation(const Quaternion& rotation)
{
    return std::abs(rotation.x) <= s_NegligibleRotationTolerance && std::abs(rotation.y) <= s_NegligibleRotationTolerance && std::abs(rotation.z) <= s_NegligibleRotationTolerance;
}

//q v q^-1, expanded with u, the x, y and z of q, and w, its scalar part: v + w t + u x t, where t = 2 (u x v).
Vector3d RotateVector(const Quaternion& rotation, const Vector3d& vector)
{
    const Vector3d axis{rotation.x, rotation.y, rotation.z};
    const auto     twiceCross = Cross(axis, vector) * s_RotationCrossFactor;

    return vector + twiceCross * rotation.w + Cross(axis, twiceCross);
}
} // namespace GoldSrcAssetConverter
