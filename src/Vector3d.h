#if !defined(VECTOR3D_H)
#    define VECTOR3D_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include <cmath>

namespace GoldSrcAssetConverter
{
//A point or a direction, in double precision: GoldSrc coordinates reach 131072 units on Sven Co-op maps, where a float
//keeps about a hundredth of a unit.
struct Vector3d
{
    double x{};
    double y{};
    double z{};
};

inline Vector3d operator+(const Vector3d& a, const Vector3d& b)
{
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

inline Vector3d operator-(const Vector3d& a, const Vector3d& b)
{
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

inline Vector3d operator*(const Vector3d& a, double scale)
{
    return {a.x * scale, a.y * scale, a.z * scale};
}

inline double Dot(const Vector3d& a, const Vector3d& b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vector3d Cross(const Vector3d& a, const Vector3d& b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

inline double Length(const Vector3d& a)
{
    return std::sqrt(Dot(a, a));
}
} // namespace GoldSrcAssetConverter

#endif
