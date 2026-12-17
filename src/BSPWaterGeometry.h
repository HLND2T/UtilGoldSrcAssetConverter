#if !defined(BSP_WATER_GEOMETRY_H)
#    define BSP_WATER_GEOMETRY_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPFileReader.h"
#    include "Vector3d.h"

#    include <cmath>
#    include <cstddef>
#    include <utility>
#    include <vector>

//Convex polygon geometry of the water volume generator, in double precision.
namespace GoldSrcAssetConverter
{
//The length, in GoldSrc units, below which the generator treats geometry as the noise of its arithmetic: a polygon no
//wider has no area, and a polygon no farther from a plane lies on it. GoldSrc coordinates are absolute (up to 131072
//units on Sven Co-op maps), and the compile tools' own plane epsilon is far coarser, so a fixed length separates the
//clipping's noise, which near-parallel planes far from the origin amplify, from real geometry.
constexpr double BSPWaterLengthEpsilon = 1.0 / 1024.0;

//A plane as GoldSrc tests points against it, with a unit normal: dot(normal, point) - dist is the point's distance in
//front of it.
struct BSPWaterPlane
{
    Vector3d normal{};
    double   dist{};
};

//The plane GoldSrc tests points against for a BSP plane: an axial plane (type 0 to 2) by its axis, whatever its stored
//normal, as SV_HullPointContents and GetPointHullContents do; another by its stored normal, scaled to unit length with
//its distance, which keeps every point's side. A plane whose stored normal has no length keeps a zero normal and its
//distance: every point is then on the same side of it, as for the engine.
inline BSPWaterPlane MakeWaterPlane(const BSPRawPlane& raw)
{
    BSPWaterPlane plane;
    plane.dist = static_cast<double>(raw.dist);

    const bool bAxial = raw.type >= 0 && raw.type < BSPAxialPlaneTypes;

    if (bAxial)
    {
        double axis[BSPAxialPlaneTypes] = {};
        axis[raw.type]                  = 1.0;
        plane.normal                    = {axis[0], axis[1], axis[2]};
    }
    else
    {
        const Vector3d normal{raw.normal.x, raw.normal.y, raw.normal.z};
        const double   length = Length(normal);

        if (std::isfinite(length) && length > 0)
        {
            plane.normal = normal * (1.0 / length);
            plane.dist   = plane.dist / length;
        }
    }

    return plane;
}

//The point's distance in front of the plane.
inline double GetPlaneDistance(const BSPWaterPlane& plane, const Vector3d& point)
{
    return Dot(plane.normal, point) - plane.dist;
}

//Keeps the points of the convex polygon on one side of the plane (distance >= 0 for bFront, < 0 for the back, as
//GoldSrc sides a point), clipping it in place; the polygon may become empty.
inline void ClipPolygonByPlane(std::vector<Vector3d>& polygon, const BSPWaterPlane& plane, bool bFront)
{
    if (polygon.empty())
        return;

    std::vector<Vector3d> clipped;
    clipped.reserve(polygon.size() + 1);

    for (std::size_t i = 0; i < polygon.size(); ++i)
    {
        const auto& current = polygon[i];
        const auto& next    = polygon[(i + 1) % polygon.size()];

        const double dCurrent = GetPlaneDistance(plane, current);
        const double dNext    = GetPlaneDistance(plane, next);
        const bool   bCurrent = bFront ? dCurrent >= 0 : dCurrent < 0;
        const bool   bNext    = bFront ? dNext >= 0 : dNext < 0;

        if (bCurrent)
            clipped.push_back(current);

        if (bCurrent != bNext)
            clipped.push_back(current + (next - current) * (dCurrent / (dCurrent - dNext)));
    }

    polygon = std::move(clipped);
}

//Clips the polygon to the box in place.
inline void ClipPolygonByBox(std::vector<Vector3d>& polygon, const Vector3d& mins, const Vector3d& maxs)
{
    ClipPolygonByPlane(polygon, {{1, 0, 0}, mins.x}, true);
    ClipPolygonByPlane(polygon, {{-1, 0, 0}, -maxs.x}, true);
    ClipPolygonByPlane(polygon, {{0, 1, 0}, mins.y}, true);
    ClipPolygonByPlane(polygon, {{0, -1, 0}, -maxs.y}, true);
    ClipPolygonByPlane(polygon, {{0, 0, 1}, mins.z}, true);
    ClipPolygonByPlane(polygon, {{0, 0, -1}, -maxs.z}, true);
}

//The area of the planar polygon.
inline double PolygonArea(const std::vector<Vector3d>& polygon)
{
    if (polygon.size() < 3)
        return 0;

    //A fan from the first vertex keeps the cross products small, so their sum does not cancel for polygons far from the
    //origin.
    const auto& first = polygon.front();
    Vector3d    sum{};

    for (std::size_t i = 1; i + 1 < polygon.size(); ++i)
        sum = sum + Cross(polygon[i] - first, polygon[i + 1] - first);

    return Length(sum) * 0.5;
}

//The largest distance between two vertices of the polygon.
inline double PolygonDiameter(const std::vector<Vector3d>& polygon)
{
    double diameter = 0;

    for (std::size_t i = 0; i < polygon.size(); ++i)
    {
        for (std::size_t j = i + 1; j < polygon.size(); ++j)
            diameter = std::fmax(diameter, Length(polygon[j] - polygon[i]));
    }

    return diameter;
}

//Whether the planar convex polygon is wider than BSPWaterLengthEpsilon, by its area over its diameter, which is between
//half its width and its width: a sliver the clipping's noise cuts along an edge, or the boundary of two cells that only
//touch at a vertex or along an edge, has no area.
inline bool HasPolygonArea(const std::vector<Vector3d>& polygon)
{
    return PolygonArea(polygon) > BSPWaterLengthEpsilon * PolygonDiameter(polygon);
}

//Whether every vertex of the polygon lies within BSPWaterLengthEpsilon of the plane.
inline bool IsPolygonOnPlane(const std::vector<Vector3d>& polygon, const BSPWaterPlane& plane)
{
    for (const auto& vertex : polygon)
    {
        if (std::fabs(GetPlaneDistance(plane, vertex)) > BSPWaterLengthEpsilon)
            return false;
    }

    return true;
}

//A square on the plane, centered on the projection of center onto it and large enough to contain the plane's
//cross-section of the box [mins, maxs]: every box point is within half the box diagonal of center, and projecting onto
//the plane does not increase that distance, so a square of the full diagonal contains it. The plane's normal must have
//unit length.
inline std::vector<Vector3d> MakePlaneSquare(const BSPWaterPlane& plane, const Vector3d& center, const Vector3d& mins, const Vector3d& maxs)
{
    //The coordinate of the plane normal at or above which the basis is chosen from the Y axis instead of the X axis, so
    //the cross product never degenerates.
    constexpr double s_BasisAxisThreshold = 0.9;

    const auto&    n      = plane.normal;
    const Vector3d origin = center + n * (plane.dist - Dot(n, center));

    Vector3d u       = std::fabs(n.x) < s_BasisAxisThreshold ? Cross(n, {1, 0, 0}) : Cross(n, {0, 1, 0});
    u                = u * (1.0 / Length(u));
    const Vector3d v = Cross(n, u);

    const double radius = Length(maxs - mins);

    return {
        origin + u * radius + v * radius,
        origin + u * radius - v * radius,
        origin - u * radius - v * radius,
        origin - u * radius + v * radius,
    };
}
} // namespace GoldSrcAssetConverter

#endif
