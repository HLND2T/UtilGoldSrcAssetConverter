#if !defined(BSP_WATER_GEOMETRY_H)
#    define BSP_WATER_GEOMETRY_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "Vector3d.h"

#    include <cmath>
#    include <cstddef>
#    include <vector>

//Convex polygon geometry shared by the water body connectivity and shell steps, in double precision.
namespace GoldSrcAssetConverter
{
//Keeps the points of the convex polygon on the kept side of the half-space (dot(normal, point) - dist >= 0 for bFront,
//< 0 for the back), clipping it in place; the polygon may become empty.
inline void ClipPolygonByHalfSpace(std::vector<Vector3d>& polygon, const Vector3d& normal, double dist, bool bFront)
{
    if (polygon.empty())
        return;

    std::vector<Vector3d> clipped;
    clipped.reserve(polygon.size() + 1);

    for (std::size_t i = 0; i < polygon.size(); ++i)
    {
        const auto& current = polygon[i];
        const auto& next    = polygon[(i + 1) % polygon.size()];

        const double dCurrent = Dot(normal, current) - dist;
        const double dNext    = Dot(normal, next) - dist;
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
    ClipPolygonByHalfSpace(polygon, {1, 0, 0}, mins.x, true);
    ClipPolygonByHalfSpace(polygon, {-1, 0, 0}, -maxs.x, true);
    ClipPolygonByHalfSpace(polygon, {0, 1, 0}, mins.y, true);
    ClipPolygonByHalfSpace(polygon, {0, -1, 0}, -maxs.y, true);
    ClipPolygonByHalfSpace(polygon, {0, 0, 1}, mins.z, true);
    ClipPolygonByHalfSpace(polygon, {0, 0, -1}, -maxs.z, true);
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

//The area below which a polygon of the water's boundary has no area, as a fraction of the box's diagonal squared: scale
//aware, so the clipping's double-precision noise can neither connect cells that only touch at a vertex or edge nor
//leave a sliver where a face's edge lies on a plane that splits the space beyond it.
constexpr double BSPWaterAreaEpsilon = 1e-12;

//Whether the planar polygon has more area than the clipping's noise in the box [mins, maxs].
inline bool HasPolygonArea(const std::vector<Vector3d>& polygon, const Vector3d& mins, const Vector3d& maxs)
{
    const double diagonal = Length(maxs - mins);

    return PolygonArea(polygon) > BSPWaterAreaEpsilon * diagonal * diagonal;
}

//A square on the plane of the unit normal n at distance d, centered on the projection of center onto the plane and large
//enough to contain the plane's cross-section of the box [mins, maxs]: every box point is within half the box diagonal of
//center, and projecting onto the plane does not increase that distance, so a square of the full diagonal contains it.
inline std::vector<Vector3d> MakePlaneSquare(const Vector3d& n, double d, const Vector3d& center, const Vector3d& mins, const Vector3d& maxs)
{
    //The coordinate of the plane normal at or above which the basis is chosen from the Y axis instead of the X axis, so
    //the cross product never degenerates.
    constexpr double s_BasisAxisThreshold = 0.9;

    const Vector3d origin = center + n * (d - Dot(n, center));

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
