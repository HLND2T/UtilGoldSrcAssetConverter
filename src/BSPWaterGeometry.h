#if !defined(BSP_WATER_GEOMETRY_H)
#    define BSP_WATER_GEOMETRY_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPFileReader.h"
#    include "Vector3d.h"

#    include <algorithm>
#    include <array>
#    include <cmath>
#    include <cstddef>
#    include <limits>
#    include <utility>
#    include <vector>

//Plane and convex polygon geometry of the water volume generator, in double precision.
namespace GoldSrcAssetConverter
{
//The length, in GoldSrc units, below which the generator treats geometry as the noise of its arithmetic: a polygon no
//wider has no area, and a polygon no farther from a plane lies on it. GoldSrc coordinates are absolute (up to 131072
//units on Sven Co-op maps), and the compile tools' own plane epsilon is far coarser, so a fixed length separates the
//clipping's noise, which near-parallel planes far from the origin amplify, from real geometry.
constexpr double BSPWaterLengthEpsilon = 1.0 / 1024.0;

//The fewest vertices of a polygon with area.
constexpr std::size_t BSPMinPolygonVertices = 3;

//The corners of a triangle.
constexpr std::size_t BSPTriangleCorners = 3;

//The planes of a box, one per side.
constexpr std::size_t BSPBoxPlanes = 6;

//A plane as GoldSrc tests points against it. normal and dist give it with a unit normal (or none), which places it and
//its faces; rawNormal and rawDist are the coefficients a point's distance is evaluated with, exactly as stored, and
//rawScale turns that distance into units. Evaluating the stored coefficients, rather than the rounded unit ones, keeps
//a point the stored plane passes through at distance 0.
struct BSPWaterPlane
{
    Vector3d normal{};
    double   dist{};
    Vector3d rawNormal{};
    double   rawDist{};
    double   rawScale{1.0};
};

//A plane whose normal has unit length (or is zero), evaluated as it is.
//The point in single precision, as the asset and the BSP keep them.
inline Vector3 ToVector3(const Vector3d& vector)
{
    return {static_cast<float>(vector.x), static_cast<float>(vector.y), static_cast<float>(vector.z)};
}

inline BSPWaterPlane MakeUnitPlane(const Vector3d& normal, double dist)
{
    return {normal, dist, normal, dist, 1.0};
}

//The plane GoldSrc tests points against for a BSP plane: an axial plane (type 0 to 2) by its axis, whatever its stored
//normal, as SV_HullPointContents and GetPointHullContents do; another by its stored normal, scaled to unit length with
//its distance, which keeps every point's side. A plane whose stored normal has no length keeps a zero normal and its
//distance: every point is then on the same side of it, as for the engine.
inline BSPWaterPlane MakeWaterPlane(const BSPRawPlane& raw)
{
    const bool bAxial = raw.type >= 0 && raw.type < BSPAxialPlaneTypes;

    if (bAxial)
    {
        double axis[BSPAxialPlaneTypes] = {};
        axis[raw.type]                  = 1.0;

        return MakeUnitPlane({axis[0], axis[1], axis[2]}, static_cast<double>(raw.dist));
    }

    const Vector3d normal{raw.normal.x, raw.normal.y, raw.normal.z};
    const double   length = Length(normal);

    if (!std::isfinite(length) || length <= 0)
        return MakeUnitPlane({}, static_cast<double>(raw.dist));

    const double scale = 1.0 / length;

    return {normal * scale, raw.dist * scale, normal, static_cast<double>(raw.dist), scale};
}

//Whether the plane has a normal, and so is a surface: a plane without one puts every point on the same side.
inline bool HasPlaneNormal(const BSPWaterPlane& plane)
{
    return Dot(plane.normal, plane.normal) > 0;
}

//The rounded sum of a and b, and in error the rounding it leaves out (Knuth's TwoSum): the sum plus the error is a + b
//exactly.
inline double AddWithError(double a, double b, double& error)
{
    const double sum      = a + b;
    const double bRounded = sum - a;
    error                 = (a - (sum - bRounded)) + (b - bRounded);

    return sum;
}

//Adds x * y to sum, and the rounding errors of the product (from fma) and of the sum to error.
inline void AddProductWithError(double x, double y, double& sum, double& error)
{
    const double product      = x * y;
    const double productError = std::fma(x, y, -product);
    double       sumError     = 0;
    sum                       = AddWithError(sum, product, sumError);
    error += productError + sumError;
}

//dot(a, b) - c in twice the working precision (Ogita, Rump and Oishi's Dot2): the result is as if the terms were added
//exactly and rounded once, unless they cancel beyond twice the precision. A point far from the origin on a plane
//through it then gets a distance of the size of the plane's own rounding, not of its coordinates'.
inline double GetCompensatedResidual(const Vector3d& a, const Vector3d& b, double c)
{
    double sum   = -c;
    double error = 0;

    AddProductWithError(a.x, b.x, sum, error);
    AddProductWithError(a.y, b.y, sum, error);
    AddProductWithError(a.z, b.z, sum, error);

    return sum + error;
}

//The point's distance in front of the plane, in units.
inline double GetPlaneDistance(const BSPWaterPlane& plane, const Vector3d& point)
{
    return GetCompensatedResidual(plane.rawNormal, point, plane.rawDist) * plane.rawScale;
}

//Keeps the points of the convex polygon on one side of the plane (distance >= 0 for bFront, < 0 for the back, as
//GoldSrc sides a point), clipping it in place; the polygon may become empty. The result reserves no room for the
//input's vertices, so a small piece of a large polygon does not keep the large one's memory.
inline void ClipPolygonByPlane(std::vector<Vector3d>& polygon, const BSPWaterPlane& plane, bool bFront)
{
    if (polygon.empty())
        return;

    std::vector<Vector3d> clipped;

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

//The planes of the box [mins, maxs], their fronts inside it.
inline std::array<BSPWaterPlane, BSPBoxPlanes> MakeBoxPlanes(const Vector3d& mins, const Vector3d& maxs)
{
    return {
        MakeUnitPlane({1, 0, 0}, mins.x),
        MakeUnitPlane({-1, 0, 0}, -maxs.x),
        MakeUnitPlane({0, 1, 0}, mins.y),
        MakeUnitPlane({0, -1, 0}, -maxs.y),
        MakeUnitPlane({0, 0, 1}, mins.z),
        MakeUnitPlane({0, 0, -1}, -maxs.z),
    };
}

//The winding vector of the planar polygon: its normal on the side its vertices turn counterclockwise around, twice its
//area long. A fan from the first vertex keeps the cross products small, so their sum does not cancel for polygons far
//from the origin.
inline Vector3d PolygonWinding(const std::vector<Vector3d>& polygon)
{
    Vector3d sum{};

    if (polygon.size() < BSPMinPolygonVertices)
        return sum;

    const auto& first = polygon.front();

    for (std::size_t i = 1; i + 1 < polygon.size(); ++i)
        sum = sum + Cross(polygon[i] - first, polygon[i + 1] - first);

    return sum;
}

//The area of the planar polygon.
inline double PolygonArea(const std::vector<Vector3d>& polygon)
{
    return Length(PolygonWinding(polygon)) * 0.5;
}

//Half the perimeter of the polygon. For a convex polygon it is between its diameter and pi / 2 times it.
inline double PolygonHalfPerimeter(const std::vector<Vector3d>& polygon)
{
    double perimeter = 0;

    for (std::size_t i = 0; i < polygon.size(); ++i)
        perimeter += Length(polygon[(i + 1) % polygon.size()] - polygon[i]);

    return perimeter * 0.5;
}

//Whether the planar convex polygon is wider than width, by its area over half its perimeter, which is between 1 / pi of
//its width and its width (its area is between half its width times its diameter and the whole of that). The measure
//takes time linear in the vertices.
inline bool IsPolygonWiderThan(const std::vector<Vector3d>& polygon, double width)
{
    return PolygonArea(polygon) > width * PolygonHalfPerimeter(polygon);
}

//Whether the planar convex polygon is wider than BSPWaterLengthEpsilon (IsPolygonWiderThan): a sliver the clipping's
//noise cuts along an edge, or the boundary of two cells that only touch at a vertex or along an edge, has no area.
inline bool HasPolygonArea(const std::vector<Vector3d>& polygon)
{
    return IsPolygonWiderThan(polygon, BSPWaterLengthEpsilon);
}

//The largest absolute coordinate of the polygon's vertices.
inline double GetPolygonMagnitude(const std::vector<Vector3d>& polygon)
{
    double magnitude = 0;

    for (const auto& vertex : polygon)
        magnitude = std::max({magnitude, std::fabs(vertex.x), std::fabs(vertex.y), std::fabs(vertex.z)});

    return magnitude;
}

//Whether every vertex of the polygon lies within BSPWaterLengthEpsilon of the plane. No polygon lies on a plane without
//a normal, which is no surface.
inline bool IsPolygonOnPlane(const std::vector<Vector3d>& polygon, const BSPWaterPlane& plane)
{
    if (!HasPlaneNormal(plane))
        return false;

    for (const auto& vertex : polygon)
    {
        if (std::fabs(GetPlaneDistance(plane, vertex)) > BSPWaterLengthEpsilon)
            return false;
    }

    return true;
}

//The planes along the edges of the planar convex polygon, square to it, their fronts toward its inside: a point of its
//plane is in the polygon when it is in front of every one (distance >= 0, as ClipPolygonByPlane keeps a front).
//Clipping a polygon of the same plane by all of them keeps its overlap with this one. Every vertex is in front of every
//plane, even where rounding has made the polygon not quite convex. An edge between repeated vertices has no plane. The
//polygon must have area (HasPolygonArea), which gives its winding a direction. Making each plane tests it against
//every vertex.
inline std::vector<BSPWaterPlane> MakePolygonEdgePlanes(const std::vector<Vector3d>& polygon)
{
    const auto winding = PolygonWinding(polygon);

    std::vector<BSPWaterPlane> planes;
    planes.reserve(polygon.size());

    for (std::size_t i = 0; i < polygon.size(); ++i)
    {
        const auto& start = polygon[i];
        const auto& end   = polygon[(i + 1) % polygon.size()];

        //The inside is on the left of each edge, looking down the winding.
        const auto   inward = Cross(winding, end - start);
        const double length = Length(inward);

        if (length <= 0)
            continue;

        const auto normal = inward * (1.0 / length);

        //The plane goes through the vertex farthest behind the edge's line, which is the edge's start unless rounding
        //bent the polygon there: an edge between vertices a few rounding steps apart, where clipping cut planes
        //through one point, can point any way, and a vertex a compile tool added on a long edge and rounded to float
        //can dip into the polygon. The edge's own line would then cut off part of the polygon; this one only bounds
        //it on that side, and the other edges' planes still bound it everywhere.
        double dist = Dot(normal, start);

        for (const auto& vertex : polygon)
            dist = std::min(dist, Dot(normal, vertex));

        planes.push_back(MakeUnitPlane(normal, dist));
    }

    return planes;
}

//The plane moved along its normal by distance units: a positive distance moves it into its front, which shrinks the
//front, and a negative one out of it. The plane must have a normal.
inline BSPWaterPlane MovePlane(const BSPWaterPlane& plane, double distance)
{
    auto moved = plane;
    moved.dist += distance;
    moved.rawDist += distance / plane.rawScale;

    return moved;
}

//A unit vector perpendicular to the unit vector n, from the X axis, or the Y axis when n is near X, so the cross
//product never degenerates.
inline Vector3d MakePerpendicularUnit(const Vector3d& n)
{
    //The coordinate of n along X at or above which the basis is taken from the Y axis instead.
    constexpr double s_BasisAxisThreshold = 0.9;

    const Vector3d u = std::fabs(n.x) < s_BasisAxisThreshold ? Cross(n, {1, 0, 0}) : Cross(n, {0, 1, 0});

    return u * (1.0 / Length(u));
}

//The vector scaled to unit length, or the zero vector when it has none.
inline Vector3d MakeUnitVector(const Vector3d& vector)
{
    const double length = Length(vector);

    return length > 0 ? vector * (1.0 / length) : Vector3d{};
}

//Whether the triangle has corners farther than BSPWaterLengthEpsilon on both sides of a plane, given their distances.
inline bool StraddlesPlane(const std::array<double, BSPTriangleCorners>& distances)
{
    const double lowest  = std::min({distances[0], distances[1], distances[2]});
    const double highest = std::max({distances[0], distances[1], distances[2]});

    return lowest < -BSPWaterLengthEpsilon && highest > BSPWaterLengthEpsilon;
}

//The corners' distances from the plane through origin with the unit normal.
inline std::array<double, BSPTriangleCorners> GetPlaneDistances(const std::array<Vector3d, BSPTriangleCorners>& corners, const Vector3d& origin, const Vector3d& normal)
{
    return {Dot(corners[0] - origin, normal), Dot(corners[1] - origin, normal), Dot(corners[2] - origin, normal)};
}

//The span, from low to high as positions along direction, of the segment where the triangle crosses a plane, given its
//corners' distances from the plane.
inline std::pair<double, double> GetCrossingSpan(const std::array<Vector3d, BSPTriangleCorners>& corners, const std::array<double, BSPTriangleCorners>& distances, const Vector3d& direction)
{
    //Each edge meets the plane at most at its first corner and at one point inside it.
    constexpr std::size_t s_EdgeMeetings = 2;

    double low  = std::numeric_limits<double>::infinity();
    double high = -std::numeric_limits<double>::infinity();

    for (std::size_t i = 0; i < BSPTriangleCorners; ++i)
    {
        const std::size_t j = (i + 1) % BSPTriangleCorners;
        const double      a = distances[i];
        const double      b = distances[j];

        std::array<Vector3d, s_EdgeMeetings> points{};
        std::size_t                          count = 0;

        //The edge's first corner on the plane.
        if (a == 0)
            points[count++] = corners[i];

        //The edge crossing the plane between its corners.
        if ((a < 0 && b > 0) || (a > 0 && b < 0))
            points[count++] = corners[i] + (corners[j] - corners[i]) * (a / (a - b));

        for (std::size_t k = 0; k < count; ++k)
        {
            const double along = Dot(points[k], direction);
            low                = std::min(low, along);
            high               = std::max(high, along);
        }
    }

    return {low, high};
}

//Whether two triangles cross: each has corners farther than BSPWaterLengthEpsilon on both sides of the other's plane,
//and the parts of the line where their planes meet that they cover overlap by more than it. Triangles that only touch,
//or lie in one plane, do not cross.
inline bool DoTrianglesCross(const std::array<Vector3d, BSPTriangleCorners>& a, const std::array<Vector3d, BSPTriangleCorners>& b)
{
    const auto aNormal = MakeUnitVector(Cross(a[1] - a[0], a[2] - a[0]));
    const auto bNormal = MakeUnitVector(Cross(b[1] - b[0], b[2] - b[0]));
    const auto line    = MakeUnitVector(Cross(aNormal, bNormal));

    if (Dot(line, line) == 0)
        return false;

    const auto bDistances = GetPlaneDistances(b, a[0], aNormal);
    const auto aDistances = GetPlaneDistances(a, b[0], bNormal);

    if (!StraddlesPlane(bDistances) || !StraddlesPlane(aDistances))
        return false;

    const auto aSpan = GetCrossingSpan(a, aDistances, line);
    const auto bSpan = GetCrossingSpan(b, bDistances, line);

    return std::min(aSpan.second, bSpan.second) - std::max(aSpan.first, bSpan.first) > BSPWaterLengthEpsilon;
}

//A square on the plane, centered on the projection of center onto it and large enough to contain the plane's
//cross-section of the box [mins, maxs]: every box point is within half the box diagonal of center, and projecting onto
//the plane does not increase that distance, so a square of the full diagonal contains it. The plane's normal must have
//unit length.
inline std::vector<Vector3d> MakePlaneSquare(const BSPWaterPlane& plane, const Vector3d& center, const Vector3d& mins, const Vector3d& maxs)
{
    const auto&    n      = plane.normal;
    const Vector3d origin = center + n * (plane.dist - Dot(n, center));
    const Vector3d u      = MakePerpendicularUnit(n);
    const Vector3d v      = Cross(n, u);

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
