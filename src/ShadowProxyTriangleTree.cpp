#include "ShadowProxyTriangleTree.h"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <utility>

namespace GoldSrcAssetConverter
{
//Triangles of a leaf, at most.
constexpr std::uint32_t s_LeafTriangles = 4;

//Nodes waiting on the traversal stack, at most: halving the triangles at every level keeps the tree below 32 levels
//for any 32-bit count, and the stack holds at most one node more than the levels.
constexpr std::size_t s_TraversalStackCapacity = 64;

//A ray in the plane of a triangle meets none of it: the determinant of the ray and the triangle's edges, the cosine
//between the ray and the triangle's normal times twice its area, is then at most this fraction of twice its area.
constexpr double s_ParallelTolerance = 1e-9;

//A ray through an edge two triangles share meets both: their barycentric coordinates may each round to just outside
//[0, 1] there, so that without this margin it would meet neither and pass through a closed surface.
constexpr double s_BarycentricTolerance = 1e-9;

//The boxes grow by this many units on every side, so that rounding never culls a triangle a ray meets on its box's
//face, as when the ray runs along a wall or through the edge two boxes share.
constexpr double s_BoxPadding = 1.0 / 1024;

//Triangles a ray meets this close to each other are met together, as the triangles of faces that lie in one plane are,
//whose distances differ only by rounding: the front of one is met before the back of another (see Intersect).
constexpr double s_TieDistance = 1e-6;

constexpr double s_CornerCount = 3;
constexpr int    s_AxisCount   = 3;

static Vector3d MinCorner(const Vector3d& a, const Vector3d& b)
{
    return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)};
}

static Vector3d MaxCorner(const Vector3d& a, const Vector3d& b)
{
    return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)};
}

static double GetComponent(const Vector3d& vector, int axis)
{
    if (axis == 0)
        return vector.x;

    return axis == 1 ? vector.y : vector.z;
}

//The axis along which extent is longest: 0, 1 or 2 for x, y or z, the first of equal ones.
static int GetLongestAxis(const Vector3d& extent)
{
    if (extent.x >= extent.y && extent.x >= extent.z)
        return 0;

    return extent.y >= extent.z ? 1 : 2;
}

//Whether origin + distance * direction is in the box for a distance in [minDistance, maxDistance].
static bool IntersectsBox(const Vector3d& mins, const Vector3d& maxs, const Vector3d& origin, const Vector3d& direction, double minDistance, double maxDistance)
{
    auto nearDistance = minDistance;
    auto farDistance  = maxDistance;

    for (int axis = 0; axis < s_AxisCount; ++axis)
    {
        const auto start = GetComponent(origin, axis);
        const auto step  = GetComponent(direction, axis);
        const auto low   = GetComponent(mins, axis) - s_BoxPadding;
        const auto high  = GetComponent(maxs, axis) + s_BoxPadding;

        if (step == 0)
        {
            if (start < low || start > high)
                return false;

            continue;
        }

        auto enter = (low - start) / step;
        auto leave = (high - start) / step;

        if (enter > leave)
            std::swap(enter, leave);

        nearDistance = std::max(nearDistance, enter);
        farDistance  = std::min(farDistance, leave);

        if (nearDistance > farDistance)
            return false;
    }

    return true;
}

void CShadowProxyTriangleTree::Build(std::vector<TriangleCorners>&& triangles)
{
    m_Triangles = std::move(triangles);
    m_Order.resize(m_Triangles.size());
    m_Nodes.clear();

    std::vector<Vector3d> centers;
    centers.reserve(m_Triangles.size());

    for (std::uint32_t i = 0; i < m_Triangles.size(); ++i)
    {
        const auto& corners = m_Triangles[i];

        m_Order[i] = i;
        centers.push_back((corners[0] + corners[1] + corners[2]) * (1 / s_CornerCount));
    }

    if (!m_Triangles.empty())
    {
        m_Nodes.emplace_back();
        BuildNode(0, 0, static_cast<std::uint32_t>(m_Order.size()), centers);
    }
}

void CShadowProxyTriangleTree::BuildNode(std::uint32_t node, std::uint32_t first, std::uint32_t count, const std::vector<Vector3d>& centers)
{
    auto mins       = m_Triangles[m_Order[first]][0];
    auto maxs       = mins;
    auto centerMins = centers[m_Order[first]];
    auto centerMaxs = centerMins;

    for (auto i = first; i < first + count; ++i)
    {
        for (const auto& corner : m_Triangles[m_Order[i]])
        {
            mins = MinCorner(mins, corner);
            maxs = MaxCorner(maxs, corner);
        }

        centerMins = MinCorner(centerMins, centers[m_Order[i]]);
        centerMaxs = MaxCorner(centerMaxs, centers[m_Order[i]]);
    }

    m_Nodes[node].mins = mins;
    m_Nodes[node].maxs = maxs;

    if (count <= s_LeafTriangles)
    {
        m_Nodes[node].first = first;
        m_Nodes[node].count = count;
        return;
    }

    //The triangle index breaks ties, so that the halves hold the same triangles whatever the standard library.
    const auto axis     = GetLongestAxis(centerMaxs - centerMins);
    const auto IsBefore = [&centers, axis](std::uint32_t a, std::uint32_t b) {
        const auto valueA = GetComponent(centers[a], axis);
        const auto valueB = GetComponent(centers[b], axis);

        return valueA < valueB || (valueA == valueB && a < b);
    };

    const auto half  = count / 2;
    const auto begin = m_Order.begin() + first;
    std::nth_element(begin, begin + half, begin + count, IsBefore);

    const auto child = static_cast<std::uint32_t>(m_Nodes.size());

    m_Nodes[node].first = child;
    m_Nodes[node].count = 0;
    m_Nodes.emplace_back();
    m_Nodes.emplace_back();

    BuildNode(child, first, half, centers);
    BuildNode(child + 1, first + half, count - half, centers);
}

bool CShadowProxyTriangleTree::IntersectTriangle(std::uint32_t triangle, const Vector3d& origin, const Vector3d& direction, double minDistance, double maxDistance, Hit& hit) const
{
    //Moller and Trumbore's test: the barycentric coordinates and the distance of the point the ray meets the plane.
    const auto& corners     = m_Triangles[triangle];
    const auto  edge1       = corners[1] - corners[0];
    const auto  edge2       = corners[2] - corners[0];
    const auto  side        = Cross(direction, edge2);
    const auto  determinant = Dot(edge1, side);

    if (std::abs(determinant) <= s_ParallelTolerance * Length(Cross(edge1, edge2)))
        return false;

    const auto inverse = 1 / determinant;
    const auto offset  = origin - corners[0];
    const auto u       = Dot(offset, side) * inverse;

    if (u < -s_BarycentricTolerance || u > 1 + s_BarycentricTolerance)
        return false;

    const auto up = Cross(offset, edge1);
    const auto v  = Dot(direction, up) * inverse;

    if (v < -s_BarycentricTolerance || u + v > 1 + s_BarycentricTolerance)
        return false;

    const auto distance = Dot(edge2, up) * inverse;

    if (distance <= minDistance || distance > maxDistance)
        return false;

    //The determinant is minus the cosine between the ray and the normal edge1 x edge2, times their lengths.
    hit.distance  = distance;
    hit.triangle  = triangle;
    hit.bBackFace = determinant < 0;

    return true;
}

bool CShadowProxyTriangleTree::Intersect(const Vector3d& origin, const Vector3d& direction, double minDistance, double maxDistance, const TriangleFilter& IsCandidate, Hit& hit) const
{
    if (m_Nodes.empty())
        return false;

    std::array<std::uint32_t, s_TraversalStackCapacity> stack{};
    std::size_t                                         stackSize{};

    stack[stackSize++] = 0;

    bool bFound{};
    auto nearest = maxDistance;

    while (stackSize)
    {
        const auto& node = m_Nodes[stack[--stackSize]];

        if (!IntersectsBox(node.mins, node.maxs, origin, direction, minDistance, nearest + s_TieDistance))
            continue;

        if (!node.count)
        {
            stack[stackSize++] = node.first;
            stack[stackSize++] = node.first + 1;
            continue;
        }

        for (auto i = node.first; i < node.first + node.count; ++i)
        {
            const auto triangle = m_Order[i];

            if (!IsCandidate(triangle))
                continue;

            Hit        candidate;
            const bool bHit = IntersectTriangle(triangle, origin, direction, minDistance, nearest + s_TieDistance, candidate);

            if (!bHit || candidate.distance > maxDistance)
                continue;

            //Of triangles met together, a front wins over a back, then the nearer one, then the lower index; the distance
            //is the nearest of theirs, whichever wins.
            const bool bTie    = bFound && std::abs(candidate.distance - hit.distance) <= s_TieDistance;
            const bool bBefore = bTie ? std::make_tuple(candidate.bBackFace, candidate.distance, candidate.triangle) < std::make_tuple(hit.bBackFace, hit.distance, hit.triangle) : !bFound || candidate.distance < hit.distance;

            if (!bBefore && !bTie)
                continue;

            const auto distance = bTie ? std::min(candidate.distance, hit.distance) : candidate.distance;

            if (bBefore)
                hit = candidate;

            hit.distance = distance;
            nearest      = std::min(nearest, distance);
            bFound       = true;
        }
    }

    return bFound;
}
} // namespace GoldSrcAssetConverter
