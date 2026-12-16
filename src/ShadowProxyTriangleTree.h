#if !defined(SHADOW_PROXY_TRIANGLE_TREE_H)
#    define SHADOW_PROXY_TRIANGLE_TREE_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "Vector3d.h"

#    include <array>
#    include <cstdint>
#    include <functional>
#    include <vector>

namespace GoldSrcAssetConverter
{
using TriangleCorners = std::array<Vector3d, 3>;

//The triangles of a group of the shadow proxy, for the rays that measure how far the solid behind a face reaches. A
//bounding volume hierarchy split at the median of the longest axis of the triangles' centers.
class CShadowProxyTriangleTree
{
public:
    struct Hit
    {
        double        distance{};
        std::uint32_t triangle{};

        //The ray meets the triangle's back, the side its counterclockwise normal points away from.
        bool bBackFace{};
    };

    //Whether the ray may stop at a triangle, by its index in the triangles given to Build.
    using TriangleFilter = std::function<bool(std::uint32_t)>;

    //Builds the tree over triangles, which it keeps.
    void Build(std::vector<TriangleCorners>&& triangles);

    //The nearest triangle that IsCandidate accepts and that origin + distance * direction meets for a distance in
    //(minDistance, maxDistance]; direction has unit length. False when there is none. A ray in the plane of a triangle
    //does not meet it. Triangles met within a millionth of a unit of each other are met together, and of those the
    //ray meets a front before a back, so that of two faces in one plane back to back the one facing the ray wins; the
    //hit's distance is then the nearest of theirs.
    bool Intersect(const Vector3d& origin, const Vector3d& direction, double minDistance, double maxDistance, const TriangleFilter& IsCandidate, Hit& hit) const;

private:
    struct Node
    {
        Vector3d mins;
        Vector3d maxs;

        //A leaf holds count triangles from first in m_Order; an inner node has count 0 and its children at first and
        //first + 1.
        std::uint32_t first{};
        std::uint32_t count{};
    };

    //Fills m_Nodes[node] with the triangles first to first + count of m_Order, which it reorders.
    void BuildNode(std::uint32_t node, std::uint32_t first, std::uint32_t count, const std::vector<Vector3d>& centers);

    bool IntersectTriangle(std::uint32_t triangle, const Vector3d& origin, const Vector3d& direction, double minDistance, double maxDistance, Hit& hit) const;

    std::vector<TriangleCorners> m_Triangles;
    std::vector<std::uint32_t>   m_Order;
    std::vector<Node>            m_Nodes;
};
} // namespace GoldSrcAssetConverter

#endif
