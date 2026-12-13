#include "MDLVertexFrames.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <tuple>

namespace GoldSrcAssetConverter
{
using GoldSrcRender::Vector3;

static Vector3 operator+(Vector3 a, Vector3 b)
{
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

static Vector3 operator-(Vector3 a, Vector3 b)
{
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

static Vector3 operator*(Vector3 a, float scale)
{
    return {a.x * scale, a.y * scale, a.z * scale};
}

static float Dot(Vector3 a, Vector3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static Vector3 Cross(Vector3 a, Vector3 b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

static float Length(Vector3 v)
{
    return std::sqrt(Dot(v, v));
}

//Scale before normalization to keep very large finite input vectors representable.
static Vector3 UnitVector(Vector3 v)
{
    const auto largest = std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)});
    if (!(largest > 0) || !std::isfinite(largest))
        return {};

    const Vector3 scaled{v.x / largest, v.y / largest, v.z / largest};
    return scaled * (1 / Length(scaled));
}

constexpr float s_PositionScale         = 1000;
constexpr float s_GeometryThreshold     = 0.0001f;
constexpr float s_CancellationThreshold = 0.001f;
constexpr float s_MinimumCosine         = 0.5f;

//Positions in different bone spaces cannot share a group. Truncate each coordinate towards zero.
using PointGroup = std::tuple<std::uint8_t, std::int64_t, std::int64_t, std::int64_t>;

static bool GetPointGroup(const GoldSrcRender::MDLVertex& vertex, PointGroup& group)
{
    const auto      scaled = vertex.position * s_PositionScale;
    constexpr float Limit  = static_cast<float>(std::numeric_limits<std::int64_t>::max());
    if (!(std::abs(scaled.x) < Limit && std::abs(scaled.y) < Limit && std::abs(scaled.z) < Limit))
        return false;

    group = {vertex.positionBone, static_cast<std::int64_t>(scaled.x), static_cast<std::int64_t>(scaled.y), static_cast<std::int64_t>(scaled.z)};
    return true;
}

struct SmoothGroup
{
    Vector3     weighted{};
    Vector3     edges{};
    std::size_t edgeCount{};
};

//Accumulate the oriented double area times the angle at this corner. Keep the negative edge sum for
//coincident front and back faces whose normals cancel.
static void AddCorner(SmoothGroup& group, Vector3 area, Vector3 a, Vector3 b)
{
    const float lengthA = Length(a);
    const float lengthB = Length(b);
    if (lengthA < s_GeometryThreshold || lengthB < s_GeometryThreshold)
        return;

    a                 = a * (1 / lengthA);
    b                 = b * (1 / lengthB);
    const float angle = std::acos(std::clamp(Dot(a, b), -1.0f, 1.0f));
    group.weighted    = group.weighted + area * angle;
    group.edges       = group.edges - a - b;
    group.edgeCount += 2;
}

static Vector3 SmoothDirection(const SmoothGroup& group, Vector3 original)
{
    if (!group.edgeCount)
        return original;

    if (Length(group.weighted) < s_CancellationThreshold)
    {
        const auto mean = group.edges * (1.0f / static_cast<float>(group.edgeCount));
        return Length(mean) > s_CancellationThreshold ? UnitVector(mean) : Vector3{};
    }

    const auto average = UnitVector(group.weighted);
    const auto cosine  = Dot(original, average);
    if (cosine <= s_MinimumCosine)
        return original;

    const auto blend = std::min(1.0f, (cosine - s_MinimumCosine) / (1 - s_MinimumCosine));
    return UnitVector(original + (average - original) * blend);
}

bool BakeStudioSmoothNormals(const GoldSrcRender::MDLModel& model, const GoldSrcRender::MDLSkeleton& skeleton, std::vector<Vector3>& normals)
{
    std::map<PointGroup, SmoothGroup> groups;
    std::vector<SmoothGroup*>         byVertex;
    byVertex.reserve(model.vertices.size());
    for (const auto& vertex : model.vertices)
    {
        PointGroup key;
        if (!GetPointGroup(vertex, key))
            return false;
        byVertex.push_back(&groups[key]);
    }

    //Reverse GoldSrc's clockwise order. All meshes and submodels participate before the GLB splits them.
    constexpr std::size_t Corners = 3;
    for (std::size_t i = 0; i < model.indices.size(); i += Corners)
    {
        const auto a    = model.indices[i + 2];
        const auto b    = model.indices[i + 1];
        const auto c    = model.indices[i];
        const auto p    = model.vertices[a].position;
        const auto q    = model.vertices[b].position;
        const auto r    = model.vertices[c].position;
        const auto area = Cross(q - p, r - p);
        if (Length(area) < s_GeometryThreshold)
            continue;

        AddCorner(*byVertex[a], area, q - p, r - p);
        AddCorner(*byVertex[b], area, r - q, p - q);
        AddCorner(*byVertex[c], area, p - r, q - r);
    }

    normals.resize(model.vertices.size());
    for (std::size_t i = 0; i < normals.size(); ++i)
    {
        const auto& point = model.vertices[i];
        //The replacement for a missing normal is bind-pose +Z. Rotate it back to the normal bone first.
        const auto& m        = skeleton.bones[point.normalBone].bindMatrix.values;
        const auto  original = Length(point.normal) < StudioMinimumNormalLength ? Vector3{m[8], m[9], m[10]} : UnitVector(point.normal);
        normals[i]           = SmoothDirection(*byVertex[i], original);
    }
    return true;
}

//Differentiate exported bind-pose positions in glTF winding. A positive scale on either derivative
//does not change its direction, so only the sign of the UV determinant is needed.
void SetStudioTriangleTangents(std::array<StudioVertex, 3>& triangle)
{
    const auto&  a           = triangle[0];
    const auto&  b           = triangle[1];
    const auto&  c           = triangle[2];
    const auto   ab          = b.position - a.position;
    const auto   ac          = c.position - a.position;
    const auto   du          = b.texcoord.x - a.texcoord.x;
    const auto   dv          = b.texcoord.y - a.texcoord.y;
    const auto   eu          = c.texcoord.x - a.texcoord.x;
    const auto   ev          = c.texcoord.y - a.texcoord.y;
    const double determinant = double(du) * ev - double(dv) * eu;
    if (determinant == 0)
        return;

    const float orientation = determinant < 0 ? -1.0f : 1.0f;
    const auto  tangent     = UnitVector(ab * ev - ac * dv) * orientation;
    const auto  face        = Cross(ab, ac);
    const auto  normalSum   = a.normal + b.normal + c.normal;
    const auto  handedness  = Dot(face, normalSum) < 0 ? -orientation : orientation;

    for (auto& corner : triangle)
    {
        corner.handedness    = handedness;
        const auto projected = tangent - corner.normal * Dot(tangent, corner.normal);
        if (Length(projected) > StudioMinimumNormalLength)
            corner.tangent = UnitVector(projected);
    }
}

bool CanShareStudioTangent(const StudioVertex& vertex, const StudioVertex& corner)
{
    return Dot(vertex.tangent, corner.tangent) >= 0;
}

void AccumulateStudioTangent(StudioVertex& vertex, const StudioVertex& corner)
{
    vertex.tangent = vertex.tangent + corner.tangent;
}

void FinishStudioTangents(std::vector<StudioVertex>& vertices)
{
    for (auto& vertex : vertices)
    {
        const auto n = vertex.normal;
        auto       t = vertex.tangent - n * Dot(n, vertex.tangent);
        if (Length(t) < StudioMinimumNormalLength)
        {
            //Collapsed UVs or opposing derivatives. Pick the less parallel axis for a stable unit tangent.
            const auto axis = std::abs(n.x) < std::abs(n.y) ? Vector3{1, 0, 0} : Vector3{0, 1, 0};
            t               = Cross(axis, n);
        }
        vertex.tangent = UnitVector(t);
    }
}
} // namespace GoldSrcAssetConverter
