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
    const auto largest    = std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)});
    const bool bDirection = largest > 0 && std::isfinite(largest);
    if (!bDirection)
        return {};

    const Vector3 scaled{v.x / largest, v.y / largest, v.z / largest};
    return scaled * (1 / Length(scaled));
}

//The smoothing rules of the renderer's MDL path. Keep in sync with DiligentSmoothNormal.h of
//GoldSrcRenderBackend_DiligentGraphics, whose tests compare the baked directions with it.
//Positions are grouped in thousandths of a unit.
constexpr float s_PositionQuantizationScale = 1000;
//Shorter edges, and triangles with less than this double area, add nothing.
constexpr float s_GeometryEpsilon = 0.0001f;
//A shorter weighted sum means opposite faces cancelled.
constexpr float s_AverageEpsilon = 0.001f;
//Faces at least this far from the original normal (cosine) keep the hard edge.
constexpr float s_MinimumNormalDot = 0.5f;

GoldSrcRender::Vector3 GetModelUpAxisInBone(const GoldSrcRender::Matrix4& bindMatrix)
{
    constexpr std::size_t Columns = 4;
    constexpr std::size_t UpRow   = 2;
    const auto*           pRow    = &bindMatrix.values[UpRow * Columns];

    return {pRow[0], pRow[1], pRow[2]};
}

//Positions in different bone spaces cannot share a group. Truncate each coordinate towards zero.
using PointGroup = std::tuple<std::uint8_t, std::int64_t, std::int64_t, std::int64_t>;

//The group of vertex, unless a scaled coordinate overflows the group's integers, which returns false.
static bool TryQuantizePointGroup(const GoldSrcRender::MDLVertex& vertex, PointGroup& group)
{
    constexpr float QuantizableLimit = static_cast<float>(std::numeric_limits<std::int64_t>::max());
    const auto      scaled           = vertex.position * s_PositionQuantizationScale;
    const bool      bQuantizable     = std::abs(scaled.x) < QuantizableLimit && std::abs(scaled.y) < QuantizableLimit && std::abs(scaled.z) < QuantizableLimit;

    if (bQuantizable)
        group = {vertex.positionBone, static_cast<std::int64_t>(scaled.x), static_cast<std::int64_t>(scaled.y), static_cast<std::int64_t>(scaled.z)};

    return bQuantizable;
}

struct SmoothGroup
{
    Vector3     weighted{};
    Vector3     edges{};
    std::size_t edgeCount{};
};

//Accumulate the oriented double area times the angle at this corner. Keep the negative edge sum for
//coincident front and back faces whose normals cancel.
static void AddCorner(SmoothGroup& group, Vector3 area, Vector3 edgeA, Vector3 edgeB)
{
    const float lengthA = Length(edgeA);
    const float lengthB = Length(edgeB);
    if (lengthA < s_GeometryEpsilon || lengthB < s_GeometryEpsilon)
        return;

    const auto  unitA = edgeA * (1 / lengthA);
    const auto  unitB = edgeB * (1 / lengthB);
    const float angle = std::acos(std::clamp(Dot(unitA, unitB), -1.0f, 1.0f));

    group.weighted = group.weighted + area * angle;
    group.edges    = group.edges - unitA - unitB;
    group.edgeCount += 2;
}

//The smooth direction of a point whose normal is original, which is compared and blended at its source length, as the
//renderer's MDL path does, and returned as a unit vector.
static Vector3 SmoothDirection(const SmoothGroup& group, Vector3 original)
{
    if (!group.edgeCount)
        return UnitVector(original);

    if (Length(group.weighted) < s_AverageEpsilon)
    {
        const auto mean = group.edges * (1.0f / static_cast<float>(group.edgeCount));
        return Length(mean) > s_AverageEpsilon ? UnitVector(mean) : Vector3{};
    }

    const auto average = UnitVector(group.weighted);
    const auto cosine  = Dot(original, average);
    if (cosine < s_MinimumNormalDot)
        return UnitVector(original);

    const auto blend = std::min(1.0f, (cosine - s_MinimumNormalDot) / (1 - s_MinimumNormalDot));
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
        if (!TryQuantizePointGroup(vertex, key))
            return false;
        byVertex.push_back(&groups[key]);
    }

    //Reverse GoldSrc's clockwise order. All meshes and submodels participate before the GLB splits them.
    for (std::size_t i = 0; i < model.indices.size(); i += StudioTriangleCorners)
    {
        const auto indexA    = model.indices[i + 2];
        const auto indexB    = model.indices[i + 1];
        const auto indexC    = model.indices[i];
        const auto positionA = model.vertices[indexA].position;
        const auto positionB = model.vertices[indexB].position;
        const auto positionC = model.vertices[indexC].position;
        const auto area      = Cross(positionB - positionA, positionC - positionA);
        if (Length(area) < s_GeometryEpsilon)
            continue;

        AddCorner(*byVertex[indexA], area, positionB - positionA, positionC - positionA);
        AddCorner(*byVertex[indexB], area, positionC - positionB, positionA - positionB);
        AddCorner(*byVertex[indexC], area, positionA - positionC, positionB - positionC);
    }

    normals.resize(model.vertices.size());
    for (std::size_t i = 0; i < normals.size(); ++i)
    {
        const auto& point = model.vertices[i];

        //The replacement for a missing normal is bind-pose +Z. Rotate it back to the normal bone first.
        const bool bZeroLength = Length(point.normal) < StudioMinimumNormalLength;
        const auto original    = bZeroLength ? GetModelUpAxisInBone(skeleton.bones[point.normalBone].bindMatrix) : point.normal;
        normals[i]             = SmoothDirection(*byVertex[i], original);
    }

    return true;
}

//Differentiate exported bind-pose positions in glTF winding. A positive scale on either derivative
//does not change its direction, so only the sign of the UV determinant is needed.
void SetStudioTriangleTangents(std::array<StudioVertex, StudioTriangleCorners>& triangle)
{
    const auto&  a           = triangle[0];
    const auto&  b           = triangle[1];
    const auto&  c           = triangle[2];
    const auto   ab          = b.position - a.position;
    const auto   ac          = c.position - a.position;
    const auto   abU         = b.texcoord.x - a.texcoord.x;
    const auto   abV         = b.texcoord.y - a.texcoord.y;
    const auto   acU         = c.texcoord.x - a.texcoord.x;
    const auto   acV         = c.texcoord.y - a.texcoord.y;
    const double determinant = double(abU) * acV - double(abV) * acU;

    //A collapsed UV chart has no U direction. FinishStudioTangents gives its corners one.
    if (determinant == 0)
        return;

    const float orientation = determinant < 0 ? -1.0f : 1.0f;
    const auto  tangent     = UnitVector(ab * acV - ac * abV) * orientation;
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

bool TryMergeStudioTangent(StudioVertex& vertex, const StudioVertex& corner)
{
    const bool bSameDirection = Dot(vertex.tangent, corner.tangent) >= 0;
    if (bSameDirection)
        vertex.tangent = vertex.tangent + corner.tangent;

    return bSameDirection;
}

void FinishStudioTangents(std::vector<StudioVertex>& vertices)
{
    for (auto& vertex : vertices)
    {
        const auto normal  = vertex.normal;
        auto       tangent = vertex.tangent - normal * Dot(normal, vertex.tangent);
        if (Length(tangent) < StudioMinimumNormalLength)
        {
            //Collapsed UVs or opposing derivatives. Pick the less parallel axis for a stable unit tangent.
            const auto axis = std::abs(normal.x) < std::abs(normal.y) ? Vector3{1, 0, 0} : Vector3{0, 1, 0};
            tangent         = Cross(axis, normal);
        }

        vertex.tangent = UnitVector(tangent);
    }
}
} // namespace GoldSrcAssetConverter
