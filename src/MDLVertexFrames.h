#pragma once

#include "GoldSrcRenderMDL.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace GoldSrcAssetConverter
{
//Normals shorter than this have no direction; they are written as the model's up axis.
constexpr float StudioMinimumNormalLength = 1e-6f;

//Corners of a triangle.
constexpr std::size_t StudioTriangleCorners = 3;

//The model's +Z axis in a bone's coordinates: the third row of the bone's row-major bind rotation, whose transpose is
//its inverse.
GoldSrcRender::Vector3 GetModelUpAxisInBone(const GoldSrcRender::Matrix4& bindMatrix);

//One direction per source point in its normal bone's coordinates. False if a position cannot be grouped.
bool BakeStudioSmoothNormals(const GoldSrcRender::MDLModel& model, const GoldSrcRender::MDLSkeleton& skeleton, std::vector<GoldSrcRender::Vector3>& normals);

//The attributes written to the GLB, in bind-pose model coordinates. The two bone indices can differ.
struct StudioVertex
{
    GoldSrcRender::Vector3 position;
    GoldSrcRender::Vector3 normal;
    GoldSrcRender::Vector3 smoothNormal;
    GoldSrcRender::Vector3 tangent{};
    float                  handedness{1};
    GoldSrcRender::Vector2 texcoord;
    GoldSrcRender::Vector2 texelTexcoord;
    std::uint8_t           positionBone{};
    std::uint8_t           normalBone{};
};

//Tangents are assigned one orientation per triangle before vertices merge, summed while they merge and made unit and
//orthogonal after.
void SetStudioTriangleTangents(std::array<StudioVertex, StudioTriangleCorners>& triangle);

//Adds the tangent of corner to vertex and returns true, unless the two tangents oppose, which returns false and leaves
//vertex unchanged.
bool TryMergeStudioTangent(StudioVertex& vertex, const StudioVertex& corner);

//Makes every summed tangent unit and orthogonal to its normal, with a deterministic direction where it cancelled.
void FinishStudioTangents(std::vector<StudioVertex>& vertices);
} // namespace GoldSrcAssetConverter
