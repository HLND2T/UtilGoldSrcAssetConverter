#pragma once

#include "GoldSrcRenderMDL.h"

#include <array>
#include <cstdint>
#include <vector>

namespace GoldSrcAssetConverter
{
constexpr float StudioMinimumNormalLength = 1e-6f;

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

//Assign one orientation per triangle before merging vertices. Finish the summed directions after merging.
void SetStudioTriangleTangents(std::array<StudioVertex, 3>& triangle);
bool CanShareStudioTangent(const StudioVertex& vertex, const StudioVertex& corner);
void AccumulateStudioTangent(StudioVertex& vertex, const StudioVertex& corner);
void FinishStudioTangents(std::vector<StudioVertex>& vertices);
} // namespace GoldSrcAssetConverter
