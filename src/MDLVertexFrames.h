#pragma once

#include "GoldSrcRenderMDLVertexFrames.h"

namespace GoldSrcAssetConverter
{
constexpr std::size_t StudioTriangleCorners = 3;

//The core keeps the index order of the source mesh. Each glTF primitive needs the opposite winding.
std::vector<std::uint32_t> GetStudioPrimitiveIndices(
    const GoldSrcRender::MDLSubmodelFrames& frames,
    std::size_t                             first,
    std::size_t                             count);

const char* GetStudioGeometryErrorMessage(GoldSrcRender::MDLFrameStatus error);
} // namespace GoldSrcAssetConverter
