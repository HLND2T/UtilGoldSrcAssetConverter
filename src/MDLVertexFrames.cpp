#include "MDLVertexFrames.h"

#include <algorithm>

namespace GoldSrcAssetConverter
{
std::vector<std::uint32_t> GetStudioPrimitiveIndices(
    const GoldSrcRender::MDLSubmodelFrames& frames,
    std::size_t                             first,
    std::size_t                             count)
{
    const auto                 begin = frames.indices.begin() + first;
    std::vector<std::uint32_t> indices(begin, begin + count);
    for (std::size_t i = 0; i < count; i += StudioTriangleCorners)
        std::swap(indices[i + 1], indices[i + 2]);

    return indices;
}

const char* GetStudioGeometryErrorMessage(GoldSrcRender::MDLFrameStatus error)
{
    using GoldSrcRender::MDLFrameStatus;
    switch (error)
    {
        case MDLFrameStatus::InvalidData:
            return "invalid geometry in the bind pose";
        case MDLFrameStatus::PositionOutOfRange:
            return "a source or inverse-bound position is too large to group for smoothing";
        case MDLFrameStatus::TooManyVertices:
            return "splitting tangent seams exceeds the vertex count";
        case MDLFrameStatus::Success:
            break;
    }
    return "";
}
} // namespace GoldSrcAssetConverter
