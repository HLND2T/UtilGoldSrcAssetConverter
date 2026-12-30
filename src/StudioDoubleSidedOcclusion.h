#if !defined(STUDIO_DOUBLE_SIDED_OCCLUSION_H)
#    define STUDIO_DOUBLE_SIDED_OCCLUSION_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "GoldSrcRenderBaseTypes.h"

#    include <cstddef>
#    include <cstdint>
#    include <string_view>
#    include <vector>

/*
    Which materials of a studio model occlude light with both faces (extras.goldsrc.doubleSidedOcclusion, docs/MDLConversion.md
    "Double-sided occlusion"): those a first person view may hide from its camera while they keep casting shadows.
*/

namespace GoldSrcAssetConverter
{
//Whether sourceModel, a path relative to the game directory with '/' separators, is of a player or of a weapon a player
//carries: models/player.mdl, a model below models/player/, or one whose file name starts with "p_".
bool IsPlayerBodyModel(std::string_view sourceModel);

//A triangle of a submodel: the positions of its corners in the bind pose, and the draw it belongs to, which its owner
//numbers.
struct StudioOcclusionTriangle
{
    GoldSrcRender::Vector3 positions[3];
    std::uint32_t          draw{};
};

//The triangles of a draw, and those of them that lie in sheets.
struct StudioSheetCount
{
    std::size_t triangles{};
    std::size_t sheetTriangles{};
};

//Whether so few of the triangles count holds lie in sheets that they are closed surfaces. No triangles are none.
bool IsClosedSurface(const StudioSheetCount& count);

//The count of each of the drawCount draws of triangles, those of one submodel. Triangles that share corners, wherever
//their vertices are stored, form a piece; a piece is a sheet, such as an eye painted on a face, when a large share of the
//edges of its triangles belongs to one triangle alone. Triangles without area count for nothing.
std::vector<StudioSheetCount> CountSheetTriangles(const std::vector<StudioOcclusionTriangle>& triangles, std::size_t drawCount);
} // namespace GoldSrcAssetConverter

#endif
