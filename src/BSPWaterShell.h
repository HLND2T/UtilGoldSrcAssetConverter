#if !defined(BSP_WATER_SHELL_H)
#    define BSP_WATER_SHELL_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPWaterBodies.h"
#    include "Vector3d.h"

#    include <cstdint>
#    include <vector>

//The boundary of a connected water body: the faces of its cells that border something other than the body itself.
namespace GoldSrcAssetConverter
{
//What a boundary face borders.
enum class BSPWaterFaceKind : std::uint32_t
{
    Air,   // CONTENTS_EMPTY: the water surface
    Solid, // CONTENTS_SOLID and every other non-liquid: an invisible shell face
    Sky    // CONTENTS_SKY: an invisible shell face
};

//A fragment of a water body's boundary: a convex polygon on one BSP plane.
struct BSPWaterBoundaryFace
{
    BSPWaterFaceKind      kind{};
    std::vector<Vector3d> vertices{};
};

//The boundary of one water body. bMixedLiquid is true when a face borders another liquid, which the generator does not
//support and the caller must degrade to a thin wall.
struct BSPWaterBodyShell
{
    bool                              bMixedLiquid{};
    std::vector<BSPWaterBoundaryFace> faces;
};

//Finds the boundary of body: for every cell, the face on each of its BSP path planes, split by the sibling subtree into
//fragments each falling in one leaf. A face or fragment without area (HasPolygonArea) is dropped, and so is a fragment
//in a leaf of the water's cells: it is inside the body; a cell of another liquid sets bMixedLiquid. Any other fragment
//is classified by its leaf's contents. Only the BSP planes bound the shell, not the model's bounds: a cell the planes
//leave open at the bounds leaves the shell open there. The body must be one of FindWaterBodies of the water, and the
//water and the hull must be usable, as FindModelWater requires.
BSPWaterBodyShell FindWaterBodyShell(const BSPWaterBody& body, const BSPModelWater& water, const BSPPointHull& hull);
} // namespace GoldSrcAssetConverter

#endif
