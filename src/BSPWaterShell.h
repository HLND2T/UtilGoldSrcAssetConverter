#if !defined(BSP_WATER_SHELL_H)
#    define BSP_WATER_SHELL_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPWaterBodies.h"
#    include "BSPWaterFragments.h"
#    include "Vector3d.h"

#    include <cstdint>
#    include <vector>

//The boundary of a connected water body: the faces of its cells that border something other than the body itself.
namespace GoldSrcAssetConverter
{
//What a boundary face borders. FindWaterBodyShells finds the first three in the model's own tree; PlaceWaterBodyShells
//finds what other models put outside its air faces.
enum class BSPWaterFaceKind : std::uint32_t
{
    Air,   //CONTENTS_EMPTY: the water surface
    Solid, //CONTENTS_SOLID and every other non-liquid: an invisible shell face
    Sky,   //CONTENTS_SKY: an invisible shell face
    Liquid //another model's liquid: a boundary between two volumes, without a surface
};

//A fragment of a water body's boundary: a convex polygon on one BSP plane.
struct BSPWaterBoundaryFace
{
    BSPWaterFaceKind      kind{};
    std::uint32_t         plane{};   //the BSP plane it lies on, an index into the hull's planes
    Vector3d              outward{}; //the unit normal of its plane that points out of the body
    std::vector<Vector3d> vertices{};
};

//The boundary of one water body. bMixedLiquid is true when a face borders another liquid, which the generator does not
//support and the caller must degrade to a thin wall.
struct BSPWaterBodyShell
{
    bool                              bMixedLiquid{};
    std::vector<BSPWaterBoundaryFace> faces;
};

//A leaf of another model's tree whose liquid a body's shell borders or overlaps: the entity placing that model (0 for
//the world), and the leaf.
struct BSPWaterNeighbor
{
    std::uint32_t entity{};
    std::uint32_t leaf{};
};

//Sorts the neighbors by entity, then leaf, and keeps each once.
void SortUniqueWaterNeighbors(std::vector<BSPWaterNeighbor>& neighbors);

//Finds the boundary of every body, shells[i] that of bodies[i], from the fragments of the water's cells:
//1. A fragment in a cell of the body's liquid is inside the body (FindWaterBodies joined the two cells) and is dropped.
//2. A fragment in a cell of another liquid is dropped and sets bMixedLiquid on both bodies. The cells decide, not the
//   leaf's contents: a brush's cells are all its skin's liquid, whatever contents its leaves were compiled with.
//3. Any other fragment is a face, classified by its leaf's contents.
//Only the BSP planes bound the shell, not the model's bounds: a cell the planes leave open at the bounds leaves the
//shell open there. bodies must be FindWaterBodies of the water and fragments, fragments FindWaterFragments of the water
//and the hull, and the water and the hull must be usable, as FindModelWater requires.
std::vector<BSPWaterBodyShell> FindWaterBodyShells(const std::vector<BSPWaterBody>& bodies, const BSPModelWater& water, const BSPPointHull& hull, const BSPWaterFragments& fragments);
} // namespace GoldSrcAssetConverter

#endif
