#if !defined(BSP_WATER_FRAGMENTS_H)
#    define BSP_WATER_FRAGMENTS_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPWaterVolume.h"
#    include "Vector3d.h"

#    include <cstddef>
#    include <cstdint>
#    include <limits>
#    include <vector>

//The faces of a model's water cells, split into fragments of one leaf each: what the cells border, from which the water
//bodies connect and their shells are found, as qbsp finds portals.
namespace GoldSrcAssetConverter
{
//The value of BSPWaterFragment::otherCell for a fragment whose leaf is not one of the water's cells.
constexpr std::uint32_t BSPNoWaterCell = std::numeric_limits<std::uint32_t>::max();

//A fragment of a cell's face: a convex polygon on one of the planes of the cell's BSP path, in one leaf across it.
struct BSPWaterFragment
{
    std::uint32_t         cell{};      //the cell whose face it is, an index into BSPModelWater::cells
    std::uint32_t         otherCell{}; //the cell across it, or BSPNoWaterCell
    std::uint32_t         leaf{};      //the leaf across it
    std::uint32_t         plane{};     //the BSP plane it lies on, an index into the hull's planes
    Vector3d              outward{};   //the unit normal of its plane that points out of the cell
    std::vector<Vector3d> vertices{};
};

//The fragments of a model's water, and what finding them took: the work, and the most vertices held at once, as
//BSPWaterBudget counts them. bWithinBudget is false, and fragments empty, when finding them takes more of either than
//the budget allows; work and peakHeldVertices then tell how far it got.
struct BSPWaterFragments
{
    bool                          bWithinBudget{};
    std::vector<BSPWaterFragment> fragments{};
    std::uint64_t                 work{};
    std::size_t                   peakHeldVertices{};
};

//Finds the fragments of every cell of water: the cell's face on each plane of its BSP path (the plane clipped by the
//model's bounds and the cell's other half-spaces) pushed down the sibling subtree, across the plane, into a fragment
//per leaf it reaches. Faces and fragments without area (HasPolygonArea) are dropped. Planes are taken as the engine
//tests points against them (MakeWaterPlane); a plane without a normal is a constant, which sends every piece to one
//side. A fragment that lies on a plane of the subtree (IsPolygonOnPlane), as on a plane a malformed tree repeats or on
//a nearly parallel one that stays within BSPWaterLengthEpsilon of it, goes to the side across the face: a gap narrower
//than the tolerance is no gap. For a malformed tree also: a half-space whose boundary stays within the tolerance of the
//face's over the model's bounds, as a repeated plane's does, does not clip the face, and the face is found once, at its
//first node; a cell between the two sides of such a pair has no faces. The water and the hull must be usable, as
//FindModelWater requires.
BSPWaterFragments FindWaterFragments(const BSPModelWater& water, const BSPPointHull& hull, const BSPWaterBudget& budget = {});
} // namespace GoldSrcAssetConverter

#endif
