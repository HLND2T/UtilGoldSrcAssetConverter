#if !defined(BSP_WATER_VOLUME_H)
#    define BSP_WATER_VOLUME_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPPointHull.h"

#    include <cstddef>
#    include <cstdint>
#    include <vector>

//The water bodies of a BSP, found from hull 0's leaf contents as the engine classifies them (SV_HullPointContents):
//every leaf whose contents is a liquid is a convex cell cut from the model's bounds by the half-spaces of its BSP path.
namespace GoldSrcAssetConverter
{
//GoldSrc's contents, as the engine's const.h defines them. BSPContentsSolid lives in BSPPointHull.h; the liquid and
//the boundary contents the water volume generator classifies live here. CONTENTS_CURRENT_* are water with a flow
//direction.
constexpr std::int32_t BSPContentsEmpty       = -1;
constexpr std::int32_t BSPContentsWater       = -3;
constexpr std::int32_t BSPContentsSlime       = -4;
constexpr std::int32_t BSPContentsLava        = -5;
constexpr std::int32_t BSPContentsSky         = -6;
constexpr std::int32_t BSPContentsCurrent0    = -9;
constexpr std::int32_t BSPContentsCurrentDown = -14;

//What NormalizeLiquidContents names contents that are not liquid; no GoldSrc contents is 0.
constexpr std::int32_t BSPContentsNotLiquid = 0;

//Whether contents names a liquid: water, slime, lava or a water current.
bool IsLiquidContents(std::int32_t contents);

//"water", "slime" or "lava" of a liquid contents, or null when contents is not liquid.
const char* GetLiquidContentsType(std::int32_t contents);

//The liquid a contents names: BSPContentsWater for water and its currents, BSPContentsSlime, BSPContentsLava, or
//BSPContentsNotLiquid for contents that are not liquid. Currents compare equal to water, as the engine treats them.
std::int32_t NormalizeLiquidContents(std::int32_t contents);

//The default limits of BSPWaterBudget, generous estimates not yet calibrated on real maps.
constexpr std::size_t   BSPMaxWaterCells        = 1024;                   //cells of one model
constexpr std::size_t   BSPMaxWaterHalfSpaces   = std::size_t{1} << 18;   //half-spaces of their paths, 2 MiB of them
constexpr std::uint64_t BSPMaxWaterWork         = std::uint64_t{1} << 26; //units of work, as BSPWaterBudget counts them
constexpr std::size_t   BSPMaxWaterHeldVertices = std::size_t{1} << 20;   //vertices held at once, 24 MiB of them

//The work the water volume generator spends on one model's water, beyond which it declines that water whole, which the
//converter then keeps as thin walls: a pathological BSP must not exhaust the converter's memory or time. The cells and
//their half-spaces bound the memory of the cells. The work bounds the time of their faces: clipping a polygon by a
//plane, testing it against one, or measuring its area costs its vertex count, and comparing two half-spaces of a path
//costs one. The held vertices bound the memory of the faces: the vertices of the fragments found and of the pieces
//still to split, at the most at any moment (the shells copy at most the fragments'). Each step spends at most the
//budget on its own: finding the fragments, placing the shells in the map, whose held vertices are the pieces of air
//faces on their way down other models' trees and the air faces placed, and matching the water surfaces, whose held
//vertices are the edge planes of the faces it compares and the pieces of faces still to cover.
struct BSPWaterBudget
{
    std::size_t   maxCells{BSPMaxWaterCells};
    std::size_t   maxHalfSpaces{BSPMaxWaterHalfSpaces};
    std::uint64_t maxWork{BSPMaxWaterWork};
    std::size_t   maxHeldVertices{BSPMaxWaterHeldVertices};
};

//A half-space of a convex cell: the plane of a node on the cell's BSP path, and whether the cell is on its front side.
struct BSPCellHalfSpace
{
    std::uint32_t plane{};
    bool          bFront{};
};

//The child of the half-space's node on the half-space's side.
constexpr std::size_t GetHalfSpaceChild(const BSPCellHalfSpace& halfSpace)
{
    return halfSpace.bFront ? BSPFrontChild : BSPBackChild;
}

//The child of the half-space's node across its plane.
constexpr std::size_t GetHalfSpaceSibling(const BSPCellHalfSpace& halfSpace)
{
    return halfSpace.bFront ? BSPBackChild : BSPFrontChild;
}

//A leaf whose contents is liquid, as the convex cell its BSP path cuts from the model's bounds. The leaf's parent node
//and the side its last half-space names place it in the tree, where a malformed BSP may name one leaf twice.
struct BSPWaterCell
{
    std::uint32_t                 leaf{};
    std::uint32_t                 parent{};
    std::int32_t                  contents{};
    std::vector<BSPCellHalfSpace> halfSpaces{};
};

//The liquid cells of one model, and the model's bounds, which close every cell with six axial half-spaces.
//bWithinBudget is false, and cells empty, when the cells or their half-spaces exceeded the budget.
struct BSPModelWater
{
    std::uint32_t             model{};
    Vector3d                  mins{};
    Vector3d                  maxs{};
    std::vector<BSPWaterCell> cells{};
    bool                      bWithinBudget{true};
};

//Finds the liquid cells of model: every leaf whose contents is liquid, walked from the model's hull 0 root, with the
//half-spaces of its path in root-to-leaf order (the model's bounds close the cell). Empty cells when the model has no
//usable tree, no liquid leaves, or more cells or half-spaces than the budget allows, which clears bWithinBudget; the
//walk stops as soon as it exceeds the budget, before copying the path. The records and the roots must already be usable: read the hull with
//ReadPointHullFromBSP, or accept it from ArePointHullRecordsValid and KeepUsablePointHullRoots, before calling.
BSPModelWater FindModelWater(const BSPPointHull& hull, std::uint32_t model, const Vector3d& mins, const Vector3d& maxs, const BSPWaterBudget& budget = {});

//Finds the water cells of a brush entity: every leaf of model that is not empty, each with contents, as PM_LinkContents
//returns the entity's skin for a point in a SOLID_NOT brush's non-empty region. The records, the roots and the budget
//are as FindModelWater takes them.
BSPModelWater FindBrushWater(const BSPPointHull& hull, std::uint32_t model, const Vector3d& mins, const Vector3d& maxs, std::int32_t contents, const BSPWaterBudget& budget = {});
} // namespace GoldSrcAssetConverter

#endif
