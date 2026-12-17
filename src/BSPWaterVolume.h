#if !defined(BSP_WATER_VOLUME_H)
#    define BSP_WATER_VOLUME_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPPointHull.h"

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

//Whether contents names a liquid: water, slime, lava or a water current.
bool IsLiquidContents(std::int32_t contents);

//"water", "slime" or "lava" of a liquid contents, or null when contents is not liquid.
const char* GetLiquidContentsType(std::int32_t contents);

//The liquid a contents names: BSPContentsWater for water and its currents, BSPContentsSlime, BSPContentsLava, or 0 for
//contents that are not liquid. Currents compare equal to water, as the engine treats them.
std::int32_t NormalizeLiquidContents(std::int32_t contents);

//A half-space of a convex cell: the plane of a node on the cell's BSP path, and whether the cell is on its front side.
struct BSPCellHalfSpace
{
    std::uint32_t plane{};
    bool          bFront{};
};

//A leaf whose contents is liquid, as the convex cell its BSP path cuts from the model's bounds.
struct BSPWaterCell
{
    std::uint32_t                 leaf{};
    std::int32_t                  contents{};
    std::vector<BSPCellHalfSpace> halfSpaces{};
};

//The liquid cells of one model, and the model's bounds, which close every cell with six axial half-spaces.
struct BSPModelWater
{
    std::uint32_t             model{};
    Vector3d                  mins{};
    Vector3d                  maxs{};
    std::vector<BSPWaterCell> cells{};
};

//Finds the liquid cells of model: every leaf whose contents is liquid, walked from the model's hull 0 root, with the
//half-spaces of its path in root-to-leaf order (the model's bounds close the cell). Empty cells when the model has no
//usable tree or no liquid leaves. The records and the roots must already be usable: read the hull with
//ReadPointHullFromBSP, or accept it from ArePointHullRecordsValid and KeepUsablePointHullRoots, before calling.
BSPModelWater FindModelWater(const BSPPointHull& hull, std::uint32_t model, const Vector3d& mins, const Vector3d& maxs);

//Finds the water cells of a brush entity: every leaf of model that is not empty, each with contents, as PM_LinkContents
//returns the entity's skin for a point in a SOLID_NOT brush's non-empty region. The records and the roots must already
//be usable, as FindModelWater requires.
BSPModelWater FindBrushWater(const BSPPointHull& hull, std::uint32_t model, const Vector3d& mins, const Vector3d& maxs, std::int32_t contents);
} // namespace GoldSrcAssetConverter

#endif
