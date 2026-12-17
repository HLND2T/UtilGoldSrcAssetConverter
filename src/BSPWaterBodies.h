#if !defined(BSP_WATER_BODIES_H)
#    define BSP_WATER_BODIES_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPEntityLumpParser.h"
#    include "BSPWaterVolume.h"

#    include <cstdint>
#    include <vector>

//The brush entity water of a BSP: entities whose skin is liquid contents, the water their inline submodel's hull 0
//non-empty region holds, as PM_LinkContents returns a SOLID_NOT entity's skin for a point there.
namespace GoldSrcAssetConverter
{
//A brush entity whose skin contents is liquid.
struct BSPBrushWaterEntity
{
    std::uint32_t entity{};   // index into the entity lump
    std::uint32_t model{};    // the inline submodel
    std::int32_t  contents{}; // the skin contents
};

//Finds the brush water entities of the lump: entities whose skin key is liquid contents and whose model is an inline
//submodel. infos[i] is InterpretBSPEntity of entities[i]. A liquid skin is the signal for water (PM_LinkContents returns
//a SOLID_NOT entity's skin); the converter cannot run the game DLL's spawn to know the runtime solid, so a class that
//keeps a liquid skin but stays solid is also listed.
std::vector<BSPBrushWaterEntity> FindBrushWaterEntities(const std::vector<BSPEntity>& entities, const std::vector<BSPEntityInfo>& infos);

//The most water cells one model's hull can contribute before FindWaterBodies declines to connect them: the search
//considers every pair and walks and clips each pair's paths, so a deep pathological hull is abandoned instead.
constexpr std::size_t BSPMaxWaterCells = 1024;

//A connected water body: the cells of one model's water that reach each other through boundaries of positive area, all
//of one liquid.
struct BSPWaterBody
{
    std::uint32_t              id{};       // the body's order by its smallest cell index
    std::int32_t               contents{}; // the liquid its cells share, as NormalizeLiquidContents names it
    std::vector<std::uint32_t> cells{};    // indices into the BSPModelWater::cells of the body, ascending
};

//Partitions the water's cells into connected bodies of one liquid: two cells join a body when they share a boundary of
//positive area (the portal of the BSP node where their paths part on opposite sides). Cells that only touch at a vertex
//or edge stay apart, as do cells of different liquids; a water current is water. The water must come from
//FindModelWater or FindBrushWater on a usable hull. Empty when the water has no cells or more cells than the generator
//connects.
std::vector<BSPWaterBody> FindWaterBodies(const BSPModelWater& water, const BSPPointHull& hull);

//The convex polygon of the portal on planeIndex, clipped by the box and every half-space of clip; empty when the portal
//has no area. The vertices lie on the plane.
std::vector<Vector3d> MakePortalPolygon(const BSPPointHull& hull, std::uint32_t planeIndex, const std::vector<BSPCellHalfSpace>& clip, const Vector3d& mins, const Vector3d& maxs);
} // namespace GoldSrcAssetConverter

#endif
