#if !defined(BSP_WATER_BODIES_H)
#    define BSP_WATER_BODIES_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPEntityLumpParser.h"
#    include "BSPWaterFragments.h"
#    include "BSPWaterVolume.h"

#    include <cstdint>
#    include <unordered_map>
#    include <vector>

//The water bodies of a model: the brush entity water of a BSP (entities whose skin is liquid contents, the water their
//inline submodel's hull 0 non-empty region holds, as PM_LinkContents returns a SOLID_NOT entity's skin for a point
//there), and the connected bodies a model's water cells form.
namespace GoldSrcAssetConverter
{
//A brush entity whose skin contents is liquid.
struct BSPBrushWaterEntity
{
    std::uint32_t entity{};   //index into the entity lump
    std::uint32_t model{};    //the inline submodel
    std::int32_t  contents{}; //the skin contents
    bool          bMoves{};   //whether the game may move it from where the map places it
};

//Finds the brush water entities of the lump: entities whose skin key is liquid contents and whose model is an inline
//submodel, other than the world's model 0. infos[i] is InterpretBSPEntity of entities[i]. A liquid skin is the signal
//for water (PM_LinkContents returns a SOLID_NOT entity's skin); the converter cannot run the game DLL's spawn to know
//the runtime solid, so a class that keeps a liquid skin but stays solid is also listed. An entity may move when it has
//a targetname, which lets other entities trigger it (a func_water or func_door opens, a toggled wall goes), is a door
//whose spawn moves it to its open place (START_OPEN), or is of a class that moves by itself (a train, a rotating or
//swinging brush).
std::vector<BSPBrushWaterEntity> FindBrushWaterEntities(const std::vector<BSPEntity>& entities, const std::vector<BSPEntityInfo>& infos);

//A connected water body: the cells of one model's water that reach each other through boundaries of positive area, all
//of one liquid.
struct BSPWaterBody
{
    std::uint32_t              id{};       //the body's order by its smallest cell index
    std::int32_t               contents{}; //the liquid its cells share, as NormalizeLiquidContents names it
    std::vector<std::uint32_t> cells{};    //indices into the BSPModelWater::cells of the body, ascending
};

//The bodies of each leaf of a model's water, by the leaf (MapWaterLeavesToBodies).
using BSPWaterLeafBodies = std::unordered_map<std::uint32_t, std::vector<std::uint32_t>>;

//Partitions the water's cells into connected bodies of one liquid: two cells join a body when a fragment of one's face
//lies in the other (they share a boundary of positive area). Cells that only touch at a vertex or edge stay apart, as
//do cells of different liquids; a water current is water. fragments must be FindWaterFragments of the water. Empty
//when the water has no cells or its fragments exceeded their budget.
std::vector<BSPWaterBody> FindWaterBodies(const BSPModelWater& water, const BSPWaterFragments& fragments);
} // namespace GoldSrcAssetConverter

#endif
