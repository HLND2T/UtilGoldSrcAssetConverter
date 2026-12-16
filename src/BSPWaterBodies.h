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
} // namespace GoldSrcAssetConverter

#endif
