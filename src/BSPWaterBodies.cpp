#include "BSPWaterBodies.h"

#include <cstdlib>
#include <limits>

namespace GoldSrcAssetConverter
{
//The skin contents of an entity, as EntvarsKeyvalue reads the FIELD_INTEGER "skin" key and PM_LinkContents returns it:
//the leading integer prefix of the value (atoi). 0 when the entity has no skin key, the value has no digits, or it is
//outside the int range (not a liquid contents either way).
static std::int32_t ReadSkinContents(const BSPEntity& entity)
{
    const auto* pSkin = entity.FindValue("skin");

    if (!pSkin)
        return 0;

    char*      pEnd  = nullptr;
    const auto value = std::strtol(pSkin->c_str(), &pEnd, 10);

    const auto minInt = static_cast<double>(std::numeric_limits<std::int32_t>::min());
    const auto maxInt = static_cast<double>(std::numeric_limits<std::int32_t>::max());

    if (pEnd == pSkin->c_str() || value < minInt || value > maxInt)
        return 0;

    return static_cast<std::int32_t>(value);
}

std::vector<BSPBrushWaterEntity> FindBrushWaterEntities(const std::vector<BSPEntity>& entities, const std::vector<BSPEntityInfo>& infos)
{
    std::vector<BSPBrushWaterEntity> water;

    for (std::size_t i = 0; i < entities.size() && i < infos.size(); ++i)
    {
        const auto contents = ReadSkinContents(entities[i]);

        //A liquid skin on an inline model is the signal for water, as CBaseDoor::Spawn makes func_water SOLID_NOT for a
        //nonzero skin. The converter cannot run the game DLL's spawn, so it accepts every inline model with a liquid
        //skin; a class that stays solid at runtime despite one would be misread as water.
        if (!IsLiquidContents(contents) || infos[i].modelKind != BSPEntityModelKind::Inline)
            continue;

        water.push_back({static_cast<std::uint32_t>(i), infos[i].modelIndex, contents});
    }

    return water;
}
} // namespace GoldSrcAssetConverter
