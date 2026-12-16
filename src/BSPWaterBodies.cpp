#include "BSPWaterBodies.h"

#include <cmath>
#include <cstdlib>
#include <limits>

namespace GoldSrcAssetConverter
{
//The skin contents of an entity, as PM_LinkContents returns it: the skin key parsed as the engine's atof does, then
//truncated to an integer. 0 when the entity has no skin key, or its value is not a finite number in the int range.
static std::int32_t ReadSkinContents(const BSPEntity& entity)
{
    const auto* pSkin = entity.FindValue("skin");

    if (!pSkin)
        return 0;

    char*        pEnd  = nullptr;
    const double value = std::strtod(pSkin->c_str(), &pEnd);

    const auto minInt = static_cast<double>(std::numeric_limits<std::int32_t>::min());
    const auto maxInt = static_cast<double>(std::numeric_limits<std::int32_t>::max());

    if (pEnd == pSkin->c_str() || !std::isfinite(value) || value < minInt || value > maxInt)
        return 0;

    return static_cast<std::int32_t>(value);
}

std::vector<BSPBrushWaterEntity> FindBrushWaterEntities(const std::vector<BSPEntity>& entities, const std::vector<BSPEntityInfo>& infos)
{
    std::vector<BSPBrushWaterEntity> water;

    for (std::size_t i = 0; i < entities.size() && i < infos.size(); ++i)
    {
        const auto contents = ReadSkinContents(entities[i]);

        if (!IsLiquidContents(contents) || infos[i].modelKind != BSPEntityModelKind::Inline)
            continue;

        water.push_back({static_cast<std::uint32_t>(i), infos[i].modelIndex, contents});
    }

    return water;
}
} // namespace GoldSrcAssetConverter
