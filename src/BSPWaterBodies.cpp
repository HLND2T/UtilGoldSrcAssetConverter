#include "BSPWaterBodies.h"

#include <algorithm>
#include <cstdlib>
#include <limits>
#include <utility>

namespace GoldSrcAssetConverter
{
//The model index of the world, which no brush entity's water can be.
constexpr std::uint32_t s_WorldModel = 0;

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
        //skin; a class that stays solid at runtime despite one would be misread as water. "*0" names the world, whose
        //non-empty leaves include all solid space, so it is never a brush's water.
        const bool bSubmodel = infos[i].modelKind == BSPEntityModelKind::Inline && infos[i].modelIndex != s_WorldModel;

        if (!IsLiquidContents(contents) || !bSubmodel)
            continue;

        water.push_back({static_cast<std::uint32_t>(i), infos[i].modelIndex, contents});
    }

    return water;
}

//The representative of a cell's group (path halving).
static std::uint32_t FindCellRoot(std::vector<std::uint32_t>& parent, std::uint32_t cell)
{
    while (parent[cell] != cell)
    {
        parent[cell] = parent[parent[cell]];
        cell         = parent[cell];
    }

    return cell;
}

std::vector<BSPWaterBody> FindWaterBodies(const BSPModelWater& water, const BSPWaterFragments& fragments)
{
    std::vector<BSPWaterBody> bodies;

    const auto count = water.cells.size();

    if (!count || !fragments.bWithinBudget)
        return bodies;

    std::vector<std::uint32_t> parent(count);

    for (std::uint32_t i = 0; i < count; ++i)
        parent[i] = i;

    //A fragment of one cell's face in another cell is a boundary of positive area between them: FindWaterFragments
    //drops fragments without area.
    for (const auto& fragment : fragments.fragments)
    {
        if (fragment.otherCell == BSPNoWaterCell)
            continue;

        const bool bSameLiquid = NormalizeLiquidContents(water.cells[fragment.cell].contents) == NormalizeLiquidContents(water.cells[fragment.otherCell].contents);

        if (!bSameLiquid)
            continue;

        const auto root      = FindCellRoot(parent, fragment.cell);
        const auto otherRoot = FindCellRoot(parent, fragment.otherCell);

        if (root != otherRoot)
            parent[std::max(root, otherRoot)] = std::min(root, otherRoot);
    }

    std::vector<BSPWaterBody> byRoot(count);

    for (std::uint32_t i = 0; i < count; ++i)
    {
        auto& body = byRoot[FindCellRoot(parent, i)];

        if (body.cells.empty())
            body.contents = NormalizeLiquidContents(water.cells[i].contents);

        body.cells.push_back(i);
    }

    bodies.reserve(count);

    for (auto& body : byRoot)
    {
        if (!body.cells.empty())
            bodies.push_back(std::move(body));
    }

    std::sort(bodies.begin(), bodies.end(), [](const BSPWaterBody& a, const BSPWaterBody& b) { return a.cells.front() < b.cells.front(); });

    for (std::uint32_t id = 0; id < bodies.size(); ++id)
        bodies[id].id = id;

    return bodies;
}
} // namespace GoldSrcAssetConverter
