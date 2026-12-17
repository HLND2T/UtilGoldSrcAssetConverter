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
//the leading integer prefix of the value (atoi). BSPContentsNotLiquid when the entity has no skin key, the value has no
//digits, or it is outside the int range.
static std::int32_t ReadSkinContents(const BSPEntity& entity)
{
    const auto* pSkin = entity.FindValue("skin");

    if (!pSkin)
        return BSPContentsNotLiquid;

    char*      pEnd  = nullptr;
    const auto value = std::strtol(pSkin->c_str(), &pEnd, 10);

    const auto minInt = static_cast<double>(std::numeric_limits<std::int32_t>::min());
    const auto maxInt = static_cast<double>(std::numeric_limits<std::int32_t>::max());

    if (pEnd == pSkin->c_str() || value < minInt || value > maxInt)
        return BSPContentsNotLiquid;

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

//The representative of a cell's group in the union-find links (path halving).
static std::uint32_t FindCellRoot(std::vector<std::uint32_t>& links, std::uint32_t cell)
{
    while (links[cell] != cell)
    {
        links[cell] = links[links[cell]];
        cell        = links[cell];
    }

    return cell;
}

//The union-find links of the water's cells, joined across every fragment between two cells of one liquid. A fragment of
//one cell's face in another cell is a boundary of positive area between them: FindWaterFragments drops fragments
//without area. Each group's representative is its smallest cell.
static std::vector<std::uint32_t> JoinCellsAcrossFragments(const BSPModelWater& water, const BSPWaterFragments& fragments)
{
    std::vector<std::uint32_t> links(water.cells.size());

    for (std::uint32_t i = 0; i < links.size(); ++i)
        links[i] = i;

    for (const auto& fragment : fragments.fragments)
    {
        if (fragment.otherCell == BSPNoWaterCell)
            continue;

        const bool bSameLiquid = NormalizeLiquidContents(water.cells[fragment.cell].contents) == NormalizeLiquidContents(water.cells[fragment.otherCell].contents);

        if (!bSameLiquid)
            continue;

        const auto root      = FindCellRoot(links, fragment.cell);
        const auto otherRoot = FindCellRoot(links, fragment.otherCell);

        if (root != otherRoot)
            links[std::max(root, otherRoot)] = std::min(root, otherRoot);
    }

    return links;
}

//The bodies of the groups the links join, each with its cells ascending and its liquid. A group's representative is its
//smallest cell, so walking the representatives in order numbers the bodies by their smallest cells.
static std::vector<BSPWaterBody> GroupCellsIntoBodies(const BSPModelWater& water, std::vector<std::uint32_t>& links)
{
    std::vector<BSPWaterBody> byRoot(links.size());

    for (std::uint32_t i = 0; i < links.size(); ++i)
    {
        auto& body = byRoot[FindCellRoot(links, i)];

        if (body.cells.empty())
            body.contents = NormalizeLiquidContents(water.cells[i].contents);

        body.cells.push_back(i);
    }

    std::vector<BSPWaterBody> bodies;

    for (auto& body : byRoot)
    {
        if (body.cells.empty())
            continue;

        body.id = static_cast<std::uint32_t>(bodies.size());
        bodies.push_back(std::move(body));
    }

    return bodies;
}

std::vector<BSPWaterBody> FindWaterBodies(const BSPModelWater& water, const BSPWaterFragments& fragments)
{
    if (water.cells.empty() || !fragments.bWithinBudget)
        return {};

    auto links = JoinCellsAcrossFragments(water, fragments);

    return GroupCellsIntoBodies(water, links);
}
} // namespace GoldSrcAssetConverter
