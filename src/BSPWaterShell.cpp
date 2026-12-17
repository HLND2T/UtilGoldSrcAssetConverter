#include "BSPWaterShell.h"

#include <algorithm>
#include <limits>
#include <utility>

namespace GoldSrcAssetConverter
{
//The value of MapCellBodies for a cell that is in none of the bodies.
constexpr std::uint32_t s_NoWaterBody = std::numeric_limits<std::uint32_t>::max();

//The kind of a boundary face against the given leaf contents.
static BSPWaterFaceKind ClassifyFace(std::int32_t contents)
{
    if (contents == BSPContentsEmpty)
        return BSPWaterFaceKind::Air;

    if (contents == BSPContentsSky)
        return BSPWaterFaceKind::Sky;

    return BSPWaterFaceKind::Solid;
}

//The index into bodies of each cell of the water, or s_NoWaterBody for a cell in none of them.
static std::vector<std::uint32_t> MapCellBodies(const std::vector<BSPWaterBody>& bodies, const BSPModelWater& water)
{
    std::vector<std::uint32_t> cellBodies(water.cells.size(), s_NoWaterBody);

    for (std::uint32_t i = 0; i < bodies.size(); ++i)
    {
        for (const auto cell : bodies[i].cells)
            cellBodies[cell] = i;
    }

    return cellBodies;
}

std::vector<BSPWaterBodyShell> FindWaterBodyShells(const std::vector<BSPWaterBody>& bodies, const BSPModelWater& water, const BSPPointHull& hull, const BSPWaterFragments& fragments)
{
    std::vector<BSPWaterBodyShell> shells(bodies.size());

    const auto cellBodies = MapCellBodies(bodies, water);

    for (const auto& fragment : fragments.fragments)
    {
        const auto bodyIndex = cellBodies[fragment.cell];

        if (bodyIndex == s_NoWaterBody)
            continue;

        auto& shell = shells[bodyIndex];

        if (fragment.otherCell != BSPNoWaterCell)
        {
            //A boundary between liquids marks both bodies: a face that lies on a nearly parallel plane is routed across
            //it, so the boundary may be found from one side only.
            if (NormalizeLiquidContents(water.cells[fragment.otherCell].contents) != bodies[bodyIndex].contents)
            {
                shell.bMixedLiquid = true;

                const auto otherBodyIndex = cellBodies[fragment.otherCell];

                if (otherBodyIndex != s_NoWaterBody)
                    shells[otherBodyIndex].bMixedLiquid = true;
            }

            continue;
        }

        BSPWaterBoundaryFace face{ClassifyFace(hull.leafContents[fragment.leaf]), fragment.plane, fragment.outward, fragment.vertices};
        shell.faces.push_back(std::move(face));
    }

    return shells;
}

void SortUniqueWaterNeighbors(std::vector<BSPWaterNeighbor>& neighbors)
{
    const auto isBefore = [](const BSPWaterNeighbor& a, const BSPWaterNeighbor& b) {
        return a.entity < b.entity || (a.entity == b.entity && a.leaf < b.leaf);
    };
    const auto isSame = [](const BSPWaterNeighbor& a, const BSPWaterNeighbor& b) {
        return a.entity == b.entity && a.leaf == b.leaf;
    };

    std::sort(neighbors.begin(), neighbors.end(), isBefore);
    neighbors.erase(std::unique(neighbors.begin(), neighbors.end(), isSame), neighbors.end());
}
} // namespace GoldSrcAssetConverter
