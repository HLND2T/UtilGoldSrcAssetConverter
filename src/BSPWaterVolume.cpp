#include "BSPWaterVolume.h"

#include <utility>

namespace GoldSrcAssetConverter
{
bool IsLiquidContents(std::int32_t contents)
{
    if (contents == BSPContentsWater || contents == BSPContentsSlime || contents == BSPContentsLava)
        return true;

    return contents >= BSPContentsCurrentDown && contents <= BSPContentsCurrent0;
}

const char* GetLiquidContentsType(std::int32_t contents)
{
    switch (contents)
    {
        case BSPContentsWater:
            return "water";
        case BSPContentsSlime:
            return "slime";
        case BSPContentsLava:
            return "lava";
        default:
            return IsLiquidContents(contents) ? "water" : nullptr;
    }
}

std::int32_t NormalizeLiquidContents(std::int32_t contents)
{
    if (contents == BSPContentsSlime)
        return BSPContentsSlime;

    if (contents == BSPContentsLava)
        return BSPContentsLava;

    return IsLiquidContents(contents) ? BSPContentsWater : 0;
}

//Whether a leaf's contents is the non-empty region of a brush: PM_LinkContents returns the entity's skin for a point
//there, so the brush's non-empty leaves are its water.
static bool IsNonEmptyContents(std::int32_t contents)
{
    return contents != BSPContentsEmpty;
}

//Collects the leaves of model whose contents the predicate accepts, as cells with the half-spaces of their BSP paths,
//and the model's bounds. The records and the roots must be usable, as FindModelWater requires.
static BSPModelWater FindModelCells(const BSPPointHull& hull, std::uint32_t model, const Vector3d& mins, const Vector3d& maxs, bool (*predicate)(std::int32_t))
{
    BSPModelWater water;
    water.model = model;
    water.mins  = mins;
    water.maxs  = maxs;

    if (model >= hull.headNodes.size() || hull.headNodes[model] < 0)
        return water;

    //Each entry is a node or a leaf and the next of its children to walk; path holds the half-space that led into each
    //entry below the root, so path.size() is stack.size() - 1.
    std::vector<std::pair<std::int32_t, std::size_t>> stack;
    std::vector<BSPCellHalfSpace>                     path;

    //A usable tree walks each of its nodes once; a node walked again means the tree shares or cycles, so the model's
    //water is abandoned.
    std::vector<bool> walked(hull.nodes.size(), false);

    stack.push_back({hull.headNodes[model], 0});
    walked[static_cast<std::size_t>(hull.headNodes[model])] = true;

    while (!stack.empty())
    {
        const auto node = stack.back().first;

        if (node < 0)
        {
            const auto leaf     = GetBSPChildLeaf(node);
            const auto contents = hull.leafContents[static_cast<std::size_t>(leaf)];

            if (predicate(contents))
                water.cells.push_back({static_cast<std::uint32_t>(leaf), contents, path});

            stack.pop_back();

            if (!stack.empty())
                path.pop_back();

            continue;
        }

        auto& frame = stack.back();

        if (frame.second == BSPNodeChildren)
        {
            stack.pop_back();

            if (!stack.empty())
                path.pop_back();

            continue;
        }

        const auto& bspNode = hull.nodes[static_cast<std::size_t>(node)];
        const auto  child   = bspNode.children[frame.second];
        const bool  bFront  = frame.second == BSPFrontChild;
        ++frame.second;

        if (child >= 0)
        {
            if (walked[static_cast<std::size_t>(child)])
            {
                water.cells.clear();
                return water;
            }

            walked[static_cast<std::size_t>(child)] = true;
        }

        path.push_back({bspNode.plane, bFront});
        stack.push_back({child, 0});
    }

    return water;
}

BSPModelWater FindModelWater(const BSPPointHull& hull, std::uint32_t model, const Vector3d& mins, const Vector3d& maxs)
{
    return FindModelCells(hull, model, mins, maxs, IsLiquidContents);
}

BSPModelWater FindBrushWater(const BSPPointHull& hull, std::uint32_t model, const Vector3d& mins, const Vector3d& maxs, std::int32_t contents)
{
    auto water = FindModelCells(hull, model, mins, maxs, IsNonEmptyContents);

    for (auto& cell : water.cells)
        cell.contents = contents;

    return water;
}
} // namespace GoldSrcAssetConverter
