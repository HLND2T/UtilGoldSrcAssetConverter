#include "BSPWaterVolume.h"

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

    return IsLiquidContents(contents) ? BSPContentsWater : BSPContentsNotLiquid;
}

//Whether a leaf's contents is the non-empty region of a brush: PM_LinkContents returns the entity's skin for a point
//there, so the brush's non-empty leaves are its water.
static bool IsNonEmptyContents(std::int32_t contents)
{
    return contents != BSPContentsEmpty;
}

//A node or leaf on the walk's stack, and for a node the next of its children to walk.
struct BSPWaterWalkFrame
{
    std::int32_t child{};
    std::size_t  nextChild{};
};

//Collects the leaves of model whose contents the predicate accepts, as cells with the half-spaces of their BSP paths,
//and the model's bounds. The records and the roots must be usable, as FindModelWater requires. The walk is depth first,
//front child first; path holds the half-space that led into each frame below the root, so path.size() is
//stack.size() - 1. A model whose cells exceed the budget has no cells.
static BSPModelWater FindModelCells(const BSPPointHull& hull, std::uint32_t model, const Vector3d& mins, const Vector3d& maxs, const BSPWaterBudget& budget, bool (*predicate)(std::int32_t))
{
    BSPModelWater water;
    water.model = model;
    water.mins  = mins;
    water.maxs  = maxs;

    if (model >= hull.headNodes.size() || hull.headNodes[model] < 0)
        return water;

    std::vector<BSPWaterWalkFrame> stack;
    std::vector<BSPCellHalfSpace>  path;
    std::size_t                    halfSpaces = 0;

    //A usable tree walks each of its nodes once; a node walked again means the tree shares or cycles, so the model's
    //water is abandoned.
    std::vector<bool> walked(hull.nodes.size(), false);

    stack.push_back({hull.headNodes[model], 0});
    walked[static_cast<std::size_t>(hull.headNodes[model])] = true;

    while (!stack.empty())
    {
        const auto frame = stack.back();
        const bool bLeaf = frame.child < 0;

        if (bLeaf)
        {
            const auto leaf     = GetBSPChildLeaf(frame.child);
            const auto contents = hull.leafContents[static_cast<std::size_t>(leaf)];

            if (predicate(contents))
            {
                //The budget is checked before the path is copied, so a pathological tree is declined before its paths
                //fill memory. A leaf is never the root, so the frame below it is its parent node.
                const bool bWithinBudget = water.cells.size() < budget.maxCells && path.size() <= budget.maxHalfSpaces - halfSpaces;

                if (!bWithinBudget)
                {
                    water.cells.clear();
                    water.bWithinBudget = false;
                    return water;
                }

                const auto parent = static_cast<std::uint32_t>(stack[stack.size() - 2].child);

                halfSpaces += path.size();
                water.cells.push_back({static_cast<std::uint32_t>(leaf), parent, contents, path});
            }
        }

        const bool bWalked = bLeaf || frame.nextChild == BSPNodeChildren;

        if (bWalked)
        {
            stack.pop_back();

            if (!stack.empty())
                path.pop_back();

            continue;
        }

        const auto& bspNode = hull.nodes[static_cast<std::size_t>(frame.child)];
        const auto  child   = bspNode.children[frame.nextChild];
        const bool  bFront  = frame.nextChild == BSPFrontChild;
        ++stack.back().nextChild;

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

BSPModelWater FindModelWater(const BSPPointHull& hull, std::uint32_t model, const Vector3d& mins, const Vector3d& maxs, const BSPWaterBudget& budget)
{
    return FindModelCells(hull, model, mins, maxs, budget, IsLiquidContents);
}

BSPModelWater FindBrushWater(const BSPPointHull& hull, std::uint32_t model, const Vector3d& mins, const Vector3d& maxs, std::int32_t contents, const BSPWaterBudget& budget)
{
    auto water = FindModelCells(hull, model, mins, maxs, budget, IsNonEmptyContents);

    for (auto& cell : water.cells)
        cell.contents = contents;

    return water;
}
} // namespace GoldSrcAssetConverter
