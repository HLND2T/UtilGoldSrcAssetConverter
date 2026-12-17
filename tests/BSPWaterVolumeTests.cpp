//Tests of the BSP water volume identification: hull 0 leaves whose contents is liquid become convex cells with the
//half-spaces of their BSP paths.
#include "BSPWaterVolume.h"

#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

using namespace GoldSrcAssetConverter;

static void Require(bool bCondition, const char* pMessage)
{
    if (!bCondition)
    {
        std::cerr << "FAILED: " << pMessage << '\n';
        std::exit(EXIT_FAILURE);
    }
}

//The plane types of the test hull's axial planes.
constexpr std::int32_t s_PlaneX = 0;
constexpr std::int32_t s_PlaneZ = 2;

//The hull's planes: the floor at z = 0, the water top at z = 64 and the slime/lava split at x = 64.
constexpr std::uint32_t s_FloorPlane     = 0;
constexpr std::uint32_t s_WaterTopPlane  = 1;
constexpr std::uint32_t s_SplitPlane     = 2;
constexpr float         s_FloorHeight    = 0.0f;
constexpr float         s_WaterTopHeight = 64.0f;
constexpr float         s_SplitDistance  = 64.0f;

//The hull's nodes: the floor splits the space below it from the water, the water top the water from the slime and lava,
//and the split the slime from the lava.
constexpr std::int32_t s_FloorNode    = 0;
constexpr std::int32_t s_WaterTopNode = 1;
constexpr std::int32_t s_SplitNode    = 2;

//The hull's leaves: the space below the floor, the water, the slime and the lava.
constexpr std::int32_t s_BackLeaf  = 0;
constexpr std::int32_t s_WaterLeaf = 1;
constexpr std::int32_t s_SlimeLeaf = 2;
constexpr std::int32_t s_LavaLeaf  = 3;

//The leaves of the brush water fixture: the brush's solid interior and its empty exterior.
constexpr std::int32_t s_BrushLeaf        = 0;
constexpr std::int32_t s_BrushOutsideLeaf = 1;

//The hull's models: the world's tree, a model whose tree is not known, and a model the hull does not have.
constexpr std::uint32_t s_WorldModel    = 0;
constexpr std::uint32_t s_RootlessModel = 1;
constexpr std::uint32_t s_UnknownModel  = 2;

//The model's bounds, which close every cell with six axial half-spaces.
constexpr double s_ModelMin = 0.0;
constexpr double s_ModelMax = 128.0;

//The test hull's liquid cells, and the half-spaces of their paths: two on the water's, three on the slime's and three
//on the lava's.
constexpr std::size_t s_TestHullCells      = 3;
constexpr std::size_t s_TestHullHalfSpaces = 8;

//The non-liquid contents next to the water current range.
constexpr std::int32_t s_ClipContents        = -8;
constexpr std::int32_t s_TranslucentContents = -15;

//A hull 0 whose floor's back side holds backContents and whose front holds the water, slime and lava: below z = 0 is
//backContents, at z >= 64 is water, and between them x >= 64 is slime and x < 64 is lava. The world model has this
//tree; the second model's tree is not known.
static BSPPointHull MakeTestHull(std::int32_t backContents = BSPContentsSolid)
{
    BSPPointHull hull;

    hull.planes = {
        {{0, 0, 1}, s_FloorHeight, s_PlaneZ},
        {{0, 0, 1}, s_WaterTopHeight, s_PlaneZ},
        {{1, 0, 0}, s_SplitDistance, s_PlaneX},
    };

    hull.nodes = {
        {s_FloorPlane, {s_WaterTopNode, GetBSPLeafChild(s_BackLeaf)}},
        {s_WaterTopPlane, {GetBSPLeafChild(s_WaterLeaf), s_SplitNode}},
        {s_SplitPlane, {GetBSPLeafChild(s_SlimeLeaf), GetBSPLeafChild(s_LavaLeaf)}},
    };

    hull.leafContents = {backContents, BSPContentsWater, BSPContentsSlime, BSPContentsLava};
    hull.headNodes    = {s_FloorNode, BSPUnknownHeadNode};

    return hull;
}

static const BSPWaterCell* FindCell(const BSPModelWater& water, std::uint32_t leaf)
{
    for (const auto& cell : water.cells)
    {
        if (cell.leaf == leaf)
            return &cell;
    }

    return nullptr;
}

static void RequireHalfSpaces(const BSPWaterCell& cell, const std::vector<BSPCellHalfSpace>& expected, const char* pMessage)
{
    Require(cell.halfSpaces.size() == expected.size(), pMessage);

    for (std::size_t i = 0; i < expected.size(); ++i)
        Require(cell.halfSpaces[i].plane == expected[i].plane && cell.halfSpaces[i].bFront == expected[i].bFront, pMessage);
}

static Vector3d MakeModelMins()
{
    return {s_ModelMin, s_ModelMin, s_ModelMin};
}

static Vector3d MakeModelMaxs()
{
    return {s_ModelMax, s_ModelMax, s_ModelMax};
}

static void TestFindWaterCells()
{
    const auto hull  = MakeTestHull();
    const auto water = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());

    Require(water.cells.size() == 3, "the three liquid leaves become cells");

    const auto* pWater = FindCell(water, s_WaterLeaf);
    Require(pWater && pWater->contents == BSPContentsWater, "the water leaf is found");
    RequireHalfSpaces(*pWater, {{s_FloorPlane, true}, {s_WaterTopPlane, true}}, "the water cell keeps its path's half-spaces");

    const auto* pSlime = FindCell(water, s_SlimeLeaf);
    Require(pSlime && pSlime->contents == BSPContentsSlime, "the slime leaf is found");
    RequireHalfSpaces(*pSlime, {{s_FloorPlane, true}, {s_WaterTopPlane, false}, {s_SplitPlane, true}}, "the slime cell keeps its path's half-spaces");

    const auto* pLava = FindCell(water, s_LavaLeaf);
    Require(pLava && pLava->contents == BSPContentsLava, "the lava leaf is found");
    RequireHalfSpaces(*pLava, {{s_FloorPlane, true}, {s_WaterTopPlane, false}, {s_SplitPlane, false}}, "the lava cell keeps its path's half-spaces");
}

static void TestFindWaterCurrent()
{
    const auto hull  = MakeTestHull(BSPContentsCurrent0);
    const auto water = FindModelWater(hull, s_WorldModel, {s_ModelMin, s_ModelMin, -s_ModelMax}, MakeModelMaxs());

    Require(water.cells.size() == 4, "the current leaf becomes a fourth cell");

    //The current leaf is on the floor's back side, so it is visited only after the water, slime and lava subtrees have
    //unwound; its path is then just the floor's back side, which checks the unwinding.
    const auto* pCurrent = FindCell(water, s_BackLeaf);
    Require(pCurrent && pCurrent->contents == BSPContentsCurrent0, "the current keeps its contents");
    RequireHalfSpaces(*pCurrent, {{s_FloorPlane, false}}, "the current cell's path is unwound to the floor's back side");
}

static void TestFindWaterSharedSubtree()
{
    BSPPointHull hull;

    hull.planes = {
        {{0, 0, 1}, s_FloorHeight, s_PlaneZ},
        {{0, 0, 1}, s_WaterTopHeight, s_PlaneZ},
    };

    //Both children of the floor node are the water top node, which is therefore reached twice, so its subtree is shared
    //(both of its own children are the same leaf); a tree that shares a node is not a usable partition and has no
    //cells.
    hull.nodes = {
        {s_FloorPlane, {s_WaterTopNode, s_WaterTopNode}},
        {s_WaterTopPlane, {GetBSPLeafChild(s_BackLeaf), GetBSPLeafChild(s_BackLeaf)}},
    };

    hull.leafContents = {BSPContentsWater};
    hull.headNodes    = {s_FloorNode};

    const auto water = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    Require(water.cells.empty(), "a tree that shares a node has no cells");
}

static void TestFindBrushWater()
{
    BSPPointHull hull;

    hull.planes = {{{0, 0, 1}, s_FloorHeight, s_PlaneZ}};

    hull.nodes        = {{s_FloorPlane, {GetBSPLeafChild(s_BrushLeaf), GetBSPLeafChild(s_BrushOutsideLeaf)}}};
    hull.leafContents = {BSPContentsSolid, BSPContentsEmpty};
    hull.headNodes    = {s_FloorNode};

    const auto water = FindBrushWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs(), BSPContentsSlime);

    Require(water.cells.size() == 1, "the solid leaf becomes the brush's water cell");

    const auto* pCell = FindCell(water, s_BrushLeaf);
    Require(pCell && pCell->contents == BSPContentsSlime, "the brush's cell takes the skin contents");
    RequireHalfSpaces(*pCell, {{s_FloorPlane, true}}, "the brush's cell keeps its path's half-spaces");
}

static void TestFindWaterBudget()
{
    const auto hull = MakeTestHull();

    BSPWaterBudget budget;
    budget.maxCells      = s_TestHullCells;
    budget.maxHalfSpaces = s_TestHullHalfSpaces;

    const auto within = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs(), budget);
    Require(within.cells.size() == s_TestHullCells, "water that takes the whole budget keeps its cells");

    auto fewerCells = budget;
    --fewerCells.maxCells;
    Require(FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs(), fewerCells).cells.empty(), "water of more cells than the budget has no cells");

    auto fewerHalfSpaces = budget;
    --fewerHalfSpaces.maxHalfSpaces;
    Require(FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs(), fewerHalfSpaces).cells.empty(), "water of more half-spaces than the budget has no cells");

    //A brush's water holds every leaf that is not empty, the solid below the floor too, so it has one cell more than
    //the liquid leaves.
    Require(FindBrushWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs(), BSPContentsWater, budget).cells.empty(), "a brush's water takes the budget too");
}

//A complete tree of depth levels whose leaves are all water: 2^depth cells, each with depth half-spaces. The nodes
//share one plane, which extraction does not look at.
static BSPPointHull MakeCompleteWaterHull(std::size_t depth)
{
    const std::size_t nodes = (std::size_t{1} << depth) - 1;

    BSPPointHull hull;
    hull.planes = {{{0, 0, 1}, s_FloorHeight, s_PlaneZ}};

    //The nodes in heap order: node i's children are 2i + 1 and 2i + 2, and the children past the last node are leaves.
    for (std::size_t i = 0; i < nodes; ++i)
    {
        BSPRawNode node{s_FloorPlane};

        for (std::size_t side = 0; side < BSPNodeChildren; ++side)
        {
            const auto child    = 2 * i + 1 + side;
            node.children[side] = child < nodes ? static_cast<std::int32_t>(child) : GetBSPLeafChild(static_cast<std::int32_t>(child - nodes));
        }

        hull.nodes.push_back(node);
    }

    hull.leafContents.assign(nodes + 1, BSPContentsWater);
    hull.headNodes = {0};

    return hull;
}

static void TestFindWaterDefaultBudget()
{
    std::size_t depth = 0;

    while ((std::size_t{1} << depth) < BSPMaxWaterCells)
        ++depth;

    Require((std::size_t{1} << depth) == BSPMaxWaterCells, "the default cell budget is a complete tree's leaves");

    const auto full = MakeCompleteWaterHull(depth);
    Require(FindModelWater(full, s_WorldModel, MakeModelMins(), MakeModelMaxs()).cells.size() == BSPMaxWaterCells, "water of as many cells as the default budget keeps them");

    const auto deeper = MakeCompleteWaterHull(depth + 1);
    Require(FindModelWater(deeper, s_WorldModel, MakeModelMins(), MakeModelMaxs()).cells.empty(), "water of more cells than the default budget has no cells");
}

static void TestFindWaterWithoutRoot()
{
    const auto hull = MakeTestHull();

    const auto rootless = FindModelWater(hull, s_RootlessModel, MakeModelMins(), MakeModelMaxs());
    Require(rootless.cells.empty(), "a model whose tree is not known has no cells");

    const auto unknown = FindModelWater(hull, s_UnknownModel, MakeModelMins(), MakeModelMaxs());
    Require(unknown.cells.empty(), "a model the hull does not have has no cells");
}

static void TestLiquidContentsType()
{
    Require(GetLiquidContentsType(BSPContentsWater) == std::string("water"), "water contents name water");
    Require(GetLiquidContentsType(BSPContentsSlime) == std::string("slime"), "slime contents name slime");
    Require(GetLiquidContentsType(BSPContentsLava) == std::string("lava"), "lava contents name lava");
    Require(GetLiquidContentsType(BSPContentsCurrent0) == std::string("water"), "a water current names water");
    Require(GetLiquidContentsType(BSPContentsCurrentDown) == std::string("water"), "a downward current names water");
    Require(GetLiquidContentsType(BSPContentsSolid) == nullptr && GetLiquidContentsType(BSPContentsEmpty) == nullptr && GetLiquidContentsType(BSPContentsSky) == nullptr,
            "non-liquid contents name no liquid");
    Require(IsLiquidContents(BSPContentsWater) && IsLiquidContents(BSPContentsSlime) && IsLiquidContents(BSPContentsLava) && IsLiquidContents(BSPContentsCurrent0),
            "liquids and currents are liquid");
    Require(!IsLiquidContents(BSPContentsSolid) && !IsLiquidContents(BSPContentsEmpty) && !IsLiquidContents(BSPContentsSky), "solid, empty and sky are not liquid");
    Require(!IsLiquidContents(s_ClipContents) && !IsLiquidContents(s_TranslucentContents), "the contents next to the current range are not liquid");
    Require(GetLiquidContentsType(s_ClipContents) == nullptr && GetLiquidContentsType(s_TranslucentContents) == nullptr, "the contents next to the current range name no liquid");
}

static void TestNormalizeLiquidContents()
{
    Require(NormalizeLiquidContents(BSPContentsWater) == BSPContentsWater, "water is water");
    Require(NormalizeLiquidContents(BSPContentsCurrent0) == BSPContentsWater && NormalizeLiquidContents(BSPContentsCurrentDown) == BSPContentsWater, "the water currents are water");
    Require(NormalizeLiquidContents(BSPContentsSlime) == BSPContentsSlime && NormalizeLiquidContents(BSPContentsLava) == BSPContentsLava, "slime and lava keep their liquid");
    Require(NormalizeLiquidContents(BSPContentsSolid) == BSPContentsNotLiquid && NormalizeLiquidContents(BSPContentsEmpty) == BSPContentsNotLiquid && NormalizeLiquidContents(BSPContentsSky) == BSPContentsNotLiquid,
            "solid, empty and sky name no liquid");
    Require(NormalizeLiquidContents(s_ClipContents) == BSPContentsNotLiquid && NormalizeLiquidContents(s_TranslucentContents) == BSPContentsNotLiquid, "the contents next to the current range name no liquid");
}

int main()
{
    TestFindWaterCells();
    TestFindWaterCurrent();
    TestFindWaterSharedSubtree();
    TestFindBrushWater();
    TestFindWaterBudget();
    TestFindWaterDefaultBudget();
    TestFindWaterWithoutRoot();
    TestLiquidContentsType();
    TestNormalizeLiquidContents();

    std::cout << "UtilGoldSrcAssetConverter water volume tests passed\n";

    return EXIT_SUCCESS;
}
