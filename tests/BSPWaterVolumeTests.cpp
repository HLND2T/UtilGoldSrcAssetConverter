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

//A hull 0 with one solid, one water, one slime and one lava leaf: z < 0 is solid, z >= 64 is water, and between them
//x >= 64 is slime and x < 64 is lava.
static BSPPointHull MakeTestHull()
{
    BSPPointHull hull;

    hull.planes = {
        {{0, 0, 1}, 0, s_PlaneZ},
        {{0, 0, 1}, 64, s_PlaneZ},
        {{1, 0, 0}, 64, s_PlaneX},
    };

    hull.nodes = {
        {0, {1, GetBSPLeafChild(0)}},
        {1, {GetBSPLeafChild(1), 2}},
        {2, {GetBSPLeafChild(2), GetBSPLeafChild(3)}},
    };

    hull.leafContents = {BSPContentsSolid, BSPContentsWater, BSPContentsSlime, BSPContentsLava};
    hull.headNodes    = {0};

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

static void TestFindWaterCells()
{
    const auto hull  = MakeTestHull();
    const auto water = FindModelWater(hull, 0, {0, 0, 0}, {128, 128, 128});

    Require(water.cells.size() == 3, "the three liquid leaves become cells");

    const auto* pWater = FindCell(water, 1);
    Require(pWater && pWater->contents == BSPContentsWater, "the water leaf is found");
    RequireHalfSpaces(*pWater, {{0, true}, {1, true}}, "the water cell keeps its path's half-spaces");

    const auto* pSlime = FindCell(water, 2);
    Require(pSlime && pSlime->contents == BSPContentsSlime, "the slime leaf is found");
    RequireHalfSpaces(*pSlime, {{0, true}, {1, false}, {2, true}}, "the slime cell keeps its path's half-spaces");

    const auto* pLava = FindCell(water, 3);
    Require(pLava && pLava->contents == BSPContentsLava, "the lava leaf is found");
    RequireHalfSpaces(*pLava, {{0, true}, {1, false}, {2, false}}, "the lava cell keeps its path's half-spaces");
}

static void TestFindWaterWithoutRoot()
{
    const auto hull = MakeTestHull();

    const auto water = FindModelWater(hull, 1, {0, 0, 0}, {128, 128, 128});
    Require(water.cells.empty(), "a model without a root has no cells");

    const auto outOfRange = FindModelWater(hull, 2, {0, 0, 0}, {128, 128, 128});
    Require(outOfRange.cells.empty(), "a model the hull does not have has no cells");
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
}

int main()
{
    TestFindWaterCells();
    TestFindWaterWithoutRoot();
    TestLiquidContentsType();

    std::cout << "UtilGoldSrcAssetConverter water volume tests passed\n";

    return EXIT_SUCCESS;
}
