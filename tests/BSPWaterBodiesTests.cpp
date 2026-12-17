//Tests of the water bodies: the brush entity water identification (entities whose skin is liquid contents and whose
//model is an inline submodel become water, as PM_LinkContents returns a SOLID_NOT entity's skin), and the connection of
//water cells into bodies through boundaries of positive area.
#include "BSPWaterBodies.h"
#include "BSPWaterGeometry.h"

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

//The file's model count: "*0" names the world, inline submodels "*1" through "*7" are valid, "*8" and "*9" are not.
constexpr std::uint32_t s_ModelCount = 8;

//The plane types, world model and bounds of the water body fixtures.
constexpr std::int32_t  s_PlaneX      = 0;
constexpr std::int32_t  s_PlaneY      = 1;
constexpr std::int32_t  s_PlaneZ      = 2;
constexpr std::int32_t  s_PlaneAnyX   = 3;
constexpr std::int32_t  s_PlaneAnyY   = 4;
constexpr std::uint32_t s_WorldModel  = 0;
constexpr double        s_ModelExtent = 64.0;
constexpr double        s_TranslatedX = 1000.0;

static Vector3d MakeModelMins()
{
    return {-s_ModelExtent, -s_ModelExtent, -s_ModelExtent};
}

static Vector3d MakeModelMaxs()
{
    return {s_ModelExtent, s_ModelExtent, s_ModelExtent};
}

//A hull 0 of one plane, z = 0, with front contents above it and back contents below.
static BSPPointHull MakeSinglePlaneHull(std::int32_t front, std::int32_t back)
{
    const BSPPointHull hull = {
        {{{0, 0, 1}, 0.0f, s_PlaneZ}},
        {{0, {GetBSPLeafChild(0), GetBSPLeafChild(1)}}},
        {front, back},
        {0},
    };

    return hull;
}

//The bodies of the water's cells in hull.
static std::vector<BSPWaterBody> FindBodies(const BSPModelWater& water, const BSPPointHull& hull)
{
    return FindWaterBodies(water, FindWaterFragments(water, hull));
}

//An entity with the given classname, model and skin keys (null leaves a key out).
static BSPEntity MakeEntity(std::uint32_t index, const char* szClassname, const char* szModel, const char* szSkin)
{
    BSPEntity entity;
    entity.index = index;

    entity.keyValues.push_back({"classname", szClassname});

    if (szModel)
        entity.keyValues.push_back({"model", szModel});

    if (szSkin)
        entity.keyValues.push_back({"skin", szSkin});

    return entity;
}

//InterpretBSPEntity of every entity, as the converter builds them.
static std::vector<BSPEntityInfo> InterpretEntities(const std::vector<BSPEntity>& entities)
{
    std::vector<BSPEntityInfo> infos;
    infos.reserve(entities.size());

    for (const auto& entity : entities)
    {
        std::vector<std::string> invalidValues;
        infos.push_back(InterpretBSPEntity(entity, s_ModelCount, invalidValues));
    }

    return infos;
}

//One entity of the identification fixture, and the water it should produce.
struct BrushWaterCase
{
    const char*   szClassname;
    const char*   szModel;
    const char*   szSkin;
    bool          bWater;
    std::int32_t  contents;
    std::uint32_t model;
};

static void TestFindBrushWaterEntities()
{
    const std::vector<BrushWaterCase> cases = {
        {"func_water", "*1", "-3", true, BSPContentsWater, 1},
        {"func_water", "*2", "-4", true, BSPContentsSlime, 2},
        {"func_water", "*3", "-5", true, BSPContentsLava, 3},
        {"func_water", "*4", "0", false, 0, 0},
        {"func_water", "*5", "", false, 0, 0},
        {"func_water", "*6", nullptr, false, 0, 0},
        {"func_water", "models/water.mdl", "-3", false, 0, 0},
        {"func_water", nullptr, "-3", false, 0, 0},
        {"func_water", "*8", "-3", false, 0, 0},
        {"func_water", "*9", "-3", false, 0, 0},
        {"func_water", "*0", "-3", false, 0, 0},
        {"func_water", "*1", "-9", true, BSPContentsCurrent0, 1},
        {"func_water", "*1", "-14", true, BSPContentsCurrentDown, 1},
        {"func_water", "*1", "-15", false, 0, 0},
        {"func_water", "*1", "-3.9", true, BSPContentsWater, 1},
        {"func_water", "*1", "-3e1", true, BSPContentsWater, 1},
        {"func_water", "*1", "-0x3", false, 0, 0},
        {"func_water", "*1", "abc", false, 0, 0},
        {"func_water", "*1", "-2147483649", false, 0, 0},
        {"func_door", "*1", "-3", true, BSPContentsWater, 1},
    };

    std::vector<BSPEntity> entities;
    entities.reserve(cases.size());

    for (std::size_t i = 0; i < cases.size(); ++i)
        entities.push_back(MakeEntity(static_cast<std::uint32_t>(i), cases[i].szClassname, cases[i].szModel, cases[i].szSkin));

    const auto infos = InterpretEntities(entities);
    const auto water = FindBrushWaterEntities(entities, infos);

    std::size_t expected = 0;

    for (const auto& entry : cases)
    {
        if (entry.bWater)
            ++expected;
    }

    Require(water.size() == expected, "the liquid-skin inline models are found");

    std::size_t waterIndex = 0;

    for (std::size_t i = 0; i < cases.size(); ++i)
    {
        if (!cases[i].bWater)
            continue;

        const auto& found = water[waterIndex++];
        Require(found.entity == i && found.model == cases[i].model && found.contents == cases[i].contents, "a water entity keeps its index, model and contents");
    }
}

static void TestFindWaterBodiesAdjacent()
{
    const auto hull = MakeSinglePlaneHull(BSPContentsWater, BSPContentsWater);

    const auto water  = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    const auto bodies = FindBodies(water, hull);

    Require(bodies.size() == 1, "two water cells across one plane are one body");
    Require(bodies[0].id == 0 && bodies[0].contents == BSPContentsWater, "the body keeps its liquid and id");
    Require(bodies[0].cells.size() == 2, "the body holds both cells");
}

static void TestFindWaterBodiesSeparate()
{
    const BSPPointHull hull = {
        {
            {{0, 0, 1}, 0.0f, s_PlaneZ},
            {{0, 0, 1}, static_cast<float>(-s_ModelExtent / 2.0), s_PlaneZ},
        },
        {
            {0, {GetBSPLeafChild(0), 1}},
            {1, {GetBSPLeafChild(1), GetBSPLeafChild(2)}},
        },
        {BSPContentsWater, BSPContentsSolid, BSPContentsWater},
        {0},
    };

    const auto water  = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    const auto bodies = FindBodies(water, hull);

    Require(bodies.size() == 2, "two pools separated by a solid slab are two bodies");
}

static void TestFindWaterBodiesEdgeTouch()
{
    //The two water cells part on the z = 0 plane, but their lower halves are on opposite sides of x = 0: they meet only
    //along the y axis, so they stay two bodies.
    const BSPPointHull hull = {
        {
            {{0, 0, 1}, 0.0f, s_PlaneZ},
            {{1, 0, 0}, 0.0f, s_PlaneX},
        },
        {
            {0, {1, 2}},
            {1, {GetBSPLeafChild(0), GetBSPLeafChild(1)}},
            {1, {GetBSPLeafChild(2), GetBSPLeafChild(3)}},
        },
        {BSPContentsWater, BSPContentsSolid, BSPContentsSolid, BSPContentsWater},
        {0},
    };

    const auto water  = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    const auto bodies = FindBodies(water, hull);

    Require(bodies.size() == 2, "water cells that meet only along an edge are two bodies");
}

static void TestFindWaterBodiesVertexTouch()
{
    //The two water cells are opposite corners of the three axis splits: they meet only at the origin, so they stay two
    //bodies.
    const BSPPointHull hull = {
        {
            {{0, 0, 1}, 0.0f, s_PlaneZ},
            {{1, 0, 0}, 0.0f, s_PlaneX},
            {{0, 1, 0}, 0.0f, s_PlaneY},
        },
        {
            {0, {1, 2}},
            {1, {3, GetBSPLeafChild(1)}},
            {1, {GetBSPLeafChild(2), 4}},
            {2, {GetBSPLeafChild(0), GetBSPLeafChild(3)}},
            {2, {GetBSPLeafChild(4), GetBSPLeafChild(5)}},
        },
        {BSPContentsWater, BSPContentsSolid, BSPContentsSolid, BSPContentsSolid, BSPContentsSolid, BSPContentsWater},
        {0},
    };

    const auto water  = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    const auto bodies = FindBodies(water, hull);

    Require(bodies.size() == 2, "water cells that meet only at a vertex are two bodies");
}

static void TestFindWaterBodiesMixedLiquids()
{
    const auto hull = MakeSinglePlaneHull(BSPContentsWater, BSPContentsLava);

    const auto water  = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    const auto bodies = FindBodies(water, hull);

    Require(bodies.size() == 2, "adjacent water and lava are two bodies");
    Require(bodies[0].contents == BSPContentsWater && bodies[1].contents == BSPContentsLava, "each body keeps its liquid");
}

static void TestFindWaterBodiesCurrent()
{
    //A water current is water, as the engine treats it: the current walked first joins the still water behind it, and
    //the body names their liquid, water.
    const auto hull = MakeSinglePlaneHull(BSPContentsCurrent0, BSPContentsWater);

    const auto water  = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    const auto bodies = FindBodies(water, hull);

    Require(bodies.size() == 1, "a water current next to still water is one body");
    Require(bodies[0].contents == BSPContentsWater, "the body's liquid is water");
}

static void TestFindWaterBodiesTranslated()
{
    //The model lies far from the world origin, so the portal square must be centered on the model, not the origin.
    const auto hull = MakeSinglePlaneHull(BSPContentsWater, BSPContentsWater);

    const Vector3d mins{s_TranslatedX, -s_ModelExtent, -s_ModelExtent};
    const Vector3d maxs{s_TranslatedX + 2.0 * s_ModelExtent, s_ModelExtent, s_ModelExtent};

    const auto water  = FindModelWater(hull, s_WorldModel, mins, maxs);
    const auto bodies = FindBodies(water, hull);

    Require(bodies.size() == 1, "water across a plane far from the origin is one body");
}

static void TestFindWaterBodiesObliqueEdgeTouch()
{
    //The two water cells meet along the line z = 0, 0.6x + 0.8y = 0, whose portal has no area; the clipping's noise must
    //not connect them.
    const BSPPointHull hull = {
        {
            {{0, 0, 1}, 0.0f, s_PlaneZ},
            {{0.6f, 0.8f, 0.0f}, 0.0f, s_PlaneAnyY},
        },
        {
            {0, {1, 2}},
            {1, {GetBSPLeafChild(0), GetBSPLeafChild(1)}},
            {1, {GetBSPLeafChild(2), GetBSPLeafChild(3)}},
        },
        {BSPContentsWater, BSPContentsSolid, BSPContentsSolid, BSPContentsWater},
        {0},
    };

    const auto water  = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    const auto bodies = FindBodies(water, hull);

    Require(bodies.size() == 2, "water cells meeting along an oblique edge are two bodies");
}

static void TestFindWaterBodiesTransitive()
{
    const BSPPointHull hull = {
        {
            {{0, 0, 1}, 0.0f, s_PlaneZ},
            {{0, 0, 1}, static_cast<float>(-s_ModelExtent / 2.0), s_PlaneZ},
            {{0, 0, 1}, static_cast<float>(-s_ModelExtent), s_PlaneZ},
        },
        {
            {0, {GetBSPLeafChild(0), 1}},
            {1, {GetBSPLeafChild(1), 2}},
            {2, {GetBSPLeafChild(2), GetBSPLeafChild(3)}},
        },
        {BSPContentsWater, BSPContentsWater, BSPContentsWater, BSPContentsSolid},
        {0},
    };

    const auto water  = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    const auto bodies = FindBodies(water, hull);

    Require(bodies.size() == 1, "three cells connected through a middle cell are one body");
    Require(bodies[0].cells.size() == 3, "the body holds all three cells");
}

//The split chain fixture: water above z = 0, and below it a chain of s_SplitChainNodes nodes, each parting a solid slab
//behind its plane x = constant from the next node in front of it, so the water's face on z = 0 is pushed through every
//node of the chain and leaves a fragment in each slab and beyond the last.
constexpr std::int32_t s_SplitChainNodes     = 64;
constexpr std::size_t  s_SplitChainFragments = s_SplitChainNodes + 1;

static BSPPointHull MakeSplitChainHull()
{
    const std::int32_t waterLeaf = 0;
    const std::int32_t solidLeaf = 1;

    BSPPointHull hull;
    hull.planes.push_back({{0, 0, 1}, 0.0f, s_PlaneZ});
    hull.nodes.push_back({0, {GetBSPLeafChild(waterLeaf), 1}});

    //The chain's planes are a unit apart, centered on the origin, all inside the model's bounds.
    for (std::int32_t i = 1; i <= s_SplitChainNodes; ++i)
    {
        const auto front = i < s_SplitChainNodes ? i + 1 : GetBSPLeafChild(solidLeaf);

        hull.planes.push_back({{1, 0, 0}, static_cast<float>(i - s_SplitChainNodes / 2), s_PlaneX});
        hull.nodes.push_back({static_cast<std::uint32_t>(i), {front, GetBSPLeafChild(solidLeaf)}});
    }

    hull.leafContents = {BSPContentsWater, BSPContentsSolid};
    hull.headNodes    = {0};

    return hull;
}

static void TestFindWaterBodiesBudget()
{
    const auto hull  = MakeSplitChainHull();
    const auto water = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());

    const auto fragments = FindWaterFragments(water, hull);
    Require(fragments.bWithinBudget && fragments.fragments.size() == s_SplitChainFragments, "the face leaves a fragment in every leaf of the chain");
    Require(FindWaterBodies(water, fragments).size() == 1, "the water within the budget is one body");

    BSPWaterBudget fragmentBudget;
    fragmentBudget.maxFragments = s_SplitChainFragments;
    Require(FindWaterFragments(water, hull, fragmentBudget).bWithinBudget, "the fragments fit a budget of their number");

    --fragmentBudget.maxFragments;
    const auto overFragments = FindWaterFragments(water, hull, fragmentBudget);
    Require(!overFragments.bWithinBudget && overFragments.fragments.empty(), "more fragments than the budget yield none");
    Require(FindWaterBodies(water, overFragments).empty(), "water whose fragments exceed the budget has no bodies");

    //The water's one face takes a handful of clips, which a clip per node of the chain covers, but every node of the
    //chain both tests and clips the face.
    BSPWaterBudget clipBudget;
    clipBudget.maxClips = s_SplitChainNodes;
    Require(!FindWaterFragments(water, hull, clipBudget).bWithinBudget, "the chain's splits count against the clip budget");

    //Two cells across one plane: each face falls in the other's leaf without a split, so only the faces take clips.
    const auto adjacentHull  = MakeSinglePlaneHull(BSPContentsWater, BSPContentsWater);
    const auto adjacentWater = FindModelWater(adjacentHull, s_WorldModel, MakeModelMins(), MakeModelMaxs());

    Require(FindWaterFragments(adjacentWater, adjacentHull).bWithinBudget, "the adjacent cells' faces fit the default budget");

    clipBudget.maxClips = 0;
    Require(!FindWaterFragments(adjacentWater, adjacentHull, clipBudget).bWithinBudget, "the faces' clips count against the clip budget");
}

//The strip fixture: water in front of x = 0 where y >= 0, and water behind it where y < width, the rest solid. The two
//share the strip of x = 0 between y = 0 and y = width, the model's height long.
static BSPPointHull MakeStripHull(double width)
{
    const std::int32_t solidLeaf      = 0;
    const std::int32_t frontWaterLeaf = 1;
    const std::int32_t backWaterLeaf  = 2;

    const BSPPointHull hull = {
        {
            {{1, 0, 0}, 0.0f, s_PlaneX},
            {{0, 1, 0}, 0.0f, s_PlaneY},
            {{0, 1, 0}, static_cast<float>(width), s_PlaneY},
        },
        {
            {0, {1, 2}},
            {1, {GetBSPLeafChild(frontWaterLeaf), GetBSPLeafChild(solidLeaf)}},
            {2, {GetBSPLeafChild(solidLeaf), GetBSPLeafChild(backWaterLeaf)}},
        },
        {BSPContentsSolid, BSPContentsWater, BSPContentsWater},
        {0},
    };

    return hull;
}

static void TestFindWaterBodiesStripWidth()
{
    //A strip narrower than the tolerance is no boundary, however long: its area alone does not join the cells.
    const auto narrowHull  = MakeStripHull(BSPWaterLengthEpsilon / 2.0);
    const auto narrowWater = FindModelWater(narrowHull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    Require(FindBodies(narrowWater, narrowHull).size() == 2, "water cells sharing a strip narrower than the tolerance are two bodies");

    const auto wideHull  = MakeStripHull(BSPWaterLengthEpsilon * 2.0);
    const auto wideWater = FindModelWater(wideHull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    Require(FindBodies(wideWater, wideHull).size() == 1, "water cells sharing a strip wider than the tolerance are one body");
}

//The near-parallel fixture: far from the origin, the root's plane x = s_NearParallelX parts water in front of it where
//y >= 0 from water behind it where x + s_NearParallelSlope * y < s_NearParallelX. The two meet along the line
//x = s_NearParallelX, y = 0, and a solid wedge between them widens with y, s_NearParallelSlope per unit.
constexpr float s_NearParallelX     = 100000.0f;
constexpr float s_NearParallelSlope = 0.00001f;

//The heights of the model's bounds at which the wedge stays narrower than the tolerance (3.1e-4 at its widest), and at
//which it grows wider (1.28e-3).
constexpr double s_NearParallelNarrowMaxY = 31.0;
constexpr double s_NearParallelWideMaxY   = 128.0;

static BSPPointHull MakeNearParallelHull()
{
    const std::int32_t solidLeaf      = 0;
    const std::int32_t frontWaterLeaf = 1;
    const std::int32_t backWaterLeaf  = 2;

    const BSPPointHull hull = {
        {
            {{1, 0, 0}, s_NearParallelX, s_PlaneX},
            {{0, 1, 0}, 0.0f, s_PlaneY},
            {{1, s_NearParallelSlope, 0}, s_NearParallelX, s_PlaneAnyX},
        },
        {
            {0, {1, 2}},
            {1, {GetBSPLeafChild(frontWaterLeaf), GetBSPLeafChild(solidLeaf)}},
            {2, {GetBSPLeafChild(solidLeaf), GetBSPLeafChild(backWaterLeaf)}},
        },
        {BSPContentsSolid, BSPContentsWater, BSPContentsWater},
        {0},
    };

    return hull;
}

//The bodies of the near-parallel fixture whose bounds reach up to maxY.
static std::vector<BSPWaterBody> FindNearParallelBodies(double maxY)
{
    const auto     hull = MakeNearParallelHull();
    const Vector3d mins{s_NearParallelX - s_ModelExtent, -s_ModelExtent, -s_ModelExtent};
    const Vector3d maxs{s_NearParallelX + s_ModelExtent, maxY, s_ModelExtent};

    const auto water = FindModelWater(hull, s_WorldModel, mins, maxs);
    Require(water.cells.size() == 2, "the near-parallel fixture has two water cells");

    return FindBodies(water, hull);
}

static void TestFindWaterBodiesNearParallel()
{
    //Where the wedge widens past the tolerance, the cells meet only along the edge, and the strip that cancellation in
    //clipping by the nearly parallel plane may leave along it is narrower than the tolerance.
    Require(FindNearParallelBodies(s_NearParallelWideMaxY).size() == 2, "water cells meeting along an edge between nearly parallel planes are two bodies");

    //A wedge narrower than the tolerance over the whole face is no gap: the front cell's face lies on the nearly parallel
    //plane within the tolerance, so it crosses to the back cell, as a face on a repeated plane does.
    Require(FindNearParallelBodies(s_NearParallelNarrowMaxY).size() == 1, "water cells apart by less than the tolerance across a face are one body");
}

int main()
{
    TestFindBrushWaterEntities();
    TestFindWaterBodiesAdjacent();
    TestFindWaterBodiesSeparate();
    TestFindWaterBodiesEdgeTouch();
    TestFindWaterBodiesVertexTouch();
    TestFindWaterBodiesMixedLiquids();
    TestFindWaterBodiesCurrent();
    TestFindWaterBodiesTranslated();
    TestFindWaterBodiesObliqueEdgeTouch();
    TestFindWaterBodiesTransitive();
    TestFindWaterBodiesBudget();
    TestFindWaterBodiesStripWidth();
    TestFindWaterBodiesNearParallel();

    std::cout << "UtilGoldSrcAssetConverter water body tests passed\n";

    return EXIT_SUCCESS;
}
