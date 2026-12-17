//Tests of the brush entity water identification: entities whose skin is liquid contents and whose model is an inline
//submodel become water, as PM_LinkContents returns a SOLID_NOT entity's skin.
#include "BSPWaterBodies.h"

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

//The file's model count: inline submodels "*1" through "*7" are valid, "*8" and "*9" are not.
constexpr std::uint32_t s_ModelCount = 8;

//The plane types, world model and bounds of the water body fixtures.
constexpr std::int32_t  s_PlaneX      = 0;
constexpr std::int32_t  s_PlaneY      = 1;
constexpr std::int32_t  s_PlaneZ      = 2;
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
    const BSPPointHull hull = {
        {{{0, 0, 1}, 0.0f, s_PlaneZ}},
        {{0, {GetBSPLeafChild(0), GetBSPLeafChild(1)}}},
        {BSPContentsWater, BSPContentsWater},
        {0},
    };

    const auto water  = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    const auto bodies = FindWaterBodies(water, hull);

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
    const auto bodies = FindWaterBodies(water, hull);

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
    const auto bodies = FindWaterBodies(water, hull);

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
    const auto bodies = FindWaterBodies(water, hull);

    Require(bodies.size() == 2, "water cells that meet only at a vertex are two bodies");
}

static void TestFindWaterBodiesMixedLiquids()
{
    const BSPPointHull hull = {
        {{{0, 0, 1}, 0.0f, s_PlaneZ}},
        {{0, {GetBSPLeafChild(0), GetBSPLeafChild(1)}}},
        {BSPContentsWater, BSPContentsLava},
        {0},
    };

    const auto water  = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    const auto bodies = FindWaterBodies(water, hull);

    Require(bodies.size() == 2, "adjacent water and lava are two bodies");
    Require(bodies[0].contents == BSPContentsWater && bodies[1].contents == BSPContentsLava, "each body keeps its liquid");
}

static void TestFindWaterBodiesCurrent()
{
    //A water current is water, as the engine treats it: the current walked first joins the still water behind it, and
    //the body names their liquid, water.
    const BSPPointHull hull = {
        {{{0, 0, 1}, 0.0f, s_PlaneZ}},
        {{0, {GetBSPLeafChild(0), GetBSPLeafChild(1)}}},
        {BSPContentsCurrent0, BSPContentsWater},
        {0},
    };

    const auto water  = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    const auto bodies = FindWaterBodies(water, hull);

    Require(bodies.size() == 1, "a water current next to still water is one body");
    Require(bodies[0].contents == BSPContentsWater, "the body's liquid is water");
}

static void TestFindWaterBodiesTranslated()
{
    //The model lies far from the world origin, so the portal square must be centered on the model, not the origin.
    const BSPPointHull hull = {
        {{{0, 0, 1}, 0.0f, s_PlaneZ}},
        {{0, {GetBSPLeafChild(0), GetBSPLeafChild(1)}}},
        {BSPContentsWater, BSPContentsWater},
        {0},
    };

    const Vector3d mins{s_TranslatedX, -s_ModelExtent, -s_ModelExtent};
    const Vector3d maxs{s_TranslatedX + 2.0 * s_ModelExtent, s_ModelExtent, s_ModelExtent};

    const auto water  = FindModelWater(hull, s_WorldModel, mins, maxs);
    const auto bodies = FindWaterBodies(water, hull);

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
    const auto bodies = FindWaterBodies(water, hull);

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
    const auto bodies = FindWaterBodies(water, hull);

    Require(bodies.size() == 1, "three cells connected through a middle cell are one body");
    Require(bodies[0].cells.size() == 3, "the body holds all three cells");
}

static void TestFindWaterBodiesLimit()
{
    BSPPointHull hull;
    hull.planes.reserve(BSPMaxWaterCells);
    hull.nodes.reserve(BSPMaxWaterCells);

    for (std::size_t i = 0; i < BSPMaxWaterCells; ++i)
    {
        hull.planes.push_back({{0, 0, 1}, static_cast<float>(i), s_PlaneZ});

        const auto front = (i + 1 < BSPMaxWaterCells) ? static_cast<std::int32_t>(i + 1) : GetBSPLeafChild(static_cast<std::int32_t>(BSPMaxWaterCells));
        hull.nodes.push_back({static_cast<std::uint32_t>(i), {front, GetBSPLeafChild(static_cast<std::int32_t>(i))}});
    }

    hull.leafContents.assign(BSPMaxWaterCells + 1, BSPContentsWater);
    hull.headNodes = {0};

    const auto water  = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    const auto bodies = FindWaterBodies(water, hull);

    Require(water.cells.size() == BSPMaxWaterCells + 1, "the chain has one water cell per leaf");
    Require(bodies.empty(), "more cells than the generator connects yield no bodies");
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
    TestFindWaterBodiesLimit();

    std::cout << "UtilGoldSrcAssetConverter water body tests passed\n";

    return EXIT_SUCCESS;
}
