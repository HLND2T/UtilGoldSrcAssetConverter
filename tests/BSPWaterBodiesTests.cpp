//Tests of the water bodies: the brush entity water identification (entities whose skin is liquid contents and whose
//model is an inline submodel become water, as PM_LinkContents returns a SOLID_NOT entity's skin), and the connection of
//water cells into bodies through boundaries of positive area.
#include "BSPWaterBodies.h"
#include "BSPWaterGeometry.h"

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <string>
#include <utility>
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
constexpr double        s_ModelWidth  = 2.0 * s_ModelExtent;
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

//The skin key matches as the game's entvars fields do, ignoring case and trailing spaces, the last pair winning.
static void TestBrushWaterSkinKey()
{
    //The skin keys of the cases, each on an entity of its own, and whether the entity is water.
    const std::vector<std::vector<BSPEntityKeyValue>> skins = {
        {{"Skin", "-3"}},
        {{"SKIN ", "-3"}},
        {{"skin", "-3"}, {"Skin", "0"}},
        {{"skin", "0"}, {"SKIN", "-3"}},
    };
    const std::vector<bool> bWater = {true, true, false, true};

    std::vector<BSPEntity> entities;

    for (std::size_t i = 0; i < skins.size(); ++i)
    {
        auto entity = MakeEntity(static_cast<std::uint32_t>(i), "func_water", "*1", nullptr);
        entity.keyValues.insert(entity.keyValues.end(), skins[i].begin(), skins[i].end());
        entities.push_back(std::move(entity));
    }

    const auto water = FindBrushWaterEntities(entities, InterpretEntities(entities));

    for (std::size_t i = 0; i < skins.size(); ++i)
    {
        const bool bFound = std::any_of(water.begin(), water.end(), [&](const BSPBrushWaterEntity& found) {
            return found.entity == i;
        });
        Require(bFound == bWater[i], "the skin key ignores case and trailing spaces, the last one winning");
    }
}

//A brush water entity's class and a key it may have, whether the game may move it, and why.
struct MovingWaterCase
{
    const char* szClassname;
    const char* szKey;
    const char* szValue;
    bool        bMoves;
    const char* szWhy;
};

//Spawn flags of the cases: SF_DOOR_START_OPEN alone, with SF_DOOR_NO_AUTO_RETURN, and with SF_DOOR_PASSABLE;
//SF_DOOR_ROTATE_BACKWARDS alone;
//the high bit alone, which atoi in the 32-bit engine saturates to the int's largest value, setting every other bit;
//and a value below the int range, which saturates to its least, clearing them.
constexpr const char* s_StartOpen            = "1";
constexpr const char* s_StartOpenNoReturn    = "33";
constexpr const char* s_StartOpenAndPassable = "9";
constexpr const char* s_BackwardsOnly        = "2";
constexpr const char* s_HighBitOnly          = "2147483648";
constexpr const char* s_BelowIntRange        = "-2147483649";

//A brush water entity may move when it has a targetname, is a door that starts open, or moves by itself; other
//entities stay where the map places them. The keys are entvars fields, which the game matches ignoring case.
static void TestBrushWaterMoves()
{
    const std::vector<MovingWaterCase> cases = {
        {"func_water", nullptr, nullptr, false, "water without a targetname or flags stays"},
        {"func_water", "targetname", "flood", true, "a targetname may move the water"},
        {"func_water", "targetname", "", false, "an empty targetname is none"},
        {"func_illusionary", "targetname", "pool", true, "a targetname may move any class"},
        {"func_water", "TargetName", "flood", true, "the targetname's key ignores case"},
        {"func_water", "spawnflags", s_StartOpen, true, "func_water that starts open moves"},
        {"func_water", "SpawnFlags ", s_StartOpen, true, "the spawn flags' key ignores case and trailing spaces"},
        {"func_door", "spawnflags", s_StartOpenNoReturn, true, "a door that starts open moves, whatever other flags it has"},
        {"func_door_rotating", "spawnflags", s_StartOpenAndPassable, true, "a rotating door that starts open turns"},
        {"momentary_door", "spawnflags", s_StartOpen, true, "a momentary door that starts open moves"},
        {"func_door", "spawnflags", s_BackwardsOnly, false, "a door that starts closed stays"},
        {"func_door", "spawnflags", s_HighBitOnly, true, "a flag value above the int range saturates, starting open"},
        {"func_door", "spawnflags", s_BelowIntRange, false, "a flag value below the int range saturates, starting closed"},
        {"func_illusionary", "spawnflags", s_StartOpen, false, "the start open flag means nothing to other classes"},
        {"func_train", nullptr, nullptr, true, "a train moves by itself"},
        {"func_tracktrain", nullptr, nullptr, true, "a track train moves by itself"},
        {"func_rotating", nullptr, nullptr, true, "a rotating entity turns by itself"},
        {"func_pendulum", nullptr, nullptr, true, "a pendulum swings by itself"},
        {"func_plat", nullptr, nullptr, true, "a platform spawns at its bottom"},
        {"func_platrot", nullptr, nullptr, true, "a rotating platform spawns at its bottom"},
        {"func_wall", nullptr, nullptr, false, "a wall stays"},
    };

    std::vector<BSPEntity> entities;

    for (std::size_t i = 0; i < cases.size(); ++i)
    {
        auto entity = MakeEntity(static_cast<std::uint32_t>(i), cases[i].szClassname, "*1", "-3");

        if (cases[i].szKey)
            entity.keyValues.push_back({cases[i].szKey, cases[i].szValue});

        entities.push_back(std::move(entity));
    }

    const auto water = FindBrushWaterEntities(entities, InterpretEntities(entities));
    Require(water.size() == cases.size(), "every case is brush water");

    for (std::size_t i = 0; i < cases.size(); ++i)
        Require(water[i].bMoves == cases[i].bMoves, cases[i].szWhy);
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
    //The model lies far from the world origin, so the plane square must be centered on the model, not the origin.
    const auto hull = MakeSinglePlaneHull(BSPContentsWater, BSPContentsWater);

    const Vector3d mins{s_TranslatedX, -s_ModelExtent, -s_ModelExtent};
    const Vector3d maxs{s_TranslatedX + s_ModelWidth, s_ModelExtent, s_ModelExtent};

    const auto water  = FindModelWater(hull, s_WorldModel, mins, maxs);
    const auto bodies = FindBodies(water, hull);

    Require(bodies.size() == 1, "water across a plane far from the origin is one body");
}

static void TestFindWaterBodiesObliqueEdgeTouch()
{
    //The two water cells meet along the line z = 0, 0.6x + 0.8y = 0, whose boundary has no area; the clipping's noise
    //must not connect them.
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

//The vertices of the pieces the split chain cuts from the water's face, all rectangles, and the operations each node of
//the chain adds over the unsplit face: a test of the piece that crosses it against its plane, a clip to either side,
//and the area of the one more fragment it leaves.
constexpr std::uint64_t s_RectangleVertices   = 4;
constexpr std::uint64_t s_SplitNodeOperations = 4;

//The areas the water's face takes when nothing splits it: its own, and its one fragment's.
constexpr std::uint64_t s_UnsplitFaceAreas = 2;

static void TestFindWaterBodiesBudget()
{
    const auto hull  = MakeSplitChainHull();
    const auto water = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());

    const auto fragments = FindWaterFragments(water, hull);
    Require(fragments.bWithinBudget && fragments.fragments.size() == s_SplitChainFragments, "the face leaves a fragment in every leaf of the chain");
    Require(FindWaterBodies(water, fragments).size() == 1, "the water within the budget is one body");

    //The same water above a single solid leaf finds the same face without splitting it.
    const auto unsplitHull  = MakeSinglePlaneHull(BSPContentsWater, BSPContentsSolid);
    const auto unsplitWater = FindModelWater(unsplitHull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    const auto unsplit      = FindWaterFragments(unsplitWater, unsplitHull);

    const std::uint64_t unsplitWork = (BSPBoxPlanes + s_UnsplitFaceAreas) * s_RectangleVertices;
    Require(unsplit.bWithinBudget && unsplit.work == unsplitWork, "the face's clips by the bounds and the areas are work");

    const std::uint64_t chainWork = s_SplitChainNodes * s_SplitNodeOperations * s_RectangleVertices;
    Require(fragments.work == unsplit.work + chainWork, "every node of the chain tests and clips the face, as work");

    std::size_t fragmentVertices = 0;

    for (const auto& fragment : fragments.fragments)
        fragmentVertices += fragment.vertices.size();

    Require(fragments.peakHeldVertices >= fragmentVertices, "the fragments found are held");

    //The budget stops the search where it runs out, to the unit.
    BSPWaterBudget workBudget;
    workBudget.maxWork = fragments.work;
    Require(FindWaterFragments(water, hull, workBudget).bWithinBudget, "the fragments fit a budget of the work they take");

    --workBudget.maxWork;
    const auto overWork = FindWaterFragments(water, hull, workBudget);
    Require(!overWork.bWithinBudget && overWork.fragments.empty(), "more work than the budget yields no fragments");
    Require(FindWaterBodies(water, overWork).empty(), "water whose fragments exceed the budget has no bodies");

    BSPWaterBudget heldBudget;
    heldBudget.maxHeldVertices = fragments.peakHeldVertices;
    Require(FindWaterFragments(water, hull, heldBudget).bWithinBudget, "the fragments fit a budget of the vertices they hold");

    --heldBudget.maxHeldVertices;
    Require(!FindWaterFragments(water, hull, heldBudget).bWithinBudget, "more held vertices than the budget yield no fragments");
}

//The constant chain fixture: water in front of s_ConstantChainNodes nodes of one plane without a normal, whose front
//every point is on. The cell's half-spaces bound no face, so all its work is comparing them.
constexpr std::uint64_t s_ConstantChainNodes = 64;

static void TestFindWaterBodiesComparisonWork()
{
    const std::int32_t waterLeaf = 0;
    const std::int32_t solidLeaf = 1;

    BSPPointHull hull;
    hull.planes = {{{0, 0, 0}, 0.0f, s_PlaneAnyX}};

    for (std::uint64_t i = 0; i < s_ConstantChainNodes; ++i)
    {
        const auto front = i + 1 < s_ConstantChainNodes ? static_cast<std::int32_t>(i + 1) : GetBSPLeafChild(waterLeaf);
        hull.nodes.push_back({0, {front, GetBSPLeafChild(solidLeaf)}});
    }

    hull.leafContents = {BSPContentsWater, BSPContentsSolid};
    hull.headNodes    = {0};

    const auto water     = FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs());
    const auto fragments = FindWaterFragments(water, hull);

    Require(water.cells.size() == 1 && fragments.bWithinBudget && fragments.fragments.empty(), "the water in front of the constant planes has no faces");

    //Telling whether the cell has volume compares every pair of its half-spaces.
    const std::uint64_t pairs = s_ConstantChainNodes * (s_ConstantChainNodes - 1) / 2;
    Require(fragments.work >= pairs, "comparing the cell's half-spaces is work");
}

//The two-split fixture: the root's plane parts two water cells, the one in front of it also in front of frontSplit, and
//the one behind it also behind backSplit; the rest is solid.
static BSPPointHull MakeTwoSplitHull(const BSPRawPlane& root, const BSPRawPlane& frontSplit, const BSPRawPlane& backSplit)
{
    const std::int32_t solidLeaf      = 0;
    const std::int32_t frontWaterLeaf = 1;
    const std::int32_t backWaterLeaf  = 2;

    const BSPPointHull hull = {
        {root, frontSplit, backSplit},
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

//The bodies of the two-split fixture's water within the bounds [mins, maxs].
static std::vector<BSPWaterBody> FindTwoSplitBodies(const BSPPointHull& hull, const Vector3d& mins, const Vector3d& maxs)
{
    const auto water = FindModelWater(hull, s_WorldModel, mins, maxs);
    Require(water.cells.size() == 2, "the two-split fixture has two water cells");

    return FindBodies(water, hull);
}

//The strip fixture: water in front of x = 0 where y >= 0, and water behind it where y < width. The two share the strip
//of x = 0 between y = 0 and y = width, the model's height long.
static std::vector<BSPWaterBody> FindStripBodies(double width)
{
    const auto hull = MakeTwoSplitHull({{1, 0, 0}, 0.0f, s_PlaneX}, {{0, 1, 0}, 0.0f, s_PlaneY}, {{0, 1, 0}, static_cast<float>(width), s_PlaneY});

    return FindTwoSplitBodies(hull, MakeModelMins(), MakeModelMaxs());
}

static void TestFindWaterBodiesStripWidth()
{
    //A strip narrower than the tolerance is no boundary, however long: its area alone does not join the cells.
    Require(FindStripBodies(BSPWaterLengthEpsilon / 2.0).size() == 2, "water cells sharing a strip narrower than the tolerance are two bodies");
    Require(FindStripBodies(BSPWaterLengthEpsilon * 2.0).size() == 1, "water cells sharing a strip wider than the tolerance are one body");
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

//The bodies of the near-parallel fixture whose bounds reach up to maxY.
static std::vector<BSPWaterBody> FindNearParallelBodies(double maxY)
{
    const auto hull = MakeTwoSplitHull({{1, 0, 0}, s_NearParallelX, s_PlaneX}, {{0, 1, 0}, 0.0f, s_PlaneY}, {{1, s_NearParallelSlope, 0}, s_NearParallelX, s_PlaneAnyX});

    const Vector3d mins{s_NearParallelX - s_ModelExtent, -s_ModelExtent, -s_ModelExtent};
    const Vector3d maxs{s_NearParallelX + s_ModelExtent, maxY, s_ModelExtent};

    return FindTwoSplitBodies(hull, mins, maxs);
}

static void TestFindWaterBodiesNearParallel()
{
    //Where the wedge widens past the tolerance, the cells meet only along the edge, and the strip that cancellation in
    //clipping by the nearly parallel plane may leave along it is narrower than the tolerance.
    Require(FindNearParallelBodies(s_NearParallelWideMaxY).size() == 2, "water cells meeting along an edge between nearly parallel planes are two bodies");

    //A wedge narrower than the tolerance over the whole face is no gap: the front cell's face lies on the nearly
    //parallel plane within the tolerance, so it crosses to the back cell, as a face on a repeated plane does.
    Require(FindNearParallelBodies(s_NearParallelNarrowMaxY).size() == 1, "water cells apart by less than the tolerance across a face are one body");
}

//The exact plane fixture: the root's plane x = s_ExactX parts water in front of it where y >= 0 from water behind the
//plane s_ExactNormalX * x + s_ExactNormalY * y = s_ExactDist, which passes through the root's exactly along y = 0 at an
//angle of 1.05e-8, so the wedge between the cells widens to 1.4e-3 at the bounds' ends, s_ExactMaxY away. Rounding that
//plane to a unit normal moves it by the rounding of its distance, about 1e-11 here, which the angle turns into a strip
//1.4e-3 wide along the edge; evaluating its stored coefficients keeps the edge where it is.
constexpr float  s_ExactX       = 98304.0f;
constexpr float  s_ExactNormalX = 0.9999644756317139f;
constexpr float  s_ExactNormalY = 0.0000000105f;
constexpr float  s_ExactDist    = 98300.5078125f;
constexpr double s_ExactMaxY    = 131072.0;

static_assert(static_cast<double>(s_ExactNormalX) * s_ExactX == s_ExactDist, "the exact plane passes through the root's at y = 0");

static void TestFindWaterBodiesExactPlane()
{
    const auto hull = MakeTwoSplitHull({{1, 0, 0}, s_ExactX, s_PlaneX}, {{0, 1, 0}, 0.0f, s_PlaneY}, {{s_ExactNormalX, s_ExactNormalY, 0}, s_ExactDist, s_PlaneAnyX});

    const Vector3d mins{s_ExactX - s_ModelExtent, -s_ExactMaxY, -s_ModelExtent};
    const Vector3d maxs{s_ExactX + s_ModelExtent, s_ExactMaxY, s_ModelExtent};

    Require(FindTwoSplitBodies(hull, mins, maxs).size() == 2, "water cells meeting along an edge of a plane at a tiny angle are two bodies");
}

//The combined gap fixture: water in front of x = 0, and water behind the plane x + s_GapSlope * y = -s_GapOffset behind
//it, the rest solid, in bounds s_GapExtent across in x and z. Over the bounds, the second plane's normal differs from
//the first's by less than the tolerance, and so does its distance at the center, but together they part the cells by
//more: the wedge between them widens from 4e-6 to 1.8e-3.
constexpr float  s_GapSlope  = 0.000014f;
constexpr float  s_GapOffset = 0.0009f;
constexpr double s_GapExtent = 8.0;

static void TestFindWaterBodiesCombinedGap()
{
    const std::int32_t frontWaterLeaf = 0;
    const std::int32_t solidLeaf      = 1;
    const std::int32_t backWaterLeaf  = 2;

    const BSPPointHull hull = {
        {
            {{1, 0, 0}, 0.0f, s_PlaneX},
            {{1, s_GapSlope, 0}, -s_GapOffset, s_PlaneAnyX},
        },
        {
            {0, {GetBSPLeafChild(frontWaterLeaf), 1}},
            {1, {GetBSPLeafChild(solidLeaf), GetBSPLeafChild(backWaterLeaf)}},
        },
        {BSPContentsWater, BSPContentsSolid, BSPContentsWater},
        {0},
    };

    const Vector3d mins{-s_GapExtent, -s_ModelExtent, -s_GapExtent};
    const Vector3d maxs{s_GapExtent, s_ModelExtent, s_GapExtent};

    const auto water = FindModelWater(hull, s_WorldModel, mins, maxs);

    Require(water.cells.size() == 2 && FindBodies(water, hull).size() == 2, "water cells parted by a wedge wider than the tolerance are two bodies");
}

int main()
{
    TestFindBrushWaterEntities();
    TestBrushWaterSkinKey();
    TestBrushWaterMoves();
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
    TestFindWaterBodiesComparisonWork();
    TestFindWaterBodiesStripWidth();
    TestFindWaterBodiesNearParallel();
    TestFindWaterBodiesExactPlane();
    TestFindWaterBodiesCombinedGap();

    std::cout << "UtilGoldSrcAssetConverter water body tests passed\n";

    return EXIT_SUCCESS;
}
