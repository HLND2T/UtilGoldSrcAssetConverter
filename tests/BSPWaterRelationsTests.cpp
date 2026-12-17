//Tests of relating the map's water bodies: which bodies their Liquid faces join into groups, and which groups are
//volumes.
#include "BSPWaterRelations.h"

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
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

//The entities placing the fixtures' models: the world, and brush entities numbered from 1.
constexpr std::uint32_t s_WorldEntity = 0;
constexpr std::uint32_t s_FirstBrush  = 1;
constexpr std::uint32_t s_SecondBrush = 2;
constexpr std::uint32_t s_ThirdBrush  = 3;

//An entity no model of the fixtures is placed by.
constexpr std::uint32_t s_UnplacedEntity = 9;

//The leaf of a brush entity's one body, and the leaves of the world's two bodies.
constexpr std::uint32_t s_BrushLeaf       = 0;
constexpr std::uint32_t s_WorldFirstLeaf  = 4;
constexpr std::uint32_t s_WorldSecondLeaf = 7;

//A leaf no body of a model holds.
constexpr std::uint32_t s_EmptyLeaf = 2;

//The first and second body of a model.
constexpr std::size_t s_FirstBody  = 0;
constexpr std::size_t s_SecondBody = 1;

//A brush entity's model of one body of water, its leaf s_BrushLeaf, with the result and neighbors; an Exposed body's
//Liquid faces stay on the boundary.
static BSPPlacedWaterBodies MakeBrush(std::uint32_t entity, BSPWaterMeshResult result, std::vector<BSPWaterNeighbor> neighbors)
{
    BSPPlacedWaterBodies model;
    model.entity     = entity;
    model.leafBodies = {{s_BrushLeaf, 0}};
    model.bodies     = {{result, result == BSPWaterMeshResult::Exposed, BSPContentsWater, std::move(neighbors)}};

    return model;
}

//The world's model of two bodies of water, each of one leaf, Closed, without neighbors.
static BSPPlacedWaterBodies MakeWorld()
{
    BSPPlacedWaterBodies model;
    model.entity     = s_WorldEntity;
    model.leafBodies = {{s_WorldFirstLeaf, 0}, {s_WorldSecondLeaf, 1}};
    model.bodies     = {{BSPWaterMeshResult::Closed, false, BSPContentsWater, {}}, {BSPWaterMeshResult::Closed, false, BSPContentsWater, {}}};

    return model;
}

//The neighbor that is a brush entity's one body.
static BSPWaterNeighbor BrushNeighbor(std::uint32_t entity)
{
    return {entity, s_BrushLeaf};
}

//Whether the brush entities' one bodies, the models given, are all volumes or all not, in one group.
static bool AreAllInOneGroup(const std::vector<std::vector<BSPWaterBodyRelation>>& relations, bool bVolume)
{
    for (const auto& model : relations)
    {
        const auto& body = model.front();

        if (body.bVolume != bVolume || body.group != relations.front().front().group)
            return false;
    }

    return true;
}

//Two Closed bodies that share a boundary are volumes in one group; so are a Closed body and an Exposed one, the Exposed
//one as welded; and a body naming the other joins both, though the other does not name it.
static void TestClosedNeighbors()
{
    const auto closed = RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {BrushNeighbor(s_SecondBrush)}), MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {BrushNeighbor(s_FirstBrush)})});
    Require(AreAllInOneGroup(closed, true), "two closed neighbors are volumes together");

    const auto exposed = RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {BrushNeighbor(s_SecondBrush)}), MakeBrush(s_SecondBrush, BSPWaterMeshResult::Exposed, {})});
    Require(AreAllInOneGroup(exposed, true), "an exposed body beside a closed one is a volume with it, named by it alone");
}

//A group is none when one body cannot be a volume: both of two Exposed neighbors (neither pushed into the other) or of
//two whose Liquid faces both stay, though their solid moved, a moving one's neighbor, an unmatched one's neighbor, one whose neighbor holds another liquid; and a lone Exposed body
//is none.
static void TestBodiesThatCannotBe()
{
    const auto bothExposed = RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Exposed, {BrushNeighbor(s_SecondBrush)}), MakeBrush(s_SecondBrush, BSPWaterMeshResult::Exposed, {}), MakeBrush(s_ThirdBrush, BSPWaterMeshResult::Closed, {BrushNeighbor(s_SecondBrush)})});
    Require(AreAllInOneGroup(bothExposed, false), "two exposed neighbors keep their group from being volumes");

    auto staying                        = MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {});
    staying.bodies.front().bLiquidStays = true;
    Require(AreAllInOneGroup(RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Exposed, {BrushNeighbor(s_SecondBrush)}), staying}), false), "two neighbors whose liquid faces both stay keep their group from being volumes");
    Require(AreAllInOneGroup(RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {BrushNeighbor(s_SecondBrush)}), staying}), true), "a neighbor's liquid faces may stay where the body's moved over them");

    auto moving   = MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {});
    moving.bMoves = true;
    Require(AreAllInOneGroup(RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {BrushNeighbor(s_SecondBrush)}), moving}), false), "a moving neighbor keeps its group from being volumes");

    Require(AreAllInOneGroup(RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {BrushNeighbor(s_SecondBrush)}), MakeBrush(s_SecondBrush, BSPWaterMeshResult::Unmatched, {})}), false), "an unmatched neighbor keeps its group from being volumes");

    auto lava                  = MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {});
    lava.bodies.front().liquid = BSPContentsLava;
    Require(AreAllInOneGroup(RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {BrushNeighbor(s_SecondBrush)}), lava}), false), "a neighbor of another liquid keeps its group from being volumes");

    Require(!RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Exposed, {})}).front().front().bVolume, "a lone exposed body is no volume");
    Require(RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {})}).front().front().bVolume, "a lone closed body is a volume");
}

//A neighbor that names no body keeps its body from being a volume: an entity no model is placed by, a leaf no body
//holds, or a leaf two bodies hold.
static void TestUnknownNeighbors()
{
    Require(!RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {BrushNeighbor(s_UnplacedEntity)})}).front().front().bVolume, "a neighbor of an unplaced entity keeps the body from being a volume");

    const BSPWaterNeighbor emptyLeaf{s_SecondBrush, s_EmptyLeaf};
    Require(!RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {emptyLeaf}), MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {})}).front().front().bVolume, "a neighbor leaf no body holds keeps the body from being a volume");

    auto ambiguous                    = MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {});
    ambiguous.leafBodies[s_BrushLeaf] = BSPUnknownWaterBody;
    Require(!RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {BrushNeighbor(s_SecondBrush)}), ambiguous}).front().front().bVolume, "a neighbor leaf of two bodies keeps the body from being a volume");
}

//A chain whose far end cannot be a volume takes the chain with it, while a body apart stays one, in a group of its own;
//groups number in the order of the models and bodies.
static void TestChains()
{
    auto world                        = MakeWorld();
    world.bodies[s_SecondBody].result = BSPWaterMeshResult::Unmatched;
    const BSPWaterNeighbor onWorld    = {s_WorldEntity, s_WorldSecondLeaf};

    const auto relations = RelateWaterBodies({world, MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {onWorld, BrushNeighbor(s_SecondBrush)}), MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {})});

    const auto& apart = relations.front()[s_FirstBody];
    Require(apart.bVolume && apart.group == 0, "the world's body apart from the chain is a volume, the first group");

    const auto& end = relations.front()[s_SecondBody];
    Require(!end.bVolume && end.group == 1, "the chain's unmatched end is none, the second group");

    for (std::size_t model = 1; model < relations.size(); ++model)
        Require(!relations[model].front().bVolume && relations[model].front().group == end.group, "the chain's other bodies are none with it, in its group");
}

//The leaves of a model's water map to the bodies whose cells they are; a leaf two bodies' cells name maps to none.
static void TestLeafBodies()
{
    constexpr std::uint32_t s_SharedLeaf = 5;

    //The cells' leaves: the first body has the first two cells, the second body the others.
    const std::vector<std::uint32_t> leaves           = {s_WorldFirstLeaf, s_SharedLeaf, s_WorldSecondLeaf, s_SharedLeaf};
    constexpr std::uint32_t          s_SecondBodyCell = 2;

    BSPModelWater             water;
    std::vector<BSPWaterBody> bodies(s_SecondBody + 1);

    for (std::uint32_t cell = 0; cell < leaves.size(); ++cell)
    {
        BSPWaterCell waterCell;
        waterCell.leaf = leaves[cell];
        water.cells.push_back(waterCell);

        bodies[cell < s_SecondBodyCell ? s_FirstBody : s_SecondBody].cells.push_back(cell);
    }

    const auto leafBodies = MapWaterLeavesToBodies(water, bodies);
    Require(leafBodies.at(s_WorldFirstLeaf) == s_FirstBody && leafBodies.at(s_WorldSecondLeaf) == s_SecondBody, "each leaf maps to its cell's body");
    Require(leafBodies.at(s_SharedLeaf) == BSPUnknownWaterBody, "a leaf two bodies name maps to none");
}

int main()
{
    TestClosedNeighbors();
    TestBodiesThatCannotBe();
    TestUnknownNeighbors();
    TestChains();
    TestLeafBodies();

    std::cout << "UtilGoldSrcAssetConverter water relations tests passed\n";

    return EXIT_SUCCESS;
}
