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
constexpr std::uint32_t s_FirstBody  = 0;
constexpr std::uint32_t s_SecondBody = 1;

//The first and second groups, as RelateWaterBodies numbers them.
constexpr std::uint32_t s_FirstGroup  = 0;
constexpr std::uint32_t s_SecondGroup = 1;

//A brush entity's model of one body of water, its leaf s_BrushLeaf, with the result and neighbors; an Exposed body's
//Liquid faces stay on the boundary.
static BSPPlacedWaterBodies MakeBrush(std::uint32_t entity, BSPWaterMeshResult result, std::vector<BSPWaterNeighbor> neighbors)
{
    BSPPlacedWaterBodies model;
    model.entity     = entity;
    model.leafBodies = {{s_BrushLeaf, {s_FirstBody}}};
    model.bodies     = {{result, result == BSPWaterMeshResult::Exposed, BSPContentsWater, std::move(neighbors)}};

    return model;
}

//The world's model of two bodies of water, each of one leaf, Closed, without neighbors.
static BSPPlacedWaterBodies MakeWorld()
{
    BSPPlacedWaterBodies model;
    model.entity     = s_WorldEntity;
    model.leafBodies = {{s_WorldFirstLeaf, {s_FirstBody}}, {s_WorldSecondLeaf, {s_SecondBody}}};
    model.bodies     = {{BSPWaterMeshResult::Closed, false, BSPContentsWater, {}}, {BSPWaterMeshResult::Closed, false, BSPContentsWater, {}}};

    return model;
}

//The neighbor that is a brush entity's one body.
static BSPWaterNeighbor MakeBrushNeighbor(std::uint32_t entity)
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
    const auto closed = RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {MakeBrushNeighbor(s_SecondBrush)}), MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {MakeBrushNeighbor(s_FirstBrush)})});
    Require(AreAllInOneGroup(closed, true), "two closed neighbors are volumes together");

    const auto exposed = RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {MakeBrushNeighbor(s_SecondBrush)}), MakeBrush(s_SecondBrush, BSPWaterMeshResult::Exposed, {})});
    Require(AreAllInOneGroup(exposed, true), "an exposed body beside a closed one is a volume with it, named by it alone");
}

//A group is none when one body cannot be a volume:
//- both of two Exposed neighbors, neither pushed into the other;
//- both of two neighbors whose Liquid faces stay, though their solid moved;
//- a moving body's neighbor;
//- an unmatched body's neighbor;
//- a body whose neighbor holds another liquid.
//A lone Exposed body is none.
static void TestBodiesThatCannotBe()
{
    const auto bothExposed = RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Exposed, {MakeBrushNeighbor(s_SecondBrush)}), MakeBrush(s_SecondBrush, BSPWaterMeshResult::Exposed, {}), MakeBrush(s_ThirdBrush, BSPWaterMeshResult::Closed, {MakeBrushNeighbor(s_SecondBrush)})});
    Require(AreAllInOneGroup(bothExposed, false), "two exposed neighbors keep their group from being volumes");

    auto staying                        = MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {});
    staying.bodies.front().bLiquidStays = true;
    Require(AreAllInOneGroup(RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Exposed, {MakeBrushNeighbor(s_SecondBrush)}), staying}), false), "two neighbors whose liquid faces both stay keep their group from being volumes");
    Require(AreAllInOneGroup(RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {MakeBrushNeighbor(s_SecondBrush)}), staying}), true), "a neighbor's liquid faces may stay where the body's moved over them");

    auto moving   = MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {});
    moving.bMoves = true;
    Require(AreAllInOneGroup(RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {MakeBrushNeighbor(s_SecondBrush)}), moving}), false), "a moving neighbor keeps its group from being volumes");

    Require(AreAllInOneGroup(RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {MakeBrushNeighbor(s_SecondBrush)}), MakeBrush(s_SecondBrush, BSPWaterMeshResult::Unmatched, {})}), false), "an unmatched neighbor keeps its group from being volumes");

    auto lava                  = MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {});
    lava.bodies.front().liquid = BSPContentsLava;
    Require(AreAllInOneGroup(RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {MakeBrushNeighbor(s_SecondBrush)}), lava}), false), "a neighbor of another liquid keeps its group from being volumes");

    Require(!RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Exposed, {})}).front().front().bVolume, "a lone exposed body is no volume");
    Require(RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {})}).front().front().bVolume, "a lone closed body is a volume");
}

//A neighbor that names no one body keeps its body from being a volume: an entity no model is placed by, a leaf no body
//holds, or a leaf two bodies hold, both of which it joins, so neither is a volume apart from it.
static void TestUnknownNeighbors()
{
    Require(!RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {MakeBrushNeighbor(s_UnplacedEntity)})}).front().front().bVolume, "a neighbor of an unplaced entity keeps the body from being a volume");

    const BSPWaterNeighbor emptyLeaf{s_SecondBrush, s_EmptyLeaf};
    Require(!RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {emptyLeaf}), MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {})}).front().front().bVolume, "a neighbor leaf no body holds keeps the body from being a volume");

    //A leaf mapped to no body, or to the first body past the model's one.
    constexpr std::uint32_t s_MissingBody = s_SecondBody;

    for (const auto& leafBodies : {std::vector<std::uint32_t>{}, std::vector<std::uint32_t>{s_MissingBody}})
    {
        auto other                    = MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {});
        other.leafBodies[s_BrushLeaf] = leafBodies;
        Require(!RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {MakeBrushNeighbor(s_SecondBrush)}), other}).front().front().bVolume, "a neighbor leaf of no body the model has keeps the body from being a volume");
    }

    auto ambiguous = MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {});
    ambiguous.bodies.push_back(ambiguous.bodies.front());
    ambiguous.leafBodies[s_BrushLeaf] = {s_FirstBody, s_SecondBody};

    const auto relations = RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {MakeBrushNeighbor(s_SecondBrush)}), ambiguous});
    const auto group     = relations.front().front().group;

    for (const auto& models : relations)
    {
        for (const auto& body : models)
            Require(!body.bVolume && body.group == group, "a neighbor leaf of two bodies joins both, none of them volumes");
    }
}

//The block of the first body of the first model, related with the others.
static BSPWaterVolumeBlock GetFirstBlock(const std::vector<BSPPlacedWaterBodies>& models)
{
    return RelateWaterBodies(models).front().front().block;
}

//Each body tells the first reason it cannot be a volume itself: the caller's before the model moving, the model moving
//before the mesh, the mesh before the neighbors, and the neighbors in their order; a body that could be one tells
//none, whether its group is a volume or not.
static void TestBlocks()
{
    auto given                 = MakeBrush(s_FirstBrush, BSPWaterMeshResult::Unmatched, {});
    given.bMoves               = true;
    given.bodies.front().block = BSPWaterVolumeBlock::SharedModel;
    const auto givenRelation   = RelateWaterBodies({given}).front().front();
    Require(givenRelation.block == BSPWaterVolumeBlock::SharedModel && !givenRelation.bVolume, "the caller's reason comes first, and keeps the body from being a volume");

    auto closedGiven                 = MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {});
    closedGiven.bodies.front().block = BSPWaterVolumeBlock::RotatedEntity;
    Require(!RelateWaterBodies({closedGiven}).front().front().bVolume, "a closed body the caller gives a reason against is no volume");

    auto moving   = MakeBrush(s_FirstBrush, BSPWaterMeshResult::Unmatched, {});
    moving.bMoves = true;
    Require(GetFirstBlock({moving}) == BSPWaterVolumeBlock::Moves, "a moving model's body tells it moves before its mesh");
    Require(GetFirstBlock({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Unmatched, {MakeBrushNeighbor(s_UnplacedEntity)})}) == BSPWaterVolumeBlock::NotClosed, "an unmatched body tells it is not closed before its neighbors");

    auto lava                  = MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {});
    lava.bodies.front().liquid = BSPContentsLava;
    Require(GetFirstBlock({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {MakeBrushNeighbor(s_UnplacedEntity), MakeBrushNeighbor(s_SecondBrush)}), lava}) == BSPWaterVolumeBlock::UnknownNeighbor, "a neighbor of an unplaced entity is unknown, and comes before a later neighbor");
    Require(GetFirstBlock({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {MakeBrushNeighbor(s_SecondBrush)}), lava}) == BSPWaterVolumeBlock::OtherLiquid, "a neighbor of another liquid tells so");

    auto ambiguous = MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {});
    ambiguous.bodies.push_back(ambiguous.bodies.front());
    ambiguous.leafBodies[s_BrushLeaf] = {s_FirstBody, s_SecondBody};
    Require(GetFirstBlock({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {MakeBrushNeighbor(s_SecondBrush)}), ambiguous}) == BSPWaterVolumeBlock::AmbiguousNeighbor, "a neighbor leaf of two bodies is ambiguous");

    auto staying                        = MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {});
    staying.bodies.front().bLiquidStays = true;
    Require(GetFirstBlock({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Exposed, {MakeBrushNeighbor(s_SecondBrush)}), staying}) == BSPWaterVolumeBlock::BothStay, "liquid faces staying on both sides tell so");

    const auto bothExposed = RelateWaterBodies({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Exposed, {})}).front().front();
    Require(bothExposed.block == BSPWaterVolumeBlock::None && !bothExposed.bVolume, "a lone exposed body could be a volume itself, though its group is none");
    Require(GetFirstBlock({MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {MakeBrushNeighbor(s_SecondBrush)}), MakeBrush(s_SecondBrush, BSPWaterMeshResult::Unmatched, {})}) == BSPWaterVolumeBlock::None, "a closed body tells no reason of its unmatched neighbor's");
}

//A chain whose far end cannot be a volume takes the chain with it, while a body apart stays one, in a group of its own;
//groups number in the order of the models and bodies.
static void TestChains()
{
    auto world                        = MakeWorld();
    world.bodies[s_SecondBody].result = BSPWaterMeshResult::Unmatched;
    const BSPWaterNeighbor onWorld    = {s_WorldEntity, s_WorldSecondLeaf};

    const auto relations = RelateWaterBodies({world, MakeBrush(s_FirstBrush, BSPWaterMeshResult::Closed, {onWorld, MakeBrushNeighbor(s_SecondBrush)}), MakeBrush(s_SecondBrush, BSPWaterMeshResult::Closed, {})});

    const auto& apart = relations.front()[s_FirstBody];
    Require(apart.bVolume && apart.group == s_FirstGroup, "the world's body apart from the chain is a volume, the first group");

    const auto& end = relations.front()[s_SecondBody];
    Require(!end.bVolume && end.group == s_SecondGroup, "the chain's unmatched end is none, the second group");

    //The brush entities' models follow the world's.
    constexpr std::size_t s_FirstBrushModel = 1;

    for (std::size_t model = s_FirstBrushModel; model < relations.size(); ++model)
        Require(!relations[model].front().bVolume && relations[model].front().group == end.group, "the chain's other bodies are none with it, in its group");
}

//The leaves of a model's water map to the bodies whose cells they are, each once; a leaf two bodies' cells name maps to
//both.
static void TestLeafBodies()
{
    constexpr std::uint32_t s_SharedLeaf = 5;

    //The cells' leaves: the first body has the first three cells, the second body the others.
    const std::vector<std::uint32_t> leaves           = {s_WorldFirstLeaf, s_SharedLeaf, s_WorldFirstLeaf, s_WorldSecondLeaf, s_SharedLeaf};
    constexpr std::uint32_t          s_SecondBodyCell = 3;

    BSPModelWater             water;
    std::vector<BSPWaterBody> bodies(s_SecondBody + 1);

    for (std::uint32_t cell = 0; cell < leaves.size(); ++cell)
    {
        BSPWaterCell waterCell;
        waterCell.leaf = leaves[cell];
        water.cells.push_back(waterCell);

        bodies[cell < s_SecondBodyCell ? s_FirstBody : s_SecondBody].cells.push_back(cell);
    }

    const auto                       leafBodies = MapWaterLeavesToBodies(water, bodies);
    const std::vector<std::uint32_t> firstBody{s_FirstBody};
    const std::vector<std::uint32_t> secondBody{s_SecondBody};
    const std::vector<std::uint32_t> bothBodies{s_FirstBody, s_SecondBody};
    Require(leafBodies.at(s_WorldFirstLeaf) == firstBody && leafBodies.at(s_WorldSecondLeaf) == secondBody, "each leaf maps to its cells' body, once");
    Require(leafBodies.at(s_SharedLeaf) == bothBodies, "a leaf two bodies name maps to both");
}

int main()
{
    TestClosedNeighbors();
    TestBodiesThatCannotBe();
    TestUnknownNeighbors();
    TestBlocks();
    TestChains();
    TestLeafBodies();

    std::cout << "UtilGoldSrcAssetConverter water relations tests passed\n";

    return EXIT_SUCCESS;
}
