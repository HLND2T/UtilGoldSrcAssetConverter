#if !defined(BSP_WATER_RELATIONS_H)
#    define BSP_WATER_RELATIONS_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPWaterBodies.h"
#    include "BSPWaterMesh.h"
#    include "BSPWaterShell.h"
#    include "BSPWaterVolume.h"

#    include <cstdint>
#    include <unordered_map>
#    include <vector>

//Which water bodies the map's volumes may be: a body whose Liquid faces meet another body's water shares a boundary
//with it, or overlaps it, and a ray crossing from one to the other must find water on both sides, so the bodies so
//joined are volumes together or not at all.
namespace GoldSrcAssetConverter
{
//The bodies of each leaf of a model's water: the leaves of the cells of each body, the bodies in order, unique. A leaf
//has more than one where the bodies' cells share it: brush entities' trees may share one solid leaf.
BSPWaterLeafBodies MapWaterLeavesToBodies(const BSPModelWater& water, const std::vector<BSPWaterBody>& bodies);

//Why a body cannot be a volume, or why its group is not one. The first values are what the caller of
//RelateWaterBodies already knows of a body (BSPPlacedWaterBody::block), the next what RelateWaterBodies finds, and the
//last what a builder of volumes finds of a whole group afterwards.
enum class BSPWaterVolumeBlock : std::uint8_t
{
    None,
    RotatedEntity,     //its entity rotates its model: the generator places no rotated water
    SharedModel,       //more than one entity shows its model, which has one mesh for all of them
    OutOfBudget,       //finding its model's water took more than the budget
    MixedLiquid,       //its shell meets water of another liquid (BSPWaterBodyShell::bMixedLiquid)
    Moves,             //its model may move
    NotClosed,         //its mesh is neither Closed nor Exposed
    UnknownNeighbor,   //a neighbor is an entity no model is placed by, or a leaf no body holds
    AmbiguousNeighbor, //a neighbor is a leaf more than one body holds
    OtherLiquid,       //a neighbor holds another liquid
    BothStay,          //a Liquid triangle of it and one of a neighbor both stay on the boundary
    NoPushedBody,      //its group has Exposed bodies only: closed, but none could be pushed behind what hides it
    SeveralMaterials,  //its group's water surfaces are drawn with more than one material
    NoSurface,         //its group has no water surface to take a material from
    LostSurface,       //welding its mesh left a turbulent face facing out of it without triangles
    OpaqueLiquid       //its group holds lava, or its water surfaces are drawn opaque: there is nothing to see into
};

//A body of a model as the map places it: its mesh's result and whether a Liquid triangle of it stays on the boundary
//(BSPWaterBodyMesh::bLiquidStays) after PushWaterBodyMeshes, its liquid (BSPWaterBody::contents), its neighbors: those
//its placement found (BSPPlacedWaterShells::neighbors) and the water that hides its pushed mesh
//(BSPWaterBodyMesh::hidingWater), in any order, repeated or not, and why the caller knows it cannot be a volume, None
//when it knows no reason.
struct BSPPlacedWaterBody
{
    BSPWaterMeshResult            result{};
    bool                          bLiquidStays{};
    std::int32_t                  liquid{};
    std::vector<BSPWaterNeighbor> neighbors{};
    BSPWaterVolumeBlock           block{};
};

//A model's water bodies as the map places them: the entity placing the model (0 for the world), whether it may move
//(BSPBrushWaterEntity::bMoves), the bodies of each leaf of its water (MapWaterLeavesToBodies), and its bodies.
struct BSPPlacedWaterBodies
{
    std::uint32_t                   entity{};
    bool                            bMoves{};
    BSPWaterLeafBodies              leafBodies{};
    std::vector<BSPPlacedWaterBody> bodies{};
};

//What a body is in the map's volumes: whether it is one, the group of bodies its neighbors join it to, numbered from 0
//in the order of the models and bodies of the first body of each, and why the body itself cannot be one (the first
//reason found), None when it could: a body that could is no volume when another of its group cannot be.
struct BSPWaterBodyRelation
{
    bool                bVolume{};
    std::uint32_t       group{};
    BSPWaterVolumeBlock block{};
};

//Joins the bodies of the map's models into groups through their neighbors (a neighbor joins both ways), and decides
//which groups are volumes. A group is no volume when one of its bodies cannot be:
//- its caller gives a reason (BSPPlacedWaterBody::block);
//- its model may move, and its shell would leave what hides it, or its neighbors' shells would lie against air;
//- its mesh is neither Closed nor Exposed: it is not closed;
//- a neighbor is an entity none of models places, or a leaf no body of that model holds or more than one does: the
//  body joins each of those, so they are no volumes with it, whichever its water meets;
//- a neighbor holds another liquid: the shells overlap where a ray would cross between liquids, which the generator
//  does not support;
//- a Liquid triangle of it and one of a neighbor both stay on the boundary: neither may have moved over the other, and
//  their shells may meet face to face, where a ray may leave one before it enters the other.
//Otherwise a group with a Closed body is a volume, its Exposed bodies as welded, the shell on their walls; a group of
//Exposed bodies only is no volume. relations[i][j] is for models[i].bodies[j].
std::vector<std::vector<BSPWaterBodyRelation>> RelateWaterBodies(const std::vector<BSPPlacedWaterBodies>& models);
} // namespace GoldSrcAssetConverter

#endif
