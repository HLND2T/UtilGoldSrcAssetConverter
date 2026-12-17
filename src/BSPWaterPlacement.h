#if !defined(BSP_WATER_PLACEMENT_H)
#    define BSP_WATER_PLACEMENT_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPWaterBodies.h"
#    include "BSPWaterShell.h"
#    include "BSPWaterVolume.h"
#    include "Vector3d.h"

#    include <cstddef>
#    include <cstdint>
#    include <vector>

//The shells of a model's water bodies as the map places them: an air face in one model's tree may lie in another
//model's solid or water, which the air face's own tree does not know. A brush entity's water borders the air on every
//side of its brushes, though the world's walls bury some of them and other brush entities' water abuts others, where
//maps put no water surface.
namespace GoldSrcAssetConverter
{
//Where a model's water is in the map: the entity that places it (an index into the entity lump, 0 for the world), the
//model, its bounds in its own coordinates, the offset of its coordinates in the world's (a brush entity's origin, zero
//for the world) and its liquid (a brush entity's skin contents; the world's water has the contents of its leaves).
//Several entities may place the same model. A brush entity the engine draws rotated cannot be placed by an offset.
struct BSPWaterPlacement
{
    std::uint32_t entity{};
    std::uint32_t model{};
    Vector3d      origin{};
    Vector3d      mins{};
    Vector3d      maxs{};
    std::int32_t  contents{};
};

//The kind of a boundary face against contents a model puts outside it, as PlaceWaterBodyShells classifies them.
inline BSPWaterFaceKind ClassifyPlacedContents(std::int32_t contents)
{
    if (contents == BSPContentsEmpty)
        return BSPWaterFaceKind::Air;

    if (IsLiquidContents(contents))
        return BSPWaterFaceKind::Liquid;

    if (contents == BSPContentsSky)
        return BSPWaterFaceKind::Sky;

    return BSPWaterFaceKind::Solid;
}

//The shells of a model's bodies as the map places them, the leaves their Liquid pieces lie in, and what placing them
//took: the work, and the most vertices held at once, as BSPWaterBudget counts them. bWithinBudget is false, and shells
//and neighbors empty, when placing them takes more of either than the budget allows; the shells as FindWaterBodyShells
//found them then stand, every air face to be covered.
struct BSPPlacedWaterShells
{
    bool                                       bWithinBudget{};
    std::vector<BSPWaterBodyShell>             shells{};    //shells[i] for bodies[i]
    std::vector<std::vector<BSPWaterNeighbor>> neighbors{}; //neighbors[i] for bodies[i], by entity then leaf, unique
    std::uint64_t                              work{};
    std::size_t                                peakHeldVertices{};
};

//Places the shells of a model's bodies in the map: pushes each air face, offset into the other model's coordinates,
//down the tree of the world (unless the model is the world) and then of each other brush entity's water whose bounds
//it reaches, clipped to those bounds, as long as some of it is still in the air, and classifies each piece by what
//that model puts outside it:
//- Empty: the piece stays air, to be checked against the next model.
//- Liquid: a Liquid face, which needs no surface, and the leaf a neighbor of the body. Another liquid than the body's
//  also sets bMixedLiquid, as within a model. A brush entity's non-empty leaves are its skin's liquid, whatever their
//  compiled contents (GetPlacedLeafContents).
//- Sky: a Sky face; any other contents: a Solid face.
//A face whose pieces are all of one kind keeps its polygon whole; the pieces of the others replace it. Pieces without
//area (HasPolygonArea) are dropped. A piece that lies on a node's plane (IsPolygonOnPlane) goes to the side its outward
//normal points to, where what is outside it is: a brush's side against the face of a wall is in the wall. A piece on a
//side of a brush entity's bounds is likewise within them when its outward normal points into them. The faces of other
//kinds are kept as they are. A model whose tree cannot be used places nothing in the others.
//The work counts as FindWaterFragments counts it, clipping to a side of the bounds as a node, and comparing a face's
//bounds with a model's costs one; the held vertices are the pieces on their way down and the air faces placed. shells
//must be FindWaterBodyShells of bodies, of the water of placement's model in hull, and brushWater the placements of the
//map's brush entity water, which may include placement's own entity; another entity of the same model is placed against
//like any other.
BSPPlacedWaterShells PlaceWaterBodyShells(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPWaterBody>& bodies, const BSPPointHull& hull, const BSPWaterPlacement& placement, const std::vector<BSPWaterPlacement>& brushWater, const BSPWaterBudget& budget = {});
} // namespace GoldSrcAssetConverter

#endif
