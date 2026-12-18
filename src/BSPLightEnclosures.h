#if !defined(BSP_LIGHT_ENCLOSURES_H)
#    define BSP_LIGHT_ENCLOSURES_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPPointHull.h"
#    include "CoordinateConverter.h"
#    include "Vector3d.h"

#    include <cstdint>
#    include <vector>

//Point lights inside brush entities (#2495). GoldSrc's light compilers only let the world (model 0) shadow a light, so
//a map may put a light entity inside the brush that draws its lamp, as de_dust2 puts its lamps inside func_illusionary
//boxes. A path tracer traces the light's shadow rays through every model and finds the lamp in the way of all of them;
//the converter finds such brush entities, and the asset marks them as not shadowing lights.
namespace GoldSrcAssetConverter
{
//A point light: its entity and its origin, in the map's coordinates.
struct BSPLightOrigin
{
    std::uint32_t entity{};
    Vector3d      origin{};
};

//A brush entity whose model may hold lights: its entity, its model and the transform its node places the model by,
//its origin and its rotation (the identity for an entity not drawn rotated).
struct BSPLightEnclosureCandidate
{
    std::uint32_t entity{};
    std::uint32_t model{};
    Vector3d      origin{};
    Quaternion    rotation{};
};

//A candidate that holds lights: its entity, its model and the entities of the lights, in the order of the lights.
struct BSPLightEnclosure
{
    std::uint32_t              entity{};
    std::uint32_t              model{};
    std::vector<std::uint32_t> lights{};
};

//The candidates whose model has the origin of a light in solid: the origin taken into the model's coordinates by the
//inverse of the candidate's transform lies in solid contents of the model's hull 0 tree, as GoldSrc finds the contents
//of a point (GetPointHullContents). In the order of the candidates; a model whose tree the hull does not have holds
//nothing. The hull must be usable (see GetPointHullContents).
std::vector<BSPLightEnclosure> FindLightEnclosures(const BSPPointHull& hull, const std::vector<BSPLightEnclosureCandidate>& candidates, const std::vector<BSPLightOrigin>& lights);
} // namespace GoldSrcAssetConverter

#endif
