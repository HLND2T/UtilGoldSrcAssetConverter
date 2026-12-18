#include "BSPLightEnclosures.h"

namespace GoldSrcAssetConverter
{
//The point in the coordinates of the candidate's model: the inverse of its node's transform, which turns the model by
//its rotation and then moves it to its origin.
static Vector3d ToModelCoordinates(const BSPLightEnclosureCandidate& candidate, const Vector3d& point)
{
    return RotateVector(InvertRotation(candidate.rotation), point - candidate.origin);
}

//Whether the model of the candidate has the point, in the map's coordinates, in solid.
static bool IsInModelSolid(const BSPPointHull& hull, const BSPLightEnclosureCandidate& candidate, const Vector3d& point)
{
    std::int32_t contents{};
    const bool   bTree = GetPointHullContents(hull, candidate.model, ToModelCoordinates(candidate, point), contents);

    return bTree && contents == BSPContentsSolid;
}

std::vector<BSPLightEnclosure> FindLightEnclosures(const BSPPointHull& hull, const std::vector<BSPLightEnclosureCandidate>& candidates, const std::vector<BSPLightOrigin>& lights)
{
    std::vector<BSPLightEnclosure> enclosures;

    for (const auto& candidate : candidates)
    {
        BSPLightEnclosure enclosure;
        enclosure.entity = candidate.entity;
        enclosure.model  = candidate.model;

        for (const auto& light : lights)
        {
            if (IsInModelSolid(hull, candidate, light.origin))
                enclosure.lights.push_back(light.entity);
        }

        if (!enclosure.lights.empty())
            enclosures.push_back(std::move(enclosure));
    }

    return enclosures;
}
} // namespace GoldSrcAssetConverter
