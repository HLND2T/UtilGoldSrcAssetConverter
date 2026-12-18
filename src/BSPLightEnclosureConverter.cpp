#include "BSPConverterInternal.h"
#include "BSPLightEnclosures.h"
#include "BSPPointHull.h"
#include "BSPWaterBodies.h"
#include "CoordinateConverter.h"

#include <set>
#include <string>

namespace GoldSrcAssetConverter
{
//The entities of the brush water entities, whose liquid lets light through.
static std::set<std::uint32_t> FindBrushWaterEntitySet(const BSPConversionSource& source)
{
    std::set<std::uint32_t> waterEntities;

    for (const auto& brush : FindBrushWaterEntities(source.entities, source.entityInfos))
        waterEntities.insert(brush.entity);

    return waterEntities;
}

//The brush entities of the asset that may hold lights, each placed as its node is (SetEntityTransform in
//BSPConverter.cpp): every entity showing an inline submodel other than the world's, but the brush water entities.
static std::vector<BSPLightEnclosureCandidate> MakeLightEnclosureCandidates(const BSPConversionSource& source, const std::vector<std::uint32_t>& renderFlags)
{
    const auto waterEntities = FindBrushWaterEntitySet(source);

    std::vector<BSPLightEnclosureCandidate> candidates;

    for (std::uint32_t entity = 0; entity < source.entities.size(); ++entity)
    {
        const auto& info    = source.entityInfos[entity];
        const bool  bBrush  = info.modelKind == BSPEntityModelKind::Inline && !info.bWorldspawn && info.modelIndex != BSPWorldModel;
        const bool  bLiquid = waterEntities.count(entity) != 0;

        if (bBrush && !bLiquid)
        {
            BSPLightEnclosureCandidate candidate;
            candidate.entity = entity;
            candidate.model  = info.modelIndex;
            candidate.origin = {info.origin.x, info.origin.y, info.origin.z};

            if (IsEntityDrawnRotated(info, renderFlags[entity]))
                candidate.rotation = MakeGoldSrcAnglesRotation(info.angles);

            candidates.push_back(candidate);
        }
    }

    return candidates;
}

static std::vector<BSPLightOrigin> MakeLightOrigins(const BSPConversionSource& source, const std::vector<std::uint32_t>& lights)
{
    std::vector<BSPLightOrigin> origins;

    for (const auto entity : lights)
    {
        const auto& origin = source.entityInfos[entity].origin;
        origins.push_back({entity, {origin.x, origin.y, origin.z}});
    }

    return origins;
}

static void ReportLightEnclosure(const BSPConversionSource& source, const BSPLightEnclosure& enclosure, CConversionDiagnostics& diagnostics)
{
    bool bLatin1{};

    auto message = "entity " + std::to_string(enclosure.entity) + " (" + MakeJSONString(source.entityInfos[enclosure.entity].classname, bLatin1) + ", model *" + std::to_string(enclosure.model) +
        ") holds the point light of entity";

    for (std::size_t i = 0; i < enclosure.lights.size(); ++i)
        message += (i ? ", " : " ") + std::to_string(enclosure.lights[i]);

    message += ": its model shadows no light";

    diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::PointLightEnclosed, message);
}

BSPLightEnclosures FindBSPLightEnclosures(const BSPConversionSource& source, const std::vector<std::uint32_t>& renderFlags, const std::vector<std::uint32_t>& lights, CConversionDiagnostics& diagnostics)
{
    BSPLightEnclosures enclosures;
    enclosures.entityLights.resize(source.entities.size());
    enclosures.nonOccludingModels.resize(source.world.submodels.size());

    const bool bChecked = source.pRequest->options.bPreserveBrushEntities && !lights.empty();

    if (!bChecked)
        return enclosures;

    BSPPointHull hull;

    if (!ReadPointHullFromBSP(source.reader, hull))
    {
        diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::PointLightEnclosed, "the map's hull 0 cannot be read: no brush entity is checked for the point lights it holds");
        return enclosures;
    }

    for (const auto& enclosure : FindLightEnclosures(hull, MakeLightEnclosureCandidates(source, renderFlags), MakeLightOrigins(source, lights)))
    {
        enclosures.entityLights[enclosure.entity]      = enclosure.lights;
        enclosures.nonOccludingModels[enclosure.model] = true;

        ReportLightEnclosure(source, enclosure, diagnostics);
    }

    return enclosures;
}
} // namespace GoldSrcAssetConverter
