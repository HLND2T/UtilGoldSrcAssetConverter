#include "BSPConverterInternal.h"
#include "BSPEntityLumpParser.h"
#include "BSPLightEnclosures.h"
#include "BSPPointHull.h"
#include "BSPWaterBodies.h"
#include "ConversionCommon.h"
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

//Brush entity classes, besides the trigger_* classes (IsBSPTriggerClass), that the game never draws: the zones of
//Counter-Strike's game DLL and its weather volumes, whose spawn calls CBaseTrigger::InitTrigger, and func_ladder, whose
//spawn makes it fully transparent (cstrike/dlls/triggers.cpp).
static const char* const s_HiddenBrushClasses[] = {"func_buyzone", "func_bomb_target", "func_hostage_rescue", "func_escapezone", "func_vip_safetyzone", "func_rain", "func_snow", "func_ladder"};

//The tool texture of trigger brushes, which a map gives the volumes it does not draw.
constexpr char s_TriggerTextureName[] = "aaatrigger";

static bool IsHiddenBrushClass(const std::string& classname)
{
    if (IsBSPTriggerClass(classname))
        return true;

    for (const auto* szClass : s_HiddenBrushClasses)
    {
        if (classname == szClass)
            return true;
    }

    return false;
}

//Whether every face of the model has the trigger texture, its name compared regardless of case as the engine finds
//textures. A model without faces has none that could be drawn.
static bool HasOnlyTriggerFaces(const BSPConversionSource& source, std::uint32_t model)
{
    const auto& submodel = source.world.submodels[model];

    for (std::uint32_t i = 0; i < submodel.faceCount; ++i)
    {
        const auto* pMiptex  = source.reader.FindFaceMiptex(source.reader.ReadFace(submodel.firstFace + i));
        const bool  bTrigger = pMiptex && pMiptex->bPresent && EqualsIgnoringASCIICase(pMiptex->name, s_TriggerTextureName);

        if (!bTrigger)
            return false;
    }

    return true;
}

//Whether the game never draws the brush entity, so that nothing of it stands in the way of a light: its class hides
//it, or its model has only trigger faces.
static bool IsHiddenBrushEntity(const BSPConversionSource& source, const BSPEntityInfo& info)
{
    return IsHiddenBrushClass(info.classname) || HasOnlyTriggerFaces(source, info.modelIndex);
}

//The brush entities of the asset that may hold lights, each placed as its node is (SetEntityTransform in
//BSPConverter.cpp): every entity showing an inline submodel other than the world's, but the brush water entities and
//the brush entities the game never draws (IsHiddenBrushEntity).
static std::vector<BSPLightEnclosureCandidate> MakeLightEnclosureCandidates(const BSPConversionSource& source, const std::vector<std::uint32_t>& renderFlags)
{
    const auto waterEntities = FindBrushWaterEntitySet(source);

    std::vector<BSPLightEnclosureCandidate> candidates;

    for (std::uint32_t entity = 0; entity < source.entities.size(); ++entity)
    {
        const auto& info    = source.entityInfos[entity];
        const bool  bBrush  = info.modelKind == BSPEntityModelKind::Inline && !info.bWorldspawn && info.modelIndex != BSPWorldModel;
        const bool  bLiquid = waterEntities.count(entity) != 0;

        if (bBrush && !bLiquid && !IsHiddenBrushEntity(source, info))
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

//The origins of the lights, the entities of point and spot lights, in the map's coordinates.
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

//"entity 9" for one entity, "entities 25, 45, 46" for more.
static std::string MakeEntityList(const std::vector<std::uint32_t>& entities)
{
    std::string list = entities.size() == 1 ? "entity " : "entities ";

    for (std::size_t i = 0; i < entities.size(); ++i)
    {
        if (i != 0)
            list += ", ";

        list += std::to_string(entities[i]);
    }

    return list;
}

static void ReportLightEnclosure(const BSPConversionSource& source, const BSPLightEnclosure& enclosure, CConversionDiagnostics& diagnostics)
{
    bool bLatin1{};

    const auto message = "entity " + std::to_string(enclosure.entity) + " (" + MakeJSONString(source.entityInfos[enclosure.entity].classname, bLatin1) + ", model *" + std::to_string(enclosure.model) +
        ") holds the point and spot lights of " + MakeEntityList(enclosure.lights) + ": its model shadows no light";

    diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::PointLightEnclosed, message);
}

//Checks the brush entities against the map's hull 0, recording and reporting those that hold lights, or reports that
//the hull cannot be read.
static void AddPointLightHolders(const BSPConversionSource& source, const std::vector<std::uint32_t>& renderFlags, const std::vector<std::uint32_t>& lights, BSPPointLightHolders& holders, CConversionDiagnostics& diagnostics)
{
    BSPPointHull hull;
    const bool   bHullRead = ReadPointHullFromBSP(source.reader, hull);

    if (bHullRead)
    {
        for (const auto& enclosure : FindLightEnclosures(hull, MakeLightEnclosureCandidates(source, renderFlags), MakeLightOrigins(source, lights)))
        {
            holders.entityLights[enclosure.entity]      = enclosure.lights;
            holders.lightHoldingModels[enclosure.model] = true;

            ReportLightEnclosure(source, enclosure, diagnostics);
        }
    }
    else
    {
        diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::PointLightEnclosed, "the map's hull 0 cannot be read: no brush entity is checked for the point and spot lights it holds");
    }
}

BSPPointLightHolders FindBSPPointLightHolders(const BSPConversionSource& source, const std::vector<std::uint32_t>& renderFlags, const std::vector<std::uint32_t>& lights, CConversionDiagnostics& diagnostics)
{
    BSPPointLightHolders holders;
    holders.entityLights.resize(source.entities.size());
    holders.lightHoldingModels.resize(source.world.submodels.size());

    const bool bBrushesAndLights = source.pRequest->options.bPreserveBrushEntities && !lights.empty();

    if (bBrushesAndLights)
        AddPointLightHolders(source, renderFlags, lights, holders, diagnostics);

    return holders;
}
} // namespace GoldSrcAssetConverter
