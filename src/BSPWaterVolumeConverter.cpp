#include "BSPConverterInternal.h"

#include "BSPPointHull.h"
#include "BSPWaterBodies.h"
#include "BSPWaterGeometry.h"
#include "BSPWaterTreeSplitter.h"

#include <string>
#include <utility>

namespace GoldSrcAssetConverter
{
//The placement entity of the world's water, as the generator names it, and the offset of the placement entities of
//brush water entities from their lump indices, which keeps an entity 0 that is brush water apart from the world.
constexpr std::uint32_t s_WorldWaterPlacementEntity = 0;
constexpr std::uint32_t s_BrushWaterPlacementOffset = 1;

//Whether the options export water volumes: a liquid kept opaque has no volume to see into.
static bool AreWaterVolumesExported(const BSPConversionOptions& options)
{
    return options.bExportWaterVolumes && options.waterTransmissionFactor > 0;
}

//The placement entity of a brush water entity, by its index in the lump.
static std::uint32_t MakeWaterPlacementEntity(std::uint32_t entity)
{
    return entity + s_BrushWaterPlacementOffset;
}

//How many entities show each model by an inline model reference.
static std::vector<std::uint32_t> CountModelEntities(const BSPConversionSource& source)
{
    std::vector<std::uint32_t> counts(source.world.submodels.size());

    for (const auto& info : source.entityInfos)
    {
        if (info.modelKind == BSPEntityModelKind::Inline && info.modelIndex < counts.size())
            ++counts[info.modelIndex];
    }

    return counts;
}

//The water faces the geometry exports for a model, as the turbulent faces of its water, each with its material.
static void AddExportedWaterFaces(const CBSPFileReader& reader, const BSPModelGeometry& geometry, BSPWaterVolumeSource& waterSource)
{
    std::vector<Vector3> polygon;

    for (const auto& primitive : geometry.primitives[static_cast<std::uint32_t>(BSPGeometryKind::Water)])
    {
        for (const auto& record : primitive.faces)
        {
            const auto face   = reader.ReadFace(record.face);
            const auto normal = reader.ReadFaceNormal(face);
            reader.ReadFacePolygon(face, polygon);

            BSPTurbulentFace turbulent;
            turbulent.face   = record.face;
            turbulent.plane  = face.plane;
            turbulent.normal = MakeUnitVector({normal.x, normal.y, normal.z});

            for (const auto& vertex : polygon)
                turbulent.vertices.push_back({vertex.x, vertex.y, vertex.z});

            waterSource.faces.push_back(std::move(turbulent));
            waterSource.materials.push_back(primitive.material);
        }
    }
}

//The world's water: model 0 where it is, in its own bounds.
static BSPWaterVolumeSource MakeWorldWaterSource(const BSPConversionSource& source, const BSPModelGeometry& geometry)
{
    const auto world = source.reader.ReadModel(BSPWorldModel);

    BSPWaterVolumeSource waterSource;
    waterSource.placement.entity = s_WorldWaterPlacementEntity;
    waterSource.placement.model  = BSPWorldModel;
    waterSource.placement.mins   = {world.mins.x, world.mins.y, world.mins.z};
    waterSource.placement.maxs   = {world.maxs.x, world.maxs.y, world.maxs.z};
    AddExportedWaterFaces(source.reader, geometry, waterSource);

    return waterSource;
}

//Why none of a brush water entity's bodies can be volumes: its model drawn rotated, or shown by other entities too.
static BSPWaterVolumeBlock GetBrushWaterBlock(const BSPEntityInfo& info, std::uint32_t renderFlags, std::uint32_t modelEntities)
{
    if (IsEntityDrawnRotated(info, renderFlags))
        return BSPWaterVolumeBlock::RotatedEntity;

    return modelEntities > 1 ? BSPWaterVolumeBlock::SharedModel : BSPWaterVolumeBlock::None;
}

//A brush water entity's water: its model at the entity's origin, with its skin, and why its bodies cannot be volumes;
//only water that may be a volume needs its faces.
static BSPWaterVolumeSource MakeBrushWaterSource(const BSPConversionSource& source, const BSPModelGeometry& geometry, const BSPBrushWaterEntity& brush, BSPWaterVolumeBlock block)
{
    const auto  model = source.reader.ReadModel(brush.model);
    const auto& info  = source.entityInfos[brush.entity];

    BSPWaterVolumeSource waterSource;
    waterSource.placement.entity   = MakeWaterPlacementEntity(brush.entity);
    waterSource.placement.model    = brush.model;
    waterSource.placement.origin   = {info.origin.x, info.origin.y, info.origin.z};
    waterSource.placement.mins     = {model.mins.x, model.mins.y, model.mins.z};
    waterSource.placement.maxs     = {model.maxs.x, model.maxs.y, model.maxs.z};
    waterSource.placement.contents = brush.contents;
    waterSource.bMoves             = brush.bMoves;
    waterSource.block              = block;

    if (block == BSPWaterVolumeBlock::None)
        AddExportedWaterFaces(source.reader, geometry, waterSource);

    return waterSource;
}

//The water the map places, the world's then each brush water entity's, and the entity in the lump of each.
static std::vector<BSPWaterVolumeSource> MakeWaterVolumeSources(const BSPConversionSource& source, const std::vector<BSPModelGeometry>& models, const std::vector<std::uint32_t>& renderFlags, std::vector<std::uint32_t>& entities)
{
    const auto modelEntities = CountModelEntities(source);

    std::vector<BSPWaterVolumeSource> waterSources;
    waterSources.push_back(MakeWorldWaterSource(source, models[BSPWorldModel]));
    entities.push_back(s_WorldWaterPlacementEntity);

    for (const auto& brush : FindBrushWaterEntities(source.entities, source.entityInfos))
    {
        const auto block = GetBrushWaterBlock(source.entityInfos[brush.entity], renderFlags[brush.entity], modelEntities[brush.model]);
        waterSources.push_back(MakeBrushWaterSource(source, models[brush.model], brush, block));
        entities.push_back(brush.entity);
    }

    return waterSources;
}

//Why a group stays thin water, for its diagnostic.
static const char* DescribeWaterVolumeBlock(BSPWaterVolumeBlock block)
{
    switch (block)
    {
        case BSPWaterVolumeBlock::RotatedEntity:
            return "the entity rotates its model";
        case BSPWaterVolumeBlock::SharedModel:
            return "more than one entity shows the model";
        case BSPWaterVolumeBlock::OutOfBudget:
            return "the model's water takes more than the generator's budget";
        case BSPWaterVolumeBlock::MixedLiquid:
            return "the water borders water of another liquid";
        case BSPWaterVolumeBlock::Moves:
            return "the entity may move";
        case BSPWaterVolumeBlock::NotClosed:
            return "the water surface does not close the water";
        case BSPWaterVolumeBlock::UnknownNeighbor:
            return "the water meets water of an entity or a leaf it cannot name";
        case BSPWaterVolumeBlock::AmbiguousNeighbor:
            return "the water meets a leaf of more than one body";
        case BSPWaterVolumeBlock::OtherLiquid:
            return "the water meets another model's water of another liquid";
        case BSPWaterVolumeBlock::BothStay:
            return "the water meets other water face to face";
        case BSPWaterVolumeBlock::NoClosedBody:
            return "no body of the group is closed";
        case BSPWaterVolumeBlock::SeveralMaterials:
            return "the water surfaces of the group have more than one texture";
        case BSPWaterVolumeBlock::NoSurface:
            return "the group has no water surface";
        case BSPWaterVolumeBlock::None:
            break;
    }

    return "nothing";
}

//The model and entity of a source, for diagnostics.
static std::string DescribeWaterSource(const BSPMapWaterVolumes& water, std::size_t source)
{
    const auto model = water.placements[source].model;

    if (model == BSPWorldModel)
        return "the world";

    return "model " + std::to_string(model) + " (entity " + std::to_string(water.entities[source]) + ")";
}

//Reports the groups that stay thin water, and the models whose water exceeded the budget before it had bodies.
static void ReportDegradedWaterVolumes(const BSPMapWaterVolumes& water, CConversionDiagnostics& diagnostics)
{
    const auto& volumes = water.volumes;

    for (std::size_t model = 0; model < volumes.models.size(); ++model)
    {
        if (!volumes.models[model].bOutOfBudget || !volumes.models[model].bodies.empty())
            continue;

        const auto message = "the water of " + DescribeWaterSource(water, model) + " stays thin water: " + DescribeWaterVolumeBlock(BSPWaterVolumeBlock::OutOfBudget);
        diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::WaterVolumeDegraded, message);
    }

    for (std::size_t group = 0; group < volumes.groups.size(); ++group)
    {
        const auto& degraded = volumes.groups[group];

        if (degraded.block == BSPWaterVolumeBlock::None)
            continue;

        const auto bodies  = std::to_string(degraded.bodyCount) + (degraded.bodyCount == 1 ? " body" : " bodies");
        const auto origin  = "body " + std::to_string(degraded.body) + " of " + DescribeWaterSource(water, degraded.model);
        const auto message = "water group " + std::to_string(group) + " (" + bodies + ") stays thin water: " + DescribeWaterVolumeBlock(degraded.block) + " (" + origin + ")";
        diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::WaterVolumeDegraded, message);
    }
}

//The counts of the water bodies and groups.
static void CountWaterVolumes(const BSPWaterVolumes& volumes, ConversionStatistics& statistics)
{
    for (const auto& model : volumes.models)
        statistics.waterBodyCount += static_cast<std::uint32_t>(model.bodies.size());

    for (const auto& group : volumes.groups)
    {
        if (group.block != BSPWaterVolumeBlock::None)
        {
            ++statistics.degradedWaterGroupCount;
            continue;
        }

        ++statistics.waterVolumeCount;
        statistics.waterVolumeBodyCount += group.bodyCount;
    }
}

BSPMapWaterVolumes BuildBSPWaterVolumes(const BSPConversionSource& source, const std::vector<BSPModelGeometry>& models, const std::vector<std::uint32_t>& renderFlags, CConversionDiagnostics& diagnostics, ConversionStatistics& statistics)
{
    BSPMapWaterVolumes water;

    if (!AreWaterVolumesExported(source.pRequest->options) || models.empty())
        return water;

    BSPPointHull hull;

    if (!ReadPointHullFromBSP(source.reader, hull))
    {
        diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::WaterVolumeDegraded, "the map's hull 0 cannot be read: its water stays thin water");
        return water;
    }

    const auto waterSources = MakeWaterVolumeSources(source, models, renderFlags, water.entities);

    for (const auto& waterSource : waterSources)
        water.placements.push_back(waterSource.placement);

    water.volumes = BuildWaterVolumes(hull, waterSources);

    ReportDegradedWaterVolumes(water, diagnostics);
    CountWaterVolumes(water.volumes, statistics);

    return water;
}
} // namespace GoldSrcAssetConverter
