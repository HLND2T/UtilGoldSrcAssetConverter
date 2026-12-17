#include "BSPConverterInternal.h"

#include "BSPPointHull.h"
#include "BSPWaterBodies.h"
#include "BSPWaterGeometry.h"
#include "BSPWaterTreeSplitter.h"
#include "CoordinateConverter.h"

#include <string>
#include <utility>

namespace GoldSrcAssetConverter
{
//Whether the options export water volumes: a liquid kept opaque has no volume to see into.
static bool AreWaterVolumesExported(const BSPConversionOptions& options)
{
    return options.bExportWaterVolumes && options.waterTransmissionFactor > 0;
}

//Whether the entity's model is drawn rotated, as its node is (see "Entity transforms").
static bool IsRotatedEntity(const BSPEntityInfo& info)
{
    return info.angleUsage == BSPEntityAngleUsage::Rotation && !IsIdentityRotation(MakeGoldSrcAnglesRotation(info.angles));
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
    waterSource.placement.model = BSPWorldModel;
    waterSource.placement.mins  = {world.mins.x, world.mins.y, world.mins.z};
    waterSource.placement.maxs  = {world.maxs.x, world.maxs.y, world.maxs.z};
    AddExportedWaterFaces(source.reader, geometry, waterSource);

    return waterSource;
}

//A brush water entity's water: its model at the entity's origin, with its skin, and why its bodies cannot be volumes.
static BSPWaterVolumeSource MakeBrushWaterSource(const BSPConversionSource& source, const BSPModelGeometry& geometry, const BSPBrushWaterEntity& brush, std::uint32_t modelEntities)
{
    const auto  model = source.reader.ReadModel(brush.model);
    const auto& info  = source.entityInfos[brush.entity];

    BSPWaterVolumeSource waterSource;
    waterSource.placement = {brush.entity, brush.model, {info.origin.x, info.origin.y, info.origin.z}, {model.mins.x, model.mins.y, model.mins.z}, {model.maxs.x, model.maxs.y, model.maxs.z}, brush.contents};
    waterSource.bMoves    = brush.bMoves;

    if (IsRotatedEntity(info))
        waterSource.block = BSPWaterVolumeBlock::RotatedEntity;
    else if (modelEntities > 1)
        waterSource.block = BSPWaterVolumeBlock::SharedModel;

    AddExportedWaterFaces(source.reader, geometry, waterSource);

    return waterSource;
}

//The water the map places: the world's, then each brush water entity's. The generator names the world's water entity
//0, so an entity 0 that is brush water, in a lump whose worldspawn is not first, is left out: its water stays thin.
static std::vector<BSPWaterVolumeSource> MakeWaterVolumeSources(const BSPConversionSource& source, const std::vector<BSPModelGeometry>& models)
{
    constexpr std::uint32_t s_WorldWaterEntity = 0;

    const auto modelEntities = CountModelEntities(source);

    std::vector<BSPWaterVolumeSource> waterSources;
    waterSources.push_back(MakeWorldWaterSource(source, models[BSPWorldModel]));

    for (const auto& brush : FindBrushWaterEntities(source.entities, source.entityInfos))
    {
        if (brush.entity != s_WorldWaterEntity)
            waterSources.push_back(MakeBrushWaterSource(source, models[brush.model], brush, modelEntities[brush.model]));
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
            return "the water borders water of another liquid of its model";
        case BSPWaterVolumeBlock::Moves:
            return "the entity may move";
        case BSPWaterVolumeBlock::NotClosed:
            return "the water surface does not close the water";
        case BSPWaterVolumeBlock::UnknownNeighbor:
            return "the water meets water the generator does not place";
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
static std::string DescribeWaterSource(const BSPWaterPlacement& placement)
{
    if (placement.model == BSPWorldModel)
        return "the world";

    return "model " + std::to_string(placement.model) + " (entity " + std::to_string(placement.entity) + ")";
}

//Reports the groups that stay thin water, and the models whose water exceeded the budget before it had bodies.
static void ReportDegradedWaterVolumes(const BSPMapWaterVolumes& water, CConversionDiagnostics& diagnostics)
{
    const auto& volumes = water.volumes;

    for (std::size_t model = 0; model < volumes.models.size(); ++model)
    {
        if (volumes.models[model].bOutOfBudget && volumes.models[model].bodies.empty())
            diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::WaterVolumeDegraded, "the water of " + DescribeWaterSource(water.placements[model]) + " stays thin water: " + DescribeWaterVolumeBlock(BSPWaterVolumeBlock::OutOfBudget));
    }

    for (std::size_t group = 0; group < volumes.groups.size(); ++group)
    {
        const auto& degraded = volumes.groups[group];

        if (degraded.block == BSPWaterVolumeBlock::None)
            continue;

        const auto bodies = std::to_string(degraded.bodyCount) + (degraded.bodyCount == 1 ? " body" : " bodies");
        const auto origin = "body " + std::to_string(degraded.body) + " of " + DescribeWaterSource(water.placements[degraded.model]);
        diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::WaterVolumeDegraded, "water group " + std::to_string(group) + " (" + bodies + ") stays thin water: " + DescribeWaterVolumeBlock(degraded.block) + " (" + origin + ")");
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

BSPMapWaterVolumes BuildBSPWaterVolumes(const BSPConversionSource& source, const std::vector<BSPModelGeometry>& models, CConversionDiagnostics& diagnostics, ConversionStatistics& statistics)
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

    const auto waterSources = MakeWaterVolumeSources(source, models);

    for (const auto& waterSource : waterSources)
        water.placements.push_back(waterSource.placement);

    water.volumes = BuildWaterVolumes(hull, waterSources);

    ReportDegradedWaterVolumes(water, diagnostics);
    CountWaterVolumes(water.volumes, statistics);

    return water;
}
} // namespace GoldSrcAssetConverter
