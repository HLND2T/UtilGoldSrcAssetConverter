#include "BSPConverterInternal.h"

#include "BSPPointHull.h"
#include "BSPWaterBodies.h"
#include "BSPWaterGeometry.h"
#include "BSPWaterTreeSplitter.h"

#include <algorithm>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <unordered_map>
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

//The water faces the geometry exports for a model, as the turbulent faces of its water, each with its material, those of
//lava being opaque. The faces a surface material list makes water bound no water of the map, and are left out.
static void AddExportedWaterFaces(const BSPConversionSource& source, const CBSPMaterialRegistry& registry, const BSPModelGeometry& geometry, BSPWaterVolumeSource& waterSource)
{
    const auto&          reader = source.reader;
    std::vector<Vector3> polygon;

    for (const auto& primitive : geometry.primitives[static_cast<std::uint32_t>(BSPGeometryKind::Water)])
    {
        //No volume exists yet, so no medium gives a material its liquid: its key does.
        if (IsLavaLiquid(GetMaterialLiquidType(source, registry.GetKeys()[primitive.material], {})))
            waterSource.opaqueMaterials.insert(primitive.material);

        for (const auto& record : primitive.faces)
        {
            if (record.sourceSurface == BSPNoSurface)
                continue;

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
static BSPWaterVolumeSource MakeWorldWaterSource(const BSPConversionSource& source, const CBSPMaterialRegistry& registry, const BSPModelGeometry& geometry)
{
    const auto world = source.reader.ReadModel(BSPWorldModel);

    BSPWaterVolumeSource waterSource;
    waterSource.placement.entity = s_WorldWaterPlacementEntity;
    waterSource.placement.model  = BSPWorldModel;
    waterSource.placement.mins   = {world.mins.x, world.mins.y, world.mins.z};
    waterSource.placement.maxs   = {world.maxs.x, world.maxs.y, world.maxs.z};
    AddExportedWaterFaces(source, registry, geometry, waterSource);

    return waterSource;
}

//Why none of a brush water entity's bodies can be volumes: its model drawn rotated, or shown by other entities too.
static BSPWaterVolumeBlock GetBrushWaterBlock(const BSPEntityInfo& info, std::uint32_t modelEntities)
{
    if (IsEntityDrawnRotated(info))
        return BSPWaterVolumeBlock::RotatedEntity;

    return modelEntities > 1 ? BSPWaterVolumeBlock::SharedModel : BSPWaterVolumeBlock::None;
}

//A brush water entity's water: its model at the entity's origin, with its skin, and why its bodies cannot be volumes.
static BSPWaterVolumeSource MakeBrushWaterSource(const BSPConversionSource& source, const CBSPMaterialRegistry& registry, const BSPModelGeometry& geometry, const BSPBrushWaterEntity& brush, BSPWaterVolumeBlock block)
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

    AddExportedWaterFaces(source, registry, geometry, waterSource);

    return waterSource;
}

void MergeContentsSlimeMaterials(const CBSPMaterialRegistry& registry, std::vector<BSPWaterVolumeSource>& waterSources)
{
    //The first material of each key, its slime by contents left out.
    std::map<BSPMaterialKey, std::uint32_t> merged;

    for (auto& waterSource : waterSources)
    {
        for (auto& material : waterSource.materials)
        {
            auto key = registry.GetKeys()[material];

            if (key.contentsLiquid == BSPContentsLiquid::Slime)
                key.contentsLiquid = BSPContentsLiquid::None;

            material = merged.emplace(key, material).first->second;
        }
    }
}

//The water the map places, the world's then, when the options keep brush entities, each brush water entity's, and the
//entity in the lump of each.
static std::vector<BSPWaterVolumeSource> MakeWaterVolumeSources(const BSPConversionSource& source, const CBSPMaterialRegistry& registry, const std::vector<BSPModelGeometry>& models, std::vector<std::uint32_t>& entities)
{
    const auto modelEntities = CountModelEntities(source);

    std::vector<BSPWaterVolumeSource> waterSources;
    waterSources.push_back(MakeWorldWaterSource(source, registry, models[BSPWorldModel]));
    entities.push_back(s_WorldWaterPlacementEntity);

    //The asset leaves out brush entities, so their water neither meets the world's nor joins its volumes.
    if (!source.pRequest->options.bPreserveBrushEntities)
    {
        MergeContentsSlimeMaterials(registry, waterSources);
        return waterSources;
    }

    for (const auto& brush : FindBrushWaterEntities(source.entities, source.entityInfos))
    {
        const auto block = GetBrushWaterBlock(source.entityInfos[brush.entity], modelEntities[brush.model]);
        waterSources.push_back(MakeBrushWaterSource(source, registry, models[brush.model], brush, block));
        entities.push_back(brush.entity);
    }

    MergeContentsSlimeMaterials(registry, waterSources);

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
        case BSPWaterVolumeBlock::NoPushedBody:
            return "no body of the group could be pushed behind the solid around it";
        case BSPWaterVolumeBlock::SeveralMaterials:
            return "the water surfaces of the group have more than one texture";
        case BSPWaterVolumeBlock::NoSurface:
            return "the group has no water surface";
        case BSPWaterVolumeBlock::LostSurface:
            return "a water surface face is narrower than the mesh's welding";
        case BSPWaterVolumeBlock::OpaqueLiquid:
            return "the liquid is opaque";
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

static const char* DescribePushReason(BSPWaterPushReason reason)
{
    switch (reason)
    {
        case BSPWaterPushReason::MissingWorldHull: return "missing world hull";
        case BSPWaterPushReason::InvalidOffset: return "non-finite offset";
        case BSPWaterPushReason::DegenerateTriangle: return "degenerate triangle";
        case BSPWaterPushReason::FlippedTriangle: return "flipped triangle";
        case BSPWaterPushReason::EmptyHull: return "empty convex hull";
        case BSPWaterPushReason::Air: return "exposed to air";
        case BSPWaterPushReason::Sky: return "exposed to sky";
        case BSPWaterPushReason::OwnWater: return "exposed to own water";
        case BSPWaterPushReason::UnownedWater: return "exposed to unowned liquid";
        case BSPWaterPushReason::InvalidStrip: return "degenerate strip";
        case BSPWaterPushReason::OpenMesh: return "unpaired edge";
        case BSPWaterPushReason::NonPositiveVolume: return "non-positive volume";
        case BSPWaterPushReason::Crossing: return "crossing triangles";
    }

    return "unknown push failure";
}

static std::string DescribeWaterPoint(const Vector3d& point)
{
    return "(" + std::to_string(point.x) + ", " + std::to_string(point.y) + ", " + std::to_string(point.z) + ")";
}

static std::string DescribePushFailure(const BSPWaterPushFailure& failure)
{
    std::string message = DescribePushReason(failure.reason);
    if (failure.reason == BSPWaterPushReason::MissingWorldHull)
        return message;

    message += " (" + std::to_string(failure.attempts) + (failure.attempts == 1 ? " attempt" : " attempts") + ", first at distance " + std::to_string(failure.distance);
    message += failure.bSloped ? ", sloped" : ", level";
    message += failure.bPushLiquid ? ", push liquid)" : ", keep liquid)";
    if (failure.bStrip)
        message += ", strip";

    if (failure.triangle)
    {
        message += ", triangle " + std::to_string(*failure.triangle);
        if (failure.otherTriangle)
            message += " crosses " + std::to_string(*failure.otherTriangle);
        message += ", source " + std::to_string(failure.source);
        if (failure.plane)
            message += ", BSP plane " + std::to_string(*failure.plane);

        message += ", world corners";
        for (const auto& corner : failure.corners)
            message += " " + DescribeWaterPoint(corner);
    }

    if (failure.leaf)
        message += ", world leaf " + std::to_string(*failure.leaf) + ", contents " + std::to_string(failure.contents) + ", check point " + DescribeWaterPoint(failure.point);

    return message;
}

//An exposed body can still belong to a volume if another body of its group was pushed.
static void ReportWaterPushFailures(const BSPMapWaterVolumes& water, CConversionDiagnostics& diagnostics)
{
    for (std::size_t model = 0; model < water.volumes.models.size(); ++model)
    {
        const auto& bodies = water.volumes.models[model].bodies;
        for (std::size_t body = 0; body < bodies.size(); ++body)
        {
            const auto& volume = bodies[body];
            if (volume.failures.empty())
                continue;

            const auto group = volume.group;
            const auto block = water.volumes.groups[group].block;

            //Opaque liquid is meant to stay thin: its failures degrade nothing.
            if (block == BSPWaterVolumeBlock::OpaqueLiquid)
                continue;

            const auto status = block == BSPWaterVolumeBlock::None ? "volume" : "thin water";
            const auto prefix = "water group " + std::to_string(group) + " (" + status + "), body " + std::to_string(body) + " of " + DescribeWaterSource(water, model) + " closed but push failed: ";
            for (const auto& failure : volume.failures)
                diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::WaterVolumeDegraded, prefix + DescribePushFailure(failure));
        }
    }
}

//Reports the groups that stay thin water, and the models whose water exceeded the budget before it had bodies. Lava,
//which is opaque, loses nothing by having no volume.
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

        if (degraded.block == BSPWaterVolumeBlock::None || degraded.block == BSPWaterVolumeBlock::OpaqueLiquid)
            continue;

        const auto bodies  = std::to_string(degraded.bodyCount) + (degraded.bodyCount == 1 ? " body" : " bodies");
        const auto origin  = "body " + std::to_string(degraded.body) + " of " + DescribeWaterSource(water, degraded.model);
        const auto message = "water group " + std::to_string(group) + " (" + bodies + ") stays thin water: " + DescribeWaterVolumeBlock(degraded.block) + " (" + origin + ")";
        diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::WaterVolumeDegraded, message);
    }
}

//The counts of the water bodies and groups. A group of lava is neither a volume nor degraded.
static void CountWaterVolumes(const BSPWaterVolumes& volumes, ConversionStatistics& statistics)
{
    for (const auto& model : volumes.models)
        statistics.waterBodyCount += static_cast<std::uint32_t>(model.bodies.size());

    for (const auto& group : volumes.groups)
    {
        if (group.block == BSPWaterVolumeBlock::OpaqueLiquid)
            continue;

        if (group.block != BSPWaterVolumeBlock::None)
        {
            ++statistics.degradedWaterGroupCount;
            continue;
        }

        ++statistics.waterVolumeCount;
        statistics.waterVolumeBodyCount += group.bodyCount;
    }
}

BSPMapWaterVolumes BuildBSPWaterVolumes(const BSPConversionSource& source, const CBSPMaterialRegistry& registry, const std::vector<BSPModelGeometry>& models, CConversionDiagnostics& diagnostics, ConversionStatistics& statistics)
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

    const auto waterSources = MakeWaterVolumeSources(source, registry, models, water.entities);

    for (const auto& waterSource : waterSources)
        water.placements.push_back(waterSource.placement);

    water.volumes = BuildWaterVolumes(hull, waterSources);

    ReportDegradedWaterVolumes(water, diagnostics);
    ReportWaterPushFailures(water, diagnostics);
    CountWaterVolumes(water.volumes, statistics);

    return water;
}

//The primitive without the faces, whose records are added to taken by face; the kept faces keep their order and their
//vertices.
static BSPPrimitive RemovePrimitiveFaces(const BSPPrimitive& primitive, const std::set<std::uint32_t>& faces, std::map<std::uint32_t, BSPFaceRecord>& taken)
{
    BSPPrimitive kept;
    kept.material = primitive.material;

    const bool bLightmapped = !primitive.lightmapTexcoords.empty();

    //The kept primitive's vertex of each vertex of the primitive.
    std::unordered_map<std::uint32_t, std::uint32_t> numbers;

    for (const auto& record : primitive.faces)
    {
        if (faces.count(record.face))
        {
            taken.emplace(record.face, record);
            continue;
        }

        auto keptRecord       = record;
        keptRecord.firstIndex = static_cast<std::uint32_t>(kept.indices.size());

        for (auto index = record.firstIndex; index < record.firstIndex + record.indexCount; ++index)
        {
            const auto vertex = primitive.indices[index];
            const auto found  = numbers.emplace(vertex, static_cast<std::uint32_t>(kept.positions.size()));

            if (found.second)
            {
                kept.positions.push_back(primitive.positions[vertex]);
                kept.normals.push_back(primitive.normals[vertex]);
                kept.texcoords.push_back(primitive.texcoords[vertex]);

                if (bLightmapped)
                    kept.lightmapTexcoords.push_back(primitive.lightmapTexcoords[vertex]);
            }

            kept.indices.push_back(found.first->second);
        }

        kept.faces.push_back(keptRecord);
    }

    return kept;
}

std::map<std::uint32_t, BSPFaceRecord> TakeWaterFaces(std::vector<BSPPrimitive>& primitives, const std::set<std::uint32_t>& faces)
{
    std::map<std::uint32_t, BSPFaceRecord> taken;

    const auto IsThin = [](const BSPPrimitive& primitive) {
        return primitive.waterVolume == BSPNoWaterVolume;
    };

    for (auto& primitive : primitives)
    {
        if (IsThin(primitive))
            primitive = RemovePrimitiveFaces(primitive, faces, taken);
    }

    const auto IsEmptyThin = [&IsThin](const BSPPrimitive& primitive) {
        return IsThin(primitive) && primitive.faces.empty();
    };
    primitives.erase(std::remove_if(primitives.begin(), primitives.end(), IsEmptyThin), primitives.end());

    return taken;
}

//A surface triangle of a body.
struct BSPWaterSurfaceTriangle
{
    const BSPWaterVolumeBody*   pBody{};
    const BSPWaterMeshTriangle* pTriangle{};
};

//The surface triangles of the bodies by the turbulent face they lie on.
static std::map<std::uint32_t, std::vector<BSPWaterSurfaceTriangle>> MapSurfaceTriangles(const std::vector<const BSPWaterVolumeBody*>& bodies)
{
    std::map<std::uint32_t, std::vector<BSPWaterSurfaceTriangle>> faces;

    for (const auto* pBody : bodies)
    {
        for (const auto& triangle : pBody->mesh.triangles)
        {
            if (IsWaterVolumeSurfaceTriangle(*pBody, triangle))
                faces[triangle.source].push_back({pBody, &triangle});
        }
    }

    return faces;
}

//The surface primitive of a volume's bodies in a model: their surface triangles, face by face with the face's normal,
//texture coordinates and record (records, taken from the thin water), drawn with the volume's material.
static BSPPrimitive MakeWaterVolumeSurface(const CBSPFileReader& reader, const std::vector<const BSPWaterVolumeBody*>& bodies, const std::map<std::uint32_t, BSPFaceRecord>& records, std::uint32_t volume, std::uint32_t material)
{
    BSPPrimitive primitive;
    primitive.material    = material;
    primitive.waterVolume = volume;

    for (const auto& [face, triangles] : MapSurfaceTriangles(bodies))
    {
        const auto data    = reader.ReadFace(face);
        const auto mapping = ReadTurbulentTextureMapping(reader, data);
        const auto normal  = reader.ReadFaceNormal(data);

        auto record       = records.at(face);
        record.firstIndex = static_cast<std::uint32_t>(primitive.indices.size());

        //The primitive's vertex of each body's mesh vertex on the face.
        std::map<std::pair<const BSPWaterVolumeBody*, std::uint32_t>, std::uint32_t> numbers;

        for (const auto& surfaceTriangle : triangles)
        {
            const auto* pBody = surfaceTriangle.pBody;

            for (const auto vertex : surfaceTriangle.pTriangle->vertices)
            {
                const auto found = numbers.emplace(std::make_pair(pBody, vertex), static_cast<std::uint32_t>(primitive.positions.size()));

                if (found.second)
                {
                    const auto position = ToVector3(pBody->mesh.vertices[vertex]);
                    primitive.positions.push_back(position);
                    primitive.normals.push_back(normal);
                    primitive.texcoords.push_back(MapFaceTexcoord(mapping, position));
                }

                primitive.indices.push_back(found.first->second);
            }
        }

        record.indexCount = static_cast<std::uint32_t>(primitive.indices.size()) - record.firstIndex;
        primitive.faces.push_back(record);
    }

    return primitive;
}

//The shell primitive of a volume's bodies in a model: the rest of their meshes, each triangle with its own corners,
//its plane's normal and zero texture coordinates, drawn with the volume's material.
static BSPPrimitive MakeWaterVolumeShell(const std::vector<const BSPWaterVolumeBody*>& bodies, std::uint32_t volume, std::uint32_t material)
{
    BSPPrimitive primitive;
    primitive.material          = material;
    primitive.waterVolume       = volume;
    primitive.bWaterVolumeShell = true;

    for (const auto* pBody : bodies)
    {
        const auto& vertices = pBody->mesh.vertices;

        for (const auto& triangle : pBody->mesh.triangles)
        {
            if (IsWaterVolumeSurfaceTriangle(*pBody, triangle))
                continue;

            const auto& corners = triangle.vertices;
            const auto  edgeA   = vertices[corners[1]] - vertices[corners[0]];
            const auto  edgeB   = vertices[corners[2]] - vertices[corners[0]];
            const auto  normal  = ToVector3(MakeUnitVector(Cross(edgeA, edgeB)));

            for (const auto vertex : triangle.vertices)
            {
                primitive.indices.push_back(static_cast<std::uint32_t>(primitive.positions.size()));
                primitive.positions.push_back(ToVector3(vertices[vertex]));
                primitive.normals.push_back(normal);
                primitive.texcoords.push_back({});
            }
        }
    }

    return primitive;
}

//Appends the primitive to the model's water primitives and returns its index, or BSPNoWaterPrimitive without
//appending it when it has no triangles.
static int AppendWaterPrimitive(BSPPrimitive&& primitive, std::vector<BSPPrimitive>& primitives)
{
    if (primitive.indices.empty())
        return BSPNoWaterPrimitive;

    primitives.push_back(std::move(primitive));

    return static_cast<int>(primitives.size()) - 1;
}

//The part of a volume in a model, but for its primitives and omitted faces: its liquid and material, and the bounds
//and cells of its bodies.
static BSPModelWaterVolume MakeModelWaterVolume(const std::vector<const BSPWaterVolumeBody*>& bodies, std::uint32_t id, std::uint32_t material)
{
    BSPModelWaterVolume volume;
    volume.id       = id;
    volume.contents = bodies.front()->contents;
    volume.material = material;

    std::vector<Vector3d> vertices;

    for (const auto* pBody : bodies)
    {
        vertices.insert(vertices.end(), pBody->mesh.vertices.begin(), pBody->mesh.vertices.end());
        volume.cells.insert(volume.cells.end(), pBody->cells.begin(), pBody->cells.end());
    }

    volume.bounds = GetOffsetPolygonBounds(vertices, {});

    return volume;
}

//The turbulent faces the bodies replace that their surface primitive has no record of, in increasing order.
static std::vector<std::uint32_t> FindOmittedFaces(const std::vector<const BSPWaterVolumeBody*>& bodies, const BSPPrimitive& surface)
{
    auto faces = CollectWaterVolumeFaces(bodies);

    for (const auto& record : surface.faces)
        faces.erase(record.face);

    return {faces.begin(), faces.end()};
}

//The medium of a volume group, whose surfaces are drawn with thinKey: its liquid, and the height of its bodies' meshes placed in the map, from the surface,
//their top, down to their lowest vertex.
static BSPWaterVolumeMedium MakeWaterVolumeMedium(const BSPConversionSource& source, const BSPMapWaterVolumes& water, std::uint32_t group, const BSPMaterialKey& thinKey)
{
    const auto& volumes = water.volumes;
    const auto& first   = volumes.groups[group];

    BSPWaterVolumeMedium medium;
    medium.szLiquid = GetWaterVolumeLiquidType(source, thinKey, volumes.models[first.model].bodies[first.body].contents);

    double top    = std::numeric_limits<double>::lowest();
    double bottom = std::numeric_limits<double>::max();

    for (std::size_t model = 0; model < volumes.models.size(); ++model)
    {
        const auto height = water.placements[model].origin.z;

        for (const auto& body : volumes.models[model].bodies)
        {
            if (body.group != group)
                continue;

            for (const auto& vertex : body.mesh.vertices)
            {
                top    = std::max(top, vertex.z + height);
                bottom = std::min(bottom, vertex.z + height);
            }
        }
    }

    medium.thickness = top > bottom ? top - bottom : 0.0;

    return medium;
}

//The bodies of a model in each volume group, by group.
static std::map<std::uint32_t, std::vector<const BSPWaterVolumeBody*>> MapVolumeBodies(const BSPWaterVolumes& volumes, std::size_t model)
{
    std::map<std::uint32_t, std::vector<const BSPWaterVolumeBody*>> groups;

    for (const auto& body : volumes.models[model].bodies)
    {
        if (volumes.groups[body.group].block == BSPWaterVolumeBlock::None)
            groups[body.group].push_back(&body);
    }

    return groups;
}

std::vector<std::uint32_t> NumberWaterVolumes(const BSPWaterVolumes& volumes)
{
    std::vector<std::uint32_t> ids(volumes.groups.size(), BSPNoWaterVolume);
    std::uint32_t              next = 0;

    for (std::size_t group = 0; group < volumes.groups.size(); ++group)
    {
        if (volumes.groups[group].block == BSPWaterVolumeBlock::None)
            ids[group] = next++;
    }

    return ids;
}

//Registers each volume's material, its surfaces' with the volume, and makes its medium in water.media; returns the
//materials by volume.
static std::vector<std::uint32_t> RegisterWaterVolumeMaterials(const BSPConversionSource& source, BSPMapWaterVolumes& water, const std::vector<std::uint32_t>& ids, CBSPMaterialRegistry& materials)
{
    const auto& groups = water.volumes.groups;

    std::vector<std::uint32_t> volumeMaterials;

    for (std::uint32_t group = 0; group < groups.size(); ++group)
    {
        if (ids[group] == BSPNoWaterVolume)
            continue;

        //The bodies give the volume its liquid, not the contents beside one of its faces.
        auto key           = materials.GetKeys()[groups[group].material];
        key.contentsLiquid = BSPContentsLiquid::None;
        water.media.push_back(MakeWaterVolumeMedium(source, water, group, key));

        key.waterVolume = ids[group];
        volumeMaterials.push_back(materials.Register(key));
    }

    return volumeMaterials;
}

//Exports the volumes' parts in a model: takes the turbulent faces its volume bodies replace out of its thin water
//primitives, and appends each part's surface and shell primitives and its description.
static void AddModelWaterVolumes(const BSPConversionSource& source, const BSPMapWaterVolumes& water, std::size_t model, const std::vector<std::uint32_t>& ids, const std::vector<std::uint32_t>& volumeMaterials, std::vector<BSPModelGeometry>& models)
{
    const auto groupBodies = MapVolumeBodies(water.volumes, model);

    if (groupBodies.empty())
        return;

    std::vector<const BSPWaterVolumeBody*> modelBodies;

    for (const auto& [group, bodies] : groupBodies)
        modelBodies.insert(modelBodies.end(), bodies.begin(), bodies.end());

    auto&      geometry   = models[water.placements[model].model];
    auto&      primitives = geometry.primitives[static_cast<std::uint32_t>(BSPGeometryKind::Water)];
    const auto records    = TakeWaterFaces(primitives, CollectWaterVolumeFaces(modelBodies));

    for (const auto& [group, bodies] : groupBodies)
    {
        const auto id       = ids[group];
        const auto material = volumeMaterials[id];

        auto surface            = MakeWaterVolumeSurface(source.reader, bodies, records, id, material);
        auto volume             = MakeModelWaterVolume(bodies, id, material);
        volume.szLiquid         = water.media[id].szLiquid;
        volume.omittedFaces     = FindOmittedFaces(bodies, surface);
        volume.surfacePrimitive = AppendWaterPrimitive(std::move(surface), primitives);
        volume.shellPrimitive   = AppendWaterPrimitive(MakeWaterVolumeShell(bodies, id, material), primitives);
        geometry.waterVolumes.push_back(std::move(volume));
    }
}

void AddBSPWaterVolumeGeometry(const BSPConversionSource& source, BSPMapWaterVolumes& water, CBSPMaterialRegistry& materials, std::vector<BSPModelGeometry>& models)
{
    const auto ids             = NumberWaterVolumes(water.volumes);
    const auto volumeMaterials = RegisterWaterVolumeMaterials(source, water, ids, materials);

    for (std::size_t model = 0; model < water.volumes.models.size(); ++model)
        AddModelWaterVolumes(source, water, model, ids, volumeMaterials, models);
}
} // namespace GoldSrcAssetConverter
