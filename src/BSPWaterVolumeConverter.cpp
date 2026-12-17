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

//The turbulent faces the volume groups take from a model's thin water: those of the surfaces of its bodies, which only
//the bodies of volume groups keep, facing out of the water or into it.
static std::set<std::uint32_t> CollectVolumeFaces(const BSPWaterVolumeModel& model)
{
    std::set<std::uint32_t> faces;

    for (const auto& body : model.bodies)
    {
        for (const auto& surfaceFace : body.surface)
            faces.insert(surfaceFace.face);
    }

    return faces;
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

//Takes the faces out of the primitives and returns their records by face; a primitive left without faces is removed.
static std::map<std::uint32_t, BSPFaceRecord> TakeWaterFaces(std::vector<BSPPrimitive>& primitives, const std::set<std::uint32_t>& faces)
{
    std::map<std::uint32_t, BSPFaceRecord> taken;

    for (auto& primitive : primitives)
        primitive = RemovePrimitiveFaces(primitive, faces, taken);

    const auto IsEmpty = [](const BSPPrimitive& primitive) {
        return primitive.faces.empty();
    };
    primitives.erase(std::remove_if(primitives.begin(), primitives.end(), IsEmpty), primitives.end());

    return taken;
}

static Vector3 ToVector3(const Vector3d& vector)
{
    return {static_cast<float>(vector.x), static_cast<float>(vector.y), static_cast<float>(vector.z)};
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

//The surface primitive of a group's bodies in a model: their surface triangles, face by face with the face's normal,
//texture coordinates and record (records, taken from the thin water), drawn with the group's material.
static BSPPrimitive MakeWaterVolumeSurface(const CBSPFileReader& reader, const std::vector<const BSPWaterVolumeBody*>& bodies, const std::map<std::uint32_t, BSPFaceRecord>& records, std::uint32_t group, std::uint32_t material)
{
    BSPPrimitive primitive;
    primitive.material    = material;
    primitive.waterVolume = group;

    for (const auto& faceTriangles : MapSurfaceTriangles(bodies))
    {
        const auto data    = reader.ReadFace(faceTriangles.first);
        const auto mapping = ReadFaceTextureMapping(reader, data);
        const auto normal  = reader.ReadFaceNormal(data);

        auto record       = records.at(faceTriangles.first);
        record.firstIndex = static_cast<std::uint32_t>(primitive.indices.size());

        //The primitive's vertex of each body's mesh vertex on the face.
        std::map<std::pair<const BSPWaterVolumeBody*, std::uint32_t>, std::uint32_t> numbers;

        for (const auto& surfaceTriangle : faceTriangles.second)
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

//The shell primitive of a group's bodies in a model: the rest of their meshes, each triangle with its own corners,
//its plane's normal and no texture, drawn with the group's material.
static BSPPrimitive MakeWaterVolumeShell(const std::vector<const BSPWaterVolumeBody*>& bodies, std::uint32_t group, std::uint32_t material)
{
    BSPPrimitive primitive;
    primitive.material          = material;
    primitive.waterVolume       = group;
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

//Adds the primitive to the model's water primitives and returns its index, or -1 without adding it when it has no
//triangles.
static int AddWaterPrimitive(BSPPrimitive&& primitive, std::vector<BSPPrimitive>& primitives)
{
    if (primitive.indices.empty())
        return -1;

    primitives.push_back(std::move(primitive));

    return static_cast<int>(primitives.size()) - 1;
}

//The part of a group in a model, but for its primitives and omitted faces: its liquid and material, and the bounds and
//cells of its bodies.
static BSPModelWaterVolume MakeModelWaterVolume(const std::vector<const BSPWaterVolumeBody*>& bodies, std::uint32_t group, std::uint32_t material)
{
    BSPModelWaterVolume volume;
    volume.group    = group;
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

//The turbulent faces of the bodies' surfaces that their surface primitive has no record of, in increasing order.
static std::vector<std::uint32_t> FindOmittedFaces(const std::vector<const BSPWaterVolumeBody*>& bodies, const BSPPrimitive& surface)
{
    std::set<std::uint32_t> faces;

    for (const auto* pBody : bodies)
    {
        for (const auto& surfaceFace : pBody->surface)
            faces.insert(surfaceFace.face);
    }

    for (const auto& record : surface.faces)
        faces.erase(record.face);

    return {faces.begin(), faces.end()};
}

//The medium of a volume group: its liquid, and the height of its bodies' meshes placed in the map, from the surface,
//their top, down to their lowest vertex.
static BSPWaterVolumeMedium MakeWaterVolumeMedium(const BSPMapWaterVolumes& water, std::uint32_t group)
{
    const auto& volumes = water.volumes;
    const auto& first   = volumes.groups[group];

    BSPWaterVolumeMedium medium;
    medium.contents = volumes.models[first.model].bodies[first.body].contents;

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

void AddBSPWaterVolumeGeometry(const BSPConversionSource& source, BSPMapWaterVolumes& water, CBSPMaterialRegistry& materials, std::vector<BSPModelGeometry>& models)
{
    const auto& volumes = water.volumes;

    //Each volume group's material: its surfaces', with the group.
    std::vector<std::uint32_t> groupMaterials(volumes.groups.size(), BSPNoWaterVolume);
    water.media.resize(volumes.groups.size());

    for (std::uint32_t group = 0; group < volumes.groups.size(); ++group)
    {
        if (volumes.groups[group].block != BSPWaterVolumeBlock::None)
            continue;

        auto key              = materials.GetKeys()[volumes.groups[group].material];
        key.waterVolume       = group;
        groupMaterials[group] = materials.Register(key);
        water.media[group]    = MakeWaterVolumeMedium(water, group);
    }

    for (std::size_t model = 0; model < volumes.models.size(); ++model)
    {
        const auto groupBodies = MapVolumeBodies(volumes, model);

        if (groupBodies.empty())
            continue;

        auto&      geometry   = models[water.placements[model].model];
        auto&      primitives = geometry.primitives[static_cast<std::uint32_t>(BSPGeometryKind::Water)];
        const auto records    = TakeWaterFaces(primitives, CollectVolumeFaces(volumes.models[model]));

        for (const auto& bodies : groupBodies)
        {
            const auto group    = bodies.first;
            const auto material = groupMaterials[group];

            auto surface            = MakeWaterVolumeSurface(source.reader, bodies.second, records, group, material);
            auto volume             = MakeModelWaterVolume(bodies.second, group, material);
            volume.omittedFaces     = FindOmittedFaces(bodies.second, surface);
            volume.surfacePrimitive = AddWaterPrimitive(std::move(surface), primitives);
            volume.shellPrimitive   = AddWaterPrimitive(MakeWaterVolumeShell(bodies.second, group, material), primitives);
            geometry.waterVolumes.push_back(std::move(volume));
        }
    }
}
} // namespace GoldSrcAssetConverter
