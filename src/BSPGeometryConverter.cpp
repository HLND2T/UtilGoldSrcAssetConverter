#include "BSPConverterInternal.h"
#include "BSPGlass.h"
#include "BSPSurfaceMaterials.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <optional>

namespace GoldSrcAssetConverter
{
//Index of the primitive of material in primitives, created on first use.
static BSPPrimitive& FindPrimitive(std::vector<BSPPrimitive>& primitives, std::map<std::uint32_t, std::size_t>& indices, std::uint32_t material)
{
    const auto it = indices.find(material);

    if (it != indices.end())
        return primitives[it->second];

    indices.emplace(material, primitives.size());
    primitives.emplace_back();
    primitives.back().material = material;

    return primitives.back();
}

std::uint32_t GetFaceMiptex(const CBSPFileReader& reader, const BSPRawFace& face)
{
    if (reader.GetMiptexes().empty())
        return NoMiptexIndex;

    return static_cast<std::uint32_t>(reader.ReadTexInfo(face.texInfo).miptex);
}

//Corners of a triangle in an index list.
static constexpr std::uint32_t s_TriangleCorners = 3;

bool IsZeroAreaTriangle(const Vector3& a, const Vector3& b, const Vector3& c)
{
    const double ab[] = {static_cast<double>(b.x) - a.x, static_cast<double>(b.y) - a.y, static_cast<double>(b.z) - a.z};
    const double ac[] = {static_cast<double>(c.x) - a.x, static_cast<double>(c.y) - a.y, static_cast<double>(c.z) - a.z};

    const double cross[] = {ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0]};

    return cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2] <= BSPZeroAreaEpsilon;
}

//Drops the vertices of primitive from vertexCount on.
static void TruncatePrimitiveVertices(BSPPrimitive& primitive, std::size_t vertexCount)
{
    primitive.positions.resize(vertexCount);
    primitive.normals.resize(vertexCount);
    primitive.texcoords.resize(vertexCount);

    if (!primitive.lightmapTexcoords.empty())
        primitive.lightmapTexcoords.resize(vertexCount);
}

//Moves the vertices of primitive from firstVertex on, those of one glass face, off the buried glass faces of its model
//they touch (GetGlassSolidShift).
static void MoveOffSolid(const std::vector<BSPBuriedGlassFace>& buriedFaces, std::size_t firstVertex, BSPPrimitive& primitive)
{
    for (auto vertex = firstVertex; vertex < primitive.positions.size(); ++vertex)
    {
        auto&      position = primitive.positions[vertex];
        const auto shift    = GetGlassSolidShift(buriedFaces, position);

        position.x = static_cast<float>(position.x + shift.x);
        position.y = static_cast<float>(position.y + shift.y);
        position.z = static_cast<float>(position.z + shift.z);
    }
}

//Copies the vertices that indices first to first + count of the BSPWorld reference, which belong to one face and are
//consecutive, into primitive, and appends the indices of its triangles that have area. Lightmap coordinates are moved
//into the atlas cell of lightmapPage when the primitive is lightmapped.
static void AppendWorldTriangles(const GoldSrcRender::BSPWorld& world, std::uint32_t first, std::uint32_t count, const BSPLightmapAtlasLayout* pAtlas, std::uint32_t lightmapPage, BSPPrimitive& primitive)
{
    if (!count)
        return;

    auto minVertex = std::numeric_limits<std::uint32_t>::max();
    auto maxVertex = std::uint32_t{0};

    for (auto i = first; i < first + count; ++i)
    {
        minVertex = std::min(minVertex, world.indices[i]);
        maxVertex = std::max(maxVertex, world.indices[i]);
    }

    const auto base = static_cast<std::uint32_t>(primitive.positions.size());

    for (auto vertex = minVertex; vertex <= maxVertex; ++vertex)
    {
        primitive.positions.push_back(world.positions[vertex]);
        primitive.normals.push_back(world.normals[vertex]);
        primitive.texcoords.push_back(world.texcoords[vertex]);

        if (pAtlas)
            primitive.lightmapTexcoords.push_back(ToLightmapAtlasTexcoord(*pAtlas, lightmapPage, world.lightmapTexcoords[vertex]));
    }

    for (auto i = first; i < first + count; i += s_TriangleCorners)
    {
        const auto a = world.indices[i];
        const auto b = world.indices[i + 1];
        const auto c = world.indices[i + 2];

        if (IsZeroAreaTriangle(world.positions[a], world.positions[b], world.positions[c]))
            continue;

        primitive.indices.push_back(base + a - minVertex);
        primitive.indices.push_back(base + b - minVertex);
        primitive.indices.push_back(base + c - minVertex);
    }
}

//The surface's group, by the groups' surface ranges.
static std::vector<std::uint32_t> MapSurfaceGroups(const GoldSrcRender::BSPWorld& world)
{
    std::vector<std::uint32_t> groups(world.surfaces.size());

    for (std::uint32_t group = 0; group < world.textureGroups.size(); ++group)
    {
        const auto& textureGroup = world.textureGroups[group];

        for (auto surface = textureGroup.firstSurface; surface < textureGroup.firstSurface + textureGroup.surfaceCount; ++surface)
            groups[surface] = group;
    }

    return groups;
}

static std::vector<std::uint32_t> MapWaterGroups(const GoldSrcRender::BSPWorld& world)
{
    std::vector<std::uint32_t> groups(world.waterSurfaces.size());

    for (std::uint32_t group = 0; group < world.waterGroups.size(); ++group)
    {
        const auto& waterGroup = world.waterGroups[group];

        for (auto surface = waterGroup.firstSurface; surface < waterGroup.firstSurface + waterGroup.surfaceCount; ++surface)
            groups[surface] = group;
    }

    return groups;
}

//Adds face, a drawn face its surface material makes water, to the water primitives of its model, with key's material. Its
//texture coordinates are those of its original texinfo over its texture's size: GoldSrc draws it as an ordinary surface.
static BSPPrimitive& AddSurfaceWaterFace(const BSPConversionSource& source, std::uint32_t face, const BSPRawFace& data, const BSPMaterialKey& key, CBSPMaterialRegistry& materials, std::vector<BSPPrimitive>& primitives, std::map<std::uint32_t, std::size_t>& primitiveIndices, BSPFaceRecord& record)
{
    auto& primitive = FindPrimitive(primitives, primitiveIndices, materials.Register(key));

    record.firstIndex = static_cast<std::uint32_t>(primitive.indices.size());

    const auto original = FindOriginalTexInfo(source, GetFaceMiptex(source.reader, data));
    const auto mapping  = original != BSPNoTexInfo ? ReadTextureMapping(source.reader, original) : ReadFaceTextureMapping(source.reader, data);
    ExtractBSPFace(source.reader, face, mapping, primitive);

    return primitive;
}

/*
====================
BuildBSPModelGeometry

Every face of every model ends in exactly one place: a drawn surface of the BSPWorld (lit or unlit), a water surface
or a sky face rebuilt from the file as a fan (water materials are double sided, so the reversed fans the bridge draws
from behind are covered), or the model's list of degenerate faces, which have no area. A face that is none of these is
reported as not exported. Primitives keep the faces in file order, each with its face record. A model that holds a
point light (BSPPointLightHolders::lightHoldingModels) takes materials of its own, which shadow no light.
====================
*/
void BuildBSPModelGeometry(const BSPConversionSource& source, const BSPLightmapAtlasLayout& atlas, const BSPPointLightHolders& lightHolders, const std::vector<BSPGlassModel>& glass, const BSPContentsLiquids& contentsLiquids, CBSPMaterialRegistry& materials, std::vector<BSPModelGeometry>& models)
{
    const auto& world   = source.world;
    const auto& reader  = source.reader;
    const auto& options = source.pRequest->options;

    const auto surfaceGroups = MapSurfaceGroups(world);
    const auto waterGroups   = MapWaterGroups(world);

    const bool bLightmaps = options.bPreserveLightmaps && !world.bFullbright && atlas.pageCount;

    models.clear();
    models.resize(world.submodels.size());

    for (std::uint32_t model = 0; model < world.submodels.size(); ++model)
    {
        const auto& submodel = world.submodels[model];
        auto&       geometry = models[model];
        geometry.model       = model;

        std::array<std::map<std::uint32_t, std::size_t>, BSPGeometryKindCount> primitiveIndices;

        for (std::uint32_t i = 0; i < submodel.faceCount; ++i)
        {
            const auto  face  = submodel.firstFace + i;
            const auto& entry = world.faces[submodel.firstFaceEntry + i];
            const auto  data  = reader.ReadFace(face);

            BSPFaceRecord record;
            record.face        = face;
            record.texInfo     = data.texInfo;
            record.styles      = data.styles;
            record.lightOffset = data.lightOffset;

            BSPMaterialKey key;
            key.miptex          = GetFaceMiptex(reader, data);
            key.bOccludesLights = !lightHolders.lightHoldingModels[model];

            BSPPrimitive* pPrimitive  = nullptr;
            std::size_t   firstVertex = 0;

            const auto surfaceMaterial = entry.surface != BSPNoSurface ? FindBSPSurfaceMaterial(source, model, key.miptex) : BSPSurfaceMaterial::None;

            if (entry.surface != BSPNoSurface)
            {
                const auto& group = world.textureGroups[surfaceGroups[entry.surface]];

                //The default animation state, {}, picks the first frame an entity whose frame is 0 shows at time 0.
                key.binding         = GoldSrcRender::SelectBSPTextureFrame(world, group, {}, 0).binding;
                key.animationFirst  = group.animation.firstFrame;
                key.animationCount  = group.animation.frameCount;
                key.alternateFirst  = group.alternateAnimation.firstFrame;
                key.alternateCount  = group.alternateAnimation.frameCount;
                key.sequence        = group.fixedFrames.sequence;
                key.sequenceFrame   = group.fixedFrames.sequenceFrame;
                key.surfaceMaterial = surfaceMaterial;
            }

            if (surfaceMaterial == BSPSurfaceMaterial::Water)
            {
                key.kind = BSPGeometryKind::Water;
                UseOriginalMiptex(source, key);

                const auto kind = static_cast<std::uint32_t>(key.kind);
                pPrimitive      = &AddSurfaceWaterFace(source, face, data, key, materials, geometry.primitives[kind], primitiveIndices[kind], record);
                firstVertex     = pPrimitive->positions.size() - data.edgeCount;
            }
            else if (entry.surface != BSPNoSurface)
            {
                const auto& surface = world.surfaces[entry.surface];
                const auto& group   = world.textureGroups[surfaceGroups[entry.surface]];

                key.kind          = BSPGeometryKind::Surface;
                key.detailBinding = group.detailBinding;
                key.scrollWidth   = group.scrollWidth;
                key.bTexSpecial   = group.bUnlit;
                key.bLightmapped  = bLightmaps && !group.bUnlit;

                const bool bGlass = glass[model].amount && IsBSPGlassMiptex(source, model, key.miptex);

                if (bGlass)
                {
                    key.glassAmount     = glass[model].amount;
                    key.bOccludesLights = false;
                    UseOriginalMiptex(source, key);
                }

                pPrimitive = &FindPrimitive(geometry.primitives[static_cast<std::uint32_t>(key.kind)], primitiveIndices[static_cast<std::uint32_t>(key.kind)], materials.Register(key));

                record.sourceSurface  = entry.surface;
                record.firstIndex     = static_cast<std::uint32_t>(pPrimitive->indices.size());
                firstVertex           = pPrimitive->positions.size();
                record.textureMins[0] = entry.textureMins[0];
                record.textureMins[1] = entry.textureMins[1];

                //The lightmap rectangle as the atlas packs it, with the extents rules of the file's layout.
                if (key.bLightmapped)
                {
                    record.lightmapPage   = surface.lightmapPage;
                    record.lightmapX      = entry.lightmapX;
                    record.lightmapY      = entry.lightmapY;
                    record.lightmapWidth  = entry.lightmapWidth;
                    record.lightmapHeight = entry.lightmapHeight;
                }

                AppendWorldTriangles(world, surface.firstIndex, surface.indexCount, key.bLightmapped ? &atlas : nullptr, surface.lightmapPage, *pPrimitive);

                if (bGlass && !glass[model].buriedFaces.empty())
                    MoveOffSolid(glass[model].buriedFaces, firstVertex, *pPrimitive);
            }
            else if (entry.waterSurface != BSPNoSurface)
            {
                const auto& group = world.waterGroups[waterGroups[entry.waterSurface]];

                key.kind    = BSPGeometryKind::Water;
                key.binding = group.binding;

                const auto contentsLiquid = contentsLiquids.find({model, face});

                if (contentsLiquid != contentsLiquids.end())
                    key.contentsLiquid = contentsLiquid->second;

                pPrimitive = &FindPrimitive(geometry.primitives[static_cast<std::uint32_t>(key.kind)], primitiveIndices[static_cast<std::uint32_t>(key.kind)], materials.Register(key));

                record.sourceSurface = entry.waterSurface;
                record.firstIndex    = static_cast<std::uint32_t>(pPrimitive->indices.size());
                firstVertex          = pPrimitive->positions.size();

                ExtractBSPFace(reader, face, ReadTurbulentTextureMapping(reader, data), *pPrimitive);
            }
            else if (data.edgeCount < BSPMinFaceEdges)
            {
                geometry.degenerateFaces.push_back(face);
                continue;
            }
            else
            {
                const auto* pMiptex = reader.FindFaceMiptex(data);

                if (!pMiptex || !pMiptex->bPresent || !IsBSPSkyTextureName(pMiptex->name))
                {
                    geometry.unexportedFaces.push_back(face);
                    continue;
                }

                if (!options.bPreserveSkyGeometry)
                {
                    geometry.omittedSkyFaces.push_back(face);
                    continue;
                }

                key.kind = BSPGeometryKind::Sky;

                pPrimitive = &FindPrimitive(geometry.primitives[static_cast<std::uint32_t>(key.kind)], primitiveIndices[static_cast<std::uint32_t>(key.kind)], materials.Register(key));

                record.firstIndex = static_cast<std::uint32_t>(pPrimitive->indices.size());
                firstVertex       = pPrimitive->positions.size();
                ExtractBSPFace(reader, face, ReadFaceTextureMapping(reader, data), *pPrimitive);
            }

            record.indexCount = static_cast<std::uint32_t>(pPrimitive->indices.size()) - record.firstIndex;

            //All triangles of a face whose corners are collinear have no area.
            if (!record.indexCount)
            {
                TruncatePrimitiveVertices(*pPrimitive, firstVertex);
                geometry.degenerateFaces.push_back(face);
                continue;
            }

            pPrimitive->faces.push_back(record);
        }

        //A primitive all of whose faces were left without triangles.
        for (auto& primitives : geometry.primitives)
            primitives.erase(std::remove_if(primitives.begin(), primitives.end(), [](const BSPPrimitive& primitive) { return primitive.faces.empty(); }), primitives.end());
    }
}

//GoldSrc's Mod_LoadSubmodels spreads a submodel's bounds by a unit on every side, and R_DrawBrushModel leaves out the
//water faces of an entity whose plane distance is at most the bottom of the entity's bounds plus a unit.
static constexpr double s_SubmodelBoundsSpread   = 1;
static constexpr double s_BrushWaterBottomMargin = 1;

//The bottom of the bounds R_DrawBrushModel culls an entity showing model by, where the entity rests: a rotated one is
//bounded by a cube around its origin, as large as the model's radius (the engine's RadiusFromBounds).
static double GetBrushEntityBottom(const BSPRawModel& model, const BSPEntityInfo& info)
{
    if (!IsEntityDrawnRotated(info))
        return info.origin.z + model.mins.z - s_SubmodelBoundsSpread;

    const double mins[] = {model.mins.x - s_SubmodelBoundsSpread, model.mins.y - s_SubmodelBoundsSpread, model.mins.z - s_SubmodelBoundsSpread};
    const double maxs[] = {model.maxs.x + s_SubmodelBoundsSpread, model.maxs.y + s_SubmodelBoundsSpread, model.maxs.z + s_SubmodelBoundsSpread};

    double squaredRadius = 0;

    for (std::uint32_t axis = 0; axis < BSPAxes; ++axis)
    {
        const double corner = std::max(std::abs(mins[axis]), std::abs(maxs[axis]));
        squaredRadius += corner * corner;
    }

    return info.origin.z - std::sqrt(squaredRadius);
}

//The entities showing a brush model, for its water (see SeparateBrushWaterPlanes): whether any does, whether all of
//them are static props (BSPRenderFlagStaticProp), which never move, and, when they are, the plane distance at or below
//which R_DrawBrushModel draws none of the model's water where they rest: the lowest of their bottoms plus the margin.
struct BSPBrushWaterEntities
{
    bool                  bShown{};
    std::optional<double> staticFloor;
};

//The entities showing brush model model (renderFlags is MakeEntityRenderFlags').
static BSPBrushWaterEntities FindBrushWaterEntities(const BSPConversionSource& source, const std::vector<std::uint32_t>& renderFlags, std::uint32_t model)
{
    const auto data = source.reader.ReadModel(model);

    BSPBrushWaterEntities entities;
    bool                  bAllStatic = true;
    double                floor      = std::numeric_limits<double>::max();

    for (std::uint32_t entity = 0; entity < source.entityInfos.size(); ++entity)
    {
        const auto& info = source.entityInfos[entity];

        if (info.modelKind != BSPEntityModelKind::Inline || info.modelIndex != model)
            continue;

        entities.bShown = true;
        bAllStatic      = bAllStatic && (renderFlags[entity] & BSPRenderFlagStaticProp) != 0;
        floor           = std::min(floor, GetBrushEntityBottom(data, info) + s_BrushWaterBottomMargin);
    }

    if (entities.bShown && bAllStatic)
        entities.staticFloor = floor;

    return entities;
}

//The index among primitives of the surface or the shell (bShell) of water volume id, BSPNoWaterPrimitive without one.
static int FindWaterVolumePrimitive(const std::vector<BSPPrimitive>& primitives, std::uint32_t id, bool bShell)
{
    for (std::size_t i = 0; i < primitives.size(); ++i)
    {
        if (primitives[i].waterVolume == id && primitives[i].bWaterVolumeShell == bShell)
            return static_cast<int>(i);
    }

    return BSPNoWaterPrimitive;
}

//Sorts the thin water faces of a brush model (see SeparateBrushWaterPlanes). With staticFloor, where the model's static
//entities rest (see BSPBrushWaterEntities), the faces at or below it leave the primitives for omittedWaterFaces, and
//the others whose plane is not horizontal move to the side variants of their materials. Without it, every face moves
//to the plane variant of its material: with the distance of its plane in waterPlaneDistance, and bWaterSide when the
//plane is not horizontal. The moved faces, in file order, join primitives of their own that take the place of the thin
//ones before those of the volumes, whose indices are found again. waterGroups is MapWaterGroups'.
static void SeparateModelWater(const BSPConversionSource& source, const std::vector<std::uint32_t>& waterGroups, const std::optional<double>& staticFloor, CBSPMaterialRegistry& materials, BSPModelGeometry& geometry)
{
    auto& primitives = geometry.primitives[static_cast<std::uint32_t>(BSPGeometryKind::Water)];

    //The faces that leave the thin water, and the material each of those that stay in the asset moves to, by face.
    std::set<std::uint32_t>                leaving;
    std::map<std::uint32_t, std::uint32_t> movedMaterials;

    for (const auto& primitive : primitives)
    {
        if (primitive.waterVolume != BSPNoWaterVolume)
            continue;

        for (const auto& record : primitive.faces)
        {
            //A surface material's water is none of GoldSrc's, whose rules leave it alone.
            if (record.sourceSurface == BSPNoSurface)
                continue;

            const auto& group = source.world.waterGroups[waterGroups[record.sourceSurface]];

            if (staticFloor && group.dist <= *staticFloor)
            {
                leaving.insert(record.face);
                geometry.omittedWaterFaces.push_back(record.face);
                continue;
            }

            auto key       = materials.GetKeys()[primitive.material];
            key.bWaterSide = !group.bHorizontal;

            if (!staticFloor)
                key.waterPlaneDistance = group.dist;

            const bool bMoved = key.bWaterSide || key.waterPlaneDistance.has_value();

            if (bMoved)
            {
                leaving.insert(record.face);
                movedMaterials.emplace(record.face, materials.Register(key));
            }
        }
    }

    if (leaving.empty())
        return;

    const auto records = TakeWaterFaces(primitives, leaving);

    std::vector<BSPPrimitive>            movedPrimitives;
    std::map<std::uint32_t, std::size_t> movedPrimitiveIndices;

    for (const auto& [face, material] : movedMaterials)
    {
        auto& primitive = FindPrimitive(movedPrimitives, movedPrimitiveIndices, material);
        auto  record    = records.at(face);

        record.firstIndex = static_cast<std::uint32_t>(primitive.indices.size());
        ExtractBSPFace(source.reader, face, ReadTurbulentTextureMapping(source.reader, source.reader.ReadFace(face)), primitive);
        record.indexCount = static_cast<std::uint32_t>(primitive.indices.size()) - record.firstIndex;

        primitive.faces.push_back(record);
    }

    const auto IsVolumePrimitive = [](const BSPPrimitive& primitive) {
        return primitive.waterVolume != BSPNoWaterVolume;
    };
    const auto firstVolume = std::find_if(primitives.begin(), primitives.end(), IsVolumePrimitive);
    primitives.insert(firstVolume, std::make_move_iterator(movedPrimitives.begin()), std::make_move_iterator(movedPrimitives.end()));

    //The thin primitives before those of the volumes changed.
    for (auto& volume : geometry.waterVolumes)
    {
        if (volume.surfacePrimitive != BSPNoWaterPrimitive)
            volume.surfacePrimitive = FindWaterVolumePrimitive(primitives, volume.id, false);

        if (volume.shellPrimitive != BSPNoWaterPrimitive)
            volume.shellPrimitive = FindWaterVolumePrimitive(primitives, volume.id, true);
    }

    std::sort(geometry.omittedWaterFaces.begin(), geometry.omittedWaterFaces.end());
}

void SeparateBrushWaterPlanes(const BSPConversionSource& source, const std::vector<std::uint32_t>& renderFlags, CBSPMaterialRegistry& materials, std::vector<BSPModelGeometry>& models, CConversionDiagnostics& diagnostics)
{
    const auto waterGroups = MapWaterGroups(source.world);

    for (std::uint32_t model = BSPWorldModel + 1; model < models.size(); ++model)
    {
        const auto entities = FindBrushWaterEntities(source, renderFlags, model);

        if (!entities.bShown)
            continue;

        auto& geometry = models[model];
        SeparateModelWater(source, waterGroups, entities.staticFloor, materials, geometry);

        if (!geometry.omittedWaterFaces.empty())
        {
            const auto message = "model " + std::to_string(model) + ": " + std::to_string(geometry.omittedWaterFaces.size()) +
                " water faces lie at the bottom of its static entities' bounds, where GoldSrc draws no water of a brush entity; they are listed in the model's omittedWaterFaces";
            diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::UnexportedFace, message);
        }
    }
}
} // namespace GoldSrcAssetConverter
