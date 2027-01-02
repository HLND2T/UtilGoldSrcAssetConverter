#include "BSPWaterVolumeBuilder.h"

#include "BSPWaterBodies.h"
#include "BSPWaterFragments.h"
#include "BSPWaterPush.h"
#include "BSPWaterShell.h"
#include "BSPWaterTreeSplitter.h"

#include <algorithm>
#include <cstddef>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace GoldSrcAssetConverter
{
//A group's material before a surface of it gives one.
constexpr std::uint32_t s_NoMaterial = std::numeric_limits<std::uint32_t>::max();

//Whether a source's water is placed in the map, where the other sources' water meets it.
static bool IsPlacedWater(const BSPWaterVolumeSource& source)
{
    return source.block != BSPWaterVolumeBlock::RotatedEntity;
}

//The placements of the brush water sources whose water is placed.
static std::vector<BSPWaterPlacement> GetBrushWaterPlacements(const std::vector<BSPWaterVolumeSource>& sources)
{
    std::vector<BSPWaterPlacement> placements;

    for (const auto& source : sources)
    {
        if (source.placement.model != BSPWorldModel && IsPlacedWater(source))
            placements.push_back(source.placement);
    }

    return placements;
}

//The water cells of a source's model: the world's liquid leaves, or a brush entity's non-empty leaves with its skin.
static BSPModelWater FindSourceWater(const BSPPointHull& hull, const BSPWaterPlacement& placement, const BSPWaterBudget& budget)
{
    if (placement.model == BSPWorldModel)
        return FindModelWater(hull, placement.model, placement.mins, placement.maxs, budget);

    return FindBrushWater(hull, placement.model, placement.mins, placement.maxs, placement.contents, budget);
}

//The plane of a node on a cell's BSP path, facing out of the cell, which lies on the half-space's side of it.
static BSPWaterPlane MakeOutwardCellPlane(const BSPRawPlane& raw, const BSPCellHalfSpace& halfSpace)
{
    const auto plane = MakeWaterPlane(raw);

    if (!halfSpace.bFront)
        return plane;

    return {plane.normal * -1.0, -plane.dist, plane.rawNormal * -1.0, -plane.rawDist, plane.rawScale};
}

//The cells of a body of the model's water, each with the planes of its BSP path facing out of it.
static std::vector<BSPWaterVolumeCell> MakeBodyCells(const BSPPointHull& hull, const BSPModelWater& water, const BSPWaterBody& body)
{
    std::vector<BSPWaterVolumeCell> cells;

    for (const auto index : body.cells)
    {
        const auto& waterCell = water.cells[index];

        BSPWaterVolumeCell cell;
        cell.leaf = waterCell.leaf;

        for (const auto& halfSpace : waterCell.halfSpaces)
            cell.planes.push_back(MakeOutwardCellPlane(hull.planes[halfSpace.plane], halfSpace));

        cells.push_back(std::move(cell));
    }

    return cells;
}

//A body as RelateWaterBodies takes it before its mesh is built: Unmatched, without neighbors, with its liquid and the
//reason the source gives against volumes.
static BSPPlacedWaterBody MakeUnmeshedBody(const BSPWaterBody& body, BSPWaterVolumeBlock block)
{
    BSPPlacedWaterBody placed;
    placed.result = BSPWaterMeshResult::Unmatched;
    placed.liquid = body.contents;
    placed.block  = block;

    return placed;
}

//A group of bodies, its reason coming from a body of a model.
static BSPWaterVolumeGroup MakeGroup(BSPWaterVolumeBlock block, std::size_t model, std::size_t body, std::uint32_t bodyCount)
{
    BSPWaterVolumeGroup group;
    group.block     = block;
    group.model     = static_cast<std::uint32_t>(model);
    group.body      = static_cast<std::uint32_t>(body);
    group.bodyCount = bodyCount;

    return group;
}

//Whether a body of the model has a surface, whose faces give its group a material.
static bool HasSurfaces(const BSPWaterVolumeModel& model)
{
    return std::any_of(model.bodies.begin(), model.bodies.end(), [](const BSPWaterVolumeBody& body) { return !body.surface.empty(); });
}

//The material of each turbulent face of a source, by the face's index into the BSP's faces.
static std::unordered_map<std::uint32_t, std::uint32_t> MapFaceMaterials(const BSPWaterVolumeSource& source)
{
    std::unordered_map<std::uint32_t, std::uint32_t> materials;

    for (std::size_t i = 0; i < source.faces.size() && i < source.materials.size(); ++i)
        materials.emplace(source.faces[i].face, source.materials[i]);

    return materials;
}

//Takes the material of each face of the body's surface as its group's, groupMaterial (s_NoMaterial before a face of
//the group gives one). False when a face is drawn with another material than the group's.
static bool TakeGroupMaterial(const BSPWaterVolumeBody& body, const std::unordered_map<std::uint32_t, std::uint32_t>& faceMaterials, std::uint32_t& groupMaterial)
{
    for (const auto& surfaceFace : body.surface)
    {
        const auto found = faceMaterials.find(surfaceFace.face);

        if (found == faceMaterials.end())
            continue;

        if (groupMaterial != s_NoMaterial && groupMaterial != found->second)
            return false;

        groupMaterial = found->second;
    }

    return true;
}

//Whether nothing can be seen through a body of source, faceMaterials being the source's (MapFaceMaterials): it holds lava,
//or every face of its surface is drawn with an opaque material, or every face of the source when the body has no surface,
//as one whose mesh was never built.
static bool IsOpaqueBody(const BSPWaterVolumeSource& source, const BSPWaterVolumeBody& body, const std::unordered_map<std::uint32_t, std::uint32_t>& faceMaterials)
{
    if (body.contents == BSPContentsLava)
        return true;

    const auto IsOpaqueMaterial = [&source](std::uint32_t material) {
        return source.opaqueMaterials.count(material) != 0;
    };

    if (body.surface.empty())
        return !source.materials.empty() && std::all_of(source.materials.begin(), source.materials.end(), IsOpaqueMaterial);

    return std::all_of(body.surface.begin(), body.surface.end(), [&](const BSPWaterSurfaceFace& surfaceFace) {
        const auto found = faceMaterials.find(surfaceFace.face);
        return found != faceMaterials.end() && IsOpaqueMaterial(found->second);
    });
}

//Whether welding the body's mesh left a turbulent face of its surface that faces out of it without triangles: no air
//triangle of the mesh lies on it, so a volume would draw none of it, though it covers part of the body's air faces.
static bool LosesSurfaceFace(const BSPWaterBodyMesh& mesh, const std::vector<BSPWaterSurfaceFace>& surface)
{
    std::unordered_set<std::uint32_t> drawnFaces;

    for (const auto& triangle : mesh.triangles)
    {
        if (triangle.kind == BSPWaterFaceKind::Air)
            drawnFaces.insert(triangle.source);
    }

    const auto IsLost = [&drawnFaces](const BSPWaterSurfaceFace& surfaceFace) {
        return surfaceFace.bFacesOut && drawnFaces.count(surfaceFace.face) == 0;
    };

    return std::any_of(surface.begin(), surface.end(), IsLost);
}

//Builds the volumes of the sources, as BuildWaterVolumes describes.
class CWaterVolumeBuilder
{
public:
    CWaterVolumeBuilder(const BSPPointHull& hull, const std::vector<BSPWaterVolumeSource>& sources, const BSPWaterBudget& budget) :
        m_Hull(hull),
        m_Sources(sources),
        m_Budget(budget),
        m_BrushWater(GetBrushWaterPlacements(sources))
    {
    }

    BSPWaterVolumes Build()
    {
        m_Placed.resize(m_Sources.size());
        m_Volumes.models.resize(m_Sources.size());

        for (std::size_t model = 0; model < m_Sources.size(); ++model)
            BuildModel(model);

        AssignGroups(RelateWaterBodies(m_Placed));

        const auto groupMaterials = MarkSeveralMaterialGroups();
        MarkOpaqueGroups(groupMaterials);
        MarkNoSurfaceGroups(groupMaterials);
        AssignGroupMaterials(groupMaterials);
        DropThinWaterMeshes();

        return std::move(m_Volumes);
    }

private:
    //Finds the bodies of a source's water and, unless the source gives a reason against volumes, their meshes.
    void BuildModel(std::size_t model)
    {
        const auto& source = m_Sources[model];
        auto&       placed = m_Placed[model];
        auto&       volume = m_Volumes.models[model];

        placed.entity = source.placement.entity;
        placed.bMoves = source.bMoves;

        //Cells beyond the budget leave fragments that are not within it either.
        const auto water     = FindSourceWater(m_Hull, source.placement, m_Budget);
        const auto fragments = water.bWithinBudget ? FindWaterFragments(water, m_Hull, m_Budget) : BSPWaterFragments{};

        if (!fragments.bWithinBudget)
        {
            volume.bOutOfBudget = true;
            return;
        }

        const auto bodies = FindWaterBodies(water, fragments);
        placed.leafBodies = MapWaterLeavesToBodies(water, bodies);

        for (const auto& body : bodies)
        {
            placed.bodies.push_back(MakeUnmeshedBody(body, source.block));

            BSPWaterVolumeBody volumeBody;
            volumeBody.contents = body.contents;
            volumeBody.cells    = MakeBodyCells(m_Hull, water, body);
            volume.bodies.push_back(std::move(volumeBody));
        }

        if (source.block != BSPWaterVolumeBlock::None || bodies.empty())
            return;

        if (!MeshBodies(model, water, fragments, bodies))
            MarkOutOfBudget(model);
    }

    //Builds the meshes of a source's bodies, and gives RelateWaterBodies their neighbors as soon as the placement finds
    //them, then their results. False when a step took more than the budget.
    bool MeshBodies(std::size_t model, const BSPModelWater& water, const BSPWaterFragments& fragments, const std::vector<BSPWaterBody>& bodies)
    {
        const auto& source       = m_Sources[model];
        auto        placedShells = PlaceWaterBodyShells(FindWaterBodyShells(bodies, water, m_Hull, fragments), bodies, m_Hull, source.placement, m_BrushWater, m_Budget);

        if (!placedShells.bWithinBudget)
            return false;

        TakePlacement(model, placedShells);

        auto surfaces = MatchWaterSurfaces(placedShells.shells, source.faces, m_Budget);

        if (!surfaces.bWithinBudget)
            return false;

        const auto meshes = WeldWaterBodyMeshes(placedShells.shells, surfaces.bodies, source.faces, m_Budget);

        if (!meshes.bWithinBudget)
            return false;

        auto pushed = PushWaterBodyMeshes(meshes, placedShells.shells, surfaces.bodies, source.faces, m_Hull, source.placement, m_Placed[model].leafBodies, m_BrushWater, m_Budget);

        if (!pushed.bWithinBudget)
            return false;

        TakeMeshes(model, pushed, surfaces);

        return true;
    }

    //Gives the bodies of a source the neighbors their placement found, and MixedLiquid when their shells meet another
    //liquid.
    void TakePlacement(std::size_t model, BSPPlacedWaterShells& placedShells)
    {
        auto& bodies = m_Placed[model].bodies;

        for (std::size_t body = 0; body < bodies.size(); ++body)
        {
            bodies[body].neighbors = std::move(placedShells.neighbors[body]);

            if (placedShells.shells[body].bMixedLiquid)
                bodies[body].block = BSPWaterVolumeBlock::MixedLiquid;
        }
    }

    //Whether a body could be a volume but for its neighbors and the face its mesh lost: no reason is known against it,
    //its model does not move, and its mesh is closed, pushed or not. A body that cannot be one keeps its own reason, of
    //which a lost face is often only a consequence.
    static bool CanBeVolume(const BSPPlacedWaterBodies& placed, const BSPPlacedWaterBody& body)
    {
        const bool bMeshed = body.result == BSPWaterMeshResult::Closed || body.result == BSPWaterMeshResult::Exposed;

        return body.block == BSPWaterVolumeBlock::None && !placed.bMoves && bMeshed;
    }

    //Gives the bodies of a source their pushed meshes' results and the water hiding them, and LostSurface to those
    //that could be volumes but whose meshes lost a face of their surface, and keeps their meshes, surfaces and buried
    //faces.
    void TakeMeshes(std::size_t model, BSPWaterMeshes& pushed, BSPWaterSurfaces& surfaces)
    {
        auto& bodies = m_Placed[model].bodies;

        for (std::size_t body = 0; body < bodies.size(); ++body)
        {
            auto& placedBody = bodies[body];
            auto& mesh       = pushed.bodies[body];
            auto& surface    = surfaces.bodies[body];

            placedBody.result       = mesh.result;
            placedBody.bLiquidStays = mesh.bLiquidStays;
            placedBody.neighbors.insert(placedBody.neighbors.end(), mesh.hidingWater.begin(), mesh.hidingWater.end());

            if (CanBeVolume(m_Placed[model], placedBody) && LosesSurfaceFace(mesh, surface.faces))
                placedBody.block = BSPWaterVolumeBlock::LostSurface;

            auto& volumeBody       = m_Volumes.models[model].bodies[body];
            volumeBody.failures    = std::move(mesh.failures);
            volumeBody.mesh        = std::move(mesh);
            volumeBody.surface     = std::move(surface.faces);
            volumeBody.buriedFaces = std::move(surface.buriedFaces);
        }
    }

    //Makes the bodies of a source whose step took more than the budget OutOfBudget, unless they have a reason already;
    //they keep the neighbors their placement found.
    void MarkOutOfBudget(std::size_t model)
    {
        m_Volumes.models[model].bOutOfBudget = true;

        for (auto& body : m_Placed[model].bodies)
        {
            if (body.block == BSPWaterVolumeBlock::None)
                body.block = BSPWaterVolumeBlock::OutOfBudget;
        }
    }

    //Gives each body its group and reason, and finds the groups: a group that is no volume takes the reason of its first
    //body with one, or NoPushedBody when none has one, as RelateWaterBodies makes a group of Exposed bodies only no
    //volume.
    void AssignGroups(const std::vector<std::vector<BSPWaterBodyRelation>>& relations)
    {
        auto& groups = m_Volumes.groups;

        for (std::size_t model = 0; model < relations.size(); ++model)
        {
            for (std::size_t body = 0; body < relations[model].size(); ++body)
            {
                const auto& relation   = relations[model][body];
                auto&       volumeBody = m_Volumes.models[model].bodies[body];

                volumeBody.group = relation.group;
                volumeBody.block = relation.block;

                //RelateWaterBodies numbers the groups in the order of their first bodies.
                if (relation.group == groups.size())
                    groups.push_back(MakeGroup(relation.bVolume ? BSPWaterVolumeBlock::None : BSPWaterVolumeBlock::NoPushedBody, model, body, 0));

                auto& group = groups[relation.group];
                ++group.bodyCount;

                //RelateWaterBodies gives no body NoPushedBody, so the first body with a reason replaces it for good.
                if (group.block == BSPWaterVolumeBlock::NoPushedBody && relation.block != BSPWaterVolumeBlock::None)
                    group = MakeGroup(relation.block, model, body, group.bodyCount);
            }
        }
    }

    //Makes the volume groups whose surfaces are drawn with several materials SeveralMaterials, and returns the material
    //of each group's surfaces, s_NoMaterial for a group without one.
    std::vector<std::uint32_t> MarkSeveralMaterialGroups()
    {
        auto&                      groups = m_Volumes.groups;
        std::vector<std::uint32_t> groupMaterials(groups.size(), s_NoMaterial);

        for (std::size_t model = 0; model < m_Sources.size(); ++model)
        {
            const auto& bodies = m_Volumes.models[model].bodies;

            if (!HasSurfaces(m_Volumes.models[model]))
                continue;

            const auto faceMaterials = MapFaceMaterials(m_Sources[model]);

            for (std::size_t body = 0; body < bodies.size(); ++body)
            {
                auto& group = groups[bodies[body].group];

                if (group.block == BSPWaterVolumeBlock::None && !TakeGroupMaterial(bodies[body], faceMaterials, groupMaterials[bodies[body].group]))
                    group = MakeGroup(BSPWaterVolumeBlock::SeveralMaterials, model, body, group.bodyCount);
            }
        }

        return groupMaterials;
    }

    //Makes OpaqueLiquid the volume groups whose surfaces are drawn with an opaque material, groupMaterials being
    //MarkSeveralMaterialGroups', and the groups of opaque bodies only, whatever else keeps them from being volumes: thin
    //faces lose nothing there. Water that lava keeps from being a volume has its own reason still.
    void MarkOpaqueGroups(const std::vector<std::uint32_t>& groupMaterials)
    {
        auto&             groups = m_Volumes.groups;
        std::vector<bool> allOpaque(groups.size(), true);

        for (std::size_t model = 0; model < m_Sources.size(); ++model)
        {
            const auto& bodies          = m_Volumes.models[model].bodies;
            const auto& opaqueMaterials = m_Sources[model].opaqueMaterials;
            const auto  faceMaterials   = MapFaceMaterials(m_Sources[model]);

            for (std::size_t body = 0; body < bodies.size(); ++body)
            {
                const auto index = bodies[body].group;
                auto&      group = groups[index];

                if (!IsOpaqueBody(m_Sources[model], bodies[body], faceMaterials))
                    allOpaque[index] = false;

                if (group.block == BSPWaterVolumeBlock::None && opaqueMaterials.count(groupMaterials[index]) != 0)
                    group = MakeGroup(BSPWaterVolumeBlock::OpaqueLiquid, model, body, group.bodyCount);
            }
        }

        for (std::size_t group = 0; group < groups.size(); ++group)
        {
            if (allOpaque[group])
                groups[group].block = BSPWaterVolumeBlock::OpaqueLiquid;
        }
    }

    //Makes the volume groups without a surface NoSurface, groupMaterials being MarkSeveralMaterialGroups'.
    void MarkNoSurfaceGroups(const std::vector<std::uint32_t>& groupMaterials)
    {
        auto& groups = m_Volumes.groups;

        for (std::size_t group = 0; group < groups.size(); ++group)
        {
            if (groups[group].block == BSPWaterVolumeBlock::None && groupMaterials[group] == s_NoMaterial)
                groups[group].block = BSPWaterVolumeBlock::NoSurface;
        }
    }

    //Gives the volume groups the material of their surfaces, groupMaterials being MarkSeveralMaterialGroups'.
    void AssignGroupMaterials(const std::vector<std::uint32_t>& groupMaterials)
    {
        auto& groups = m_Volumes.groups;

        for (std::size_t group = 0; group < groups.size(); ++group)
        {
            if (groups[group].block == BSPWaterVolumeBlock::None)
                groups[group].material = groupMaterials[group];
        }
    }

    //Drops the meshes, surfaces, buried faces and cells of the bodies whose groups stay thin water.
    void DropThinWaterMeshes()
    {
        for (auto& model : m_Volumes.models)
        {
            for (auto& body : model.bodies)
            {
                if (m_Volumes.groups[body.group].block == BSPWaterVolumeBlock::None)
                    continue;

                body.mesh        = {};
                body.surface     = {};
                body.buriedFaces = {};
                body.cells       = {};
            }
        }
    }

    const BSPPointHull&                      m_Hull;
    const std::vector<BSPWaterVolumeSource>& m_Sources;
    const BSPWaterBudget&                    m_Budget;

    //The placements of the brush water the sources place, the sources' bodies as RelateWaterBodies takes them, and the
    //volumes being built.
    std::vector<BSPWaterPlacement>    m_BrushWater{};
    std::vector<BSPPlacedWaterBodies> m_Placed{};
    BSPWaterVolumes                   m_Volumes{};
};

bool IsWaterVolumeSurfaceTriangle(const BSPWaterVolumeBody& body, const BSPWaterMeshTriangle& triangle)
{
    return triangle.kind == BSPWaterFaceKind::Air && !body.surface.empty();
}

std::set<std::uint32_t> CollectWaterVolumeFaces(const std::vector<const BSPWaterVolumeBody*>& bodies)
{
    std::set<std::uint32_t> faces;

    for (const auto* pBody : bodies)
    {
        for (const auto& surfaceFace : pBody->surface)
            faces.insert(surfaceFace.face);

        faces.insert(pBody->buriedFaces.begin(), pBody->buriedFaces.end());
    }

    return faces;
}

BSPWaterVolumes BuildWaterVolumes(const BSPPointHull& hull, const std::vector<BSPWaterVolumeSource>& sources, const BSPWaterBudget& budget)
{
    CWaterVolumeBuilder builder(hull, sources, budget);

    return builder.Build();
}
} // namespace GoldSrcAssetConverter
