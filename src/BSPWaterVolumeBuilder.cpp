#include "BSPWaterVolumeBuilder.h"

#include "BSPWaterBodies.h"
#include "BSPWaterFragments.h"
#include "BSPWaterPush.h"
#include "BSPWaterShell.h"
#include "BSPWaterTreeSplitter.h"

#include <cstddef>
#include <limits>
#include <unordered_map>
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

//The material of each turbulent face of a source, by the face's index into the BSP's faces.
static std::unordered_map<std::uint32_t, std::uint32_t> MapFaceMaterials(const BSPWaterVolumeSource& source)
{
    std::unordered_map<std::uint32_t, std::uint32_t> materials;

    for (std::size_t i = 0; i < source.faces.size() && i < source.materials.size(); ++i)
        materials.emplace(source.faces[i].face, source.materials[i]);

    return materials;
}

//Whether a face of the body's surface is drawn with another material than groupMaterial, that of the faces of its
//group before it (s_NoMaterial before the first). groupMaterial becomes the material of the body's last face.
static bool HasOtherMaterial(const BSPWaterVolumeBody& body, const std::unordered_map<std::uint32_t, std::uint32_t>& faceMaterials, std::uint32_t& groupMaterial)
{
    for (const auto& taken : body.surface)
    {
        const auto found = faceMaterials.find(taken.face);

        if (found == faceMaterials.end())
            continue;

        if (groupMaterial != s_NoMaterial && groupMaterial != found->second)
            return true;

        groupMaterial = found->second;
    }

    return false;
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

        FindGroups(RelateWaterBodies(m_Placed));
        CheckGroupMaterials();
        KeepVolumeMeshes();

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

        const auto water     = FindSourceWater(m_Hull, source.placement, m_Budget);
        const auto fragments = FindWaterFragments(water, m_Hull, m_Budget);

        if (!fragments.bWithinBudget)
        {
            volume.bOutOfBudget = true;
            return;
        }

        const auto bodies = FindWaterBodies(water, fragments);
        placed.leafBodies = MapWaterLeavesToBodies(water, bodies);

        for (const auto& body : bodies)
        {
            placed.bodies.push_back({BSPWaterMeshResult::Unmatched, false, body.contents, {}, source.block});
            volume.bodies.push_back({body.contents});
        }

        if (source.block != BSPWaterVolumeBlock::None || bodies.empty())
            return;

        if (MeshBodies(model, water, fragments, bodies))
            return;

        volume.bOutOfBudget = true;

        for (auto& body : placed.bodies)
            body.block = BSPWaterVolumeBlock::OutOfBudget;
    }

    //Builds the meshes of a source's bodies, and gives RelateWaterBodies their results and neighbors. False when a step
    //took more than the budget.
    bool MeshBodies(std::size_t model, const BSPModelWater& water, const BSPWaterFragments& fragments, const std::vector<BSPWaterBody>& bodies)
    {
        const auto& source       = m_Sources[model];
        auto        placedShells = PlaceWaterBodyShells(FindWaterBodyShells(bodies, water, m_Hull, fragments), bodies, m_Hull, source.placement, m_BrushWater, m_Budget);

        if (!placedShells.bWithinBudget)
            return false;

        auto surfaces = MatchWaterSurfaces(placedShells.shells, source.faces, m_Budget);

        if (!surfaces.bWithinBudget)
            return false;

        const auto meshes = WeldWaterBodyMeshes(placedShells.shells, surfaces.bodies, source.faces, m_Budget);

        if (!meshes.bWithinBudget)
            return false;

        auto pushed = PushWaterBodyMeshes(meshes, placedShells.shells, surfaces.bodies, source.faces, m_Hull, source.placement, m_BrushWater, m_Budget);

        if (!pushed.bWithinBudget)
            return false;

        for (std::size_t body = 0; body < bodies.size(); ++body)
        {
            auto& placedBody = m_Placed[model].bodies[body];
            auto& mesh       = pushed.bodies[body];

            placedBody.result       = mesh.result;
            placedBody.bLiquidStays = mesh.bLiquidStays;
            placedBody.neighbors    = std::move(placedShells.neighbors[body]);
            placedBody.neighbors.insert(placedBody.neighbors.end(), mesh.hidingWater.begin(), mesh.hidingWater.end());

            if (placedShells.shells[body].bMixedLiquid)
                placedBody.block = BSPWaterVolumeBlock::MixedLiquid;

            auto& volumeBody   = m_Volumes.models[model].bodies[body];
            volumeBody.mesh    = std::move(mesh);
            volumeBody.surface = std::move(surfaces.bodies[body].faces);
        }

        return true;
    }

    //Gives each body its group and reason, and finds the groups: a group that is none takes the reason of its first
    //body with one, or NoClosedBody when none has one, as RelateWaterBodies makes a group of Exposed bodies only none.
    void FindGroups(const std::vector<std::vector<BSPWaterBodyRelation>>& relations)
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
                {
                    const auto block = relation.bVolume ? BSPWaterVolumeBlock::None : BSPWaterVolumeBlock::NoClosedBody;
                    groups.push_back({block, static_cast<std::uint32_t>(model), static_cast<std::uint32_t>(body), 0});
                }

                auto& group = groups[relation.group];
                ++group.bodyCount;

                //RelateWaterBodies gives no body NoClosedBody, so the first body with a reason replaces it for good.
                if (group.block == BSPWaterVolumeBlock::NoClosedBody && relation.block != BSPWaterVolumeBlock::None)
                    group = {relation.block, static_cast<std::uint32_t>(model), static_cast<std::uint32_t>(body), group.bodyCount};
            }
        }
    }

    //Makes the volume groups whose surfaces are drawn with several materials, or none, none.
    void CheckGroupMaterials()
    {
        auto&                      groups = m_Volumes.groups;
        std::vector<std::uint32_t> groupMaterials(groups.size(), s_NoMaterial);

        for (std::size_t model = 0; model < m_Sources.size(); ++model)
        {
            const auto  faceMaterials = MapFaceMaterials(m_Sources[model]);
            const auto& bodies        = m_Volumes.models[model].bodies;

            for (std::size_t body = 0; body < bodies.size(); ++body)
            {
                auto& group = groups[bodies[body].group];

                if (group.block == BSPWaterVolumeBlock::None && HasOtherMaterial(bodies[body], faceMaterials, groupMaterials[bodies[body].group]))
                    group = {BSPWaterVolumeBlock::SeveralMaterials, static_cast<std::uint32_t>(model), static_cast<std::uint32_t>(body), group.bodyCount};
            }
        }

        for (std::size_t group = 0; group < groups.size(); ++group)
        {
            if (groups[group].block == BSPWaterVolumeBlock::None && groupMaterials[group] == s_NoMaterial)
                groups[group].block = BSPWaterVolumeBlock::NoSurface;
        }
    }

    //Drops the meshes and surfaces of the bodies whose groups are none.
    void KeepVolumeMeshes()
    {
        for (auto& model : m_Volumes.models)
        {
            for (auto& body : model.bodies)
            {
                if (m_Volumes.groups[body.group].block == BSPWaterVolumeBlock::None)
                    continue;

                body.mesh    = {};
                body.surface = {};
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

BSPWaterVolumes BuildWaterVolumes(const BSPPointHull& hull, const std::vector<BSPWaterVolumeSource>& sources, const BSPWaterBudget& budget)
{
    CWaterVolumeBuilder builder(hull, sources, budget);

    return builder.Build();
}
} // namespace GoldSrcAssetConverter
