#include "BSPWaterRelations.h"

#include <cstddef>

namespace GoldSrcAssetConverter
{
//The representative of a body's group in the union-find links (path halving).
static std::size_t FindGroupRoot(std::vector<std::size_t>& links, std::size_t body)
{
    while (links[body] != body)
    {
        links[body] = links[links[body]];
        body        = links[body];
    }

    return body;
}

std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> MapWaterLeavesToBodies(const BSPModelWater& water, const std::vector<BSPWaterBody>& bodies)
{
    std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> leafBodies;

    for (std::uint32_t body = 0; body < bodies.size(); ++body)
    {
        for (const auto cell : bodies[body].cells)
        {
            //The bodies come in order, so a leaf's last body is this one's when it has it.
            auto& leafBodiesOfCell = leafBodies[water.cells[cell].leaf];

            if (leafBodiesOfCell.empty() || leafBodiesOfCell.back() != body)
                leafBodiesOfCell.push_back(body);
        }
    }

    return leafBodies;
}

//Keeps the first reason a body cannot be a volume.
static void KeepFirstBlock(BSPWaterVolumeBlock& block, BSPWaterVolumeBlock reason)
{
    if (block == BSPWaterVolumeBlock::None)
        block = reason;
}

//The reason a body knows of itself, before its neighbors: the caller's, its model moving, or its mesh not closed.
static BSPWaterVolumeBlock GetOwnBlock(const BSPPlacedWaterBodies& placed, const BSPPlacedWaterBody& body)
{
    if (body.block != BSPWaterVolumeBlock::None)
        return body.block;

    if (placed.bMoves)
        return BSPWaterVolumeBlock::Moves;

    const bool bMeshClosesBody = body.result == BSPWaterMeshResult::Closed || body.result == BSPWaterMeshResult::Exposed;

    return bMeshClosesBody ? BSPWaterVolumeBlock::None : BSPWaterVolumeBlock::NotClosed;
}

//Relates the bodies of the map's models, as RelateWaterBodies describes, numbering the bodies of all the models in
//turn.
class CWaterBodyRelater
{
public:
    explicit CWaterBodyRelater(const std::vector<BSPPlacedWaterBodies>& models) :
        m_Models(models)
    {
        std::size_t bodies = 0;

        for (std::size_t model = 0; model < models.size(); ++model)
        {
            m_FirstBodies.push_back(bodies);
            m_ModelOfEntity.emplace(models[model].entity, model);
            bodies += models[model].bodies.size();
        }

        m_Links.resize(bodies);
        m_Blocks.resize(bodies);

        for (std::size_t body = 0; body < bodies; ++body)
            m_Links[body] = body;
    }

    //Joins each body to its neighbors and finds the bodies that cannot be volumes.
    void JoinNeighbors()
    {
        for (std::size_t model = 0; model < m_Models.size(); ++model)
        {
            const auto& placed = m_Models[model];

            for (std::size_t body = 0; body < placed.bodies.size(); ++body)
            {
                const auto  index      = m_FirstBodies[model] + body;
                const auto& placedBody = placed.bodies[body];

                m_Blocks[index] = GetOwnBlock(placed, placedBody);
                JoinBodyNeighbors(index, placedBody);
            }
        }
    }

    //The relation of each body of each model.
    std::vector<std::vector<BSPWaterBodyRelation>> Relate()
    {
        const auto               bodies = m_Links.size();
        std::vector<bool>        bGroupCannotBe(bodies);
        std::vector<bool>        bGroupHasClosed(bodies);
        std::vector<std::size_t> roots(bodies);

        for (std::size_t model = 0; model < m_Models.size(); ++model)
        {
            const auto& placed = m_Models[model];

            for (std::size_t body = 0; body < placed.bodies.size(); ++body)
            {
                const auto index = m_FirstBodies[model] + body;
                const auto root  = FindGroupRoot(m_Links, index);
                roots[index]     = root;

                bGroupCannotBe[root]  = bGroupCannotBe[root] || m_Blocks[index] != BSPWaterVolumeBlock::None;
                bGroupHasClosed[root] = bGroupHasClosed[root] || placed.bodies[body].result == BSPWaterMeshResult::Closed;
            }
        }

        std::unordered_map<std::size_t, std::uint32_t> groups;
        std::vector<std::vector<BSPWaterBodyRelation>> relations(m_Models.size());

        for (std::size_t model = 0; model < m_Models.size(); ++model)
        {
            for (std::size_t body = 0; body < m_Models[model].bodies.size(); ++body)
            {
                const auto index = m_FirstBodies[model] + body;
                const auto root  = roots[index];
                const auto group = groups.emplace(root, static_cast<std::uint32_t>(groups.size())).first->second;

                relations[model].push_back({!bGroupCannotBe[root] && bGroupHasClosed[root], group, m_Blocks[index]});
            }
        }

        return relations;
    }

private:
    //The bodies of the leaf a neighbor names, and the model they are of; nullptr when no model is placed by its entity
    //or no body of it holds the leaf.
    const std::vector<std::uint32_t>* FindNeighborBodies(const BSPWaterNeighbor& neighbor, std::size_t& model) const
    {
        const auto placedModel = m_ModelOfEntity.find(neighbor.entity);

        if (placedModel == m_ModelOfEntity.end())
            return nullptr;

        model = placedModel->second;

        const auto& leafBodies = m_Models[model].leafBodies;
        const auto  leaf       = leafBodies.find(neighbor.leaf);

        if (leaf == leafBodies.end() || leaf->second.empty())
            return nullptr;

        return &leaf->second;
    }

    //Joins a body to each of its neighbors' bodies, and finds whether one keeps it from being a volume: one it cannot
    //tell, of a leaf more than one body holds, as one it cannot find.
    void JoinBodyNeighbors(std::size_t index, const BSPPlacedWaterBody& body)
    {
        for (const auto& neighbor : body.neighbors)
        {
            std::size_t model   = 0;
            const auto* pBodies = FindNeighborBodies(neighbor, model);

            if (!pBodies)
            {
                KeepFirstBlock(m_Blocks[index], BSPWaterVolumeBlock::UnknownNeighbor);
                continue;
            }

            if (pBodies->size() > 1)
                KeepFirstBlock(m_Blocks[index], BSPWaterVolumeBlock::AmbiguousNeighbor);

            for (const auto other : *pBodies)
                JoinNeighborBody(index, body, model, other);
        }
    }

    //Joins a body to a body of the model, and finds whether that one keeps it from being a volume: one the model does
    //not have, a liquid of its own, or Liquid triangles staying as the body's do.
    void JoinNeighborBody(std::size_t index, const BSPPlacedWaterBody& body, std::size_t model, std::uint32_t other)
    {
        const auto& bodies = m_Models[model].bodies;

        if (other >= bodies.size())
        {
            KeepFirstBlock(m_Blocks[index], BSPWaterVolumeBlock::UnknownNeighbor);
            return;
        }

        const auto& otherBody = bodies[other];

        if (otherBody.liquid != body.liquid)
            KeepFirstBlock(m_Blocks[index], BSPWaterVolumeBlock::OtherLiquid);

        if (body.bLiquidStays && otherBody.bLiquidStays)
            KeepFirstBlock(m_Blocks[index], BSPWaterVolumeBlock::BothStay);

        const auto root      = FindGroupRoot(m_Links, index);
        const auto otherRoot = FindGroupRoot(m_Links, m_FirstBodies[model] + other);
        m_Links[root]        = otherRoot;
    }

    const std::vector<BSPPlacedWaterBodies>& m_Models;

    //The index of each model's first body among all the bodies, and the model each entity places.
    std::vector<std::size_t>                       m_FirstBodies{};
    std::unordered_map<std::uint32_t, std::size_t> m_ModelOfEntity{};

    //The union-find links of the bodies, and why each cannot be a volume.
    std::vector<std::size_t>         m_Links{};
    std::vector<BSPWaterVolumeBlock> m_Blocks{};
};

std::vector<std::vector<BSPWaterBodyRelation>> RelateWaterBodies(const std::vector<BSPPlacedWaterBodies>& models)
{
    CWaterBodyRelater relater(models);
    relater.JoinNeighbors();

    return relater.Relate();
}
} // namespace GoldSrcAssetConverter
