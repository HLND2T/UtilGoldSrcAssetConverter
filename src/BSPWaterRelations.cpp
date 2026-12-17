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

std::unordered_map<std::uint32_t, std::uint32_t> MapWaterLeavesToBodies(const BSPModelWater& water, const std::vector<BSPWaterBody>& bodies)
{
    std::unordered_map<std::uint32_t, std::uint32_t> leafBodies;

    for (std::uint32_t body = 0; body < bodies.size(); ++body)
    {
        for (const auto cell : bodies[body].cells)
        {
            const auto [found, bAdded] = leafBodies.emplace(water.cells[cell].leaf, body);

            if (!bAdded && found->second != body)
                found->second = BSPUnknownWaterBody;
        }
    }

    return leafBodies;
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
        m_bCannotBe.resize(bodies);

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
                const bool  bMesh      = placedBody.result == BSPWaterMeshResult::Closed || placedBody.result == BSPWaterMeshResult::Exposed;

                m_bCannotBe[index] = placed.bMoves || !bMesh;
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

                bGroupCannotBe[root]  = bGroupCannotBe[root] || m_bCannotBe[index];
                bGroupHasClosed[root] = bGroupHasClosed[root] || placed.bodies[body].result == BSPWaterMeshResult::Closed;
            }
        }

        std::unordered_map<std::size_t, std::uint32_t> groups;
        std::vector<std::vector<BSPWaterBodyRelation>> relations(m_Models.size());

        for (std::size_t model = 0; model < m_Models.size(); ++model)
        {
            for (std::size_t body = 0; body < m_Models[model].bodies.size(); ++body)
            {
                const auto root  = roots[m_FirstBodies[model] + body];
                const auto group = groups.emplace(root, static_cast<std::uint32_t>(groups.size())).first->second;

                relations[model].push_back({!bGroupCannotBe[root] && bGroupHasClosed[root], group});
            }
        }

        return relations;
    }

private:
    //The body of the map a neighbor names, with its index among all the bodies; nullptr when no model is placed by its
    //entity or no body of it holds its leaf.
    const BSPPlacedWaterBody* FindNeighborBody(const BSPWaterNeighbor& neighbor, std::size_t& index) const
    {
        const auto model = m_ModelOfEntity.find(neighbor.entity);

        if (model == m_ModelOfEntity.end())
            return nullptr;

        const auto& placed = m_Models[model->second];
        const auto  leaf   = placed.leafBodies.find(neighbor.leaf);

        if (leaf == placed.leafBodies.end() || leaf->second == BSPUnknownWaterBody || leaf->second >= placed.bodies.size())
            return nullptr;

        index = m_FirstBodies[model->second] + leaf->second;

        return &placed.bodies[leaf->second];
    }

    //Joins a body to each of its neighbors, and finds whether one keeps it from being a volume.
    void JoinBodyNeighbors(std::size_t index, const BSPPlacedWaterBody& body)
    {
        for (const auto& neighbor : body.neighbors)
        {
            std::size_t other  = 0;
            const auto* pOther = FindNeighborBody(neighbor, other);

            if (!pOther)
            {
                m_bCannotBe[index] = true;
                continue;
            }

            const bool bBothStay = body.bLiquidStays && pOther->bLiquidStays;
            m_bCannotBe[index]   = m_bCannotBe[index] || bBothStay || pOther->liquid != body.liquid;

            const auto root      = FindGroupRoot(m_Links, index);
            const auto otherRoot = FindGroupRoot(m_Links, other);
            m_Links[root]        = otherRoot;
        }
    }

    const std::vector<BSPPlacedWaterBodies>& m_Models;

    //The index of each model's first body among all the bodies, and the model each entity places.
    std::vector<std::size_t>                       m_FirstBodies{};
    std::unordered_map<std::uint32_t, std::size_t> m_ModelOfEntity{};

    //The union-find links of the bodies, and whether each cannot be a volume.
    std::vector<std::size_t> m_Links{};
    std::vector<bool>        m_bCannotBe{};
};

std::vector<std::vector<BSPWaterBodyRelation>> RelateWaterBodies(const std::vector<BSPPlacedWaterBodies>& models)
{
    CWaterBodyRelater relater(models);
    relater.JoinNeighbors();

    return relater.Relate();
}
} // namespace GoldSrcAssetConverter
