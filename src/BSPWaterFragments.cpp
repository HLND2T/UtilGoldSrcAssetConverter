#include "BSPWaterFragments.h"

#include "BSPWaterGeometry.h"

#include <cmath>
#include <cstddef>
#include <utility>

namespace GoldSrcAssetConverter
{
//The model's bounds clip every face by its six axial planes.
constexpr std::uint64_t s_BoxPlanes = 6;

//The clips one node of a split spends: the fragment is tested against the node's plane, then clipped to both sides.
constexpr std::uint64_t s_SplitNodeClips = 2;

//A fragment on its way down a subtree: the polygon, and the child slot it enters, a node's child on one side.
struct BSPWaterSplitItem
{
    std::vector<Vector3d> polygon{};
    std::uint32_t         node{};
    std::size_t           side{};
};

//Finds the fragments of one model's water within a budget, as FindWaterFragments describes.
class CWaterFragmentFinder
{
public:
    CWaterFragmentFinder(const BSPModelWater& water, const BSPPointHull& hull, const BSPWaterBudget& budget) :
        m_Water(water), m_Hull(hull), m_Budget(budget)
    {
        m_Planes.reserve(hull.planes.size());

        for (const auto& plane : hull.planes)
            m_Planes.push_back(MakeWaterPlane(plane));

        //Each cell's leaf is a child of its parent node, on the side of the last half-space of its path.
        m_SlotCells.assign(hull.nodes.size() * BSPNodeChildren, BSPNoWaterCell);

        for (std::uint32_t i = 0; i < water.cells.size(); ++i)
        {
            const auto& cell = water.cells[i];
            const auto  side = cell.halfSpaces.back().bFront ? BSPFrontChild : BSPBackChild;

            m_SlotCells[cell.parent * BSPNodeChildren + side] = i;
        }

        m_Center = (water.mins + water.maxs) * 0.5;
        m_Radius = Length(water.maxs - water.mins) * 0.5;
    }

    //Finds the fragments of every cell. False when they take more clips or fragments than the budget allows. The faces
    //cost a known number of clips, each of a cell's faces clipped by its other half-spaces (and tested against them for
    //coincidence) and by the bounds, so they are budgeted up front; the splits are counted as they go.
    bool FindFragments()
    {
        std::uint64_t faceClips = 0;

        for (const auto& cell : m_Water.cells)
        {
            const std::uint64_t halfSpaces = cell.halfSpaces.size();
            faceClips += halfSpaces * (halfSpaces + s_BoxPlanes);
        }

        if (faceClips > m_Budget.maxClips)
            return false;

        m_Clips = faceClips;

        for (std::uint32_t i = 0; i < m_Water.cells.size(); ++i)
        {
            if (!FindCellFragments(i))
                return false;
        }

        return true;
    }

    std::vector<BSPWaterFragment> TakeFragments()
    {
        return std::move(m_Fragments);
    }

private:
    //The unit normal of the half-space's kept side, and its offset: a point x is kept where dot(normal, x) - offset is
    //not negative.
    Vector3d GetKeptNormal(const BSPCellHalfSpace& halfSpace) const
    {
        const auto& plane = m_Planes[halfSpace.plane];

        return halfSpace.bFront ? plane.normal : plane.normal * -1.0;
    }

    double GetKeptOffset(const BSPCellHalfSpace& halfSpace) const
    {
        const auto& plane = m_Planes[halfSpace.plane];

        return halfSpace.bFront ? plane.dist : -plane.dist;
    }

    //Whether the boundaries of two half-spaces are within BSPWaterLengthEpsilon of each other over the model's bounds,
    //with their kept sides the same way (bSameSide) or opposite: their normals differ by no more than that over the
    //bounds' radius, nor their distances at the bounds' center.
    bool AreHalfSpacesOnOnePlane(const BSPCellHalfSpace& a, const BSPCellHalfSpace& b, bool bSameSide) const
    {
        const auto   normalA = GetKeptNormal(a);
        const auto   normalB = bSameSide ? GetKeptNormal(b) : GetKeptNormal(b) * -1.0;
        const double offsetA = GetKeptOffset(a);
        const double offsetB = bSameSide ? GetKeptOffset(b) : -GetKeptOffset(b);

        const double normalGap = Length(normalA - normalB) * m_Radius;
        const double centerGap = std::fabs((Dot(normalA, m_Center) - offsetA) - (Dot(normalB, m_Center) - offsetB));

        return normalGap <= BSPWaterLengthEpsilon && centerGap <= BSPWaterLengthEpsilon;
    }

    //Whether the cell lies between the two sides of one plane, which leaves it no volume.
    bool IsCellEmpty(const BSPWaterCell& cell) const
    {
        const auto& path = cell.halfSpaces;

        for (std::size_t i = 0; i < path.size(); ++i)
        {
            for (std::size_t j = i + 1; j < path.size(); ++j)
            {
                if (AreHalfSpacesOnOnePlane(path[i], path[j], false))
                    return true;
            }
        }

        return false;
    }

    //Whether an earlier half-space of the path coincides with the i-th, whose face it has then found already.
    bool IsFaceFoundBefore(const BSPWaterCell& cell, std::size_t i) const
    {
        for (std::size_t j = 0; j < i; ++j)
        {
            if (AreHalfSpacesOnOnePlane(cell.halfSpaces[j], cell.halfSpaces[i], true))
                return true;
        }

        return false;
    }

    //The cell's face on the plane of its i-th half-space: the plane clipped by the model's bounds and every other
    //half-space of the cell but those that coincide with it. Empty when the plane has no normal or the clipping leaves
    //fewer than three vertices; the face may still have no area.
    std::vector<Vector3d> MakeCellFace(const BSPWaterCell& cell, std::size_t i) const
    {
        const auto& path  = cell.halfSpaces;
        const auto& plane = m_Planes[path[i].plane];

        const bool bSurface = Dot(plane.normal, plane.normal) > 0;

        if (!bSurface)
            return {};

        auto polygon = MakePlaneSquare(plane, m_Center, m_Water.mins, m_Water.maxs);
        ClipPolygonByBox(polygon, m_Water.mins, m_Water.maxs);

        for (std::size_t j = 0; j < path.size(); ++j)
        {
            const bool bOwnPlane = j == i || AreHalfSpacesOnOnePlane(path[i], path[j], true);

            if (bOwnPlane)
                continue;

            ClipPolygonByPlane(polygon, m_Planes[path[j].plane], path[j].bFront);

            if (polygon.size() < 3)
                return {};
        }

        return polygon;
    }

    //Finds the fragments of the cell's faces, walking its path again from the model's root to find each face's node and
    //the sibling subtree across it. False when the budget runs out.
    bool FindCellFragments(std::uint32_t cellIndex)
    {
        const auto& cell = m_Water.cells[cellIndex];

        if (IsCellEmpty(cell))
            return true;

        auto node = static_cast<std::uint32_t>(m_Hull.headNodes[m_Water.model]);

        for (std::size_t i = 0; i < cell.halfSpaces.size(); ++i)
        {
            const auto& halfSpace = cell.halfSpaces[i];
            const bool  bNewFace  = !IsFaceFoundBefore(cell, i);

            if (bNewFace)
            {
                auto face = MakeCellFace(cell, i);

                if (HasPolygonArea(face))
                {
                    const auto outward     = GetKeptNormal(halfSpace) * -1.0;
                    const auto siblingSide = halfSpace.bFront ? BSPBackChild : BSPFrontChild;

                    if (!SplitFace(cellIndex, outward, {std::move(face), node, siblingSide}))
                        return false;
                }
            }

            node = static_cast<std::uint32_t>(m_Hull.nodes[node].children[halfSpace.bFront ? BSPFrontChild : BSPBackChild]);
        }

        return true;
    }

    //Pushes a face of the cell down the subtree its first item enters, into a fragment per leaf it reaches. A fragment
    //that lies on a node's plane (a plane a malformed tree repeats below the face's own, or one nearly parallel to it)
    //goes to the side across the face, where the region it bounds is, rather than being clipped by the noise of the
    //plane's distance. False when the budget runs out.
    bool SplitFace(std::uint32_t cellIndex, const Vector3d& outward, BSPWaterSplitItem first)
    {
        std::vector<BSPWaterSplitItem> stack;
        stack.push_back(std::move(first));

        while (!stack.empty())
        {
            auto item = std::move(stack.back());
            stack.pop_back();

            const auto child = m_Hull.nodes[item.node].children[item.side];

            if (child < 0)
            {
                const bool bFragment = HasPolygonArea(item.polygon);

                if (bFragment)
                {
                    if (m_Fragments.size() >= m_Budget.maxFragments)
                        return false;

                    const auto leaf      = static_cast<std::uint32_t>(GetBSPChildLeaf(child));
                    const auto otherCell = m_SlotCells[item.node * BSPNodeChildren + item.side];

                    m_Fragments.push_back({cellIndex, otherCell, leaf, outward, std::move(item.polygon)});
                }

                continue;
            }

            m_Clips += s_SplitNodeClips;

            if (m_Clips > m_Budget.maxClips)
                return false;

            const auto  node  = static_cast<std::uint32_t>(child);
            const auto& plane = m_Planes[m_Hull.nodes[node].plane];

            if (IsPolygonOnPlane(item.polygon, plane))
            {
                const auto side = Dot(plane.normal, outward) >= 0 ? BSPFrontChild : BSPBackChild;
                stack.push_back({std::move(item.polygon), node, side});
                continue;
            }

            auto front = item.polygon;
            ClipPolygonByPlane(front, plane, true);

            auto back = std::move(item.polygon);
            ClipPolygonByPlane(back, plane, false);

            if (front.size() >= 3)
                stack.push_back({std::move(front), node, BSPFrontChild});

            if (back.size() >= 3)
                stack.push_back({std::move(back), node, BSPBackChild});
        }

        return true;
    }

    const BSPModelWater&  m_Water;
    const BSPPointHull&   m_Hull;
    const BSPWaterBudget& m_Budget;

    std::vector<BSPWaterPlane>    m_Planes;
    std::vector<std::uint32_t>    m_SlotCells;
    Vector3d                      m_Center{};
    double                        m_Radius{};
    std::uint64_t                 m_Clips{};
    std::vector<BSPWaterFragment> m_Fragments;
};

BSPWaterFragments FindWaterFragments(const BSPModelWater& water, const BSPPointHull& hull, const BSPWaterBudget& budget)
{
    BSPWaterFragments result;

    CWaterFragmentFinder finder(water, hull, budget);
    result.bWithinBudget = finder.FindFragments();

    if (result.bWithinBudget)
        result.fragments = finder.TakeFragments();

    return result;
}
} // namespace GoldSrcAssetConverter
