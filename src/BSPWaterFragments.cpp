#include "BSPWaterFragments.h"

#include "BSPWaterGeometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <utility>

namespace GoldSrcAssetConverter
{
//How often finding a cell's faces compares a pair of its half-spaces at the most: IsCellEmpty and IsFaceFoundBefore
//once each, and MakeCellFace once for the face of either.
constexpr std::uint64_t s_PairComparisons = 4;

//The half-space comparisons finding the faces of a cell of the given half-spaces takes at the most.
static std::uint64_t GetMostPairComparisons(std::uint64_t halfSpaces)
{
    return s_PairComparisons * (halfSpaces * (halfSpaces - 1) / 2);
}

//A piece of a face on its way down a subtree: the polygon, and the child slot it enters, a node's child on one side.
struct BSPWaterSplitPiece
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
        m_Water(water), m_Hull(hull), m_Budget(budget), m_BoxPlanes(MakeBoxPlanes(water.mins, water.maxs))
    {
        m_Planes.reserve(hull.planes.size());

        for (const auto& plane : hull.planes)
            m_Planes.push_back(MakeWaterPlane(plane));

        //Each cell's leaf is a child of its parent node, on the side of the last half-space of its path.
        m_SlotCells.assign(hull.nodes.size() * BSPNodeChildren, BSPNoWaterCell);

        for (std::uint32_t i = 0; i < water.cells.size(); ++i)
        {
            const auto& cell                                                                       = water.cells[i];
            m_SlotCells[cell.parent * BSPNodeChildren + GetHalfSpaceChild(cell.halfSpaces.back())] = i;
        }

        m_Center = (water.mins + water.maxs) * 0.5;
        m_Radius = Length(water.maxs - water.mins) * 0.5;
    }

    //Finds the fragments of every cell. False when the work or the vertices held exceed the budget, which each step
    //checks as it spends them, before the next.
    bool FindFragments()
    {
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

    std::uint64_t GetWork() const
    {
        return m_Work;
    }

    std::size_t GetPeakHeldVertices() const
    {
        return m_PeakHeldVertices;
    }

private:
    //Spends work; false when the work spent exceeds the budget.
    bool SpendWork(std::uint64_t work)
    {
        m_Work += work;

        return m_Work <= m_Budget.maxWork;
    }

    //Holds the vertices of a fragment or of a piece still to split; false when the vertices held exceed the budget.
    bool HoldVertices(std::size_t count)
    {
        m_HeldVertices += count;
        m_PeakHeldVertices = std::max(m_PeakHeldVertices, m_HeldVertices);

        return m_HeldVertices <= m_Budget.maxHeldVertices;
    }

    //Releases the vertices of a piece taken up to split.
    void ReleaseVertices(std::size_t count)
    {
        m_HeldVertices -= count;
    }

    //The unit normal of the half-space's kept side: a point x is kept where dot(normal, x) - GetKeptOffset is not
    //negative.
    Vector3d GetKeptNormal(const BSPCellHalfSpace& halfSpace) const
    {
        const auto& plane = m_Planes[halfSpace.plane];

        return halfSpace.bFront ? plane.normal : plane.normal * -1.0;
    }

    //The offset of the half-space's kept side along GetKeptNormal.
    double GetKeptOffset(const BSPCellHalfSpace& halfSpace) const
    {
        const auto& plane = m_Planes[halfSpace.plane];

        return halfSpace.bFront ? plane.dist : -plane.dist;
    }

    //Whether the boundaries of two half-spaces are within BSPWaterLengthEpsilon of each other over the model's bounds,
    //with their kept sides the same way (bSameSide) or opposite. Over the ball around the bounds' center that holds
    //them, the boundaries are at most their normals' difference times its radius plus their distance at its center
    //apart. The half-space of a plane without a normal is a constant, not a boundary, and coincides with none.
    bool AreHalfSpacesOnOnePlane(const BSPCellHalfSpace& a, const BSPCellHalfSpace& b, bool bSameSide) const
    {
        if (!HasPlaneNormal(m_Planes[a.plane]) || !HasPlaneNormal(m_Planes[b.plane]))
            return false;

        const auto   normalA = GetKeptNormal(a);
        const auto   normalB = bSameSide ? GetKeptNormal(b) : GetKeptNormal(b) * -1.0;
        const double offsetA = GetKeptOffset(a);
        const double offsetB = bSameSide ? GetKeptOffset(b) : -GetKeptOffset(b);

        const double normalGap = Length(normalA - normalB) * m_Radius;
        const double centerGap = std::fabs((Dot(normalA, m_Center) - offsetA) - (Dot(normalB, m_Center) - offsetB));

        return normalGap + centerGap <= BSPWaterLengthEpsilon;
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

    //Makes the cell's face on the plane of its i-th half-space: the plane clipped by the model's bounds and every other
    //half-space of the cell but those that coincide with it. The face is empty when the plane has no normal or a
    //half-space clips it away, and may still have no area. False when the budget runs out.
    bool MakeCellFace(const BSPWaterCell& cell, std::size_t i, std::vector<Vector3d>& face)
    {
        face.clear();

        const auto& path  = cell.halfSpaces;
        const auto& plane = m_Planes[path[i].plane];

        if (!HasPlaneNormal(plane))
            return true;

        face = MakePlaneSquare(plane, m_Center, m_Water.mins, m_Water.maxs);

        for (const auto& boxPlane : m_BoxPlanes)
        {
            if (!SpendWork(face.size()))
                return false;

            ClipPolygonByPlane(face, boxPlane, true);
        }

        for (std::size_t j = 0; j < path.size() && face.size() >= BSPMinPolygonVertices; ++j)
        {
            const bool bOwnPlane = j == i || AreHalfSpacesOnOnePlane(path[i], path[j], true);

            if (bOwnPlane)
                continue;

            if (!SpendWork(face.size()))
                return false;

            ClipPolygonByPlane(face, m_Planes[path[j].plane], path[j].bFront);
        }

        if (face.size() < BSPMinPolygonVertices)
            face.clear();

        return true;
    }

    //Finds the fragments of the cell's faces, walking its path again from the model's root to find each face's node and
    //the sibling subtree across it. False when the budget runs out.
    bool FindCellFragments(std::uint32_t cellIndex)
    {
        const auto& cell = m_Water.cells[cellIndex];

        if (!SpendWork(GetMostPairComparisons(cell.halfSpaces.size())))
            return false;

        if (IsCellEmpty(cell))
            return true;

        auto node = static_cast<std::uint32_t>(m_Hull.headNodes[m_Water.model]);

        for (std::size_t i = 0; i < cell.halfSpaces.size(); ++i)
        {
            const bool bNewFace = !IsFaceFoundBefore(cell, i);

            if (bNewFace && !FindFaceFragments(cellIndex, i, node))
                return false;

            node = static_cast<std::uint32_t>(m_Hull.nodes[node].children[GetHalfSpaceChild(cell.halfSpaces[i])]);
        }

        return true;
    }

    //Finds the fragments of the cell's face on the plane of its i-th half-space, which is node's. False when the budget
    //runs out.
    bool FindFaceFragments(std::uint32_t cellIndex, std::size_t i, std::uint32_t node)
    {
        const auto& cell      = m_Water.cells[cellIndex];
        const auto& halfSpace = cell.halfSpaces[i];

        std::vector<Vector3d> face;

        if (!MakeCellFace(cell, i, face) || !SpendWork(face.size()))
            return false;

        if (!HasPolygonArea(face))
            return true;

        return SplitFace(cellIndex, GetKeptNormal(halfSpace) * -1.0, {std::move(face), node, GetHalfSpaceSibling(halfSpace)});
    }

    //Holds a piece of a split and pushes it on the stack, or drops it when it has too few vertices for area. False when
    //the budget runs out.
    bool PushPiece(std::vector<BSPWaterSplitPiece>& stack, BSPWaterSplitPiece piece)
    {
        if (piece.polygon.size() < BSPMinPolygonVertices)
            return true;

        if (!HoldVertices(piece.polygon.size()))
            return false;

        stack.push_back(std::move(piece));

        return true;
    }

    //Keeps a piece that reached the leaf child names as a fragment of the cell's face, when it has area. False when the
    //budget runs out.
    bool AddFragment(std::uint32_t cellIndex, const Vector3d& outward, BSPWaterSplitPiece piece, std::int32_t child)
    {
        if (!SpendWork(piece.polygon.size()))
            return false;

        const bool bHasArea = HasPolygonArea(piece.polygon);

        if (!bHasArea)
            return true;

        if (!HoldVertices(piece.polygon.size()))
            return false;

        const auto leaf      = static_cast<std::uint32_t>(GetBSPChildLeaf(child));
        const auto otherCell = m_SlotCells[piece.node * BSPNodeChildren + piece.side];

        m_Fragments.push_back({cellIndex, otherCell, leaf, outward, std::move(piece.polygon)});

        return true;
    }

    //Pushes a face of the cell down the subtree its first piece enters, into a fragment per leaf it reaches. A piece
    //that lies on a node's plane (a plane a malformed tree repeats below the face's own, or one nearly parallel to it)
    //goes to the side across the face, where the region it bounds is, rather than being clipped by the noise of the
    //plane's distance. False when the budget runs out.
    bool SplitFace(std::uint32_t cellIndex, const Vector3d& outward, BSPWaterSplitPiece first)
    {
        std::vector<BSPWaterSplitPiece> stack;

        if (!PushPiece(stack, std::move(first)))
            return false;

        while (!stack.empty())
        {
            auto piece = std::move(stack.back());
            stack.pop_back();
            ReleaseVertices(piece.polygon.size());

            const auto child = m_Hull.nodes[piece.node].children[piece.side];

            if (child < 0)
            {
                if (!AddFragment(cellIndex, outward, std::move(piece), child))
                    return false;

                continue;
            }

            const auto  node  = static_cast<std::uint32_t>(child);
            const auto& plane = m_Planes[m_Hull.nodes[node].plane];

            if (!SpendWork(piece.polygon.size()))
                return false;

            if (IsPolygonOnPlane(piece.polygon, plane))
            {
                const auto side = Dot(plane.normal, outward) >= 0 ? BSPFrontChild : BSPBackChild;

                if (!PushPiece(stack, {std::move(piece.polygon), node, side}))
                    return false;

                continue;
            }

            //One clip for each side.
            if (!SpendWork(BSPNodeChildren * piece.polygon.size()))
                return false;

            auto front = piece.polygon;
            ClipPolygonByPlane(front, plane, true);

            auto back = std::move(piece.polygon);
            ClipPolygonByPlane(back, plane, false);

            if (!PushPiece(stack, {std::move(front), node, BSPFrontChild}) || !PushPiece(stack, {std::move(back), node, BSPBackChild}))
                return false;
        }

        return true;
    }

    const BSPModelWater&                          m_Water;
    const BSPPointHull&                           m_Hull;
    const BSPWaterBudget&                         m_Budget;
    const std::array<BSPWaterPlane, BSPBoxPlanes> m_BoxPlanes;

    std::vector<BSPWaterPlane>    m_Planes{};
    std::vector<std::uint32_t>    m_SlotCells{};
    Vector3d                      m_Center{};
    double                        m_Radius{};
    std::uint64_t                 m_Work{};
    std::size_t                   m_HeldVertices{};
    std::size_t                   m_PeakHeldVertices{};
    std::vector<BSPWaterFragment> m_Fragments{};
};

BSPWaterFragments FindWaterFragments(const BSPModelWater& water, const BSPPointHull& hull, const BSPWaterBudget& budget)
{
    BSPWaterFragments result;

    CWaterFragmentFinder finder(water, hull, budget);
    result.bWithinBudget = finder.FindFragments();

    if (result.bWithinBudget)
        result.fragments = finder.TakeFragments();

    result.work             = finder.GetWork();
    result.peakHeldVertices = finder.GetPeakHeldVertices();

    return result;
}
} // namespace GoldSrcAssetConverter
