#include "BSPWaterTreeSplitter.h"

#include <algorithm>
#include <utility>

namespace GoldSrcAssetConverter
{
bool HasModelTree(const BSPPointHull& hull, std::uint32_t model)
{
    return model < hull.headNodes.size() && hull.headNodes[model] >= 0;
}

std::vector<Vector3d> OffsetPolygon(std::vector<Vector3d> polygon, const Vector3d& offset)
{
    for (auto& vertex : polygon)
        vertex = vertex + offset;

    return polygon;
}

BSPWaterBounds GetOffsetPolygonBounds(const std::vector<Vector3d>& polygon, const Vector3d& offset)
{
    BSPWaterBounds bounds{polygon.front(), polygon.front()};

    for (const auto& vertex : polygon)
    {
        bounds.mins = {std::min(bounds.mins.x, vertex.x), std::min(bounds.mins.y, vertex.y), std::min(bounds.mins.z, vertex.z)};
        bounds.maxs = {std::max(bounds.maxs.x, vertex.x), std::max(bounds.maxs.y, vertex.y), std::max(bounds.maxs.z, vertex.z)};
    }

    return {bounds.mins + offset, bounds.maxs + offset};
}

bool AreBoundsNear(const BSPWaterBounds& a, const BSPWaterBounds& b)
{
    const bool bNearX = a.mins.x <= b.maxs.x + BSPWaterLengthEpsilon && b.mins.x <= a.maxs.x + BSPWaterLengthEpsilon;
    const bool bNearY = a.mins.y <= b.maxs.y + BSPWaterLengthEpsilon && b.mins.y <= a.maxs.y + BSPWaterLengthEpsilon;
    const bool bNearZ = a.mins.z <= b.maxs.z + BSPWaterLengthEpsilon && b.mins.z <= a.maxs.z + BSPWaterLengthEpsilon;

    return bNearX && bNearY && bNearZ;
}

std::int32_t GetPlacedLeafContents(const BSPPointHull& hull, const BSPWaterPlacement& placement, std::uint32_t leaf)
{
    const auto contents = hull.leafContents[leaf];

    if (placement.model == BSPWorldModel || contents == BSPContentsEmpty)
        return contents;

    return placement.contents;
}

CWaterTreeSplitter::CWaterTreeSplitter(const BSPPointHull& hull, const std::vector<BSPWaterPlane>& planes, CWaterBudgetMeter& meter) :
    m_Hull(hull), m_Planes(planes), m_Meter(meter)
{
}

BSPWaterSplitStep CWaterTreeSplitter::SplitByModel(std::vector<Vector3d> polygon, const Vector3d& toward, const BSPWaterPlacement& placement, const LeafVisitor& visitLeaf, const BeyondVisitor& visitBeyond)
{
    if (placement.model != BSPWorldModel)
    {
        const auto clipped = ClipToBounds(polygon, toward, placement, visitBeyond);

        if (clipped != BSPWaterSplitStep::Continue)
            return clipped;
    }

    std::vector<BSPWaterSplitPiece> stack;

    if (!PushPiece(stack, {std::move(polygon), m_Hull.headNodes[placement.model]}))
        return BSPWaterSplitStep::OutOfBudget;

    while (!stack.empty())
    {
        auto piece = std::move(stack.back());
        stack.pop_back();
        m_Meter.ReleaseVertices(piece.polygon.size());

        if (piece.child < 0)
        {
            const auto step = visitLeaf(std::move(piece.polygon), static_cast<std::uint32_t>(GetBSPChildLeaf(piece.child)));

            if (step == BSPWaterSplitStep::Stop)
                ReleaseStack(stack);

            if (step != BSPWaterSplitStep::Continue)
                return step;

            continue;
        }

        const auto& node  = m_Hull.nodes[static_cast<std::size_t>(piece.child)];
        const auto& plane = m_Planes[node.plane];

        //Testing it against the node's plane.
        if (!m_Meter.SpendWork(piece.polygon.size()))
            return BSPWaterSplitStep::OutOfBudget;

        if (IsPolygonOnPlane(piece.polygon, plane))
        {
            const auto side = Dot(plane.normal, toward) >= 0 ? BSPFrontChild : BSPBackChild;

            if (!PushPiece(stack, {std::move(piece.polygon), node.children[side]}))
                return BSPWaterSplitStep::OutOfBudget;

            continue;
        }

        //One clip for each side.
        if (!m_Meter.SpendWork(BSPNodeChildren * piece.polygon.size()))
            return BSPWaterSplitStep::OutOfBudget;

        auto front = piece.polygon;
        ClipPolygonByPlane(front, plane, true);

        auto back = std::move(piece.polygon);
        ClipPolygonByPlane(back, plane, false);

        if (!PushPiece(stack, {std::move(front), node.children[BSPFrontChild]}) || !PushPiece(stack, {std::move(back), node.children[BSPBackChild]}))
            return BSPWaterSplitStep::OutOfBudget;
    }

    return BSPWaterSplitStep::Continue;
}

BSPWaterSplitStep CWaterTreeSplitter::ClipToBounds(std::vector<Vector3d>& polygon, const Vector3d& toward, const BSPWaterPlacement& placement, const BeyondVisitor& visitBeyond)
{
    for (const auto& side : MakeBoxPlanes(placement.mins, placement.maxs))
    {
        if (polygon.size() < BSPMinPolygonVertices)
            break;

        //Testing it against the side.
        if (!m_Meter.SpendWork(polygon.size()))
            return BSPWaterSplitStep::OutOfBudget;

        if (IsPolygonOnPlane(polygon, side))
        {
            if (Dot(side.normal, toward) >= 0)
                continue;

            return visitBeyond(std::exchange(polygon, {}));
        }

        //One clip for each side.
        if (!m_Meter.SpendWork(BSPNodeChildren * polygon.size()))
            return BSPWaterSplitStep::OutOfBudget;

        auto beyond = polygon;
        ClipPolygonByPlane(beyond, side, false);
        ClipPolygonByPlane(polygon, side, true);

        const auto step = visitBeyond(std::move(beyond));

        if (step != BSPWaterSplitStep::Continue)
            return step;
    }

    return BSPWaterSplitStep::Continue;
}

bool CWaterTreeSplitter::PushPiece(std::vector<BSPWaterSplitPiece>& stack, BSPWaterSplitPiece piece)
{
    if (piece.polygon.size() < BSPMinPolygonVertices)
        return true;

    if (!m_Meter.HoldVertices(piece.polygon.size()))
        return false;

    stack.push_back(std::move(piece));

    return true;
}

void CWaterTreeSplitter::ReleaseStack(std::vector<BSPWaterSplitPiece>& stack)
{
    for (const auto& piece : stack)
        m_Meter.ReleaseVertices(piece.polygon.size());

    stack.clear();
}
} // namespace GoldSrcAssetConverter
