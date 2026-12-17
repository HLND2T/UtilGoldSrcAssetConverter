#include "BSPWaterPlacement.h"

#include "BSPWaterBudgetMeter.h"
#include "BSPWaterGeometry.h"

#include <algorithm>
#include <iterator>
#include <utility>

namespace GoldSrcAssetConverter
{
//The model index of the world, in whose tree every other model's water is placed.
constexpr std::uint32_t s_WorldModel = 0;

//The work of comparing a face's bounds with a model's.
constexpr std::uint64_t s_BoundsComparisonWork = 1;

//A piece of an air face on its way down another model's tree, in that model's coordinates: the polygon, and the child
//it enters, a node when not negative, else a leaf.
struct BSPWaterDescentPiece
{
    std::vector<Vector3d> polygon{};
    std::int32_t          child{};
};

//A piece of an air face, in its own model's coordinates, with what the models it went down put outside it, and whether
//that is another liquid than its body's.
struct BSPWaterPlacedPiece
{
    BSPWaterFaceKind      kind{};
    bool                  bOtherLiquid{};
    std::vector<Vector3d> polygon{};
};

//The pieces of an air face, in its own model's coordinates: those still in the air, to be checked against the next
//model, and those a model put something else outside.
struct BSPWaterFacePieces
{
    std::vector<BSPWaterPlacedPiece> air{};
    std::vector<BSPWaterPlacedPiece> placed{};
};

//Axis-aligned bounds in the world's coordinates.
struct BSPWaterBounds
{
    Vector3d mins{};
    Vector3d maxs{};
};

//The kind of a boundary face against contents another model puts outside it.
static BSPWaterFaceKind ClassifyOutside(std::int32_t contents)
{
    if (contents == BSPContentsEmpty)
        return BSPWaterFaceKind::Air;

    if (IsLiquidContents(contents))
        return BSPWaterFaceKind::Liquid;

    if (contents == BSPContentsSky)
        return BSPWaterFaceKind::Sky;

    return BSPWaterFaceKind::Solid;
}

//The polygon moved by offset.
static std::vector<Vector3d> OffsetPolygon(std::vector<Vector3d> polygon, const Vector3d& offset)
{
    for (auto& vertex : polygon)
        vertex = vertex + offset;

    return polygon;
}

//The bounds of the polygon moved by offset.
static BSPWaterBounds GetOffsetPolygonBounds(const std::vector<Vector3d>& polygon, const Vector3d& offset)
{
    BSPWaterBounds bounds{polygon.front(), polygon.front()};

    for (const auto& vertex : polygon)
    {
        bounds.mins = {std::min(bounds.mins.x, vertex.x), std::min(bounds.mins.y, vertex.y), std::min(bounds.mins.z, vertex.z)};
        bounds.maxs = {std::max(bounds.maxs.x, vertex.x), std::max(bounds.maxs.y, vertex.y), std::max(bounds.maxs.z, vertex.z)};
    }

    return {bounds.mins + offset, bounds.maxs + offset};
}

//Whether two bounds overlap or come within BSPWaterLengthEpsilon of each other on every axis.
static bool AreBoundsNear(const BSPWaterBounds& a, const BSPWaterBounds& b)
{
    const bool bNearX = a.mins.x <= b.maxs.x + BSPWaterLengthEpsilon && b.mins.x <= a.maxs.x + BSPWaterLengthEpsilon;
    const bool bNearY = a.mins.y <= b.maxs.y + BSPWaterLengthEpsilon && b.mins.y <= a.maxs.y + BSPWaterLengthEpsilon;
    const bool bNearZ = a.mins.z <= b.maxs.z + BSPWaterLengthEpsilon && b.mins.z <= a.maxs.z + BSPWaterLengthEpsilon;

    return bNearX && bNearY && bNearZ;
}

//Places the shells of one model's bodies within a budget, as PlaceWaterBodyShells describes.
class CWaterShellPlacer
{
public:
    CWaterShellPlacer(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPWaterBody>& bodies, const BSPPointHull& hull, const BSPWaterPlacement& placement, const std::vector<BSPWaterPlacement>& brushWater, const BSPWaterBudget& budget) :
        m_Shells(shells), m_Bodies(bodies), m_Hull(hull), m_Placement(placement), m_BrushWater(brushWater), m_Meter(budget)
    {
        m_Planes.reserve(hull.planes.size());

        for (const auto& plane : hull.planes)
            m_Planes.push_back(MakeWaterPlane(plane));

        m_World.model = s_WorldModel;
    }

    //Places every body's shell, face by face. False when the work or the vertices held exceed the budget, which each
    //step checks as it spends them, before the next.
    bool PlaceShells()
    {
        m_PlacedShells.resize(m_Shells.size());

        for (std::size_t i = 0; i < m_Shells.size(); ++i)
        {
            const auto& shell   = m_Shells[i];
            auto&       placed  = m_PlacedShells[i];
            placed.bMixedLiquid = shell.bMixedLiquid;

            for (const auto& face : shell.faces)
            {
                if (face.kind != BSPWaterFaceKind::Air)
                {
                    placed.faces.push_back(face);
                    continue;
                }

                if (!PlaceAirFace(face, m_Bodies[i].contents, placed))
                    return false;
            }
        }

        return true;
    }

    std::vector<BSPWaterBodyShell> TakeShells()
    {
        return std::move(m_PlacedShells);
    }

    std::uint64_t GetWork() const
    {
        return m_Meter.GetWork();
    }

    std::size_t GetPeakHeldVertices() const
    {
        return m_Meter.GetPeakHeldVertices();
    }

private:
    //Whether the hull has a tree for the model.
    bool HasModelTree(std::uint32_t model) const
    {
        return model < m_Hull.headNodes.size() && m_Hull.headNodes[model] >= 0;
    }

    //The contents the model puts in the leaf: the leaf's own for the world; for a brush entity, its skin's liquid when
    //the leaf is not empty.
    std::int32_t GetLeafContents(const BSPWaterPlacement& other, std::uint32_t leaf) const
    {
        const auto contents = m_Hull.leafContents[leaf];

        if (other.model == s_WorldModel || contents == BSPContentsEmpty)
            return contents;

        return other.contents;
    }

    //Holds a piece and pushes it on the stack, or drops it when it has too few vertices for area. False when the budget
    //runs out.
    bool PushPiece(std::vector<BSPWaterDescentPiece>& stack, BSPWaterDescentPiece piece)
    {
        if (piece.polygon.size() < BSPMinPolygonVertices)
            return true;

        if (!m_Meter.HoldVertices(piece.polygon.size()))
            return false;

        stack.push_back(std::move(piece));

        return true;
    }

    //Keeps a piece of the kind, moved back by offset into its body's model's coordinates, when it has area. False when
    //the budget runs out.
    bool KeepPiece(std::vector<Vector3d> polygon, BSPWaterFaceKind kind, bool bOtherLiquid, const Vector3d& offset, std::vector<BSPWaterPlacedPiece>& pieces)
    {
        //Its area measures its vertices.
        if (!m_Meter.SpendWork(polygon.size()))
            return false;

        if (!HasPolygonArea(polygon))
            return true;

        if (!m_Meter.HoldVertices(polygon.size()))
            return false;

        BSPWaterPlacedPiece placed{kind, bOtherLiquid, OffsetPolygon(std::move(polygon), offset * -1.0)};
        pieces.push_back(std::move(placed));

        return true;
    }

    //Keeps a piece that reached a leaf of the model's tree, moved back by offset into its body's model's coordinates,
    //with what the leaf puts outside it, when it has area. False when the budget runs out.
    bool AddLeafPiece(BSPWaterDescentPiece piece, const BSPWaterPlacement& other, const Vector3d& offset, std::int32_t bodyContents, std::vector<BSPWaterPlacedPiece>& pieces)
    {
        const auto leaf         = static_cast<std::uint32_t>(GetBSPChildLeaf(piece.child));
        const auto contents     = GetLeafContents(other, leaf);
        const auto kind         = ClassifyOutside(contents);
        const bool bOtherLiquid = kind == BSPWaterFaceKind::Liquid && NormalizeLiquidContents(contents) != bodyContents;

        return KeepPiece(std::move(piece.polygon), kind, bOtherLiquid, offset, pieces);
    }

    //Clips a piece of an air face that faces along outward, in a brush entity's coordinates, to the entity's bounds,
    //and keeps its parts beyond them in the air, moved back by offset: the engine looks for an entity's water only
    //within its bounds, and a tree that does not close the entity's brushes could put liquid beyond them. A piece that
    //lies on a side of the bounds is within them when outward points into them, as on a node's plane. False when the
    //budget runs out.
    bool ClipToBounds(std::vector<Vector3d>& polygon, const Vector3d& outward, const BSPWaterPlacement& other, const Vector3d& offset, std::vector<BSPWaterPlacedPiece>& pieces)
    {
        for (const auto& side : MakeBoxPlanes(other.mins, other.maxs))
        {
            if (polygon.size() < BSPMinPolygonVertices)
                break;

            if (!m_Meter.SpendWork(polygon.size()))
                return false;

            if (IsPolygonOnPlane(polygon, side))
            {
                if (Dot(side.normal, outward) >= 0)
                    continue;

                return KeepPiece(std::exchange(polygon, {}), BSPWaterFaceKind::Air, false, offset, pieces);
            }

            //One clip for each side.
            if (!m_Meter.SpendWork(BSPNodeChildren * polygon.size()))
                return false;

            auto beyond = polygon;
            ClipPolygonByPlane(beyond, side, false);
            ClipPolygonByPlane(polygon, side, true);

            if (!KeepPiece(std::move(beyond), BSPWaterFaceKind::Air, false, offset, pieces))
                return false;
        }

        return true;
    }

    //Pushes a piece of an air face that faces along outward down the model's tree, offset into its coordinates and
    //clipped to a brush entity's bounds, into a piece per leaf it reaches, added to pieces with its parts beyond the
    //bounds. A piece that lies on a node's plane goes to the side outward points to. False when the budget runs out.
    bool SplitByModel(std::vector<Vector3d> polygon, const Vector3d& outward, const BSPWaterPlacement& other, std::int32_t bodyContents, std::vector<BSPWaterPlacedPiece>& pieces)
    {
        const auto offset  = m_Placement.origin - other.origin;
        auto       inModel = OffsetPolygon(std::move(polygon), offset);

        if (other.model != s_WorldModel && !ClipToBounds(inModel, outward, other, offset, pieces))
            return false;

        std::vector<BSPWaterDescentPiece> stack;

        if (!PushPiece(stack, {std::move(inModel), m_Hull.headNodes[other.model]}))
            return false;

        while (!stack.empty())
        {
            auto piece = std::move(stack.back());
            stack.pop_back();
            m_Meter.ReleaseVertices(piece.polygon.size());

            if (piece.child < 0)
            {
                if (!AddLeafPiece(std::move(piece), other, offset, bodyContents, pieces))
                    return false;

                continue;
            }

            const auto& node  = m_Hull.nodes[static_cast<std::size_t>(piece.child)];
            const auto& plane = m_Planes[node.plane];

            if (!m_Meter.SpendWork(piece.polygon.size()))
                return false;

            if (IsPolygonOnPlane(piece.polygon, plane))
            {
                const auto side = Dot(plane.normal, outward) >= 0 ? BSPFrontChild : BSPBackChild;

                if (!PushPiece(stack, {std::move(piece.polygon), node.children[side]}))
                    return false;

                continue;
            }

            //One clip for each side.
            if (!m_Meter.SpendWork(BSPNodeChildren * piece.polygon.size()))
                return false;

            auto front = piece.polygon;
            ClipPolygonByPlane(front, plane, true);

            auto back = std::move(piece.polygon);
            ClipPolygonByPlane(back, plane, false);

            if (!PushPiece(stack, {std::move(front), node.children[BSPFrontChild]}) || !PushPiece(stack, {std::move(back), node.children[BSPBackChild]}))
                return false;
        }

        return true;
    }

    //Splits the pieces of an air face that are still in the air by what the model puts outside them. The pieces it puts
    //something else outside join the placed ones, which are not visited again. False when the budget runs out.
    bool SplitAirPieces(const Vector3d& outward, const BSPWaterPlacement& other, std::int32_t bodyContents, BSPWaterFacePieces& pieces)
    {
        std::vector<BSPWaterPlacedPiece> split;

        for (auto& piece : pieces.air)
        {
            m_Meter.ReleaseVertices(piece.polygon.size());

            if (!SplitByModel(std::move(piece.polygon), outward, other, bodyContents, split))
                return false;
        }

        pieces.air.clear();

        for (auto& piece : split)
        {
            auto& kept = piece.kind == BSPWaterFaceKind::Air ? pieces.air : pieces.placed;
            kept.push_back(std::move(piece));
        }

        return true;
    }

    //Adds an air face to the shell as its pieces place it: whole, of their kind, when they are all of one kind (or none
    //has area), else as its pieces. A piece in another liquid sets the shell's bMixedLiquid. The faces added stay held.
    //False when the budget runs out.
    bool AddPlacedFace(const BSPWaterBoundaryFace& face, BSPWaterFacePieces& facePieces, BSPWaterBodyShell& shell)
    {
        auto& pieces = facePieces.placed;
        std::move(facePieces.air.begin(), facePieces.air.end(), std::back_inserter(pieces));

        bool bOneKind = true;

        for (const auto& piece : pieces)
        {
            shell.bMixedLiquid = shell.bMixedLiquid || piece.bOtherLiquid;
            bOneKind           = bOneKind && piece.kind == pieces.front().kind;
        }

        if (!bOneKind)
        {
            for (auto& piece : pieces)
            {
                BSPWaterBoundaryFace part{piece.kind, face.plane, face.outward, std::move(piece.polygon)};
                shell.faces.push_back(std::move(part));
            }

            return true;
        }

        for (const auto& piece : pieces)
            m_Meter.ReleaseVertices(piece.polygon.size());

        const auto           kind = pieces.empty() ? BSPWaterFaceKind::Air : pieces.front().kind;
        BSPWaterBoundaryFace whole{kind, face.plane, face.outward, face.vertices};
        shell.faces.push_back(std::move(whole));

        return m_Meter.HoldVertices(face.vertices.size());
    }

    //Places an air face of a body of the given liquid in the map and adds it to the shell:
    //1. Splits it by the world's tree, unless its model is the world.
    //2. Splits the pieces still in the air by the tree of each other brush entity's water whose bounds the face
    //   reaches, until none is left in the air.
    //3. Adds it whole or as its pieces.
    //False when the budget runs out.
    bool PlaceAirFace(const BSPWaterBoundaryFace& face, std::int32_t bodyContents, BSPWaterBodyShell& shell)
    {
        //The face's bounds measure its vertices.
        if (!m_Meter.SpendWork(face.vertices.size()) || !m_Meter.HoldVertices(face.vertices.size()))
            return false;

        BSPWaterFacePieces  pieces;
        BSPWaterPlacedPiece whole{BSPWaterFaceKind::Air, false, face.vertices};
        pieces.air.push_back(std::move(whole));

        const bool bInWorld = m_Placement.model != s_WorldModel && HasModelTree(s_WorldModel);

        if (bInWorld && !SplitAirPieces(face.outward, m_World, bodyContents, pieces))
            return false;

        const auto bounds = GetOffsetPolygonBounds(face.vertices, m_Placement.origin);

        for (const auto& other : m_BrushWater)
        {
            if (pieces.air.empty())
                break;

            if (other.entity == m_Placement.entity || !HasModelTree(other.model))
                continue;

            if (!m_Meter.SpendWork(s_BoundsComparisonWork))
                return false;

            if (!AreBoundsNear(bounds, {other.mins + other.origin, other.maxs + other.origin}))
                continue;

            if (!SplitAirPieces(face.outward, other, bodyContents, pieces))
                return false;
        }

        return AddPlacedFace(face, pieces, shell);
    }

    const std::vector<BSPWaterBodyShell>& m_Shells;
    const std::vector<BSPWaterBody>&      m_Bodies;
    const BSPPointHull&                   m_Hull;
    const BSPWaterPlacement&              m_Placement;
    const std::vector<BSPWaterPlacement>& m_BrushWater;
    CWaterBudgetMeter                     m_Meter;

    std::vector<BSPWaterPlane>     m_Planes{};
    BSPWaterPlacement              m_World{};
    std::vector<BSPWaterBodyShell> m_PlacedShells{};
};

BSPPlacedWaterShells PlaceWaterBodyShells(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPWaterBody>& bodies, const BSPPointHull& hull, const BSPWaterPlacement& placement, const std::vector<BSPWaterPlacement>& brushWater, const BSPWaterBudget& budget)
{
    BSPPlacedWaterShells result;

    CWaterShellPlacer placer(shells, bodies, hull, placement, brushWater, budget);
    result.bWithinBudget = placer.PlaceShells();

    if (result.bWithinBudget)
        result.shells = placer.TakeShells();

    result.work             = placer.GetWork();
    result.peakHeldVertices = placer.GetPeakHeldVertices();

    return result;
}
} // namespace GoldSrcAssetConverter
