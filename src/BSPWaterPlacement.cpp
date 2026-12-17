#include "BSPWaterPlacement.h"

#include "BSPWaterBudgetMeter.h"
#include "BSPWaterGeometry.h"
#include "BSPWaterTreeSplitter.h"

#include <algorithm>
#include <iterator>
#include <utility>

namespace GoldSrcAssetConverter
{
//The work of comparing a face's bounds with a model's.
constexpr std::uint64_t s_BoundsComparisonWork = 1;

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

//What keeping a piece did: kept it, dropped it without area, or ran out of the budget.
enum class BSPWaterPieceKeeping : std::uint8_t
{
    Kept,
    Dropped,
    OutOfBudget,
};

//The step of the tree descent after keeping a piece: it goes on unless the budget ran out.
static BSPWaterSplitStep GetSplitStep(BSPWaterPieceKeeping keeping)
{
    return keeping == BSPWaterPieceKeeping::OutOfBudget ? BSPWaterSplitStep::OutOfBudget : BSPWaterSplitStep::Continue;
}

//Places the shells of one model's bodies within a budget, as PlaceWaterBodyShells describes.
class CWaterShellPlacer
{
public:
    CWaterShellPlacer(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPWaterBody>& bodies, const BSPPointHull& hull, const BSPWaterPlacement& placement, const std::vector<BSPWaterPlacement>& brushWater, const BSPWaterBudget& budget) :
        m_Shells(shells), m_Bodies(bodies), m_Hull(hull), m_Placement(placement), m_BrushWater(brushWater), m_Meter(budget), m_Splitter(hull, m_Planes, m_Meter)
    {
        m_Planes.reserve(hull.planes.size());

        for (const auto& plane : hull.planes)
            m_Planes.push_back(MakeWaterPlane(plane));

        m_World.model = BSPWorldModel;
    }

    //Places every body's shell, face by face. False when the work or the vertices held exceed the budget, which each
    //step checks as it spends them, before the next.
    bool PlaceShells()
    {
        m_PlacedShells.resize(m_Shells.size());
        m_Neighbors.resize(m_Shells.size());

        for (std::size_t body = 0; body < m_Shells.size(); ++body)
        {
            const auto& shell   = m_Shells[body];
            auto&       placed  = m_PlacedShells[body];
            placed.bMixedLiquid = shell.bMixedLiquid;

            for (const auto& face : shell.faces)
            {
                if (face.kind != BSPWaterFaceKind::Air)
                {
                    placed.faces.push_back(face);
                    continue;
                }

                if (!PlaceAirFace(face, body))
                    return false;
            }

            SortUniqueWaterNeighbors(m_Neighbors[body]);
        }

        return true;
    }

    std::vector<BSPWaterBodyShell> TakeShells()
    {
        return std::move(m_PlacedShells);
    }

    std::vector<std::vector<BSPWaterNeighbor>> TakeNeighbors()
    {
        return std::move(m_Neighbors);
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
    //Keeps a piece of the kind, moved back by offset into its body's model's coordinates, when it has area.
    BSPWaterPieceKeeping KeepPiece(std::vector<Vector3d> polygon, BSPWaterFaceKind kind, bool bOtherLiquid, const Vector3d& offset, std::vector<BSPWaterPlacedPiece>& pieces)
    {
        //Its area measures its vertices.
        if (!m_Meter.SpendWork(polygon.size()))
            return BSPWaterPieceKeeping::OutOfBudget;

        if (!HasPolygonArea(polygon))
            return BSPWaterPieceKeeping::Dropped;

        if (!m_Meter.HoldVertices(polygon.size()))
            return BSPWaterPieceKeeping::OutOfBudget;

        BSPWaterPlacedPiece placed{kind, bOtherLiquid, OffsetPolygon(std::move(polygon), offset * -1.0)};
        pieces.push_back(std::move(placed));

        return BSPWaterPieceKeeping::Kept;
    }

    //Keeps a piece of an air face of the body that reached a leaf of the other model's tree, moved back by offset into
    //the body's model's coordinates, with what the leaf puts outside it, when it has area; the leaf of a Liquid piece
    //kept is the body's neighbor.
    BSPWaterSplitStep AddLeafPiece(std::vector<Vector3d> polygon, std::uint32_t leaf, const BSPWaterPlacement& other, const Vector3d& offset, std::size_t body, std::vector<BSPWaterPlacedPiece>& pieces)
    {
        const auto contents     = GetPlacedLeafContents(m_Hull, other, leaf);
        const auto kind         = ClassifyPlacedContents(contents);
        const bool bOtherLiquid = kind == BSPWaterFaceKind::Liquid && NormalizeLiquidContents(contents) != m_Bodies[body].contents;
        const auto keeping      = KeepPiece(std::move(polygon), kind, bOtherLiquid, offset, pieces);

        if (keeping == BSPWaterPieceKeeping::Kept && kind == BSPWaterFaceKind::Liquid)
            m_Neighbors[body].push_back({other.entity, leaf});

        return GetSplitStep(keeping);
    }

    //Pushes a piece of an air face of the body that faces along outward down the other model's tree, offset into its
    //coordinates, into a piece per leaf it reaches, added to pieces with its parts beyond a brush entity's bounds.
    //False when the budget runs out.
    bool SplitByModel(std::vector<Vector3d> polygon, const Vector3d& outward, const BSPWaterPlacement& other, std::size_t body, std::vector<BSPWaterPlacedPiece>& pieces)
    {
        const auto offset    = m_Placement.origin - other.origin;
        const auto visitLeaf = [&](std::vector<Vector3d> piece, std::uint32_t leaf) {
            return AddLeafPiece(std::move(piece), leaf, other, offset, body, pieces);
        };
        const auto visitBeyond = [&](std::vector<Vector3d> piece) {
            return GetSplitStep(KeepPiece(std::move(piece), BSPWaterFaceKind::Air, false, offset, pieces));
        };

        const auto step = m_Splitter.SplitByModel(OffsetPolygon(std::move(polygon), offset), outward, other, visitLeaf, visitBeyond);

        return step == BSPWaterSplitStep::Continue;
    }

    //Splits the pieces of an air face of the body that are still in the air by what the model puts outside them. The
    //pieces it puts something else outside join the placed ones, which are not visited again. False when the budget
    //runs out.
    bool SplitAirPieces(const Vector3d& outward, const BSPWaterPlacement& other, std::size_t body, BSPWaterFacePieces& pieces)
    {
        std::vector<BSPWaterPlacedPiece> split;

        for (auto& piece : pieces.air)
        {
            m_Meter.ReleaseVertices(piece.polygon.size());

            if (!SplitByModel(std::move(piece.polygon), outward, other, body, split))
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

    //Places an air face of the body in the map and adds it to the body's placed shell:
    //1. Splits it by the world's tree, unless its model is the world.
    //2. Splits the pieces still in the air by the tree of each other brush entity's water whose bounds the face
    //   reaches, until none is left in the air.
    //3. Adds it whole or as its pieces.
    //False when the budget runs out.
    bool PlaceAirFace(const BSPWaterBoundaryFace& face, std::size_t body)
    {
        //The face's bounds measure its vertices.
        if (!m_Meter.SpendWork(face.vertices.size()) || !m_Meter.HoldVertices(face.vertices.size()))
            return false;

        BSPWaterFacePieces  pieces;
        BSPWaterPlacedPiece whole{BSPWaterFaceKind::Air, false, face.vertices};
        pieces.air.push_back(std::move(whole));

        const bool bInWorld = m_Placement.model != BSPWorldModel && HasModelTree(m_Hull, BSPWorldModel);

        if (bInWorld && !SplitAirPieces(face.outward, m_World, body, pieces))
            return false;

        const auto bounds = GetOffsetPolygonBounds(face.vertices, m_Placement.origin);

        for (const auto& other : m_BrushWater)
        {
            if (pieces.air.empty())
                break;

            if (other.entity == m_Placement.entity || !HasModelTree(m_Hull, other.model))
                continue;

            if (!m_Meter.SpendWork(s_BoundsComparisonWork))
                return false;

            if (!AreBoundsNear(bounds, {other.mins + other.origin, other.maxs + other.origin}))
                continue;

            if (!SplitAirPieces(face.outward, other, body, pieces))
                return false;
        }

        return AddPlacedFace(face, pieces, m_PlacedShells[body]);
    }

    const std::vector<BSPWaterBodyShell>& m_Shells;
    const std::vector<BSPWaterBody>&      m_Bodies;
    const BSPPointHull&                   m_Hull;
    const BSPWaterPlacement&              m_Placement;
    const std::vector<BSPWaterPlacement>& m_BrushWater;

    //The work and the vertices held, against the budget; the hull's planes as GoldSrc tests points against them; and
    //the splitter that takes the faces down the models' trees with them.
    CWaterBudgetMeter          m_Meter;
    std::vector<BSPWaterPlane> m_Planes{};
    CWaterTreeSplitter         m_Splitter;

    //The world's placement, and the placed shells and each body's neighbors so far.
    BSPWaterPlacement                          m_World{};
    std::vector<BSPWaterBodyShell>             m_PlacedShells{};
    std::vector<std::vector<BSPWaterNeighbor>> m_Neighbors{};
};

BSPPlacedWaterShells PlaceWaterBodyShells(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPWaterBody>& bodies, const BSPPointHull& hull, const BSPWaterPlacement& placement, const std::vector<BSPWaterPlacement>& brushWater, const BSPWaterBudget& budget)
{
    BSPPlacedWaterShells result;

    CWaterShellPlacer placer(shells, bodies, hull, placement, brushWater, budget);
    result.bWithinBudget = placer.PlaceShells();

    if (result.bWithinBudget)
    {
        result.shells    = placer.TakeShells();
        result.neighbors = placer.TakeNeighbors();
    }

    result.work             = placer.GetWork();
    result.peakHeldVertices = placer.GetPeakHeldVertices();

    return result;
}
} // namespace GoldSrcAssetConverter
