#include "BSPWaterSurface.h"

#include "BSPWaterBudgetMeter.h"
#include "BSPWaterGeometry.h"

#include <cstddef>
#include <unordered_map>
#include <utility>

namespace GoldSrcAssetConverter
{
//How often cutting a piece by an edge clips it: once for each side.
constexpr std::uint64_t s_ClipsPerEdge = 2;

//An air face of a body, with the planes of its edges.
struct BSPWaterAirFace
{
    std::uint32_t               body{};
    const BSPWaterBoundaryFace* pFace{};
    std::vector<BSPWaterPlane>  edges{};
};

//A turbulent face with area, with the planes of its edges.
struct BSPWaterCoverFace
{
    const BSPTurbulentFace*    pFace{};
    std::vector<BSPWaterPlane> edges{};
};

//That a turbulent face lies on a body's air faces, and which way it faces the body.
struct BSPWaterFaceContact
{
    std::uint32_t body{};
    bool          bFacesOut{};
};

//The edge planes of convex polygons, one list per polygon.
using BSPWaterEdgeLists = std::vector<const std::vector<BSPWaterPlane>*>;

//Matches the water surfaces of one model's bodies within a budget, as MatchWaterSurfaces describes.
class CWaterSurfaceMatcher
{
public:
    CWaterSurfaceMatcher(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPTurbulentFace>& turbulentFaces, const BSPWaterBudget& budget) :
        m_Shells(shells), m_TurbulentFaces(turbulentFaces), m_Meter(budget), m_Surfaces(shells.size())
    {
    }

    //Matches every body's surface: places each turbulent face on the bodies it lies on, then checks that each body's
    //air faces are covered. False when the work or the vertices held exceed the budget, which each step checks as it
    //spends them, before the next.
    bool MatchSurfaces()
    {
        if (!IndexAirFaces() || !IndexCoverFaces())
            return false;

        for (const auto& cover : m_CoverFaces)
        {
            if (!PlaceFace(cover))
                return false;
        }

        for (std::uint32_t body = 0; body < m_Shells.size(); ++body)
        {
            if (!CheckCoverage(body))
                return false;
        }

        return true;
    }

    std::vector<BSPWaterBodySurface> TakeSurfaces()
    {
        return std::move(m_Surfaces);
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
    //Finds the planes of the edges of every body's air faces, by the faces' BSP planes. False when the budget runs out.
    bool IndexAirFaces()
    {
        for (std::uint32_t body = 0; body < m_Shells.size(); ++body)
        {
            for (const auto& face : m_Shells[body].faces)
            {
                if (face.kind != BSPWaterFaceKind::Air)
                    continue;

                if (!m_Meter.SpendWork(face.vertices.size()))
                    return false;

                m_PlaneAirFaces[face.plane].push_back({body, &face, MakePolygonEdgePlanes(face.vertices)});
            }
        }

        return true;
    }

    //Finds the planes of the edges of every turbulent face with area, by the faces' BSP planes. False when the budget
    //runs out.
    bool IndexCoverFaces()
    {
        for (const auto& face : m_TurbulentFaces)
        {
            if (!m_Meter.SpendWork(face.vertices.size()))
                return false;

            if (!HasPolygonArea(face.vertices))
                continue;

            if (!m_Meter.SpendWork(face.vertices.size()))
                return false;

            m_PlaneCoverFaces[face.plane].push_back(m_CoverFaces.size());
            m_CoverFaces.push_back({&face, MakePolygonEdgePlanes(face.vertices)});
        }

        return true;
    }

    //Whether the polygon overlaps the convex polygon of the given edge planes wider than the tolerance. False when the
    //budget runs out.
    bool FindOverlap(const std::vector<Vector3d>& polygon, const std::vector<BSPWaterPlane>& edges, bool& bOverlaps)
    {
        auto overlap = polygon;

        for (const auto& edge : edges)
        {
            if (overlap.size() < BSPMinPolygonVertices)
                break;

            if (!m_Meter.SpendWork(overlap.size()))
                return false;

            ClipPolygonByPlane(overlap, edge, true);
        }

        if (!m_Meter.SpendWork(overlap.size()))
            return false;

        bOverlaps = HasPolygonArea(overlap);

        return true;
    }

    //Cuts the convex polygon of the given edge planes out of the piece, adding the parts of the piece outside it that
    //are wider than the tolerance to remainder: beyond each edge, within the edges before it. The remainder holds their
    //vertices. False when the budget runs out.
    bool CutPiece(std::vector<Vector3d> piece, const std::vector<BSPWaterPlane>& edges, std::vector<std::vector<Vector3d>>& remainder)
    {
        for (const auto& edge : edges)
        {
            if (piece.size() < BSPMinPolygonVertices)
                break;

            if (!m_Meter.SpendWork(s_ClipsPerEdge * piece.size()))
                return false;

            auto beyond = piece;
            ClipPolygonByPlane(beyond, edge, false);
            ClipPolygonByPlane(piece, edge, true);

            if (!m_Meter.SpendWork(beyond.size()))
                return false;

            if (!HasPolygonArea(beyond))
                continue;

            if (!m_Meter.HoldVertices(beyond.size()))
                return false;

            remainder.push_back(std::move(beyond));
        }

        return true;
    }

    //Whether a part of the polygon wider than the tolerance is left after the convex polygons of the given edge planes
    //are cut out of it. False when the budget runs out.
    bool FindRemainder(const std::vector<Vector3d>& polygon, const BSPWaterEdgeLists& cutters, bool& bRemains)
    {
        if (!m_Meter.HoldVertices(polygon.size()))
            return false;

        std::vector<std::vector<Vector3d>> pieces{polygon};

        for (const auto* pEdges : cutters)
        {
            std::vector<std::vector<Vector3d>> remainder;

            for (auto& piece : pieces)
            {
                m_Meter.ReleaseVertices(piece.size());

                if (!CutPiece(std::move(piece), *pEdges, remainder))
                    return false;
            }

            pieces = std::move(remainder);

            if (pieces.empty())
                break;
        }

        for (const auto& piece : pieces)
            m_Meter.ReleaseVertices(piece.size());

        bRemains = !pieces.empty();

        return true;
    }

    //Records that a turbulent face lies on a body's air face, facing it as contact says. A face that faces out of the
    //body on one air face and into it on another overhangs the body: the volume cannot take it for its top either way.
    void AddContact(std::vector<BSPWaterFaceContact>& contacts, const BSPWaterFaceContact& contact)
    {
        for (const auto& existing : contacts)
        {
            if (existing.body != contact.body)
                continue;

            if (existing.bFacesOut != contact.bFacesOut)
                m_Surfaces[contact.body].bOverhanging = true;

            return;
        }

        contacts.push_back(contact);
    }

    //Places a turbulent face on the bodies whose air faces it lies on, and checks that it does not reach past them.
    //False when the budget runs out.
    bool PlaceFace(const BSPWaterCoverFace& cover)
    {
        const auto& face  = *cover.pFace;
        const auto  found = m_PlaneAirFaces.find(face.plane);

        if (found == m_PlaneAirFaces.end())
            return true;

        std::vector<BSPWaterFaceContact> contacts;

        for (const auto& airFace : found->second)
        {
            bool bOverlaps = false;

            if (!FindOverlap(face.vertices, airFace.edges, bOverlaps))
                return false;

            if (bOverlaps)
                AddContact(contacts, {airFace.body, Dot(face.normal, airFace.pFace->outward) > 0});
        }

        for (const auto& contact : contacts)
            m_Surfaces[contact.body].faces.push_back({face.face, contact.bFacesOut});

        //A face on the air faces of two bodies reaches past those of each.
        if (contacts.size() > 1)
        {
            for (const auto& contact : contacts)
                m_Surfaces[contact.body].bOverhanging = true;
        }

        const bool bOneBody = contacts.size() == 1;

        if (bOneBody)
        {
            const auto body = contacts.front().body;

            BSPWaterEdgeLists bodyAirFaces;

            for (const auto& airFace : found->second)
            {
                if (airFace.body == body)
                    bodyAirFaces.push_back(&airFace.edges);
            }

            bool bReachesPast = false;

            if (!FindRemainder(face.vertices, bodyAirFaces, bReachesPast))
                return false;

            if (bReachesPast)
                m_Surfaces[body].bOverhanging = true;
        }

        return true;
    }

    //Checks that the turbulent faces facing out of the body cover each of its air faces. False when the budget runs
    //out.
    bool CheckCoverage(std::uint32_t body)
    {
        for (const auto& face : m_Shells[body].faces)
        {
            if (face.kind != BSPWaterFaceKind::Air)
                continue;

            BSPWaterEdgeLists covers;
            const auto        found = m_PlaneCoverFaces.find(face.plane);

            if (found != m_PlaneCoverFaces.end())
            {
                for (const auto index : found->second)
                {
                    const auto& cover = m_CoverFaces[index];

                    if (Dot(cover.pFace->normal, face.outward) > 0)
                        covers.push_back(&cover.edges);
                }
            }

            bool bUncovered = false;

            if (!FindRemainder(face.vertices, covers, bUncovered))
                return false;

            //One uncovered face is enough; the body's other faces need not be checked.
            if (bUncovered)
            {
                m_Surfaces[body].bUncovered = true;
                break;
            }
        }

        return true;
    }

    const std::vector<BSPWaterBodyShell>& m_Shells;
    const std::vector<BSPTurbulentFace>&  m_TurbulentFaces;
    CWaterBudgetMeter                     m_Meter;

    std::unordered_map<std::uint32_t, std::vector<BSPWaterAirFace>> m_PlaneAirFaces{};
    std::vector<BSPWaterCoverFace>                                  m_CoverFaces{};
    std::unordered_map<std::uint32_t, std::vector<std::size_t>>     m_PlaneCoverFaces{};
    std::vector<BSPWaterBodySurface>                                m_Surfaces{};
};

BSPWaterSurfaces MatchWaterSurfaces(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPTurbulentFace>& turbulentFaces, const BSPWaterBudget& budget)
{
    BSPWaterSurfaces result;

    CWaterSurfaceMatcher matcher(shells, turbulentFaces, budget);
    result.bWithinBudget = matcher.MatchSurfaces();

    if (result.bWithinBudget)
        result.bodies = matcher.TakeSurfaces();

    result.work             = matcher.GetWork();
    result.peakHeldVertices = matcher.GetPeakHeldVertices();

    return result;
}
} // namespace GoldSrcAssetConverter
