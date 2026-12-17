#include "BSPWaterSurface.h"

#include "BSPWaterBudgetMeter.h"
#include "BSPWaterGeometry.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <unordered_map>
#include <utility>

namespace GoldSrcAssetConverter
{
//How often cutting a piece by an edge clips it: once for each side.
constexpr std::uint64_t s_ClipsPerEdge = 2;

//The width, as a fraction of a plane's tolerance, up to which a piece the cutting leaves is only its rounding, where
//the faces' moved edges meet: a gap or an overhang wider than the tolerance leaves a piece as wide as the excess.
constexpr double s_NoiseWidthPerTolerance = 1.0 / 1024;

//The faces on one BSP plane: the indices of the air faces on it, in the order of their bodies, and the largest
//coordinate of a vertex of them or of the turbulent faces with area on the plane, which sets the plane's tolerance.
struct BSPWaterPlaneFaces
{
    std::vector<std::size_t> airFaces{};
    double                   magnitude{};
};

//An air face of a body, with its plane's faces and the planes of its edges.
struct BSPWaterAirFace
{
    std::uint32_t               body{};
    const BSPWaterBoundaryFace* pFace{};
    const BSPWaterPlaneFaces*   pPlaneFaces{};
    std::vector<BSPWaterPlane>  edges{};
};

//A turbulent face with area on a plane with air faces, with that plane's faces and the planes of its edges.
struct BSPWaterCoverFace
{
    const BSPTurbulentFace*    pFace{};
    const BSPWaterPlaneFaces*  pPlaneFaces{};
    std::vector<BSPWaterPlane> edges{};
};

//How the matching compares the faces on one plane: it moves their edges by inset, half the plane's tolerance, inward
//to find the parts wider than the tolerance and outward to cover, and drops the pieces no wider than noise.
struct BSPWaterPlaneTolerance
{
    double inset{};
    double noise{};
};

//That a turbulent face lies on air faces of a body: whether it faces out of the body on the first of them, and whether
//it faces the other way on another.
struct BSPWaterFaceContact
{
    std::uint32_t body{};
    bool          bFacesOut{};
    bool          bBothWays{};
};

//The indices of the turbulent faces a body takes, by their BSP planes.
using BSPWaterPlaneCovers = std::unordered_map<std::uint32_t, std::vector<std::size_t>>;

//The edge planes of convex polygons, one list per polygon.
using BSPWaterEdgeLists = std::vector<const std::vector<BSPWaterPlane>*>;

//The largest absolute coordinate of the polygon's vertices.
static double GetPolygonMagnitude(const std::vector<Vector3d>& polygon)
{
    double magnitude = 0;

    for (const auto& vertex : polygon)
        magnitude = std::max({magnitude, std::fabs(vertex.x), std::fabs(vertex.y), std::fabs(vertex.z)});

    return magnitude;
}

//The tolerance of the faces on a plane: BSPWaterVertexRounding, or BSPWaterRoundingPerUnit of their largest coordinate
//when that is more.
static BSPWaterPlaneTolerance MakePlaneTolerance(const BSPWaterPlaneFaces& planeFaces)
{
    const double tolerance = std::max(BSPWaterVertexRounding, planeFaces.magnitude * BSPWaterRoundingPerUnit);

    return {tolerance / 2, tolerance * s_NoiseWidthPerTolerance};
}

//Matches the water surfaces of one model's bodies within a budget, as MatchWaterSurfaces describes.
class CWaterSurfaceMatcher
{
public:
    CWaterSurfaceMatcher(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPTurbulentFace>& turbulentFaces, const BSPWaterBudget& budget) :
        m_Shells(shells), m_TurbulentFaces(turbulentFaces), m_Meter(budget), m_BodyCovers(shells.size()), m_Surfaces(shells.size())
    {
    }

    //Matches every body's surface:
    //1. Indexes the air faces and the turbulent faces by their BSP planes, with the planes of their edges.
    //2. Places each turbulent face on the bodies whose air faces it lies on, and flags those it overhangs.
    //3. Checks that the faces each body takes cover its air faces.
    //False when the work or the vertices held exceed the budget, which each step checks as it spends them, before the
    //next.
    bool MatchSurfaces()
    {
        if (!IndexAirFaces() || !IndexCoverFaces())
            return false;

        for (std::size_t coverIndex = 0; coverIndex < m_CoverFaces.size(); ++coverIndex)
        {
            if (!PlaceFace(coverIndex))
                return false;
        }

        return CheckCoverage();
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
    //Makes the planes of the edges of a face on the plane, which stay held while matching, and takes its vertices into
    //the plane's magnitude. False when the budget runs out.
    bool IndexFace(const std::vector<Vector3d>& polygon, BSPWaterPlaneFaces& planeFaces, std::vector<BSPWaterPlane>& edges)
    {
        //Each edge's plane is tested against every vertex, then the vertices are measured once.
        const std::uint64_t vertices = polygon.size();

        if (!m_Meter.SpendWork(vertices * vertices + vertices))
            return false;

        edges                = MakePolygonEdgePlanes(polygon);
        planeFaces.magnitude = std::max(planeFaces.magnitude, GetPolygonMagnitude(polygon));

        return m_Meter.HoldVertices(edges.size());
    }

    //Indexes every body's air faces by their BSP planes. False when the budget runs out.
    bool IndexAirFaces()
    {
        for (std::uint32_t body = 0; body < m_Shells.size(); ++body)
        {
            for (const auto& face : m_Shells[body].faces)
            {
                if (face.kind != BSPWaterFaceKind::Air)
                    continue;

                auto&           planeFaces = m_PlaneFaces[face.plane];
                BSPWaterAirFace airFace{body, &face, &planeFaces, {}};

                if (!IndexFace(face.vertices, planeFaces, airFace.edges))
                    return false;

                planeFaces.airFaces.push_back(m_AirFaces.size());
                m_AirFaces.push_back(std::move(airFace));
            }
        }

        return true;
    }

    //Indexes the turbulent faces with area by their BSP planes. A face on a plane without air faces lies on none and
    //costs nothing. False when the budget runs out.
    bool IndexCoverFaces()
    {
        for (const auto& face : m_TurbulentFaces)
        {
            const auto found = m_PlaneFaces.find(face.plane);

            if (found == m_PlaneFaces.end())
                continue;

            if (!m_Meter.SpendWork(face.vertices.size()))
                return false;

            if (!HasPolygonArea(face.vertices))
                continue;

            auto&             planeFaces = found->second;
            BSPWaterCoverFace cover{&face, &planeFaces, {}};

            if (!IndexFace(face.vertices, planeFaces, cover.edges))
                return false;

            m_CoverFaces.push_back(std::move(cover));
        }

        return true;
    }

    //Clips the polygon by the edge planes, each moved inward by inset (outward for a negative one). False when the
    //budget runs out.
    bool ClipByEdges(std::vector<Vector3d>& polygon, const std::vector<BSPWaterPlane>& edges, double inset)
    {
        for (const auto& edge : edges)
        {
            if (polygon.size() < BSPMinPolygonVertices)
                break;

            if (!m_Meter.SpendWork(polygon.size()))
                return false;

            ClipPolygonByPlane(polygon, MovePlane(edge, inset), true);
        }

        return true;
    }

    //Finds the inner polygon of a convex polygon: its part inside its edges moved inward by the inset, which is empty
    //unless the polygon is wider than the tolerance. A polygon's part wider than the tolerance overlaps another's when
    //their inner polygons overlap. The inner polygon's vertices are held. False when the budget runs out.
    bool FindInnerPolygon(const std::vector<Vector3d>& polygon, const std::vector<BSPWaterPlane>& edges, const BSPWaterPlaneTolerance& tolerance, std::vector<Vector3d>& inner)
    {
        inner = polygon;

        if (!ClipByEdges(inner, edges, tolerance.inset) || !m_Meter.SpendWork(inner.size()))
            return false;

        if (!IsPolygonWiderThan(inner, tolerance.noise))
            inner.clear();

        return m_Meter.HoldVertices(inner.size());
    }

    //Whether the inner polygon of a turbulent face overlaps that of the convex polygon of the given edge planes. False
    //when the budget runs out.
    bool FindOverlap(const std::vector<Vector3d>& inner, const std::vector<BSPWaterPlane>& edges, const BSPWaterPlaneTolerance& tolerance, bool& bOverlaps)
    {
        auto overlap = inner;

        if (!ClipByEdges(overlap, edges, tolerance.inset) || !m_Meter.SpendWork(overlap.size()))
            return false;

        bOverlaps = IsPolygonWiderThan(overlap, tolerance.noise);

        return true;
    }

    //Cuts the convex polygon of the given edge planes, moved outward by the inset, out of the piece, adding the parts
    //of the piece outside it that are wider than the noise to remainder: beyond each edge, within the edges before it.
    //The remainder holds their vertices. False when the budget runs out.
    bool CutPiece(std::vector<Vector3d> piece, const std::vector<BSPWaterPlane>& edges, const BSPWaterPlaneTolerance& tolerance, std::vector<std::vector<Vector3d>>& remainder)
    {
        for (const auto& edge : edges)
        {
            if (piece.size() < BSPMinPolygonVertices)
                break;

            if (!m_Meter.SpendWork(s_ClipsPerEdge * piece.size()))
                return false;

            const auto outer  = MovePlane(edge, -tolerance.inset);
            auto       beyond = piece;
            ClipPolygonByPlane(beyond, outer, false);
            ClipPolygonByPlane(piece, outer, true);

            if (!m_Meter.SpendWork(beyond.size()))
                return false;

            if (!IsPolygonWiderThan(beyond, tolerance.noise))
                continue;

            if (!m_Meter.HoldVertices(beyond.size()))
                return false;

            remainder.push_back(std::move(beyond));
        }

        return true;
    }

    //Whether anything wider than the noise is left of an inner polygon after the convex polygons of the given edge
    //planes, each moved outward by the inset, are cut out of it: whether the polygon has a part wider than the
    //tolerance they do not cover. False when the budget runs out.
    bool FindRemainder(const std::vector<Vector3d>& inner, const BSPWaterEdgeLists& cutters, const BSPWaterPlaneTolerance& tolerance, bool& bRemains)
    {
        std::vector<std::vector<Vector3d>> pieces;

        if (!inner.empty())
            pieces.push_back(inner);

        if (!m_Meter.HoldVertices(inner.size()))
            return false;

        for (const auto* pEdges : cutters)
        {
            std::vector<std::vector<Vector3d>> remainder;

            for (auto& piece : pieces)
            {
                m_Meter.ReleaseVertices(piece.size());

                if (!CutPiece(std::move(piece), *pEdges, tolerance, remainder))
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

    //Finds the bodies whose air faces on the plane the inner polygon of a turbulent face facing along normal overlaps,
    //each once, and which way the face faces each. The air faces on a plane are in the order of their bodies, so the
    //contacts with a body follow one another. False when the budget runs out.
    bool FindContacts(const std::vector<Vector3d>& inner, const BSPWaterPlaneFaces& planeFaces, const BSPWaterPlaneTolerance& tolerance, const Vector3d& normal, std::vector<BSPWaterFaceContact>& contacts)
    {
        for (const auto airFaceIndex : planeFaces.airFaces)
        {
            const auto& airFace   = m_AirFaces[airFaceIndex];
            bool        bOverlaps = false;

            if (!FindOverlap(inner, airFace.edges, tolerance, bOverlaps))
                return false;

            if (!bOverlaps)
                continue;

            const bool bFacesOut = Dot(normal, airFace.pFace->outward) > 0;

            if (!contacts.empty() && contacts.back().body == airFace.body)
            {
                auto& contact     = contacts.back();
                contact.bBothWays = contact.bBothWays || contact.bFacesOut != bFacesOut;
                continue;
            }

            const BSPWaterFaceContact contact{airFace.body, bFacesOut, false};
            contacts.push_back(contact);
        }

        return true;
    }

    //Adds a turbulent face to the surfaces of the bodies it lies on, and to the faces each body takes on its plane.
    void AddToSurfaces(std::size_t coverIndex, const std::vector<BSPWaterFaceContact>& contacts)
    {
        const auto& face = *m_CoverFaces[coverIndex].pFace;

        for (const auto& contact : contacts)
        {
            const BSPWaterSurfaceFace surfaceFace{face.face, contact.bFacesOut};
            m_Surfaces[contact.body].faces.push_back(surfaceFace);
            m_BodyCovers[contact.body][face.plane].push_back(coverIndex);
        }
    }

    //Whether the inner polygon of a turbulent face on one body reaches past that body's air faces on the plane. False
    //when the budget runs out.
    bool FindReachesPast(const std::vector<Vector3d>& inner, const BSPWaterPlaneFaces& planeFaces, const BSPWaterPlaneTolerance& tolerance, std::uint32_t body, bool& bReachesPast)
    {
        BSPWaterEdgeLists bodyAirFaces;

        for (const auto airFaceIndex : planeFaces.airFaces)
        {
            const auto& airFace = m_AirFaces[airFaceIndex];

            if (airFace.body == body)
                bodyAirFaces.push_back(&airFace.edges);
        }

        return FindRemainder(inner, bodyAirFaces, tolerance, bReachesPast);
    }

    //Flags the bodies a turbulent face overhangs: every body when it lies on more than one, as it then reaches past the
    //air faces of each; a body it faces both ways, which the volume cannot take it for the top of either way; and the
    //one body it lies on when it reaches past that body's air faces. False when the budget runs out.
    bool FlagOverhangs(const std::vector<Vector3d>& inner, const BSPWaterPlaneFaces& planeFaces, const BSPWaterPlaneTolerance& tolerance, const std::vector<BSPWaterFaceContact>& contacts)
    {
        const bool bOnSeveralBodies = contacts.size() > 1;

        for (const auto& contact : contacts)
        {
            if (bOnSeveralBodies || contact.bBothWays)
                m_Surfaces[contact.body].bOverhanging = true;
        }

        const bool bOnOneBody = contacts.size() == 1;

        if (!bOnOneBody)
            return true;

        const auto body         = contacts.front().body;
        bool       bReachesPast = false;

        if (!FindReachesPast(inner, planeFaces, tolerance, body, bReachesPast))
            return false;

        if (bReachesPast)
            m_Surfaces[body].bOverhanging = true;

        return true;
    }

    //Places a turbulent face on the bodies whose air faces it lies on:
    //1. Finds its inner polygon. A face no wider than the tolerance lies on no air face.
    //2. Finds the bodies whose air faces' inner polygons that overlaps, and which way the face faces each.
    //3. Adds the face to their surfaces, and flags those it overhangs.
    //False when the budget runs out.
    bool PlaceFace(std::size_t coverIndex)
    {
        const auto& cover      = m_CoverFaces[coverIndex];
        const auto& planeFaces = *cover.pPlaneFaces;
        const auto  tolerance  = MakePlaneTolerance(planeFaces);

        std::vector<Vector3d> inner;

        if (!FindInnerPolygon(cover.pFace->vertices, cover.edges, tolerance, inner))
            return false;

        std::vector<BSPWaterFaceContact> contacts;

        if (!inner.empty() && !FindContacts(inner, planeFaces, tolerance, cover.pFace->normal, contacts))
            return false;

        AddToSurfaces(coverIndex, contacts);

        if (!FlagOverhangs(inner, planeFaces, tolerance, contacts))
            return false;

        m_Meter.ReleaseVertices(inner.size());

        return true;
    }

    //The edge planes of the turbulent faces that can cover the air face: those its body takes on the air face's plane
    //that face out of it. Each such face was compared with the air face when it was placed, which charged the work.
    BSPWaterEdgeLists FindCoverEdges(const BSPWaterAirFace& airFace) const
    {
        BSPWaterEdgeLists covers;

        const auto& bodyCovers = m_BodyCovers[airFace.body];
        const auto  found      = bodyCovers.find(airFace.pFace->plane);

        if (found == bodyCovers.end())
            return covers;

        for (const auto coverIndex : found->second)
        {
            const auto& cover = m_CoverFaces[coverIndex];

            if (Dot(cover.pFace->normal, airFace.pFace->outward) > 0)
                covers.push_back(&cover.edges);
        }

        return covers;
    }

    //Checks that the turbulent faces each body takes cover its air faces: that no part of an air face wider than the
    //tolerance is left after the faces that face out of it are cut away. False when the budget runs out.
    bool CheckCoverage()
    {
        for (const auto& airFace : m_AirFaces)
        {
            auto& surface = m_Surfaces[airFace.body];

            //One uncovered face is enough; the body's other faces need not be checked.
            if (surface.bUncovered)
                continue;

            const auto tolerance = MakePlaneTolerance(*airFace.pPlaneFaces);

            std::vector<Vector3d> inner;

            if (!FindInnerPolygon(airFace.pFace->vertices, airFace.edges, tolerance, inner))
                return false;

            const auto covers     = FindCoverEdges(airFace);
            bool       bUncovered = false;

            if (!FindRemainder(inner, covers, tolerance, bUncovered))
                return false;

            m_Meter.ReleaseVertices(inner.size());

            if (bUncovered)
                surface.bUncovered = true;
        }

        return true;
    }

    const std::vector<BSPWaterBodyShell>& m_Shells;
    const std::vector<BSPTurbulentFace>&  m_TurbulentFaces;
    CWaterBudgetMeter                     m_Meter;

    //The faces on each BSP plane. An unordered_map keeps its elements in place as it grows, so each face can point at
    //its plane's.
    std::unordered_map<std::uint32_t, BSPWaterPlaneFaces> m_PlaneFaces{};
    std::vector<BSPWaterAirFace>                          m_AirFaces{};
    std::vector<BSPWaterCoverFace>                        m_CoverFaces{};
    std::vector<BSPWaterPlaneCovers>                      m_BodyCovers{};
    std::vector<BSPWaterBodySurface>                      m_Surfaces{};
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
