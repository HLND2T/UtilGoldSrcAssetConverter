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
//coordinate of a vertex of them, of the bodies' faces of other kinds on it or of the turbulent faces with area on it,
//which sets the plane's tolerance.
struct BSPWaterPlaneFaces
{
    std::vector<std::size_t> airFaces{};
    double                   magnitude{};
};

//A face of a body's shell, with its plane's faces and the planes of its edges.
struct BSPWaterShellFace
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

//That a turbulent face lies on air faces of a body: whether it faces out of the body on the first of them.
struct BSPWaterFaceContact
{
    std::uint32_t body{};
    bool          bFacesOut{};
};

//The indices of the turbulent faces a body takes, by their BSP planes.
using BSPWaterPlaneCovers = std::unordered_map<std::uint32_t, std::vector<std::size_t>>;

//The edge planes of convex polygons, one list per polygon.
using BSPWaterEdgeLists = std::vector<const std::vector<BSPWaterPlane>*>;

//A body's faces on one BSP plane with air faces, of every kind, which bound the turbulent faces on the body: the edge
//planes of those that face the way of the first of them (outward), and of those that face the other way.
struct BSPWaterBodyPlaneFaces
{
    Vector3d          outward{};
    BSPWaterEdgeLists along{};
    BSPWaterEdgeLists against{};
};

//A body's faces by their BSP planes.
using BSPWaterBodyPlanes = std::unordered_map<std::uint32_t, BSPWaterBodyPlaneFaces>;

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

//Adds the edge planes of the shell faces to their bodies' faces on their planes, by which way each faces.
static void GroupBodyFaces(const std::vector<BSPWaterShellFace>& faces, std::vector<BSPWaterBodyPlanes>& bodyPlanes)
{
    for (const auto& face : faces)
    {
        auto& bodyFaces = bodyPlanes[face.body][face.pFace->plane];

        if (bodyFaces.along.empty())
            bodyFaces.outward = face.pFace->outward;

        auto& sameWay = Dot(face.pFace->outward, bodyFaces.outward) > 0 ? bodyFaces.along : bodyFaces.against;
        sameWay.push_back(&face.edges);
    }
}

//Matches the water surfaces of one model's bodies within a budget, as MatchWaterSurfaces describes.
class CWaterSurfaceMatcher
{
public:
    CWaterSurfaceMatcher(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPTurbulentFace>& turbulentFaces, const BSPWaterBudget& budget) :
        m_Shells(shells), m_TurbulentFaces(turbulentFaces), m_Meter(budget), m_BodyFaces(shells.size()), m_BodyCovers(shells.size()), m_Surfaces(shells.size())
    {
    }

    //Matches every body's surface:
    //1. Marks the bodies invisible when the model has no turbulent faces, and stops.
    //2. Indexes the air faces, the faces of other kinds on their planes and the turbulent faces by their BSP planes,
    //   with the planes of their edges, and groups each body's faces by plane and by which way they face. Indexing a
    //   face charged more work than grouping it.
    //3. Places each turbulent face on the bodies whose air faces it lies on, and flags those it overhangs.
    //4. Checks that the faces each body takes cover its air faces.
    //False when the work or the vertices held exceed the budget, which each step checks as it spends them, before the
    //next.
    bool MatchSurfaces()
    {
        if (m_TurbulentFaces.empty())
        {
            MarkInvisible();
            return true;
        }

        if (!IndexAirFaces() || !IndexBoundFaces() || !IndexCoverFaces())
            return false;

        //The indexed faces no longer move, so the groups can point at their edge planes.
        GroupBodyFaces(m_AirFaces, m_BodyFaces);
        GroupBodyFaces(m_BoundFaces, m_BodyFaces);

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
    //Marks every body invisible: the model has no turbulent faces, so the engine draws none of its water.
    void MarkInvisible()
    {
        for (auto& surface : m_Surfaces)
            surface.bInvisible = true;
    }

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

                auto&             planeFaces = m_PlaneFaces[face.plane];
                BSPWaterShellFace airFace{body, &face, &planeFaces, {}};

                if (!IndexFace(face.vertices, planeFaces, airFace.edges))
                    return false;

                planeFaces.airFaces.push_back(m_AirFaces.size());
                m_AirFaces.push_back(std::move(airFace));
            }
        }

        return true;
    }

    //Indexes every body's faces of other kinds on the BSP planes of air faces. A face on a plane without air faces
    //bounds no turbulent face on a body and costs nothing. False when the budget runs out.
    bool IndexBoundFaces()
    {
        for (std::uint32_t body = 0; body < m_Shells.size(); ++body)
        {
            for (const auto& face : m_Shells[body].faces)
            {
                const auto found = m_PlaneFaces.find(face.plane);

                if (face.kind == BSPWaterFaceKind::Air || found == m_PlaneFaces.end())
                    continue;

                auto&             planeFaces = found->second;
                BSPWaterShellFace boundFace{body, &face, &planeFaces, {}};

                if (!IndexFace(face.vertices, planeFaces, boundFace.edges))
                    return false;

                m_BoundFaces.push_back(std::move(boundFace));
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
    //each once, and which way the face faces the first of each body's. The air faces on a plane are in the order of
    //their bodies, so the contacts with a body follow one another. False when the budget runs out.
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

            if (!contacts.empty() && contacts.back().body == airFace.body)
                continue;

            const BSPWaterFaceContact contact{airFace.body, Dot(normal, airFace.pFace->outward) > 0};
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

    //Whether the inner polygon of a turbulent face lying on one body reaches past that body's faces on its plane, of
    //every kind, that face the way of the air faces it lies on: a brush entity's face, which the compile tools do not
    //clip by the world's brushes, reaches into the wall that buries part of its side. The body's faces that face the
    //other way bound it on the other side of the plane. False when the budget runs out.
    bool FindReachesPast(const std::vector<Vector3d>& inner, const BSPWaterCoverFace& cover, const BSPWaterFaceContact& contact, const BSPWaterPlaneTolerance& tolerance, bool& bReachesPast)
    {
        //The contact comes from an air face of the body on the plane, so the body has faces there.
        const auto& bodyFaces = m_BodyFaces[contact.body].at(cover.pFace->plane);
        const bool  bAlong    = (Dot(cover.pFace->normal, bodyFaces.outward) > 0) == contact.bFacesOut;

        return FindRemainder(inner, bAlong ? bodyFaces.along : bodyFaces.against, tolerance, bReachesPast);
    }

    //Flags the bodies a turbulent face overhangs: every body when it lies on more than one, as it then reaches past the
    //faces of each; else the one body it lies on when it reaches past that body's faces on the plane that face the way
    //of the first air face it lies on. A face that also lies on an air face of the body facing the other way, which
    //the volume cannot take for the top of either way, reaches past them there. False when the budget runs out.
    bool FlagOverhangs(const std::vector<Vector3d>& inner, const BSPWaterCoverFace& cover, const BSPWaterPlaneTolerance& tolerance, const std::vector<BSPWaterFaceContact>& contacts)
    {
        const bool bOnSeveralBodies = contacts.size() > 1;

        for (const auto& contact : contacts)
        {
            if (bOnSeveralBodies)
                m_Surfaces[contact.body].bOverhanging = true;
        }

        const bool bOnOneBody = contacts.size() == 1;

        if (!bOnOneBody)
            return true;

        const auto& contact      = contacts.front();
        bool        bReachesPast = false;

        if (!FindReachesPast(inner, cover, contact, tolerance, bReachesPast))
            return false;

        if (bReachesPast)
            m_Surfaces[contact.body].bOverhanging = true;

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

        if (!FlagOverhangs(inner, cover, tolerance, contacts))
            return false;

        m_Meter.ReleaseVertices(inner.size());

        return true;
    }

    //The edge planes of the turbulent faces that can cover the air face: those its body takes on the air face's plane
    //that face out of it. Each such face was compared with the air face when it was placed, which charged the work.
    BSPWaterEdgeLists FindCoverEdges(const BSPWaterShellFace& airFace) const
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
    std::vector<BSPWaterShellFace>                        m_AirFaces{};
    std::vector<BSPWaterShellFace>                        m_BoundFaces{};
    std::vector<BSPWaterCoverFace>                        m_CoverFaces{};
    std::vector<BSPWaterBodyPlanes>                       m_BodyFaces{};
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
