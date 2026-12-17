#include "BSPWaterMesh.h"

#include "BSPWaterBudgetMeter.h"
#include "BSPWaterGeometry.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>
#include <unordered_map>
#include <utility>

namespace GoldSrcAssetConverter
{
//How often cutting a piece by an edge clips it: once for each side.
constexpr std::uint64_t s_ClipsPerEdge = 2;

//The passes over a triangle's corners that checking its closure takes: pairing its edges, its volume and splitting its
//corners' fans.
constexpr std::uint64_t s_ClosurePassesPerTriangle = 3;

//The orders three corners can be taken in: the ordered choices of three of a ring's corners, divided by this, are the
//triangles they make.
constexpr std::uint64_t s_TriangleOrders = 6;

//The axes of a vector, along each of which the welder sorts the vertices.
constexpr std::size_t s_Axes = 3;

//The cells around a vertex's own, along an axis, in which the welding looks for vertices within the weld distance.
constexpr std::int64_t s_NeighborCells = 1;

//The fractional part of the golden ratio in 64 bits: multiplying by it spreads nearby values over a hash's bits.
constexpr std::uint64_t s_GoldenRatioBits = 0x9e3779b97f4a7c15ull;

//A face of a body's mesh before welding: its kind and source as BSPWaterMeshTriangle has them, its BSP plane, the unit
//normal of that plane pointing out of the body, and its polygon.
struct BSPWaterMeshFace
{
    BSPWaterFaceKind      kind{};
    std::uint32_t         source{};
    std::uint32_t         plane{};
    Vector3d              outward{};
    std::vector<Vector3d> polygon{};
};

//A face of a body's mesh after welding: its corners, indices of welded vertices, counterclockwise seen from outside.
struct BSPWaterMeshPolygon
{
    BSPWaterFaceKind           kind{};
    std::uint32_t              source{};
    Vector3d                   outward{};
    std::vector<std::uint32_t> corners{};
};

//A cell of the welding's grid, whose side is the weld distance.
struct BSPWaterGridCell
{
    std::int64_t x{};
    std::int64_t y{};
    std::int64_t z{};

    bool operator==(const BSPWaterGridCell& other) const
    {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct BSPWaterGridCellHash
{
    std::size_t operator()(const BSPWaterGridCell& cell) const
    {
        auto seed = static_cast<std::uint64_t>(cell.x);
        seed      = (seed * s_GoldenRatioBits) ^ static_cast<std::uint64_t>(cell.y);
        seed      = (seed * s_GoldenRatioBits) ^ static_cast<std::uint64_t>(cell.z);

        return static_cast<std::size_t>(seed * s_GoldenRatioBits);
    }
};

//An edge of a mesh's triangle: the triangle, and the corner the edge starts from, counterclockwise seen from outside.
struct BSPWaterTriangleEdge
{
    std::uint32_t triangle{};
    std::uint32_t corner{};
};

//A triangle of a mesh by its vertices in ascending order, and whether its winding, from its lowest vertex, goes up:
//next to the lower of the other two.
struct BSPWaterTriangleCorners
{
    std::array<std::uint32_t, BSPTriangleCorners> vertices{};
    bool                                          bUp{};
    std::uint32_t                                 triangle{};
};

//A triangle around an edge that more than two share: its edge, the angle at which it leaves the edge, how far its
//corner across lies from the edge's line, and whether it runs along the edge from the edge's lower vertex index to
//its higher.
struct BSPWaterEdgeFin
{
    BSPWaterTriangleEdge edge{};
    double               angle{};
    double               reach{};
    bool                 bForward{};
};

//The coordinate of a vector along an axis: 0 for X, 1 for Y, 2 for Z.
static double GetAxisCoordinate(const Vector3d& vector, std::size_t axis)
{
    const double coordinates[s_Axes] = {vector.x, vector.y, vector.z};

    return coordinates[axis];
}

//The axis along which the segment ab is shortest.
static std::size_t GetShortestAxis(const Vector3d& a, const Vector3d& b)
{
    const auto  extent = b - a;
    std::size_t axis   = 0;

    for (std::size_t other = 1; other < s_Axes; ++other)
    {
        if (std::fabs(GetAxisCoordinate(extent, other)) < std::fabs(GetAxisCoordinate(extent, axis)))
            axis = other;
    }

    return axis;
}

//The largest difference between two points along an axis. The compile tools round each coordinate of a vertex on
//its own, so two vertices of one point differ by up to the rounding along each axis, and by more than it across them.
static double GetAxisDistance(const Vector3d& a, const Vector3d& b)
{
    return std::max({std::fabs(a.x - b.x), std::fabs(a.y - b.y), std::fabs(a.z - b.z)});
}

//Whether a point of the segment from a to b lies within distance of point along every axis, and where along it: the
//fraction of ab from a at which point projects onto the line, kept to the part of the segment that near. The part is
//where the segment's intervals along the axes, as fractions of ab, meet. Projection alone misses it: the point it
//finds can be farther than distance along one axis while another point of the segment is within it along all.
static bool IsNearSegment(const Vector3d& point, const Vector3d& a, const Vector3d& b, double distance, double& fraction)
{
    const auto ab   = b - a;
    double     low  = 0;
    double     high = 1;

    for (std::size_t axis = 0; axis < s_Axes; ++axis)
    {
        const double offset = GetAxisCoordinate(a, axis) - GetAxisCoordinate(point, axis);
        const double step   = GetAxisCoordinate(ab, axis);

        if (step == 0)
        {
            if (std::fabs(offset) > distance)
                return false;

            continue;
        }

        const double first  = (-distance - offset) / step;
        const double second = (distance - offset) / step;

        low  = std::max(low, std::min(first, second));
        high = std::min(high, std::max(first, second));
    }

    if (low > high)
        return false;

    const double length = Dot(ab, ab);
    fraction            = std::clamp(length > 0 ? Dot(point - a, ab) / length : 0, low, high);

    return true;
}

//The key of the undirected edge between two vertices, and whether it runs from a to b along it.
static std::uint64_t MakeEdgeKey(std::uint32_t a, std::uint32_t b, bool& bForward)
{
    constexpr std::uint32_t s_IndexBits = 32;

    bForward = a < b;

    const std::uint64_t low  = std::min(a, b);
    const std::uint64_t high = std::max(a, b);

    return (low << s_IndexBits) | high;
}

//The width of the triangle abc by IsPolygonWiderThan's measure, its area over half its perimeter, negative when it
//winds clockwise seen along normal.
static double GetTriangleWidth(const Vector3d& a, const Vector3d& b, const Vector3d& c, const Vector3d& normal)
{
    constexpr double s_Half = 0.5;

    const double area          = s_Half * Dot(Cross(b - a, c - a), normal);
    const double halfPerimeter = s_Half * (Length(b - a) + Length(c - b) + Length(a - c));

    return halfPerimeter > 0 ? area / halfPerimeter : 0;
}

//Welds the meshes of one model's bodies within a budget, as WeldWaterBodyMeshes describes.
class CWaterMeshWelder
{
public:
    CWaterMeshWelder(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPWaterBodySurface>& surfaces, const std::vector<BSPTurbulentFace>& turbulentFaces, const BSPWaterBudget& budget) :
        m_Shells(shells), m_Surfaces(surfaces), m_TurbulentFaces(turbulentFaces), m_Meter(budget)
    {
        for (std::size_t i = 0; i < turbulentFaces.size(); ++i)
            m_TurbulentIndices.emplace(turbulentFaces[i].face, i);
    }

    //Welds every matched body's mesh. False when the work or the vertices held exceed the budget, which each step
    //checks as it spends them, before the next.
    bool WeldMeshes()
    {
        m_Meshes.resize(m_Shells.size());

        for (std::size_t body = 0; body < m_Shells.size(); ++body)
        {
            const auto& surface  = m_Surfaces[body];
            const bool  bMatched = !surface.bUncovered && !surface.bOverhanging && !m_Shells[body].bMixedLiquid;

            if (!bMatched)
            {
                m_Meshes[body].result = BSPWaterMeshResult::Unmatched;
                continue;
            }

            if (!WeldMesh(body))
                return false;
        }

        return true;
    }

    std::vector<BSPWaterBodyMesh> TakeMeshes()
    {
        return std::move(m_Meshes);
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
    //Welds one body's mesh:
    //1. Collects its faces, and measures its tolerance.
    //2. Welds their vertices.
    //3. Inserts the vertices along their edges.
    //4. Cuts them into triangles, cancels the pairs on the same corners facing apart, and drops the vertices no
    //   triangle uses.
    //5. Checks that the triangles close.
    //False when the budget runs out.
    bool WeldMesh(std::size_t body)
    {
        auto& mesh = m_Meshes[body];

        std::vector<BSPWaterMeshFace> faces;

        if (!CollectFaces(body, faces))
            return false;

        //The part of a Liquid face the top covers stays with it, unpushed.
        mesh.bLiquidStays = m_bLiquidCovered;

        std::vector<BSPWaterMeshPolygon> polygons;

        if (!WeldFaces(faces, mesh, polygons) || !InsertEdgeVertices(mesh, polygons))
            return false;

        bool bTriangulated = true;

        for (const auto& polygon : polygons)
        {
            if (!Triangulate(mesh, polygon, bTriangulated))
                return false;

            if (!bTriangulated)
                break;
        }

        for (const auto& polygon : polygons)
            m_Meter.ReleaseVertices(polygon.corners.size());

        if (!bTriangulated)
        {
            mesh.result = BSPWaterMeshResult::Untriangulated;
            return true;
        }

        return CancelOpposedTriangles(mesh) && DropUnusedVertices(mesh) && CheckClosure(mesh);
    }

    //Cancels each pair of triangles on the same three vertices wound opposite ways: two faces that welded onto each
    //other, a part of the body thinner than the weld distance welded flat, enclose nothing there. Left in, they would
    //leave its edges two ways the same way. False when the budget runs out.
    bool CancelOpposedTriangles(BSPWaterBodyMesh& mesh)
    {
        //One for each triangle.
        if (!m_Meter.SpendWork(mesh.triangles.size()))
            return false;

        //Each triangle by its vertices in order, and whether its winding, from its lowest, runs up.
        std::vector<BSPWaterTriangleCorners> corners;

        for (std::uint32_t i = 0; i < mesh.triangles.size(); ++i)
        {
            auto vertices = mesh.triangles[i].vertices;
            std::rotate(vertices.begin(), std::min_element(vertices.begin(), vertices.end()), vertices.end());

            const bool bUp = vertices[1] < vertices[2];
            std::sort(vertices.begin(), vertices.end());

            const BSPWaterTriangleCorners entry{vertices, bUp, i};
            corners.push_back(entry);
        }

        std::sort(corners.begin(), corners.end(), [](const BSPWaterTriangleCorners& a, const BSPWaterTriangleCorners& b) {
            return std::tie(a.vertices, a.bUp, a.triangle) < std::tie(b.vertices, b.bUp, b.triangle);
        });

        std::vector<bool> cancelled(mesh.triangles.size());

        for (std::size_t first = 0; first < corners.size();)
        {
            auto last = first;

            while (last < corners.size() && corners[last].vertices == corners[first].vertices)
                ++last;

            //Those wound down sort first: each pairs with one wound up, in order.
            auto up = first;

            while (up < last && !corners[up].bUp)
                ++up;

            for (auto down = first, opposite = up; down < up && opposite < last; ++down, ++opposite)
            {
                cancelled[corners[down].triangle]     = true;
                cancelled[corners[opposite].triangle] = true;
            }

            first = last;
        }

        std::vector<BSPWaterMeshTriangle> kept;

        for (std::uint32_t i = 0; i < mesh.triangles.size(); ++i)
        {
            if (!cancelled[i])
                kept.push_back(mesh.triangles[i]);
        }

        m_Meter.ReleaseVertices(BSPTriangleCorners * (mesh.triangles.size() - kept.size()));
        mesh.triangles = std::move(kept);

        return true;
    }

    //Drops the vertices no triangle uses, numbering the others in order: a spike's corner, or a vertex only a dropped
    //face had. False when the budget runs out.
    bool DropUnusedVertices(BSPWaterBodyMesh& mesh)
    {
        constexpr std::uint32_t s_Unused = std::numeric_limits<std::uint32_t>::max();

        //One for each vertex and each triangle's corner.
        if (!m_Meter.SpendWork(mesh.vertices.size() + BSPTriangleCorners * mesh.triangles.size()))
            return false;

        std::vector<std::uint32_t> numbers(mesh.vertices.size(), s_Unused);

        for (const auto& triangle : mesh.triangles)
        {
            for (const auto vertex : triangle.vertices)
                numbers[vertex] = 0;
        }

        std::vector<Vector3d> used;

        for (std::size_t i = 0; i < mesh.vertices.size(); ++i)
        {
            if (numbers[i] == s_Unused)
                continue;

            numbers[i] = static_cast<std::uint32_t>(used.size());
            used.push_back(mesh.vertices[i]);
        }

        for (auto& triangle : mesh.triangles)
        {
            for (auto& vertex : triangle.vertices)
                vertex = numbers[vertex];
        }

        m_Meter.ReleaseVertices(mesh.vertices.size() - used.size());
        mesh.vertices = std::move(used);

        return true;
    }

    //Holds a face's polygon and adds it to the faces. False when the budget runs out.
    bool AddFace(BSPWaterMeshFace face, std::vector<BSPWaterMeshFace>& faces)
    {
        if (!m_Meter.HoldVertices(face.polygon.size()))
            return false;

        faces.push_back(std::move(face));

        return true;
    }

    //The faces of the top, collected into faces: the turbulent faces the body takes facing out, or an invisible body's
    //air faces. False when the budget runs out.
    bool CollectTop(std::size_t body, std::vector<BSPWaterMeshFace>& faces)
    {
        const auto& surface = m_Surfaces[body];
        const auto& shell   = m_Shells[body];

        if (surface.bInvisible)
        {
            for (std::uint32_t i = 0; i < shell.faces.size(); ++i)
            {
                const auto& face = shell.faces[i];

                if (face.kind == BSPWaterFaceKind::Air && !AddFace({face.kind, i, face.plane, face.outward, face.vertices}, faces))
                    return false;
            }

            return true;
        }

        for (const auto& taken : surface.faces)
        {
            if (!taken.bFacesOut)
                continue;

            const auto& turbulent = m_TurbulentFaces[m_TurbulentIndices.at(taken.face)];

            if (!AddFace({BSPWaterFaceKind::Air, turbulent.face, turbulent.plane, turbulent.normal, turbulent.vertices}, faces))
                return false;
        }

        return true;
    }

    //Cuts the convex polygon of the given edge planes, moved outward by inset, out of the piece, adding the parts of
    //the piece beyond it that have area to remainder: beyond each edge, within the edges before it. The remainder holds
    //their vertices; the piece is left as the part within the polygon, not held. False when the budget runs out.
    bool CutPiece(std::vector<Vector3d>& piece, const std::vector<BSPWaterPlane>& edges, double inset, std::vector<std::vector<Vector3d>>& remainder)
    {
        for (const auto& edge : edges)
        {
            if (piece.size() < BSPMinPolygonVertices)
                break;

            if (!m_Meter.SpendWork(s_ClipsPerEdge * piece.size()))
                return false;

            const auto outer  = MovePlane(edge, -inset);
            auto       beyond = piece;
            ClipPolygonByPlane(beyond, outer, false);
            ClipPolygonByPlane(piece, outer, true);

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

    //The planes of a top face's edges (MakePolygonEdgePlanes), made the first time a face of the shell needs them: each
    //edge's plane tested against every vertex. They stay held while the faces are collected. False when the budget
    //runs out.
    bool MakeTopEdges(const BSPWaterMeshFace& top, std::size_t index)
    {
        if (m_TopEdgesMade[index])
            return true;

        const std::uint64_t vertices = top.polygon.size();

        if (!m_Meter.SpendWork(vertices * vertices))
            return false;

        m_TopEdges[index]     = MakePolygonEdgePlanes(top.polygon);
        m_TopEdgesMade[index] = true;

        return m_Meter.HoldVertices(m_TopEdges[index].size());
    }

    //Adds a face of the shell to faces, without the parts that the top's faces on its BSP plane facing its way cover,
    //each moved outward by inset, and notes in m_bLiquidCovered when a part of a Liquid face they cover is wider
    //(IsPolygonWiderThan) than the weld distance: a top face beside it covers a sliver as wide as the inset and the
    //rounding. False when the budget runs out.
    bool AddUncoveredParts(const BSPWaterBoundaryFace& face, std::uint32_t source, std::size_t topFaces, double inset, std::vector<BSPWaterMeshFace>& faces)
    {
        std::vector<std::vector<Vector3d>> pieces;
        pieces.push_back(face.vertices);

        if (!m_Meter.HoldVertices(face.vertices.size()))
            return false;

        for (std::size_t i = 0; i < topFaces && !pieces.empty(); ++i)
        {
            const auto& top     = faces[i];
            const bool  bCovers = top.plane == face.plane && Dot(top.outward, face.outward) > 0;

            if (!bCovers)
                continue;

            if (!MakeTopEdges(top, i))
                return false;

            const auto& edges = m_TopEdges[i];

            std::vector<std::vector<Vector3d>> remainder;

            for (auto& piece : pieces)
            {
                m_Meter.ReleaseVertices(piece.size());

                if (!CutPiece(piece, edges, inset, remainder))
                    return false;

                if (face.kind == BSPWaterFaceKind::Liquid && !m_bLiquidCovered)
                {
                    if (!m_Meter.SpendWork(piece.size()))
                        return false;

                    m_bLiquidCovered = IsPolygonWiderThan(piece, m_WeldDistance);
                }
            }

            pieces = std::move(remainder);
        }

        //The pieces are held already.
        for (auto& piece : pieces)
        {
            BSPWaterMeshFace part{face.kind, source, face.plane, face.outward, std::move(piece)};
            faces.push_back(std::move(part));
        }

        return true;
    }

    //Collects a body's faces (step 1 of WeldWaterBodyMeshes) and its tolerance. False when the budget runs out.
    bool CollectFaces(std::size_t body, std::vector<BSPWaterMeshFace>& faces)
    {
        const auto& shell = m_Shells[body];

        if (!CollectTop(body, faces))
            return false;

        const auto topFaces = faces.size();

        //The tolerance measures every face, the top and the shell.
        double magnitude = 0;

        for (const auto& face : faces)
            magnitude = std::max(magnitude, GetPolygonMagnitude(face.polygon));

        for (const auto& face : shell.faces)
            magnitude = std::max(magnitude, GetPolygonMagnitude(face.vertices));

        std::uint64_t measured = 0;

        for (const auto& face : faces)
            measured += face.polygon.size();

        for (const auto& face : shell.faces)
            measured += face.vertices.size();

        if (!m_Meter.SpendWork(measured))
            return false;

        m_Tolerance      = GetWaterTolerance(magnitude);
        m_WeldDistance   = BSPWaterWeldTolerances * m_Tolerance;
        m_bLiquidCovered = false;

        //An invisible body's top is its air faces, which meet its other faces as the shell has them.
        const auto coveringFaces = m_Surfaces[body].bInvisible ? 0 : topFaces;

        m_TopEdges.assign(coveringFaces, {});
        m_TopEdgesMade.assign(coveringFaces, false);

        for (std::uint32_t i = 0; i < shell.faces.size(); ++i)
        {
            const auto& face = shell.faces[i];

            //The top covers the air faces, or is them.
            if (face.kind == BSPWaterFaceKind::Air)
                continue;

            if (!AddUncoveredParts(face, i, coveringFaces, m_Tolerance / 2, faces))
                return false;
        }

        for (const auto& edges : m_TopEdges)
            m_Meter.ReleaseVertices(edges.size());

        return true;
    }

    //The cell of the welding's grid that holds the point.
    BSPWaterGridCell GetGridCell(const Vector3d& point) const
    {
        return {static_cast<std::int64_t>(std::floor(point.x / m_WeldDistance)), static_cast<std::int64_t>(std::floor(point.y / m_WeldDistance)), static_cast<std::int64_t>(std::floor(point.z / m_WeldDistance))};
    }

    //The index of the welded vertex within the weld distance of the point nearest to it, or a new vertex at the point
    //when there is none. False when the budget runs out.
    bool WeldVertex(const Vector3d& point, BSPWaterBodyMesh& mesh, std::uint32_t& index)
    {
        const auto cell = GetGridCell(point);

        double nearest = m_WeldDistance;
        bool   bFound  = false;

        std::uint64_t compared = 0;

        for (std::int64_t dx = -s_NeighborCells; dx <= s_NeighborCells; ++dx)
        {
            for (std::int64_t dy = -s_NeighborCells; dy <= s_NeighborCells; ++dy)
            {
                for (std::int64_t dz = -s_NeighborCells; dz <= s_NeighborCells; ++dz)
                {
                    const auto found = m_Grid.find({cell.x + dx, cell.y + dy, cell.z + dz});

                    if (found == m_Grid.end())
                        continue;

                    for (const auto candidate : found->second)
                    {
                        ++compared;

                        const double distance = GetAxisDistance(mesh.vertices[candidate], point);

                        if (distance <= nearest)
                        {
                            nearest = distance;
                            index   = candidate;
                            bFound  = true;
                        }
                    }
                }
            }
        }

        //One for the vertex, one for each vertex compared.
        if (!m_Meter.SpendWork(1 + compared))
            return false;

        if (bFound)
            return true;

        index = static_cast<std::uint32_t>(mesh.vertices.size());
        mesh.vertices.push_back(point);
        m_Grid[cell].push_back(index);

        return m_Meter.HoldVertices(1);
    }

    //Welds the faces' vertices (step 2 of WeldWaterBodyMeshes) into the mesh's vertices and the polygons' corners,
    //wound counterclockwise seen from outside. False when the budget runs out.
    bool WeldFaces(const std::vector<BSPWaterMeshFace>& faces, BSPWaterBodyMesh& mesh, std::vector<BSPWaterMeshPolygon>& polygons)
    {
        m_Grid.clear();

        for (const auto& face : faces)
        {
            BSPWaterMeshPolygon polygon{face.kind, face.source, face.outward, {}};

            for (const auto& point : face.polygon)
            {
                std::uint32_t index = 0;

                if (!WeldVertex(point, mesh, index))
                    return false;

                const bool bRepeated = !polygon.corners.empty() && polygon.corners.back() == index;

                if (!bRepeated)
                    polygon.corners.push_back(index);
            }

            while (polygon.corners.size() > 1 && polygon.corners.back() == polygon.corners.front())
                polygon.corners.pop_back();

            if (polygon.corners.size() < BSPMinPolygonVertices)
                continue;

            std::vector<Vector3d> corners;

            for (const auto index : polygon.corners)
                corners.push_back(mesh.vertices[index]);

            if (Dot(PolygonWinding(corners), polygon.outward) < 0)
                std::reverse(polygon.corners.begin(), polygon.corners.end());

            if (!m_Meter.HoldVertices(polygon.corners.size()))
                return false;

            polygons.push_back(std::move(polygon));
        }

        for (const auto& face : faces)
            m_Meter.ReleaseVertices(face.polygon.size());

        return true;
    }

    //Finds the vertices within the weld distance of the edge from a to b along each axis (IsNearSegment), farther than
    //it from its ends and not corners of the polygon (marked with m_PolygonMark), in order along it. Welding leaves no
    //two vertices that near each other but where rounding puts them in cells farther apart, so the ends are checked.
    //False when the budget runs out.
    bool FindEdgeVertices(const BSPWaterBodyMesh& mesh, std::uint32_t a, std::uint32_t b, std::vector<std::uint32_t>& found)
    {
        const auto& start = mesh.vertices[a];
        const auto& end   = mesh.vertices[b];
        const auto  axis  = GetShortestAxis(start, end);
        const auto& order = m_AxisOrders[axis];

        const double low  = std::min(GetAxisCoordinate(start, axis), GetAxisCoordinate(end, axis)) - m_WeldDistance;
        const double high = std::max(GetAxisCoordinate(start, axis), GetAxisCoordinate(end, axis)) + m_WeldDistance;

        const auto IsBelow = [&](std::uint32_t index, double coordinate) {
            return GetAxisCoordinate(mesh.vertices[index], axis) < coordinate;
        };

        std::vector<std::pair<double, std::uint32_t>> along;
        std::uint64_t                                 compared = 0;

        for (auto it = std::lower_bound(order.begin(), order.end(), low, IsBelow); it != order.end() && GetAxisCoordinate(mesh.vertices[*it], axis) <= high; ++it)
        {
            ++compared;

            const auto  candidate = *it;
            const auto& point     = mesh.vertices[candidate];

            if (m_CornerMarks[candidate] == m_PolygonMark)
                continue;

            double     fraction = 0;
            const bool bNear    = IsNearSegment(point, start, end, m_WeldDistance, fraction);
            const bool bInside  = GetAxisDistance(point, start) > m_WeldDistance && GetAxisDistance(point, end) > m_WeldDistance;

            if (bNear && bInside)
                along.emplace_back(fraction, candidate);
        }

        //One for the edge, one for each vertex compared.
        if (!m_Meter.SpendWork(1 + compared))
            return false;

        std::sort(along.begin(), along.end());

        for (const auto& [fraction, index] : along)
            found.push_back(index);

        return true;
    }

    //Inserts into the polygons' edges the vertices along them (step 3 of WeldWaterBodyMeshes). False when the budget
    //runs out.
    bool InsertEdgeVertices(const BSPWaterBodyMesh& mesh, std::vector<BSPWaterMeshPolygon>& polygons)
    {
        for (std::size_t axis = 0; axis < s_Axes; ++axis)
        {
            auto& order = m_AxisOrders[axis];
            order.resize(mesh.vertices.size());

            for (std::uint32_t i = 0; i < order.size(); ++i)
                order[i] = i;

            std::sort(order.begin(), order.end(), [&](std::uint32_t a, std::uint32_t b) {
                return GetAxisCoordinate(mesh.vertices[a], axis) < GetAxisCoordinate(mesh.vertices[b], axis);
            });
        }

        m_CornerMarks.assign(mesh.vertices.size(), 0);
        m_PolygonMark = 0;

        for (auto& polygon : polygons)
        {
            ++m_PolygonMark;

            for (const auto corner : polygon.corners)
                m_CornerMarks[corner] = m_PolygonMark;

            std::vector<std::uint32_t> corners;

            for (std::size_t i = 0; i < polygon.corners.size(); ++i)
            {
                const auto a = polygon.corners[i];
                const auto b = polygon.corners[(i + 1) % polygon.corners.size()];

                corners.push_back(a);

                if (!FindEdgeVertices(mesh, a, b, corners))
                    return false;
            }

            if (!m_Meter.HoldVertices(corners.size() - polygon.corners.size()) || !m_Meter.SpendWork(corners.size()))
                return false;

            const auto inserted = corners.size();
            RemoveSpikes(corners);
            m_Meter.ReleaseVertices(inserted - corners.size());

            polygon.corners = std::move(corners);
        }

        return true;
    }

    //Removes from a ring of corners each spike: a corner whose neighbors are the same vertex, which goes with one of
    //them. A vertex near a sharp corner lies within the weld distance of both its edges, and is inserted into each: the
    //faces on either side then meet along it without the corner, which the spike only went out to and back from.
    static void RemoveSpikes(std::vector<std::uint32_t>& ring)
    {
        std::vector<std::uint32_t> kept;

        for (const auto corner : ring)
        {
            const bool bSpike = kept.size() > 1 && kept[kept.size() - 2] == corner;

            if (bSpike)
                kept.pop_back();
            else
                kept.push_back(corner);
        }

        //Spikes where the ring closes, from its last corners to its first.
        while (kept.size() >= BSPMinPolygonVertices)
        {
            if (kept[kept.size() - 2] == kept.front())
            {
                kept.pop_back();
                kept.pop_back();
            }
            else if (kept.back() == kept[1])
            {
                kept.erase(kept.begin());
                kept.pop_back();
            }
            else
            {
                break;
            }
        }

        ring = std::move(kept);
    }

    //Cuts a polygon into triangles along its corners (step 4 of WeldWaterBodyMeshes), adding them to the mesh. Of the
    //cuts, it takes the one whose thinnest triangle is widest (GetTriangleWidth), by dynamic programming over the spans
    //of its ring: the widest cut of the span from corner i to corner j takes a triangle (i, k, j) and the widest cuts
    //of the spans on either side of it. Ear clipping can fail where welding left corners along an edge: clipping the
    //corner across from them first leaves a row of them nothing can cut. bTriangulated is false when even the widest
    //cut has a triangle without area (HasPolygonArea). False when the budget runs out.
    bool Triangulate(BSPWaterBodyMesh& mesh, const BSPWaterMeshPolygon& polygon, bool& bTriangulated)
    {
        const auto& ring    = polygon.corners;
        const auto  corners = ring.size();

        //Its spikes gone, a polygon may have no corners left to cut.
        if (corners < BSPTriangleCorners)
            return true;

        //One for each triangle weighed: each three of the corners.
        const std::uint64_t count = corners;

        if (!m_Meter.SpendWork(count * (count - 1) * (count - 2) / s_TriangleOrders))
            return false;

        //widths[i * corners + j] is the width of the widest cut of the span from i to j, splits[i * corners + j] the
        //corner its triangle takes. A span of one edge has no triangles to be thin.
        constexpr double s_NoTriangle = std::numeric_limits<double>::infinity();

        std::vector<double>      widths(corners * corners, s_NoTriangle);
        std::vector<std::size_t> splits(corners * corners);

        for (std::size_t span = BSPTriangleCorners - 1; span < corners; ++span)
        {
            for (std::size_t i = 0; i + span < corners; ++i)
            {
                const auto j     = i + span;
                auto&      width = widths[i * corners + j];
                width            = -s_NoTriangle;

                for (auto k = i + 1; k < j; ++k)
                {
                    const auto&  a        = mesh.vertices[ring[i]];
                    const auto&  b        = mesh.vertices[ring[k]];
                    const auto&  c        = mesh.vertices[ring[j]];
                    const double thinnest = std::min({GetTriangleWidth(a, b, c, polygon.outward), widths[i * corners + k], widths[k * corners + j]});

                    if (thinnest > width)
                    {
                        width                   = thinnest;
                        splits[i * corners + j] = k;
                    }
                }
            }
        }

        if (!(widths[corners - 1] > BSPWaterLengthEpsilon))
        {
            bTriangulated = false;
            return true;
        }

        std::vector<std::pair<std::size_t, std::size_t>> spans{{0, corners - 1}};

        while (!spans.empty())
        {
            const auto [i, j] = spans.back();
            spans.pop_back();

            if (j - i < BSPTriangleCorners - 1)
                continue;

            const auto k = splits[i * corners + j];

            if (!AddTriangle(mesh, polygon, ring[i], ring[k], ring[j]))
                return false;

            spans.emplace_back(i, k);
            spans.emplace_back(k, j);
        }

        return true;
    }

    //Adds a triangle of the polygon to the mesh, holding its corners. False when the budget runs out.
    bool AddTriangle(BSPWaterBodyMesh& mesh, const BSPWaterMeshPolygon& polygon, std::uint32_t a, std::uint32_t b, std::uint32_t c)
    {
        const BSPWaterMeshTriangle triangle{{a, b, c}, polygon.kind, polygon.source};
        mesh.triangles.push_back(triangle);

        return m_Meter.HoldVertices(BSPTriangleCorners);
    }

    //The index of a triangle's edge among the mesh's, three to a triangle.
    static std::size_t GetEdgeIndex(const BSPWaterTriangleEdge& edge)
    {
        return static_cast<std::size_t>(edge.triangle) * BSPTriangleCorners + edge.corner;
    }

    //The vertex at a triangle's corner, steps after the corner its edge starts from: 0 its start, 1 its end, 2 the
    //corner across from it.
    static std::uint32_t GetEdgeVertex(const BSPWaterBodyMesh& mesh, const BSPWaterTriangleEdge& edge, std::uint32_t steps)
    {
        return mesh.triangles[edge.triangle].vertices[(edge.corner + steps) % BSPTriangleCorners];
    }

    //Pairs the triangles around an edge from low to high that more than two share, each with the next around the edge
    //on the body's inside. Turning around the edge from low to high by the right-hand rule, the inside lies behind a
    //triangle that runs forward along it, and ahead of one that runs back, so each triangle that runs back encloses the
    //inside with the next one around, which must run forward. False when they do not alternate so, the triangles
    //crossing around the edge, or when two leave it the same way, which orders them around it by chance: where a part
    //of the body thinner than the weld distance welded flat, its two sides lie on each other and enclose nothing.
    static bool PairAroundEdge(const BSPWaterBodyMesh& mesh, const std::vector<BSPWaterTriangleEdge>& uses, std::uint32_t low, std::uint32_t high, std::vector<BSPWaterTriangleEdge>& partners)
    {
        constexpr std::uint32_t s_AcrossStep = 2;

        const auto&    start = mesh.vertices[low];
        const auto     along = mesh.vertices[high] - start;
        const auto     axis  = along * (1.0 / Length(along));
        const auto     u     = MakePerpendicularUnit(axis);
        const Vector3d v     = Cross(axis, u);

        std::vector<BSPWaterEdgeFin> fins;

        for (const auto& use : uses)
        {
            const auto            across = mesh.vertices[GetEdgeVertex(mesh, use, s_AcrossStep)] - start;
            const auto            out    = across - axis * Dot(across, axis);
            const BSPWaterEdgeFin fin{use, std::atan2(Dot(out, v), Dot(out, u)), Length(out), GetEdgeVertex(mesh, use, 0) == low};
            fins.push_back(fin);
        }

        std::sort(fins.begin(), fins.end(), [](const BSPWaterEdgeFin& a, const BSPWaterEdgeFin& b) {
            return a.angle < b.angle;
        });

        //Two triangles leave the edge the same way when the nearer's corner across lies within BSPWaterLengthEpsilon of
        //the other's half-plane: the sine of the angle between them times its distance from the edge.
        constexpr double s_Pi          = 3.14159265358979323846;
        constexpr double s_FullTurn    = 2 * s_Pi;
        constexpr double s_QuarterTurn = s_FullTurn / 4;

        for (std::size_t i = 0; i < fins.size(); ++i)
        {
            const auto&  fin  = fins[i];
            const auto&  next = fins[(i + 1) % fins.size()];
            const double turn = next.angle - fin.angle + (i + 1 == fins.size() ? s_FullTurn : 0);

            if (turn < s_QuarterTurn && std::sin(turn) * std::min(fin.reach, next.reach) <= BSPWaterLengthEpsilon)
                return false;
        }

        for (std::size_t i = 0; i < fins.size(); ++i)
        {
            if (fins[i].bForward)
                continue;

            const auto& next = fins[(i + 1) % fins.size()];

            if (!next.bForward)
                return false;

            partners[GetEdgeIndex(fins[i].edge)] = next.edge;
            partners[GetEdgeIndex(next.edge)]    = fins[i].edge;
        }

        return true;
    }

    //Pairs each edge of the mesh's triangles with the edge of the triangle across it, which runs back along it
    //(PairAroundEdge where more than two share it), counting in fins the triangles around the edges more than two
    //share, over all edges. OpenEdge when an edge has a triangle on one side only, else NonManifoldEdge when its
    //triangles do not pair up, else Closed.
    static BSPWaterMeshResult PairEdges(const BSPWaterBodyMesh& mesh, std::vector<BSPWaterTriangleEdge>& partners, std::uint64_t& fins)
    {
        constexpr std::uint32_t s_IndexBits = 32;

        std::unordered_map<std::uint64_t, std::vector<BSPWaterTriangleEdge>> edges;

        for (std::uint32_t triangle = 0; triangle < mesh.triangles.size(); ++triangle)
        {
            for (std::uint32_t corner = 0; corner < BSPTriangleCorners; ++corner)
            {
                const BSPWaterTriangleEdge edge{triangle, corner};

                bool       bForward = false;
                const auto key      = MakeEdgeKey(GetEdgeVertex(mesh, edge, 0), GetEdgeVertex(mesh, edge, 1), bForward);
                edges[key].push_back(edge);
            }
        }

        auto result = BSPWaterMeshResult::Closed;
        bool bOpen  = false;

        for (const auto& [key, uses] : edges)
        {
            if (uses.size() == 1)
            {
                bOpen = true;
                continue;
            }

            const auto low  = static_cast<std::uint32_t>(key >> s_IndexBits);
            const auto high = static_cast<std::uint32_t>(key);

            const auto forward = std::count_if(uses.begin(), uses.end(), [&](const BSPWaterTriangleEdge& use) {
                return GetEdgeVertex(mesh, use, 0) == low;
            });

            if (static_cast<std::size_t>(forward) * 2 != uses.size())
            {
                result = BSPWaterMeshResult::NonManifoldEdge;
                continue;
            }

            if (uses.size() == 2)
            {
                partners[GetEdgeIndex(uses[0])] = uses[1];
                partners[GetEdgeIndex(uses[1])] = uses[0];
                continue;
            }

            fins += uses.size();

            if (!PairAroundEdge(mesh, uses, low, high, partners))
                result = BSPWaterMeshResult::NonManifoldEdge;
        }

        return bOpen ? BSPWaterMeshResult::OpenEdge : result;
    }

    //Six times the volume the mesh's triangles enclose, the corners taken from the first vertex, which keeps the
    //products small.
    static double GetVolume(const BSPWaterBodyMesh& mesh)
    {
        double      volume = 0;
        const auto& origin = mesh.vertices.front();

        for (const auto& triangle : mesh.triangles)
        {
            const auto a = mesh.vertices[triangle.vertices[0]] - origin;
            const auto b = mesh.vertices[triangle.vertices[1]] - origin;
            const auto c = mesh.vertices[triangle.vertices[2]] - origin;
            volume += Dot(a, Cross(b, c));
        }

        return volume;
    }

    //Gives each fan of triangles around a vertex, joined across their paired edges, a vertex of its own: where the
    //body touches itself along an edge or at a vertex, each side gets a copy of the vertex, at the same place. Walking
    //a fan crosses the edge into the vertex to the triangle whose edge leaves it. False when the budget runs out.
    bool SplitFans(BSPWaterBodyMesh& mesh, const std::vector<BSPWaterTriangleEdge>& partners)
    {
        constexpr std::uint32_t s_IncomingStep = 2;

        std::vector<bool> walked(partners.size());
        std::vector<bool> fanned(mesh.vertices.size());

        for (std::uint32_t triangle = 0; triangle < mesh.triangles.size(); ++triangle)
        {
            for (std::uint32_t corner = 0; corner < BSPTriangleCorners; ++corner)
            {
                BSPWaterTriangleEdge at{triangle, corner};

                if (walked[GetEdgeIndex(at)])
                    continue;

                const auto vertex = GetEdgeVertex(mesh, at, 0);
                auto       copy   = vertex;

                if (fanned[vertex])
                {
                    copy = static_cast<std::uint32_t>(mesh.vertices.size());
                    mesh.vertices.push_back(mesh.vertices[vertex]);

                    if (!m_Meter.HoldVertices(1))
                        return false;
                }

                fanned[vertex] = true;

                while (!walked[GetEdgeIndex(at)])
                {
                    walked[GetEdgeIndex(at)]                        = true;
                    mesh.triangles[at.triangle].vertices[at.corner] = copy;

                    const BSPWaterTriangleEdge incoming{at.triangle, (at.corner + s_IncomingStep) % BSPTriangleCorners};
                    at = partners[GetEdgeIndex(incoming)];
                }
            }
        }

        return true;
    }

    //Whether no two of the mesh's triangles run along an edge the same way.
    static bool AreEdgesSplit(const BSPWaterBodyMesh& mesh)
    {
        std::unordered_map<std::uint64_t, std::uint32_t> uses;

        for (const auto& triangle : mesh.triangles)
        {
            for (std::uint32_t corner = 0; corner < BSPTriangleCorners; ++corner)
            {
                const auto a = triangle.vertices[corner];
                const auto b = triangle.vertices[(corner + 1) % BSPTriangleCorners];

                bool bForward = false;

                if (++uses[MakeEdgeKey(a, b, bForward)] > 2)
                    return false;
            }
        }

        return true;
    }

    //Checks that the mesh's triangles close (step 5 of WeldWaterBodyMeshes), setting its result, and splits its
    //vertices into one for each fan of a closed mesh. Where the body touches itself along an edge whose ends its
    //triangles join around, both sides keep the same vertices there, and the edge stays shared: NonManifoldEdge. False
    //when the budget runs out.
    bool CheckClosure(BSPWaterBodyMesh& mesh)
    {
        if (!m_Meter.SpendWork(s_ClosurePassesPerTriangle * BSPTriangleCorners * mesh.triangles.size()))
            return false;

        //Nothing encloses nothing.
        if (mesh.triangles.empty())
        {
            mesh.result = BSPWaterMeshResult::OpenEdge;
            return true;
        }

        std::vector<BSPWaterTriangleEdge> partners(mesh.triangles.size() * BSPTriangleCorners);
        std::uint64_t                     fins = 0;

        mesh.result = PairEdges(mesh, partners, fins);

        if (!m_Meter.SpendWork(fins))
            return false;

        if (mesh.result != BSPWaterMeshResult::Closed)
            return true;

        if (GetVolume(mesh) <= 0)
        {
            mesh.result = BSPWaterMeshResult::InwardFacing;
            return true;
        }

        if (!SplitFans(mesh, partners))
            return false;

        //Only an edge more than two shared can stay shared.
        if (fins == 0)
            return true;

        if (!m_Meter.SpendWork(BSPTriangleCorners * mesh.triangles.size()))
            return false;

        if (!AreEdgesSplit(mesh))
            mesh.result = BSPWaterMeshResult::NonManifoldEdge;

        return true;
    }

    const std::vector<BSPWaterBodyShell>&   m_Shells;
    const std::vector<BSPWaterBodySurface>& m_Surfaces;
    const std::vector<BSPTurbulentFace>&    m_TurbulentFaces;
    CWaterBudgetMeter                       m_Meter;

    //The turbulent faces' indices in m_TurbulentFaces by their indices into the BSP's faces.
    std::unordered_map<std::uint32_t, std::size_t> m_TurbulentIndices{};

    //The body being welded: its tolerance, the distance within which its vertices weld (BSPWaterWeldTolerances of the
    //tolerance), the welded vertices in each cell of the grid, and the welded vertices in order along each axis.
    double                                                                                 m_Tolerance{};
    double                                                                                 m_WeldDistance{};
    std::unordered_map<BSPWaterGridCell, std::vector<std::uint32_t>, BSPWaterGridCellHash> m_Grid{};
    std::vector<std::uint32_t>                                                             m_AxisOrders[s_Axes]{};

    //The planes of the edges of the body's top faces that cover its shell, made once each (MakeTopEdges), and whether
    //they cover a part of a Liquid face wider than the weld distance.
    std::vector<std::vector<BSPWaterPlane>> m_TopEdges{};
    std::vector<bool>                       m_TopEdgesMade{};
    bool                                    m_bLiquidCovered{};

    //The polygon whose edges take vertices (InsertEdgeVertices): the mark of its corners in m_CornerMarks.
    std::vector<std::uint32_t> m_CornerMarks{};
    std::uint32_t              m_PolygonMark{};

    std::vector<BSPWaterBodyMesh> m_Meshes{};
};

BSPWaterMeshes WeldWaterBodyMeshes(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPWaterBodySurface>& surfaces, const std::vector<BSPTurbulentFace>& turbulentFaces, const BSPWaterBudget& budget)
{
    BSPWaterMeshes result;

    CWaterMeshWelder welder(shells, surfaces, turbulentFaces, budget);
    result.bWithinBudget = welder.WeldMeshes();

    if (result.bWithinBudget)
        result.bodies = welder.TakeMeshes();

    result.work             = welder.GetWork();
    result.peakHeldVertices = welder.GetPeakHeldVertices();

    return result;
}
} // namespace GoldSrcAssetConverter
