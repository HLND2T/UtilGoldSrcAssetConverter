#include "BSPWaterPush.h"

#include "BSPWaterBudgetMeter.h"
#include "BSPWaterGeometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <utility>

namespace GoldSrcAssetConverter
{
//The model index of the world, whose tree holds the solid the shells are pushed into.
constexpr std::uint32_t s_WorldModel = 0;

//The axes of a vector or a 3 x 3 matrix, and the indices of X and Y among them.
constexpr std::size_t s_Axes  = 3;
constexpr std::size_t s_AxisX = 0;
constexpr std::size_t s_AxisY = 1;

//How far each moved triangle's hull reaches, in times its vertices' offsets: as deep again behind the moved triangle.
//The hull reaches the body's weld distance further, so the shells on either side of a wall twice the distance thick
//stay apart rather than meet in its middle.
constexpr double s_HullReach = 2.0;

//What each try divides the distance by for the next.
constexpr double s_DistanceDivisor = 2.0;

//The sine of the angle below which two unit normals are parallel: the faces of one plane, whose strip cannot continue
//the plane of the face that stays.
constexpr double s_ParallelSine = 1.0 / 1024.0;

//An eigenvalue of a constraints' normal matrix at or below this share of the largest is zero: its direction is free.
constexpr double s_FreeEigenShare = 1.0 / (1024.0 * 1024.0 * 1024.0);

//The sweeps of Jacobi rotations that diagonalize a symmetric 3 x 3 matrix: each sweep squares the off-diagonal error,
//so far fewer reach double precision.
constexpr int s_JacobiSweeps = 32;

//The bits of a vertex index in a directed edge's key.
constexpr std::uint32_t s_IndexBits = 32;

//The work of comparing two triangles' bounds in the crossing test's sweep.
constexpr std::uint64_t s_BoundsComparisonWork = 1;

//The work of checking that a mesh is closed, for each triangle: a pass over its corners pairing the edges, and one
//for its volume.
constexpr std::uint64_t s_ClosureWorkPerTriangle = BSPTriangleCorners + 1;

//The bits of a mask of a hull's points, one for each: a hull has at most a strip's eight points.
using BSPWaterPointMask = std::uint32_t;

//A symmetric 3 x 3 matrix, by rows.
using BSPWaterMatrix3 = std::array<std::array<double, s_Axes>, s_Axes>;

//A corner of a mesh's triangle: the triangle, and which of its three corners.
struct BSPWaterPushCorner
{
    std::uint32_t triangle{};
    std::uint32_t corner{};
};

//Where a run of Solid triangles around a vertex meets another triangle: the Solid triangle and the other at that
//edge, and the edge's other vertex.
struct BSPWaterRunEnd
{
    std::uint32_t moved{};
    std::uint32_t fixed{};
    std::uint32_t other{};
};

//A run of Solid triangles around a vertex, in order around it: their corners there, its ends where other triangles
//meet it (none when Solid triangles surround the vertex), and the vertex that moves for them, the vertex itself when
//they surround it, else a copy; a pinned run's vertex stays, the vertex itself.
struct BSPWaterPushRun
{
    std::uint32_t                   vertex{};
    std::uint32_t                   moved{};
    bool                            bPinned{};
    std::vector<BSPWaterPushCorner> corners{};
    std::vector<BSPWaterRunEnd>     ends{};
};

//A strip from an edge a, b of a moved triangle (an index into the mesh's triangles) to its moved copy a2, b2: the
//triangles a, b, b2 and a, b2, a2, but only the one with area where a pinned vertex stays.
struct BSPWaterPushStrip
{
    std::uint32_t triangle{};
    std::uint32_t a{};
    std::uint32_t b{};
    std::uint32_t b2{};
    std::uint32_t a2{};
};

//The plane of a shell face a hull starts from, in the model's coordinates: a piece of the hull's faces outside the
//solid within the weld distance of it may be the rounding of the map's faces.
struct BSPWaterShellPlane
{
    Vector3d point{};
    Vector3d normal{};
};

//A constraint on a moved vertex's offset x: Dot(normal, x) = target.
struct BSPWaterOffsetConstraint
{
    Vector3d normal{};
    double   target{};
};

//The least-norm solution of a symmetric system, and the directions its matrix leaves free.
struct BSPWaterLeastNorm
{
    Vector3d              solution{};
    std::vector<Vector3d> free{};
};

//A face of a convex hull: its polygon, counterclockwise seen from outside, and its outward unit normal.
struct BSPWaterHullFace
{
    std::vector<Vector3d> polygon{};
    Vector3d              outward{};
};

//A hull face's piece on its way down the world's tree: the polygon, in the world's coordinates, and the child it
//enters, a node when not negative, else a leaf.
struct BSPWaterPushPiece
{
    std::vector<Vector3d> polygon{};
    std::int32_t          child{};
};

//The axis-aligned bounds of a triangle.
struct BSPWaterTriangleBounds
{
    Vector3d mins{};
    Vector3d maxs{};
};

//The coordinate of a vector along an axis: s_AxisX for X, s_AxisY for Y, else Z.
static double GetAxisCoordinate(const Vector3d& vector, std::size_t axis)
{
    return axis == s_AxisX ? vector.x : (axis == s_AxisY ? vector.y : vector.z);
}

//The vector whose coordinate along the axis is value, the others zero.
static Vector3d MakeAxisVector(std::size_t axis, double value)
{
    return {axis == s_AxisX ? value : 0, axis == s_AxisY ? value : 0, axis > s_AxisY ? value : 0};
}

//The corner of a triangle after the one given, counterclockwise.
static std::uint32_t GetNextCorner(std::uint32_t corner)
{
    return (corner + 1) % BSPTriangleCorners;
}

//The corner of a triangle before the one given, counterclockwise.
static std::uint32_t GetPreviousCorner(std::uint32_t corner)
{
    return (corner + BSPTriangleCorners - 1) % BSPTriangleCorners;
}

//The eigenvalues and unit eigenvectors, vectors[i] for values[i], of a symmetric 3 x 3 matrix, by Jacobi rotations.
static void DiagonalizeSymmetric(BSPWaterMatrix3 matrix, std::array<double, s_Axes>& values, std::array<Vector3d, s_Axes>& vectors)
{
    BSPWaterMatrix3 basis{};

    for (std::size_t i = 0; i < s_Axes; ++i)
        basis[i][i] = 1;

    for (int sweep = 0; sweep < s_JacobiSweeps; ++sweep)
    {
        for (std::size_t p = 0; p + 1 < s_Axes; ++p)
        {
            for (std::size_t q = p + 1; q < s_Axes; ++q)
            {
                if (matrix[p][q] == 0)
                    continue;

                //The rotation in the p-q plane that zeroes matrix[p][q], its tangent the smaller root: theta is the
                //cotangent of twice its angle.
                constexpr double s_DoubleAngle = 2.0;

                const double theta   = (matrix[q][q] - matrix[p][p]) / (s_DoubleAngle * matrix[p][q]);
                const double tangent = (theta >= 0 ? 1.0 : -1.0) / (std::fabs(theta) + std::sqrt(theta * theta + 1));
                const double cosine  = 1 / std::sqrt(tangent * tangent + 1);
                const double sine    = tangent * cosine;

                for (std::size_t k = 0; k < s_Axes; ++k)
                {
                    const double kp = matrix[k][p];
                    const double kq = matrix[k][q];
                    matrix[k][p]    = cosine * kp - sine * kq;
                    matrix[k][q]    = sine * kp + cosine * kq;
                }

                for (std::size_t k = 0; k < s_Axes; ++k)
                {
                    const double pk = matrix[p][k];
                    const double qk = matrix[q][k];
                    matrix[p][k]    = cosine * pk - sine * qk;
                    matrix[q][k]    = sine * pk + cosine * qk;
                }

                for (std::size_t k = 0; k < s_Axes; ++k)
                {
                    const double kp = basis[k][p];
                    const double kq = basis[k][q];
                    basis[k][p]     = cosine * kp - sine * kq;
                    basis[k][q]     = sine * kp + cosine * kq;
                }
            }
        }
    }

    for (std::size_t i = 0; i < s_Axes; ++i)
    {
        values[i]  = matrix[i][i];
        vectors[i] = {basis[0][i], basis[1][i], basis[2][i]};
    }
}

//The least-norm solution x of matrix x = rhs for a symmetric positive semi-definite matrix, its eigenvalues at or below
//s_FreeEigenShare of the largest taken as zero, and their eigenvectors, the directions it leaves free.
static BSPWaterLeastNorm SolveLeastNorm(const BSPWaterMatrix3& matrix, const Vector3d& rhs)
{
    std::array<double, s_Axes>   values{};
    std::array<Vector3d, s_Axes> vectors{};
    DiagonalizeSymmetric(matrix, values, vectors);

    const double largest = std::max({values[0], values[1], values[2]});

    BSPWaterLeastNorm result;

    for (std::size_t i = 0; i < s_Axes; ++i)
    {
        if (!(largest > 0) || values[i] <= largest * s_FreeEigenShare)
        {
            result.free.push_back(vectors[i]);
            continue;
        }

        result.solution = result.solution + vectors[i] * (Dot(vectors[i], rhs) / values[i]);
    }

    return result;
}

//Adds the constraint's row to the normal equations of a least-squares system.
static void AddNormalRow(const Vector3d& row, double target, BSPWaterMatrix3& matrix, Vector3d& rhs)
{
    for (std::size_t i = 0; i < s_Axes; ++i)
    {
        for (std::size_t j = 0; j < s_Axes; ++j)
            matrix[i][j] += GetAxisCoordinate(row, i) * GetAxisCoordinate(row, j);
    }

    rhs = rhs + row * target;
}

//The offset of a moved vertex: the least-norm solution of the planes' constraints, then, within the directions they
//leave free, the least-norm least-squares solution of the strips'.
static Vector3d SolveOffset(const std::vector<BSPWaterOffsetConstraint>& planes, const std::vector<BSPWaterOffsetConstraint>& strips)
{
    BSPWaterMatrix3 matrix{};
    Vector3d        rhs{};

    for (const auto& plane : planes)
        AddNormalRow(plane.normal, plane.target, matrix, rhs);

    const auto first = SolveLeastNorm(matrix, rhs);

    if (first.free.empty() || strips.empty())
        return first.solution;

    //The strips' rows, in the free directions' coordinates, padded to three.
    BSPWaterMatrix3 freeMatrix{};
    Vector3d        freeRhs{};

    for (const auto& strip : strips)
    {
        Vector3d row{};

        for (std::size_t i = 0; i < first.free.size(); ++i)
        {
            row = row + MakeAxisVector(i, Dot(strip.normal, first.free[i]));
        }

        AddNormalRow(row, strip.target - Dot(strip.normal, first.solution), freeMatrix, freeRhs);
    }

    const auto second = SolveLeastNorm(freeMatrix, freeRhs).solution;
    auto       offset = first.solution;

    for (std::size_t i = 0; i < first.free.size(); ++i)
        offset = offset + first.free[i] * GetAxisCoordinate(second, i);

    return offset;
}

//The faces of the convex hull of the points, at most sizeof(BSPWaterPointMask) * 8 of them, each with the points
//within BSPWaterLengthEpsilon of its plane. Empty when the points do not span a volume. work counts each three points
//tried and the points measured against their plane.
static std::vector<BSPWaterHullFace> MakeConvexHull(const std::vector<Vector3d>& points, std::uint64_t& work)
{
    std::vector<BSPWaterHullFace>  faces;
    std::vector<BSPWaterPointMask> masks;

    for (std::size_t i = 0; i < points.size(); ++i)
    {
        for (std::size_t j = i + 1; j < points.size(); ++j)
        {
            for (std::size_t k = j + 1; k < points.size(); ++k)
            {
                work += points.size();

                const auto normal = MakeUnitVector(Cross(points[j] - points[i], points[k] - points[i]));

                if (Dot(normal, normal) == 0)
                    continue;

                bool              bBelow = true;
                bool              bAbove = true;
                BSPWaterPointMask mask   = 0;

                for (std::size_t m = 0; m < points.size(); ++m)
                {
                    const double distance = Dot(points[m] - points[i], normal);
                    bBelow                = bBelow && distance <= BSPWaterLengthEpsilon;
                    bAbove                = bAbove && distance >= -BSPWaterLengthEpsilon;

                    if (std::fabs(distance) <= BSPWaterLengthEpsilon)
                        mask |= BSPWaterPointMask{1} << m;
                }

                //Every point on the plane: no volume.
                if (bBelow && bAbove)
                    return {};

                const bool bSeen = std::find(masks.begin(), masks.end(), mask) != masks.end();

                if ((!bBelow && !bAbove) || bSeen)
                    continue;

                masks.push_back(mask);

                BSPWaterHullFace face;
                face.outward = bBelow ? normal : normal * -1.0;

                for (std::size_t m = 0; m < points.size(); ++m)
                {
                    if ((mask >> m) & 1)
                        face.polygon.push_back(points[m]);
                }

                faces.push_back(std::move(face));
            }
        }
    }

    //Wind each face counterclockwise seen from outside: by angle around its center, in a basis whose cross product
    //is the outward normal.
    for (auto& face : faces)
    {
        Vector3d center{};

        for (const auto& point : face.polygon)
            center = center + point;

        center           = center * (1.0 / static_cast<double>(face.polygon.size()));
        const auto u     = MakePerpendicularUnit(face.outward);
        const auto v     = Cross(face.outward, u);
        const auto angle = [&](const Vector3d& point) {
            return std::atan2(Dot(point - center, v), Dot(point - center, u));
        };

        std::sort(face.polygon.begin(), face.polygon.end(), [&](const Vector3d& a, const Vector3d& b) {
            return angle(a) < angle(b);
        });
    }

    return faces;
}

//The key of the directed edge from a to b.
static std::uint64_t MakeDirectedEdgeKey(std::uint32_t a, std::uint32_t b)
{
    return (static_cast<std::uint64_t>(a) << s_IndexBits) | b;
}

//The corners of a triangle of a mesh.
static std::array<Vector3d, BSPTriangleCorners> GetTriangleCorners(const BSPWaterBodyMesh& mesh, const BSPWaterMeshTriangle& triangle)
{
    return {mesh.vertices[triangle.vertices[0]], mesh.vertices[triangle.vertices[1]], mesh.vertices[triangle.vertices[2]]};
}

//Pushes the meshes of one model's bodies within a budget, as PushWaterBodyMeshes describes.
class CWaterMeshPusher
{
public:
    //A pusher of the bodies of the model placement places, whose meshes WeldWaterBodyMeshes welded from shells,
    //surfaces and turbulentFaces, into the solid of the world's tree in hull, within budget.
    CWaterMeshPusher(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPWaterBodySurface>& surfaces, const std::vector<BSPTurbulentFace>& turbulentFaces, const BSPPointHull& hull, const BSPWaterPlacement& placement, const BSPWaterBudget& budget) :
        m_Shells(shells), m_Surfaces(surfaces), m_Hull(hull), m_Placement(placement), m_Meter(budget)
    {
        m_Planes.reserve(hull.planes.size());

        for (const auto& plane : hull.planes)
            m_Planes.push_back(MakeWaterPlane(plane));

        for (const auto& face : turbulentFaces)
            m_TurbulentNormals[face.face] = face.normal;
    }

    //Pushes each closed mesh. False when the work or the vertices held exceed the budget.
    bool PushMeshes(std::vector<BSPWaterBodyMesh>& meshes)
    {
        for (std::size_t body = 0; body < meshes.size(); ++body)
        {
            if (meshes[body].result != BSPWaterMeshResult::Closed)
                continue;

            if (!PushMesh(body, meshes[body]))
                return false;
        }

        return true;
    }

    //The work the pushing has spent so far.
    std::uint64_t GetWork() const
    {
        return m_Meter.GetWork();
    }

    //The most vertices the pushing has held at once so far.
    std::size_t GetPeakHeldVertices() const
    {
        return m_Meter.GetPeakHeldVertices();
    }

private:
    //The outward unit normal of a triangle of the body's mesh: its turbulent face's, or its shell face's.
    Vector3d GetTriangleNormal(std::size_t body, const BSPWaterMeshTriangle& triangle) const
    {
        const bool bTurbulent = triangle.kind == BSPWaterFaceKind::Air && !m_Surfaces[body].bInvisible;

        if (bTurbulent)
            return MakeUnitVector(m_TurbulentNormals.at(triangle.source));

        return MakeUnitVector(m_Shells[body].faces[triangle.source].outward);
    }

    //Pushes one closed mesh, as PushWaterBodyMeshes describes. False when the budget runs out.
    bool PushMesh(std::size_t body, BSPWaterBodyMesh& mesh)
    {
        const bool bHasSolidTriangle = std::any_of(mesh.triangles.begin(), mesh.triangles.end(), [](const BSPWaterMeshTriangle& triangle) {
            return triangle.kind == BSPWaterFaceKind::Solid;
        });

        if (!bHasSolidTriangle)
            return true;

        if (m_Hull.headNodes.empty() || m_Hull.headNodes[s_WorldModel] < 0)
        {
            mesh.result = BSPWaterMeshResult::Exposed;
            return true;
        }

        m_Normals.clear();

        for (const auto& triangle : mesh.triangles)
            m_Normals.push_back(GetTriangleNormal(body, triangle));

        m_WeldDistance = BSPWaterWeldTolerances * GetWaterTolerance(GetPolygonMagnitude(mesh.vertices));

        if (!PairDirectedEdges(mesh) || !FindRuns(mesh) || !CountPushedMesh(mesh))
            return false;

        for (double distance = BSPWaterPushDistance; distance >= BSPWaterMinPushDistance; distance /= s_DistanceDivisor)
        {
            for (const bool bSloped : {false, true})
            {
                //Sloping changes only the strips from the top.
                if (bSloped && !m_bHasWaterline)
                    break;

                BSPWaterBodyMesh pushed;
                bool             bPassed = false;

                if (!TryPush(mesh, distance, bSloped, pushed, bPassed))
                    return false;

                if (bPassed)
                {
                    pushed.result           = BSPWaterMeshResult::Closed;
                    pushed.pushDistance     = distance;
                    pushed.bSlopedWaterline = bSloped;
                    mesh                    = std::move(pushed);
                    return true;
                }
            }
        }

        mesh.result = BSPWaterMeshResult::Exposed;

        return true;
    }

    //Pairs each directed edge of the mesh with its triangle and corner. False when the budget runs out.
    bool PairDirectedEdges(const BSPWaterBodyMesh& mesh)
    {
        //One for each corner.
        if (!m_Meter.SpendWork(BSPTriangleCorners * mesh.triangles.size()))
            return false;

        m_Edges.clear();

        for (std::uint32_t triangle = 0; triangle < mesh.triangles.size(); ++triangle)
        {
            const auto& vertices = mesh.triangles[triangle].vertices;

            for (std::uint32_t corner = 0; corner < BSPTriangleCorners; ++corner)
                m_Edges[MakeDirectedEdgeKey(vertices[corner], vertices[GetNextCorner(corner)])] = {triangle, corner};
        }

        return true;
    }

    //Finds the runs of Solid triangles around each vertex, walking each vertex's fan across the paired edges into it,
    //numbers the copies the runs need after the mesh's vertices, and whether any run has strips from the top. False
    //when the budget runs out.
    bool FindRuns(const BSPWaterBodyMesh& mesh)
    {
        //One for each corner walking the fans.
        if (!m_Meter.SpendWork(BSPTriangleCorners * mesh.triangles.size()))
            return false;

        std::vector<std::vector<BSPWaterPushCorner>> fans(mesh.vertices.size());

        for (std::uint32_t triangle = 0; triangle < mesh.triangles.size(); ++triangle)
        {
            for (std::uint32_t corner = 0; corner < BSPTriangleCorners; ++corner)
            {
                const auto vertex = mesh.triangles[triangle].vertices[corner];

                if (fans[vertex].empty())
                    fans[vertex] = WalkFan(mesh, {triangle, corner});
            }
        }

        m_Runs.clear();
        auto copies = static_cast<std::uint32_t>(mesh.vertices.size());

        for (std::uint32_t vertex = 0; vertex < fans.size(); ++vertex)
            AddVertexRuns(mesh, vertex, fans[vertex], copies);

        m_PushedVertices = copies;
        m_bHasWaterline  = std::any_of(m_Runs.begin(), m_Runs.end(), [](const BSPWaterPushRun& run) {
            return !run.bPinned && !run.ends.empty();
        });

        return true;
    }

    //The corners around a vertex, from the corner given, each next one across the edge from the vertex out of the
    //last. The mesh is closed: every directed edge has one running back.
    std::vector<BSPWaterPushCorner> WalkFan(const BSPWaterBodyMesh& mesh, BSPWaterPushCorner start) const
    {
        std::vector<BSPWaterPushCorner> fan;
        auto                            at = start;

        do
        {
            fan.push_back(at);

            const auto& vertices = mesh.triangles[at.triangle].vertices;
            const auto  across   = m_Edges.at(MakeDirectedEdgeKey(vertices[GetNextCorner(at.corner)], vertices[at.corner]));
            at                   = {across.triangle, GetNextCorner(across.corner)};
        } while (at.triangle != start.triangle || at.corner != start.corner);

        return fan;
    }

    //Adds the runs of Solid triangles in a vertex's fan: one moving the vertex itself when they surround it, else one
    //for each run between other triangles, moving a copy numbered from copies on unless it is pinned.
    void AddVertexRuns(const BSPWaterBodyMesh& mesh, std::uint32_t vertex, const std::vector<BSPWaterPushCorner>& fan, std::uint32_t& copies)
    {
        const auto isSolid = [&](const BSPWaterPushCorner& corner) {
            return mesh.triangles[corner.triangle].kind == BSPWaterFaceKind::Solid;
        };

        const auto firstFixed = std::find_if_not(fan.begin(), fan.end(), isSolid);

        if (firstFixed == fan.end())
        {
            m_Runs.push_back({vertex, vertex, false, fan, {}});
            return;
        }

        //From the first fixed corner on, each run ends where a fixed corner follows it.
        const auto      start = static_cast<std::size_t>(firstFixed - fan.begin());
        BSPWaterPushRun run;

        for (std::size_t step = 1; step <= fan.size(); ++step)
        {
            const auto& previous = fan[(start + step - 1) % fan.size()];
            const auto& corner   = fan[(start + step) % fan.size()];
            const auto& vertices = mesh.triangles[corner.triangle].vertices;

            if (isSolid(corner))
            {
                //The edge into the run from the fixed triangle before it.
                if (run.corners.empty())
                {
                    run = {vertex, vertex, false, {}, {}};
                    run.ends.push_back({corner.triangle, previous.triangle, vertices[GetPreviousCorner(corner.corner)]});
                }

                run.corners.push_back(corner);
                continue;
            }

            if (run.corners.empty())
                continue;

            //The edge out of the run to this fixed triangle.
            const auto& last         = run.corners.back();
            const auto& lastVertices = mesh.triangles[last.triangle].vertices;
            run.ends.push_back({last.triangle, corner.triangle, lastVertices[GetNextCorner(last.corner)]});
            run.bPinned = std::any_of(run.ends.begin(), run.ends.end(), [&](const BSPWaterRunEnd& end) {
                return IsPinningEnd(mesh, end);
            });

            if (!run.bPinned)
                run.moved = copies++;

            m_Runs.push_back(std::move(run));
            run = {};
        }
    }

    //Whether a run's end pins its vertex: the triangle that stays is not Air, or lies in the moved triangle's plane. A
    //strip there would lie in another liquid, which the world's tree does not tell from air, or in the sky, or could
    //not continue the plane of the triangle that stays, and would stand against what lies beyond it.
    bool IsPinningEnd(const BSPWaterBodyMesh& mesh, const BSPWaterRunEnd& end) const
    {
        const bool bParallel = Length(Cross(m_Normals[end.moved], m_Normals[end.fixed])) <= s_ParallelSine;

        return mesh.triangles[end.fixed].kind != BSPWaterFaceKind::Air || bParallel;
    }

    //Counts the vertices and triangles' corners every pushed mesh has, which neither the distance nor the strips' slope
    //changes, as the vertices a try holds: the mesh's and the runs' copies, and a strip triangle for each moved end of
    //each edge between a Solid and an Air triangle. False when the budget runs out.
    bool CountPushedMesh(const BSPWaterBodyMesh& mesh)
    {
        //One for each corner.
        if (!m_Meter.SpendWork(BSPTriangleCorners * mesh.triangles.size()))
            return false;

        std::vector<bool> movedCorners(BSPTriangleCorners * mesh.triangles.size());

        for (const auto& run : m_Runs)
        {
            for (const auto& corner : run.corners)
                movedCorners[BSPTriangleCorners * corner.triangle + corner.corner] = !run.bPinned;
        }

        std::size_t triangles = mesh.triangles.size();

        for (std::uint32_t triangle = 0; triangle < mesh.triangles.size(); ++triangle)
        {
            if (mesh.triangles[triangle].kind != BSPWaterFaceKind::Solid)
                continue;

            for (std::uint32_t corner = 0; corner < BSPTriangleCorners; ++corner)
            {
                const auto& vertices = mesh.triangles[triangle].vertices;
                const auto  across   = m_Edges.at(MakeDirectedEdgeKey(vertices[GetNextCorner(corner)], vertices[corner]));

                if (mesh.triangles[across.triangle].kind == BSPWaterFaceKind::Solid)
                    continue;

                triangles += movedCorners[BSPTriangleCorners * triangle + corner] ? 1 : 0;
                triangles += movedCorners[BSPTriangleCorners * triangle + GetNextCorner(corner)] ? 1 : 0;
            }
        }

        m_HeldVertices = m_PushedVertices + BSPTriangleCorners * triangles;

        return true;
    }

    //The constraint keeping a moved vertex in the plane of the strip from a run's end, which does not pin it: the plane
    //through the edge that continues the Air triangle's; when bSloped, the plane through the edge that leaves the Air
    //triangle's plane at 45 degrees into the solid, away from its normal (down from the top).
    BSPWaterOffsetConstraint MakeStripConstraint(const BSPWaterBodyMesh& mesh, const BSPWaterPushRun& run, const BSPWaterRunEnd& end, bool bSloped) const
    {
        const auto edge  = MakeUnitVector(mesh.vertices[end.other] - mesh.vertices[run.vertex]);
        const auto moved = m_Normals[end.moved];
        const auto fixed = m_Normals[end.fixed];

        if (!bSloped)
            return {fixed, 0};

        //The strip's direction away from the edge in its plane, into the solid, turned 45 degrees away from the Air
        //triangle's normal.
        auto inward = MakeUnitVector(Cross(fixed, edge));

        if (Dot(inward, moved) < 0)
            inward = inward * -1.0;

        const auto sloped = MakeUnitVector(inward - fixed);

        return {MakeUnitVector(Cross(edge, sloped)), 0};
    }

    //The offset of a run's moved vertex: distance along each distinct plane of its triangles, kept in its strips'
    //planes. One work for each constraint.
    Vector3d GetRunOffset(const BSPWaterBodyMesh& mesh, const BSPWaterPushRun& run, double distance, bool bSloped, std::uint64_t& work) const
    {
        std::vector<BSPWaterOffsetConstraint> planes;

        for (const auto& corner : run.corners)
        {
            const auto normal = m_Normals[corner.triangle];
            const bool bSeen  = std::any_of(planes.begin(), planes.end(), [&](const BSPWaterOffsetConstraint& plane) {
                return Length(Cross(plane.normal, normal)) <= s_ParallelSine && Dot(plane.normal, normal) > 0;
            });

            if (!bSeen)
                planes.push_back({normal, distance});
        }

        std::vector<BSPWaterOffsetConstraint> strips;

        for (const auto& end : run.ends)
            strips.push_back(MakeStripConstraint(mesh, run, end, bSloped));

        work += planes.size() + strips.size();

        return SolveOffset(planes, strips);
    }

    //Builds the mesh pushed by distance with the strips bSloped gives, holding its vertices and corners first, and
    //checks it, as PushWaterBodyMeshes describes: bPassed whether every check passed. False when the budget runs out.
    bool TryPush(const BSPWaterBodyMesh& mesh, double distance, bool bSloped, BSPWaterBodyMesh& pushed, bool& bPassed)
    {
        bPassed = false;

        if (!m_Meter.HoldVertices(m_HeldVertices))
            return false;

        std::uint64_t solved = 0;
        pushed.vertices      = mesh.vertices;
        pushed.triangles     = mesh.triangles;
        pushed.vertices.resize(m_PushedVertices);
        m_Offsets.assign(m_PushedVertices, {});

        for (const auto& run : m_Runs)
        {
            if (run.bPinned)
                continue;

            const auto offset = GetRunOffset(mesh, run, distance, bSloped, solved);

            if (!std::isfinite(offset.x) || !std::isfinite(offset.y) || !std::isfinite(offset.z))
            {
                m_Meter.ReleaseVertices(m_HeldVertices);
                return m_Meter.SpendWork(solved);
            }

            pushed.vertices[run.moved] = mesh.vertices[run.vertex] + offset;
            m_Offsets[run.moved]       = offset;

            for (const auto& corner : run.corners)
                pushed.triangles[corner.triangle].vertices[corner.corner] = run.moved;
        }

        const std::size_t moved = pushed.triangles.size();
        AddStrips(mesh, pushed);

        if (!m_Meter.SpendWork(solved + BSPTriangleCorners * pushed.triangles.size()))
            return false;

        if (!CheckPushed(mesh, pushed, moved, distance, bPassed))
            return false;

        m_Meter.ReleaseVertices(m_HeldVertices);

        return true;
    }

    //Adds the strip along each edge of a moved triangle whose triangle across stays, from the edge to its moved copy:
    //a, b on the edge as the moved triangle ran it, a2, b2 their moved copies, the strip runs a, b, b2, a2, so its
    //edges run back along both. A pinned vertex is its own copy: the strip is the one triangle with area, or none.
    void AddStrips(const BSPWaterBodyMesh& mesh, BSPWaterBodyMesh& pushed)
    {
        const std::size_t triangles = mesh.triangles.size();
        m_Strips.clear();

        for (std::uint32_t triangle = 0; triangle < triangles; ++triangle)
        {
            const auto& original = mesh.triangles[triangle];

            if (original.kind != BSPWaterFaceKind::Solid)
                continue;

            for (std::uint32_t corner = 0; corner < BSPTriangleCorners; ++corner)
            {
                const auto a      = original.vertices[corner];
                const auto b      = original.vertices[GetNextCorner(corner)];
                const auto across = m_Edges.at(MakeDirectedEdgeKey(b, a));

                if (mesh.triangles[across.triangle].kind == BSPWaterFaceKind::Solid)
                    continue;

                const auto a2 = pushed.triangles[triangle].vertices[corner];
                const auto b2 = pushed.triangles[triangle].vertices[GetNextCorner(corner)];

                if (a2 == a && b2 == b)
                    continue;

                m_Strips.push_back({triangle, a, b, b2, a2});

                if (b2 != b)
                    pushed.triangles.push_back({{a, b, b2}, original.kind, original.source});

                if (a2 != a)
                    pushed.triangles.push_back({{a, b2, a2}, original.kind, original.source});
            }
        }
    }

    //Checks the pushed mesh: its first moved triangles are the original mesh's, the rest strips. bPassed whether every
    //check passed. False when the budget runs out.
    bool CheckPushed(const BSPWaterBodyMesh& mesh, const BSPWaterBodyMesh& pushed, std::size_t moved, double distance, bool& bPassed)
    {
        bPassed = false;

        if (!HaveAreaAndFacing(mesh, pushed, moved))
            return true;

        bool bInSolid = false;

        if (!AreHullsInSolid(mesh, pushed, moved, bInSolid))
            return false;

        if (!bInSolid)
            return true;

        bool bSolidBeyond = false;

        if (!IsSolidBeyondStrips(mesh, pushed, distance, bSolidBeyond))
            return false;

        if (!bSolidBeyond)
            return true;

        bool bClosed = false;

        if (!IsClosedWithPositiveVolume(pushed, bClosed))
            return false;

        if (!bClosed)
            return true;

        bool bCrossing = true;

        if (!HasCrossingTriangles(pushed, moved, bCrossing))
            return false;

        bPassed = !bCrossing;

        return true;
    }

    //Whether each moved triangle still faces its way and has area, as each strip triangle has area.
    bool HaveAreaAndFacing(const BSPWaterBodyMesh& mesh, const BSPWaterBodyMesh& pushed, std::size_t moved) const
    {
        for (std::size_t i = 0; i < pushed.triangles.size(); ++i)
        {
            const auto& triangle = pushed.triangles[i];
            const bool  bMoved   = i < moved && mesh.triangles[i].kind == BSPWaterFaceKind::Solid;

            if (i < moved && !bMoved)
                continue;

            const auto                  corners = GetTriangleCorners(pushed, triangle);
            const std::vector<Vector3d> polygon{corners[0], corners[1], corners[2]};

            if (!HasPolygonArea(polygon))
                return false;

            if (bMoved && Dot(PolygonWinding(polygon), m_Normals[i]) <= 0)
                return false;
        }

        return true;
    }

    //Whether the convex hull of each moved triangle and its moved vertices offset s_HullReach times as far, and the
    //weld distance further, lies in the solid, but for its face on the triangle. False when the budget runs out.
    bool AreHullsInSolid(const BSPWaterBodyMesh& mesh, const BSPWaterBodyMesh& pushed, std::size_t moved, bool& bInSolid)
    {
        bInSolid = false;

        for (std::size_t i = 0; i < moved; ++i)
        {
            if (mesh.triangles[i].kind != BSPWaterFaceKind::Solid)
                continue;

            std::vector<Vector3d> points;

            for (std::uint32_t corner = 0; corner < BSPTriangleCorners; ++corner)
            {
                const auto& start = mesh.vertices[mesh.triangles[i].vertices[corner]];
                points.push_back(start);

                const auto& offset = m_Offsets[pushed.triangles[i].vertices[corner]];

                if (offset.x != 0 || offset.y != 0 || offset.z != 0)
                    points.push_back(start + offset * s_HullReach + MakeUnitVector(offset) * m_WeldDistance);
            }

            //Every vertex pinned: the triangle stays.
            if (points.size() == BSPTriangleCorners)
                continue;

            //The hull's face through the original triangle's corners is the shell's face, against the solid as the
            //shell found it, though its corners may stray from the BSP plane's by a rounding.
            const auto isShellFace = [&](const BSPWaterHullFace& face) {
                return std::all_of(mesh.triangles[i].vertices.begin(), mesh.triangles[i].vertices.end(), [&](std::uint32_t vertex) {
                    const auto& corner = mesh.vertices[vertex];

                    return std::any_of(face.polygon.begin(), face.polygon.end(), [&](const Vector3d& point) {
                        return point.x == corner.x && point.y == corner.y && point.z == corner.z;
                    });
                });
            };

            const BSPWaterShellPlane shellPlane{mesh.vertices[mesh.triangles[i].vertices[0]], m_Normals[i]};
            bool                     bHullInSolid = false;

            if (!IsHullInSolid(points, isShellFace, shellPlane, bHullInSolid))
                return false;

            if (!bHullInSolid)
                return true;
        }

        bInSolid = true;

        return true;
    }

    //Whether the solid reaches beyond each strip, on the side it faces, by distance at its moved edge, narrowing to
    //nothing at the edge that stays, where the water meets what it lies against: the hull of the strip and its moved
    //edge moved by distance along the strip's outward normal lies in the solid. A strip level with the ground beyond a
    //pool's waterline lies on the ground, and fails. False when the budget runs out.
    bool IsSolidBeyondStrips(const BSPWaterBodyMesh& mesh, const BSPWaterBodyMesh& pushed, double distance, bool& bSolidBeyond)
    {
        bSolidBeyond = false;

        for (const auto& strip : m_Strips)
        {
            //a, b on the edge that stays, b2, a2 on the moved edge, one of them a pinned vertex's own.
            const auto& a  = pushed.vertices[strip.a];
            const auto& b  = pushed.vertices[strip.b];
            const auto& b2 = pushed.vertices[strip.b2];
            const auto& a2 = pushed.vertices[strip.a2];

            const auto outward = MakeUnitVector(PolygonWinding({a, b, b2, a2}));

            if (Dot(outward, outward) == 0)
                return true;

            const auto            reach = outward * distance;
            std::vector<Vector3d> points{a, b};

            if (strip.b2 != strip.b)
                points.insert(points.end(), {b2, b2 + reach});

            if (strip.a2 != strip.a)
                points.insert(points.end(), {a2, a2 + reach});

            const BSPWaterShellPlane shellPlane{mesh.vertices[strip.a], m_Normals[strip.triangle]};
            bool                     bHullInSolid = false;

            if (!IsHullInSolid(points, nullptr, shellPlane, bHullInSolid))
                return false;

            if (!bHullInSolid)
                return true;
        }

        bSolidBeyond = true;

        return true;
    }

    //Whether the convex hull of the points, which starts from the shell face on shellPlane, lies in the solid, as
    //PushWaterBodyMeshes checks it, but for the faces isSkipped picks, when given. False when the budget runs out.
    bool IsHullInSolid(const std::vector<Vector3d>& points, const std::function<bool(const BSPWaterHullFace&)>& isSkipped, const BSPWaterShellPlane& shellPlane, bool& bInSolid)
    {
        bInSolid = false;

        std::uint64_t built = 0;
        const auto    faces = MakeConvexHull(points, built);

        if (!m_Meter.SpendWork(built))
            return false;

        if (faces.empty())
            return true;

        for (const auto& face : faces)
        {
            if (isSkipped && isSkipped(face))
                continue;

            bool bFaceInSolid = false;

            if (!IsFaceInSolid(face, shellPlane, bFaceInSolid))
                return false;

            if (!bFaceInSolid)
                return true;
        }

        bInSolid = true;

        return true;
    }

    //Holds a piece and pushes it on the stack, or drops it when it has too few vertices for area. False when the budget
    //runs out.
    bool PushPiece(std::vector<BSPWaterPushPiece>& stack, BSPWaterPushPiece piece)
    {
        if (piece.polygon.size() < BSPMinPolygonVertices)
            return true;

        if (!m_Meter.HoldVertices(piece.polygon.size()))
            return false;

        stack.push_back(std::move(piece));

        return true;
    }

    //Lets go of the pieces left on the stack.
    void ReleaseStack(std::vector<BSPWaterPushPiece>& stack)
    {
        for (const auto& piece : stack)
            m_Meter.ReleaseVertices(piece.polygon.size());

        stack.clear();
    }

    //Whether a piece outside the solid may be the rounding of the map's faces: no wider than the body's weld distance,
    //and every vertex within it of the shell face's plane the hull starts from, offset into the world's coordinates.
    //The top's vertices, from the turbulent faces, stray from the shell's planes by up to the weld distance, and leave
    //slivers along its edges in the water.
    bool IsRoundingPiece(const std::vector<Vector3d>& polygon, const BSPWaterShellPlane& shellPlane) const
    {
        if (IsPolygonWiderThan(polygon, m_WeldDistance))
            return false;

        const auto point = shellPlane.point + m_Placement.origin;

        return std::all_of(polygon.begin(), polygon.end(), [&](const Vector3d& vertex) {
            return std::fabs(Dot(vertex - point, shellPlane.normal)) <= m_WeldDistance;
        });
    }

    //Whether every piece with area of the hull's face, offset into the world's coordinates, reaches a solid leaf of the
    //world's tree, or is a rounding piece (IsRoundingPiece) near shellPlane; a piece on a node's plane goes to the side
    //the hull's inside is. False when the budget runs out.
    bool IsFaceInSolid(const BSPWaterHullFace& face, const BSPWaterShellPlane& shellPlane, bool& bInSolid)
    {
        bInSolid = false;

        std::vector<Vector3d> polygon;

        for (const auto& point : face.polygon)
            polygon.push_back(point + m_Placement.origin);

        std::vector<BSPWaterPushPiece> stack;

        if (!PushPiece(stack, {std::move(polygon), m_Hull.headNodes[s_WorldModel]}))
            return false;

        while (!stack.empty())
        {
            auto piece = std::move(stack.back());
            stack.pop_back();
            m_Meter.ReleaseVertices(piece.polygon.size());

            //Measuring its area, or testing it against the node's plane.
            if (!m_Meter.SpendWork(piece.polygon.size()))
                return false;

            if (piece.child < 0)
            {
                const auto contents = m_Hull.leafContents[static_cast<std::size_t>(GetBSPChildLeaf(piece.child))];
                const bool bOutside = ClassifyPlacedContents(contents) != BSPWaterFaceKind::Solid;

                if (bOutside && HasPolygonArea(piece.polygon) && !IsRoundingPiece(piece.polygon, shellPlane))
                {
                    ReleaseStack(stack);
                    return true;
                }

                continue;
            }

            const auto& node  = m_Hull.nodes[static_cast<std::size_t>(piece.child)];
            const auto& plane = m_Planes[node.plane];

            if (IsPolygonOnPlane(piece.polygon, plane))
            {
                const auto side = Dot(plane.normal, face.outward) <= 0 ? BSPFrontChild : BSPBackChild;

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

        bInSolid = true;

        return true;
    }

    //Whether every edge of the pushed mesh pairs with one running back and the triangles enclose a positive volume,
    //measured from the first vertex. False when the budget runs out.
    bool IsClosedWithPositiveVolume(const BSPWaterBodyMesh& pushed, bool& bClosed)
    {
        if (!m_Meter.SpendWork(s_ClosureWorkPerTriangle * pushed.triangles.size()))
            return false;

        bClosed = false;

        std::unordered_map<std::uint64_t, std::uint32_t> uses;

        for (const auto& triangle : pushed.triangles)
        {
            for (std::uint32_t corner = 0; corner < BSPTriangleCorners; ++corner)
            {
                const auto key = MakeDirectedEdgeKey(triangle.vertices[corner], triangle.vertices[GetNextCorner(corner)]);

                if (++uses[key] > 1)
                    return true;
            }
        }

        for (const auto& [key, count] : uses)
        {
            const auto back = MakeDirectedEdgeKey(static_cast<std::uint32_t>(key), static_cast<std::uint32_t>(key >> s_IndexBits));

            if (uses.find(back) == uses.end())
                return true;
        }

        double      volume = 0;
        const auto& origin = pushed.vertices.front();

        for (const auto& triangle : pushed.triangles)
        {
            const auto corners = GetTriangleCorners(pushed, triangle);
            volume += Dot(corners[0] - origin, Cross(corners[1] - origin, corners[2] - origin));
        }

        bClosed = volume > 0;

        return true;
    }

    //Whether two triangles of the pushed mesh cross (DoTrianglesCross), one of them moved or a strip: its first moved
    //triangles are the original mesh's, those after strips. Triangles that share an edge, or only touch at a vertex
    //they share, do not cross; two that share a vertex may still cross along a segment from it. The triangles are swept
    //along X by their bounds. False when the budget runs out.
    bool HasCrossingTriangles(const BSPWaterBodyMesh& pushed, std::size_t moved, bool& bCrossing)
    {
        bCrossing = true;

        //One for each triangle's bounds and its place in the sweep.
        if (!m_Meter.SpendWork(pushed.triangles.size()))
            return false;

        std::vector<BSPWaterTriangleBounds> bounds;

        for (const auto& triangle : pushed.triangles)
        {
            const auto             corners = GetTriangleCorners(pushed, triangle);
            BSPWaterTriangleBounds box{corners[0], corners[0]};

            for (const auto& corner : corners)
            {
                box.mins = {std::min(box.mins.x, corner.x), std::min(box.mins.y, corner.y), std::min(box.mins.z, corner.z)};
                box.maxs = {std::max(box.maxs.x, corner.x), std::max(box.maxs.y, corner.y), std::max(box.maxs.z, corner.z)};
            }

            bounds.push_back(box);
        }

        std::vector<std::uint32_t> order(pushed.triangles.size());

        for (std::uint32_t i = 0; i < order.size(); ++i)
            order[i] = i;

        std::sort(order.begin(), order.end(), [&](std::uint32_t a, std::uint32_t b) {
            return bounds[a].mins.x < bounds[b].mins.x || (bounds[a].mins.x == bounds[b].mins.x && a < b);
        });

        const auto isChanged = [&](std::uint32_t triangle) {
            return triangle >= moved || pushed.triangles[triangle].kind == BSPWaterFaceKind::Solid;
        };

        for (std::size_t i = 0; i < order.size(); ++i)
        {
            const auto  a   = order[i];
            const auto& box = bounds[a];

            for (std::size_t j = i + 1; j < order.size() && bounds[order[j]].mins.x <= box.maxs.x; ++j)
            {
                const auto b = order[j];

                if (!m_Meter.SpendWork(s_BoundsComparisonWork))
                    return false;

                const bool bNear = bounds[b].mins.y <= box.maxs.y && box.mins.y <= bounds[b].maxs.y && bounds[b].mins.z <= box.maxs.z && box.mins.z <= bounds[b].maxs.z;

                if (!bNear || (!isChanged(a) && !isChanged(b)))
                    continue;

                if (DoTrianglesCross(GetTriangleCorners(pushed, pushed.triangles[a]), GetTriangleCorners(pushed, pushed.triangles[b])))
                    return true;
            }
        }

        bCrossing = false;

        return true;
    }

    //The bodies' shells and surfaces, the BSP's hull 0 trees, and where the model's water is in the map.
    const std::vector<BSPWaterBodyShell>&   m_Shells;
    const std::vector<BSPWaterBodySurface>& m_Surfaces;
    const BSPPointHull&                     m_Hull;
    const BSPWaterPlacement&                m_Placement;

    //The work and the vertices held, against the budget.
    CWaterBudgetMeter m_Meter;

    //The hull's planes as GoldSrc tests points against them.
    std::vector<BSPWaterPlane> m_Planes{};

    //The turbulent faces' normals by their indices into the BSP's faces.
    std::unordered_map<std::uint32_t, Vector3d> m_TurbulentNormals{};

    //The body being pushed: its triangles' outward normals, its weld distance, its directed edges' triangles and
    //corners, the runs of Solid triangles around its vertices, whether any has strips from the top, the vertices of
    //every pushed mesh and what a try holds; and, in the try, each moved vertex's offset and the strips.
    std::vector<Vector3d>                                 m_Normals{};
    double                                                m_WeldDistance{};
    std::unordered_map<std::uint64_t, BSPWaterPushCorner> m_Edges{};
    std::vector<BSPWaterPushRun>                          m_Runs{};
    bool                                                  m_bHasWaterline{};
    std::size_t                                           m_PushedVertices{};
    std::size_t                                           m_HeldVertices{};
    std::vector<Vector3d>                                 m_Offsets{};
    std::vector<BSPWaterPushStrip>                        m_Strips{};
};

BSPWaterMeshes PushWaterBodyMeshes(const BSPWaterMeshes& meshes, const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPWaterBodySurface>& surfaces, const std::vector<BSPTurbulentFace>& turbulentFaces, const BSPPointHull& hull, const BSPWaterPlacement& placement, const BSPWaterBudget& budget)
{
    BSPWaterMeshes result;

    CWaterMeshPusher pusher(shells, surfaces, turbulentFaces, hull, placement, budget);
    auto             bodies = meshes.bodies;

    result.bWithinBudget    = meshes.bWithinBudget && pusher.PushMeshes(bodies);
    result.work             = pusher.GetWork();
    result.peakHeldVertices = pusher.GetPeakHeldVertices();

    if (result.bWithinBudget)
        result.bodies = std::move(bodies);

    return result;
}
} // namespace GoldSrcAssetConverter
