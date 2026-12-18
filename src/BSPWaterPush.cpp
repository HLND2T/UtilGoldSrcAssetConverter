#include "BSPWaterPush.h"

#include "BSPWaterBudgetMeter.h"
#include "BSPWaterGeometry.h"
#include "BSPWaterTreeSplitter.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <unordered_map>
#include <utility>

namespace GoldSrcAssetConverter
{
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

//Keep the two ends of even a short edge at least three quarters of its length apart on a local retry.
//One round can pin one more corner per rejected triangle. Stop after at most one round per corner.
constexpr double      s_MaxEdgeShare = 1.0 / 8.0;
constexpr std::size_t s_MaxPinRounds = BSPTriangleCorners;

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

//The work of comparing two bounds: two triangles' in the crossing test's sweep, or a hull face's and a model's.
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

//Where a run of pushed triangles around a vertex meets another triangle: the pushed triangle and the other at that
//edge, and the edge's other vertex.
struct BSPWaterRunEnd
{
    std::uint32_t moved{};
    std::uint32_t fixed{};
    std::uint32_t other{};
};

//A run of pushed triangles around a vertex, in order around it: their corners there, its ends where other triangles
//meet it (none when pushed triangles surround the vertex), and the vertex that moves for them, the vertex itself when
//they surround it, else a copy; a pinned run's vertex stays, the vertex itself.
struct BSPWaterPushRun
{
    std::uint32_t                   vertex{};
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

//The plane of a shell face a hull starts from, in the model's coordinates: a piece of the hull's faces not hidden
//within the weld distance of it may be the rounding of the map's faces.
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

//How far the check beyond a strip reaches at a point of it: reach at the moved edge, narrowing to nothing at the edge
//that stays, through edgePoint, by the point's distance from that edge along across, the unit direction in the strip
//toward the moved edge, over width, the least such distance of a moved end.
struct BSPWaterStripReach
{
    Vector3d edgePoint{};
    Vector3d across{};
    double   width{};
    Vector3d reach{};
};

//A face of a convex hull: its polygon, counterclockwise seen from outside, and its outward unit normal.
struct BSPWaterHullFace
{
    std::vector<Vector3d> polygon{};
    Vector3d              outward{};
};

//The axis-aligned bounds of a triangle.
struct BSPWaterTriangleBounds
{
    Vector3d mins{};
    Vector3d maxs{};
};

//Whether the mesh has a triangle of the kind.
static bool HasTriangleOfKind(const BSPWaterBodyMesh& mesh, BSPWaterFaceKind kind)
{
    return std::any_of(mesh.triangles.begin(), mesh.triangles.end(), [&](const BSPWaterMeshTriangle& triangle) {
        return triangle.kind == kind;
    });
}

//Whether a Liquid triangle of the mesh stays where it was welded in the pushed mesh, whose first triangles are the
//mesh's: each of its corners is where it was, though a vertex that moves keeps its index where only pushed triangles
//surround it.
static bool HasStayingLiquid(const BSPWaterBodyMesh& mesh, const BSPWaterBodyMesh& pushed)
{
    for (std::size_t i = 0; i < mesh.triangles.size(); ++i)
    {
        if (mesh.triangles[i].kind != BSPWaterFaceKind::Liquid)
            continue;

        bool bStays = true;

        for (std::uint32_t corner = 0; corner < BSPTriangleCorners; ++corner)
        {
            const auto& welded = mesh.vertices[mesh.triangles[i].vertices[corner]];
            const auto& moved  = pushed.vertices[pushed.triangles[i].vertices[corner]];

            bStays = bStays && moved.x == welded.x && moved.y == welded.y && moved.z == welded.z;
        }

        if (bStays)
            return true;
    }

    return false;
}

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
    //surfaces and turbulentFaces, into the solid of the world's tree in hull and the liquid of the other models
    //brushWater places, or of the world's other bodies by the bodies of each leaf of the model's water in leafBodies,
    //within budget.
    CWaterMeshPusher(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPWaterBodySurface>& surfaces, const std::vector<BSPTurbulentFace>& turbulentFaces, const BSPPointHull& hull, const BSPWaterPlacement& placement, const BSPWaterLeafBodies& leafBodies, const std::vector<BSPWaterPlacement>& brushWater, const BSPWaterBudget& budget) :
        m_Shells(shells), m_Surfaces(surfaces), m_Hull(hull), m_Placement(placement), m_LeafBodies(leafBodies), m_BrushWater(brushWater), m_Meter(budget), m_Splitter(hull, m_Planes, m_Meter)
    {
        m_Planes.reserve(hull.planes.size());

        for (const auto& plane : hull.planes)
            m_Planes.push_back(MakeWaterPlane(plane));

        for (const auto& face : turbulentFaces)
            m_TurbulentNormals[face.face] = face.normal;

        m_World.model = BSPWorldModel;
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
    //Keep one failure per try. A later successful try replaces the mesh and its diagnostics.
    void RecordFailure(BSPWaterBodyMesh& mesh, const BSPWaterBodyMesh& pushed)
    {
        for (auto& failure : mesh.failures)
        {
            if (failure.reason == m_Failure.reason && failure.bStrip == m_Failure.bStrip)
            {
                ++failure.attempts;
                return;
            }
        }

        if (m_Failure.triangle)
        {
            const auto  index    = *m_Failure.triangle;
            const auto& geometry = index < mesh.triangles.size() ? mesh : pushed;
            const auto& triangle = geometry.triangles[index];
            m_Failure.source     = triangle.source;
            if (triangle.kind != BSPWaterFaceKind::Air)
                m_Failure.plane = m_Shells[m_Body].faces[triangle.source].plane;

            m_Failure.corners = GetTriangleCorners(geometry, triangle);
            for (auto& corner : m_Failure.corners)
                corner = corner + m_Placement.origin;
        }

        mesh.failures.push_back(m_Failure);
    }

    void RecordLeaf(BSPWaterPushReason reason, std::uint32_t leaf, const std::vector<Vector3d>& piece)
    {
        m_Failure.reason   = reason;
        m_Failure.leaf     = leaf;
        m_Failure.contents = m_Hull.leafContents[leaf];
        Vector3d sum{};
        for (const auto& vertex : piece)
            sum = sum + vertex;

        m_Failure.point = sum * (1.0 / static_cast<double>(piece.size()));
    }

    //The outward unit normal of a triangle of the body's mesh: its turbulent face's, or its shell face's.
    Vector3d GetTriangleNormal(std::size_t body, const BSPWaterMeshTriangle& triangle) const
    {
        const bool bTurbulent = triangle.kind == BSPWaterFaceKind::Air && !m_Surfaces[body].bInvisible;

        if (bTurbulent)
            return MakeUnitVector(m_TurbulentNormals.at(triangle.source));

        return MakeUnitVector(m_Shells[body].faces[triangle.source].outward);
    }

    //Whether triangles of the kind are pushed: Solid ones into the solid, and, unless the try keeps them, Liquid ones
    //into the other model's liquid.
    bool IsPushedKind(BSPWaterFaceKind kind) const
    {
        return kind == BSPWaterFaceKind::Solid || (m_bPushLiquid && kind == BSPWaterFaceKind::Liquid);
    }

    //Pushes one closed mesh, as PushWaterBodyMeshes describes. False when the budget runs out.
    bool PushMesh(std::size_t body, BSPWaterBodyMesh& mesh)
    {
        m_Body = body;
        m_LocalPins.clear();

        const bool bHasSolid  = HasTriangleOfKind(mesh, BSPWaterFaceKind::Solid);
        const bool bHasLiquid = HasTriangleOfKind(mesh, BSPWaterFaceKind::Liquid);

        if (!bHasSolid && !bHasLiquid)
            return true;

        if (!HasModelTree(m_Hull, BSPWorldModel))
        {
            mesh.failures.push_back({BSPWaterPushReason::MissingWorldHull});
            mesh.result       = BSPWaterMeshResult::Exposed;
            mesh.bLiquidStays = mesh.bLiquidStays || bHasLiquid;
            return true;
        }

        m_Normals.clear();

        for (const auto& triangle : mesh.triangles)
            m_Normals.push_back(GetTriangleNormal(body, triangle));

        m_WeldDistance = BSPWaterWeldTolerances * GetWaterTolerance(GetPolygonMagnitude(mesh.vertices));

        if (!PairDirectedEdges(mesh))
            return false;

        //When no try pushing the Liquid triangles passes, they stay for the water beyond them to cover, and the Solid
        //ones are tried alone; a mesh without Solid ones then stays as welded, Closed.
        for (const bool bPushLiquid : {true, false})
        {
            if (!bPushLiquid && !bHasLiquid)
                break;

            if (!bPushLiquid && !bHasSolid)
            {
                mesh.failures.clear();
                mesh.bLiquidStays = true;
                return true;
            }

            m_bPushLiquid = bPushLiquid;
            bool bPassed  = false;

            if (!FindRuns(mesh) || !CountPushedMesh(mesh) || !PushByFirstPassing(mesh, bPassed))
                return false;

            if (bPassed)
                return true;
        }

        //Keep every successful uniform push. Only retry solid walls that fold at the least distance
        //or meet their own water. A gap or thin wall by itself is no reason to shorten the push.
        if (!bHasLiquid && !m_Failure.bStrip &&
            (m_Failure.reason == BSPWaterPushReason::FlippedTriangle ||
             m_Failure.reason == BSPWaterPushReason::DegenerateTriangle ||
             m_Failure.reason == BSPWaterPushReason::OwnWater))
        {
            bool bPassed = false;
            if (!RetryLocalPush(mesh, bPassed))
                return false;

            if (bPassed)
                return true;
        }

        mesh.result       = BSPWaterMeshResult::Exposed;
        mesh.bLiquidStays = mesh.bLiquidStays || bHasLiquid;

        return true;
    }

    //Replaces the mesh with the first try that passes, from the first distance, halved down to the least, its strips
    //continuing the top then sloped (when it has strips from the top). bPassed whether one did. False when the budget
    //runs out.
    bool PushByFirstPassing(BSPWaterBodyMesh& mesh, bool& bPassed)
    {
        bPassed = false;

        for (double distance = BSPWaterPushDistance; distance >= BSPWaterMinPushDistance; distance /= s_DistanceDivisor)
        {
            for (const bool bSloped : {false, true})
            {
                //Sloping changes only the strips from the top.
                if (bSloped && !m_bHasWaterline)
                    break;

                if (!AttemptPush(mesh, distance, bSloped, bPassed))
                    return false;

                if (bPassed)
                    return true;
            }
        }

        return true;
    }

    bool AttemptPush(BSPWaterBodyMesh& mesh, double distance, bool bSloped, bool& bPassed)
    {
        BSPWaterBodyMesh pushed;
        m_Failure             = {};
        m_Failure.distance    = distance;
        m_Failure.bSloped     = bSloped;
        m_Failure.bPushLiquid = m_bPushLiquid;

        if (!TryPush(mesh, distance, bSloped, pushed, bPassed))
            return false;

        if (bPassed)
        {
            SortUniqueWaterNeighbors(m_HidingWater);
            pushed.hidingWater      = std::move(m_HidingWater);
            pushed.bLiquidStays     = mesh.bLiquidStays || HasStayingLiquid(mesh, pushed);
            pushed.result           = BSPWaterMeshResult::Closed;
            pushed.pushDistance     = distance;
            pushed.bSlopedWaterline = bSloped;
            mesh                    = std::move(pushed);
            return true;
        }

        RecordFailure(mesh, pushed);
        return true;
    }

    //Collect pins against a single candidate before applying any. Otherwise a second triangle at a
    //pinch can pin an unrelated corner just because the first already picked their shared vertex.
    bool RetryLocalPush(BSPWaterBodyMesh& mesh, bool& bPassed)
    {
        if (!m_Meter.SpendWork(mesh.vertices.size()))
            return false;

        m_LocalPins.assign(mesh.vertices.size(), false);
        for (const bool bSloped : {false, true})
        {
            if (bSloped && !m_bHasWaterline)
                break;

            for (std::size_t round = 0; round <= s_MaxPinRounds; ++round)
            {
                m_PendingPins.clear();
                if (!AttemptPush(mesh, BSPWaterMinPushDistance, bSloped, bPassed))
                    return false;

                if (bPassed)
                    return true;

                if (m_PendingPins.empty() || round == s_MaxPinRounds)
                    break;

                for (const auto vertex : m_PendingPins)
                    m_LocalPins[vertex] = true;
            }
        }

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

    //Finds the runs of pushed triangles around each vertex, walking each vertex's fan across the paired edges into it,
    //counts the copies the runs may need after the mesh's vertices, and whether any run has strips from the top. False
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

    //Adds the runs of pushed triangles in a vertex's fan: one moving the vertex itself when they surround it, else one
    //for each run between other triangles, counting a copy unless it is pinned.
    void AddVertexRuns(const BSPWaterBodyMesh& mesh, std::uint32_t vertex, const std::vector<BSPWaterPushCorner>& fan, std::uint32_t& copies)
    {
        const auto isPushed = [&](const BSPWaterPushCorner& corner) {
            return IsPushedKind(mesh.triangles[corner.triangle].kind);
        };

        const auto firstFixed = std::find_if_not(fan.begin(), fan.end(), isPushed);

        if (firstFixed == fan.end())
        {
            m_Runs.push_back({vertex, false, fan, {}});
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

            if (isPushed(corner))
            {
                //The edge into the run from the fixed triangle before it.
                if (run.corners.empty())
                {
                    run = {vertex, false, {}, {}};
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
                ++copies;

            m_Runs.push_back(std::move(run));
            run = {};
        }
    }

    //Whether a run's end pins its vertex: the triangle that stays is not Air (it is Sky), or lies in the moved
    //triangle's plane. A strip there would lie in the sky, or could not continue the plane of the triangle that stays,
    //and would stand against what lies beyond it.
    bool IsPinningEnd(const BSPWaterBodyMesh& mesh, const BSPWaterRunEnd& end) const
    {
        const bool bParallel = Length(Cross(m_Normals[end.moved], m_Normals[end.fixed])) <= s_ParallelSine;

        return mesh.triangles[end.fixed].kind != BSPWaterFaceKind::Air || bParallel;
    }

    //Counts the vertices and triangles' corners before extra pins (an upper bound on local copies and
    //strips). Center splits charge their additional vertices and corners separately. The base cost is the mesh's and the runs' copies, and a strip triangle for each moved end of
    //each edge between a pushed and an Air triangle. False when the budget runs out.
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
            if (!IsPushedKind(mesh.triangles[triangle].kind))
                continue;

            for (std::uint32_t corner = 0; corner < BSPTriangleCorners; ++corner)
            {
                const auto& vertices = mesh.triangles[triangle].vertices;
                const auto  across   = m_Edges.at(MakeDirectedEdgeKey(vertices[GetNextCorner(corner)], vertices[corner]));

                if (IsPushedKind(mesh.triangles[across.triangle].kind))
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

    //Scale the whole offset to preserve its direction, including the waterline constraint.
    static Vector3d LimitRunOffset(const BSPWaterBodyMesh& mesh, const BSPWaterPushRun& run, const Vector3d& offset)
    {
        const auto length = Length(offset);
        double     limit  = length;
        for (const auto& corner : run.corners)
        {
            const auto other = mesh.triangles[corner.triangle].vertices[GetNextCorner(corner.corner)];
            limit            = std::min(limit, s_MaxEdgeShare * Length(mesh.vertices[other] - mesh.vertices[run.vertex]));
        }

        if (!run.ends.empty())
            limit = std::min(limit, s_MaxEdgeShare * Length(mesh.vertices[run.ends.front().other] - mesh.vertices[run.vertex]));

        return limit < length ? offset * (limit / length) : offset;
    }

    //Builds the mesh pushed by distance with the strips bSloped gives, holding its vertices and corners first, and
    //checks it, as PushWaterBodyMeshes describes: bPassed whether every check passed. False when the budget runs out.
    bool TryPush(const BSPWaterBodyMesh& mesh, double distance, bool bSloped, BSPWaterBodyMesh& pushed, bool& bPassed)
    {
        bPassed = false;

        if (!m_Meter.HoldVertices(m_HeldVertices))
            return false;

        std::uint64_t solved = 0;
        pushed.vertices.reserve(m_PushedVertices);
        pushed.vertices = mesh.vertices;
        m_HidingWater.clear();
        pushed.triangles = mesh.triangles;
        m_Offsets.assign(m_PushedVertices, {});

        for (const auto& run : m_Runs)
        {
            if (run.bPinned || (!m_LocalPins.empty() && m_LocalPins[run.vertex]))
                continue;

            auto offset = GetRunOffset(mesh, run, distance, bSloped, solved);

            if (!std::isfinite(offset.x) || !std::isfinite(offset.y) || !std::isfinite(offset.z))
            {
                m_Failure.reason   = BSPWaterPushReason::InvalidOffset;
                m_Failure.triangle = run.corners.front().triangle;
                m_Meter.ReleaseVertices(m_HeldVertices);
                return m_Meter.SpendWork(solved);
            }

            if (!m_LocalPins.empty())
            {
                solved += run.corners.size() + run.ends.size();
                offset = LimitRunOffset(mesh, run, offset);
            }

            //Allocate a copy only if this run moves. Unused vertices would affect volume bounds.
            const auto moved = run.ends.empty() ? run.vertex : static_cast<std::uint32_t>(pushed.vertices.size());
            if (!run.ends.empty())
                pushed.vertices.push_back(mesh.vertices[run.vertex]);

            pushed.vertices[moved] = mesh.vertices[run.vertex] + offset;
            m_Offsets[moved]       = offset;
            for (const auto& corner : run.corners)
                pushed.triangles[corner.triangle].vertices[corner.corner] = moved;
        }

        const std::size_t moved = pushed.triangles.size();
        AddStrips(mesh, pushed);

        if (!m_Meter.SpendWork(solved + BSPTriangleCorners * pushed.triangles.size()))
            return false;

        m_HeldCenterVertices = 0;
        if (!CheckPushed(mesh, pushed, moved, distance, bPassed))
            return false;

        m_Meter.ReleaseVertices(m_HeldVertices + m_HeldCenterVertices);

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

            if (!IsPushedKind(original.kind))
                continue;

            for (std::uint32_t corner = 0; corner < BSPTriangleCorners; ++corner)
            {
                const auto a      = original.vertices[corner];
                const auto b      = original.vertices[GetNextCorner(corner)];
                const auto across = m_Edges.at(MakeDirectedEdgeKey(b, a));

                if (IsPushedKind(mesh.triangles[across.triangle].kind))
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
    bool CheckPushed(const BSPWaterBodyMesh& mesh, BSPWaterBodyMesh& pushed, std::size_t moved, double distance, bool& bPassed)
    {
        bPassed = false;

        if (!HaveAreaAndFacing(mesh, pushed, moved))
            return true;

        bool bHidden = false;

        const auto stripEnd = pushed.triangles.size();
        if (!AreHullsHidden(mesh, pushed, moved, bHidden))
            return false;

        if (!bHidden)
            return true;

        bool bHiddenBeyond = false;

        if (!IsHiddenBeyondStrips(mesh, pushed, distance, bHiddenBeyond))
            return false;

        if (!bHiddenBeyond)
            return true;

        m_Failure.bStrip = false;
        m_Failure.triangle.reset();
        m_Failure.reason = BSPWaterPushReason::OpenMesh;
        bool bClosed     = false;

        if (!IsClosedWithPositiveVolume(pushed, bClosed))
            return false;

        if (!bClosed)
            return true;

        bool bCrossing = true;

        if (!HasCrossingTriangles(pushed, moved, stripEnd, bCrossing))
            return false;

        bPassed = !bCrossing;

        return true;
    }

    bool CheckTriangleFacing(const BSPWaterBodyMesh& pushed, const BSPWaterMeshTriangle& triangle, std::size_t index, bool bStrip)
    {
        const auto                  corners = GetTriangleCorners(pushed, triangle);
        const std::vector<Vector3d> polygon(corners.begin(), corners.end());
        const bool                  bArea = HasPolygonArea(polygon);
        if (bArea && (bStrip || Dot(PolygonWinding(polygon), m_Normals[index]) > 0))
            return true;

        m_Failure.reason   = bArea ? BSPWaterPushReason::FlippedTriangle : BSPWaterPushReason::DegenerateTriangle;
        m_Failure.triangle = index;
        m_Failure.bStrip   = bStrip;
        return false;
    }

    //Whether each moved triangle still faces its way and has area, as each strip triangle has area.
    bool HaveAreaAndFacing(const BSPWaterBodyMesh& mesh, const BSPWaterBodyMesh& pushed, std::size_t moved)
    {
        for (std::size_t i = 0; i < pushed.triangles.size(); ++i)
        {
            if (i < moved && !IsPushedKind(mesh.triangles[i].kind))
                continue;

            if (!CheckTriangleFacing(pushed, pushed.triangles[i], i, i >= moved))
                return false;
        }

        return true;
    }

    //A pin must remove an actual displacement. A stationary corner can be nearest to a rejected
    //piece in a later round, especially if the piece spans an edge.
    void QueueNearestPin(const BSPWaterBodyMesh& mesh, const BSPWaterBodyMesh& pushed, std::size_t triangle)
    {
        double                       nearest = std::numeric_limits<double>::max();
        std::optional<std::uint32_t> pin;
        for (std::uint32_t corner = 0; corner < BSPTriangleCorners; ++corner)
        {
            const auto vertex   = mesh.triangles[triangle].vertices[corner];
            const auto moved    = pushed.triangles[triangle].vertices[corner];
            const auto distance = Length(mesh.vertices[vertex] + m_Placement.origin - m_Failure.point);
            if (distance < nearest && Length(m_Offsets[moved]) > 0)
            {
                nearest = distance;
                pin     = vertex;
            }
        }

        if (pin)
            m_PendingPins.push_back(*pin);
    }

    //Three fixed corners would leave a whole triangle on the wall. Keep its edges and replace it
    //with three triangles meeting at a pushed center. The original base and the extended center
    //form one clearance hull. Closure and crossing checks below see all three triangles.
    bool PushCenter(BSPWaterBodyMesh& pushed, std::size_t index, const Vector3d& center, bool& bValid)
    {
        constexpr std::size_t s_ExtraVertices = 1 + (BSPTriangleCorners - 1) * BSPTriangleCorners;
        if (!m_Meter.HoldVertices(s_ExtraVertices) || !m_Meter.SpendWork(BSPTriangleCorners * BSPTriangleCorners))
            return false;

        m_HeldCenterVertices += s_ExtraVertices;
        const auto original = pushed.triangles[index];
        const auto vertex   = static_cast<std::uint32_t>(pushed.vertices.size());
        pushed.vertices.push_back(center + m_Normals[index] * BSPWaterMinPushDistance);
        for (std::uint32_t corner = 0; corner < BSPTriangleCorners; ++corner)
        {
            auto part             = original;
            part.vertices[corner] = vertex;
            if (!CheckTriangleFacing(pushed, part, index, false))
            {
                bValid = false;
                return true;
            }

            if (corner == 0)
                pushed.triangles[index] = part;
            else
                pushed.triangles.push_back(part);
        }

        bValid = true;
        return true;
    }

    //Whether the convex hull of each moved triangle and its moved vertices offset s_HullReach times as far, and the
    //weld distance further, is hidden (IsFaceHidden), but for its face on the triangle. False when the budget runs out.
    bool AreHullsHidden(const BSPWaterBodyMesh& mesh, BSPWaterBodyMesh& pushed, std::size_t moved, bool& bHidden)
    {
        bHidden = false;
        std::optional<BSPWaterPushFailure> firstFailure;

        for (std::size_t i = 0; i < moved; ++i)
        {
            const auto kind = mesh.triangles[i].kind;

            if (!IsPushedKind(kind))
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

            std::optional<Vector3d> center;
            if (points.size() == BSPTriangleCorners)
            {
                const auto& vertices = mesh.triangles[i].vertices;
                if (m_LocalPins.empty() || std::none_of(vertices.begin(), vertices.end(), [&](std::uint32_t v) { return m_LocalPins[v]; }))
                    continue;

                center = (points[0] + points[1] + points[2]) * (1.0 / BSPTriangleCorners);
                points.push_back(*center + m_Normals[i] * (s_HullReach * BSPWaterMinPushDistance + m_WeldDistance));
            }

            //The hull's face through the original triangle's corners is the shell's face, against what the shell found
            //beyond it, though its corners may stray from the BSP plane's by a rounding.
            const auto isShellFace = [&](const BSPWaterHullFace& face) {
                return std::all_of(mesh.triangles[i].vertices.begin(), mesh.triangles[i].vertices.end(), [&](std::uint32_t vertex) {
                    const auto& corner = mesh.vertices[vertex];

                    return std::any_of(face.polygon.begin(), face.polygon.end(), [&](const Vector3d& point) {
                        return point.x == corner.x && point.y == corner.y && point.z == corner.z;
                    });
                });
            };

            const BSPWaterShellPlane shellPlane{mesh.vertices[mesh.triangles[i].vertices[0]], m_Normals[i]};
            bool                     bHullHidden = false;

            if (!IsHullHidden(points, isShellFace, shellPlane, bHullHidden))
                return false;

            if (!bHullHidden)
            {
                m_Failure.triangle = i;
                if (m_LocalPins.empty() || center || (m_Failure.reason != BSPWaterPushReason::Air && m_Failure.reason != BSPWaterPushReason::OwnWater))
                {
                    m_PendingPins.clear();
                    return true;
                }

                if (!firstFailure)
                    firstFailure = m_Failure;

                if (!m_Meter.SpendWork(BSPTriangleCorners))
                    return false;

                QueueNearestPin(mesh, pushed, i);
                m_Failure.leaf.reset();
                continue;
            }

            if (center)
            {
                bool bValid = false;
                if (!PushCenter(pushed, i, *center, bValid))
                    return false;

                if (!bValid)
                {
                    m_PendingPins.clear();
                    return true;
                }
            }
        }

        if (firstFailure)
        {
            m_Failure = *firstFailure;
            return true;
        }

        bHidden = true;

        return true;
    }

    //Whether what hides the pushed triangles reaches beyond each strip from one, on the side it faces, by distance at
    //its moved edge, narrowing to nothing at the edge that stays, where the water meets what it lies against: the hull
    //of the strip from a Solid triangle and its moved edge moved by distance along the strip's outward normal is hidden
    //(IsFaceHidden). A strip level with the ground beyond a pool's waterline lies on the ground, and fails. A strip
    //from a Liquid triangle, taken down the trees toward its inside, lies in the other water up to its surface, where
    //what lies beyond it, the air over that surface or the water under it, meets only the other water's faces that face
    //its way, or in the world's solid, where the hull of each piece there and the piece moved along the strip's outward
    //normal, as far as beyond a Solid strip there (BSPWaterStripReach), must be hidden: past thin water, a level strip
    //on level ground fails as a Solid one's. False when the budget runs out.
    bool IsHiddenBeyondStrips(const BSPWaterBodyMesh& mesh, const BSPWaterBodyMesh& pushed, double distance, bool& bHiddenBeyond)
    {
        bHiddenBeyond = false;

        for (const auto& strip : m_Strips)
        {
            m_Failure.bStrip   = true;
            m_Failure.triangle = strip.triangle;
            m_Failure.reason   = BSPWaterPushReason::InvalidStrip;
            //a, b on the edge that stays, b2, a2 on the moved edge, one of them a pinned vertex's own.
            const auto& a  = pushed.vertices[strip.a];
            const auto& b  = pushed.vertices[strip.b];
            const auto& b2 = pushed.vertices[strip.b2];
            const auto& a2 = pushed.vertices[strip.a2];

            const auto outward = MakeUnitVector(PolygonWinding({a, b, b2, a2}));

            if (Dot(outward, outward) == 0)
                return true;

            const BSPWaterShellPlane shellPlane{mesh.vertices[strip.a], m_Normals[strip.triangle]};
            const auto               reach = outward * distance;
            std::vector<Vector3d>    polygon{a, b};
            std::vector<Vector3d>    points{a, b};

            if (strip.b2 != strip.b)
            {
                polygon.push_back(b2);
                points.insert(points.end(), {b2, b2 + reach});
            }

            if (strip.a2 != strip.a)
            {
                polygon.push_back(a2);
                points.insert(points.end(), {a2, a2 + reach});
            }

            if (mesh.triangles[strip.triangle].kind == BSPWaterFaceKind::Liquid)
            {
                //Counterclockwise from outside, the strip lies to the left of the edge that stays, from a to b.
                BSPWaterStripReach stripReach{a, MakeUnitVector(Cross(outward, b - a)), std::numeric_limits<double>::max(), reach};

                if (strip.b2 != strip.b)
                    stripReach.width = std::min(stripReach.width, Dot(b2 - a, stripReach.across));

                if (strip.a2 != strip.a)
                    stripReach.width = std::min(stripReach.width, Dot(a2 - a, stripReach.across));

                std::vector<std::vector<Vector3d>> onSolid;
                bool                               bInWater = false;

                if (!IsFaceHidden({polygon, outward}, shellPlane, &onSolid, bInWater))
                    return false;

                bool bBeyondHidden = false;

                if (bInWater && !IsHiddenBeyondPieces(onSolid, stripReach, shellPlane, bBeyondHidden))
                    return false;

                ReleasePieces(onSolid);


                if (!bBeyondHidden)
                    return true;

                continue;
            }

            bool bHullHidden = false;

            if (!IsHullHidden(points, nullptr, shellPlane, bHullHidden))
                return false;

            if (!bHullHidden)
                return true;
        }

        bHiddenBeyond = true;

        return true;
    }

    //Whether the hull of each piece, in the world's coordinates, of a strip from a Liquid triangle on the world's
    //solid, and its vertices moved as far as stripReach reaches at each, is hidden (IsHullHidden). False when the
    //budget runs out.
    bool IsHiddenBeyondPieces(const std::vector<std::vector<Vector3d>>& pieces, const BSPWaterStripReach& stripReach, const BSPWaterShellPlane& shellPlane, bool& bHidden)
    {
        bHidden = false;

        if (stripReach.width <= 0)
            return true;

        for (const auto& piece : pieces)
        {
            std::vector<Vector3d> points;

            for (const auto& vertex : piece)
            {
                const auto point = vertex - m_Placement.origin;
                const auto share = std::clamp(Dot(point - stripReach.edgePoint, stripReach.across) / stripReach.width, 0.0, 1.0);
                points.insert(points.end(), {point, point + stripReach.reach * share});
            }

            bool bHullHidden = false;

            if (!IsHullHidden(points, nullptr, shellPlane, bHullHidden))
                return false;

            if (!bHullHidden)
                return true;
        }

        bHidden = true;

        return true;
    }

    //Whether the convex hull of the points, which starts from the shell face on shellPlane, is hidden (IsFaceHidden),
    //but for the faces isSkipped picks, when given. False when the budget runs out.
    bool IsHullHidden(const std::vector<Vector3d>& points, const std::function<bool(const BSPWaterHullFace&)>& isSkipped, const BSPWaterShellPlane& shellPlane, bool& bHidden)
    {
        bHidden = false;

        std::uint64_t built = 0;
        const auto    faces = MakeConvexHull(points, built);

        if (!m_Meter.SpendWork(built))
            return false;

        if (faces.empty())
        {
            m_Failure.reason = BSPWaterPushReason::EmptyHull;
            return true;
        }

        for (const auto& face : faces)
        {
            if (isSkipped && isSkipped(face))
                continue;

            bool bFaceHidden = false;

            if (!IsFaceHidden(face, shellPlane, nullptr, bFaceHidden))
                return false;

            if (!bFaceHidden)
                return true;
        }

        bHidden = true;

        return true;
    }

    //Whether a piece not hidden may be the rounding of the map's faces: no wider than the body's weld distance,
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

    //Whether what the world puts in a leaf is water that hides a hull: its liquid, when the body is a brush entity's,
    //or when the body is the world's and other bodies hold the leaf, the body not among them. Its own water beyond a
    //wall would have its shells on either side meet.
    bool IsHidingWorldLiquid(std::int32_t contents, std::uint32_t leaf) const
    {
        if (ClassifyPlacedContents(contents) != BSPWaterFaceKind::Liquid)
            return false;

        if (m_Placement.model != BSPWorldModel)
            return true;

        const auto found = m_LeafBodies.find(leaf);

        if (found == m_LeafBodies.end())
            return false;

        const auto& bodies   = found->second;
        const bool  bOwnLeaf = std::find(bodies.begin(), bodies.end(), static_cast<std::uint32_t>(m_Body)) != bodies.end();

        return !bodies.empty() && !bOwnLeaf;
    }

    //Holds a piece with area, in the world's coordinates, and adds it to pieces; drops one without.
    BSPWaterSplitStep KeepPieceWithArea(std::vector<Vector3d> polygon, std::vector<std::vector<Vector3d>>& pieces)
    {
        if (!HasPolygonArea(polygon))
            return BSPWaterSplitStep::Continue;

        if (!m_Meter.HoldVertices(polygon.size()))
            return BSPWaterSplitStep::OutOfBudget;

        pieces.push_back(std::move(polygon));

        return BSPWaterSplitStep::Continue;
    }

    //Whether every piece with area of the hull's face, offset into the world's coordinates, is hidden, or is a rounding
    //piece (IsRoundingPiece) near shellPlane: it reaches a solid leaf of the world's tree, or liquid another model
    //places, the world's (IsHidingWorldLiquid) or, where the world's tree has air, a brush entity's (IsInBrushWater).
    //A piece on a node's plane goes to the side the hull's inside is. When pOnSolid is given, the pieces in a solid
    //leaf go to it instead, held, in the world's coordinates. The leaves of the water that hides a piece go to
    //m_HidingWater. False when the budget runs out.
    bool IsFaceHidden(const BSPWaterHullFace& face, const BSPWaterShellPlane& shellPlane, std::vector<std::vector<Vector3d>>* pOnSolid, bool& bHidden)
    {
        bHidden = false;

        bool                               bExposed = false;
        std::vector<std::vector<Vector3d>> inAir;
        std::vector<std::uint32_t>         airLeaves;

        const auto visitLeaf = [&](std::vector<Vector3d> piece, std::uint32_t leaf) {
            //Measuring its area.
            if (!m_Meter.SpendWork(piece.size()))
                return BSPWaterSplitStep::OutOfBudget;

            const auto contents = m_Hull.leafContents[leaf];
            const auto placed   = ClassifyPlacedContents(contents);

            if (!HasPolygonArea(piece))
                return BSPWaterSplitStep::Continue;

            if (IsHidingWorldLiquid(contents, leaf))
            {
                m_HidingWater.push_back({m_World.entity, leaf});
                return BSPWaterSplitStep::Continue;
            }

            if (placed == BSPWaterFaceKind::Solid)
                return pOnSolid ? KeepPieceWithArea(std::move(piece), *pOnSolid) : BSPWaterSplitStep::Continue;

            if (placed == BSPWaterFaceKind::Air)
            {
                airLeaves.push_back(leaf);
                return KeepPieceWithArea(std::move(piece), inAir);
            }

            if (IsRoundingPiece(piece, shellPlane))
                return BSPWaterSplitStep::Continue;

            const auto found  = m_LeafBodies.find(leaf);
            const bool bOwned = found != m_LeafBodies.end() && !found->second.empty();
            const auto liquid = bOwned ? BSPWaterPushReason::OwnWater : BSPWaterPushReason::UnownedWater;
            RecordLeaf(placed == BSPWaterFaceKind::Sky ? BSPWaterPushReason::Sky : liquid, leaf, piece);
            bExposed = true;

            return BSPWaterSplitStep::Stop;
        };
        const auto visitBeyond = [](std::vector<Vector3d>) {
            return BSPWaterSplitStep::Continue;
        };

        const auto step = m_Splitter.SplitByModel(OffsetPolygon(face.polygon, m_Placement.origin), face.outward * -1.0, m_World, visitLeaf, visitBeyond);

        if (step == BSPWaterSplitStep::OutOfBudget)
            return false;

        if (bExposed)
        {
            ReleasePieces(inAir);
            return true;
        }

        if (inAir.empty())
        {
            bHidden = true;
            return true;
        }

        return IsInBrushWater(face, shellPlane, inAir, airLeaves, bHidden);
    }

    //Whether every piece of a hull's face in the world's air, in the world's coordinates and held, lies in the water of
    //a brush entity other than the body's own, or is a rounding piece near shellPlane: the pieces go down the tree of
    //each brush entity's water whose bounds the hull face reaches, as PlaceWaterBodyShells places an air face, until
    //none is left in the air; a leaf a piece with area lies in is water hiding the try's hulls, and goes to
    //m_HidingWater. Lets go of the pieces. False when the budget runs out.
    bool IsInBrushWater(const BSPWaterHullFace& face, const BSPWaterShellPlane& shellPlane, std::vector<std::vector<Vector3d>>& pieces, std::vector<std::uint32_t>& airLeaves, bool& bHidden)
    {
        bHidden = false;

        //The face's bounds measure its vertices.
        if (!m_Meter.SpendWork(face.polygon.size()))
            return false;

        const auto toward = face.outward * -1.0;
        const auto bounds = GetOffsetPolygonBounds(face.polygon, m_Placement.origin);

        for (const auto& other : m_BrushWater)
        {
            if (pieces.empty())
                break;

            if (other.entity == m_Placement.entity || !HasModelTree(m_Hull, other.model))
                continue;

            if (!m_Meter.SpendWork(s_BoundsComparisonWork))
                return false;

            if (!AreBoundsNear(bounds, {other.mins + other.origin, other.maxs + other.origin}))
                continue;

            std::vector<std::vector<Vector3d>> left;
            std::vector<std::uint32_t>         leftLeaves;

            const auto keepInAir = [&](std::vector<Vector3d> piece) {
                //Measuring its area.
                if (!m_Meter.SpendWork(piece.size()))
                    return BSPWaterSplitStep::OutOfBudget;

                return KeepPieceWithArea(OffsetPolygon(std::move(piece), other.origin), left);
            };
            const auto visitLeaf = [&](std::vector<Vector3d> piece, std::uint32_t leaf) {
                if (GetPlacedLeafContents(m_Hull, other, leaf) == BSPContentsEmpty)
                    return keepInAir(std::move(piece));

                //Measuring its area.
                if (!m_Meter.SpendWork(piece.size()))
                    return BSPWaterSplitStep::OutOfBudget;

                if (HasPolygonArea(piece))
                    m_HidingWater.push_back({other.entity, leaf});

                return BSPWaterSplitStep::Continue;
            };

            for (std::size_t i = 0; i < pieces.size(); ++i)
            {
                auto& piece = pieces[i];
                m_Meter.ReleaseVertices(piece.size());

                const auto step = m_Splitter.SplitByModel(OffsetPolygon(std::move(piece), other.origin * -1.0), toward, other, visitLeaf, keepInAir);

                if (step == BSPWaterSplitStep::OutOfBudget)
                    return false;
                //All fragments left by this brush came from the same world leaf as the input piece.
                leftLeaves.resize(left.size(), airLeaves[i]);
            }

            airLeaves = std::move(leftLeaves);
            pieces    = std::move(left);
        }

        bHidden = true;
        for (std::size_t i = 0; i < pieces.size(); ++i)
        {
            if (!IsRoundingPiece(pieces[i], shellPlane))
            {
                RecordLeaf(BSPWaterPushReason::Air, airLeaves[i], pieces[i]);
                bHidden = false;
                break;
            }
        }

        ReleasePieces(pieces);

        return true;
    }

    //Lets go of the pieces.
    void ReleasePieces(std::vector<std::vector<Vector3d>>& pieces)
    {
        for (const auto& piece : pieces)
            m_Meter.ReleaseVertices(piece.size());

        pieces.clear();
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
        if (!bClosed)
            m_Failure.reason = BSPWaterPushReason::NonPositiveVolume;

        return true;
    }

    //Whether two triangles of the pushed mesh cross (DoTrianglesCross), one of them moved or a strip: its first moved
    //triangles occupy the original mesh's slots, followed by strips and any extra center triangles. Triangles that share an edge, or only touch at a vertex
    //they share, do not cross; two that share a vertex may still cross along a segment from it. The triangles are swept
    //along X by their bounds. False when the budget runs out.
    bool HasCrossingTriangles(const BSPWaterBodyMesh& pushed, std::size_t moved, std::size_t stripEnd, bool& bCrossing)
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
            return triangle >= moved || IsPushedKind(pushed.triangles[triangle].kind);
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
                {
                    m_Failure.reason        = BSPWaterPushReason::Crossing;
                    m_Failure.triangle      = a;
                    m_Failure.otherTriangle = b;
                    m_Failure.bStrip        = (a >= moved && a < stripEnd) || (b >= moved && b < stripEnd);
                    return true;
                }
            }
        }

        bCrossing = false;

        return true;
    }

    //Local retries alone have a pin mask. The next round consumes the current round's proposals.
    std::vector<bool>          m_LocalPins{};
    std::vector<std::uint32_t> m_PendingPins{};
    std::size_t                m_HeldCenterVertices{};
    BSPWaterPushFailure        m_Failure{};

    //The bodies' shells and surfaces, the BSP's hull 0 trees, where the model's water is in the map, the bodies of each
    //leaf of its water, and where the world and the brush entities' water are.
    const std::vector<BSPWaterBodyShell>&   m_Shells;
    const std::vector<BSPWaterBodySurface>& m_Surfaces;
    const BSPPointHull&                     m_Hull;
    const BSPWaterPlacement&                m_Placement;
    const BSPWaterLeafBodies&               m_LeafBodies;
    const std::vector<BSPWaterPlacement>&   m_BrushWater;
    BSPWaterPlacement                       m_World{};

    //The work and the vertices held, against the budget; the hull's planes as GoldSrc tests points against them; and
    //the splitter that takes the hulls' faces down the models' trees with them.
    CWaterBudgetMeter          m_Meter;
    std::vector<BSPWaterPlane> m_Planes{};
    CWaterTreeSplitter         m_Splitter;

    //The turbulent faces' normals by their indices into the BSP's faces.
    std::unordered_map<std::uint32_t, Vector3d> m_TurbulentNormals{};

    //The body being pushed: its index among the model's bodies, its triangles' outward normals, its weld distance, its
    //directed edges' triangles and corners, the runs of pushed triangles around its vertices, whether any has strips
    //from the top, the vertices of every pushed mesh and what a try holds, and whether the tries push its Liquid
    //triangles; and, in the try, each moved vertex's offset, the strips, and the leaves of the other models' or
    //bodies' water that hides its hulls.
    std::size_t                                           m_Body{};
    std::vector<Vector3d>                                 m_Normals{};
    double                                                m_WeldDistance{};
    std::unordered_map<std::uint64_t, BSPWaterPushCorner> m_Edges{};
    std::vector<BSPWaterPushRun>                          m_Runs{};
    bool                                                  m_bHasWaterline{};
    std::size_t                                           m_PushedVertices{};
    std::size_t                                           m_HeldVertices{};
    bool                                                  m_bPushLiquid{};
    std::vector<Vector3d>                                 m_Offsets{};
    std::vector<BSPWaterPushStrip>                        m_Strips{};
    std::vector<BSPWaterNeighbor>                         m_HidingWater{};
};

BSPWaterMeshes PushWaterBodyMeshes(const BSPWaterMeshes& meshes, const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPWaterBodySurface>& surfaces, const std::vector<BSPTurbulentFace>& turbulentFaces, const BSPPointHull& hull, const BSPWaterPlacement& placement, const BSPWaterLeafBodies& leafBodies, const std::vector<BSPWaterPlacement>& brushWater, const BSPWaterBudget& budget)
{
    BSPWaterMeshes result;

    CWaterMeshPusher pusher(shells, surfaces, turbulentFaces, hull, placement, leafBodies, brushWater, budget);
    auto             bodies = meshes.bodies;

    result.bWithinBudget    = meshes.bWithinBudget && pusher.PushMeshes(bodies);
    result.work             = pusher.GetWork();
    result.peakHeldVertices = pusher.GetPeakHeldVertices();

    if (result.bWithinBudget)
        result.bodies = std::move(bodies);

    return result;
}
} // namespace GoldSrcAssetConverter
