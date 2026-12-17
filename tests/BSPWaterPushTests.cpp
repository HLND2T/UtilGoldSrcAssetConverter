//Tests of pushing the water bodies' meshes into the solid: how far, how the strips from the faces that stay run, and
//when a body cannot be pushed.
#include "BSPPointHull.h"
#include "BSPWaterGeometry.h"
#include "BSPWaterMesh.h"
#include "BSPWaterPlacement.h"
#include "BSPWaterPush.h"
#include "BSPWaterShell.h"
#include "BSPWaterSurface.h"
#include "BSPWaterVolume.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <utility>
#include <vector>

using namespace GoldSrcAssetConverter;

static void Require(bool bCondition, const char* pMessage)
{
    if (!bCondition)
    {
        std::cerr << "FAILED: " << pMessage << '\n';
        std::exit(EXIT_FAILURE);
    }
}

//The pool: s_HalfWidth to each side of the origin along X and Y, s_Depth deep under z = 0.
constexpr double s_HalfWidth = 16.0;
constexpr double s_Depth     = 16.0;

//The plane types of the axial planes along X, Y and Z.
constexpr std::int32_t s_PlaneX = 0;
constexpr std::int32_t s_PlaneY = 1;
constexpr std::int32_t s_PlaneZ = 2;

//The pool's BSP planes, one per side, numbered as the shell's faces name them.
constexpr std::uint32_t s_TopPlane    = 0;
constexpr std::uint32_t s_BottomPlane = 1;
constexpr std::uint32_t s_EastPlane   = 2;
constexpr std::uint32_t s_WestPlane   = 3;
constexpr std::uint32_t s_NorthPlane  = 4;
constexpr std::uint32_t s_SouthPlane  = 5;

//The turbulent face over the pool's top, by its index into the BSP's faces.
constexpr std::uint32_t s_TopFace = 10;

//The leaves of the test hulls.
constexpr std::int32_t s_SolidLeaf = 0;
constexpr std::int32_t s_EmptyLeaf = 1;

//The height of the world's walls around the pool when they rise above the water.
constexpr float s_WallTop = 8.0f;

//The vertices and triangles of the pool pushed: its top's four corners stay, its waterline's four get copies that
//move, its bottom's four move; each of the top's four edges gets a strip of two triangles.
constexpr std::size_t s_PoolCorners     = 8;
constexpr std::size_t s_WaterlineCopies = 4;
constexpr std::size_t s_PoolTriangles   = 12;
constexpr std::size_t s_StripTriangles  = 8;
constexpr std::size_t s_PushedVertices  = s_PoolCorners + s_WaterlineCopies;
constexpr std::size_t s_PushedTriangles = s_PoolTriangles + s_StripTriangles;

//How near a pushed vertex must be to where it is expected: the offsets are solved, not exact.
constexpr double s_PositionTolerance = BSPWaterLengthEpsilon;

//A rectangle: center plus or minus the half extents u and v, wound counterclockwise seen along u x v.
static std::vector<Vector3d> MakeRectangle(const Vector3d& center, const Vector3d& u, const Vector3d& v)
{
    return {center - u - v, center + u - v, center + u + v, center - u + v};
}

//The rectangle [minX, maxX] x [minY, maxY] at height z, counterclockwise seen from above.
static std::vector<Vector3d> MakeLevelRectangle(double minX, double maxX, double minY, double maxY, double z)
{
    return {{minX, minY, z}, {maxX, minY, z}, {maxX, maxY, z}, {minX, maxY, z}};
}

//A face of a shell.
static BSPWaterBoundaryFace MakeFace(BSPWaterFaceKind kind, std::uint32_t plane, const Vector3d& outward, std::vector<Vector3d> vertices)
{
    return {kind, plane, outward, std::move(vertices)};
}

//A face of the kind on the axis-aligned rectangle from mins to maxs, flat along the axis outward points along.
static BSPWaterBoundaryFace MakeFlatFace(BSPWaterFaceKind kind, std::uint32_t plane, const Vector3d& outward, const Vector3d& mins, const Vector3d& maxs)
{
    const auto center = (mins + maxs) * 0.5;
    const auto half   = (maxs - mins) * 0.5;

    const Vector3d x{half.x, 0, 0};
    const Vector3d y{0, half.y, 0};
    const Vector3d z{0, 0, half.z};

    if (outward.x != 0)
        return MakeFace(kind, plane, outward, MakeRectangle(center, y, z));

    if (outward.y != 0)
        return MakeFace(kind, plane, outward, MakeRectangle(center, x, z));

    return MakeFace(kind, plane, outward, MakeRectangle(center, x, y));
}

//The pool's shell: its top an air face, its other sides solid.
static BSPWaterBodyShell MakePoolShell()
{
    const double c = s_HalfWidth;

    BSPWaterBodyShell shell;
    shell.faces = {
        MakeFlatFace(BSPWaterFaceKind::Air, s_TopPlane, {0, 0, 1}, {-c, -c, 0}, {c, c, 0}),
        MakeFlatFace(BSPWaterFaceKind::Solid, s_BottomPlane, {0, 0, -1}, {-c, -c, -s_Depth}, {c, c, -s_Depth}),
        MakeFlatFace(BSPWaterFaceKind::Solid, s_EastPlane, {1, 0, 0}, {c, -c, -s_Depth}, {c, c, 0}),
        MakeFlatFace(BSPWaterFaceKind::Solid, s_WestPlane, {-1, 0, 0}, {-c, -c, -s_Depth}, {-c, c, 0}),
        MakeFlatFace(BSPWaterFaceKind::Solid, s_NorthPlane, {0, 1, 0}, {-c, c, -s_Depth}, {c, c, 0}),
        MakeFlatFace(BSPWaterFaceKind::Solid, s_SouthPlane, {0, -1, 0}, {-c, -c, -s_Depth}, {c, -c, 0}),
    };

    return shell;
}

//The turbulent face over the pool's top.
static BSPTurbulentFace MakeTopFace()
{
    return {s_TopFace, s_TopPlane, {0, 0, 1}, MakeLevelRectangle(-s_HalfWidth, s_HalfWidth, -s_HalfWidth, s_HalfWidth, 0)};
}

//A matched surface that takes the face facing out.
static BSPWaterBodySurface MakeSurface(const BSPTurbulentFace& face)
{
    BSPWaterBodySurface       surface;
    const BSPWaterSurfaceFace taken{face.face, true};
    surface.faces.push_back(taken);

    return surface;
}

//The world's placement of its own water.
static BSPWaterPlacement MakeWorldPlacement()
{
    BSPWaterPlacement placement;
    placement.contents = BSPContentsWater;

    return placement;
}

//The world's hull 0 around the pool: solid around [-s_HalfWidth, s_HalfWidth]^2 x [-s_Depth, wallTop], empty above
//wallTop and in the pool. When eastThickness is above 0, the solid east of the pool ends that far from it.
static BSPPointHull MakePoolHull(float wallTop, float eastThickness)
{
    constexpr std::int32_t s_RootNode   = 0;
    constexpr std::int32_t s_EastNode   = 1;
    constexpr std::int32_t s_WestNode   = 2;
    constexpr std::int32_t s_NorthNode  = 3;
    constexpr std::int32_t s_SouthNode  = 4;
    constexpr std::int32_t s_BottomNode = 5;
    constexpr std::int32_t s_OuterNode  = 6;

    const auto  solid = GetBSPLeafChild(s_SolidLeaf);
    const auto  empty = GetBSPLeafChild(s_EmptyLeaf);
    const float c     = static_cast<float>(s_HalfWidth);

    BSPPointHull hull;
    hull.planes = {
        {{0, 0, 1}, wallTop, s_PlaneZ},
        {{1, 0, 0}, c, s_PlaneX},
        {{1, 0, 0}, -c, s_PlaneX},
        {{0, 1, 0}, c, s_PlaneY},
        {{0, 1, 0}, -c, s_PlaneY},
        {{0, 0, 1}, static_cast<float>(-s_Depth), s_PlaneZ},
        {{1, 0, 0}, c + eastThickness, s_PlaneX},
    };

    const auto east = eastThickness > 0 ? s_OuterNode : solid;

    hull.nodes = {
        {static_cast<std::uint32_t>(s_RootNode), {empty, s_EastNode}},
        {static_cast<std::uint32_t>(s_EastNode), {east, s_WestNode}},
        {static_cast<std::uint32_t>(s_WestNode), {s_NorthNode, solid}},
        {static_cast<std::uint32_t>(s_NorthNode), {solid, s_SouthNode}},
        {static_cast<std::uint32_t>(s_SouthNode), {s_BottomNode, solid}},
        {static_cast<std::uint32_t>(s_BottomNode), {empty, solid}},
        {static_cast<std::uint32_t>(s_OuterNode), {empty, solid}},
    };

    hull.leafContents = {BSPContentsSolid, BSPContentsEmpty};
    hull.headNodes    = {s_RootNode};

    return hull;
}

//A world's hull 0 that is solid everywhere.
static BSPPointHull MakeSolidHull()
{
    const auto solid = GetBSPLeafChild(s_SolidLeaf);

    BSPPointHull hull;
    hull.planes       = {{{0, 0, 1}, 0.0f, s_PlaneZ}};
    hull.nodes        = {{0, {solid, solid}}};
    hull.leafContents = {BSPContentsSolid, BSPContentsEmpty};
    hull.headNodes    = {0};

    return hull;
}

//The body welded and pushed within the budget.
struct PushFixture
{
    BSPWaterMeshes welded;
    BSPWaterMeshes pushed;
};

static PushFixture WeldAndPush(const BSPWaterBodyShell& shell, const BSPWaterBodySurface& surface, const std::vector<BSPTurbulentFace>& faces, const BSPPointHull& hull, const BSPWaterBudget& budget)
{
    PushFixture fixture;
    fixture.welded = WeldWaterBodyMeshes({shell}, {surface}, faces);
    Require(fixture.welded.bWithinBudget && fixture.welded.bodies.front().result == BSPWaterMeshResult::Closed, "the body welds closed");

    fixture.pushed = PushWaterBodyMeshes(fixture.welded, {shell}, {surface}, faces, hull, MakeWorldPlacement(), budget);

    return fixture;
}

//The pool, with a turbulent face over its top, pushed in the hull.
static BSPWaterBodyMesh PushPool(const BSPWaterBodyShell& shell, const BSPPointHull& hull)
{
    const auto top    = MakeTopFace();
    auto       pushed = WeldAndPush(shell, MakeSurface(top), {top}, hull, {}).pushed;
    Require(pushed.bWithinBudget && pushed.bodies.size() == 1, "the default budget pushes the body");

    return std::move(pushed.bodies.front());
}

//Whether the mesh has a vertex within s_PositionTolerance of the point along each axis.
static bool HasVertex(const BSPWaterBodyMesh& mesh, const Vector3d& point)
{
    for (const auto& vertex : mesh.vertices)
    {
        const bool bNear = std::fabs(vertex.x - point.x) <= s_PositionTolerance && std::fabs(vertex.y - point.y) <= s_PositionTolerance && std::fabs(vertex.z - point.z) <= s_PositionTolerance;

        if (bNear)
            return true;
    }

    return false;
}

//Whether the mesh has a vertex near each of the four corners (+-reach, +-reach) at height z.
static bool HasCorners(const BSPWaterBodyMesh& mesh, double reach, double z)
{
    for (const double x : {-reach, reach})
    {
        for (const double y : {-reach, reach})
        {
            if (!HasVertex(mesh, {x, y, z}))
                return false;
        }
    }

    return true;
}

//A pool in walls that rise above the water: the walls and the bottom move straight back by the full distance, the
//top stays, and the strips from it continue its plane into the walls.
static void TestPool()
{
    const auto mesh  = PushPool(MakePoolShell(), MakePoolHull(s_WallTop, 0));
    const auto reach = s_HalfWidth + BSPWaterPushDistance;

    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == BSPWaterPushDistance && !mesh.bSlopedWaterline, "the pool is pushed the full distance, its strips level");
    Require(mesh.vertices.size() == s_PushedVertices && mesh.triangles.size() == s_PushedTriangles, "the waterline's vertices get copies, and each of the top's edges a strip");
    Require(HasCorners(mesh, s_HalfWidth, 0), "the top's corners stay");
    Require(HasCorners(mesh, reach, 0), "the waterline's copies move straight back, level with the top");
    Require(HasCorners(mesh, reach, -s_Depth - BSPWaterPushDistance), "the bottom's corners move to the mitre of the walls and the bottom");
}

//A pool whose ground is level with the water: no solid rises over the level strips, so the strips slope down at 45
//degrees into the walls.
static void TestLevelGround()
{
    const auto mesh  = PushPool(MakePoolShell(), MakePoolHull(0, 0));
    const auto reach = s_HalfWidth + BSPWaterPushDistance;

    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == BSPWaterPushDistance && mesh.bSlopedWaterline, "the pool in level ground is pushed the full distance, its strips sloped");
    Require(HasCorners(mesh, reach, -BSPWaterPushDistance), "the waterline's copies move back and down by the distance");
}

//A pool whose east wall is one unit thick: pushed half a unit, as deep again stays within the wall.
static void TestThinWall()
{
    constexpr float s_Thickness = 1.0f;

    const auto mesh = PushPool(MakePoolShell(), MakePoolHull(s_WallTop, s_Thickness));
    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == s_Thickness / 2, "a pool by a thin wall is pushed half its thickness");
}

//A pool whose east wall is thinner than twice the least distance: it cannot be pushed, and keeps its welded mesh.
static void TestTooThinWall()
{
    constexpr float s_Thickness = static_cast<float>(BSPWaterMinPushDistance * 1.5);

    const auto mesh = PushPool(MakePoolShell(), MakePoolHull(s_WallTop, s_Thickness));
    Require(mesh.result == BSPWaterMeshResult::Exposed && mesh.pushDistance == 0, "a pool by a wall too thin is exposed");
    Require(mesh.vertices.size() == s_PoolCorners && mesh.triangles.size() == s_PoolTriangles, "an exposed body keeps its welded mesh");
}

//A pool whose east side is solid to the south and another body's liquid to the north: the liquid part stays, and so do
//the vertices where the solid part meets it, pinned, so no strip stands in the other liquid; the solid part tapers to
//them, and the rest moves.
static void TestLiquidSide()
{
    const double c     = s_HalfWidth;
    auto         shell = MakePoolShell();

    shell.faces[2] = MakeFlatFace(BSPWaterFaceKind::Solid, s_EastPlane, {1, 0, 0}, {c, -c, -s_Depth}, {c, 0, 0});
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Liquid, s_EastPlane, {1, 0, 0}, {c, 0, -s_Depth}, {c, c, 0}));

    const auto mesh  = PushPool(shell, MakePoolHull(s_WallTop, 0));
    const auto reach = c + BSPWaterPushDistance;

    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == BSPWaterPushDistance, "the pool with a liquid side is pushed the full distance");
    Require(HasVertex(mesh, {c, c, 0}) && HasVertex(mesh, {c, 0, 0}) && HasVertex(mesh, {c, 0, -s_Depth}) && HasVertex(mesh, {c, c, -s_Depth}), "the liquid part's corners stay");
    Require(!HasVertex(mesh, {reach, 0, 0}) && !HasVertex(mesh, {reach, 0, -reach}) && !HasVertex(mesh, {c, reach, 0}), "the vertices on the liquid part's edge get no moved copies");
    Require(HasVertex(mesh, {reach, -reach, 0}) && HasVertex(mesh, {reach, -reach, -reach}), "the solid part's far corners move to the mitre");

    for (const auto& vertex : mesh.vertices)
    {
        const bool bBesideLiquid = vertex.y > s_PositionTolerance && vertex.x > c + s_PositionTolerance;
        Require(!bBesideLiquid, "no vertex moves into the other liquid beyond the liquid part");
    }
}

//A body in solid everywhere whose top is air over its west half and a ceiling flush with it over its east half: the
//vertices where the ceiling meets the air stay, pinned, as no strip can stand square to the plane against the air; the
//ceiling's far corners move up into the solid.
static void TestFlushCeiling()
{
    const double c     = s_HalfWidth;
    auto         shell = MakePoolShell();

    shell.faces[0] = MakeFlatFace(BSPWaterFaceKind::Air, s_TopPlane, {0, 0, 1}, {-c, -c, 0}, {0, c, 0});
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, s_TopPlane, {0, 0, 1}, {0, -c, 0}, {c, c, 0}));

    BSPWaterBodySurface invisible;
    invisible.bInvisible = true;

    const auto pushed = WeldAndPush(shell, invisible, {}, MakeSolidHull(), {}).pushed;
    Require(pushed.bWithinBudget, "the default budget pushes the body under the ceiling");

    const auto& mesh  = pushed.bodies.front();
    const auto  reach = c + BSPWaterPushDistance;

    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == BSPWaterPushDistance, "the body under the ceiling is pushed the full distance");
    Require(HasVertex(mesh, {0, c, 0}) && HasVertex(mesh, {0, -c, 0}), "the vertices where the ceiling meets the air stay");
    Require(!HasVertex(mesh, {0, reach, BSPWaterPushDistance}) && !HasVertex(mesh, {0, -reach, BSPWaterPushDistance}), "they get no copies moved up");
    Require(HasVertex(mesh, {reach, reach, BSPWaterPushDistance}) && HasVertex(mesh, {reach, -reach, BSPWaterPushDistance}), "the ceiling's far corners move up into the corner of the solid");
}

//A pool whose east wall's solid starts a little east of the shell's east face: a gap no wider than the weld distance
//is the rounding of the map's faces and the pool is pushed the full distance; a wider gap is in the map, and leaves the
//pool exposed.
static void TestStrayWall()
{
    constexpr float       s_NarrowGap      = static_cast<float>(BSPWaterWeldTolerances * BSPWaterVertexRounding / 2);
    constexpr float       s_WideGap        = static_cast<float>(BSPWaterWeldTolerances * BSPWaterVertexRounding * 2);
    constexpr std::size_t s_EastPlaneIndex = 1;

    for (const float gap : {s_NarrowGap, s_WideGap})
    {
        auto hull = MakePoolHull(s_WallTop, 0);
        hull.planes[s_EastPlaneIndex].dist += gap;

        const auto mesh = PushPool(MakePoolShell(), hull);

        if (gap == s_NarrowGap)
        {
            Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == BSPWaterPushDistance, "a gap within the weld distance is pushed over");
        }
        else
        {
            Require(mesh.result == BSPWaterMeshResult::Exposed, "a gap wider than the weld distance leaves the pool exposed");
        }
    }
}

//A body around a slot of solid narrower than twice the distance, in solid everywhere: pushed into the slot from both
//sides, the slot's end would turn over, so the distance halves until both sides fit.
static void TestNarrowSlot()
{
    constexpr double s_SlotWidth = 0.75;

    const double c = s_HalfWidth;
    const double t = s_SlotWidth;
    const double d = s_Depth;

    std::uint32_t     plane = 0;
    BSPWaterBodyShell shell;

    for (const double z : {0.0, -d})
    {
        const auto kind = z == 0 ? BSPWaterFaceKind::Air : BSPWaterFaceKind::Solid;
        const auto up   = z == 0 ? 1.0 : -1.0;
        shell.faces.push_back(MakeFlatFace(kind, plane, {0, 0, up}, {-c, -c, z}, {0, c, z}));
        shell.faces.push_back(MakeFlatFace(kind, plane, {0, 0, up}, {t, -c, z}, {c, c, z}));
        shell.faces.push_back(MakeFlatFace(kind, plane++, {0, 0, up}, {0, -c, z}, {t, 0, z}));
    }

    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane++, {1, 0, 0}, {c, -c, -d}, {c, c, 0}));
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane++, {-1, 0, 0}, {-c, -c, -d}, {-c, c, 0}));
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane++, {0, -1, 0}, {-c, -c, -d}, {c, -c, 0}));
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane, {0, 1, 0}, {-c, c, -d}, {0, c, 0}));
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane++, {0, 1, 0}, {t, c, -d}, {c, c, 0}));
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane++, {1, 0, 0}, {0, 0, -d}, {0, c, 0}));
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane++, {-1, 0, 0}, {t, 0, -d}, {t, c, 0}));
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane++, {0, 1, 0}, {0, 0, -d}, {t, 0, 0}));

    BSPWaterBodySurface invisible;
    invisible.bInvisible = true;

    const auto pushed = WeldAndPush(shell, invisible, {}, MakeSolidHull(), {}).pushed;
    Require(pushed.bWithinBudget, "the default budget pushes the body around the slot");

    const auto& mesh     = pushed.bodies.front();
    const auto  expected = BSPWaterPushDistance / 4;
    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == expected, "the slot's sides fit at a quarter of the distance");
}

//A body that is not closed stays as it is, a body without solid faces stays where it is, closed, and so does one whose
//solid faces are all pinned.
static void TestUnpushedBodies()
{
    const auto top   = MakeTopFace();
    const auto shell = MakePoolShell();

    BSPWaterBodySurface unmatched;
    unmatched.bUncovered = true;

    const auto welded = WeldWaterBodyMeshes({shell}, {unmatched}, {top});
    const auto pushed = PushWaterBodyMeshes(welded, {shell}, {unmatched}, {top}, MakePoolHull(s_WallTop, 0), MakeWorldPlacement());
    Require(pushed.bWithinBudget && pushed.bodies.front().result == BSPWaterMeshResult::Unmatched, "an unmatched body stays unmatched");

    auto airShell = MakePoolShell();

    for (auto& face : airShell.faces)
        face.kind = BSPWaterFaceKind::Liquid;

    airShell.faces.front().kind = BSPWaterFaceKind::Air;

    const auto mesh = PushPool(airShell, MakePoolHull(s_WallTop, 0));
    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == 0 && mesh.vertices.size() == s_PoolCorners, "a body of liquid sides stays where it is");

    //A solid bottom between liquid sides: each of its vertices is pinned, so it stays, though it counts as pushed.
    auto bottomShell                      = airShell;
    bottomShell.faces[s_BottomPlane].kind = BSPWaterFaceKind::Solid;

    const auto pinned = PushPool(bottomShell, MakePoolHull(s_WallTop, 0));
    Require(pinned.result == BSPWaterMeshResult::Closed && pinned.vertices.size() == s_PoolCorners && pinned.triangles.size() == s_PoolTriangles, "a solid bottom between liquid sides stays where it is, pinned");
    Require(HasCorners(pinned, s_HalfWidth, -s_Depth), "the pinned bottom's corners stay");
}

//Triangles cross when each passes through the other by more than BSPWaterLengthEpsilon; touching, lying in one plane
//or passing within it of each other is not crossing.
static void TestCrossingTriangles()
{
    constexpr double s_Size = 4.0;

    const std::array<Vector3d, BSPTriangleCorners> level{Vector3d{-s_Size, -s_Size, 0}, Vector3d{s_Size, -s_Size, 0}, Vector3d{0, s_Size, 0}};
    const std::array<Vector3d, BSPTriangleCorners> upright{Vector3d{0, 0, -s_Size}, Vector3d{0, 0, s_Size}, Vector3d{s_Size, 0, 0}};
    Require(DoTrianglesCross(level, upright) && DoTrianglesCross(upright, level), "an upright triangle through a level one crosses it");

    const std::array<Vector3d, BSPTriangleCorners> standing{Vector3d{0, 0, 0}, Vector3d{0, 0, s_Size}, Vector3d{s_Size, 0, s_Size}};
    Require(!DoTrianglesCross(level, standing), "a triangle standing on another touches it");

    const double                                   near = BSPWaterLengthEpsilon / 2;
    const std::array<Vector3d, BSPTriangleCorners> grazing{Vector3d{0, 0, -near}, Vector3d{0, 0, s_Size}, Vector3d{s_Size, 0, s_Size}};
    Require(!DoTrianglesCross(level, grazing), "a triangle through another by less than the epsilon touches it");

    const std::array<Vector3d, BSPTriangleCorners> above{Vector3d{-s_Size, -s_Size, s_Size}, Vector3d{s_Size, -s_Size, s_Size}, Vector3d{0, s_Size, s_Size}};
    const std::array<Vector3d, BSPTriangleCorners> shifted{Vector3d{0, -s_Size, 0}, Vector3d{s_Size, s_Size, 0}, Vector3d{-s_Size, s_Size, 0}};
    Require(!DoTrianglesCross(level, above) && !DoTrianglesCross(level, shifted), "parallel triangles, apart or in one plane, do not cross");

    const std::array<Vector3d, BSPTriangleCorners> beside{Vector3d{2 * s_Size, 0, -s_Size}, Vector3d{2 * s_Size, 0, s_Size}, Vector3d{3 * s_Size, 0, 0}};
    Require(!DoTrianglesCross(level, beside), "a triangle through the other's plane beside it does not cross it");
}

//The budget's boundaries are exact to the unit: the work and the held vertices pushing the pool spends are enough,
//a unit less of either is not, and the welded meshes then stand.
static void TestPushBudget()
{
    const auto top   = MakeTopFace();
    const auto shell = MakePoolShell();
    const auto hull  = MakePoolHull(s_WallTop, 0);

    const auto exact = WeldAndPush(shell, MakeSurface(top), {top}, hull, {}).pushed;
    Require(exact.bWithinBudget && exact.work > 0 && exact.peakHeldVertices > 0, "pushing the pool spends work and holds vertices");

    BSPWaterBudget budget;
    budget.maxWork = exact.work;
    Require(WeldAndPush(shell, MakeSurface(top), {top}, hull, budget).pushed.bWithinBudget, "a work budget of exactly the work pushes the pool");

    budget.maxWork      = exact.work - 1;
    const auto overWork = WeldAndPush(shell, MakeSurface(top), {top}, hull, budget).pushed;
    Require(!overWork.bWithinBudget && overWork.bodies.empty(), "a unit less work than needed pushes nothing");

    budget                 = {};
    budget.maxHeldVertices = exact.peakHeldVertices;
    Require(WeldAndPush(shell, MakeSurface(top), {top}, hull, budget).pushed.bWithinBudget, "a held vertex budget of exactly the peak pushes the pool");

    budget.maxHeldVertices = exact.peakHeldVertices - 1;
    const auto overHeld    = WeldAndPush(shell, MakeSurface(top), {top}, hull, budget).pushed;
    Require(!overHeld.bWithinBudget && overHeld.bodies.empty(), "a vertex less than the peak pushes nothing");
}

int main()
{
    TestPool();
    TestLevelGround();
    TestThinWall();
    TestTooThinWall();
    TestLiquidSide();
    TestFlushCeiling();
    TestStrayWall();
    TestNarrowSlot();
    TestUnpushedBodies();
    TestCrossingTriangles();
    TestPushBudget();

    std::cout << "UtilGoldSrcAssetConverter water push tests passed\n";

    return EXIT_SUCCESS;
}
