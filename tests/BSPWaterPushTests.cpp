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

//Where the pool's walls and bottom are pushed the full distance to.
constexpr double s_PushedHalfWidth = s_HalfWidth + BSPWaterPushDistance;

//The plane types of the axial planes along X, Y and Z, and of a plane nearest Z but not axial.
constexpr std::int32_t s_PlaneX    = 0;
constexpr std::int32_t s_PlaneY    = 1;
constexpr std::int32_t s_PlaneZ    = 2;
constexpr std::int32_t s_PlaneAnyZ = BSPAxialPlaneTypes + s_PlaneZ;

//The pool's BSP planes, one per side, numbered as the shell's faces name them; the shell's faces are in this order.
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

//The nodes of the pool's hull (MakePoolHull), and the planes they split by, in the hull's planes.
constexpr std::int32_t  s_RootNode         = 0;
constexpr std::int32_t  s_EastNode         = 1;
constexpr std::int32_t  s_WestNode         = 2;
constexpr std::int32_t  s_NorthNode        = 3;
constexpr std::int32_t  s_SouthNode        = 4;
constexpr std::int32_t  s_BottomNode       = 5;
constexpr std::int32_t  s_OuterNode        = 6;
constexpr std::uint32_t s_WallTopHullPlane = 0;
constexpr std::uint32_t s_EastHullPlane    = 1;
constexpr std::uint32_t s_WestHullPlane    = 2;
constexpr std::uint32_t s_NorthHullPlane   = 3;
constexpr std::uint32_t s_SouthHullPlane   = 4;
constexpr std::uint32_t s_BottomHullPlane  = 5;
constexpr std::uint32_t s_OuterHullPlane   = 6;

//The height of the world's walls around the pool when they rise above the water.
constexpr float s_WallTop = 8.0f;

//The vertices and triangles of the pool pushed: its top's four corners stay, its waterline's four get copies that
//move, its bottom's four move; each of the top's four edges gets a strip of two triangles.
constexpr std::size_t s_PoolCorners       = 8;
constexpr std::size_t s_WaterlineCopies   = 4;
constexpr std::size_t s_PoolTriangles     = 12;
constexpr std::size_t s_TopEdges          = 4;
constexpr std::size_t s_TrianglesPerStrip = 2;
constexpr std::size_t s_StripTriangles    = s_TopEdges * s_TrianglesPerStrip;
constexpr std::size_t s_PushedVertices    = s_PoolCorners + s_WaterlineCopies;
constexpr std::size_t s_PushedTriangles   = s_PoolTriangles + s_StripTriangles;

//How near a pushed vertex must be to where it is expected: the offsets are solved, not exact.
constexpr double s_PositionTolerance = BSPWaterLengthEpsilon;

//The distance after a number of halvings from the first.
static double GetHalvedDistance(int halvings)
{
    constexpr double s_Halving = 2.0;

    double distance = BSPWaterPushDistance;

    for (int i = 0; i < halvings; ++i)
        distance /= s_Halving;

    return distance;
}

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
    constexpr double s_Half = 0.5;

    const auto center = (mins + maxs) * s_Half;
    const auto half   = (maxs - mins) * s_Half;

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

//A matched surface of a body without turbulent faces: its air faces are its top.
static BSPWaterBodySurface MakeInvisibleSurface()
{
    BSPWaterBodySurface surface;
    surface.bInvisible = true;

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
        {s_WallTopHullPlane, {empty, s_EastNode}},
        {s_EastHullPlane, {east, s_WestNode}},
        {s_WestHullPlane, {s_NorthNode, solid}},
        {s_NorthHullPlane, {solid, s_SouthNode}},
        {s_SouthHullPlane, {s_BottomNode, solid}},
        {s_BottomHullPlane, {empty, solid}},
        {s_OuterHullPlane, {empty, solid}},
    };

    hull.leafContents = {BSPContentsSolid, BSPContentsEmpty};
    hull.headNodes    = {s_RootNode};

    return hull;
}

//Adds a node splitting by the plane to the hull, its children front and back, and returns its index.
static std::int32_t AddNode(BSPPointHull& hull, const BSPRawPlane& plane, std::int32_t front, std::int32_t back)
{
    hull.planes.push_back(plane);
    hull.nodes.push_back({static_cast<std::uint32_t>(hull.planes.size() - 1), {front, back}});

    return static_cast<std::int32_t>(hull.nodes.size() - 1);
}

//A world's hull 0 that is solid everywhere.
static BSPPointHull MakeSolidHull()
{
    constexpr std::uint32_t s_OnlyPlane = 0;
    constexpr float         s_OnlyDist  = 0.0f;

    const auto solid = GetBSPLeafChild(s_SolidLeaf);

    BSPPointHull hull;
    hull.planes       = {{{0, 0, 1}, s_OnlyDist, s_PlaneZ}};
    hull.nodes        = {{s_OnlyPlane, {solid, solid}}};
    hull.leafContents = {BSPContentsSolid, BSPContentsEmpty};
    hull.headNodes    = {s_RootNode};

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

//The body without turbulent faces pushed in the hull.
static BSPWaterBodyMesh PushInvisible(const BSPWaterBodyShell& shell, const BSPPointHull& hull)
{
    auto pushed = WeldAndPush(shell, MakeInvisibleSurface(), {}, hull, {}).pushed;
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
    const auto mesh = PushPool(MakePoolShell(), MakePoolHull(s_WallTop, 0));

    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == BSPWaterPushDistance && !mesh.bSlopedWaterline, "the pool is pushed the full distance, its strips level");
    Require(mesh.vertices.size() == s_PushedVertices && mesh.triangles.size() == s_PushedTriangles, "the waterline's vertices get copies, and each of the top's edges a strip");
    Require(HasCorners(mesh, s_HalfWidth, 0), "the top's corners stay");
    Require(HasCorners(mesh, s_PushedHalfWidth, 0), "the waterline's copies move straight back, level with the top");
    Require(HasCorners(mesh, s_PushedHalfWidth, -s_Depth - BSPWaterPushDistance), "the bottom's corners move to the mitre of the walls and the bottom");
}

//A pool whose ground is level with the water: no solid rises over the level strips, so the strips slope down at 45
//degrees into the walls.
static void TestLevelGround()
{
    const auto mesh = PushPool(MakePoolShell(), MakePoolHull(0, 0));

    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == BSPWaterPushDistance && mesh.bSlopedWaterline, "the pool in level ground is pushed the full distance, its strips sloped");
    Require(HasCorners(mesh, s_PushedHalfWidth, -BSPWaterPushDistance), "the waterline's copies move back and down by the distance");
}

//A pool whose east bank falls gently away from the waterline: the level push reaches over the bank, where its hull
//fails before the strips are checked, and the sloped strips fit at the full distance.
static void TestFallingBank()
{
    //How far the bank falls for each unit east of the pool.
    constexpr float s_BankFall = 0.1f;

    const float c     = static_cast<float>(s_HalfWidth);
    const auto  solid = GetBSPLeafChild(s_SolidLeaf);
    const auto  empty = GetBSPLeafChild(s_EmptyLeaf);

    auto       hull = MakePoolHull(s_WallTop, 0);
    const auto bank = AddNode(hull, {{s_BankFall, 0, 1}, s_BankFall * c, s_PlaneAnyZ}, empty, solid);

    hull.nodes[s_EastNode].children[BSPFrontChild] = bank;

    const auto mesh = PushPool(MakePoolShell(), hull);
    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == BSPWaterPushDistance && mesh.bSlopedWaterline, "the pool by a falling bank is pushed the full distance, its strips sloped");
}

//A pool whose east wall is one unit thick: pushed a quarter unit. At half a unit, the hull as deep again would reach
//the wall's far side, where a body beyond it pushed as far would meet this one.
static void TestThinWall()
{
    constexpr float s_Thickness        = 1.0f;
    constexpr int   s_ThinWallHalvings = 2;

    const auto mesh = PushPool(MakePoolShell(), MakePoolHull(s_WallTop, s_Thickness));
    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == GetHalvedDistance(s_ThinWallHalvings), "a pool by a wall one unit thick is pushed a quarter unit");
}

//A pool whose east wall is thinner than twice the least distance: it cannot be pushed, and keeps its welded mesh.
static void TestTooThinWall()
{
    //The wall's thickness in times the least distance: more than it, less than twice it.
    constexpr double s_ThicknessShare = 1.5;
    constexpr float  s_Thickness      = static_cast<float>(BSPWaterMinPushDistance * s_ThicknessShare);

    const auto mesh = PushPool(MakePoolShell(), MakePoolHull(s_WallTop, s_Thickness));
    Require(mesh.result == BSPWaterMeshResult::Exposed && mesh.pushDistance == 0, "a pool by a wall too thin is exposed");
    Require(mesh.vertices.size() == s_PoolCorners && mesh.triangles.size() == s_PoolTriangles, "an exposed body keeps its welded mesh");
}

//A pool whose east side is solid to the south and another body's liquid to the north: the liquid part stays, and so do
//the vertices where the solid part meets it, pinned, so no strip stands in the other liquid; the solid part tapers to
//them, and the rest moves.
static void TestLiquidSide()
{
    const double halfWidth = s_HalfWidth;
    auto         shell     = MakePoolShell();

    shell.faces[s_EastPlane] = MakeFlatFace(BSPWaterFaceKind::Solid, s_EastPlane, {1, 0, 0}, {halfWidth, -halfWidth, -s_Depth}, {halfWidth, 0, 0});
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Liquid, s_EastPlane, {1, 0, 0}, {halfWidth, 0, -s_Depth}, {halfWidth, halfWidth, 0}));

    const auto mesh  = PushPool(shell, MakePoolHull(s_WallTop, 0));
    const auto reach = s_PushedHalfWidth;

    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == BSPWaterPushDistance, "the pool with a liquid side is pushed the full distance");
    Require(HasVertex(mesh, {halfWidth, halfWidth, 0}) && HasVertex(mesh, {halfWidth, 0, 0}) && HasVertex(mesh, {halfWidth, 0, -s_Depth}) && HasVertex(mesh, {halfWidth, halfWidth, -s_Depth}), "the liquid part's corners stay");
    Require(!HasVertex(mesh, {reach, 0, 0}) && !HasVertex(mesh, {reach, 0, -reach}) && !HasVertex(mesh, {halfWidth, reach, 0}), "the vertices on the liquid part's edge get no moved copies");
    Require(HasVertex(mesh, {reach, -reach, 0}) && HasVertex(mesh, {reach, -reach, -reach}), "the solid part's far corners move to the mitre");

    for (const auto& vertex : mesh.vertices)
    {
        const bool bBesideLiquid = vertex.y > s_PositionTolerance && vertex.x > halfWidth + s_PositionTolerance;
        Require(!bBesideLiquid, "no vertex moves into the other liquid beyond the liquid part");
    }
}

//A body in solid everywhere whose top is air over its west half and a ceiling flush with it over its east half: the
//vertices where the ceiling meets the air stay, pinned, as no strip could continue the air's plane from the ceiling;
//the ceiling's far corners move up into the solid.
static void TestFlushCeiling()
{
    const double halfWidth = s_HalfWidth;
    auto         shell     = MakePoolShell();

    shell.faces[s_TopPlane] = MakeFlatFace(BSPWaterFaceKind::Air, s_TopPlane, {0, 0, 1}, {-halfWidth, -halfWidth, 0}, {0, halfWidth, 0});
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, s_TopPlane, {0, 0, 1}, {0, -halfWidth, 0}, {halfWidth, halfWidth, 0}));

    const auto mesh  = PushInvisible(shell, MakeSolidHull());
    const auto reach = s_PushedHalfWidth;

    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == BSPWaterPushDistance, "the body under the ceiling is pushed the full distance");
    Require(HasVertex(mesh, {0, halfWidth, 0}) && HasVertex(mesh, {0, -halfWidth, 0}), "the vertices where the ceiling meets the air stay");
    Require(!HasVertex(mesh, {0, reach, BSPWaterPushDistance}) && !HasVertex(mesh, {0, -reach, BSPWaterPushDistance}), "they get no copies moved up");
    Require(HasVertex(mesh, {reach, reach, BSPWaterPushDistance}) && HasVertex(mesh, {reach, -reach, BSPWaterPushDistance}), "the ceiling's far corners move up into the corner of the solid");
}

//A pool whose east wall's solid starts a little east of the shell's east face: a gap no wider than the weld distance
//is the rounding of the map's faces and the pool is pushed the full distance; a wider gap is in the map, and leaves the
//pool exposed.
static void TestStrayWall()
{
    constexpr float s_NarrowGap = static_cast<float>(BSPWaterWeldTolerances * BSPWaterVertexRounding / 2);
    constexpr float s_WideGap   = static_cast<float>(BSPWaterWeldTolerances * BSPWaterVertexRounding * 2);

    for (const float gap : {s_NarrowGap, s_WideGap})
    {
        auto hull = MakePoolHull(s_WallTop, 0);
        hull.planes[s_EastHullPlane].dist += gap;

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

//A pool whose east wall has a crack no wider than the weld distance half a unit in, parallel to it: far from the
//shell's face, it is no rounding of it, and the pool is pushed only as far as its hulls stay short of the crack.
static void TestCrackInWall()
{
    constexpr float s_CrackDepth    = 0.5f;
    constexpr float s_CrackWidth    = static_cast<float>(BSPWaterWeldTolerances * BSPWaterVertexRounding / 2);
    constexpr int   s_CrackHalvings = 3;

    const float c     = static_cast<float>(s_HalfWidth);
    const auto  solid = GetBSPLeafChild(s_SolidLeaf);
    const auto  empty = GetBSPLeafChild(s_EmptyLeaf);

    auto       hull       = MakePoolHull(s_WallTop, 0);
    const auto crackEnd   = AddNode(hull, {{1, 0, 0}, c + s_CrackDepth + s_CrackWidth, s_PlaneX}, solid, empty);
    const auto crackStart = AddNode(hull, {{1, 0, 0}, c + s_CrackDepth, s_PlaneX}, crackEnd, solid);

    hull.nodes[s_EastNode].children[BSPFrontChild] = crackStart;

    const auto mesh = PushPool(MakePoolShell(), hull);
    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == GetHalvedDistance(s_CrackHalvings), "a crack inside the wall stops the push short of it");
}

//A body around a slot of solid narrower than twice the distance, in solid everywhere: pushed into the slot from both
//sides, the slot's end would turn over, so the distance halves until both sides fit.
static void TestNarrowSlot()
{
    constexpr double s_SlotWidth    = 0.75;
    constexpr int    s_SlotHalvings = 2;

    const double halfWidth = s_HalfWidth;
    const double slotWidth = s_SlotWidth;
    const double depth     = s_Depth;

    std::uint32_t     plane = 0;
    BSPWaterBodyShell shell;

    //The top (air) and the bottom (solid), each in three pieces around the slot: west of it, east of it, and south of
    //it across its width.
    for (const double z : {0.0, -depth})
    {
        const auto kind = z == 0 ? BSPWaterFaceKind::Air : BSPWaterFaceKind::Solid;
        const auto up   = z == 0 ? 1.0 : -1.0;
        shell.faces.push_back(MakeFlatFace(kind, plane, {0, 0, up}, {-halfWidth, -halfWidth, z}, {0, halfWidth, z}));
        shell.faces.push_back(MakeFlatFace(kind, plane, {0, 0, up}, {slotWidth, -halfWidth, z}, {halfWidth, halfWidth, z}));
        shell.faces.push_back(MakeFlatFace(kind, plane++, {0, 0, up}, {0, -halfWidth, z}, {slotWidth, 0, z}));
    }

    //The outer walls, the north wall on either side of the slot, and the slot's two sides and end.
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane++, {1, 0, 0}, {halfWidth, -halfWidth, -depth}, {halfWidth, halfWidth, 0}));
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane++, {-1, 0, 0}, {-halfWidth, -halfWidth, -depth}, {-halfWidth, halfWidth, 0}));
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane++, {0, -1, 0}, {-halfWidth, -halfWidth, -depth}, {halfWidth, -halfWidth, 0}));
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane, {0, 1, 0}, {-halfWidth, halfWidth, -depth}, {0, halfWidth, 0}));
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane++, {0, 1, 0}, {slotWidth, halfWidth, -depth}, {halfWidth, halfWidth, 0}));
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane++, {1, 0, 0}, {0, 0, -depth}, {0, halfWidth, 0}));
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane++, {-1, 0, 0}, {slotWidth, 0, -depth}, {slotWidth, halfWidth, 0}));
    shell.faces.push_back(MakeFlatFace(BSPWaterFaceKind::Solid, plane++, {0, 1, 0}, {0, 0, -depth}, {slotWidth, 0, 0}));

    const auto mesh = PushInvisible(shell, MakeSolidHull());
    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == GetHalvedDistance(s_SlotHalvings), "the slot's sides fit at a quarter of the distance");
}

//A bipyramid in solid everywhere whose waist has a notch that narrows to its mouth: pushed the full distance, the
//notch's sides cross near the mouth, and the triangles that cross share only the apex. They cross all the same, so
//the distance halves until the sides fit.
static void TestNotchCrossing()
{
    constexpr double s_Height = 40.0;

    //The waist, counterclockwise seen from above: a square with a notch from its north side, one unit wide at its
    //mouth and eight at its end.
    const std::vector<Vector3d> waist{
        {-10, -10, 0},
        {10, -10, 0},
        {10, 10, 0},
        {0.5, 10, 0},
        {4, 0, 0},
        {-4, 0, 0},
        {-0.5, 10, 0},
        {-10, 10, 0},
    };

    const Vector3d top{0, 0, s_Height};
    const Vector3d bottom{0, 0, -s_Height};

    BSPWaterBodyShell shell;
    std::uint32_t     plane = 0;

    for (std::size_t i = 0; i < waist.size(); ++i)
    {
        const auto& a = waist[i];
        const auto& b = waist[(i + 1) % waist.size()];

        for (const auto& corners : {std::vector<Vector3d>{a, b, top}, std::vector<Vector3d>{b, a, bottom}})
        {
            const auto outward = MakeUnitVector(Cross(corners[1] - corners[0], corners[2] - corners[0]));
            shell.faces.push_back(MakeFace(BSPWaterFaceKind::Solid, plane++, outward, corners));
        }
    }

    const auto mesh = PushInvisible(shell, MakeSolidHull());
    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance < BSPWaterPushDistance, "the notch's crossing sides halve the distance");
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

    auto liquidSideShell = MakePoolShell();

    for (auto& face : liquidSideShell.faces)
        face.kind = BSPWaterFaceKind::Liquid;

    liquidSideShell.faces[s_TopPlane].kind = BSPWaterFaceKind::Air;

    const auto mesh = PushPool(liquidSideShell, MakePoolHull(s_WallTop, 0));
    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.pushDistance == 0 && mesh.vertices.size() == s_PoolCorners, "a body of liquid sides stays where it is");

    //A solid bottom between liquid sides: each of its vertices is pinned, so it stays, though it counts as pushed.
    auto solidBottomShell                      = liquidSideShell;
    solidBottomShell.faces[s_BottomPlane].kind = BSPWaterFaceKind::Solid;

    const auto pinned = PushPool(solidBottomShell, MakePoolHull(s_WallTop, 0));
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

    const double                                   grazeDepth = BSPWaterLengthEpsilon / 2;
    const std::array<Vector3d, BSPTriangleCorners> grazing{Vector3d{0, 0, -grazeDepth}, Vector3d{0, 0, s_Size}, Vector3d{s_Size, 0, s_Size}};
    Require(!DoTrianglesCross(level, grazing), "a triangle through another by less than the epsilon touches it");

    const std::array<Vector3d, BSPTriangleCorners> above{Vector3d{-s_Size, -s_Size, s_Size}, Vector3d{s_Size, -s_Size, s_Size}, Vector3d{0, s_Size, s_Size}};
    const std::array<Vector3d, BSPTriangleCorners> shifted{Vector3d{0, -s_Size, 0}, Vector3d{s_Size, s_Size, 0}, Vector3d{-s_Size, s_Size, 0}};
    Require(!DoTrianglesCross(level, above) && !DoTrianglesCross(level, shifted), "parallel triangles, apart or in one plane, do not cross");

    //An upright triangle a gap east of the level one's eastmost corner, through its plane.
    const double                                   besideX = s_Size + s_Size;
    const std::array<Vector3d, BSPTriangleCorners> beside{Vector3d{besideX, 0, -s_Size}, Vector3d{besideX, 0, s_Size}, Vector3d{besideX + s_Size, 0, 0}};
    Require(!DoTrianglesCross(level, beside), "a triangle through the other's plane beside it does not cross it");

    //Two upright triangles from the level one's southwest corner along its diagonal: one into it crosses it, one away
    //from it only touches it at the corner.
    const double                                   far = s_Size + s_Size;
    const std::array<Vector3d, BSPTriangleCorners> intoCorner{Vector3d{-s_Size, -s_Size, 0}, Vector3d{s_Size, s_Size, -s_Size}, Vector3d{s_Size, s_Size, s_Size}};
    const std::array<Vector3d, BSPTriangleCorners> awayFromCorner{Vector3d{-s_Size, -s_Size, 0}, Vector3d{-far, -far, -s_Size}, Vector3d{-far, -far, s_Size}};
    Require(DoTrianglesCross(level, intoCorner), "a triangle through another from a corner they share crosses it");
    Require(!DoTrianglesCross(level, awayFromCorner), "a triangle away from another from a corner they share touches it");
}

//The budget's boundaries are exact to the unit: the work and the held vertices pushing the pool spends are enough,
//a unit less of either is not, and the welded meshes then stand.
static void TestPushBudget()
{
    const auto top   = MakeTopFace();
    const auto shell = MakePoolShell();
    const auto hull  = MakePoolHull(s_WallTop, 0);

    const auto pushWithin = [&](const BSPWaterBudget& budget) {
        return WeldAndPush(shell, MakeSurface(top), {top}, hull, budget).pushed;
    };

    const auto exact = pushWithin({});
    Require(exact.bWithinBudget && exact.work > 0 && exact.peakHeldVertices > 0, "pushing the pool spends work and holds vertices");

    BSPWaterBudget budget;
    budget.maxWork = exact.work;
    Require(pushWithin(budget).bWithinBudget, "a work budget of exactly the work pushes the pool");

    budget.maxWork      = exact.work - 1;
    const auto overWork = pushWithin(budget);
    Require(!overWork.bWithinBudget && overWork.bodies.empty(), "a unit less work than needed pushes nothing");

    budget                 = {};
    budget.maxHeldVertices = exact.peakHeldVertices;
    Require(pushWithin(budget).bWithinBudget, "a held vertex budget of exactly the peak pushes the pool");

    budget.maxHeldVertices = exact.peakHeldVertices - 1;
    const auto overHeld    = pushWithin(budget);
    Require(!overHeld.bWithinBudget && overHeld.bodies.empty(), "a vertex less than the peak pushes nothing");
}

int main()
{
    TestPool();
    TestLevelGround();
    TestFallingBank();
    TestThinWall();
    TestTooThinWall();
    TestLiquidSide();
    TestFlushCeiling();
    TestStrayWall();
    TestCrackInWall();
    TestNarrowSlot();
    TestNotchCrossing();
    TestUnpushedBodies();
    TestCrossingTriangles();
    TestPushBudget();

    std::cout << "UtilGoldSrcAssetConverter water push tests passed\n";

    return EXIT_SUCCESS;
}
