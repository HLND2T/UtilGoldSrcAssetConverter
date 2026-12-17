//Tests of the water body boundary: the faces of a body's cells that border something other than the body, split by the
//BSP into fragments of one leaf each and classified by that leaf's contents.
#include "BSPWaterGeometry.h"
#include "BSPWaterShell.h"

#include <cmath>
#include <cstdlib>
#include <iostream>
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

//The plane types of the fixtures' planes.
constexpr std::int32_t s_PlaneX    = 0;
constexpr std::int32_t s_PlaneY    = 1;
constexpr std::int32_t s_PlaneZ    = 2;
constexpr std::int32_t s_PlaneAnyX = 3;
constexpr std::int32_t s_PlaneAnyY = 4;

//The world model and its bounds, which enclose every fixture.
constexpr std::uint32_t s_WorldModel  = 0;
constexpr double        s_ModelExtent = 64.0;
constexpr double        s_ModelWidth  = 2.0 * s_ModelExtent;

//The pool, in GoldSrc units: s_PoolWidth square and s_PoolDepth deep under the water surface at z = 0, split into an
//upper and a lower cell s_PoolSplitDepth below the surface.
constexpr double s_PoolWidth      = 64.0;
constexpr double s_PoolDepth      = 32.0;
constexpr double s_PoolSplitDepth = 16.0;

//The pool's walls, and its cells, each of which has a fragment of every wall.
constexpr std::size_t s_PoolWallCount = 4;
constexpr std::size_t s_PoolCellCount = 2;

//The pool's planes: the surface, the four walls, the floor, the split between its cells, and the split of the space
//above the surface at x = 0.
constexpr std::uint32_t s_SurfacePlane = 0;
constexpr std::uint32_t s_EastPlane    = 1;
constexpr std::uint32_t s_WestPlane    = 2;
constexpr std::uint32_t s_NorthPlane   = 3;
constexpr std::uint32_t s_SouthPlane   = 4;
constexpr std::uint32_t s_FloorPlane   = 5;
constexpr std::uint32_t s_SplitPlane   = 6;
constexpr std::uint32_t s_MiddlePlane  = 7;

//The pool's nodes: the surface parts the space above, which the middle node splits, from the walls, the floor and the
//split below.
constexpr std::int32_t s_SurfaceNode = 0;
constexpr std::int32_t s_EastNode    = 1;
constexpr std::int32_t s_WestNode    = 2;
constexpr std::int32_t s_NorthNode   = 3;
constexpr std::int32_t s_SouthNode   = 4;
constexpr std::int32_t s_FloorNode   = 5;
constexpr std::int32_t s_SplitNode   = 6;
constexpr std::int32_t s_MiddleNode  = 7;

//The pool's leaves: the outside of the walls and the floor, the space above the surface east and west of x = 0, and the
//pool's upper and lower cells.
constexpr std::int32_t s_OutsideLeaf   = 0;
constexpr std::int32_t s_AboveEastLeaf = 1;
constexpr std::int32_t s_AboveWestLeaf = 2;
constexpr std::int32_t s_UpperLeaf     = 3;
constexpr std::int32_t s_LowerLeaf     = 4;

//The contents of the pool's leaves.
struct PoolContents
{
    std::int32_t outside{BSPContentsSolid};
    std::int32_t aboveEast{BSPContentsEmpty};
    std::int32_t aboveWest{BSPContentsEmpty};
    std::int32_t upper{BSPContentsWater};
    std::int32_t lower{BSPContentsWater};
};

//The oblique wall fixture: a wall on the plane s_ObliqueNormal . p = s_ObliqueDistance rises through the water surface,
//so the surface's edge against it lies on a plane that also splits the space above.
constexpr float s_ObliqueNormalX  = 0.6f;
constexpr float s_ObliqueNormalY  = 0.8f;
constexpr float s_ObliqueDistance = 32.0f;

//The oblique wall fixture's planes and nodes: the surface, the wall above and below it, and the floor.
constexpr std::uint32_t s_ObliqueSurfacePlane = 0;
constexpr std::uint32_t s_ObliqueWallPlane    = 1;
constexpr std::uint32_t s_ObliqueFloorPlane   = 2;
constexpr std::int32_t  s_ObliqueSurfaceNode  = 0;
constexpr std::int32_t  s_ObliqueAboveNode    = 1;
constexpr std::int32_t  s_ObliqueBelowNode    = 2;
constexpr std::int32_t  s_ObliqueFloorNode    = 3;

//The oblique wall fixture's leaves: the solid behind the wall and under the floor, the air above the water, and the
//water.
constexpr std::int32_t s_ObliqueSolidLeaf = 0;
constexpr std::int32_t s_ObliqueAirLeaf   = 1;
constexpr std::int32_t s_ObliqueWaterLeaf = 2;

//The oblique wall's corners on the model's bounds, (s_ModelExtent, s_ObliqueEastY) and (s_ObliqueNorthX,
//s_ModelExtent): the wall cuts the triangle beyond them out of the bounds' cross-section.
constexpr double s_ObliqueEastY  = -8.0;
constexpr double s_ObliqueNorthX = -32.0;

//The edge touch fixture: water above the surface in front of an oblique plane through the origin, and lava below it
//behind the plane, which meet only along the line where the two planes cross. Its planes, nodes and leaves.
constexpr std::uint32_t s_EdgeSurfacePlane = 0;
constexpr std::uint32_t s_EdgeObliquePlane = 1;
constexpr std::int32_t  s_EdgeSurfaceNode  = 0;
constexpr std::int32_t  s_EdgeAboveNode    = 1;
constexpr std::int32_t  s_EdgeBelowNode    = 2;
constexpr std::int32_t  s_EdgeSolidLeaf    = 0;
constexpr std::int32_t  s_EdgeWaterLeaf    = 1;
constexpr std::int32_t  s_EdgeLavaLeaf     = 2;

//The repeated split fixture: the surface at z = 0, and a split s_PoolSplitDepth below it whose plane the node on its
//back repeats, as a malformed tree may. The upper cell is in front of the split; the lower cell is behind it twice, and
//the space between the two sides of the split is a leaf of its own. Its planes, nodes and leaves.
constexpr std::uint32_t s_RepeatedSurfacePlane = 0;
constexpr std::uint32_t s_RepeatedSplitPlane   = 1;
constexpr std::int32_t  s_RepeatedSurfaceNode  = 0;
constexpr std::int32_t  s_RepeatedSplitNode    = 1;
constexpr std::int32_t  s_RepeatedAgainNode    = 2;
constexpr std::int32_t  s_RepeatedAirLeaf      = 0;
constexpr std::int32_t  s_RepeatedUpperLeaf    = 1;
constexpr std::int32_t  s_RepeatedBetweenLeaf  = 2;
constexpr std::int32_t  s_RepeatedLowerLeaf    = 3;

//The axial type fixture: a plane of type X whose stored normal is not the unit axis. The engine tests points against
//the axis, so the boundary is at x = s_AxialDistance, wherever the stored normal would put it.
constexpr float s_AxialDistance     = 32.0f;
constexpr float s_AxialScaledNormal = 2.0f;

//The near-parallel fixture: far from the origin, the root's plane x = s_NearParallelX parts water in front of it where
//y >= 0 from lava behind it where x + s_NearParallelSlope * y < s_NearParallelX. The two meet only along the line
//x = s_NearParallelX, y = 0: the solid wedge between them widens with y past the tolerance (1.28e-3 at the bounds' top,
//s_NearParallelMaxY), so they do not share a face.
constexpr float  s_NearParallelX     = 100000.0f;
constexpr float  s_NearParallelSlope = 0.00001f;
constexpr double s_NearParallelMaxY  = 128.0;

//The relative tolerance of an area: the fixtures' planes are floats, so the oblique wall is off its exact position by a
//float's precision.
constexpr double s_AreaTolerance = 1e-5;

//The tolerance of a vertex's coordinate on an axial plane.
constexpr double s_CoordinateTolerance = 1e-9;

static Vector3d MakeModelMins()
{
    return {-s_ModelExtent, -s_ModelExtent, -s_ModelExtent};
}

static Vector3d MakeModelMaxs()
{
    return {s_ModelExtent, s_ModelExtent, s_ModelExtent};
}

//The pool's hull 0: the surface's front holds the space above, split at x = 0; its back, the four walls, the floor and
//the split between the two cells, the walls' and the floor's far sides holding the outside leaf.
static BSPPointHull MakePoolHull(const PoolContents& contents)
{
    const auto halfWidth = static_cast<float>(s_PoolWidth / 2.0);

    BSPPointHull hull;

    hull.planes = {
        {{0, 0, 1}, 0.0f, s_PlaneZ},
        {{1, 0, 0}, halfWidth, s_PlaneX},
        {{1, 0, 0}, -halfWidth, s_PlaneX},
        {{0, 1, 0}, halfWidth, s_PlaneY},
        {{0, 1, 0}, -halfWidth, s_PlaneY},
        {{0, 0, 1}, static_cast<float>(-s_PoolDepth), s_PlaneZ},
        {{0, 0, 1}, static_cast<float>(-s_PoolSplitDepth), s_PlaneZ},
        {{1, 0, 0}, 0.0f, s_PlaneX},
    };

    const auto outside = GetBSPLeafChild(s_OutsideLeaf);

    hull.nodes = {
        {s_SurfacePlane, {s_MiddleNode, s_EastNode}},
        {s_EastPlane, {outside, s_WestNode}},
        {s_WestPlane, {s_NorthNode, outside}},
        {s_NorthPlane, {outside, s_SouthNode}},
        {s_SouthPlane, {s_FloorNode, outside}},
        {s_FloorPlane, {s_SplitNode, outside}},
        {s_SplitPlane, {GetBSPLeafChild(s_UpperLeaf), GetBSPLeafChild(s_LowerLeaf)}},
        {s_MiddlePlane, {GetBSPLeafChild(s_AboveEastLeaf), GetBSPLeafChild(s_AboveWestLeaf)}},
    };

    hull.leafContents = {contents.outside, contents.aboveEast, contents.aboveWest, contents.upper, contents.lower};
    hull.headNodes    = {s_SurfaceNode};

    return hull;
}

//The oblique wall fixture's hull 0: above the surface, the air behind the wall; below it, the water behind the wall and
//above the floor. The wall's plane is shared by the nodes above and below the surface.
static BSPPointHull MakeObliqueWallHull()
{
    BSPPointHull hull;

    hull.planes = {
        {{0, 0, 1}, 0.0f, s_PlaneZ},
        {{s_ObliqueNormalX, s_ObliqueNormalY, 0}, s_ObliqueDistance, s_PlaneAnyY},
        {{0, 0, 1}, static_cast<float>(-s_PoolDepth), s_PlaneZ},
    };

    const auto solid = GetBSPLeafChild(s_ObliqueSolidLeaf);

    hull.nodes = {
        {s_ObliqueSurfacePlane, {s_ObliqueAboveNode, s_ObliqueBelowNode}},
        {s_ObliqueWallPlane, {solid, GetBSPLeafChild(s_ObliqueAirLeaf)}},
        {s_ObliqueWallPlane, {solid, s_ObliqueFloorNode}},
        {s_ObliqueFloorPlane, {GetBSPLeafChild(s_ObliqueWaterLeaf), solid}},
    };

    hull.leafContents = {BSPContentsSolid, BSPContentsEmpty, BSPContentsWater};
    hull.headNodes    = {s_ObliqueSurfaceNode};

    return hull;
}

//The repeated split fixture's hull 0, with the contents of its upper and lower cells and of the leaf between the
//split's two sides: above the surface is air.
static BSPPointHull MakeRepeatedSplitHull(std::int32_t upper, std::int32_t lower, std::int32_t between = BSPContentsSolid)
{
    BSPPointHull hull;

    hull.planes = {
        {{0, 0, 1}, 0.0f, s_PlaneZ},
        {{0, 0, 1}, static_cast<float>(-s_PoolSplitDepth), s_PlaneZ},
    };

    hull.nodes = {
        {s_RepeatedSurfacePlane, {GetBSPLeafChild(s_RepeatedAirLeaf), s_RepeatedSplitNode}},
        {s_RepeatedSplitPlane, {GetBSPLeafChild(s_RepeatedUpperLeaf), s_RepeatedAgainNode}},
        {s_RepeatedSplitPlane, {GetBSPLeafChild(s_RepeatedBetweenLeaf), GetBSPLeafChild(s_RepeatedLowerLeaf)}},
    };

    hull.leafContents = {BSPContentsEmpty, upper, between, lower};
    hull.headNodes    = {s_RepeatedSurfaceNode};

    return hull;
}

//The axial type fixture's hull 0: water in front of the plane, air behind it. The plane's type is X, its stored normal
//the given one.
static BSPPointHull MakeAxialTypeHull(const Vector3& storedNormal)
{
    const std::int32_t waterLeaf = 0;
    const std::int32_t airLeaf   = 1;

    BSPPointHull hull;

    hull.planes       = {{storedNormal, s_AxialDistance, s_PlaneX}};
    hull.nodes        = {{0, {GetBSPLeafChild(waterLeaf), GetBSPLeafChild(airLeaf)}}};
    hull.leafContents = {BSPContentsWater, BSPContentsEmpty};
    hull.headNodes    = {0};

    return hull;
}

//The near-parallel fixture's hull 0: the root's front holds the water in front of y = 0, its back the lava behind the
//nearly parallel plane, the rest solid.
static BSPPointHull MakeNearParallelHull()
{
    const std::int32_t solidLeaf = 0;
    const std::int32_t waterLeaf = 1;
    const std::int32_t lavaLeaf  = 2;

    BSPPointHull hull;

    hull.planes = {
        {{1, 0, 0}, s_NearParallelX, s_PlaneX},
        {{0, 1, 0}, 0.0f, s_PlaneY},
        {{1, s_NearParallelSlope, 0}, s_NearParallelX, s_PlaneAnyX},
    };

    hull.nodes = {
        {0, {1, 2}},
        {1, {GetBSPLeafChild(waterLeaf), GetBSPLeafChild(solidLeaf)}},
        {2, {GetBSPLeafChild(solidLeaf), GetBSPLeafChild(lavaLeaf)}},
    };

    hull.leafContents = {BSPContentsSolid, BSPContentsWater, BSPContentsLava};
    hull.headNodes    = {0};

    return hull;
}

//The edge touch fixture's hull 0: the oblique plane splits both sides of the surface, the water in front of it above
//the surface and the lava behind it below, the rest solid.
static BSPPointHull MakeEdgeTouchHull()
{
    BSPPointHull hull;

    hull.planes = {
        {{0, 0, 1}, 0.0f, s_PlaneZ},
        {{s_ObliqueNormalX, s_ObliqueNormalY, 0}, 0.0f, s_PlaneAnyY},
    };

    const auto solid = GetBSPLeafChild(s_EdgeSolidLeaf);

    hull.nodes = {
        {s_EdgeSurfacePlane, {s_EdgeAboveNode, s_EdgeBelowNode}},
        {s_EdgeObliquePlane, {GetBSPLeafChild(s_EdgeWaterLeaf), solid}},
        {s_EdgeObliquePlane, {solid, GetBSPLeafChild(s_EdgeLavaLeaf)}},
    };

    hull.leafContents = {BSPContentsSolid, BSPContentsWater, BSPContentsLava};
    hull.headNodes    = {s_EdgeSurfaceNode};

    return hull;
}

//The area of a face's planar convex polygon. The tests measure areas here rather than with the generator's PolygonArea,
//so a fault in the generator's geometry cannot also skew the measure it is checked with.
static double GetFaceArea(const BSPWaterBoundaryFace& face)
{
    if (face.vertices.size() < BSPMinPolygonVertices)
        return 0;

    const auto& first = face.vertices.front();
    Vector3d    sum{};

    for (std::size_t i = 1; i + 1 < face.vertices.size(); ++i)
        sum = sum + Cross(face.vertices[i] - first, face.vertices[i + 1] - first);

    return Length(sum) * 0.5;
}

//The total area of the shell's faces of kind.
static double GetKindArea(const BSPWaterBodyShell& shell, BSPWaterFaceKind kind)
{
    double area = 0;

    for (const auto& face : shell.faces)
    {
        if (face.kind == kind)
            area += GetFaceArea(face);
    }

    return area;
}

//The number of the shell's faces of kind.
static std::size_t CountKindFaces(const BSPWaterBodyShell& shell, BSPWaterFaceKind kind)
{
    std::size_t count = 0;

    for (const auto& face : shell.faces)
    {
        if (face.kind == kind)
            ++count;
    }

    return count;
}

//The largest distance between two vertices of the face.
static double GetFaceDiameter(const BSPWaterBoundaryFace& face)
{
    double diameter = 0;

    for (const auto& a : face.vertices)
    {
        for (const auto& b : face.vertices)
            diameter = std::fmax(diameter, Length(a - b));
    }

    return diameter;
}

//Whether every vertex of the face has the given coordinate on the axis pAxis selects.
static bool IsFaceAtCoordinate(const BSPWaterBoundaryFace& face, double Vector3d::* pAxis, double value)
{
    for (const auto& vertex : face.vertices)
    {
        if (std::fabs(vertex.*pAxis - value) > s_CoordinateTolerance)
            return false;
    }

    return true;
}

//Whether every vertex of the face lies on the horizontal plane at height z.
static bool IsFaceAtHeight(const BSPWaterBoundaryFace& face, double z)
{
    return IsFaceAtCoordinate(face, &Vector3d::z, z);
}

//Whether every vertex of the faces of kind has an x coordinate in [minX, maxX].
static bool AreKindFacesWithinX(const BSPWaterBodyShell& shell, BSPWaterFaceKind kind, double minX, double maxX)
{
    for (const auto& face : shell.faces)
    {
        if (face.kind != kind)
            continue;

        for (const auto& vertex : face.vertices)
        {
            if (vertex.x < minX - s_CoordinateTolerance || vertex.x > maxX + s_CoordinateTolerance)
                return false;
        }
    }

    return true;
}

//Whether every face of kind points out of the body along outward.
static bool AreKindFacesFacing(const BSPWaterBodyShell& shell, BSPWaterFaceKind kind, const Vector3d& outward)
{
    for (const auto& face : shell.faces)
    {
        if (face.kind == kind && Length(face.outward - outward) > s_CoordinateTolerance)
            return false;
    }

    return true;
}

//Whether every face of kind lies on the horizontal plane at height z.
static bool AreKindFacesAtHeight(const BSPWaterBodyShell& shell, BSPWaterFaceKind kind, double z)
{
    for (const auto& face : shell.faces)
    {
        if (face.kind == kind && !IsFaceAtHeight(face, z))
            return false;
    }

    return true;
}

//Whether some face of the shell lies on the horizontal plane at height z.
static bool HasFaceAtHeight(const BSPWaterBodyShell& shell, double z)
{
    for (const auto& face : shell.faces)
    {
        if (IsFaceAtHeight(face, z))
            return true;
    }

    return false;
}

//Whether every face of the shell is wider than BSPWaterLengthEpsilon by its area over its diameter. The measure is the
//tests' own, as GetFaceArea is; the generator's HasPolygonArea divides by half the perimeter, which is at least the
//diameter, so every face it keeps passes.
static bool HaveFacesArea(const BSPWaterBodyShell& shell)
{
    for (const auto& face : shell.faces)
    {
        if (GetFaceArea(face) <= BSPWaterLengthEpsilon * GetFaceDiameter(face))
            return false;
    }

    return true;
}

//Whether the area is the expected one within s_AreaTolerance.
static bool IsAreaNear(double area, double expected)
{
    return std::fabs(area - expected) <= s_AreaTolerance * expected;
}

//The world model's water bodies in hull, and the shell of each.
struct ShellFixture
{
    BSPModelWater                  water;
    std::vector<BSPWaterBody>      bodies;
    std::vector<BSPWaterBodyShell> shells;
};

static ShellFixture FindShells(const BSPPointHull& hull, const BSPModelWater& water)
{
    const auto fragments = FindWaterFragments(water, hull);

    ShellFixture fixture;
    fixture.water  = water;
    fixture.bodies = FindWaterBodies(water, fragments);
    fixture.shells = FindWaterBodyShells(fixture.bodies, fixture.water, hull, fragments);

    return fixture;
}

static ShellFixture FindWorldShells(const BSPPointHull& hull, const Vector3d& mins = MakeModelMins(), const Vector3d& maxs = MakeModelMaxs())
{
    return FindShells(hull, FindModelWater(hull, s_WorldModel, mins, maxs));
}

//The area of the model's bounds' cross-section along an axis.
static double GetModelSectionArea()
{
    return s_ModelWidth * s_ModelWidth;
}

//The area of the pool's surface.
static double GetPoolSurfaceArea()
{
    return s_PoolWidth * s_PoolWidth;
}

//The area of the pool's floor, under the whole surface.
static double GetPoolFloorArea()
{
    return GetPoolSurfaceArea();
}

//The area of the pool's walls from the surface down to depth.
static double GetPoolWallsArea(double depth)
{
    return static_cast<double>(s_PoolWallCount) * s_PoolWidth * depth;
}

//The area of the pool's whole boundary: the surface, the walls and the floor.
static double GetPoolBoundaryArea()
{
    return GetPoolSurfaceArea() + GetPoolWallsArea(s_PoolDepth) + GetPoolFloorArea();
}

static void TestPoolShell()
{
    const auto hull    = MakePoolHull({});
    const auto fixture = FindWorldShells(hull);

    Require(fixture.bodies.size() == 1, "the pool's two cells are one body");

    const auto& shell = fixture.shells[0];

    Require(!shell.bMixedLiquid, "a pool of one liquid is not mixed");
    Require(HaveFacesArea(shell), "every face of the pool has area");
    Require(!HasFaceAtHeight(shell, -s_PoolSplitDepth), "the face between the pool's two cells is dropped");

    //The space above splits the surface at x = 0 into two fragments; each wall has a fragment per cell, and the floor
    //one.
    const std::size_t surfaceFragments = 2;
    const std::size_t solidFragments   = s_PoolWallCount * s_PoolCellCount + 1;

    Require(CountKindFaces(shell, BSPWaterFaceKind::Air) == surfaceFragments, "the surface is split into a fragment per leaf above it");
    Require(CountKindFaces(shell, BSPWaterFaceKind::Solid) == solidFragments, "each cell has its own wall fragments, and the lower cell the floor");
    Require(CountKindFaces(shell, BSPWaterFaceKind::Sky) == 0, "the pool has no sky");

    Require(AreKindFacesAtHeight(shell, BSPWaterFaceKind::Air, 0.0), "the air faces lie on the surface");
    Require(AreKindFacesFacing(shell, BSPWaterFaceKind::Air, {0, 0, 1}), "the surface faces up, out of the water");
    Require(IsAreaNear(GetKindArea(shell, BSPWaterFaceKind::Air), GetPoolSurfaceArea()), "the air faces cover the surface");
    Require(IsAreaNear(GetKindArea(shell, BSPWaterFaceKind::Solid), GetPoolBoundaryArea() - GetPoolSurfaceArea()), "the solid faces cover the walls and the floor");
}

static void TestSkyShell()
{
    PoolContents contents;
    contents.aboveWest = BSPContentsSky;

    const auto hull    = MakePoolHull(contents);
    const auto fixture = FindWorldShells(hull);

    Require(fixture.bodies.size() == 1, "the pool under sky is one body");

    const auto& shell = fixture.shells[0];

    Require(!shell.bMixedLiquid, "sky does not mix the liquid");
    Require(CountKindFaces(shell, BSPWaterFaceKind::Air) == 1 && CountKindFaces(shell, BSPWaterFaceKind::Sky) == 1, "the surface is air east of x = 0 and sky west of it");
    Require(AreKindFacesAtHeight(shell, BSPWaterFaceKind::Sky, 0.0), "the sky face lies on the surface");
    Require(AreKindFacesWithinX(shell, BSPWaterFaceKind::Air, 0.0, s_PoolWidth / 2.0), "the air face is east of x = 0");
    Require(AreKindFacesWithinX(shell, BSPWaterFaceKind::Sky, -s_PoolWidth / 2.0, 0.0), "the sky face is west of x = 0");
    Require(IsAreaNear(GetKindArea(shell, BSPWaterFaceKind::Air), GetPoolSurfaceArea() / 2.0), "the air face covers the east half of the surface");
    Require(IsAreaNear(GetKindArea(shell, BSPWaterFaceKind::Sky), GetPoolSurfaceArea() / 2.0), "the sky face covers the west half of the surface");
}

static void TestMixedLiquidShell()
{
    PoolContents contents;
    contents.lower = BSPContentsLava;

    const auto hull    = MakePoolHull(contents);
    const auto fixture = FindWorldShells(hull);

    Require(fixture.bodies.size() == 2, "water over lava is two bodies");
    Require(fixture.bodies[0].contents == BSPContentsWater && fixture.bodies[1].contents == BSPContentsLava, "the water body comes first");

    const auto& waterShell = fixture.shells[0];
    const auto& lavaShell  = fixture.shells[1];

    Require(waterShell.bMixedLiquid && lavaShell.bMixedLiquid, "water next to lava is mixed, from either side");
    Require(!HasFaceAtHeight(waterShell, -s_PoolSplitDepth) && !HasFaceAtHeight(lavaShell, -s_PoolSplitDepth), "neither body has a face between the liquids");

    Require(IsAreaNear(GetKindArea(waterShell, BSPWaterFaceKind::Air), GetPoolSurfaceArea()), "the water keeps its surface");
    Require(IsAreaNear(GetKindArea(waterShell, BSPWaterFaceKind::Solid), GetPoolWallsArea(s_PoolSplitDepth)), "the water keeps its walls");
    Require(CountKindFaces(lavaShell, BSPWaterFaceKind::Air) == 0, "the lava under the water has no surface");
    Require(IsAreaNear(GetKindArea(lavaShell, BSPWaterFaceKind::Solid), GetPoolWallsArea(s_PoolDepth - s_PoolSplitDepth) + GetPoolSurfaceArea()), "the lava keeps its walls and the floor");
}

static void TestCurrentShell()
{
    PoolContents contents;
    contents.lower = BSPContentsCurrent0;

    const auto hull    = MakePoolHull(contents);
    const auto fixture = FindWorldShells(hull);

    Require(fixture.bodies.size() == 1, "water over a water current is one body");

    const auto& shell = fixture.shells[0];

    Require(!shell.bMixedLiquid, "a water current is water");
    Require(!HasFaceAtHeight(shell, -s_PoolSplitDepth), "the face between the water and the current is dropped");
    Require(IsAreaNear(GetKindArea(shell, BSPWaterFaceKind::Air) + GetKindArea(shell, BSPWaterFaceKind::Solid), GetPoolBoundaryArea()), "the faces cover the pool");
}

static void TestBrushWaterShell()
{
    //A brush entity's model: every leaf outside the brush is empty, and its two cells are not empty, one solid and one
    //water, as the brushes were compiled. The skin makes both slime.
    PoolContents contents;
    contents.outside = BSPContentsEmpty;
    contents.upper   = BSPContentsSolid;
    contents.lower   = BSPContentsWater;

    const auto hull    = MakePoolHull(contents);
    const auto fixture = FindShells(hull, FindBrushWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs(), BSPContentsSlime));

    Require(fixture.bodies.size() == 1 && fixture.bodies[0].contents == BSPContentsSlime, "the brush's two cells are one body of its skin's liquid");

    const auto& shell = fixture.shells[0];

    Require(!shell.bMixedLiquid, "the brush's leaf contents do not mix its skin's liquid");
    Require(!HasFaceAtHeight(shell, -s_PoolSplitDepth), "the face between the brush's two cells is dropped");
    Require(CountKindFaces(shell, BSPWaterFaceKind::Solid) == 0, "the brush borders only empty space");
    Require(IsAreaNear(GetKindArea(shell, BSPWaterFaceKind::Air), GetPoolBoundaryArea()), "every side of the brush is a surface");
}

static void TestObliqueWallShell()
{
    const auto hull    = MakeObliqueWallHull();
    const auto fixture = FindWorldShells(hull);

    Require(fixture.bodies.size() == 1, "the water behind the oblique wall is one body");

    const auto& shell = fixture.shells[0];

    //The wall cuts a right triangle out of the bounds' cross-section; the surface and the floor are what is left, and
    //the wall's face runs between its corners on the bounds for the pool's depth.
    const double      cutLegX        = s_ModelExtent - s_ObliqueNorthX;
    const double      cutLegY        = s_ModelExtent - s_ObliqueEastY;
    const double      surfaceArea    = GetModelSectionArea() - cutLegX * cutLegY / 2.0;
    const double      wallArea       = std::sqrt(cutLegX * cutLegX + cutLegY * cutLegY) * s_PoolDepth;
    const std::size_t solidFragments = 2;

    Require(!shell.bMixedLiquid, "the water behind the wall is not mixed");
    Require(HaveFacesArea(shell), "the wall's plane above the surface leaves no face without area");
    Require(CountKindFaces(shell, BSPWaterFaceKind::Air) == 1 && CountKindFaces(shell, BSPWaterFaceKind::Solid) == solidFragments, "the surface, the wall and the floor are one face each");
    Require(IsAreaNear(GetKindArea(shell, BSPWaterFaceKind::Air), surfaceArea), "the surface ends at the wall");
    Require(IsAreaNear(GetKindArea(shell, BSPWaterFaceKind::Solid), wallArea + surfaceArea), "the solid faces cover the wall and the floor");
}

static void TestEdgeTouchShell()
{
    const auto hull    = MakeEdgeTouchHull();
    const auto fixture = FindWorldShells(hull);

    Require(fixture.bodies.size() == 2, "water and lava meeting along an edge are two bodies");
    Require(!fixture.shells[0].bMixedLiquid && !fixture.shells[1].bMixedLiquid, "liquids meeting only along an edge are not mixed");
    Require(HaveFacesArea(fixture.shells[0]) && HaveFacesArea(fixture.shells[1]), "the edge leaves no face without area");
}

static void TestRepeatedSplitMixedShell()
{
    const auto hull    = MakeRepeatedSplitHull(BSPContentsWater, BSPContentsLava);
    const auto fixture = FindWorldShells(hull);

    Require(fixture.bodies.size() == 2, "water over lava under a repeated split is two bodies");

    //The water's face on the split crosses the repeated node to the lava behind it, not to the leaf between the split's
    //two sides; the lava's face is found though its repeated half-space would clip it away.
    Require(fixture.shells[0].bMixedLiquid, "the water's face on the split finds the lava across the repeated plane");
    Require(fixture.shells[1].bMixedLiquid, "the lava's face on the split finds the water");
    Require(!HasFaceAtHeight(fixture.shells[0], -s_PoolSplitDepth) && !HasFaceAtHeight(fixture.shells[1], -s_PoolSplitDepth), "neither body has a face between the liquids");
}

static void TestRepeatedSplitConnectedShell()
{
    const auto hull    = MakeRepeatedSplitHull(BSPContentsWater, BSPContentsWater);
    const auto fixture = FindWorldShells(hull);

    Require(fixture.bodies.size() == 1, "water over water under a repeated split is one body");

    const auto& shell = fixture.shells[0];

    Require(!shell.bMixedLiquid, "the body is one liquid");
    Require(shell.faces.size() == 1 && CountKindFaces(shell, BSPWaterFaceKind::Air) == 1, "only the surface bounds the body");
    Require(IsAreaNear(GetKindArea(shell, BSPWaterFaceKind::Air), GetModelSectionArea()), "the surface spans the model's bounds");
}

static void TestRepeatedSplitFaceOnceShell()
{
    const auto hull    = MakeRepeatedSplitHull(BSPContentsSolid, BSPContentsWater);
    const auto fixture = FindWorldShells(hull);

    Require(fixture.bodies.size() == 1, "the water under the repeated split is one body");

    //The lower cell's two half-spaces on the split's plane give it one face there, against the solid in front.
    const auto& shell = fixture.shells[0];

    Require(shell.faces.size() == 1 && CountKindFaces(shell, BSPWaterFaceKind::Solid) == 1, "the repeated plane gives the cell one face");
    Require(AreKindFacesAtHeight(shell, BSPWaterFaceKind::Solid, -s_PoolSplitDepth), "the face lies on the split");
    Require(AreKindFacesFacing(shell, BSPWaterFaceKind::Solid, {0, 0, 1}), "the face points up, out of the water");
    Require(IsAreaNear(GetKindArea(shell, BSPWaterFaceKind::Solid), GetModelSectionArea()), "the face spans the model's bounds");
}

static void TestRepeatedSplitEmptyCellShell()
{
    const auto hull    = MakeRepeatedSplitHull(BSPContentsWater, BSPContentsWater, BSPContentsLava);
    const auto fixture = FindWorldShells(hull);

    Require(fixture.bodies.size() == 2, "the lava between the split's two sides is a body of its own");

    //The lava's leaf has no volume: it has no faces, so it neither bounds nor mixes the water around it.
    const auto& waterShell = fixture.shells[0];
    const auto& lavaShell  = fixture.shells[1];

    Require(fixture.bodies[1].contents == BSPContentsLava && lavaShell.faces.empty() && !lavaShell.bMixedLiquid, "the lava without volume has no faces");
    Require(!waterShell.bMixedLiquid, "the lava without volume does not mix the water");
}

static void TestAxialTypeShell()
{
    //A scaled stored normal, and none at all: the engine tests both against the axis.
    const Vector3 storedNormals[] = {{s_AxialScaledNormal, 0, 0}, {0, 0, 0}};

    for (const auto& storedNormal : storedNormals)
    {
        const auto hull    = MakeAxialTypeHull(storedNormal);
        const auto fixture = FindWorldShells(hull);

        Require(fixture.bodies.size() == 1 && fixture.shells[0].faces.size() == 1, "the water in front of the axial plane has one face");

        const auto& face = fixture.shells[0].faces[0];

        Require(face.kind == BSPWaterFaceKind::Air && IsFaceAtCoordinate(face, &Vector3d::x, s_AxialDistance), "the face lies where the engine tests the axial plane");
        Require(Length(face.outward - Vector3d{-1, 0, 0}) <= s_CoordinateTolerance, "the face points out of the water, down the axis");
        Require(IsAreaNear(GetFaceArea(face), GetModelSectionArea()), "the face spans the model's bounds");
    }
}

static void TestNearParallelEdgeTouchShell()
{
    const auto     hull = MakeNearParallelHull();
    const Vector3d mins{s_NearParallelX - s_ModelExtent, -s_ModelExtent, -s_ModelExtent};
    const Vector3d maxs{s_NearParallelX + s_ModelExtent, s_NearParallelMaxY, s_ModelExtent};

    const auto fixture = FindWorldShells(hull, mins, maxs);

    Require(fixture.bodies.size() == 2, "water and lava meeting along an edge between nearly parallel planes are two bodies");
    Require(!fixture.shells[0].bMixedLiquid && !fixture.shells[1].bMixedLiquid, "liquids meeting along an edge between nearly parallel planes are not mixed");
    Require(HaveFacesArea(fixture.shells[0]) && HaveFacesArea(fixture.shells[1]), "the edge leaves no face without area");
}

//The one-sided contact fixture: water in front of x = 0 where 0 <= y < s_ContactWidth, and lava behind it in front of
//the plane x + s_ContactSlope * y = 0, the rest solid, in bounds from s_ContactMinY to s_ContactMaxY in y. The two
//share the rectangle of x = 0 below y = s_ContactWidth. The lava's plane stays within the tolerance of the water's face
//there (6.4e-4 away at its widest), so the water's face is routed across that plane into the solid behind it, and only
//the lava's face, which reaches up the bounds, finds the boundary.
constexpr float  s_ContactSlope = 0.00002f;
constexpr float  s_ContactWidth = 32.0f;
constexpr double s_ContactMinY  = -128.0;
constexpr double s_ContactMaxY  = 1024.0;

static void TestOneSidedContactShell()
{
    const std::int32_t solidLeaf = 0;
    const std::int32_t waterLeaf = 1;
    const std::int32_t lavaLeaf  = 2;

    BSPPointHull hull;

    hull.planes = {
        {{1, 0, 0}, 0.0f, s_PlaneX},
        {{0, 1, 0}, 0.0f, s_PlaneY},
        {{0, 1, 0}, s_ContactWidth, s_PlaneY},
        {{1, s_ContactSlope, 0}, 0.0f, s_PlaneAnyX},
    };

    hull.nodes = {
        {0, {1, 3}},
        {1, {2, GetBSPLeafChild(solidLeaf)}},
        {2, {GetBSPLeafChild(solidLeaf), GetBSPLeafChild(waterLeaf)}},
        {3, {GetBSPLeafChild(lavaLeaf), GetBSPLeafChild(solidLeaf)}},
    };

    hull.leafContents = {BSPContentsSolid, BSPContentsWater, BSPContentsLava};
    hull.headNodes    = {0};

    const Vector3d mins{-s_ModelExtent, s_ContactMinY, -s_ModelExtent};
    const Vector3d maxs{s_ModelExtent, s_ContactMaxY, s_ModelExtent};

    const auto fixture = FindWorldShells(hull, mins, maxs);

    Require(fixture.bodies.size() == 2 && fixture.bodies[0].contents == BSPContentsWater, "water and lava are two bodies, the water first");
    Require(fixture.shells[1].bMixedLiquid, "the lava's face finds the water");
    Require(fixture.shells[0].bMixedLiquid, "the boundary the lava finds mixes the water too");
}

//The constant plane fixture: water above z = 0, and below it a plane of no axial type whose stored normal is zero, with
//lava in front of it and air behind it. The engine puts every point at distance -dist from such a plane: in front of it
//for a dist at or below zero, behind it for one above. s_ConstantPlaneDist is within the tolerance, so it must not pass
//for a plane the water's face lies on.
constexpr float s_ConstantPlaneDist = 0.0005f;

static BSPPointHull MakeConstantPlaneHull(float dist)
{
    const std::int32_t waterLeaf = 0;
    const std::int32_t lavaLeaf  = 1;
    const std::int32_t airLeaf   = 2;

    BSPPointHull hull;

    hull.planes = {
        {{0, 0, 1}, 0.0f, s_PlaneZ},
        {{0, 0, 0}, dist, s_PlaneAnyX},
    };

    hull.nodes = {
        {0, {GetBSPLeafChild(waterLeaf), 1}},
        {1, {GetBSPLeafChild(lavaLeaf), GetBSPLeafChild(airLeaf)}},
    };

    hull.leafContents = {BSPContentsWater, BSPContentsLava, BSPContentsEmpty};
    hull.headNodes    = {0};

    return hull;
}

static void TestConstantPlaneShell()
{
    //Behind the plane for every point: the water's surface is air, and the lava, which no point reaches, has no faces.
    const auto behind = FindWorldShells(MakeConstantPlaneHull(s_ConstantPlaneDist));

    Require(behind.bodies.size() == 2 && behind.bodies[0].contents == BSPContentsWater, "the water and the unreachable lava are two bodies");
    Require(!behind.shells[0].bMixedLiquid && CountKindFaces(behind.shells[0], BSPWaterFaceKind::Air) == 1, "a constant plane sends the water's face behind it, to the air");
    Require(IsAreaNear(GetKindArea(behind.shells[0], BSPWaterFaceKind::Air), GetModelSectionArea()), "the surface spans the model's bounds");
    Require(behind.shells[1].faces.empty() && !behind.shells[1].bMixedLiquid, "the unreachable lava has no faces");

    //In front of the plane for every point, a distance of zero included: the water borders the lava.
    const float frontDists[] = {-s_ConstantPlaneDist, 0.0f};

    for (const float dist : frontDists)
    {
        const auto front = FindWorldShells(MakeConstantPlaneHull(dist));

        Require(front.bodies.size() == 2 && front.shells[0].bMixedLiquid && front.shells[1].bMixedLiquid, "a constant plane sends the water's face in front of it, to the lava");
        Require(CountKindFaces(front.shells[0], BSPWaterFaceKind::Air) == 0, "the water borders no air");
    }
}

static void TestRepeatedConstantPlaneShell()
{
    //Two nodes of a constant plane through the origin, the water in front of both and below z = 0: two half-spaces of
    //one plane without a normal on one side leave the cell its volume.
    const std::int32_t solidLeaf = 0;
    const std::int32_t airLeaf   = 1;
    const std::int32_t waterLeaf = 2;

    BSPPointHull hull;

    hull.planes = {
        {{0, 0, 0}, 0.0f, s_PlaneAnyX},
        {{0, 0, 1}, 0.0f, s_PlaneZ},
    };

    hull.nodes = {
        {0, {1, GetBSPLeafChild(solidLeaf)}},
        {0, {2, GetBSPLeafChild(solidLeaf)}},
        {1, {GetBSPLeafChild(airLeaf), GetBSPLeafChild(waterLeaf)}},
    };

    hull.leafContents = {BSPContentsSolid, BSPContentsEmpty, BSPContentsWater};
    hull.headNodes    = {0};

    const auto fixture = FindWorldShells(hull);

    Require(fixture.bodies.size() == 1 && fixture.shells[0].faces.size() == 1, "the water under the repeated constant plane has its surface");
    Require(fixture.shells[0].faces[0].kind == BSPWaterFaceKind::Air && IsFaceAtHeight(fixture.shells[0].faces[0], 0.0), "the surface is air at z = 0");
}

int main()
{
    TestPoolShell();
    TestSkyShell();
    TestMixedLiquidShell();
    TestCurrentShell();
    TestBrushWaterShell();
    TestObliqueWallShell();
    TestEdgeTouchShell();
    TestRepeatedSplitMixedShell();
    TestRepeatedSplitConnectedShell();
    TestRepeatedSplitFaceOnceShell();
    TestRepeatedSplitEmptyCellShell();
    TestAxialTypeShell();
    TestNearParallelEdgeTouchShell();
    TestOneSidedContactShell();
    TestConstantPlaneShell();
    TestRepeatedConstantPlaneShell();

    std::cout << "UtilGoldSrcAssetConverter water shell tests passed\n";

    return EXIT_SUCCESS;
}
