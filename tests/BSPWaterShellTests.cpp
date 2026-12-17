//Tests of the water body boundary: the faces of a body's cells that border something other than the body, split by the
//BSP into fragments of one leaf each and classified by that leaf's contents.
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
constexpr std::int32_t s_PlaneAnyY = 4;

//The world model and its bounds, which enclose every fixture.
constexpr std::uint32_t s_WorldModel  = 0;
constexpr double        s_ModelExtent = 64.0;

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

//The oblique wall's corners on the model's bounds, (s_ModelExtent, s_ObliqueEastY) and (s_ObliqueNorthX, s_ModelExtent):
//the wall cuts the triangle beyond them out of the bounds' cross-section.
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

//The relative tolerance of an area: the fixtures' planes are floats, so the oblique wall is off its exact position by a
//float's precision.
constexpr double s_AreaTolerance = 1e-5;

//The area below which a face has no area, as a fraction of the model's diagonal squared, as the connectivity counts a
//boundary without area.
constexpr double s_NegligibleAreaFraction = 1e-12;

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

//The area of a face's planar convex polygon.
static double GetFaceArea(const BSPWaterBoundaryFace& face)
{
    if (face.vertices.size() < 3)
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

//Whether every vertex of the face lies on the horizontal plane at height z.
static bool IsFaceAtHeight(const BSPWaterBoundaryFace& face, double z)
{
    for (const auto& vertex : face.vertices)
    {
        if (std::fabs(vertex.z - z) > s_CoordinateTolerance)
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

//Whether every face of the shell has area, as the connectivity measures it against the model's diagonal.
static bool HaveFacesArea(const BSPWaterBodyShell& shell)
{
    const double diagonal = Length(MakeModelMaxs() - MakeModelMins());

    for (const auto& face : shell.faces)
    {
        if (GetFaceArea(face) <= s_NegligibleAreaFraction * diagonal * diagonal)
            return false;
    }

    return true;
}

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
    ShellFixture fixture;
    fixture.water  = water;
    fixture.bodies = FindWaterBodies(water, hull);

    for (const auto& body : fixture.bodies)
        fixture.shells.push_back(FindWaterBodyShell(body, fixture.water, hull));

    return fixture;
}

static ShellFixture FindWorldShells(const BSPPointHull& hull)
{
    return FindShells(hull, FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs()));
}

//The areas of the pool's surface, which the floor shares, of its walls down to depth, and of its whole boundary.
static double GetPoolSurfaceArea()
{
    return s_PoolWidth * s_PoolWidth;
}

static double GetPoolWallsArea(double depth)
{
    return static_cast<double>(s_PoolWallCount) * s_PoolWidth * depth;
}

static double GetPoolBoundaryArea()
{
    const double floorArea = GetPoolSurfaceArea();

    return GetPoolSurfaceArea() + GetPoolWallsArea(s_PoolDepth) + floorArea;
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

    //The wall cuts a right triangle out of the bounds' cross-section; the surface and the floor are what is left, and the
    //wall's face runs between its corners on the bounds for the pool's depth.
    const double      modelWidth     = 2.0 * s_ModelExtent;
    const double      cutLegX        = s_ModelExtent - s_ObliqueNorthX;
    const double      cutLegY        = s_ModelExtent - s_ObliqueEastY;
    const double      surfaceArea    = modelWidth * modelWidth - cutLegX * cutLegY / 2.0;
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

int main()
{
    TestPoolShell();
    TestSkyShell();
    TestMixedLiquidShell();
    TestCurrentShell();
    TestBrushWaterShell();
    TestObliqueWallShell();
    TestEdgeTouchShell();

    std::cout << "UtilGoldSrcAssetConverter water shell tests passed\n";

    return EXIT_SUCCESS;
}
