//Tests of the water surface matching: the turbulent faces that lie on each water body's boundary with the air, which
//way each faces, and whether they cover that boundary and only it.
#include "BSPWaterGeometry.h"
#include "BSPWaterSurface.h"

#include <algorithm>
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

//The types of the fixtures' planes: along the X, Y or Z axis, or another normal mostly along X.
constexpr std::int32_t s_PlaneX    = 0;
constexpr std::int32_t s_PlaneY    = 1;
constexpr std::int32_t s_PlaneZ    = 2;
constexpr std::int32_t s_PlaneAnyX = 3;

//The root node of every fixture's hull.
constexpr std::int32_t s_RootNode = 0;

//The world model and its bounds, which close every fixture's cells: the water of a fixture fills the bounds below the
//surface at z = 0 where its tree puts it.
constexpr std::uint32_t s_WorldModel  = 0;
constexpr std::uint32_t s_BrushModel  = 1;
constexpr double        s_ModelExtent = 64.0;

//The surface's plane, the root of every world fixture, and plane indices no fixture's hull has: a plane a decorative
//face lies on, and one that duplicates the surface's.
constexpr std::uint32_t s_SurfacePlane   = 0;
constexpr std::uint32_t s_OtherPlane     = 16;
constexpr std::uint32_t s_DuplicatePlane = 17;

//The turbulent faces' indices into the BSP's faces, which the matching passes through.
constexpr std::uint32_t s_FirstFace  = 0;
constexpr std::uint32_t s_SecondFace = 1;
constexpr std::uint32_t s_ThirdFace  = 2;
constexpr std::uint32_t s_FourthFace = 3;

//The bodies and the air faces of the fixtures, and the faces of a surface that has one.
constexpr std::size_t s_OneBody     = 1;
constexpr std::size_t s_TwoBodies   = 2;
constexpr std::size_t s_OneFace     = 1;
constexpr std::size_t s_TwoAirFaces = 2;

//The vertices of a rectangle.
constexpr std::size_t s_RectangleVertices = 4;

//Where the split surface fixture's faces split: the faces facing up at x = s_FaceSplitX, their mirrors at
//x = s_MirrorSplitX; the air above the surface splits at x = 0.
constexpr double s_FaceSplitX   = 16.0;
constexpr double s_MirrorSplitX = -16.0;

//The half pool fixture's plane at x = 0, between the water west of it and the contents east of it.
constexpr std::uint32_t s_HalfPoolWallPlane = 1;

//The two pools fixture: water below the surface beyond x = s_PoolGap on either side, solid between.
constexpr float s_PoolGap = 8.0f;

//The both ways fixture: one body of water below the surface east of x = 0 and above it west of x = 0, joined through a
//pool below z = s_BothWaysFloor and a column west of x = s_BothWaysColumnX, with air above the surface east of x = 0
//and below it west of x = 0, down to the pool and over to the column. A face s_StraddleHalfWidth either side of x = 0
//lies on its air faces facing out on one side and into the body on the other.
constexpr float  s_BothWaysFloor     = -32.0f;
constexpr float  s_BothWaysColumnX   = -48.0f;
constexpr double s_StraddleHalfWidth = 16.0;

//The planes of the both ways fixture after the surface's: x = 0, the pool's floor and the column's side.
constexpr std::uint32_t s_BothWaysMiddlePlane = 1;
constexpr std::uint32_t s_BothWaysFloorPlane  = 2;
constexpr std::uint32_t s_BothWaysColumnPlane = 3;

//The both ways fixture's faces off the surface plane: the water above the surface against the air east of x = 0, and
//the water around the air pocket against it on x = 0, on the pool's floor and on the column's side.
constexpr std::uint32_t s_BothWaysAboveFace  = 8;
constexpr std::uint32_t s_BothWaysPocketFace = 9;
constexpr std::uint32_t s_BothWaysFloorFace  = 10;
constexpr std::uint32_t s_BothWaysColumnFace = 11;

//The brush fixture: a box of water s_BoxHalfWidth to each side of the origin and s_BoxDepth deep under z = 0, the
//inline model of a brush entity, with air all around it.
constexpr float s_BoxHalfWidth = 16.0f;
constexpr float s_BoxDepth     = 16.0f;

//Strips narrower and wider than the tolerance, along an edge of the surface.
constexpr double s_NarrowStrip = BSPWaterVertexRounding / 2.0;
constexpr double s_WideStrip   = BSPWaterVertexRounding * 2.0;

//A gap or an overhang wider than the tolerance by a narrow strip, which a split can cut into two strips each narrower
//than the tolerance, s_SplitStrip wide.
constexpr double s_SplitGap   = BSPWaterVertexRounding + s_NarrowStrip;
constexpr double s_SplitStrip = s_SplitGap / 2.0;

//The noisy apex fixture: water below the surface in a wedge between x + y = s_ApexX and x - y = s_ApexX, closed below
//by a plane tilted s_ApexFloorTilt along X, three planes through the wedge's apex (s_ApexX, 0, 0) on the surface.
constexpr float s_ApexX         = 4.0f;
constexpr float s_ApexFloorTilt = 4.0f;

//The rounded vertex fixture, far from the origin: an air face over x in [0, s_FarEdgeX] whose north edge rises from
//y = s_FarEdgeY to s_FarEdgeY + s_FarEdgeRise, and a face over it with a vertex on that edge at x = s_TJunctionX.
constexpr double s_FarEdgeX    = 1024.0;
constexpr double s_FarEdgeY    = 8192.0;
constexpr double s_FarEdgeRise = 0.75;
constexpr double s_TJunctionX  = 3.0;

//The far pool fixture: a square air face s_ModelExtent to each side of (s_FarPoolX, 0) on the surface.
constexpr double s_FarPoolX = 262144.0;

//The tolerance boundary fixture: a square air face turned by each of s_BoundaryTurns steps of a quarter turn, whose
//slanted edges make the clipping round.
constexpr std::size_t s_BoundaryTurns = 12;

static Vector3d MakeModelMins()
{
    return {-s_ModelExtent, -s_ModelExtent, -s_ModelExtent};
}

static Vector3d MakeModelMaxs()
{
    return {s_ModelExtent, s_ModelExtent, s_ModelExtent};
}

//A rectangular turbulent face: center plus or minus the half extents u and v, facing along their cross product and
//wound counterclockwise seen from that side, as the compile tools wind a face.
static BSPTurbulentFace MakeRectangleFace(std::uint32_t face, std::uint32_t plane, const Vector3d& center, const Vector3d& u, const Vector3d& v)
{
    const auto normal = Cross(u, v);

    return {face, plane, normal * (1.0 / Length(normal)), {center - u - v, center + u - v, center + u + v, center - u + v}};
}

//A turbulent face on the surface plane over x in [minX, maxX] across the model's whole y range, facing up or down.
static BSPTurbulentFace MakeSurfaceFace(std::uint32_t face, bool bFacingUp, double minX, double maxX, std::uint32_t plane = s_SurfacePlane)
{
    const Vector3d center{(minX + maxX) / 2.0, 0, 0};
    const Vector3d u{(maxX - minX) / 2.0, 0, 0};
    const Vector3d v{0, bFacingUp ? s_ModelExtent : -s_ModelExtent, 0};

    return MakeRectangleFace(face, plane, center, u, v);
}

//The corners of the rectangle [minX, maxX] x [minY, maxY] on the surface, counterclockwise seen from above, from the
//first'th on.
static std::vector<Vector3d> MakeSurfaceRectangle(double minX, double maxX, double minY, double maxY, std::size_t first = 0)
{
    std::vector<Vector3d> corners = {{minX, minY, 0}, {maxX, minY, 0}, {maxX, maxY, 0}, {minX, maxY, 0}};
    std::rotate(corners.begin(), corners.begin() + static_cast<std::ptrdiff_t>(first), corners.end());

    return corners;
}

//A turbulent face on the surface plane with the polygon, which must wind counterclockwise seen from above, facing up.
static BSPTurbulentFace MakeUpFace(std::uint32_t face, std::vector<Vector3d> vertices)
{
    return {face, s_SurfacePlane, {0, 0, 1}, std::move(vertices)};
}

//A body whose shell is the given air faces on the surface plane, facing up out of it.
static BSPWaterBodyShell MakeSurfaceShell(const std::vector<std::vector<Vector3d>>& airFaces)
{
    BSPWaterBodyShell shell;

    for (const auto& vertices : airFaces)
    {
        BSPWaterBoundaryFace face{BSPWaterFaceKind::Air, s_SurfacePlane, {0, 0, 1}, vertices};
        shell.faces.push_back(std::move(face));
    }

    return shell;
}

//The pool fixture's hull 0: air above the surface, water below it.
static BSPPointHull MakePoolHull()
{
    const std::int32_t airLeaf   = 0;
    const std::int32_t waterLeaf = 1;

    BSPPointHull hull;

    hull.planes       = {{{0, 0, 1}, 0.0f, s_PlaneZ}};
    hull.nodes        = {{s_SurfacePlane, {GetBSPLeafChild(airLeaf), GetBSPLeafChild(waterLeaf)}}};
    hull.leafContents = {BSPContentsEmpty, BSPContentsWater};
    hull.headNodes    = {s_RootNode};

    return hull;
}

//The split surface fixture's hull 0: the pool's, with the air above the surface split at x = 0, which splits the air
//face in two.
static BSPPointHull MakeSplitAirHull()
{
    const std::int32_t  eastLeaf   = 0;
    const std::int32_t  westLeaf   = 1;
    const std::int32_t  waterLeaf  = 2;
    const std::int32_t  airNode    = 1;
    const std::uint32_t splitPlane = 1;

    BSPPointHull hull;

    hull.planes       = {{{0, 0, 1}, 0.0f, s_PlaneZ}, {{1, 0, 0}, 0.0f, s_PlaneX}};
    hull.nodes        = {{s_SurfacePlane, {airNode, GetBSPLeafChild(waterLeaf)}}, {splitPlane, {GetBSPLeafChild(eastLeaf), GetBSPLeafChild(westLeaf)}}};
    hull.leafContents = {BSPContentsEmpty, BSPContentsEmpty, BSPContentsWater};
    hull.headNodes    = {s_RootNode};

    return hull;
}

//The half pool fixture's hull 0: below the surface, the given contents east of x = 0 and water west of it.
static BSPPointHull MakeHalfPoolHull(std::int32_t east)
{
    const std::int32_t airLeaf   = 0;
    const std::int32_t eastLeaf  = 1;
    const std::int32_t waterLeaf = 2;
    const std::int32_t belowNode = 1;

    BSPPointHull hull;

    hull.planes       = {{{0, 0, 1}, 0.0f, s_PlaneZ}, {{1, 0, 0}, 0.0f, s_PlaneX}};
    hull.nodes        = {{s_SurfacePlane, {GetBSPLeafChild(airLeaf), belowNode}}, {s_HalfPoolWallPlane, {GetBSPLeafChild(eastLeaf), GetBSPLeafChild(waterLeaf)}}};
    hull.leafContents = {BSPContentsEmpty, east, BSPContentsWater};
    hull.headNodes    = {s_RootNode};

    return hull;
}

//The two pools fixture's hull 0.
static BSPPointHull MakeTwoPoolsHull()
{
    const std::int32_t  airLeaf       = 0;
    const std::int32_t  eastLeaf      = 1;
    const std::int32_t  solidLeaf     = 2;
    const std::int32_t  westLeaf      = 3;
    const std::int32_t  belowNode     = 1;
    const std::int32_t  westNode      = 2;
    const std::uint32_t eastWallPlane = 1;
    const std::uint32_t westWallPlane = 2;

    BSPPointHull hull;

    hull.planes = {{{0, 0, 1}, 0.0f, s_PlaneZ}, {{1, 0, 0}, s_PoolGap, s_PlaneX}, {{1, 0, 0}, -s_PoolGap, s_PlaneX}};
    hull.nodes  = {
        {s_SurfacePlane, {GetBSPLeafChild(airLeaf), belowNode}},
        {eastWallPlane, {GetBSPLeafChild(eastLeaf), westNode}},
        {westWallPlane, {GetBSPLeafChild(solidLeaf), GetBSPLeafChild(westLeaf)}},
    };
    hull.leafContents = {BSPContentsEmpty, BSPContentsWater, BSPContentsSolid, BSPContentsWater};
    hull.headNodes    = {s_RootNode};

    return hull;
}

//The both ways fixture's hull 0: the surface splits at x = 0 above and below; below it west of x = 0, the floor and
//then the column split the air pocket from the pool and the column.
static BSPPointHull MakeBothWaysHull()
{
    const std::int32_t eastAirLeaf = 0;
    const std::int32_t westWater   = 1;
    const std::int32_t eastWater   = 2;
    const std::int32_t poolWater   = 3;
    const std::int32_t pocketAir   = 4;
    const std::int32_t columnWater = 5;
    const std::int32_t aboveNode   = 1;
    const std::int32_t belowNode   = 2;
    const std::int32_t floorNode   = 3;
    const std::int32_t columnNode  = 4;

    BSPPointHull hull;

    hull.planes = {
        {{0, 0, 1}, 0.0f, s_PlaneZ},
        {{1, 0, 0}, 0.0f, s_PlaneX},
        {{0, 0, 1}, s_BothWaysFloor, s_PlaneZ},
        {{1, 0, 0}, s_BothWaysColumnX, s_PlaneX},
    };

    hull.nodes = {
        {s_SurfacePlane, {aboveNode, belowNode}},
        {s_BothWaysMiddlePlane, {GetBSPLeafChild(eastAirLeaf), GetBSPLeafChild(westWater)}},
        {s_BothWaysMiddlePlane, {GetBSPLeafChild(eastWater), floorNode}},
        {s_BothWaysFloorPlane, {columnNode, GetBSPLeafChild(poolWater)}},
        {s_BothWaysColumnPlane, {GetBSPLeafChild(pocketAir), GetBSPLeafChild(columnWater)}},
    };

    hull.leafContents = {BSPContentsEmpty, BSPContentsWater, BSPContentsWater, BSPContentsWater, BSPContentsEmpty, BSPContentsWater};
    hull.headNodes    = {s_RootNode};

    return hull;
}

//The brush fixture's planes, one per side of the box, and the hull 0 of its inline model: a chain of nodes whose
//outer sides hold the air and whose last inner side holds the box, solid as the compile tools leave a brush entity's
//brush. Both models' roots name the chain; only the brush model's water is found.
constexpr std::uint32_t s_BoxEastPlane   = 0;
constexpr std::uint32_t s_BoxWestPlane   = 1;
constexpr std::uint32_t s_BoxNorthPlane  = 2;
constexpr std::uint32_t s_BoxSouthPlane  = 3;
constexpr std::uint32_t s_BoxTopPlane    = 4;
constexpr std::uint32_t s_BoxBottomPlane = 5;

static BSPPointHull MakeBoxHull()
{
    const std::int32_t airLeaf    = 0;
    const std::int32_t brushLeaf  = 1;
    const std::int32_t westNode   = 1;
    const std::int32_t northNode  = 2;
    const std::int32_t southNode  = 3;
    const std::int32_t topNode    = 4;
    const std::int32_t bottomNode = 5;
    const auto         air        = GetBSPLeafChild(airLeaf);

    BSPPointHull hull;

    hull.planes = {
        {{1, 0, 0}, s_BoxHalfWidth, s_PlaneX},
        {{1, 0, 0}, -s_BoxHalfWidth, s_PlaneX},
        {{0, 1, 0}, s_BoxHalfWidth, s_PlaneY},
        {{0, 1, 0}, -s_BoxHalfWidth, s_PlaneY},
        {{0, 0, 1}, 0.0f, s_PlaneZ},
        {{0, 0, 1}, -s_BoxDepth, s_PlaneZ},
    };

    hull.nodes = {
        {s_BoxEastPlane, {air, westNode}},
        {s_BoxWestPlane, {northNode, air}},
        {s_BoxNorthPlane, {air, southNode}},
        {s_BoxSouthPlane, {topNode, air}},
        {s_BoxTopPlane, {air, bottomNode}},
        {s_BoxBottomPlane, {GetBSPLeafChild(brushLeaf), air}},
    };

    hull.leafContents = {BSPContentsEmpty, BSPContentsSolid};
    hull.headNodes    = {s_RootNode, s_RootNode};

    return hull;
}

//The noisy apex fixture's hull 0: air above the surface; below it, the wedge's south arm, its north arm and its floor
//each keep the water on their fronts and the solid behind.
static BSPPointHull MakeNoisyApexHull()
{
    const std::int32_t  airLeaf       = 0;
    const std::int32_t  solidLeaf     = 1;
    const std::int32_t  waterLeaf     = 2;
    const std::int32_t  southArmNode  = 1;
    const std::int32_t  northArmNode  = 2;
    const std::int32_t  floorNode     = 3;
    const std::uint32_t southArmPlane = 1;
    const std::uint32_t northArmPlane = 2;
    const std::uint32_t floorPlane    = 3;
    const auto          solid         = GetBSPLeafChild(solidLeaf);

    BSPPointHull hull;

    hull.planes = {
        {{0, 0, 1}, 0.0f, s_PlaneZ},
        {{1, 1, 0}, s_ApexX, s_PlaneAnyX},
        {{1, -1, 0}, s_ApexX, s_PlaneAnyX},
        {{s_ApexFloorTilt, 1, 1}, s_ApexFloorTilt * s_ApexX, s_PlaneAnyX},
    };

    hull.nodes = {
        {s_SurfacePlane, {GetBSPLeafChild(airLeaf), southArmNode}},
        {southArmPlane, {northArmNode, solid}},
        {northArmPlane, {floorNode, solid}},
        {floorPlane, {GetBSPLeafChild(waterLeaf), solid}},
    };

    hull.leafContents = {BSPContentsEmpty, BSPContentsSolid, BSPContentsWater};
    hull.headNodes    = {s_RootNode};

    return hull;
}

//The turbulent faces of the box's six sides, each facing out of it.
static std::vector<BSPTurbulentFace> MakeBoxFaces()
{
    const double   halfWidth = s_BoxHalfWidth;
    const double   halfDepth = s_BoxDepth / 2.0;
    const Vector3d x{halfWidth, 0, 0};
    const Vector3d y{0, halfWidth, 0};
    const Vector3d zSide{0, 0, halfDepth};

    return {
        MakeRectangleFace(s_BoxEastPlane, s_BoxEastPlane, {halfWidth, 0, -halfDepth}, y, zSide),
        MakeRectangleFace(s_BoxWestPlane, s_BoxWestPlane, {-halfWidth, 0, -halfDepth}, zSide, y),
        MakeRectangleFace(s_BoxNorthPlane, s_BoxNorthPlane, {0, halfWidth, -halfDepth}, zSide, x),
        MakeRectangleFace(s_BoxSouthPlane, s_BoxSouthPlane, {0, -halfWidth, -halfDepth}, x, zSide),
        MakeRectangleFace(s_BoxTopPlane, s_BoxTopPlane, {0, 0, 0}, x, y),
        MakeRectangleFace(s_BoxBottomPlane, s_BoxBottomPlane, {0, 0, -s_BoxDepth}, y, x),
    };
}

//The both ways fixture's faces from the air off the surface plane, each facing out of the body.
static std::vector<BSPTurbulentFace> MakeBothWaysSideFaces()
{
    const double   floor  = s_BothWaysFloor;
    const double   column = s_BothWaysColumnX;
    const double   above  = s_ModelExtent / 2.0;
    const double   pocket = floor / 2.0;
    const Vector3d acrossY{0, s_ModelExtent, 0};
    const Vector3d aboveZ{0, 0, above};
    const Vector3d pocketZ{0, 0, -pocket};
    const Vector3d floorX{-column / 2.0, 0, 0};

    return {
        MakeRectangleFace(s_BothWaysAboveFace, s_BothWaysMiddlePlane, {0, 0, above}, acrossY, aboveZ),
        MakeRectangleFace(s_BothWaysPocketFace, s_BothWaysMiddlePlane, {0, 0, pocket}, pocketZ, acrossY),
        MakeRectangleFace(s_BothWaysFloorFace, s_BothWaysFloorPlane, {column / 2.0, 0, floor}, floorX, acrossY),
        MakeRectangleFace(s_BothWaysColumnFace, s_BothWaysColumnPlane, {column, 0, pocket}, acrossY, pocketZ),
    };
}

//A model's water, its bodies and shells, and their surfaces.
struct SurfaceFixture
{
    BSPModelWater                  water;
    std::vector<BSPWaterBody>      bodies;
    std::vector<BSPWaterBodyShell> shells;
    BSPWaterSurfaces               surfaces;
};

//Finds the water's bodies and shells in the hull and matches their surfaces within the budget.
static SurfaceFixture FindSurfaces(const BSPPointHull& hull, const BSPModelWater& water, const std::vector<BSPTurbulentFace>& faces, const BSPWaterBudget& budget)
{
    const auto fragments = FindWaterFragments(water, hull);

    SurfaceFixture fixture;
    fixture.water    = water;
    fixture.bodies   = FindWaterBodies(water, fragments);
    fixture.shells   = FindWaterBodyShells(fixture.bodies, fixture.water, hull, fragments);
    fixture.surfaces = MatchWaterSurfaces(fixture.shells, faces, budget);

    return fixture;
}

static SurfaceFixture FindWorldSurfaces(const BSPPointHull& hull, const std::vector<BSPTurbulentFace>& faces, const BSPWaterBudget& budget)
{
    return FindSurfaces(hull, FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs()), faces, budget);
}

//Matches the surfaces within the default budget, which every fixture stays within: each body has a surface.
static SurfaceFixture MatchSurfaces(const BSPPointHull& hull, const BSPModelWater& water, const std::vector<BSPTurbulentFace>& faces)
{
    auto fixture = FindSurfaces(hull, water, faces, {});
    Require(fixture.surfaces.bWithinBudget && fixture.surfaces.bodies.size() == fixture.shells.size(), "the default budget matches every body's surface");

    return fixture;
}

static SurfaceFixture MatchWorldSurfaces(const BSPPointHull& hull, const std::vector<BSPTurbulentFace>& faces)
{
    return MatchSurfaces(hull, FindModelWater(hull, s_WorldModel, MakeModelMins(), MakeModelMaxs()), faces);
}

//Matches the faces with the shells within the default budget: each body has a surface.
static std::vector<BSPWaterBodySurface> MatchShells(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPTurbulentFace>& faces)
{
    auto surfaces = MatchWaterSurfaces(shells, faces);
    Require(surfaces.bWithinBudget && surfaces.bodies.size() == shells.size(), "the default budget matches every shell's surface");

    return std::move(surfaces.bodies);
}

//Whether the surface matches: it has neither flag.
static bool IsMatched(const BSPWaterBodySurface& surface)
{
    return !surface.bUncovered && !surface.bOverhanging;
}

//Whether the surface's faces are the expected ones, in order, facing as expected.
static bool HasFaces(const BSPWaterBodySurface& surface, const std::vector<BSPWaterSurfaceFace>& expected)
{
    if (surface.faces.size() != expected.size())
        return false;

    for (std::size_t i = 0; i < expected.size(); ++i)
    {
        if (surface.faces[i].face != expected[i].face || surface.faces[i].bFacesOut != expected[i].bFacesOut)
            return false;
    }

    return true;
}

//The index of the body whose water contents is given, or the body count when none is; the fixtures that use it have
//one body of each.
static std::size_t FindBodyOfContents(const SurfaceFixture& fixture, std::int32_t contents)
{
    for (std::size_t i = 0; i < fixture.bodies.size(); ++i)
    {
        if (fixture.bodies[i].contents == contents)
            return i;
    }

    return fixture.bodies.size();
}

//The shell's first air face, or null when it has none.
static const BSPWaterBoundaryFace* FindAirFace(const BSPWaterBodyShell& shell)
{
    for (const auto& face : shell.faces)
    {
        if (face.kind == BSPWaterFaceKind::Air)
            return &face;
    }

    return nullptr;
}

//Whether the polygon has vertices on both sides of x.
static bool IsAcrossX(const std::vector<Vector3d>& polygon, double x)
{
    bool bWest = false;
    bool bEast = false;

    for (const auto& vertex : polygon)
    {
        bWest = bWest || vertex.x < x;
        bEast = bEast || vertex.x > x;
    }

    return bWest && bEast;
}

//The index of the body with an air face across x, or the body count when none has one.
static std::size_t FindBodyAcrossX(const SurfaceFixture& fixture, double x)
{
    for (std::size_t i = 0; i < fixture.shells.size(); ++i)
    {
        for (const auto& face : fixture.shells[i].faces)
        {
            if (face.kind == BSPWaterFaceKind::Air && IsAcrossX(face.vertices, x))
                return i;
        }
    }

    return fixture.shells.size();
}

//The surface's entry for the face, or null when it does not list it.
static const BSPWaterSurfaceFace* FindSurfaceFace(const BSPWaterBodySurface& surface, std::uint32_t face)
{
    for (const auto& surfaceFace : surface.faces)
    {
        if (surfaceFace.face == face)
            return &surfaceFace;
    }

    return nullptr;
}

//A pool whose surface has a face from the air and its mirror from the water matches, the first facing out of the body
//and the second into it. The shell's air face keeps the surface's plane, by which the faces are found.
static void TestPoolSurface()
{
    const auto fixture = MatchWorldSurfaces(MakePoolHull(), {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent), MakeSurfaceFace(s_SecondFace, false, -s_ModelExtent, s_ModelExtent)});

    Require(fixture.surfaces.bodies.size() == s_OneBody, "the pool is one body");
    Require(fixture.shells.front().faces.size() == s_OneFace && fixture.shells.front().faces.front().plane == s_SurfacePlane, "the pool's air face is on the surface's plane");

    const auto& surface = fixture.surfaces.bodies.front();
    Require(IsMatched(surface), "the faces cover the pool's surface and only it");
    Require(HasFaces(surface, {{s_FirstFace, true}, {s_SecondFace, false}}), "the face from the air faces out, its mirror in");
}

//Faces split elsewhere than the air faces still cover them together.
static void TestSplitSurface()
{
    const std::vector<BSPTurbulentFace> faces = {
        MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_FaceSplitX),
        MakeSurfaceFace(s_SecondFace, true, s_FaceSplitX, s_ModelExtent),
        MakeSurfaceFace(s_ThirdFace, false, -s_ModelExtent, s_MirrorSplitX),
        MakeSurfaceFace(s_FourthFace, false, s_MirrorSplitX, s_ModelExtent),
    };

    const auto fixture = MatchWorldSurfaces(MakeSplitAirHull(), faces);

    Require(fixture.shells.size() == s_OneBody && fixture.shells.front().faces.size() == s_TwoAirFaces, "the split air gives the pool two air faces");

    const auto& surface = fixture.surfaces.bodies.front();
    Require(IsMatched(surface), "faces split elsewhere than the air faces cover them together");
    Require(HasFaces(surface, {{s_FirstFace, true}, {s_SecondFace, true}, {s_ThirdFace, false}, {s_FourthFace, false}}), "every split face is on the surface once, in order");
}

//A surface is uncovered where no face from the air is over it: the mirror from the water does not cover it, and neither
//does a face on a plane that only duplicates the surface's.
static void TestUncoveredSurface()
{
    const auto half = MatchWorldSurfaces(MakePoolHull(), {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, 0), MakeSurfaceFace(s_SecondFace, false, -s_ModelExtent, s_ModelExtent)});
    Require(half.surfaces.bodies.front().bUncovered && !half.surfaces.bodies.front().bOverhanging, "half a surface from the air leaves it uncovered");

    const auto mirror = MatchWorldSurfaces(MakePoolHull(), {MakeSurfaceFace(s_SecondFace, false, -s_ModelExtent, s_ModelExtent)});
    Require(mirror.surfaces.bodies.front().bUncovered, "the mirror alone does not cover the surface");
    Require(HasFaces(mirror.surfaces.bodies.front(), {{s_SecondFace, false}}), "the mirror is still on the surface");

    const auto  none    = MatchWorldSurfaces(MakePoolHull(), {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent, s_OtherPlane)});
    const auto& without = none.surfaces.bodies.front();
    Require(without.bUncovered && without.faces.empty() && !without.bInvisible, "a surface without faces is uncovered when its model has faces elsewhere");

    const auto duplicate = MatchWorldSurfaces(MakePoolHull(), {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent, s_DuplicatePlane)});
    Require(duplicate.surfaces.bodies.front().bUncovered && duplicate.surfaces.bodies.front().faces.empty(), "a face on a duplicate of the surface's plane matches nothing");
}

//A face that reaches past the water's air faces overhangs; a face on no air face, such as one over the solid next to
//the water, on the water's boundary with the solid or on another plane, is on no surface.
static void TestOverhangingSurface()
{
    const auto hull = MakeHalfPoolHull(BSPContentsSolid);

    const auto  overhang = MatchWorldSurfaces(hull, {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_FaceSplitX)});
    const auto& surface  = overhang.surfaces.bodies.front();
    Require(surface.bOverhanging && !surface.bUncovered, "a face that reaches over the solid overhangs the water it covers");

    const Vector3d wallCenter{0, 0, -s_ModelExtent / 2.0};
    const Vector3d wallU{0, s_ModelExtent, 0};
    const Vector3d wallV{0, 0, s_ModelExtent / 2.0};

    const std::vector<BSPTurbulentFace> faces = {
        MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, 0),
        MakeSurfaceFace(s_SecondFace, true, s_FaceSplitX, s_ModelExtent),
        MakeSurfaceFace(s_ThirdFace, true, -s_ModelExtent, s_ModelExtent, s_OtherPlane),
        MakeRectangleFace(s_FourthFace, s_HalfPoolWallPlane, wallCenter, wallU, wallV),
    };

    const auto decorated = MatchWorldSurfaces(hull, faces);
    Require(IsMatched(decorated.surfaces.bodies.front()), "faces off the water do not touch its surface");
    Require(HasFaces(decorated.surfaces.bodies.front(), {{s_FirstFace, true}}), "only the face over the water is on its surface");
}

//Two bodies take the faces over each, and a face over both overhangs both.
static void TestTwoBodies()
{
    const auto pools = MatchWorldSurfaces(MakeTwoPoolsHull(), {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, -s_PoolGap), MakeSurfaceFace(s_SecondFace, true, s_PoolGap, s_ModelExtent)});

    //Each pool's air face is across the middle of the pool, which tells the pools apart whatever their order.
    const double poolMiddle = (s_ModelExtent + s_PoolGap) / 2.0;
    const auto   westPool   = FindBodyAcrossX(pools, -poolMiddle);
    const auto   eastPool   = FindBodyAcrossX(pools, poolMiddle);

    Require(pools.surfaces.bodies.size() == s_TwoBodies && westPool < s_TwoBodies && eastPool < s_TwoBodies && westPool != eastPool, "the pools are two bodies");
    Require(IsMatched(pools.surfaces.bodies[westPool]) && IsMatched(pools.surfaces.bodies[eastPool]), "each pool's face covers it");
    Require(HasFaces(pools.surfaces.bodies[westPool], {{s_FirstFace, true}}) && HasFaces(pools.surfaces.bodies[eastPool], {{s_SecondFace, true}}), "each pool has only its own face");

    //Water and lava meet under the surface, so their air faces meet along x = 0 with no gap between: only the rule for
    //a face on two bodies tells that the face reaches past each.
    const auto liquids = MatchWorldSurfaces(MakeHalfPoolHull(BSPContentsLava), {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent)});
    const auto water   = FindBodyOfContents(liquids, BSPContentsWater);
    const auto lava    = FindBodyOfContents(liquids, BSPContentsLava);

    Require(liquids.surfaces.bodies.size() == s_TwoBodies && water < s_TwoBodies && lava < s_TwoBodies, "the water and the lava are two bodies");
    Require(liquids.surfaces.bodies[water].bOverhanging && liquids.surfaces.bodies[lava].bOverhanging, "a face over both bodies overhangs both");
    Require(HasFaces(liquids.surfaces.bodies[water], {{s_FirstFace, true}}) && HasFaces(liquids.surfaces.bodies[lava], {{s_FirstFace, true}}), "the face is on both surfaces");

    //Faces that meet where the bodies do touch the other body only along an edge, which is no overlap.
    const auto apart = MatchWorldSurfaces(MakeHalfPoolHull(BSPContentsLava), {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, 0), MakeSurfaceFace(s_SecondFace, true, 0, s_ModelExtent)});
    Require(IsMatched(apart.surfaces.bodies[water]) && IsMatched(apart.surfaces.bodies[lava]), "a face over each body matches it");
    Require(HasFaces(apart.surfaces.bodies[water], {{s_FirstFace, true}}) && HasFaces(apart.surfaces.bodies[lava], {{s_SecondFace, true}}), "each face is on its own body's surface only");
}

//A body with air faces on both sides of one plane takes a face from the air over each; a face that lies on both
//faces out of the body on one and into it on the other, and overhangs.
static void TestBothWaysSurface()
{
    auto faces = MakeBothWaysSideFaces();
    faces.push_back(MakeSurfaceFace(s_FirstFace, true, 0, s_ModelExtent));
    faces.push_back(MakeSurfaceFace(s_SecondFace, false, s_BothWaysColumnX, 0));

    const auto matched = MatchWorldSurfaces(MakeBothWaysHull(), faces);
    Require(matched.surfaces.bodies.size() == s_OneBody, "the water both ways of the surface is one body");

    const auto& surface = matched.surfaces.bodies.front();
    Require(IsMatched(surface) && surface.faces.size() == faces.size(), "the faces from the air cover the body");

    const auto* pEast = FindSurfaceFace(surface, s_FirstFace);
    const auto* pWest = FindSurfaceFace(surface, s_SecondFace);
    Require(pEast && pEast->bFacesOut && pWest && pWest->bFacesOut, "the face up and the face down both face out of the body");

    faces.push_back(MakeSurfaceFace(s_ThirdFace, true, -s_StraddleHalfWidth, s_StraddleHalfWidth));
    const auto straddled = MatchWorldSurfaces(MakeBothWaysHull(), faces);

    Require(straddled.surfaces.bodies.front().bOverhanging && !straddled.surfaces.bodies.front().bUncovered, "a face that faces out of the body and into it overhangs");
}

//Gaps and overhangs narrower than the tolerance do not count; wider ones do.
static void TestSurfaceTolerance()
{
    const auto pool = MakePoolHull();

    const auto narrowGap = MatchWorldSurfaces(pool, {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent - s_NarrowStrip)});
    Require(IsMatched(narrowGap.surfaces.bodies.front()), "a gap narrower than the tolerance is covered");

    const auto wideGap = MatchWorldSurfaces(pool, {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent - s_WideStrip)});
    Require(wideGap.surfaces.bodies.front().bUncovered, "a gap wider than the tolerance is uncovered");

    const auto halfPool = MakeHalfPoolHull(BSPContentsSolid);

    const auto narrowOverhang = MatchWorldSurfaces(halfPool, {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_NarrowStrip)});
    Require(IsMatched(narrowOverhang.surfaces.bodies.front()), "an overhang narrower than the tolerance does not count");

    const auto wideOverhang = MatchWorldSurfaces(halfPool, {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_WideStrip)});
    Require(wideOverhang.surfaces.bodies.front().bOverhanging, "an overhang wider than the tolerance counts");
}

//Far from the origin the tolerance grows with the coordinates, as their float rounding does: a gap or an overhang
//wider than BSPWaterVertexRounding is within it there.
static void TestFarSurfaceTolerance()
{
    const double minX      = s_FarPoolX - s_ModelExtent;
    const double maxX      = s_FarPoolX + s_ModelExtent;
    const double tolerance = maxX * BSPWaterRoundingPerUnit;
    const double narrow    = tolerance / 2.0;
    const double wide      = tolerance * 2.0;
    Require(narrow > BSPWaterVertexRounding, "half the far pool's tolerance is wider than the tolerance near the origin");

    const auto shell = MakeSurfaceShell({MakeSurfaceRectangle(minX, maxX, -s_ModelExtent, s_ModelExtent)});

    const auto narrowGap = MatchShells({shell}, {MakeUpFace(s_FirstFace, MakeSurfaceRectangle(minX, maxX - narrow, -s_ModelExtent, s_ModelExtent))});
    Require(IsMatched(narrowGap.front()), "a gap narrower than the far tolerance is covered");

    const auto wideGap = MatchShells({shell}, {MakeUpFace(s_FirstFace, MakeSurfaceRectangle(minX, maxX - wide, -s_ModelExtent, s_ModelExtent))});
    Require(wideGap.front().bUncovered, "a gap wider than the far tolerance is uncovered");

    const auto narrowOverhang = MatchShells({shell}, {MakeUpFace(s_FirstFace, MakeSurfaceRectangle(minX, maxX + narrow, -s_ModelExtent, s_ModelExtent))});
    Require(IsMatched(narrowOverhang.front()), "an overhang narrower than the far tolerance does not count");

    const auto wideOverhang = MatchShells({shell}, {MakeUpFace(s_FirstFace, MakeSurfaceRectangle(minX, maxX + wide, -s_ModelExtent, s_ModelExtent))});
    Require(wideOverhang.front().bOverhanging, "an overhang wider than the far tolerance counts");
}

//A gap wider than the tolerance stays uncovered however the faces beside it split it into strips each narrower than
//the tolerance, and a narrower gap stays covered: the gap runs along the air face's east edge, s_SplitGap wide beside
//the south face and s_SplitStrip beside the north one. Every rotation of the faces' vertices and both orders of the
//faces cut it differently.
static void TestSplitGap()
{
    const auto shell = MakeSurfaceShell({MakeSurfaceRectangle(-s_ModelExtent, s_ModelExtent, -s_ModelExtent, s_ModelExtent)});

    for (std::size_t northFirst = 0; northFirst < s_RectangleVertices; ++northFirst)
    {
        for (std::size_t southFirst = 0; southFirst < s_RectangleVertices; ++southFirst)
        {
            const auto north       = MakeUpFace(s_FirstFace, MakeSurfaceRectangle(-s_ModelExtent, s_ModelExtent - s_SplitStrip, 0, s_ModelExtent, northFirst));
            const auto wideSouth   = MakeUpFace(s_SecondFace, MakeSurfaceRectangle(-s_ModelExtent, s_ModelExtent - s_SplitGap, -s_ModelExtent, 0, southFirst));
            const auto narrowSouth = MakeUpFace(s_SecondFace, MakeSurfaceRectangle(-s_ModelExtent, s_ModelExtent - s_SplitStrip, -s_ModelExtent, 0, southFirst));

            Require(MatchShells({shell}, {north, wideSouth}).front().bUncovered && MatchShells({shell}, {wideSouth, north}).front().bUncovered, "a gap wider than the tolerance is uncovered however it is split");
            Require(IsMatched(MatchShells({shell}, {north, narrowSouth}).front()) && IsMatched(MatchShells({shell}, {narrowSouth, north}).front()), "a gap narrower than the tolerance is covered however it is split");
        }
    }
}

//Likewise an overhang wider than the tolerance counts however the air faces under the face split it, and a narrower
//one does not: the face reaches s_SplitGap past the south air face and s_SplitStrip past the north one.
static void TestSplitOverhang()
{
    const auto wideFace   = MakeUpFace(s_FirstFace, MakeSurfaceRectangle(-s_ModelExtent, s_ModelExtent + s_SplitGap, -s_ModelExtent, s_ModelExtent));
    const auto narrowFace = MakeUpFace(s_FirstFace, MakeSurfaceRectangle(-s_ModelExtent, s_ModelExtent + s_SplitStrip, -s_ModelExtent, s_ModelExtent));

    for (std::size_t northFirst = 0; northFirst < s_RectangleVertices; ++northFirst)
    {
        for (std::size_t southFirst = 0; southFirst < s_RectangleVertices; ++southFirst)
        {
            const auto north = MakeSurfaceRectangle(-s_ModelExtent, s_ModelExtent + s_SplitStrip, 0, s_ModelExtent, northFirst);
            const auto south = MakeSurfaceRectangle(-s_ModelExtent, s_ModelExtent, -s_ModelExtent, 0, southFirst);

            for (const auto& shell : {MakeSurfaceShell({north, south}), MakeSurfaceShell({south, north})})
            {
                const auto wide = MatchShells({shell}, {wideFace});
                Require(wide.front().bOverhanging && !wide.front().bUncovered, "an overhang wider than the tolerance counts however it is split");
                Require(IsMatched(MatchShells({shell}, {narrowFace}).front()), "an overhang narrower than the tolerance does not count however it is split");
            }
        }
    }
}

//An air face is covered only by the faces its body takes: faces that each overlap a thin air face by less than the
//tolerance do not lie on it, so they neither cover it nor are on its surface. A face the body takes over its other air
//face covers the thin one beside it, up to a gap narrower than the tolerance.
static void TestThinAirFace()
{
    const auto thin = MakeSurfaceRectangle(0, s_SplitGap, -s_ModelExtent, s_ModelExtent);
    const auto west = MakeUpFace(s_FirstFace, MakeSurfaceRectangle(-s_ModelExtent, s_SplitStrip, -s_ModelExtent, s_ModelExtent));
    const auto east = MakeUpFace(s_SecondFace, MakeSurfaceRectangle(s_SplitStrip, s_ModelExtent, -s_ModelExtent, s_ModelExtent));

    const auto alone = MatchShells({MakeSurfaceShell({thin})}, {west, east});
    Require(alone.front().bUncovered && alone.front().faces.empty(), "faces that only touch a thin air face neither cover it nor lie on it");

    const auto wide   = MakeSurfaceRectangle(-s_ModelExtent, 0, -s_ModelExtent, s_ModelExtent);
    const auto joined = MatchShells({MakeSurfaceShell({wide, thin})}, {west});
    Require(IsMatched(joined.front()) && HasFaces(joined.front(), {{s_FirstFace, true}}), "a face the body takes covers its thin air face too");
}

//Only the body's own air faces bound a face on it: a face that reaches past its body over a strip as wide as the
//tolerance, short of the next body's air face, overhangs, though that air face moved out by half the tolerance would
//cover what is past its own.
static void TestReachPastStrip()
{
    const auto water = MakeSurfaceShell({MakeSurfaceRectangle(-s_ModelExtent, 0, -s_ModelExtent, s_ModelExtent)});
    const auto next  = MakeSurfaceShell({MakeSurfaceRectangle(BSPWaterVertexRounding, s_ModelExtent, -s_ModelExtent, s_ModelExtent)});
    const auto face  = MakeUpFace(s_FirstFace, MakeSurfaceRectangle(-s_ModelExtent, s_SplitGap, -s_ModelExtent, s_ModelExtent));

    const auto bodies = MatchShells({water, next}, {face});
    Require(bodies.front().bOverhanging && HasFaces(bodies.front(), {{s_FirstFace, true}}), "a face that reaches over the strip past its body overhangs it");
    Require(bodies.back().faces.empty(), "the face does not lie on the next body");
}

//A triangle covers only itself, and a triangular air face takes only what is over it: the halves of a square either
//side of its diagonal cover the pool's square air face together, not alone, and a square over a triangular air face
//reaches past it.
static void TestTriangleSurface()
{
    const Vector3d southWest{-s_ModelExtent, -s_ModelExtent, 0};
    const Vector3d southEast{s_ModelExtent, -s_ModelExtent, 0};
    const Vector3d northEast{s_ModelExtent, s_ModelExtent, 0};
    const Vector3d northWest{-s_ModelExtent, s_ModelExtent, 0};

    const auto eastHalf = MakeUpFace(s_FirstFace, {southWest, southEast, northEast});
    const auto westHalf = MakeUpFace(s_SecondFace, {southWest, northEast, northWest});

    const auto halves = MatchWorldSurfaces(MakePoolHull(), {eastHalf, westHalf});
    Require(IsMatched(halves.surfaces.bodies.front()), "the two halves of a square cover the pool");

    const auto half = MatchWorldSurfaces(MakePoolHull(), {eastHalf});
    Require(half.surfaces.bodies.front().bUncovered, "half a square leaves the pool uncovered");

    const auto triangle = MakeSurfaceShell({eastHalf.vertices});
    const auto square   = MakeUpFace(s_FirstFace, {southWest, southEast, northEast, northWest});
    Require(IsMatched(MatchShells({triangle}, {eastHalf}).front()), "a triangle covers a triangular air face");
    Require(MatchShells({triangle}, {square}).front().bOverhanging, "a square over a triangular air face reaches past it");
}

//A gap or an overhang exactly as wide as the tolerance does not count, whatever the rounding of slanted edges leaves
//where the faces' moved edges meet: a square air face, and a face over it with one side moved in, or out, by the
//tolerance, at every turn.
static void TestToleranceBoundary()
{
    const double quarterTurn = std::acos(0.0);
    const double halfWidth   = s_ModelExtent / 2.0;

    for (std::size_t turn = 0; turn < s_BoundaryTurns; ++turn)
    {
        const double   angle = quarterTurn * static_cast<double>(turn) / static_cast<double>(s_BoundaryTurns);
        const Vector3d across{std::cos(angle), std::sin(angle), 0};
        const Vector3d u = across * halfWidth;
        const Vector3d v{-u.y, u.x, 0};
        const Vector3d moved = across * BSPWaterVertexRounding;

        const auto shell     = MakeSurfaceShell({{u * -1.0 - v, u - v, u + v, u * -1.0 + v}});
        const auto gapFace   = MakeUpFace(s_FirstFace, {u * -1.0 - v, u - moved - v, u - moved + v, u * -1.0 + v});
        const auto reachFace = MakeUpFace(s_FirstFace, {u * -1.0 - v, u + moved - v, u + moved + v, u * -1.0 + v});

        Require(IsMatched(MatchShells({shell}, {gapFace}).front()), "a gap as wide as the tolerance does not count");
        Require(IsMatched(MatchShells({shell}, {reachFace}).front()), "an overhang as wide as the tolerance does not count");
    }
}

//Clipping the surface by three planes through one point leaves the air face's corner there as vertices a few rounding
//steps apart, whose edge can point any way. A face over the wedge, its corner exact, still covers it and only it.
static void TestNoisyApexSurface()
{
    const double reach = s_ModelExtent - s_ApexX;
    const auto   wedge = MakeUpFace(s_FirstFace, {{s_ApexX, 0, 0}, {s_ModelExtent, -reach, 0}, {s_ModelExtent, reach, 0}});

    const auto fixture = MatchWorldSurfaces(MakeNoisyApexHull(), {wedge});
    Require(fixture.surfaces.bodies.size() == s_OneBody, "the wedge is one body");

    const auto* pAirFace = FindAirFace(fixture.shells.front());
    Require(pAirFace && pAirFace->vertices.size() > wedge.vertices.size(), "clipping leaves the apex as two vertices");

    const auto& surface = fixture.surfaces.bodies.front();
    Require(IsMatched(surface) && HasFaces(surface, {{s_FirstFace, true}}), "a face over the wedge covers it and only it");
}

//A compile tool adds a vertex on a face's edge where another face's corner meets it, and rounds it to float, which can
//dip it into the face: far from the origin, the edge from the face's corner to it then points away from the rest of
//the edge by more than the tolerance at the edge's other end. The face still covers its air face.
static void TestRoundedVertexSurface()
{
    const double northEndY = s_FarEdgeY + s_FarEdgeRise;
    const double exactY    = s_FarEdgeY + s_FarEdgeRise * s_TJunctionX / s_FarEdgeX;
    const double roundedY  = static_cast<float>(exactY);
    Require(roundedY < exactY, "the added vertex rounds into the face");

    const std::vector<Vector3d> air  = {{0, 0, 0}, {s_FarEdgeX, 0, 0}, {s_FarEdgeX, northEndY, 0}, {0, s_FarEdgeY, 0}};
    const std::vector<Vector3d> face = {{0, 0, 0}, {s_FarEdgeX, 0, 0}, {s_FarEdgeX, northEndY, 0}, {s_TJunctionX, roundedY, 0}, {0, s_FarEdgeY, 0}};

    const auto bodies = MatchShells({MakeSurfaceShell({air})}, {MakeUpFace(s_FirstFace, face)});
    Require(IsMatched(bodies.front()) && HasFaces(bodies.front(), {{s_FirstFace, true}}), "a face with a rounded vertex on its edge covers its air face");
}

//A face without area covers nothing and is on no surface.
static void TestFaceWithoutArea()
{
    const BSPTurbulentFace line{s_ThirdFace, s_SurfacePlane, {0, 0, 1}, {{-s_ModelExtent, 0, 0}, {0, 0, 0}, {s_ModelExtent, 0, 0}}};

    const auto alone = MatchWorldSurfaces(MakePoolHull(), {line});
    Require(alone.surfaces.bodies.front().bUncovered && alone.surfaces.bodies.front().faces.empty(), "a face without area covers nothing");

    const auto beside = MatchWorldSurfaces(MakePoolHull(), {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent), line});
    Require(IsMatched(beside.surfaces.bodies.front()) && HasFaces(beside.surfaces.bodies.front(), {{s_FirstFace, true}}), "a face without area is on no surface");
}

//A brush entity's water borders the air on every side of its brush, so its faces, all facing out, must cover all six;
//a side without a turbulent face leaves it uncovered.
static void TestBrushWaterSurface()
{
    const auto hull  = MakeBoxHull();
    const auto water = FindBrushWater(hull, s_BrushModel, MakeModelMins(), MakeModelMaxs(), BSPContentsWater);
    auto       faces = MakeBoxFaces();

    const auto box = MatchSurfaces(hull, water, faces);
    Require(box.shells.size() == s_OneBody && box.shells.front().faces.size() == BSPBoxPlanes, "the box has an air face on each side");

    for (const auto& face : box.shells.front().faces)
    {
        const auto& side = faces[face.plane];
        Require(face.kind == BSPWaterFaceKind::Air && Dot(face.outward, side.normal) > 0, "each air face is on its side's plane, facing out");
    }

    const auto& surface = box.surfaces.bodies.front();
    Require(IsMatched(surface) && surface.faces.size() == BSPBoxPlanes, "the six faces cover the box");

    for (const auto& face : surface.faces)
        Require(face.bFacesOut, "every face of the brush faces out");

    faces.pop_back();
    const auto open = MatchSurfaces(hull, water, faces);
    Require(open.surfaces.bodies.front().bUncovered, "a side without a turbulent face is uncovered");
}

//A model without turbulent faces is invisible water: its bodies match without a surface, though nothing covers their
//air faces, and matching spends nothing. A model with turbulent faces elsewhere is not (TestUncoveredSurface).
static void TestInvisibleWater()
{
    const auto  invisible = MatchWorldSurfaces(MakePoolHull(), {});
    const auto& surface   = invisible.surfaces.bodies.front();
    Require(surface.bInvisible && IsMatched(surface) && surface.faces.empty(), "a model without turbulent faces has invisible bodies");
    Require(invisible.surfaces.work == 0 && invisible.surfaces.peakHeldVertices == 0, "matching a model without turbulent faces spends nothing");
}

//A body's faces of other kinds on the plane of its air face, such as the part of a brush entity's side a wall buries,
//need no cover, and a face on the body may reach over them without overhanging it; a face only over them lies on no air
//face. A face over another body's faces of other kinds reaches past its own body, as does a face over the body's faces
//that face the other way, which bound it on the other side of the plane.
static void TestFacesOfOtherKinds()
{
    const auto air      = MakeSurfaceRectangle(-s_ModelExtent, 0, -s_ModelExtent, s_ModelExtent);
    const auto buried   = MakeSurfaceRectangle(0, s_ModelExtent, -s_ModelExtent, s_ModelExtent);
    const auto overAir  = MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, 0);
    const auto overBoth = MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent);
    const auto overKind = MakeSurfaceFace(s_FirstFace, true, 0, s_ModelExtent);

    for (const auto kind : {BSPWaterFaceKind::Solid, BSPWaterFaceKind::Sky, BSPWaterFaceKind::Liquid})
    {
        const BSPWaterBoundaryFace buriedFace{kind, s_SurfacePlane, {0, 0, 1}, buried};

        auto shell = MakeSurfaceShell({air});
        shell.faces.push_back(buriedFace);

        const auto onAir = MatchShells({shell}, {overAir}).front();
        Require(IsMatched(onAir) && onAir.buriedFaces.empty(), "a body's face of another kind needs no cover");

        const auto both = MatchShells({shell}, {overBoth}).front();
        Require(IsMatched(both) && HasFaces(both, {{s_FirstFace, true}}), "a face over the air face and the body's face of another kind matches");

        const auto onKind = MatchShells({shell}, {overKind}).front();
        Require(onKind.bUncovered && onKind.faces.empty(), "a face only over the body's face of another kind lies on no air face");
        Require(onKind.buriedFaces == std::vector<std::uint32_t>{s_FirstFace}, "a face only over the body's face of another kind is buried in it");

        BSPWaterBodyShell other;
        other.faces.push_back(buriedFace);

        const auto bodies = MatchShells({MakeSurfaceShell({air}), other}, {overBoth});
        Require(bodies.front().bOverhanging && bodies.back().faces.empty(), "a face over another body's face of another kind overhangs its own");
        Require(bodies.back().buriedFaces.empty(), "a face on an air face is buried in no body");

        const BSPWaterBoundaryFace underFace{kind, s_SurfacePlane, {0, 0, -1}, buried};

        auto facingDown = MakeSurfaceShell({air});
        facingDown.faces.push_back(underFace);
        Require(MatchShells({facingDown}, {overBoth}).front().bOverhanging, "a face over the body's face of another kind that faces the other way overhangs it");
    }
}

//A turbulent face on no air face is buried in each body whose faces of other kinds on its plane it lies on, once
//however many of them it covers, whichever way it faces; a face on another plane, or no wider than the tolerance, is
//buried nowhere. Burying spends the budget's work and holds its vertices.
static void TestBuriedFaces()
{
    const std::vector<std::uint32_t> first = {s_FirstFace};
    const double                     westX = -s_ModelExtent / 2.0;

    BSPWaterBodyShell walled;
    walled.faces = {
        {BSPWaterFaceKind::Solid, s_SurfacePlane, {0, 0, 1}, MakeSurfaceRectangle(-s_ModelExtent, 0, -s_ModelExtent, 0)},
        {BSPWaterFaceKind::Solid, s_SurfacePlane, {0, 0, 1}, MakeSurfaceRectangle(-s_ModelExtent, 0, 0, s_ModelExtent)},
    };

    BSPWaterBodyShell submerged;
    submerged.faces = {{BSPWaterFaceKind::Liquid, s_SurfacePlane, {0, 0, 1}, MakeSurfaceRectangle(0, s_ModelExtent, -s_ModelExtent, s_ModelExtent)}};

    const std::vector<BSPWaterBodyShell> shells = {walled, submerged};
    const auto                           across = MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent);

    const auto both = MatchShells(shells, {across});
    Require(both.front().buriedFaces == first && both.back().buriedFaces == first, "a face over both bodies' faces of other kinds is buried in each, once");
    Require(both.front().faces.empty() && both.back().faces.empty(), "a buried face is in no surface");

    const auto down = MatchShells(shells, {MakeSurfaceFace(s_FirstFace, false, 0, s_ModelExtent)});
    Require(down.front().buriedFaces.empty() && down.back().buriedFaces == first, "a face facing down is buried in the body it lies on only");

    const auto elsewhere = MatchShells(shells, {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent, s_OtherPlane)});
    Require(elsewhere.front().buriedFaces.empty() && elsewhere.back().buriedFaces.empty(), "a face on another plane is buried nowhere");

    const auto narrow = MatchShells(shells, {MakeSurfaceFace(s_FirstFace, true, westX, westX + BSPWaterVertexRounding)});
    Require(narrow.front().buriedFaces.empty(), "a face no wider than the tolerance is buried nowhere");

    const auto full = MatchWaterSurfaces(shells, {across});
    Require(full.bWithinBudget && full.work > 0 && full.peakHeldVertices > 0, "burying spends work and holds vertices");

    BSPWaterBudget budget;
    budget.maxWork = full.work - 1;
    Require(!MatchWaterSurfaces(shells, {across}, budget).bWithinBudget, "one unit of work less than burying takes is over the budget");

    budget                 = {};
    budget.maxHeldVertices = full.peakHeldVertices - 1;
    Require(!MatchWaterSurfaces(shells, {across}, budget).bWithinBudget, "one vertex less than burying holds is over the budget");

    //The air faces on the plane widen its tolerance for burying as for placing: far from the origin, a face as wide as
    //their tolerance is buried nowhere, though it is wider than the tolerance of the faces it lies on.
    const double farTolerance = (s_FarPoolX + s_ModelExtent) * BSPWaterRoundingPerUnit;
    const auto   farNarrow    = MakeSurfaceFace(s_FirstFace, true, westX, westX + farTolerance);
    Require(MatchShells({walled}, {farNarrow}).front().buriedFaces == first, "a face wider than the tolerance near the origin is buried");

    auto farWalled = walled;
    farWalled.faces.push_back({BSPWaterFaceKind::Air, s_SurfacePlane, {0, 0, 1}, MakeSurfaceRectangle(s_FarPoolX - s_ModelExtent, s_FarPoolX + s_ModelExtent, -s_ModelExtent, s_ModelExtent)});
    Require(MatchShells({farWalled}, {farNarrow}).front().buriedFaces.empty(), "a face no wider than the far air face's tolerance is buried nowhere");

    //A face of another kind on a plane whose turbulent faces all lie on air faces buries nothing, and costs only its
    //indexing for the placing.
    const auto westAir    = MakeSurfaceRectangle(-s_ModelExtent, 0, -s_ModelExtent, s_ModelExtent);
    auto       airAndKind = MakeSurfaceShell({westAir});
    airAndKind.faces.push_back({BSPWaterFaceKind::Solid, s_SurfacePlane, {0, 0, 1}, MakeSurfaceRectangle(0, s_ModelExtent, -s_ModelExtent, s_ModelExtent)});

    const auto          onAir     = MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, 0);
    const auto          alone     = MatchWaterSurfaces({MakeSurfaceShell({westAir})}, {onAir});
    const auto          withKind  = MatchWaterSurfaces({airAndKind}, {onAir});
    const std::uint64_t indexWork = s_RectangleVertices * s_RectangleVertices + s_RectangleVertices;
    Require(withKind.bodies.front().buriedFaces.empty() && withKind.work == alone.work + indexWork, "a face of another kind where every turbulent face is placed costs only its indexing");
}

//How often the matching clips a piece it cuts by an edge: once for each side.
constexpr std::uint64_t s_TestClipsPerEdge = 2;

//The work and the held vertices of matching a pool whose face from the air is exactly its air face, both squares:
//- indexing the air face: its edge planes, each tested against every vertex, and a measure of its coordinates;
//- indexing the face: its area, its edge planes and a measure of its coordinates;
//- placing the face: its inner polygon, by a clip per edge and a measure; its overlap with the air face's inner one,
//  likewise; and cutting the air face out of it, two clips per edge, with nothing left beyond an edge to measure;
//- checking the coverage: the air face's inner polygon, and cutting the face out of it.
//The matching holds both squares' edge planes, and one inner polygon and its copy at a time. A face over the middle of
//the surface leaves a piece beyond each of its sides across the surface, measured and held at once in place of the
//copy. A face on a plane without air faces costs nothing, and a face without area only the measure of its area.
static void TestSurfaceWork()
{
    const std::uint64_t vertices     = s_RectangleVertices;
    const std::uint64_t indexWork    = vertices * vertices + vertices;
    const std::uint64_t areaWork     = vertices;
    const std::uint64_t clipWork     = vertices * vertices + vertices;
    const std::uint64_t cutWork      = vertices * s_TestClipsPerEdge * vertices;
    const std::uint64_t placeWork    = clipWork + clipWork + cutWork;
    const std::uint64_t coverageWork = clipWork + cutWork;
    const std::size_t   edgeVertices = s_RectangleVertices + s_RectangleVertices;

    const auto exact = MatchWorldSurfaces(MakePoolHull(), {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent)});
    Require(exact.surfaces.work == indexWork + areaWork + indexWork + placeWork + coverageWork, "indexing, placing and checking the two squares is the work");
    Require(exact.surfaces.peakHeldVertices == edgeVertices + s_RectangleVertices + s_RectangleVertices, "the edge planes, an inner polygon and its copy are held");

    const auto other = MatchWorldSurfaces(MakePoolHull(), {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent), MakeSurfaceFace(s_SecondFace, true, -s_ModelExtent, s_ModelExtent, s_OtherPlane)});
    Require(other.surfaces.work == exact.surfaces.work && other.surfaces.peakHeldVertices == exact.surfaces.peakHeldVertices, "a face on a plane without air faces costs nothing");

    const BSPTurbulentFace line{s_SecondFace, s_SurfacePlane, {0, 0, 1}, {{-s_ModelExtent, 0, 0}, {0, 0, 0}, {s_ModelExtent, 0, 0}}};
    const auto             lined = MatchWorldSurfaces(MakePoolHull(), {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent), line});
    Require(lined.surfaces.work == exact.surfaces.work + line.vertices.size() && lined.surfaces.peakHeldVertices == exact.surfaces.peakHeldVertices, "a face without area costs only the measure of its area");

    const auto split = MatchWorldSurfaces(MakeSplitAirHull(), {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent)});
    Require(split.surfaces.peakHeldVertices == exact.surfaces.peakHeldVertices + s_RectangleVertices, "a second air face adds its edge planes, and the inner polygon of each is released before the next");

    const auto middle = MatchWorldSurfaces(MakePoolHull(), {MakeSurfaceFace(s_FirstFace, true, -s_StraddleHalfWidth, s_StraddleHalfWidth)});
    Require(middle.surfaces.bodies.front().bUncovered, "a face over the middle leaves the surface uncovered");
    Require(middle.surfaces.peakHeldVertices == exact.surfaces.peakHeldVertices + s_RectangleVertices, "the pieces left beyond a face are held");
    Require(middle.surfaces.work == exact.surfaces.work + s_RectangleVertices + s_RectangleVertices, "measuring the two pieces left beyond the face is work");
}

//The budget bounds the matching's work and held vertices, each to the unit.
static void TestSurfaceBudget()
{
    const std::vector<BSPTurbulentFace> faces = {
        MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_FaceSplitX),
        MakeSurfaceFace(s_SecondFace, true, s_FaceSplitX, s_ModelExtent),
    };

    const auto hull = MakeSplitAirHull();
    const auto full = MatchWorldSurfaces(hull, faces);
    Require(full.surfaces.bWithinBudget && full.surfaces.work > 0 && full.surfaces.peakHeldVertices > 0, "matching spends work and holds vertices");

    BSPWaterBudget budget;
    budget.maxWork = full.surfaces.work;
    Require(FindWorldSurfaces(hull, faces, budget).surfaces.bWithinBudget, "the work matching takes is within a budget of it");

    budget.maxWork      = full.surfaces.work - 1;
    const auto overWork = FindWorldSurfaces(hull, faces, budget);
    Require(!overWork.surfaces.bWithinBudget && overWork.surfaces.bodies.empty(), "one unit of work less is over the budget, with no surfaces");

    budget                 = {};
    budget.maxHeldVertices = full.surfaces.peakHeldVertices;
    Require(FindWorldSurfaces(hull, faces, budget).surfaces.bWithinBudget, "the vertices matching holds are within a budget of them");

    budget.maxHeldVertices = full.surfaces.peakHeldVertices - 1;
    Require(!FindWorldSurfaces(hull, faces, budget).surfaces.bWithinBudget, "one vertex less is over the budget");
}

int main()
{
    TestPoolSurface();
    TestSplitSurface();
    TestUncoveredSurface();
    TestOverhangingSurface();
    TestTwoBodies();
    TestBothWaysSurface();
    TestSurfaceTolerance();
    TestFarSurfaceTolerance();
    TestSplitGap();
    TestSplitOverhang();
    TestThinAirFace();
    TestReachPastStrip();
    TestTriangleSurface();
    TestToleranceBoundary();
    TestNoisyApexSurface();
    TestRoundedVertexSurface();
    TestFaceWithoutArea();
    TestBrushWaterSurface();
    TestInvisibleWater();
    TestFacesOfOtherKinds();
    TestBuriedFaces();
    TestSurfaceWork();
    TestSurfaceBudget();

    std::cout << "BSP water surface tests passed\n";

    return EXIT_SUCCESS;
}
