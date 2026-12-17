//Tests of the water surface matching: the turbulent faces that lie on each water body's boundary with the air, which
//way each faces, and whether they cover that boundary and only it.
#include "BSPWaterGeometry.h"
#include "BSPWaterSurface.h"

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
constexpr std::int32_t s_PlaneX = 0;
constexpr std::int32_t s_PlaneY = 1;
constexpr std::int32_t s_PlaneZ = 2;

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

//The index of the first of the both ways fixture's faces off the surface plane.
constexpr std::uint32_t s_BothWaysSideFace = 8;

//The brush fixture: a box of water s_BoxHalfWidth to each side of the origin and s_BoxDepth deep under z = 0, the
//inline model of a brush entity, with air all around it.
constexpr float s_BoxHalfWidth = 16.0f;
constexpr float s_BoxDepth     = 16.0f;

//Strips narrower and wider than the tolerance, along an edge of the surface.
constexpr double s_NarrowStrip = BSPWaterLengthEpsilon / 2.0;
constexpr double s_WideStrip   = BSPWaterLengthEpsilon * 2.0;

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

//The pool fixture's hull 0: air above the surface, water below it.
static BSPPointHull MakePoolHull()
{
    const std::int32_t airLeaf   = 0;
    const std::int32_t waterLeaf = 1;

    BSPPointHull hull;

    hull.planes       = {{{0, 0, 1}, 0.0f, s_PlaneZ}};
    hull.nodes        = {{s_SurfacePlane, {GetBSPLeafChild(airLeaf), GetBSPLeafChild(waterLeaf)}}};
    hull.leafContents = {BSPContentsEmpty, BSPContentsWater};
    hull.headNodes    = {0};

    return hull;
}

//The split surface fixture's hull 0: the pool's, with the air above the surface split at x = 0, which splits the air
//face in two.
static BSPPointHull MakeSplitAirHull()
{
    const std::int32_t eastLeaf  = 0;
    const std::int32_t westLeaf  = 1;
    const std::int32_t waterLeaf = 2;

    BSPPointHull hull;

    hull.planes       = {{{0, 0, 1}, 0.0f, s_PlaneZ}, {{1, 0, 0}, 0.0f, s_PlaneX}};
    hull.nodes        = {{s_SurfacePlane, {1, GetBSPLeafChild(waterLeaf)}}, {1, {GetBSPLeafChild(eastLeaf), GetBSPLeafChild(westLeaf)}}};
    hull.leafContents = {BSPContentsEmpty, BSPContentsEmpty, BSPContentsWater};
    hull.headNodes    = {0};

    return hull;
}

//The half pool fixture's hull 0: below the surface, the given contents east of x = 0 and water west of it.
static BSPPointHull MakeHalfPoolHull(std::int32_t east)
{
    const std::int32_t airLeaf   = 0;
    const std::int32_t eastLeaf  = 1;
    const std::int32_t waterLeaf = 2;

    BSPPointHull hull;

    hull.planes       = {{{0, 0, 1}, 0.0f, s_PlaneZ}, {{1, 0, 0}, 0.0f, s_PlaneX}};
    hull.nodes        = {{s_SurfacePlane, {GetBSPLeafChild(airLeaf), 1}}, {s_HalfPoolWallPlane, {GetBSPLeafChild(eastLeaf), GetBSPLeafChild(waterLeaf)}}};
    hull.leafContents = {BSPContentsEmpty, east, BSPContentsWater};
    hull.headNodes    = {0};

    return hull;
}

//The two pools fixture's hull 0.
static BSPPointHull MakeTwoPoolsHull()
{
    const std::int32_t airLeaf   = 0;
    const std::int32_t eastLeaf  = 1;
    const std::int32_t solidLeaf = 2;
    const std::int32_t westLeaf  = 3;

    BSPPointHull hull;

    hull.planes = {{{0, 0, 1}, 0.0f, s_PlaneZ}, {{1, 0, 0}, s_PoolGap, s_PlaneX}, {{1, 0, 0}, -s_PoolGap, s_PlaneX}};
    hull.nodes  = {
        {s_SurfacePlane, {GetBSPLeafChild(airLeaf), 1}},
        {1, {GetBSPLeafChild(eastLeaf), 2}},
        {2, {GetBSPLeafChild(solidLeaf), GetBSPLeafChild(westLeaf)}},
    };
    hull.leafContents = {BSPContentsEmpty, BSPContentsWater, BSPContentsSolid, BSPContentsWater};
    hull.headNodes    = {0};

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
    hull.headNodes    = {0};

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
    const std::int32_t airLeaf   = 0;
    const std::int32_t brushLeaf = 1;
    const auto         air       = GetBSPLeafChild(airLeaf);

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
        {s_BoxEastPlane, {air, 1}},
        {s_BoxWestPlane, {2, air}},
        {s_BoxNorthPlane, {air, 3}},
        {s_BoxSouthPlane, {4, air}},
        {s_BoxTopPlane, {air, 5}},
        {s_BoxBottomPlane, {GetBSPLeafChild(brushLeaf), air}},
    };

    hull.leafContents = {BSPContentsEmpty, BSPContentsSolid};
    hull.headNodes    = {0, 0};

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

//The both ways fixture's faces from the air off the surface plane, each facing out of the body: the water above the
//surface against the air east of x = 0, and the water around the air pocket against it.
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
        MakeRectangleFace(s_BothWaysSideFace, s_BothWaysMiddlePlane, {0, 0, above}, acrossY, aboveZ),
        MakeRectangleFace(s_BothWaysSideFace + 1, s_BothWaysMiddlePlane, {0, 0, pocket}, pocketZ, acrossY),
        MakeRectangleFace(s_BothWaysSideFace + 2, s_BothWaysFloorPlane, {column / 2.0, 0, floor}, floorX, acrossY),
        MakeRectangleFace(s_BothWaysSideFace + 3, s_BothWaysColumnPlane, {column, 0, pocket}, acrossY, pocketZ),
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

//The index of the body whose water contents is given; the fixtures that use it have one body of each.
static std::size_t FindBodyOfContents(const SurfaceFixture& fixture, std::int32_t contents)
{
    for (std::size_t i = 0; i < fixture.bodies.size(); ++i)
    {
        if (fixture.bodies[i].contents == contents)
            return i;
    }

    return fixture.bodies.size();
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

//The index of the body whose surface lists the face, or the body count when none does.
static std::size_t FindBodyOfFace(const SurfaceFixture& fixture, std::uint32_t face)
{
    for (std::size_t i = 0; i < fixture.surfaces.bodies.size(); ++i)
    {
        if (FindSurfaceFace(fixture.surfaces.bodies[i], face))
            return i;
    }

    return fixture.surfaces.bodies.size();
}

//A pool whose surface has a face from the air and its mirror from the water matches, the first facing out of the body
//and the second into it. The shell's air face keeps the surface's plane, by which the faces are found.
static void TestPoolSurface()
{
    const auto fixture = MatchWorldSurfaces(MakePoolHull(), {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent), MakeSurfaceFace(s_SecondFace, false, -s_ModelExtent, s_ModelExtent)});

    Require(fixture.surfaces.bWithinBudget && fixture.surfaces.bodies.size() == 1, "the pool is one body within the budget");
    Require(fixture.shells.front().faces.size() == 1 && fixture.shells.front().faces.front().plane == s_SurfacePlane, "the pool's air face is on the surface's plane");

    const auto& surface = fixture.surfaces.bodies.front();
    Require(IsMatched(surface), "the faces cover the pool's surface and only it");
    Require(HasFaces(surface, {{s_FirstFace, true}, {s_SecondFace, false}}), "the face from the air faces out, its mirror in");
}

//Faces split where the air faces are not still cover them together.
static void TestSplitSurface()
{
    const std::vector<BSPTurbulentFace> faces = {
        MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_FaceSplitX),
        MakeSurfaceFace(s_SecondFace, true, s_FaceSplitX, s_ModelExtent),
        MakeSurfaceFace(s_ThirdFace, false, -s_ModelExtent, s_MirrorSplitX),
        MakeSurfaceFace(s_FourthFace, false, s_MirrorSplitX, s_ModelExtent),
    };

    const auto fixture = MatchWorldSurfaces(MakeSplitAirHull(), faces);

    Require(fixture.shells.size() == 1 && fixture.shells.front().faces.size() == 2, "the split air gives the pool two air faces");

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

    const auto none = MatchWorldSurfaces(MakePoolHull(), {});
    Require(none.surfaces.bodies.front().bUncovered && none.surfaces.bodies.front().faces.empty(), "a surface without faces is uncovered");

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

    Require(pools.surfaces.bodies.size() == 2, "the pools are two bodies");
    Require(IsMatched(pools.surfaces.bodies[0]) && IsMatched(pools.surfaces.bodies[1]), "each pool's face covers it");

    const auto westBody = FindBodyOfFace(pools, s_FirstFace);
    const auto eastBody = FindBodyOfFace(pools, s_SecondFace);
    Require(westBody != eastBody && pools.surfaces.bodies[westBody].faces.size() == 1 && pools.surfaces.bodies[eastBody].faces.size() == 1, "each pool has only its own face");

    //Water and lava meet under the surface, so their air faces meet along x = 0 with no gap between: only the rule for
    //a face on two bodies tells that the face reaches past each.
    const auto liquids = MatchWorldSurfaces(MakeHalfPoolHull(BSPContentsLava), {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent)});
    const auto water   = FindBodyOfContents(liquids, BSPContentsWater);
    const auto lava    = FindBodyOfContents(liquids, BSPContentsLava);

    Require(liquids.surfaces.bodies.size() == 2 && water < 2 && lava < 2, "the water and the lava are two bodies");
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

    const auto  matched = MatchWorldSurfaces(MakeBothWaysHull(), faces);
    const auto& surface = matched.surfaces.bodies.front();

    Require(matched.surfaces.bodies.size() == 1, "the water both ways of the surface is one body");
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
    Require(box.shells.size() == 1 && box.shells.front().faces.size() == BSPBoxPlanes, "the box has an air face on each side");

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

//The vertices of a square face. A pool whose face from the air is exactly its air face takes, as work: the air face's
//edge planes; the face's area and edge planes; clipping the face by each of the air face's edges and measuring the
//overlap; and cutting each of the two out of the other, two clips per edge, with nothing left beyond an edge to
//measure. The matching holds one square at a time; a face over the middle of the surface leaves a piece beyond each of
//its sides across the surface, two squares held at once, whose areas are measured.
constexpr std::uint64_t s_SquareVertices   = 4;
constexpr std::uint64_t s_TestClipsPerEdge = 2;

static void TestSurfaceWork()
{
    const std::uint64_t indexWork   = s_SquareVertices + 2 * s_SquareVertices;
    const std::uint64_t overlapWork = s_SquareVertices * s_SquareVertices + s_SquareVertices;
    const std::uint64_t cutWork     = s_SquareVertices * s_TestClipsPerEdge * s_SquareVertices;

    const auto exact = MatchWorldSurfaces(MakePoolHull(), {MakeSurfaceFace(s_FirstFace, true, -s_ModelExtent, s_ModelExtent)});
    Require(exact.surfaces.work == indexWork + overlapWork + 2 * cutWork, "indexing, overlapping and cutting the two squares is the work");
    Require(exact.surfaces.peakHeldVertices == s_SquareVertices, "one square is held at a time");

    const auto middle = MatchWorldSurfaces(MakePoolHull(), {MakeSurfaceFace(s_FirstFace, true, -s_StraddleHalfWidth, s_StraddleHalfWidth)});
    Require(middle.surfaces.bodies.front().bUncovered && middle.surfaces.peakHeldVertices == 2 * s_SquareVertices, "the pieces left beyond a face are held");
    Require(middle.surfaces.work == exact.surfaces.work + 2 * s_SquareVertices, "measuring the two pieces left beyond the face is work");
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
    TestFaceWithoutArea();
    TestBrushWaterSurface();
    TestSurfaceWork();
    TestSurfaceBudget();

    std::cout << "BSP water surface tests passed\n";

    return EXIT_SUCCESS;
}
