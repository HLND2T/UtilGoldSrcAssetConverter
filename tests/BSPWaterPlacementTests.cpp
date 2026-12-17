//Tests of placing the water bodies' shells in the map: the air faces of a brush entity's water that the world's walls
//bury or other water abuts, and the world's water that a brush entity's water abuts.
#include "BSPWaterBodies.h"
#include "BSPWaterFragments.h"
#include "BSPWaterGeometry.h"
#include "BSPWaterPlacement.h"
#include "BSPWaterShell.h"
#include "BSPWaterSurface.h"
#include "BSPWaterVolume.h"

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

//The types of the fixture's planes: along the X, Y or Z axis.
constexpr std::int32_t s_PlaneX = 0;
constexpr std::int32_t s_PlaneY = 1;
constexpr std::int32_t s_PlaneZ = 2;

//The models: the world, and two brush entities' water that share the box's tree.
constexpr std::uint32_t s_WorldModel    = 0;
constexpr std::uint32_t s_BoxModel      = 1;
constexpr std::uint32_t s_OtherBoxModel = 2;

//The entities that place the models: the world's, one numbered as each brush model, and a twin of the box's entity
//that places the box's model elsewhere.
constexpr std::uint32_t s_WorldEntity   = 0;
constexpr std::uint32_t s_TwinBoxEntity = 3;

//The world's bounds, which close its water's cells.
constexpr double s_WorldExtent = 64.0;

//The box: s_BoxHalfWidth to each side of its model's origin and s_BoxDepth deep under it.
constexpr float s_BoxHalfWidth = 16.0f;
constexpr float s_BoxDepth     = 16.0f;

//The box's planes, then the world's one plane.
constexpr std::uint32_t s_BoxEastPlane   = 0;
constexpr std::uint32_t s_BoxWestPlane   = 1;
constexpr std::uint32_t s_BoxNorthPlane  = 2;
constexpr std::uint32_t s_BoxSouthPlane  = 3;
constexpr std::uint32_t s_BoxTopPlane    = 4;
constexpr std::uint32_t s_BoxBottomPlane = 5;
constexpr std::uint32_t s_WorldPlane     = 6;

//The box's nodes, one on each of its planes in their order and the first its root, then the world's root.
constexpr std::int32_t s_BoxRootNode   = 0;
constexpr std::int32_t s_BoxWestNode   = 1;
constexpr std::int32_t s_BoxNorthNode  = 2;
constexpr std::int32_t s_BoxSouthNode  = 3;
constexpr std::int32_t s_BoxTopNode    = 4;
constexpr std::int32_t s_BoxBottomNode = 5;
constexpr std::int32_t s_WorldRootNode = 6;

//The leaves: the solid leaf 0 every BSP has, here the box's brush; the air around the box; and the world's plane's
//front and back.
constexpr std::int32_t s_BrushLeaf      = 0;
constexpr std::int32_t s_AirLeaf        = 1;
constexpr std::int32_t s_WorldFrontLeaf = 2;
constexpr std::int32_t s_WorldBackLeaf  = 3;

//Where the second box, or the box when it moves, has its origin along X: just east of the box at the origin, or far
//from everything.
constexpr double s_NextBoxX = 2.0 * s_BoxHalfWidth;
constexpr double s_FarX     = 1024.0;

//The box's body, its faces (a top and a bottom, and four sides), and the vertices of each.
constexpr std::size_t s_OneBody           = 1;
constexpr std::size_t s_BoxCaps           = 2;
constexpr std::size_t s_BoxSides          = 4;
constexpr std::size_t s_BoxFaces          = s_BoxCaps + s_BoxSides;
constexpr std::size_t s_RectangleVertices = 4;

//The pieces of a face the world's plane splits in two, and the box's sides that run along X, the north and the south.
constexpr std::size_t s_HalvesPerFace = 2;
constexpr std::size_t s_SidesAlongX   = 2;

//One face of a kind.
constexpr std::size_t s_OneFace = 1;

//The box's width, and the areas of its top or bottom, of one of its sides, and of all its faces.
constexpr double s_BoxWidth = 2.0 * s_BoxHalfWidth;
constexpr double s_CapArea  = s_BoxWidth * s_BoxWidth;
constexpr double s_SideArea = s_BoxWidth * s_BoxDepth;
constexpr double s_BoxArea  = s_BoxCaps * s_CapArea + s_BoxSides * s_SideArea;

//How far a sum of areas may be from the expected one: the clipping rounds.
constexpr double s_AreaTolerance = BSPWaterLengthEpsilon;

static Vector3d MakeBoxMins()
{
    return {-s_BoxHalfWidth, -s_BoxHalfWidth, -s_BoxDepth};
}

static Vector3d MakeBoxMaxs()
{
    return {s_BoxHalfWidth, s_BoxHalfWidth, 0};
}

//The world's tree: one plane, with the contents of its front and of its back.
struct WorldSplit
{
    BSPRawPlane  plane;
    std::int32_t frontContents;
    std::int32_t backContents;
};

//A world split by a wall across X at x, solid east of it.
static WorldSplit MakeWallAtX(float x, std::int32_t wallContents = BSPContentsSolid)
{
    return {{{1, 0, 0}, x, s_PlaneX}, wallContents, BSPContentsEmpty};
}

//A world of open air, its plane far from the box.
static WorldSplit MakeOpenWorld()
{
    return {{{1, 0, 0}, static_cast<float>(s_FarX), s_PlaneX}, BSPContentsEmpty, BSPContentsEmpty};
}

//A world of water under z = 0, air above.
static WorldSplit MakePoolWorld()
{
    return {{{0, 0, 1}, 0.0f, s_PlaneZ}, BSPContentsEmpty, BSPContentsWater};
}

//The fixture's hull 0: the world's tree, and the box's tree, which both brush models share.
static BSPPointHull MakePlacementHull(const WorldSplit& world)
{
    const auto air = GetBSPLeafChild(s_AirLeaf);

    BSPPointHull hull;

    hull.planes = {
        {{1, 0, 0}, s_BoxHalfWidth, s_PlaneX},
        {{1, 0, 0}, -s_BoxHalfWidth, s_PlaneX},
        {{0, 1, 0}, s_BoxHalfWidth, s_PlaneY},
        {{0, 1, 0}, -s_BoxHalfWidth, s_PlaneY},
        {{0, 0, 1}, 0.0f, s_PlaneZ},
        {{0, 0, 1}, -s_BoxDepth, s_PlaneZ},
        world.plane,
    };

    hull.nodes = {
        {s_BoxEastPlane, {air, s_BoxWestNode}},
        {s_BoxWestPlane, {s_BoxNorthNode, air}},
        {s_BoxNorthPlane, {air, s_BoxSouthNode}},
        {s_BoxSouthPlane, {s_BoxTopNode, air}},
        {s_BoxTopPlane, {air, s_BoxBottomNode}},
        {s_BoxBottomPlane, {GetBSPLeafChild(s_BrushLeaf), air}},
        {s_WorldPlane, {GetBSPLeafChild(s_WorldFrontLeaf), GetBSPLeafChild(s_WorldBackLeaf)}},
    };

    hull.leafContents = {BSPContentsSolid, BSPContentsEmpty, world.frontContents, world.backContents};
    hull.headNodes    = {s_WorldRootNode, s_BoxRootNode, s_BoxRootNode};

    return hull;
}

//A model's water bodies and their shells as its own tree bounds them.
struct ShellFixture
{
    std::vector<BSPWaterBody>      bodies;
    std::vector<BSPWaterBodyShell> shells;
};

static ShellFixture FindShells(const BSPPointHull& hull, const BSPModelWater& water)
{
    const auto fragments = FindWaterFragments(water, hull);

    ShellFixture fixture;
    fixture.bodies = FindWaterBodies(water, fragments);
    fixture.shells = FindWaterBodyShells(fixture.bodies, water, hull, fragments);

    return fixture;
}

//The shells of the box model's water of the placement's liquid.
static ShellFixture FindBoxShells(const BSPPointHull& hull, const BSPWaterPlacement& placement)
{
    auto fixture = FindShells(hull, FindBrushWater(hull, placement.model, MakeBoxMins(), MakeBoxMaxs(), placement.contents));
    Require(fixture.shells.size() == s_OneBody && fixture.shells.front().faces.size() == s_BoxFaces, "the box is one body with six faces");

    return fixture;
}

//The placement of a box model's water by the entity numbered as the model, with its origin at x along X.
static BSPWaterPlacement MakeBoxPlacement(std::uint32_t model, double x, std::int32_t contents = BSPContentsWater)
{
    return {model, model, {x, 0, 0}, MakeBoxMins(), MakeBoxMaxs(), contents};
}

//Places the box model's water among the brush water within the budget.
static BSPPlacedWaterShells PlaceBoxWithin(const BSPPointHull& hull, const BSPWaterPlacement& placement, const std::vector<BSPWaterPlacement>& brushWater, const BSPWaterBudget& budget)
{
    const auto fixture = FindBoxShells(hull, placement);

    return PlaceWaterBodyShells(fixture.shells, fixture.bodies, hull, placement, brushWater, budget);
}

//Places the box model's water among the brush water within the default budget, which every fixture stays within.
static BSPWaterBodyShell PlaceBox(const BSPPointHull& hull, const BSPWaterPlacement& placement, const std::vector<BSPWaterPlacement>& brushWater)
{
    auto placed = PlaceBoxWithin(hull, placement, brushWater, {});
    Require(placed.bWithinBudget && placed.shells.size() == s_OneBody, "the default budget places the box");

    return std::move(placed.shells.front());
}

//The neighbors of the box model's water placed among the brush water within the default budget.
static std::vector<BSPWaterNeighbor> FindBoxNeighbors(const BSPPointHull& hull, const BSPWaterPlacement& placement, const std::vector<BSPWaterPlacement>& brushWater)
{
    auto placed = PlaceBoxWithin(hull, placement, brushWater, {});
    Require(placed.bWithinBudget && placed.neighbors.size() == s_OneBody, "the default budget places the box, with its neighbors");

    return std::move(placed.neighbors.front());
}

//Whether the neighbors are the one leaf of the entity's model.
static bool IsOnlyNeighbor(const std::vector<BSPWaterNeighbor>& neighbors, std::uint32_t entity, std::int32_t leaf)
{
    constexpr std::size_t s_OneNeighbor = 1;

    return neighbors.size() == s_OneNeighbor && neighbors.front().entity == entity && neighbors.front().leaf == static_cast<std::uint32_t>(leaf);
}

//The total area of the shell's faces of the kind.
static double GetKindArea(const BSPWaterBodyShell& shell, BSPWaterFaceKind kind)
{
    double area = 0;

    for (const auto& face : shell.faces)
    {
        if (face.kind == kind)
            area += PolygonArea(face.vertices);
    }

    return area;
}

//How many of the shell's faces are of the kind.
static std::size_t CountKind(const BSPWaterBodyShell& shell, BSPWaterFaceKind kind)
{
    std::size_t count = 0;

    for (const auto& face : shell.faces)
        count += face.kind == kind;

    return count;
}

//Whether the shell's faces of the kind have the expected area, within the clipping's rounding.
static bool HasKindArea(const BSPWaterBodyShell& shell, BSPWaterFaceKind kind, double expected)
{
    return std::fabs(GetKindArea(shell, kind) - expected) <= s_AreaTolerance;
}

//The shell's face on the plane, or null when it has none or several.
static const BSPWaterBoundaryFace* FindOnlyFaceOnPlane(const BSPWaterBodyShell& shell, std::uint32_t plane)
{
    const BSPWaterBoundaryFace* pFound = nullptr;

    for (const auto& face : shell.faces)
    {
        if (face.plane != plane)
            continue;

        if (pFound)
            return nullptr;

        pFound = &face;
    }

    return pFound;
}

//Whether the shell's only face on the plane is of the kind.
static bool IsOnlyFaceOnPlaneOfKind(const BSPWaterBodyShell& shell, std::uint32_t plane, BSPWaterFaceKind kind)
{
    const auto* pFace = FindOnlyFaceOnPlane(shell, plane);

    return pFace && pFace->kind == kind;
}

//Whether two shells have the same faces in the same order: kinds, planes, normals and vertices.
static bool AreShellsEqual(const BSPWaterBodyShell& a, const BSPWaterBodyShell& b)
{
    if (a.bMixedLiquid != b.bMixedLiquid || a.faces.size() != b.faces.size())
        return false;

    for (std::size_t i = 0; i < a.faces.size(); ++i)
    {
        const auto& faceA = a.faces[i];
        const auto& faceB = b.faces[i];

        if (faceA.kind != faceB.kind || faceA.plane != faceB.plane || faceA.vertices.size() != faceB.vertices.size())
            return false;

        if (faceA.outward.x != faceB.outward.x || faceA.outward.y != faceB.outward.y || faceA.outward.z != faceB.outward.z)
            return false;

        for (std::size_t j = 0; j < faceA.vertices.size(); ++j)
        {
            const auto& vertexA = faceA.vertices[j];
            const auto& vertexB = faceB.vertices[j];

            if (vertexA.x != vertexB.x || vertexA.y != vertexB.y || vertexA.z != vertexB.z)
                return false;
        }
    }

    return true;
}

//Whether every vertex of the shell's faces of the kind lies within [minX, maxX] along X, within the clipping's
//rounding.
static bool IsKindWithinX(const BSPWaterBodyShell& shell, BSPWaterFaceKind kind, double minX, double maxX)
{
    for (const auto& face : shell.faces)
    {
        if (face.kind != kind)
            continue;

        for (const auto& vertex : face.vertices)
        {
            if (vertex.x < minX - BSPWaterLengthEpsilon || vertex.x > maxX + BSPWaterLengthEpsilon)
                return false;
        }
    }

    return true;
}

//Whether every face of the shell lies on its BSP plane of the hull, in its model's coordinates.
static bool AreFacesOnTheirPlanes(const BSPPointHull& hull, const BSPWaterBodyShell& shell)
{
    for (const auto& face : shell.faces)
    {
        if (!IsPolygonOnPlane(face.vertices, MakeWaterPlane(hull.planes[face.plane])))
            return false;
    }

    return true;
}

//The work of placing the box in open air, or wholly in a wall: for each face, its bounds, the world's plane's test and
//its two clips, and the leaf's area, each its vertex count.
static std::uint64_t GetOpenBoxWork()
{
    const std::uint64_t vertices = s_RectangleVertices;
    const std::uint64_t faceWork = vertices + vertices + BSPNodeChildren * vertices + vertices;

    return s_BoxFaces * faceWork;
}

//In open air every face of the box stays air, whole and as its own tree found it; its own placement among the brush
//water is skipped, at no cost.
static void TestBoxInOpenAir()
{
    const auto hull      = MakePlacementHull(MakeOpenWorld());
    const auto placement = MakeBoxPlacement(s_BoxModel, 0);
    const auto found     = FindBoxShells(hull, placement);

    const auto placed = PlaceBoxWithin(hull, placement, {placement}, {});
    Require(placed.bWithinBudget && AreShellsEqual(placed.shells.front(), found.shells.front()), "a box in open air keeps its faces as they are");
    Require(placed.work == GetOpenBoxWork(), "the box's own placement among the brush water costs nothing");
}

//A world's plane through the box with air on both sides splits its faces into pieces of one kind, which stay whole.
static void TestSplitInOpenAir()
{
    const auto hull      = MakePlacementHull(MakeWallAtX(0, BSPContentsEmpty));
    const auto placement = MakeBoxPlacement(s_BoxModel, 0);
    Require(AreShellsEqual(PlaceBox(hull, placement, {}), FindBoxShells(hull, placement).shells.front()), "faces split into pieces of one kind stay whole");
}

//A side against a wall's face is in the wall: the box's east side on the wall's plane is solid, whole.
static void TestSideAgainstWall()
{
    const auto hull   = MakePlacementHull(MakeWallAtX(s_BoxHalfWidth));
    const auto placed = PlaceBox(hull, MakeBoxPlacement(s_BoxModel, 0), {});

    Require(placed.faces.size() == s_BoxFaces, "faces wholly in the air or the wall stay whole");
    Require(IsOnlyFaceOnPlaneOfKind(placed, s_BoxEastPlane, BSPWaterFaceKind::Solid), "the side against the wall is solid");
    Require(FindBoxNeighbors(hull, MakeBoxPlacement(s_BoxModel, 0), {}).empty(), "a wall is no neighbor");
    Require(HasKindArea(placed, BSPWaterFaceKind::Air, s_BoxArea - s_SideArea), "the other sides, the top and the bottom stay air");
}

//A wall through the middle of the box splits the faces it crosses: their halves in the wall are solid, the others air.
static void TestBoxHalfInWall()
{
    const auto hull   = MakePlacementHull(MakeWallAtX(0));
    const auto placed = PlaceBox(hull, MakeBoxPlacement(s_BoxModel, 0), {});

    const std::size_t crossed = s_BoxCaps + s_SidesAlongX;
    Require(placed.faces.size() == s_BoxFaces + crossed * (s_HalvesPerFace - 1), "the wall splits the four faces it crosses in two");
    Require(IsOnlyFaceOnPlaneOfKind(placed, s_BoxEastPlane, BSPWaterFaceKind::Solid), "the side in the wall is solid, whole");
    Require(IsOnlyFaceOnPlaneOfKind(placed, s_BoxWestPlane, BSPWaterFaceKind::Air), "the side out of the wall is air, whole");
    Require(HasKindArea(placed, BSPWaterFaceKind::Solid, s_BoxArea / 2.0), "half the box is in the wall");
    Require(HasKindArea(placed, BSPWaterFaceKind::Air, s_BoxArea / 2.0), "half the box is in the air");
    Require(AreFacesOnTheirPlanes(hull, placed), "the pieces stay on their faces' planes");
}

//The box's origin moves it in the world: the east side of a box moved east by s_NextBoxX lies against a wall there,
//which a box at the origin does not reach, and a wall through the moved box's middle splits it into pieces in its own
//coordinates.
static void TestBoxOrigin()
{
    const auto hull  = MakePlacementHull(MakeWallAtX(static_cast<float>(s_NextBoxX + s_BoxHalfWidth)));
    const auto moved = MakeBoxPlacement(s_BoxModel, s_NextBoxX);

    const auto against = PlaceBox(hull, moved, {});
    Require(IsOnlyFaceOnPlaneOfKind(against, s_BoxEastPlane, BSPWaterFaceKind::Solid), "the moved box's side against the wall is solid");

    const auto still = PlaceBox(hull, MakeBoxPlacement(s_BoxModel, 0), {});
    Require(HasKindArea(still, BSPWaterFaceKind::Air, s_BoxArea), "the box at the origin is in the air");

    const auto middleHull = MakePlacementHull(MakeWallAtX(static_cast<float>(s_NextBoxX)));
    const auto halfIn     = PlaceBox(middleHull, moved, {});
    Require(HasKindArea(halfIn, BSPWaterFaceKind::Solid, s_BoxArea / 2.0), "half the moved box is in the wall through its middle");
    Require(AreFacesOnTheirPlanes(middleHull, halfIn), "the moved box's pieces stay on their faces' planes");
    Require(IsKindWithinX(halfIn, BSPWaterFaceKind::Solid, 0, s_BoxHalfWidth) && IsKindWithinX(halfIn, BSPWaterFaceKind::Air, -s_BoxHalfWidth, 0), "the moved box's pieces are in its own coordinates, its east half in the wall");
}

//A side against another brush entity's water is a boundary between two volumes: the same liquid makes it a liquid face,
//another one also marks the body mixed, as within a model.
static void TestBoxesSideBySide()
{
    const auto hull = MakePlacementHull(MakeOpenWorld());
    const auto box  = MakeBoxPlacement(s_BoxModel, 0);
    const auto next = MakeBoxPlacement(s_OtherBoxModel, s_NextBoxX);

    const auto west = PlaceBox(hull, box, {box, next});
    Require(IsOnlyFaceOnPlaneOfKind(west, s_BoxEastPlane, BSPWaterFaceKind::Liquid) && !west.bMixedLiquid, "the side against the next box's water is a liquid face");
    Require(HasKindArea(west, BSPWaterFaceKind::Air, s_BoxArea - s_SideArea), "the box's other faces stay air");
    Require(IsOnlyNeighbor(FindBoxNeighbors(hull, box, {box, next}), next.entity, s_BrushLeaf), "the next box's water is the box's neighbor");

    const auto east = PlaceBox(hull, next, {box, next});
    Require(IsOnlyFaceOnPlaneOfKind(east, s_BoxWestPlane, BSPWaterFaceKind::Liquid), "the next box's side against the box is a liquid face too");
    Require(IsOnlyNeighbor(FindBoxNeighbors(hull, next, {box, next}), box.entity, s_BrushLeaf), "the box's water is the next box's neighbor");

    const auto lava  = MakeBoxPlacement(s_OtherBoxModel, s_NextBoxX, BSPContentsLava);
    const auto mixed = PlaceBox(hull, box, {box, lava});
    Require(IsOnlyFaceOnPlaneOfKind(mixed, s_BoxEastPlane, BSPWaterFaceKind::Liquid) && mixed.bMixedLiquid, "a side against another liquid marks the body mixed");

    auto twin   = MakeBoxPlacement(s_BoxModel, s_NextBoxX);
    twin.entity = s_TwinBoxEntity;
    Require(IsOnlyFaceOnPlaneOfKind(PlaceBox(hull, box, {box, twin}), s_BoxEastPlane, BSPWaterFaceKind::Liquid), "the side against another entity of the box's own model is a liquid face");
    Require(IsOnlyNeighbor(FindBoxNeighbors(hull, box, {box, twin}), s_TwinBoxEntity, s_BrushLeaf), "the twin's water is the neighbor, by its own entity");

    //A box diagonal to the box touches it only along an edge: no piece with area lies in its water.
    const BSPWaterPlacement diagonal{s_OtherBoxModel, s_OtherBoxModel, {s_NextBoxX, s_BoxWidth, 0}, MakeBoxMins(), MakeBoxMaxs(), BSPContentsWater};
    Require(FindBoxNeighbors(hull, box, {box, diagonal}).empty(), "a box touching the box along an edge is no neighbor");
}

//A box of water on the world's pool: its bottom lies on the pool's surface, a liquid face, and the pool's surface under
//the box is a liquid face too, the rest of it air.
static void TestBoxOnWorldPool()
{
    const auto              hull = MakePlacementHull(MakePoolWorld());
    const BSPWaterPlacement box{s_BoxModel, s_BoxModel, {0, 0, s_BoxDepth}, MakeBoxMins(), MakeBoxMaxs(), BSPContentsWater};

    const auto placedBox = PlaceBox(hull, box, {box});
    Require(IsOnlyFaceOnPlaneOfKind(placedBox, s_BoxBottomPlane, BSPWaterFaceKind::Liquid), "the box's bottom on the pool is a liquid face");
    Require(IsOnlyNeighbor(FindBoxNeighbors(hull, box, {box}), s_WorldEntity, s_WorldBackLeaf), "the world's water under the box is its neighbor");
    Require(HasKindArea(placedBox, BSPWaterFaceKind::Air, s_BoxArea - s_CapArea), "the box's other faces stay air");
    Require(AreFacesOnTheirPlanes(hull, placedBox), "the box's faces stay on their planes");

    //A box sunk to half its depth: its bottom and the lower halves of its sides lie in the one leaf of the pool's
    //water, which they name once.
    constexpr double        s_SunkShare = 0.5;
    const BSPWaterPlacement sunk{s_BoxModel, s_BoxModel, {0, 0, s_BoxDepth * s_SunkShare}, MakeBoxMins(), MakeBoxMaxs(), BSPContentsWater};
    Require(CountKind(PlaceBox(hull, sunk, {sunk}), BSPWaterFaceKind::Liquid) == s_OneFace + s_BoxSides, "the sunk box's bottom and its sides' lower halves are liquid faces");
    Require(IsOnlyNeighbor(FindBoxNeighbors(hull, sunk, {sunk}), s_WorldEntity, s_WorldBackLeaf), "the pool's water is the sunk box's one neighbor");

    const Vector3d worldMins{-s_WorldExtent, -s_WorldExtent, -s_WorldExtent};
    const Vector3d worldMaxs{s_WorldExtent, s_WorldExtent, s_WorldExtent};
    const auto     pool = FindShells(hull, FindModelWater(hull, s_WorldModel, worldMins, worldMaxs));
    Require(pool.shells.size() == s_OneBody, "the pool is one body");

    const BSPWaterPlacement world{s_WorldEntity, s_WorldModel, {}, worldMins, worldMaxs, BSPContentsWater};
    const auto              placed = PlaceWaterBodyShells(pool.shells, pool.bodies, hull, world, {box});
    Require(placed.bWithinBudget && placed.shells.size() == s_OneBody, "the default budget places the pool");

    const auto&  surface     = placed.shells.front();
    const double worldWidth  = 2.0 * s_WorldExtent;
    const double surfaceArea = worldWidth * worldWidth;
    Require(CountKind(surface, BSPWaterFaceKind::Liquid) == s_OneFace && HasKindArea(surface, BSPWaterFaceKind::Liquid, s_CapArea), "the pool's surface under the box is one liquid face");
    Require(HasKindArea(surface, BSPWaterFaceKind::Air, surfaceArea - s_CapArea), "the rest of the pool's surface is air");
    Require(AreFacesOnTheirPlanes(hull, surface), "the pieces of the pool's surface stay on its plane");
    Require(IsOnlyNeighbor(placed.neighbors.front(), box.entity, s_BrushLeaf), "the box's water on the pool is the pool's neighbor");
}

//A side against the sky is a sky face.
static void TestSideAgainstSky()
{
    const auto hull   = MakePlacementHull(MakeWallAtX(s_BoxHalfWidth, BSPContentsSky));
    const auto placed = PlaceBox(hull, MakeBoxPlacement(s_BoxModel, 0), {});
    Require(IsOnlyFaceOnPlaneOfKind(placed, s_BoxEastPlane, BSPWaterFaceKind::Sky), "the side against the sky is a sky face");
}

//A model whose tree cannot be used places nothing: neither a wall of a world without a tree nor the water of a brush
//model without one makes the box's faces other than air.
static void TestUnusableTrees()
{
    const auto box  = MakeBoxPlacement(s_BoxModel, 0);
    const auto next = MakeBoxPlacement(s_OtherBoxModel, s_NextBoxX);

    auto withoutWorld                    = MakePlacementHull(MakeWallAtX(0));
    withoutWorld.headNodes[s_WorldModel] = BSPUnknownHeadNode;
    Require(HasKindArea(PlaceBox(withoutWorld, box, {}), BSPWaterFaceKind::Air, s_BoxArea), "a world without a tree places no wall");

    auto withoutNext                       = MakePlacementHull(MakeOpenWorld());
    withoutNext.headNodes[s_OtherBoxModel] = BSPUnknownHeadNode;
    Require(HasKindArea(PlaceBox(withoutNext, box, {box, next}), BSPWaterFaceKind::Air, s_BoxArea), "brush water without a tree abuts nothing");
}

//Brush water whose bounds the box's faces do not reach, where the box's origin moves them, is not descended: placing
//among it costs a bounds comparison for each face and changes nothing.
static void TestFarBrushWater()
{
    const auto hull = MakePlacementHull(MakeOpenWorld());
    const auto box  = MakeBoxPlacement(s_BoxModel, 0);
    const auto far  = MakeBoxPlacement(s_OtherBoxModel, s_FarX);

    const auto alone  = PlaceBoxWithin(hull, box, {}, {});
    const auto beside = PlaceBoxWithin(hull, box, {far}, {});
    Require(alone.bWithinBudget && beside.bWithinBudget, "the default budget places the box");
    Require(AreShellsEqual(alone.shells.front(), beside.shells.front()), "far brush water changes nothing");

    const std::uint64_t comparisons = s_BoxFaces;
    Require(alone.work == GetOpenBoxWork() && beside.work == alone.work + comparisons, "far brush water costs a bounds comparison for each face");

    const auto movedAway = MakeBoxPlacement(s_BoxModel, -s_FarX);
    const auto atOrigin  = MakeBoxPlacement(s_OtherBoxModel, 0);
    const auto away      = PlaceBoxWithin(hull, movedAway, {atOrigin}, {});
    Require(away.bWithinBudget && away.work == GetOpenBoxWork() + comparisons, "the faces' bounds are where the box's origin moves them");
}

//A box wholly in a wall has no air left to place against brush water: it compares no bounds, even with brush water it
//would reach.
static void TestBuriedBox()
{
    const auto hull   = MakePlacementHull(MakeWallAtX(static_cast<float>(-s_FarX)));
    const auto box    = MakeBoxPlacement(s_BoxModel, 0);
    const auto next   = MakeBoxPlacement(s_OtherBoxModel, s_NextBoxX);
    const auto placed = PlaceBoxWithin(hull, box, {next}, {});

    Require(placed.bWithinBudget && HasKindArea(placed.shells.front(), BSPWaterFaceKind::Solid, s_BoxArea), "a box wholly in a wall is solid");
    Require(placed.work == GetOpenBoxWork(), "a box wholly in a wall compares no brush water's bounds");
}

//The work of placing the box in open air against brush water whose bounds are the box's, so that each face lies on a
//side of the bounds facing out of them: for each face, a bounds comparison, then a test of each side of the bounds in
//MakeBoxPlanes's order up to its own, two clips on each side before that, and its area, beyond the bounds. The faces'
//own sides have every count of sides before them once.
static std::uint64_t GetBoxOnBoundsWork()
{
    const std::uint64_t vertices = s_RectangleVertices;
    const std::uint64_t perSide  = vertices + BSPNodeChildren * vertices;
    const std::uint64_t beyond   = vertices + vertices;

    std::uint64_t work = GetOpenBoxWork() + s_BoxFaces;

    for (std::uint64_t sidesBefore = 0; sidesBefore < BSPBoxPlanes; ++sidesBefore)
        work += sidesBefore * perSide + beyond;

    return work;
}

//The engine looks for a brush entity's water only within its bounds: brush water whose tree does not close its brush,
//liquid west of x = s_BoxHalfWidth however far, abuts the box only where the box touches its bounds, on the box's
//north side. Over the box, where its bounds are the box's, it abuts none of the box's faces, which lie on the sides of
//its bounds facing out of them.
static void TestOpenBrushTree()
{
    auto hull = MakePlacementHull(MakeOpenWorld());
    hull.nodes.push_back({s_BoxEastPlane, {GetBSPLeafChild(s_AirLeaf), GetBSPLeafChild(s_BrushLeaf)}});
    hull.headNodes[s_OtherBoxModel] = static_cast<std::int32_t>(hull.nodes.size() - 1);

    const BSPWaterPlacement north{s_OtherBoxModel, s_OtherBoxModel, {0, s_BoxWidth, 0}, MakeBoxMins(), MakeBoxMaxs(), BSPContentsWater};
    const auto              placed = PlaceBox(hull, MakeBoxPlacement(s_BoxModel, 0), {north});

    Require(IsOnlyFaceOnPlaneOfKind(placed, s_BoxNorthPlane, BSPWaterFaceKind::Liquid), "the side against the open brush water's bounds is a liquid face");
    Require(HasKindArea(placed, BSPWaterFaceKind::Air, s_BoxArea - s_SideArea), "the open brush water's liquid beyond its bounds abuts nothing");

    const BSPWaterPlacement over{s_OtherBoxModel, s_OtherBoxModel, {}, MakeBoxMins(), MakeBoxMaxs(), BSPContentsWater};
    const auto              onBounds = PlaceBoxWithin(hull, MakeBoxPlacement(s_BoxModel, 0), {over}, {});
    Require(onBounds.bWithinBudget && HasKindArea(onBounds.shells.front(), BSPWaterFaceKind::Air, s_BoxArea), "faces on the sides of the open brush water's bounds, facing out of them, are beyond them");
    Require(onBounds.work == GetBoxOnBoundsWork(), "clipping the faces to the bounds spends the work counted");
}

//The work and the held vertices are exact, and the budget's boundaries exact to the unit: placing the box in open air
//holds the vertices of the faces placed and of one face's piece at a time.
static void TestPlacementBudget()
{
    const auto hull = MakePlacementHull(MakeOpenWorld());
    const auto box  = MakeBoxPlacement(s_BoxModel, 0);

    const auto        exact = PlaceBoxWithin(hull, box, {}, {});
    const std::size_t peak  = s_BoxFaces * s_RectangleVertices;
    Require(exact.work == GetOpenBoxWork() && exact.peakHeldVertices == peak, "placing the box in open air spends the work and holds the vertices counted");

    BSPWaterBudget budget;
    budget.maxWork = GetOpenBoxWork();
    Require(PlaceBoxWithin(hull, box, {}, budget).bWithinBudget, "a work budget of exactly the work places the box");

    budget.maxWork      = GetOpenBoxWork() - 1;
    const auto overWork = PlaceBoxWithin(hull, box, {}, budget);
    Require(!overWork.bWithinBudget && overWork.shells.empty(), "a unit less work than needed places nothing");

    budget                 = {};
    budget.maxHeldVertices = peak;
    Require(PlaceBoxWithin(hull, box, {}, budget).bWithinBudget, "a held vertex budget of exactly the peak places the box");

    budget.maxHeldVertices = peak - 1;
    const auto overHeld    = PlaceBoxWithin(hull, box, {}, budget);
    Require(!overHeld.bWithinBudget && overHeld.shells.empty(), "a vertex less than the peak places nothing");
}

//A rectangular turbulent face: center plus or minus the half extents u and v, facing along their cross product.
static BSPTurbulentFace MakeRectangleFace(std::uint32_t plane, const Vector3d& center, const Vector3d& u, const Vector3d& v)
{
    const auto normal = Cross(u, v);

    return {plane, plane, normal * (1.0 / Length(normal)), {center - u - v, center + u - v, center + u + v, center - u + v}};
}

//The turbulent faces of the box's sides, each facing out of it, the east side's last.
static std::vector<BSPTurbulentFace> MakeBoxFaces()
{
    const double   halfWidth = s_BoxHalfWidth;
    const double   halfDepth = s_BoxDepth / 2.0;
    const Vector3d x{halfWidth, 0, 0};
    const Vector3d y{0, halfWidth, 0};
    const Vector3d zSide{0, 0, halfDepth};

    return {
        MakeRectangleFace(s_BoxWestPlane, {-halfWidth, 0, -halfDepth}, zSide, y),
        MakeRectangleFace(s_BoxNorthPlane, {0, halfWidth, -halfDepth}, zSide, x),
        MakeRectangleFace(s_BoxSouthPlane, {0, -halfWidth, -halfDepth}, x, zSide),
        MakeRectangleFace(s_BoxTopPlane, {0, 0, 0}, x, y),
        MakeRectangleFace(s_BoxBottomPlane, {0, 0, -s_BoxDepth}, y, x),
        MakeRectangleFace(s_BoxEastPlane, {halfWidth, 0, -halfDepth}, y, zSide),
    };
}

//The turbulent faces of the box's sides but the east side's.
static std::vector<BSPTurbulentFace> MakeBoxFacesWithoutEast()
{
    auto faces = MakeBoxFaces();
    faces.pop_back();

    return faces;
}

//Matches the faces with the box's shell within the default budget.
static BSPWaterBodySurface MatchBoxShell(const BSPWaterBodyShell& shell, const std::vector<BSPTurbulentFace>& faces)
{
    const auto surfaces = MatchWaterSurfaces({shell}, faces);
    Require(surfaces.bWithinBudget && surfaces.bodies.size() == s_OneBody, "the default budget matches the box's surface");

    return surfaces.bodies.front();
}

//Matches the faces with the box at the origin, placed among the brush water.
static BSPWaterBodySurface MatchPlacedBox(const BSPPointHull& hull, const std::vector<BSPWaterPlacement>& brushWater, const std::vector<BSPTurbulentFace>& faces)
{
    return MatchBoxShell(PlaceBox(hull, MakeBoxPlacement(s_BoxModel, 0), brushWater), faces);
}

//Matches the faces with the box at the origin as its own tree bounds it.
static BSPWaterBodySurface MatchUnplacedBox(const BSPPointHull& hull, const std::vector<BSPTurbulentFace>& faces)
{
    return MatchBoxShell(FindBoxShells(hull, MakeBoxPlacement(s_BoxModel, 0)).shells.front(), faces);
}

//Whether the surface matches: it has neither flag.
static bool IsMatched(const BSPWaterBodySurface& surface)
{
    return !surface.bUncovered && !surface.bOverhanging;
}

//The surface of a box whose side a wall buries, or another box abuts, matches once placed: the side needs no water
//face, and the faces of the other sides that reach into the wall do not overhang. Unplaced, the side is uncovered.
static void TestPlacedBoxMatches()
{
    const auto exposed    = MakeBoxFacesWithoutEast();
    const auto allFaces   = MakeBoxFaces();
    const auto takenFaces = exposed.size();

    const auto wall = MakePlacementHull(MakeWallAtX(s_BoxHalfWidth));
    Require(IsMatched(MatchPlacedBox(wall, {}, exposed)), "a box with no face on the side the wall buries matches once placed");
    Require(MatchUnplacedBox(wall, exposed).bUncovered, "unplaced, the buried side is uncovered");

    const auto buriedFace = MatchPlacedBox(wall, {}, allFaces);
    Require(IsMatched(buriedFace) && buriedFace.faces.size() == takenFaces, "a face on the buried side lies on no air face");

    const auto halfIn = MatchPlacedBox(MakePlacementHull(MakeWallAtX(0)), {}, allFaces);
    Require(IsMatched(halfIn) && halfIn.faces.size() == takenFaces, "faces reaching into the wall through the middle of the box do not overhang it");

    const auto open = MakePlacementHull(MakeOpenWorld());
    const auto next = MakeBoxPlacement(s_OtherBoxModel, s_NextBoxX);
    Require(IsMatched(MatchPlacedBox(open, {next}, exposed)), "a box with no face on the side another box abuts matches once placed");
}

int main()
{
    TestBoxInOpenAir();
    TestSplitInOpenAir();
    TestSideAgainstWall();
    TestBoxHalfInWall();
    TestBoxOrigin();
    TestBoxesSideBySide();
    TestBoxOnWorldPool();
    TestSideAgainstSky();
    TestUnusableTrees();
    TestFarBrushWater();
    TestBuriedBox();
    TestOpenBrushTree();
    TestPlacementBudget();
    TestPlacedBoxMatches();

    std::cout << "UtilGoldSrcAssetConverter water placement tests passed\n";

    return EXIT_SUCCESS;
}
