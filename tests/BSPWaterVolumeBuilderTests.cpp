//Tests of building a map's water volumes: which groups of the bodies of the world's and brush entities' water become
//volumes, and why the others stay thin water.
#include "BSPWaterVolumeBuilder.h"

#include "BSPWaterBodies.h"
#include "BSPWaterFragments.h"
#include "BSPWaterShell.h"
#include "BSPWaterPush.h"
#include "BSPWaterTreeSplitter.h"

#include <algorithm>
#include <set>
#include <cstddef>
#include <cstdint>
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

//The pool of the world: water in [-s_PoolHalfWidth, s_PoolHalfWidth]^2 x [-s_PoolDepth, 0], open air above z = 0
//everywhere, solid elsewhere below; the world's bounds are s_WorldHalfSize around the origin.
constexpr float  s_PoolHalfWidth = 16.0f;
constexpr float  s_PoolDepth     = 16.0f;
constexpr double s_WorldHalfSize = 64.0;

//A point in the west half of the pool, the east half's, and one in the air over the pool; the pool of MakeHull() is
//one leaf, one cell.
constexpr double      s_PoolQuarterWidth = s_PoolHalfWidth / 2.0;
constexpr double      s_PoolHalfDepth    = s_PoolDepth / 2.0;
static const Vector3d s_InWestPool{-s_PoolQuarterWidth, 0.0, -s_PoolHalfDepth};
static const Vector3d s_InEastPool{s_PoolQuarterWidth, 0.0, -s_PoolHalfDepth};
static const Vector3d s_OverPool{0.0, 0.0, s_PoolHalfDepth};
constexpr std::size_t s_PoolCells = 1;

//A brush water entity's model: a box s_BrushHalfWidth around its origin, placed at the pool's center, where it sticks
//out of the water.
constexpr float         s_BrushHalfWidth = 4.0f;
constexpr std::uint32_t s_BrushModel     = 1;
constexpr std::uint32_t s_BrushEntity    = 5;

//A brush water entity's model beside the pool: a box east of the pool's east wall, s_WallGap from it, its top level
//with the pool's surface, which a push of the box's west face reaches through the gap into the pool.
constexpr float s_WallGap        = 0.5f;
constexpr float s_BesideEastEdge = 24.0f;
constexpr float s_BesideHalfY    = 8.0f;
constexpr float s_BesideDepth    = 8.0f;

//The leaves of the hull.
constexpr std::int32_t s_SolidLeaf = 0;
constexpr std::int32_t s_EmptyLeaf = 1;
constexpr std::int32_t s_PoolLeaf  = 2;
constexpr std::int32_t s_SlimeLeaf = 3;

//Plane types of axial planes.
constexpr std::int32_t s_PlaneX = 0;
constexpr std::int32_t s_PlaneY = 1;
constexpr std::int32_t s_PlaneZ = 2;

//The turbulent faces over the pool and over the box beside it, by their index into the BSP's faces.
constexpr std::uint32_t s_TopFace       = 10;
constexpr std::uint32_t s_SecondTopFace = 11;
constexpr std::uint32_t s_BesideTopFace = 12;

//Materials of the turbulent faces.
constexpr std::uint32_t s_WaterMaterial      = 7;
constexpr std::uint32_t s_OtherWaterMaterial = 8;

//The sources of the fixtures: the world's first, then the brush entity's.
constexpr std::size_t s_WorldSource = 0;
constexpr std::size_t s_BrushSource = 1;

//The first body of a model and the first group.
constexpr std::size_t s_FirstBody  = 0;
constexpr std::size_t s_FirstGroup = 0;

//A budget of work that finding the fragments of the pool's cell exceeds, and budgets of cells and half-spaces that
//finding the pool's cell does.
constexpr std::uint64_t s_TinyWork     = 1;
constexpr std::size_t   s_NoCells      = 0;
constexpr std::size_t   s_NoHalfSpaces = 0;

//A brush water entity's model under the pool's surface, at its center: its water lies wholly in the pool's.
constexpr float s_SubmergedTop    = -4.0f;
constexpr float s_SubmergedBottom = -12.0f;

//How many of the cells hold the point: it is behind every plane of the cell.
static std::size_t CountCellsHolding(const std::vector<BSPWaterVolumeCell>& cells, const Vector3d& point)
{
    const auto IsBehindPlane = [&point](const BSPWaterPlane& plane) {
        return Dot(plane.normal, point) <= plane.dist;
    };
    const auto IsBehindAll = [&IsBehindPlane](const BSPWaterVolumeCell& cell) {
        return std::all_of(cell.planes.begin(), cell.planes.end(), IsBehindPlane);
    };

    return static_cast<std::size_t>(std::count_if(cells.begin(), cells.end(), IsBehindAll));
}

//Adds a node splitting by the plane to the hull, its children front and back, and returns its index.
static std::int32_t AddNode(BSPPointHull& hull, const BSPRawPlane& plane, std::int32_t front, std::int32_t back)
{
    hull.planes.push_back(plane);
    hull.nodes.push_back({static_cast<std::uint32_t>(hull.planes.size() - 1), {front, back}});

    return static_cast<std::int32_t>(hull.nodes.size() - 1);
}

//Adds the world's tree: open air above z = 0, below it the pool, its west half in westLeaf and its east half in
//eastLeaf, and solid elsewhere. Returns its root, whose plane the pool's surface lies on.
static std::int32_t AddPoolTree(BSPPointHull& hull, std::int32_t westLeaf, std::int32_t eastLeaf)
{
    const auto solid = GetBSPLeafChild(s_SolidLeaf);
    const auto empty = GetBSPLeafChild(s_EmptyLeaf);
    const auto c     = s_PoolHalfWidth;
    const auto pool  = westLeaf == eastLeaf ? GetBSPLeafChild(westLeaf) : AddNode(hull, {{1, 0, 0}, 0, s_PlaneX}, GetBSPLeafChild(eastLeaf), GetBSPLeafChild(westLeaf));

    const auto bottom = AddNode(hull, {{0, 0, 1}, -s_PoolDepth, s_PlaneZ}, pool, solid);
    const auto south  = AddNode(hull, {{0, 1, 0}, -c, s_PlaneY}, bottom, solid);
    const auto north  = AddNode(hull, {{0, 1, 0}, c, s_PlaneY}, solid, south);
    const auto west   = AddNode(hull, {{1, 0, 0}, -c, s_PlaneX}, north, solid);
    const auto east   = AddNode(hull, {{1, 0, 0}, c, s_PlaneX}, solid, west);

    return AddNode(hull, {{0, 0, 1}, 0, s_PlaneZ}, empty, east);
}

//Adds a brush model's tree: its leaf s_SolidLeaf inside the box from mins to maxs, empty outside. Returns its root, and
//the plane of the box's top in topPlane.
static std::int32_t AddBoxTree(BSPPointHull& hull, const Vector3d& mins, const Vector3d& maxs, std::uint32_t& topPlane)
{
    const auto solid = GetBSPLeafChild(s_SolidLeaf);
    const auto empty = GetBSPLeafChild(s_EmptyLeaf);

    const auto low  = AddNode(hull, {{0, 0, 1}, static_cast<float>(mins.z), s_PlaneZ}, solid, empty);
    const auto high = AddNode(hull, {{0, 0, 1}, static_cast<float>(maxs.z), s_PlaneZ}, empty, low);
    topPlane        = hull.nodes[static_cast<std::size_t>(high)].plane;

    const auto south = AddNode(hull, {{0, 1, 0}, static_cast<float>(mins.y), s_PlaneY}, high, empty);
    const auto north = AddNode(hull, {{0, 1, 0}, static_cast<float>(maxs.y), s_PlaneY}, empty, south);
    const auto west  = AddNode(hull, {{1, 0, 0}, static_cast<float>(mins.x), s_PlaneX}, north, empty);

    return AddNode(hull, {{1, 0, 0}, static_cast<float>(maxs.x), s_PlaneX}, empty, west);
}

//The lower bounds of the brush model at the pool's center.
static Vector3d GetCenterBoxMins()
{
    return {-s_BrushHalfWidth, -s_BrushHalfWidth, -s_BrushHalfWidth};
}

//The upper bounds of the brush model at the pool's center.
static Vector3d GetCenterBoxMaxs()
{
    return {s_BrushHalfWidth, s_BrushHalfWidth, s_BrushHalfWidth};
}

//The lower bounds of the brush model beside the pool.
static Vector3d GetBesideBoxMins()
{
    return {s_PoolHalfWidth + s_WallGap, -s_BesideHalfY, -s_BesideDepth};
}

//The upper bounds of the brush model beside the pool.
static Vector3d GetBesideBoxMaxs()
{
    return {s_BesideEastEdge, s_BesideHalfY, 0};
}

//The hull of the world's pool, its halves holding westContents and eastContents, and of the brush model, a box from
//mins to maxs whose top lies on the plane topPlane.
static BSPPointHull MakeHull(std::int32_t westContents, std::int32_t eastContents, const Vector3d& mins, const Vector3d& maxs, std::uint32_t& topPlane)
{
    BSPPointHull hull;
    hull.leafContents = {BSPContentsSolid, BSPContentsEmpty, westContents, eastContents};

    const auto eastLeaf = westContents == eastContents ? s_PoolLeaf : s_SlimeLeaf;
    const auto world    = AddPoolTree(hull, s_PoolLeaf, eastLeaf);
    hull.headNodes      = {world, AddBoxTree(hull, mins, maxs, topPlane)};

    return hull;
}

//The hull of the world's pool of poolContents and of the brush model at the pool's center.
static BSPPointHull MakeHull(std::int32_t poolContents)
{
    std::uint32_t topPlane = 0;

    return MakeHull(poolContents, poolContents, GetCenterBoxMins(), GetCenterBoxMaxs(), topPlane);
}

//The hull of the world's pool of water and of the brush model at the pool's center.
static BSPPointHull MakeHull()
{
    return MakeHull(BSPContentsWater);
}

//The index of the plane the pool's surface lies on, the plane of the world's root.
static std::uint32_t GetTopPlane(const BSPPointHull& hull)
{
    return hull.nodes[static_cast<std::size_t>(hull.headNodes[BSPWorldModel])].plane;
}

//A turbulent face over the part [minX, maxX] of the pool's surface, facing up.
static BSPTurbulentFace MakeTopFace(const BSPPointHull& hull, std::uint32_t face, double minX, double maxX)
{
    const double halfWidth = s_PoolHalfWidth;

    return {face, GetTopPlane(hull), {0, 0, 1}, {{minX, -halfWidth, 0}, {maxX, -halfWidth, 0}, {maxX, halfWidth, 0}, {minX, halfWidth, 0}}};
}

//The world's water, without turbulent faces.
static BSPWaterVolumeSource MakeWorldSource()
{
    BSPWaterVolumeSource source;
    source.placement.mins = {-s_WorldHalfSize, -s_WorldHalfSize, -s_WorldHalfSize};
    source.placement.maxs = {s_WorldHalfSize, s_WorldHalfSize, s_WorldHalfSize};

    return source;
}

//The world's water, the pool's surface one turbulent face of the material.
static BSPWaterVolumeSource MakeWorldSource(const BSPPointHull& hull, std::uint32_t material)
{
    auto source = MakeWorldSource();
    source.faces.push_back(MakeTopFace(hull, s_TopFace, -s_PoolHalfWidth, s_PoolHalfWidth));
    source.materials.push_back(material);

    return source;
}

//The world's water, each half of the pool's surface a turbulent face of its material.
static BSPWaterVolumeSource MakeWorldSource(const BSPPointHull& hull, std::uint32_t westMaterial, std::uint32_t eastMaterial)
{
    auto source      = MakeWorldSource();
    source.faces     = {MakeTopFace(hull, s_TopFace, -s_PoolHalfWidth, 0), MakeTopFace(hull, s_SecondTopFace, 0, s_PoolHalfWidth)};
    source.materials = {westMaterial, eastMaterial};

    return source;
}

//The brush water entity at the pool's center, with the reason against its volumes.
static BSPWaterVolumeSource MakeBrushSource(BSPWaterVolumeBlock block)
{
    BSPWaterVolumeSource source;
    source.placement = {s_BrushEntity, s_BrushModel, {}, GetCenterBoxMins(), GetCenterBoxMaxs(), BSPContentsWater};
    source.block     = block;

    return source;
}

//The lower bounds of the brush model under the pool's surface.
static Vector3d GetSubmergedBoxMins()
{
    return {-s_BrushHalfWidth, -s_BrushHalfWidth, s_SubmergedBottom};
}

//The upper bounds of the brush model under the pool's surface.
static Vector3d GetSubmergedBoxMaxs()
{
    return {s_BrushHalfWidth, s_BrushHalfWidth, s_SubmergedTop};
}

//The brush water entity beside the pool, its top a turbulent face of the material on the plane topPlane.
static BSPWaterVolumeSource MakeBesideSource(std::uint32_t topPlane, std::uint32_t material)
{
    const auto mins = GetBesideBoxMins();
    const auto maxs = GetBesideBoxMaxs();

    BSPWaterVolumeSource source;
    source.placement = {s_BrushEntity, s_BrushModel, {}, mins, maxs, BSPContentsWater};
    source.faces     = {{s_BesideTopFace, topPlane, {0, 0, 1}, {{mins.x, mins.y, maxs.z}, {maxs.x, mins.y, maxs.z}, {maxs.x, maxs.y, maxs.z}, {mins.x, maxs.y, maxs.z}}}};
    source.materials = {material};

    return source;
}

//The planes AddBoxTree adds after the box's top, and the one before it.
constexpr std::uint32_t s_BoxSouthAfterTop   = 1;
constexpr std::uint32_t s_BoxNorthAfterTop   = 2;
constexpr std::uint32_t s_BoxWestAfterTop    = 3;
constexpr std::uint32_t s_BoxEastAfterTop    = 4;
constexpr std::uint32_t s_BoxBottomBeforeTop = 1;

//The indices of a box's sides among MakeBoxSideFaces'.
constexpr std::size_t s_BoxWestSide = 4;

//The turbulent faces of a box's sides, from firstFace on: the top, the bottom, then south, north, west and east, each
//facing out of the box and wound counterclockwise seen from outside, on the planes of AddBoxTree's box whose top lies
//on topPlane.
static std::vector<BSPTurbulentFace> MakeBoxSideFaces(const Vector3d& mins, const Vector3d& maxs, std::uint32_t topPlane, std::uint32_t firstFace)
{
    const auto& a = mins;
    const auto& b = maxs;

    return {
        {firstFace, topPlane, {0, 0, 1}, {{a.x, a.y, b.z}, {b.x, a.y, b.z}, {b.x, b.y, b.z}, {a.x, b.y, b.z}}},
        {firstFace + 1, topPlane - s_BoxBottomBeforeTop, {0, 0, -1}, {{a.x, a.y, a.z}, {a.x, b.y, a.z}, {b.x, b.y, a.z}, {b.x, a.y, a.z}}},
        {firstFace + 2, topPlane + s_BoxSouthAfterTop, {0, -1, 0}, {{a.x, a.y, a.z}, {b.x, a.y, a.z}, {b.x, a.y, b.z}, {a.x, a.y, b.z}}},
        {firstFace + 3, topPlane + s_BoxNorthAfterTop, {0, 1, 0}, {{a.x, b.y, a.z}, {a.x, b.y, b.z}, {b.x, b.y, b.z}, {b.x, b.y, a.z}}},
        {firstFace + 4, topPlane + s_BoxWestAfterTop, {-1, 0, 0}, {{a.x, a.y, a.z}, {a.x, a.y, b.z}, {a.x, b.y, b.z}, {a.x, b.y, a.z}}},
        {firstFace + 5, topPlane + s_BoxEastAfterTop, {1, 0, 0}, {{b.x, a.y, a.z}, {b.x, b.y, a.z}, {b.x, b.y, b.z}, {b.x, a.y, b.z}}},
    };
}

//The brush water entity under the pool's surface, without turbulent faces.
static BSPWaterVolumeSource MakeSubmergedSource()
{
    BSPWaterVolumeSource source;
    source.placement = {s_BrushEntity, s_BrushModel, {}, GetSubmergedBoxMins(), GetSubmergedBoxMaxs(), BSPContentsWater};

    return source;
}

//Air just beyond the east wall prevents every push. Dropping the mesh must keep the body's evidence.
static void TestThinPoolKeepsPushFailures()
{
    auto       hull                          = MakeHull();
    const auto east                          = hull.nodes[hull.headNodes[BSPWorldModel]].children[BSPBackChild];
    const auto outside                       = AddNode(hull, {{1, 0, 0}, s_PoolHalfWidth + static_cast<float>(BSPWaterMinPushDistance), s_PlaneX}, GetBSPLeafChild(s_EmptyLeaf), GetBSPLeafChild(s_SolidLeaf));
    hull.nodes[east].children[BSPFrontChild] = outside;

    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial)});
    Require(volumes.groups.size() == 1 && volumes.groups.front().block == BSPWaterVolumeBlock::NoPushedBody, "the thin wall prevents the pool from becoming a volume");
    const auto& body = volumes.models.front().bodies.front();
    Require(body.mesh.triangles.empty() && !body.failures.empty(), "the rejected mesh is gone but its diagnostics remain");
    const auto& failure = body.failures.front();
    Require(failure.reason == BSPWaterPushReason::Air && failure.leaf == s_EmptyLeaf && failure.triangle && failure.plane && failure.point.x > s_PoolHalfWidth, "the diagnostic locates the rejected triangle and the air beyond the wall");
}

//A pool whose surface is one face is a volume that keeps its closed mesh and its surface.
static void TestPoolIsVolume()
{
    const auto hull    = MakeHull();
    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial)});

    Require(volumes.models.size() == 1 && !volumes.models.front().bOutOfBudget, "the world's water is within the budget");
    Require(volumes.models.front().bodies.size() == 1 && volumes.groups.size() == 1, "the pool is one body, one group");

    const auto& body  = volumes.models.front().bodies.front();
    const auto& group = volumes.groups.front();
    Require(body.block == BSPWaterVolumeBlock::None && group.block == BSPWaterVolumeBlock::None, "the pool is a volume");
    Require(group.bodyCount == 1 && body.group == s_FirstGroup && body.contents == BSPContentsWater, "the group counts the pool, of water");
    Require(body.mesh.result == BSPWaterMeshResult::Closed && !body.mesh.triangles.empty(), "the volume keeps its closed mesh");
    Require(body.surface.size() == 1 && body.surface.front().face == s_TopFace, "the volume keeps the face of its surface");
    Require(group.material == s_WaterMaterial, "the group is drawn with its surface's material");

    Require(body.cells.size() == s_PoolCells && CountCellsHolding(body.cells, s_InWestPool) == 1 && CountCellsHolding(body.cells, s_InEastPool) == 1,
            "the volume keeps the pool's cell, its planes facing out of it");
    Require(CountCellsHolding(body.cells, s_OverPool) == 0, "no cell holds the air over the pool");
}

//A pool whose surface is two faces of one material is a volume.
static void TestPoolOfOneMaterialInTwoFaces()
{
    const auto hull    = MakeHull();
    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial, s_WaterMaterial)});

    Require(volumes.groups.size() == 1 && volumes.groups.front().block == BSPWaterVolumeBlock::None, "a surface of two faces of one material is a volume");
    Require(volumes.models.front().bodies.front().surface.size() == 2, "the volume keeps both faces of its surface");
}

//A pool whose surface is two faces of two materials stays thin water, the pool's surface giving the reason.
static void TestPoolOfTwoMaterials()
{
    const auto hull    = MakeHull();
    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial, s_OtherWaterMaterial)});

    Require(volumes.groups.size() == 1, "the pool is one group");

    const auto& group = volumes.groups.front();
    const auto& body  = volumes.models.front().bodies.front();
    Require(group.block == BSPWaterVolumeBlock::SeveralMaterials && group.model == s_WorldSource && group.body == s_FirstBody, "a surface of two materials is no volume, for the pool");
    Require(body.block == BSPWaterVolumeBlock::None, "the body itself could be a volume");
    Require(body.mesh.triangles.empty() && body.surface.empty(), "a body that stays thin water keeps no mesh");
}

//A pool of lava, or one whose surface is drawn with an opaque material, is no volume.
static void TestOpaquePools()
{
    const auto lavaHull = MakeHull(BSPContentsLava);
    const auto lava     = BuildWaterVolumes(lavaHull, {MakeWorldSource(lavaHull, s_WaterMaterial)});
    Require(lava.groups.size() == 1 && lava.groups.front().block == BSPWaterVolumeBlock::OpaqueLiquid, "a pool of lava is no volume");

    const auto hull        = MakeHull();
    auto       source      = MakeWorldSource(hull, s_WaterMaterial);
    source.opaqueMaterials = {s_OtherWaterMaterial};
    Require(BuildWaterVolumes(hull, {source}).groups.front().block == BSPWaterVolumeBlock::None, "another opaque material leaves the pool a volume");

    source.opaqueMaterials = {s_WaterMaterial};
    const auto  opaque     = BuildWaterVolumes(hull, {source});
    const auto& body       = opaque.models.front().bodies.front();
    Require(opaque.groups.front().block == BSPWaterVolumeBlock::OpaqueLiquid, "a pool under an opaque surface is no volume");
    Require(body.mesh.triangles.empty() && body.surface.empty(), "an opaque pool keeps no mesh");
}

//Opaque liquid is OpaqueLiquid whatever else keeps it from being a volume, and water that borders lava is not.
static void TestOpaqueLiquidWithOtherReasons()
{
    const auto hull   = MakeHull();
    auto       moving = MakeWorldSource(hull, s_WaterMaterial);
    moving.bMoves     = true;
    Require(BuildWaterVolumes(hull, {moving}).groups.front().block == BSPWaterVolumeBlock::Moves, "moving water is no volume for its moves");

    moving.opaqueMaterials = {s_WaterMaterial};
    Require(BuildWaterVolumes(hull, {moving}).groups.front().block == BSPWaterVolumeBlock::OpaqueLiquid, "moving water under an opaque surface is opaque");

    auto several            = MakeWorldSource(hull, s_WaterMaterial, s_OtherWaterMaterial);
    several.opaqueMaterials = {s_WaterMaterial};
    Require(BuildWaterVolumes(hull, {several}).groups.front().block == BSPWaterVolumeBlock::SeveralMaterials, "a surface with one opaque material of two is not opaque");

    several.opaqueMaterials = {s_WaterMaterial, s_OtherWaterMaterial};
    Require(BuildWaterVolumes(hull, {several}).groups.front().block == BSPWaterVolumeBlock::OpaqueLiquid, "a surface of two opaque materials is opaque");

    //The rotated brush does not meet the pool, and its mesh is never built: its faces tell that it is opaque.
    auto rotated            = MakeBrushSource(BSPWaterVolumeBlock::RotatedEntity);
    rotated.faces           = {MakeTopFace(hull, s_BesideTopFace, -s_BrushHalfWidth, s_BrushHalfWidth)};
    rotated.materials       = {s_OtherWaterMaterial};
    rotated.opaqueMaterials = {s_OtherWaterMaterial};
    const auto turned       = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial), rotated});
    Require(turned.groups[turned.models[s_BrushSource].bodies.front().group].block == BSPWaterVolumeBlock::OpaqueLiquid, "a rotated brush under opaque faces is opaque");
    Require(turned.groups[turned.models[s_WorldSource].bodies.front().group].block == BSPWaterVolumeBlock::None, "the pool it does not meet stays a volume");

    const auto lavaHull       = MakeHull(BSPContentsLava);
    auto       shared         = MakeBrushSource(BSPWaterVolumeBlock::SharedModel);
    shared.placement.contents = BSPContentsLava;
    const auto lava           = BuildWaterVolumes(lavaHull, {MakeWorldSource(lavaHull, s_WaterMaterial), shared});
    Require(lava.groups.size() == 1 && lava.groups.front().block == BSPWaterVolumeBlock::OpaqueLiquid, "a shared brush of lava in a pool of lava is opaque");

    shared.placement.contents = BSPContentsWater;
    const auto mixed          = BuildWaterVolumes(lavaHull, {MakeWorldSource(lavaHull, s_WaterMaterial), shared});
    const auto waterBlock     = mixed.groups[mixed.models[s_BrushSource].bodies.front().group].block;
    Require(waterBlock != BSPWaterVolumeBlock::None && waterBlock != BSPWaterVolumeBlock::OpaqueLiquid, "water in a pool of lava is no volume, and not for being opaque");
}

//A pool without turbulent faces has no material to draw its volume with: it stays thin water.
static void TestPoolWithoutSurface()
{
    const auto hull    = MakeHull();
    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource()});

    Require(volumes.groups.size() == 1 && volumes.groups.front().block == BSPWaterVolumeBlock::NoSurface, "a pool without turbulent faces has no material: no volume");
}

//A world without liquid leaves has no bodies and no groups.
static void TestWithoutWater()
{
    const auto hull    = MakeHull(BSPContentsEmpty);
    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial)});

    Require(volumes.models.size() == 1 && volumes.models.front().bodies.empty() && !volumes.models.front().bOutOfBudget, "a world without liquid leaves has no bodies");
    Require(volumes.groups.empty(), "nor groups");
}

//Water whose fragments exceed the budget has no bodies: the model is out of the budget.
static void TestOutOfBudget()
{
    const auto hull = MakeHull();

    BSPWaterBudget budget;
    budget.maxWork = s_TinyWork;

    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial)}, budget);

    Require(volumes.models.front().bOutOfBudget && volumes.models.front().bodies.empty(), "water whose fragments exceed the budget has no bodies");
    Require(volumes.groups.empty(), "nor groups");
}

//Water whose cells, or their half-spaces, exceed the budget has no bodies: the model is out of the budget.
static void TestCellsOutOfBudget()
{
    const auto hull = MakeHull();

    BSPWaterBudget cellBudget;
    cellBudget.maxCells = s_NoCells;

    BSPWaterBudget halfSpaceBudget;
    halfSpaceBudget.maxHalfSpaces = s_NoHalfSpaces;

    for (const auto& budget : {cellBudget, halfSpaceBudget})
    {
        const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial)}, budget);
        Require(volumes.models.front().bOutOfBudget && volumes.models.front().bodies.empty() && volumes.groups.empty(), "water whose cells exceed the budget has no bodies, out of the budget");
    }
}

//A budget that lets the pool's fragments through, the work and held vertices of finding them, leaves the later steps
//without enough: the pool is a body, out of the budget.
static void TestOutOfBudgetAfterBodies()
{
    const auto hull      = MakeHull();
    const auto world     = MakeWorldSource(hull, s_WaterMaterial);
    const auto fragments = FindWaterFragments(FindModelWater(hull, BSPWorldModel, world.placement.mins, world.placement.maxs), hull);

    BSPWaterBudget budget;
    budget.maxWork         = fragments.work;
    budget.maxHeldVertices = fragments.peakHeldVertices;

    const auto  volumes = BuildWaterVolumes(hull, {world}, budget);
    const auto& model   = volumes.models.front();
    Require(model.bOutOfBudget && model.bodies.size() == 1, "the pool is a body whose later steps exceed the budget");
    Require(model.bodies.front().block == BSPWaterVolumeBlock::OutOfBudget && volumes.groups.front().block == BSPWaterVolumeBlock::OutOfBudget, "it is no volume for the budget");
}

//A pool of water and slime side by side: each body borders the other liquid of its model.
static void TestMixedLiquid()
{
    std::uint32_t topPlane = 0;
    const auto    hull     = MakeHull(BSPContentsWater, BSPContentsSlime, GetCenterBoxMins(), GetCenterBoxMaxs(), topPlane);
    const auto    volumes  = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial)});

    const auto& bodies = volumes.models.front().bodies;
    Require(bodies.size() == 2, "the water and the slime are two bodies");

    for (const auto& body : bodies)
        Require(body.block == BSPWaterVolumeBlock::MixedLiquid, "each borders the other liquid");
}

//The box beside the pool with a turbulent face on its west side, which the wall between them buries.
static BSPWaterVolumeSource MakeBesideSourceWithWestFace(std::uint32_t topPlane, std::uint32_t material)
{
    constexpr std::uint32_t s_BesideWestFace = 13;

    auto source = MakeBesideSource(topPlane, material);
    source.faces.push_back(MakeBoxSideFaces(GetBesideBoxMins(), GetBesideBoxMaxs(), topPlane, s_BesideWestFace)[s_BoxWestSide]);
    source.materials.push_back(material);

    return source;
}

//The box beside the pool, whose pushed west face the pool's water hides, joins the pool's group through that water.
//The turbulent face on its west side, against the wall, the volume buries.
static void TestHidingWaterJoins()
{
    std::uint32_t topPlane = 0;
    const auto    hull     = MakeHull(BSPContentsWater, BSPContentsWater, GetBesideBoxMins(), GetBesideBoxMaxs(), topPlane);
    const auto    volumes  = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial), MakeBesideSourceWithWestFace(topPlane, s_WaterMaterial)});

    const auto& pool   = volumes.models[s_WorldSource].bodies;
    const auto& beside = volumes.models[s_BrushSource].bodies;
    Require(pool.size() == 1 && beside.size() == 1, "the pool and the box are a body each");
    Require(pool.front().group == beside.front().group && volumes.groups.size() == 1, "the water hiding the box's pushed face joins it to the pool");
    Require(volumes.groups.front().block == BSPWaterVolumeBlock::None && beside.front().buriedFaces.size() == 1, "the volume's box buries the face on its walled side");
}

//Counts the air triangles of a body's mesh, and of them those on its water surface.
static std::pair<std::size_t, std::size_t> CountAirTriangles(const BSPWaterVolumeBody& body)
{
    std::size_t air     = 0;
    std::size_t surface = 0;

    for (const auto& triangle : body.mesh.triangles)
    {
        if (triangle.kind != BSPWaterFaceKind::Air)
            continue;

        ++air;

        if (IsWaterVolumeSurfaceTriangle(body, triangle))
            ++surface;
    }

    return {air, surface};
}

//The box beside the pool without turbulent faces joins the pool's volume. The pool's air triangles lie on its water
//surface; the box's, whose water the engine does not draw, close the volume and are not on a surface.
static void TestInvisibleBodyHasNoSurface()
{
    std::uint32_t topPlane = 0;
    const auto    hull     = MakeHull(BSPContentsWater, BSPContentsWater, GetBesideBoxMins(), GetBesideBoxMaxs(), topPlane);

    auto beside = MakeBesideSource(topPlane, s_WaterMaterial);
    beside.faces.clear();
    beside.materials.clear();

    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial), beside});

    Require(volumes.groups.size() == 1 && volumes.groups.front().block == BSPWaterVolumeBlock::None, "the pool and the invisible box are one volume");

    const auto& pool = volumes.models[s_WorldSource].bodies;
    const auto& box  = volumes.models[s_BrushSource].bodies;
    Require(pool.size() == 1 && box.size() == 1, "the pool and the box are a body each");

    const auto [poolAir, poolSurface] = CountAirTriangles(pool.front());
    Require(poolAir > 0 && poolSurface == poolAir, "the pool's air triangles lie on its water surface");

    const auto [boxAir, boxSurface] = CountAirTriangles(box.front());
    Require(boxAir > 0 && boxSurface == 0, "the invisible box's air triangles close the volume, on no surface");
}

//The box beside the pool, its surface of another material than the pool's, makes their group thin water; the box,
//the first body of the group to bring the other material, gives the reason.
static void TestGroupOfTwoMaterials()
{
    std::uint32_t topPlane = 0;
    const auto    hull     = MakeHull(BSPContentsWater, BSPContentsWater, GetBesideBoxMins(), GetBesideBoxMaxs(), topPlane);
    const auto    volumes  = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial), MakeBesideSourceWithWestFace(topPlane, s_OtherWaterMaterial)});

    Require(volumes.groups.size() == 1, "the pool and the box are one group");

    const auto& group = volumes.groups.front();
    Require(group.block == BSPWaterVolumeBlock::SeveralMaterials && group.model == s_BrushSource && group.body == s_FirstBody, "two materials across the group's sources make it no volume, for the box");

    const auto& pool = volumes.models[s_WorldSource].bodies.front();
    Require(pool.mesh.triangles.empty() && pool.surface.empty() && pool.cells.empty(), "thin water keeps no mesh, surface or cells");

    const auto& box = volumes.models[s_BrushSource].bodies.front();
    Require(box.surface.empty() && box.buriedFaces.empty(), "thin water keeps no buried faces");
}

//A box of water under the pool's surface with a turbulent face on each side, as a func_water textured all around, joins
//the pool's volume. Its faces lie on its faces against the pool's water, on no air face: the box buries them, and the
//volume replaces them with the pool's surface.
static void TestSubmergedFacesAreBuried()
{
    constexpr std::uint32_t s_BoxFirstFace = 20;
    constexpr std::size_t   s_BoxSides     = 6;

    std::uint32_t topPlane = 0;
    const auto    hull     = MakeHull(BSPContentsWater, BSPContentsWater, GetSubmergedBoxMins(), GetSubmergedBoxMaxs(), topPlane);
    auto          brush    = MakeSubmergedSource();
    brush.faces            = MakeBoxSideFaces(GetSubmergedBoxMins(), GetSubmergedBoxMaxs(), topPlane, s_BoxFirstFace);
    brush.materials.assign(brush.faces.size(), s_WaterMaterial);

    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial), brush});
    Require(volumes.groups.size() == 1 && volumes.groups.front().block == BSPWaterVolumeBlock::None, "the pool and the box are one volume");

    const auto& pool = volumes.models[s_WorldSource].bodies.front();
    const auto& box  = volumes.models[s_BrushSource].bodies.front();
    Require(box.surface.empty() && box.buriedFaces.size() == s_BoxSides, "the box's faces lie on no air face: it buries all six");

    std::set<std::uint32_t> expected = {s_TopFace};

    for (std::uint32_t side = 0; side < s_BoxSides; ++side)
        expected.insert(s_BoxFirstFace + side);

    Require(CollectWaterVolumeFaces({&pool, &box}) == expected, "the volume replaces the pool's surface and the box's buried faces");
}

//A pool whose surface is three faces, the middle a strip two tolerances wide: wider than the matching's tolerance, so
//it covers part of the surface, but narrower than the weld's reach, which joins its sides. The weld leaves the strip
//without triangles, and the pool cannot be a volume, which would draw none of it.
static void TestNarrowStripLosesSurface()
{
    constexpr double s_StripHalfWidth = BSPWaterVertexRounding;

    const auto hull   = MakeHull();
    auto       source = MakeWorldSource();
    source.faces      = {MakeTopFace(hull, s_TopFace, -s_PoolHalfWidth, -s_StripHalfWidth), MakeTopFace(hull, s_SecondTopFace, -s_StripHalfWidth, s_StripHalfWidth), MakeTopFace(hull, s_BesideTopFace, s_StripHalfWidth, s_PoolHalfWidth)};
    source.materials.assign(source.faces.size(), s_WaterMaterial);

    const auto volumes = BuildWaterVolumes(hull, {source});
    Require(volumes.groups.size() == 1 && volumes.groups.front().block == BSPWaterVolumeBlock::LostSurface, "the strip the weld loses keeps the pool thin water");
    Require(volumes.models[s_WorldSource].bodies.front().block == BSPWaterVolumeBlock::LostSurface, "the pool's body gives the reason");

    //Water that cannot be a volume anyway keeps its own reason, of which the lost face may be only a consequence.
    auto moving   = source;
    moving.bMoves = true;
    Require(BuildWaterVolumes(hull, {moving}).groups.front().block == BSPWaterVolumeBlock::Moves, "moving water keeps its own reason");

    auto uncovered = source;
    uncovered.faces.pop_back();
    uncovered.materials.pop_back();
    Require(BuildWaterVolumes(hull, {uncovered}).groups.front().block == BSPWaterVolumeBlock::NotClosed, "water its surface does not cover keeps its own reason");
}

//The pool's surface face and its mirror facing into the water, as the compile tools make them: the mirror has no
//triangles of its own, as the surface serves both sides, and loses nothing; the pool is a volume replacing both.
static void TestMirroredFaceIsNotLost()
{
    const auto hull   = MakeHull();
    auto       source = MakeWorldSource(hull, s_WaterMaterial);
    auto       mirror = MakeTopFace(hull, s_SecondTopFace, -s_PoolHalfWidth, s_PoolHalfWidth);
    mirror.normal     = {0, 0, -1};
    std::reverse(mirror.vertices.begin(), mirror.vertices.end());
    source.faces.push_back(mirror);
    source.materials.push_back(s_WaterMaterial);

    const auto volumes = BuildWaterVolumes(hull, {source});
    Require(volumes.groups.size() == 1 && volumes.groups.front().block == BSPWaterVolumeBlock::None, "the mirrored face keeps the pool a volume");

    const auto&                   pool     = volumes.models[s_WorldSource].bodies.front();
    const std::set<std::uint32_t> expected = {s_TopFace, s_SecondTopFace};
    Require(CollectWaterVolumeFaces({&pool}) == expected, "the volume replaces the face and its mirror");
}

//A box of water under the pool's surface meets the pool's water from its own side only. When its later steps exceed
//the budget, it keeps the neighbors its placement found, so the pool stays in its group, no volume.
static void TestNeighborsKeptOutOfBudget()
{
    std::uint32_t topPlane = 0;
    const auto    hull     = MakeHull(BSPContentsWater, BSPContentsWater, GetSubmergedBoxMins(), GetSubmergedBoxMaxs(), topPlane);
    const auto    world    = MakeWorldSource(hull, s_WaterMaterial);
    const auto    brush    = MakeSubmergedSource();

    //The budget is what finding the pool's and the box's fragments and placing the box's shell take.
    const auto& placement      = brush.placement;
    const auto  worldFragments = FindWaterFragments(FindModelWater(hull, BSPWorldModel, world.placement.mins, world.placement.maxs), hull);
    const auto  brushWater     = FindBrushWater(hull, placement.model, placement.mins, placement.maxs, placement.contents);
    const auto  brushFragments = FindWaterFragments(brushWater, hull);
    const auto  brushBodies    = FindWaterBodies(brushWater, brushFragments);
    const auto  placed         = PlaceWaterBodyShells(FindWaterBodyShells(brushBodies, brushWater, hull, brushFragments), brushBodies, hull, placement, {placement});
    Require(placed.bWithinBudget && placed.neighbors.size() == 1 && !placed.neighbors.front().empty(), "the box's placement finds the pool");

    BSPWaterBudget budget;
    budget.maxWork         = std::max({worldFragments.work, brushFragments.work, placed.work});
    budget.maxHeldVertices = std::max({worldFragments.peakHeldVertices, brushFragments.peakHeldVertices, placed.peakHeldVertices});

    const auto  volumes = BuildWaterVolumes(hull, {world, brush}, budget);
    const auto& pool    = volumes.models[s_WorldSource].bodies;
    const auto& box     = volumes.models[s_BrushSource];
    Require(box.bOutOfBudget && box.bodies.size() == 1 && pool.size() == 1, "the box's later steps exceed the budget, both bodies found");
    Require(pool.front().group == box.bodies.front().group && volumes.groups[pool.front().group].block != BSPWaterVolumeBlock::None, "the box's neighbor keeps the pool in its group, no volume");
}

//A rotated brush's water stays thin water, and the pool, which does not meet it, stays a volume.
static void TestRotatedBrushIsNotPlaced()
{
    const auto hull    = MakeHull();
    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial), MakeBrushSource(BSPWaterVolumeBlock::RotatedEntity)});

    const auto& pool  = volumes.models[s_WorldSource].bodies.front();
    const auto& brush = volumes.models[s_BrushSource].bodies;
    Require(brush.size() == 1 && brush.front().block == BSPWaterVolumeBlock::RotatedEntity, "the rotated brush's body is no volume for its rotation");
    Require(volumes.groups[brush.front().group].block == BSPWaterVolumeBlock::RotatedEntity, "its group is no volume for its rotation");
    Require(pool.group != brush.front().group && volumes.groups[pool.group].block == BSPWaterVolumeBlock::None, "the pool does not meet the rotated brush's water: it stays a volume");
}

//A shared brush whose water the pool's surface meets joins the pool's group, which stays thin water.
static void TestSharedBrushJoinsPool()
{
    const auto hull    = MakeHull();
    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial), MakeBrushSource(BSPWaterVolumeBlock::SharedModel)});

    const auto& pool  = volumes.models[s_WorldSource].bodies.front();
    const auto& brush = volumes.models[s_BrushSource].bodies;
    Require(brush.size() == 1 && brush.front().block == BSPWaterVolumeBlock::SharedModel, "the shared brush's body is no volume for its sharing");
    Require(pool.group == brush.front().group && volumes.groups.size() == 1, "the pool's surface meets the shared brush's water: one group");

    const auto& group = volumes.groups.front();
    Require(group.block != BSPWaterVolumeBlock::None && group.bodyCount == 2, "the group of both is no volume");
    Require(pool.mesh.triangles.empty(), "the pool keeps no mesh");
}

int main()
{
    TestPoolIsVolume();
    TestThinPoolKeepsPushFailures();
    TestPoolOfOneMaterialInTwoFaces();
    TestPoolOfTwoMaterials();
    TestOpaquePools();
    TestOpaqueLiquidWithOtherReasons();
    TestPoolWithoutSurface();
    TestWithoutWater();
    TestOutOfBudget();
    TestCellsOutOfBudget();
    TestOutOfBudgetAfterBodies();
    TestMixedLiquid();
    TestHidingWaterJoins();
    TestInvisibleBodyHasNoSurface();
    TestGroupOfTwoMaterials();
    TestSubmergedFacesAreBuried();
    TestNarrowStripLosesSurface();
    TestMirroredFaceIsNotLost();
    TestNeighborsKeptOutOfBudget();
    TestRotatedBrushIsNotPlaced();
    TestSharedBrushJoinsPool();

    std::cout << "BSP water volume builder tests passed\n";
    return EXIT_SUCCESS;
}
