//Tests of building a map's water volumes: which groups of the bodies of the world's and brush entities' water become
//volumes, and why the others stay thin water.
#include "BSPWaterVolumeBuilder.h"

#include "BSPWaterFragments.h"
#include "BSPWaterTreeSplitter.h"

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

//A budget of work that finding the fragments of the pool's cell exceeds.
constexpr std::uint64_t s_TinyWork = 1;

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

//The bounds of the brush model at the pool's center.
static Vector3d GetCenterBoxMins()
{
    return {-s_BrushHalfWidth, -s_BrushHalfWidth, -s_BrushHalfWidth};
}

static Vector3d GetCenterBoxMaxs()
{
    return {s_BrushHalfWidth, s_BrushHalfWidth, s_BrushHalfWidth};
}

//The bounds of the brush model beside the pool.
static Vector3d GetBesideBoxMins()
{
    return {s_PoolHalfWidth + s_WallGap, -s_BesideHalfY, -s_BesideDepth};
}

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
    const double c = s_PoolHalfWidth;

    return {face, GetTopPlane(hull), {0, 0, 1}, {{minX, -c, 0}, {maxX, -c, 0}, {maxX, c, 0}, {minX, c, 0}}};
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

//The brush water entity beside the pool, its top a turbulent face of the pool's material on the plane topPlane.
static BSPWaterVolumeSource MakeBesideSource(std::uint32_t topPlane)
{
    const auto mins = GetBesideBoxMins();
    const auto maxs = GetBesideBoxMaxs();

    BSPWaterVolumeSource source;
    source.placement = {s_BrushEntity, s_BrushModel, {}, mins, maxs, BSPContentsWater};
    source.faces     = {{s_BesideTopFace, topPlane, {0, 0, 1}, {{mins.x, mins.y, maxs.z}, {maxs.x, mins.y, maxs.z}, {maxs.x, maxs.y, maxs.z}, {mins.x, maxs.y, maxs.z}}}};
    source.materials = {s_WaterMaterial};

    return source;
}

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
}

static void TestPoolOfOneMaterialInTwoFaces()
{
    const auto hull    = MakeHull();
    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial, s_WaterMaterial)});

    Require(volumes.groups.size() == 1 && volumes.groups.front().block == BSPWaterVolumeBlock::None, "a surface of two faces of one material is a volume");
    Require(volumes.models.front().bodies.front().surface.size() == 2, "the volume keeps both faces of its surface");
}

static void TestPoolOfTwoMaterials()
{
    const auto hull    = MakeHull();
    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial, s_OtherWaterMaterial)});

    Require(volumes.groups.size() == 1, "the pool is one group");

    const auto& group = volumes.groups.front();
    const auto& body  = volumes.models.front().bodies.front();
    Require(group.block == BSPWaterVolumeBlock::SeveralMaterials && group.model == s_WorldSource && group.body == s_FirstBody, "a surface of two materials is none, for the pool");
    Require(body.block == BSPWaterVolumeBlock::None, "the body itself could be a volume");
    Require(body.mesh.triangles.empty() && body.surface.empty(), "a body that is none keeps no mesh");
}

static void TestPoolWithoutSurface()
{
    const auto hull    = MakeHull();
    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource()});

    Require(volumes.groups.size() == 1 && volumes.groups.front().block == BSPWaterVolumeBlock::NoSurface, "a pool without turbulent faces has no material: none");
}

static void TestWithoutWater()
{
    const auto hull    = MakeHull(BSPContentsEmpty);
    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial)});

    Require(volumes.models.size() == 1 && volumes.models.front().bodies.empty() && !volumes.models.front().bOutOfBudget, "a world without liquid leaves has no bodies");
    Require(volumes.groups.empty(), "nor groups");
}

static void TestOutOfBudget()
{
    const auto hull = MakeHull();

    BSPWaterBudget budget;
    budget.maxWork = s_TinyWork;

    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial)}, budget);

    Require(volumes.models.front().bOutOfBudget && volumes.models.front().bodies.empty(), "water whose fragments exceed the budget has no bodies");
    Require(volumes.groups.empty(), "nor groups");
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
    Require(model.bodies.front().block == BSPWaterVolumeBlock::OutOfBudget && volumes.groups.front().block == BSPWaterVolumeBlock::OutOfBudget, "it is none for the budget");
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

//The box beside the pool, whose pushed west face the pool's water hides, joins the pool's group through that water.
static void TestHidingWaterJoins()
{
    std::uint32_t topPlane = 0;
    const auto    hull     = MakeHull(BSPContentsWater, BSPContentsWater, GetBesideBoxMins(), GetBesideBoxMaxs(), topPlane);
    const auto    volumes  = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial), MakeBesideSource(topPlane)});

    const auto& pool   = volumes.models[s_WorldSource].bodies;
    const auto& beside = volumes.models[s_BrushSource].bodies;
    Require(pool.size() == 1 && beside.size() == 1, "the pool and the box are a body each");
    Require(pool.front().group == beside.front().group && volumes.groups.size() == 1, "the water hiding the box's pushed face joins it to the pool");
}

static void TestRotatedBrushIsNotPlaced()
{
    const auto hull    = MakeHull();
    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial), MakeBrushSource(BSPWaterVolumeBlock::RotatedEntity)});

    const auto& pool  = volumes.models[s_WorldSource].bodies.front();
    const auto& brush = volumes.models[s_BrushSource].bodies;
    Require(brush.size() == 1 && brush.front().block == BSPWaterVolumeBlock::RotatedEntity, "the rotated brush's body is none for its rotation");
    Require(volumes.groups[brush.front().group].block == BSPWaterVolumeBlock::RotatedEntity, "its group is none for its rotation");
    Require(pool.group != brush.front().group && volumes.groups[pool.group].block == BSPWaterVolumeBlock::None, "the pool does not meet the rotated brush's water: it stays a volume");
}

static void TestSharedBrushJoinsPool()
{
    const auto hull    = MakeHull();
    const auto volumes = BuildWaterVolumes(hull, {MakeWorldSource(hull, s_WaterMaterial), MakeBrushSource(BSPWaterVolumeBlock::SharedModel)});

    const auto& pool  = volumes.models[s_WorldSource].bodies.front();
    const auto& brush = volumes.models[s_BrushSource].bodies;
    Require(brush.size() == 1 && brush.front().block == BSPWaterVolumeBlock::SharedModel, "the shared brush's body is none for its sharing");
    Require(pool.group == brush.front().group && volumes.groups.size() == 1, "the pool's surface meets the shared brush's water: one group");

    const auto& group = volumes.groups.front();
    Require(group.block != BSPWaterVolumeBlock::None && group.bodyCount == 2, "the group of both is none");
    Require(pool.mesh.triangles.empty(), "the pool keeps no mesh");
}

int main()
{
    TestPoolIsVolume();
    TestPoolOfOneMaterialInTwoFaces();
    TestPoolOfTwoMaterials();
    TestPoolWithoutSurface();
    TestWithoutWater();
    TestOutOfBudget();
    TestOutOfBudgetAfterBodies();
    TestMixedLiquid();
    TestHidingWaterJoins();
    TestRotatedBrushIsNotPlaced();
    TestSharedBrushJoinsPool();

    std::cout << "BSP water volume builder tests passed\n";
    return EXIT_SUCCESS;
}
