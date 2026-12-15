#include "ShadowProxyHull.h"

#include "ShadowProxyGLTF.h"

#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

namespace GoldSrcAssetConverter
{
//The spatial data the converter writes (docs/GoldSrcBSPExtrasSchema.md, "spatialData"), and the lumps and the hull
//read from it.
constexpr char        s_CollisionData[]      = "collision";
constexpr char        s_VisibilityData[]     = "visibility";
constexpr char        s_SpatialEncoding[]    = "goldsrc-bsp30";
constexpr int         s_SpatialFormatVersion = 1;
constexpr char        s_PlanesLump[]         = "planes";
constexpr char        s_NodesLump[]          = "nodes";
constexpr char        s_LeavesLump[]         = "leaves";
constexpr std::size_t s_PointHull            = 0;

//A lump's byte length is 32 bits, as the BSP's lump directory stores it.
constexpr double s_MaxLumpBytes = std::numeric_limits<std::uint32_t>::max();

//The report's names of the hull sources.
constexpr char s_HullSourceNone[]       = "none";
constexpr char s_HullSourceWorldModel[] = "worldModel";
constexpr char s_HullSourceBSP[]        = "bsp";

//The records of a lump: count of them from pData.
struct HullLump
{
    const std::uint8_t* pData{};
    std::size_t         count{};
};

//How far the cycle check has walked a node: not yet, under way below it, or all of its subtree.
enum class HullNodeWalk : std::uint8_t
{
    New,
    Open,
    Done
};

const char* GetShadowProxyHullSourceName(ShadowProxyHullSource source)
{
    switch (source)
    {
        case ShadowProxyHullSource::WorldModel:
            return s_HullSourceWorldModel;
        case ShadowProxyHullSource::BSP:
            return s_HullSourceBSP;
        case ShadowProxyHullSource::None:
            break;
    }

    return s_HullSourceNone;
}

//Decodes the records of the three lumps into the hull's tables.
static void DecodeHullLumps(const HullLump& planes, const HullLump& nodes, const HullLump& leaves, ShadowProxyHull& hull)
{
    hull.planes.resize(planes.count);
    hull.nodes.resize(nodes.count);
    hull.leafContents.resize(leaves.count);

    for (std::size_t i = 0; i < planes.count; ++i)
        hull.planes[i] = DecodeBSPPlane(planes.pData + i * BSPPlaneBytes);

    for (std::size_t i = 0; i < nodes.count; ++i)
        hull.nodes[i] = DecodeBSPNode(nodes.pData + i * BSPNodeBytes);

    for (std::size_t i = 0; i < leaves.count; ++i)
        hull.leafContents[i] = DecodeBSPLeafContents(leaves.pData + i * BSPLeafBytes);
}

//Whether every plane is finite and every node names a plane and children the hull has.
static bool AreHullRecordsValid(const ShadowProxyHull& hull)
{
    for (const auto& plane : hull.planes)
    {
        if (!std::isfinite(plane.normal.x) || !std::isfinite(plane.normal.y) || !std::isfinite(plane.normal.z) || !std::isfinite(plane.dist))
            return false;
    }

    for (const auto& node : hull.nodes)
    {
        if (node.plane >= hull.planes.size())
            return false;

        for (const auto child : node.children)
        {
            const bool bNode = child >= 0 && static_cast<std::size_t>(child) < hull.nodes.size();
            const bool bLeaf = child < 0 && static_cast<std::size_t>(GetBSPChildLeaf(child)) < hull.leafContents.size();

            if (!bNode && !bLeaf)
                return false;
        }
    }

    return true;
}

//Whether root is a leaf, or a node whose subtree holds no cycle: no node is below itself. walks keeps what earlier
//roots walked, so a subtree two roots share is walked once.
static bool IsAcyclicTree(const ShadowProxyHull& hull, std::int32_t root, std::vector<HullNodeWalk>& walks)
{
    if (root < 0 || walks[root] == HullNodeWalk::Done)
        return true;

    //Each node walked with the next of its children to walk.
    std::vector<std::pair<std::int32_t, std::size_t>> path{{root, 0}};
    walks[root] = HullNodeWalk::Open;

    while (!path.empty())
    {
        const auto node = path.back().first;

        if (path.back().second == BSPNodeChildren)
        {
            walks[node] = HullNodeWalk::Done;
            path.pop_back();
            continue;
        }

        const auto child = hull.nodes[node].children[path.back().second++];

        if (child < 0 || walks[child] == HullNodeWalk::Done)
            continue;

        if (walks[child] == HullNodeWalk::Open)
            return false;

        walks[child] = HullNodeWalk::Open;
        path.push_back({child, 0});
    }

    return true;
}

//Replaces each root that is not a node of the hull or whose tree has a cycle by ShadowProxyUnknownHeadNode. The hull's
//records must be valid. False when it replaced one.
static bool KeepUsableRoots(ShadowProxyHull& hull)
{
    std::vector<HullNodeWalk> walks(hull.nodes.size(), HullNodeWalk::New);
    bool                      bAllUsable = true;

    for (auto& headNode : hull.headNodes)
    {
        const bool bNode = headNode >= 0 && static_cast<std::size_t>(headNode) < hull.nodes.size();

        if (headNode == ShadowProxyUnknownHeadNode || (bNode && IsAcyclicTree(hull, headNode, walks)))
            continue;

        headNode   = ShadowProxyUnknownHeadNode;
        bAllUsable = false;
    }

    return bAllUsable;
}

//A count of bytes or records in the spatial data: a whole number from 0 to s_MaxLumpBytes.
static bool ReadSpatialCount(const tinygltf::Value& value, std::size_t& count)
{
    if (!value.IsNumber())
        return false;

    const auto number = value.GetNumberAsDouble();

    if (!(number >= 0) || number > s_MaxLumpBytes || std::floor(number) != number)
        return false;

    count = static_cast<std::size_t>(number);

    return true;
}

//The records of the lump szLump of the spatial data: its byteLength holds count records of recordBytes, as it says,
//in its buffer view, which an empty lump does not have.
static bool ReadSpatialLump(const tinygltf::Model& world, const tinygltf::Value& lumps, const char* szLump, std::size_t recordBytes, HullLump& lump)
{
    const auto& description = GetExtrasMember(lumps, szLump);

    std::size_t byteLength{};
    std::size_t lumpRecordBytes{};

    const bool bCounts = ReadSpatialCount(GetExtrasMember(description, "byteLength"), byteLength) &&
        ReadSpatialCount(GetExtrasMember(description, "recordBytes"), lumpRecordBytes) && ReadSpatialCount(GetExtrasMember(description, "count"), lump.count);

    if (!bCounts || lumpRecordBytes != recordBytes || lump.count != byteLength / recordBytes || byteLength % recordBytes)
        return false;

    lump.pData = nullptr;

    if (!byteLength)
        return true;

    const auto& view = GetExtrasMember(description, "bufferView");

    std::size_t viewBytes{};

    return view.IsInt() && LocateBufferView(world, view.Get<int>(), lump.pData, viewBytes) && viewBytes == byteLength;
}

//The hull 0 root of every model of the collision data, by model index; each model once.
static bool ReadCollisionHeadNodes(const tinygltf::Value& models, std::vector<std::int32_t>& headNodes)
{
    if (!models.IsArray())
        return false;

    headNodes.assign(models.ArrayLen(), ShadowProxyUnknownHeadNode);

    std::vector<bool> read(models.ArrayLen(), false);

    for (std::size_t i = 0; i < models.ArrayLen(); ++i)
    {
        const auto& model = models.Get(static_cast<int>(i));
        const auto& index = GetExtrasMember(model, "index");
        const auto& roots = GetExtrasMember(model, "headNodes");
        const auto& root  = GetExtrasElement(roots, s_PointHull);

        const bool bIndex = index.IsInt() && index.Get<int>() >= 0 && static_cast<std::size_t>(index.Get<int>()) < headNodes.size() && !read[index.Get<int>()];

        if (!bIndex || !roots.IsArray() || roots.ArrayLen() != BSPMaxHulls || !root.IsInt())
            return false;

        read[index.Get<int>()]      = true;
        headNodes[index.Get<int>()] = root.Get<int>();
    }

    return true;
}

//The hull of the spatial data szKind (collision or visibility) of the world model; false with the reason when it is
//not what the converter writes.
static bool ReadSpatialHull(const tinygltf::Model& world, const tinygltf::Value& data, const char* szKind, ShadowProxyHull& hull, std::string& error)
{
    const auto& encoding  = GetExtrasMember(data, "encoding");
    const auto& version   = GetExtrasMember(data, "formatVersion");
    const bool  bEncoding = encoding.IsString() && encoding.Get<std::string>() == s_SpatialEncoding && version.IsInt() && version.Get<int>() == s_SpatialFormatVersion;

    if (!bEncoding)
    {
        error = "has an encoding or format version the generator does not read";
        return false;
    }

    const auto& lumps = GetExtrasMember(data, "lumps");

    HullLump planes;
    HullLump nodes;
    HullLump leaves;

    const bool bLumps = ReadSpatialLump(world, lumps, s_PlanesLump, BSPPlaneBytes, planes) && ReadSpatialLump(world, lumps, s_NodesLump, BSPNodeBytes, nodes) &&
        ReadSpatialLump(world, lumps, s_LeavesLump, BSPLeafBytes, leaves);

    if (!bLumps)
    {
        error = "has planes, nodes or leaves whose lumps cannot be read";
        return false;
    }

    const bool  bCollision = std::strcmp(szKind, s_CollisionData) == 0;
    const auto& rootNode   = GetExtrasMember(data, "rootNode");
    const bool  bRoots     = bCollision ? ReadCollisionHeadNodes(GetExtrasMember(data, "models"), hull.headNodes) : rootNode.IsInt();

    if (!bRoots)
    {
        error = "has hull roots that cannot be read";
        return false;
    }

    if (!bCollision)
        hull.headNodes = {rootNode.Get<int>()};

    DecodeHullLumps(planes, nodes, leaves, hull);

    if (!AreHullRecordsValid(hull) || !KeepUsableRoots(hull))
    {
        error = "has planes that are not finite, or nodes that name records it does not have or are below themselves";
        return false;
    }

    hull.source = ShadowProxyHullSource::WorldModel;

    return true;
}

void ReadShadowProxyHullFromWorldModel(const tinygltf::Model& world, ShadowProxyHull& hull, std::string& problem)
{
    hull = {};
    problem.clear();

    const auto& spatial = GetExtrasMember(GetExtrasMember(world.asset.extras, "goldsrc"), "spatialData");

    for (const auto* szKind : {s_CollisionData, s_VisibilityData})
    {
        const auto& data = GetExtrasMember(spatial, szKind);

        if (!data.IsObject())
            continue;

        std::string error;

        if (ReadSpatialHull(world, data, szKind, hull, error))
            return;

        hull = {};
        problem += (problem.empty() ? "the world model's " : "; its ") + std::string(szKind) + " data " + error;
    }
}

void ReadShadowProxyHullFromBSP(const CBSPFileReader& reader, ShadowProxyHull& hull)
{
    hull = {};

    const HullLump planes{reader.GetLumpData(GoldSrcRender::BSPPlaneLump), reader.GetRecordCount(GoldSrcRender::BSPPlaneLump, BSPPlaneBytes)};
    const HullLump nodes{reader.GetLumpData(GoldSrcRender::BSPNodeLump), reader.GetRecordCount(GoldSrcRender::BSPNodeLump, BSPNodeBytes)};
    const HullLump leaves{reader.GetLumpData(GoldSrcRender::BSPLeafLump), reader.GetRecordCount(GoldSrcRender::BSPLeafLump, BSPLeafBytes)};
    const auto     modelCount = reader.GetRecordCount(GoldSrcRender::BSPModelLump, GoldSrcRender::BSPModelBytes);

    DecodeHullLumps(planes, nodes, leaves, hull);

    if (!AreHullRecordsValid(hull))
    {
        hull = {};
        return;
    }

    for (std::uint32_t model = 0; model < modelCount; ++model)
        hull.headNodes.push_back(reader.ReadModel(model).headNodes[s_PointHull]);

    //ValidateBSPAsset checks the world's tree; a submodel's tree that cannot be used leaves its model unchecked.
    KeepUsableRoots(hull);
    hull.source = ShadowProxyHullSource::BSP;
}

//A product of floats, as GoldSrc computes it. GoldSrc classifies a float point against float planes; each operation
//here is carried out in double and rounded to float: the double result of a product or a sum of floats rounds to the
//float result, so the classification is the engine's whatever precision the compiler keeps intermediate floats in.
static float MultiplyFloats(float a, float b)
{
    return static_cast<float>(static_cast<double>(a) * b);
}

//A sum of floats, as GoldSrc computes it.
static float AddFloats(float a, float b)
{
    return static_cast<float>(static_cast<double>(a) + b);
}

//The point's distance in front of the plane, as GoldSrc computes it: the point's coordinate on the axis of an axial
//plane, its dot product with the normal of another, less the plane's distance.
static float GetPlaneDistance(const BSPRawPlane& plane, const Vector3& point)
{
    const float coordinates[] = {point.x, point.y, point.z};

    if (plane.type >= 0 && plane.type < BSPAxialPlaneTypes)
        return AddFloats(coordinates[plane.type], -plane.dist);

    const auto dot = AddFloats(AddFloats(MultiplyFloats(plane.normal.x, point.x), MultiplyFloats(plane.normal.y, point.y)), MultiplyFloats(plane.normal.z, point.z));

    return AddFloats(dot, -plane.dist);
}

bool GetShadowProxyHullContents(const ShadowProxyHull& hull, std::uint32_t model, const Vector3d& point, std::int32_t& contents)
{
    if (model >= hull.headNodes.size() || hull.headNodes[model] < 0)
        return false;

    const Vector3 floatPoint{static_cast<float>(point.x), static_cast<float>(point.y), static_cast<float>(point.z)};

    auto child = hull.headNodes[model];

    //A tree visits each node once on the way down; more steps would mean a cycle, which the readers exclude.
    for (std::size_t step = 0; step <= hull.nodes.size(); ++step)
    {
        if (child < 0)
        {
            contents = hull.leafContents[static_cast<std::size_t>(GetBSPChildLeaf(child))];
            return true;
        }

        const auto& node  = hull.nodes[static_cast<std::size_t>(child)];
        const bool  bBack = GetPlaneDistance(hull.planes[node.plane], floatPoint) < 0;

        child = node.children[bBack ? BSPBackChild : BSPFrontChild];
    }

    return false;
}
} // namespace GoldSrcAssetConverter
