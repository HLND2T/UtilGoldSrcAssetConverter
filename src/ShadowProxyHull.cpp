#include "ShadowProxyHull.h"

#include "BSPFileReader.h"
#include "ShadowProxyGLTF.h"

#include <cstring>
#include <limits>

namespace GoldSrcAssetConverter
{
//The fields of the BSP30 records read here: dplane_t's normal and dist, dnode_t's plane and children, dleaf_t's
//contents.
constexpr std::size_t s_PlaneDistOffset   = Vector3Components * sizeof(float);
constexpr std::size_t s_NodeChildOffset   = sizeof(std::int32_t);
constexpr std::size_t s_LeafContentOffset = 0;

//The lumps of the spatial data, and the hull whose tree they are.
constexpr char        s_PlanesLump[] = "planes";
constexpr char        s_NodesLump[]  = "nodes";
constexpr char        s_LeavesLump[] = "leaves";
constexpr std::size_t s_PointHull    = 0;

template <typename Value>
static Value ReadLittleEndian(const std::uint8_t* pBytes)
{
    Value value{};
    std::memcpy(&value, pBytes, sizeof(value));

    return value;
}

//Decodes the records of the three lumps into the hull's tables.
static void DecodeHullLumps(const std::uint8_t* pPlanes, std::size_t planeCount, const std::uint8_t* pNodes, std::size_t nodeCount, const std::uint8_t* pLeaves, std::size_t leafCount, ShadowProxyHull& hull)
{
    hull.planes.resize(planeCount);
    hull.nodes.resize(nodeCount);
    hull.leafContents.resize(leafCount);

    for (std::size_t i = 0; i < planeCount; ++i)
    {
        const auto* pPlane = pPlanes + i * BSPPlaneBytes;
        auto&       plane  = hull.planes[i];

        plane.normal = {ReadLittleEndian<float>(pPlane), ReadLittleEndian<float>(pPlane + sizeof(float)), ReadLittleEndian<float>(pPlane + 2 * sizeof(float))};
        plane.dist   = ReadLittleEndian<float>(pPlane + s_PlaneDistOffset);
    }

    for (std::size_t i = 0; i < nodeCount; ++i)
    {
        const auto* pNode = pNodes + i * BSPNodeBytes;
        auto&       node  = hull.nodes[i];

        node.plane    = static_cast<std::uint32_t>(ReadLittleEndian<std::int32_t>(pNode));
        node.children = {ReadLittleEndian<std::int16_t>(pNode + s_NodeChildOffset), ReadLittleEndian<std::int16_t>(pNode + s_NodeChildOffset + sizeof(std::int16_t))};
    }

    for (std::size_t i = 0; i < leafCount; ++i)
        hull.leafContents[i] = ReadLittleEndian<std::int32_t>(pLeaves + i * BSPLeafBytes + s_LeafContentOffset);
}

//Whether every index of the hull names a record it has: planes of nodes, children, and roots.
static bool IsHullConsistent(const ShadowProxyHull& hull)
{
    for (const auto& node : hull.nodes)
    {
        if (node.plane >= hull.planes.size())
            return false;

        for (const auto child : node.children)
        {
            const bool bChild = child >= 0 ? static_cast<std::size_t>(child) < hull.nodes.size() : static_cast<std::size_t>(-1 - child) < hull.leafContents.size();

            if (!bChild)
                return false;
        }
    }

    for (const auto headNode : hull.headNodes)
    {
        if (headNode >= 0 && static_cast<std::size_t>(headNode) >= hull.nodes.size())
            return false;
    }

    return true;
}

//The bytes of a lump of the spatial data: its buffer view, which holds whole records of recordBytes. An empty lump
//has no buffer view.
static bool ReadSpatialLump(const tinygltf::Model& world, const tinygltf::Value& lumps, const char* szLump, std::size_t recordBytes, const std::uint8_t*& pData, std::size_t& count)
{
    const auto& lump       = GetExtrasMember(lumps, szLump);
    const auto& byteLength = GetExtrasMember(lump, "byteLength");
    const auto& view       = GetExtrasMember(lump, "bufferView");

    if (!byteLength.IsNumber())
        return false;

    const auto length = byteLength.GetNumberAsDouble();

    if (!(length >= 0) || length > static_cast<double>(std::numeric_limits<std::uint32_t>::max()) || static_cast<std::size_t>(length) % recordBytes)
        return false;

    count = static_cast<std::size_t>(length) / recordBytes;
    pData = nullptr;

    if (!count)
        return true;

    if (!view.IsInt() || view.Get<int>() < 0 || static_cast<std::size_t>(view.Get<int>()) >= world.bufferViews.size())
        return false;

    const auto& bufferView = world.bufferViews[view.Get<int>()];
    const bool  bBuffer    = bufferView.buffer >= 0 && static_cast<std::size_t>(bufferView.buffer) < world.buffers.size();

    if (!bBuffer || bufferView.byteLength != count * recordBytes)
        return false;

    const auto& buffer = world.buffers[bufferView.buffer].data;

    if (bufferView.byteLength > buffer.size() || bufferView.byteOffset > buffer.size() - bufferView.byteLength)
        return false;

    pData = buffer.data() + bufferView.byteOffset;

    return true;
}

//The hull 0 roots of the collision data's models, by model index.
static bool ReadCollisionHeadNodes(const tinygltf::Value& models, std::vector<std::int32_t>& headNodes)
{
    if (!models.IsArray())
        return false;

    headNodes.assign(models.ArrayLen(), -1);

    for (std::size_t i = 0; i < models.ArrayLen(); ++i)
    {
        const auto& model = models.Get(static_cast<int>(i));
        const auto& index = GetExtrasMember(model, "index");
        const auto& roots = GetExtrasMember(model, "headNodes");

        if (!index.IsInt() || index.Get<int>() < 0 || static_cast<std::size_t>(index.Get<int>()) >= headNodes.size() || !roots.IsArray() || roots.ArrayLen() <= s_PointHull)
            return false;

        const auto& root = roots.Get(static_cast<int>(s_PointHull));

        if (!root.IsInt())
            return false;

        headNodes[index.Get<int>()] = root.Get<int>();
    }

    return true;
}

bool ReadShadowProxyHull(const tinygltf::Model& world, ShadowProxyHull& hull, std::string& error)
{
    hull = {};

    const auto& spatial    = GetExtrasMember(GetExtrasMember(world.asset.extras, "goldsrc"), "spatialData");
    const auto& collision  = GetExtrasMember(spatial, "collision");
    const auto& visibility = GetExtrasMember(spatial, "visibility");
    const bool  bCollision = collision.IsObject();

    if (!bCollision && !visibility.IsObject())
        return true;

    const auto& data  = bCollision ? collision : visibility;
    const auto& lumps = GetExtrasMember(data, "lumps");

    const std::uint8_t* pPlanes{};
    const std::uint8_t* pNodes{};
    const std::uint8_t* pLeaves{};
    std::size_t         planeCount{};
    std::size_t         nodeCount{};
    std::size_t         leafCount{};

    const bool bLumps = ReadSpatialLump(world, lumps, s_PlanesLump, BSPPlaneBytes, pPlanes, planeCount) && ReadSpatialLump(world, lumps, s_NodesLump, BSPNodeBytes, pNodes, nodeCount) &&
        ReadSpatialLump(world, lumps, s_LeavesLump, BSPLeafBytes, pLeaves, leafCount);

    std::vector<std::int32_t> headNodes;
    const auto&               rootNode = GetExtrasMember(visibility, "rootNode");
    const bool                bRoots   = bCollision ? ReadCollisionHeadNodes(GetExtrasMember(collision, "models"), headNodes) : rootNode.IsInt();

    if (!bLumps || !bRoots)
    {
        error = "the world model's spatial data has lumps or hull roots that cannot be read";
        return false;
    }

    if (!bCollision)
        headNodes = {rootNode.Get<int>()};

    DecodeHullLumps(pPlanes, planeCount, pNodes, nodeCount, pLeaves, leafCount, hull);
    hull.headNodes = std::move(headNodes);

    if (!IsHullConsistent(hull))
    {
        hull  = {};
        error = "the world model's spatial data names planes, nodes or leaves it does not have";
        return false;
    }

    hull.source = ShadowProxyHullSource::WorldModel;

    return true;
}

void ReadShadowProxyHull(const CBSPFileReader& reader, ShadowProxyHull& hull)
{
    hull = {};

    const auto planeCount = reader.GetRecordCount(GoldSrcRender::BSPPlaneLump, BSPPlaneBytes);
    const auto nodeCount  = reader.GetRecordCount(GoldSrcRender::BSPNodeLump, BSPNodeBytes);
    const auto leafCount  = reader.GetRecordCount(GoldSrcRender::BSPLeafLump, BSPLeafBytes);
    const auto modelCount = reader.GetRecordCount(GoldSrcRender::BSPModelLump, GoldSrcRender::BSPModelBytes);

    DecodeHullLumps(reader.GetLumpData(GoldSrcRender::BSPPlaneLump), planeCount, reader.GetLumpData(GoldSrcRender::BSPNodeLump), nodeCount, reader.GetLumpData(GoldSrcRender::BSPLeafLump), leafCount, hull);

    for (std::uint32_t model = 0; model < modelCount; ++model)
        hull.headNodes.push_back(reader.ReadModel(model).headNodes[s_PointHull]);

    //ValidateBSPAsset checks the world's tree; a submodel's root it does not use is checked here.
    for (auto& headNode : hull.headNodes)
    {
        if (headNode >= 0 && static_cast<std::size_t>(headNode) >= hull.nodes.size())
            headNode = -1;
    }

    hull.source = IsHullConsistent(hull) ? ShadowProxyHullSource::BSP : ShadowProxyHullSource::None;
}

bool GetShadowProxyHullContents(const ShadowProxyHull& hull, std::uint32_t model, const Vector3d& point, std::int32_t& contents)
{
    if (model >= hull.headNodes.size() || hull.headNodes[model] < 0)
        return false;

    auto child = hull.headNodes[model];

    //A tree visits each node once on the way down; more steps mean a cycle.
    for (std::size_t step = 0; step <= hull.nodes.size(); ++step)
    {
        if (child < 0)
        {
            contents = hull.leafContents[static_cast<std::size_t>(-1 - child)];
            return true;
        }

        const auto& node  = hull.nodes[static_cast<std::size_t>(child)];
        const auto& plane = hull.planes[node.plane];

        child = node.children[Dot(point, plane.normal) - plane.dist < 0 ? 1 : 0];
    }

    return false;
}
} // namespace GoldSrcAssetConverter
