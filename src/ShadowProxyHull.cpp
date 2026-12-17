#include "ShadowProxyHull.h"

#include "ShadowProxyGLTF.h"

#include <cmath>
#include <cstring>
#include <limits>

namespace GoldSrcAssetConverter
{
//The spatial data the converter writes (docs/GoldSrcBSPExtrasSchema.md, "spatialData"), and the lumps read from it.
constexpr char s_CollisionData[]      = "collision";
constexpr char s_VisibilityData[]     = "visibility";
constexpr char s_SpatialEncoding[]    = "goldsrc-bsp30";
constexpr int  s_SpatialFormatVersion = 1;
constexpr char s_PlanesLump[]         = "planes";
constexpr char s_NodesLump[]          = "nodes";
constexpr char s_LeavesLump[]         = "leaves";

//A lump's byte length is 32 bits, as the BSP's lump directory stores it.
constexpr double s_MaxLumpBytes = std::numeric_limits<std::uint32_t>::max();

//The report's names of the hull sources.
constexpr char s_HullSourceNone[]       = "none";
constexpr char s_HullSourceWorldModel[] = "worldModel";
constexpr char s_HullSourceBSP[]        = "bsp";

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
static bool ReadSpatialLump(const tinygltf::Model& world, const tinygltf::Value& lumps, const char* szLump, std::size_t recordBytes, BSPPointHullLump& lump)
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

    headNodes.assign(models.ArrayLen(), BSPUnknownHeadNode);

    std::vector<bool> read(models.ArrayLen(), false);

    for (std::size_t i = 0; i < models.ArrayLen(); ++i)
    {
        const auto& model = models.Get(static_cast<int>(i));
        const auto& index = GetExtrasMember(model, "index");
        const auto& roots = GetExtrasMember(model, "headNodes");
        const auto& root  = GetExtrasElement(roots, BSPPointHullIndex);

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

    BSPPointHullLump planes;
    BSPPointHullLump nodes;
    BSPPointHullLump leaves;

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

    DecodePointHullRecords(planes, nodes, leaves, hull);

    if (!ArePointHullRecordsValid(hull) || !KeepUsablePointHullRoots(hull))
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
    hull.source = ShadowProxyHullSource::None;

    if (ReadPointHullFromBSP(reader, hull))
        hull.source = ShadowProxyHullSource::BSP;
}
} // namespace GoldSrcAssetConverter
