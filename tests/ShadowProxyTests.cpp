//Tests of the shadow proxy generator (docs/ShadowProxy.md) on small world models written as .gltf here, in the shape the
//converter gives them: the caster selection, the thickening, the report and casterDigest. The proxies are read back with
//the independent reader of GLBTestReader.h.
#include "GLBTestReader.h"

#include "BSPConverterInternal.h"
#include "BSPFileReader.h"
#include "ConversionCommon.h"
#include "GoldSrcAssetConverterCore.h"
#include "ShadowProxy.h"
#include "ShadowProxyHull.h"
#include "ShadowProxyGLTF.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <string>
#include <tuple>
#include <vector>

using namespace GoldSrcAssetConverter;
using namespace GoldSrcConverterTest;

constexpr int           s_ModeTriangles   = 4;
constexpr int           s_ModeLines       = 1;
constexpr int           s_ArrayBuffer     = 34962;
constexpr int           s_ElementBuffer   = 34963;
constexpr int           s_NoBufferTarget  = -1;
constexpr std::size_t   s_Corners         = 3;
constexpr std::size_t   s_TexcoordSize    = 2;
constexpr std::uint32_t s_BufferAlignment = 4;

//The node of the scene's root and of the world's surface mesh in every test world.
constexpr int s_RootNode  = 0;
constexpr int s_WorldNode = 1;

//The converter's root rotation, -90 degrees about x, which the proxy's root copies.
constexpr double s_HalfSqrt2       = 0.70710678118654752;
constexpr double s_UnitScale       = 0.0254;
constexpr double s_Thickness       = 8;
constexpr double s_ChunkSize       = 1024;
constexpr double s_QuadSize        = 64;
constexpr double s_StopperDistance = 4;
constexpr double s_SlabDepth       = 2;
constexpr double s_ThinDepth       = 1.0 / 16;
constexpr double s_DoorOffset      = 512;
constexpr double s_PropOffset      = 256;
constexpr double s_FarAway         = 2048;
constexpr double s_MinThickness    = 1.0 / 8;

constexpr std::size_t s_SHA256HexLength = 64;

//The grate's material: its cutoff, which the proxy copies, and a color, which it does not.
constexpr double s_GrateAlphaCutoff = 0.25;
const json       s_GrateBaseColor   = json::array({1, 0, 0, 1});

//The normal of a face looking down.
const json s_DownNormal = json::array({0.0, 0.0, -1.0});

//An index no test world has a mesh or a material at.
constexpr int s_MissingIndex = 99;

//Deeper than the deepest scene a world model may have, and a scale that takes a quad beyond the float range.
constexpr int    s_TooDeepScene     = 300;
constexpr double s_BeyondFloatScale = 1e39;

//Where the world models are written with their digests, for tests/shadow_proxy_digest.py.
constexpr char s_DigestDirectory[] = "shadow_digest/";

//The test hull (MakeTestHull): solid below z = 0 before the wall x = s_HullWallX, and beyond it only down to the ledge
//z = s_HullLedgeZ; the door's tree is solid above z = 0 instead.
constexpr float         s_HullWallX       = 128;
constexpr float         s_HullLedgeZ      = -6;
constexpr std::int32_t  s_HullPlaneZ      = 2;
constexpr std::int32_t  s_HullPlaneAnyX   = 3;
constexpr std::int32_t  s_EmptyContents   = -1;
constexpr std::int32_t  s_SolidLeaf       = 0;
constexpr std::int32_t  s_EmptyLeaf       = 1;
constexpr std::uint32_t s_FloorPlane      = 0;
constexpr std::uint32_t s_WallPlane       = 1;
constexpr std::uint32_t s_LedgePlane      = 2;
constexpr std::int32_t  s_FloorNode       = 0;
constexpr std::int32_t  s_WallNode        = 1;
constexpr std::int32_t  s_LedgeNode       = 2;
constexpr std::int32_t  s_CeilingNode     = 3;
constexpr std::size_t   s_HullWorldModels = 3;

//A node's children after its plane, as BSP30 stores them; GoldSrc stores four hulls per model.
constexpr std::size_t s_NodeChildrenOffset = sizeof(std::int32_t);

//The generator's sample depths (s_HullSampleDepths in ShadowProxyGenerator.cpp), as fractions of the thickness.
constexpr double s_HullSampleMiddle = 0.5;
constexpr double s_HullSampleBack   = 0.875;

//Below the float spacing at the ledge: a point this far behind it is on it in float, where GoldSrc classifies.
constexpr double s_BelowFloatSpacing = 1e-7;

//What the report names the hull sources, and the spatial data of the world model.
constexpr char s_HullSourceBSP[]      = "bsp";
constexpr char s_HullSourceWorld[]    = "worldModel";
constexpr char s_HullSourceNone[]     = "none";
constexpr char s_CollisionData[]      = "collision";
constexpr char s_VisibilityData[]     = "visibility";
constexpr char s_SpatialEncoding[]    = "goldsrc-bsp30";
constexpr int  s_SpatialFormatVersion = 1;

//The faces of the hull test world's map (MakeHullWorld).
constexpr std::uint32_t s_InsideFace     = 0;
constexpr std::uint32_t s_BeyondWallFace = 1;
constexpr std::uint32_t s_FacingDownFace = 2;
constexpr std::uint32_t s_AcrossWallFace = 3;

//The thickened solids of the hull test world: its map's four floors, three of them outside the hull's solid space, and
//the static prop's and the door's floors.
constexpr std::uint64_t s_HullMapSolids      = 4;
constexpr std::uint64_t s_HullModelSolids    = 2;
constexpr std::uint64_t s_HullNonSolidSolids = 3;
constexpr std::uint64_t s_HullWorldSolids    = s_HullMapSolids + s_HullModelSolids;

//The relative error SignedVolume's sum of products may have.
constexpr double s_VolumeTolerance = 1e-9;

//A thickened quad: two triangles in front, two behind and two on each of its four sides.
constexpr std::size_t s_BoxTriangles  = 12;
constexpr std::size_t s_QuadTriangles = 2;

//A face record's columns as an asset names them, in an order other than the converter's.
const json s_FaceRecordFields = json::array({"texinfo", "face", "firstIndex", "indexCount"});

constexpr ShadowProxyParameters s_DefaultParameters{s_Thickness, s_ChunkSize};

constexpr char s_RootName[]          = "BSP_Root";
constexpr char s_StaticName[]        = "ShadowProxy_Static";
constexpr char s_BrushGroupName[]    = "ShadowProxy_Model_";
constexpr char s_MaskAlphaMode[]     = "MASK";
constexpr char s_BlendAlphaMode[]    = "BLEND";
constexpr char s_GrateName[]         = "{grate";
constexpr char s_FloorName[]         = "floor";
constexpr char s_PropName[]          = "func_wall_prop";
constexpr char s_DataURIPrefix[]     = "data:application/octet-stream;base64,";
constexpr char s_Base64Alphabet[]    = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
constexpr char s_DefaultGeometry[]   = "surface";
constexpr char s_PositionAttribute[] = "POSITION";
constexpr char s_TexcoordAttribute[] = "TEXCOORD_0";

/*
====================
Test worlds

A world model as the converter writes it: BSP_Root with the converter's rotation, the world node with model 0's surface
mesh, the models table and the face record columns. Each primitive's faces are face records over its own indices.
====================
*/
struct TestPrimitive
{
    std::vector<Vec3>                         positions;
    std::vector<std::uint32_t>                indices;
    std::vector<std::array<float, 2>>         texcoords;
    std::vector<std::array<std::uint32_t, 2>> faces;
    int                                       material{-1};
    int                                       mode{s_ModeTriangles};
};

//Adds the quad a, b, c, d, wound counterclockwise as seen from its front, as BSP face face.
static void AddQuad(TestPrimitive& primitive, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, std::uint32_t face)
{
    const auto first      = static_cast<std::uint32_t>(primitive.positions.size());
    const auto firstIndex = static_cast<std::uint32_t>(primitive.indices.size());

    primitive.positions.insert(primitive.positions.end(), {a, b, c, d});
    primitive.indices.insert(primitive.indices.end(), {first, first + 1, first + 2, first, first + 2, first + 3});
    primitive.faces.push_back({face, firstIndex});
}

//A square of side size in the plane z, its corner at x, y, facing up (+z) or down.
static void AddFloor(TestPrimitive& primitive, double x, double y, double z, double size, std::uint32_t face, bool bUp = true)
{
    const Vec3 a{x, y, z};
    const Vec3 b{x + size, y, z};
    const Vec3 c{x + size, y + size, z};
    const Vec3 d{x, y + size, z};

    if (bUp)
        AddQuad(primitive, a, b, c, d, face);
    else
        AddQuad(primitive, a, d, c, b, face);
}

static TestPrimitive MakeFloor(double x, double y, double z, double size, std::uint32_t face, int material = -1)
{
    TestPrimitive primitive;
    primitive.material = material;
    AddFloor(primitive, x, y, z, size, face);

    return primitive;
}

static std::string EncodeBase64(const std::vector<std::uint8_t>& bytes)
{
    constexpr std::size_t   s_GroupBytes = 3;
    constexpr std::uint32_t s_SextetBits = 6;
    constexpr std::uint32_t s_SextetMask = 0x3F;
    constexpr std::uint32_t s_ByteBits   = 8;

    std::string text;

    for (std::size_t i = 0; i < bytes.size(); i += s_GroupBytes)
    {
        const auto    count = std::min(s_GroupBytes, bytes.size() - i);
        std::uint32_t group{};

        for (std::size_t byte = 0; byte < s_GroupBytes; ++byte)
            group = (group << s_ByteBits) | (byte < count ? bytes[i + byte] : 0u);

        for (std::size_t sextet = 0; sextet <= s_GroupBytes; ++sextet)
        {
            const auto shift = (s_GroupBytes - sextet) * s_SextetBits;
            text += sextet <= count ? s_Base64Alphabet[(group >> shift) & s_SextetMask] : '=';
        }
    }

    return text;
}

class CTestWorld
{
public:
    CTestWorld()
    {
        m_Gltf["asset"]     = {{"version", "2.0"}, {"extras", {{"goldsrc", {{"faceRecordFields", s_FaceRecordFields}, {"models", json::array()}}}}}};
        m_Gltf["scene"]     = 0;
        m_Gltf["scenes"]    = json::array({json{{"nodes", json::array({s_RootNode})}}});
        m_Gltf["nodes"]     = json::array();
        m_Gltf["meshes"]    = json::array();
        m_Gltf["materials"] = json::array();

        AddNode({{"name", s_RootName}, {"rotation", {-s_HalfSqrt2, 0, 0, s_HalfSqrt2}}, {"scale", {s_UnitScale, s_UnitScale, s_UnitScale}}}, -1);
        AddNode({{"name", "worldspawn"}, {"extras", {{"goldsrc", {{"bspModelIndex", 0}}}}}});
        SetModelCount(1);
    }

    json& Gltf()
    {
        return m_Gltf;
    }

    void SetModelCount(std::size_t count)
    {
        auto& models = Goldsrc()["models"];

        while (models.size() < count)
            models.push_back({{"meshes", {{"surface", nullptr}, {"sky", nullptr}, {"water", nullptr}}}});
    }

    void SetModelMesh(std::size_t model, const char* szKind, int mesh)
    {
        SetModelCount(model + 1);
        Goldsrc()["models"][model]["meshes"][szKind] = mesh;
    }

    int AddMaterial(const std::string& name, const json& properties = json::object())
    {
        auto material    = properties;
        material["name"] = name;
        m_Gltf["materials"].push_back(std::move(material));

        return static_cast<int>(m_Gltf["materials"].size()) - 1;
    }

    int AddMesh(const std::string& name, const std::vector<TestPrimitive>& primitives, bool bFaceRecords = true)
    {
        json mesh = {{"name", name}, {"primitives", json::array()}};

        for (const auto& primitive : primitives)
        {
            json gltfPrimitive = {{"mode", primitive.mode}, {"attributes", {{"POSITION", AddPositions(primitive.positions)}}}, {"indices", AddIndices(primitive.indices)}};

            if (primitive.material >= 0)
                gltfPrimitive["material"] = primitive.material;

            if (!primitive.texcoords.empty())
                gltfPrimitive["attributes"]["TEXCOORD_0"] = AddTexcoords(primitive.texcoords);

            if (bFaceRecords)
                gltfPrimitive["extras"]["goldsrc"]["faces"] = MakeFaceRecords(primitive);

            mesh["primitives"].push_back(std::move(gltfPrimitive));
        }

        m_Gltf["meshes"].push_back(std::move(mesh));

        return static_cast<int>(m_Gltf["meshes"].size()) - 1;
    }

    //The world's surface mesh, on the world node.
    int AddWorldMesh(const std::vector<TestPrimitive>& primitives, bool bFaceRecords = true)
    {
        const auto mesh = AddMesh("world_surface", primitives, bFaceRecords);
        SetModelMesh(0, s_DefaultGeometry, mesh);
        m_Gltf["nodes"][s_WorldNode]["mesh"] = mesh;

        return mesh;
    }

    int AddNode(json node, int parent = s_RootNode)
    {
        const auto index = static_cast<int>(m_Gltf["nodes"].size());
        m_Gltf["nodes"].push_back(std::move(node));

        if (parent >= 0)
            m_Gltf["nodes"][parent]["children"].push_back(index);

        return index;
    }

    //An entity node of brush model model, with renderFlags flags, at offset along x, holding mesh in a child node.
    int AddBrushEntity(const std::string& name, std::uint32_t model, std::uint32_t flags, double offset, int mesh)
    {
        const auto entity = AddNode({{"name", name}, {"translation", {offset, 0, 0}}, {"extras", {{"goldsrc", {{"bspModelIndex", model}, {"renderFlags", flags}}}}}});
        AddNode({{"name", name + "_surface"}, {"mesh", mesh}}, entity);

        return entity;
    }

    //A buffer view of raw bytes, as the spatial data's lumps are stored.
    int AddRawView(const std::vector<std::uint8_t>& bytes)
    {
        return AddBufferView(bytes.data(), bytes.size(), s_NoBufferTarget);
    }

    std::vector<std::uint8_t> Write() const
    {
        auto gltf       = m_Gltf;
        gltf["buffers"] = json::array({json{{"byteLength", m_Buffer.size()}, {"uri", s_DataURIPrefix + EncodeBase64(m_Buffer)}}});

        const auto text = gltf.dump();

        return {text.begin(), text.end()};
    }

    //The document with its buffer in another file, whose uri is uri; buffer receives the file.
    std::vector<std::uint8_t> WriteWithExternalBuffer(const std::string& uri, std::vector<std::uint8_t>& buffer) const
    {
        auto gltf       = m_Gltf;
        gltf["buffers"] = json::array({json{{"byteLength", m_Buffer.size()}, {"uri", uri}}});
        buffer          = m_Buffer;

        const auto text = gltf.dump();

        return {text.begin(), text.end()};
    }

private:
    json& Goldsrc()
    {
        return m_Gltf["asset"]["extras"]["goldsrc"];
    }

    //Appends bytes to the buffer, aligned, in a buffer view of target (s_NoBufferTarget for none).
    int AddBufferView(const void* pData, std::size_t bytes, int target)
    {
        while (m_Buffer.size() % s_BufferAlignment)
            m_Buffer.push_back(0);

        const auto offset = m_Buffer.size();
        m_Buffer.resize(offset + bytes);
        std::memcpy(m_Buffer.data() + offset, pData, bytes);

        json view = {{"buffer", 0}, {"byteOffset", offset}, {"byteLength", bytes}};

        if (target != s_NoBufferTarget)
            view["target"] = target;

        m_Gltf["bufferViews"].push_back(std::move(view));

        return static_cast<int>(m_Gltf["bufferViews"].size()) - 1;
    }

    template <typename T>
    int AddAccessor(const std::vector<T>& values, std::size_t components, int componentType, const char* szType, int target)
    {
        const auto view = AddBufferView(values.data(), values.size() * sizeof(T), target);
        m_Gltf["accessors"].push_back({{"bufferView", view}, {"componentType", componentType}, {"count", values.size() / components}, {"type", szType}});

        return static_cast<int>(m_Gltf["accessors"].size()) - 1;
    }

    int AddPositions(const std::vector<Vec3>& positions)
    {
        std::vector<float> values;

        for (const auto& position : positions)
            values.insert(values.end(), {static_cast<float>(position.x), static_cast<float>(position.y), static_cast<float>(position.z)});

        return AddAccessor(values, s_Corners, GLTFComponentFloat, "VEC3", s_ArrayBuffer);
    }

    int AddTexcoords(const std::vector<std::array<float, 2>>& texcoords)
    {
        std::vector<float> values;

        for (const auto& texcoord : texcoords)
            values.insert(values.end(), texcoord.begin(), texcoord.end());

        return AddAccessor(values, s_TexcoordSize, GLTFComponentFloat, "VEC2", s_ArrayBuffer);
    }

    int AddIndices(const std::vector<std::uint32_t>& indices)
    {
        return AddAccessor(indices, 1, GLTFComponentUnsignedInt, "SCALAR", s_ElementBuffer);
    }

    //A record per face, in the columns of s_FaceRecordFields: each face runs to the next one's first index.
    static json MakeFaceRecords(const TestPrimitive& primitive)
    {
        json records = json::array();

        for (std::size_t i = 0; i < primitive.faces.size(); ++i)
        {
            const auto [face, first] = primitive.faces[i];
            const auto end           = i + 1 < primitive.faces.size() ? primitive.faces[i + 1][1] : static_cast<std::uint32_t>(primitive.indices.size());

            records.push_back(json::array({0, face, first, end - first}));
        }

        return records;
    }

    json                      m_Gltf;
    std::vector<std::uint8_t> m_Buffer;
};

/*
====================
Generation and reading back
====================
*/
static tinygltf::Model LoadWorld(const CTestWorld& world)
{
    tinygltf::Model model;
    std::string     error;
    Require(LoadShadowProxyWorldModel(world.Write(), model, error), "the test world loads");

    return model;
}

static bool TryGenerate(const CTestWorld& world, const ShadowProxyParameters& parameters, ShadowProxyBuild& build, std::string& error, const ShadowProxyHull* pHull = nullptr)
{
    return BuildShadowProxy(LoadWorld(world), parameters, pHull, build, error);
}

struct Proxy
{
    Document proxy;
    json     report;
};

static Proxy Generate(const CTestWorld& world, const ShadowProxyParameters& parameters = s_DefaultParameters, const ShadowProxyHull* pHull = nullptr)
{
    ShadowProxyBuild build;
    std::string      error;

    if (!TryGenerate(world, parameters, build, error, pHull))
        std::cerr << error << '\n';

    Require(error.empty(), "the proxy is generated");

    return {ParseGLB(build.proxy), json::parse(build.report)};
}

static std::string CasterDigest(const CTestWorld& world)
{
    ShadowCasterSet casters;
    std::string     error;
    Require(ReadShadowCasters(LoadWorld(world), casters, error), "the casters are read");

    return casters.casterDigest;
}

using Triangle = std::array<Vec3, s_Corners>;

//The triangles of a proxy node's mesh: its opaque primitives, or its masked ones.
static std::vector<Triangle> NodeTriangles(const Document& document, const std::string& name, bool bMasked = false)
{
    const auto node = FindNode(document, name);
    Require(node >= 0, "the proxy has the node");

    std::vector<Triangle> triangles;

    for (const auto& primitive : document.gltf["meshes"][document.gltf["nodes"][node]["mesh"].get<int>()]["primitives"])
    {
        if (primitive.contains("material") != bMasked)
            continue;

        const auto positions = ReadFloats(document, primitive["attributes"]["POSITION"].get<int>(), s_Corners);
        const auto indices   = ReadIndices(document, primitive["indices"].get<int>());

        for (std::size_t i = 0; i + s_Corners <= indices.size(); i += s_Corners)
        {
            Triangle triangle;

            for (std::size_t corner = 0; corner < s_Corners; ++corner)
            {
                const auto* pPosition = &positions[indices[i + corner] * s_Corners];
                triangle[corner]      = {pPosition[0], pPosition[1], pPosition[2]};
            }

            triangles.push_back(triangle);
        }
    }

    return triangles;
}

//Whether every directed edge has its reverse as often as itself: a closed surface wound consistently.
static bool IsClosed(const std::vector<Triangle>& triangles)
{
    using Corner = std::tuple<double, double, double>;
    using Edge   = std::pair<Corner, Corner>;

    std::map<Edge, int> edges;

    for (const auto& triangle : triangles)
    {
        for (std::size_t corner = 0; corner < s_Corners; ++corner)
        {
            const auto& a = triangle[corner];
            const auto& b = triangle[(corner + 1) % s_Corners];
            ++edges[{Corner{a.x, a.y, a.z}, Corner{b.x, b.y, b.z}}];
        }
    }

    return !edges.empty() && std::all_of(edges.begin(), edges.end(), [&edges](const std::pair<const Edge, int>& edge) {
        const auto reverse = edges.find({edge.first.second, edge.first.first});
        return reverse != edges.end() && reverse->second == edge.second;
    });
}

//The volume a closed surface encloses, positive when its faces face out.
static double SignedVolume(const std::vector<Triangle>& triangles)
{
    constexpr double s_TetrahedronVolume = 1.0 / 6;

    double volume{};

    for (const auto& [a, b, c] : triangles)
        volume += (a.x * (b.y * c.z - b.z * c.y) + a.y * (b.z * c.x - b.x * c.z) + a.z * (b.x * c.y - b.y * c.x)) * s_TetrahedronVolume;

    return volume;
}

static bool IsVolume(const std::vector<Triangle>& triangles, double expected)
{
    return std::abs(SignedVolume(triangles) - expected) <= expected * s_VolumeTolerance;
}

struct Bounds
{
    Vec3 min{std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
    Vec3 max{std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest()};
};

static Bounds GetBounds(const std::vector<Triangle>& triangles)
{
    Bounds bounds;

    for (const auto& triangle : triangles)
    {
        for (const auto& corner : triangle)
        {
            bounds.min = {std::min(bounds.min.x, corner.x), std::min(bounds.min.y, corner.y), std::min(bounds.min.z, corner.z)};
            bounds.max = {std::max(bounds.max.x, corner.x), std::max(bounds.max.y, corner.y), std::max(bounds.max.z, corner.z)};
        }
    }

    return bounds;
}

static bool SameVec3(const Vec3& a, const Vec3& b)
{
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

//The triangles of every chunk of the static set.
static std::vector<Triangle> StaticTriangles(const Document& document, bool bMasked = false)
{
    std::vector<Triangle> triangles;

    for (const auto& child : document.gltf["nodes"][FindNode(document, s_StaticName)].value("children", json::array()))
    {
        const auto chunk = NodeTriangles(document, document.gltf["nodes"][child.get<int>()]["name"].get<std::string>(), bMasked);
        triangles.insert(triangles.end(), chunk.begin(), chunk.end());
    }

    return triangles;
}

static std::string ChunkName(int x, int y, int z)
{
    return std::string(s_StaticName) + "_" + std::to_string(x) + "_" + std::to_string(y) + "_" + std::to_string(z);
}

static std::uint64_t Statistic(const Proxy& proxy, const char* szName)
{
    return proxy.report["statistics"][szName].get<std::uint64_t>();
}

/*
====================
Tests
====================
*/

//A one-sided floor with nothing behind it becomes a closed box the thickness deep, behind its face; the proxy's root
//copies the world root's transform.
static void TestSingleSidedFloor()
{
    CTestWorld world;
    world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)});

    const auto proxy     = Generate(world);
    const auto triangles = NodeTriangles(proxy.proxy, ChunkName(0, 0, 0));
    const auto bounds    = GetBounds(triangles);

    Require(triangles.size() == s_BoxTriangles && IsClosed(triangles), "a thickened quad is a closed box");
    Require(IsVolume(triangles, s_QuadSize * s_QuadSize * s_Thickness), "the box faces out and is the thickness deep");
    Require(SameVec3(bounds.min, {0, 0, -s_Thickness}) && SameVec3(bounds.max, {s_QuadSize, s_QuadSize, 0}), "the box lies behind the face");

    const auto& root = proxy.proxy.gltf["nodes"][FindNode(proxy.proxy, s_RootName)];
    Require(root["rotation"] == world.Gltf()["nodes"][s_RootNode]["rotation"] && root["scale"] == world.Gltf()["nodes"][s_RootNode]["scale"], "the proxy's root copies the world root's transform");
    Require(Statistic(proxy, "thickenedPolygons") == 1 && Statistic(proxy, "staticChunks") == 1 && Statistic(proxy, "brushModelGroups") == 0, "the report counts one thickened polygon");
    Require(proxy.report["flippedNormals"].empty() && proxy.report["thinFaces"].empty() && proxy.report["maskAdjacentFaces"].empty(), "nothing is reported");
}

//Solid behind a face less deep than the thickness limits it; below 1/8 unit the face is kept as it is and reported.
static void TestThinSolid()
{
    for (const auto depth : {s_SlabDepth, s_ThinDepth})
    {
        TestPrimitive slab;
        AddFloor(slab, 0, 0, 0, s_QuadSize, 0);
        AddFloor(slab, 0, 0, -depth, s_QuadSize, 1, false);

        CTestWorld world;
        world.AddWorldMesh({slab});

        const auto proxy     = Generate(world);
        const auto triangles = StaticTriangles(proxy.proxy);

        if (depth < s_MinThickness)
        {
            Require(triangles.size() == 2 * s_QuadTriangles && Statistic(proxy, "thinPolygons") == 2 && Statistic(proxy, "thickenedPolygons") == 0, "faces with less solid than 1/8 unit behind them are kept");
            Require(proxy.report["thinFaces"].size() == 2 && proxy.report["thinFaces"][0]["thickness"].get<double>() == s_ThinDepth, "thin faces are reported with the solid behind them");
        }
        else
        {
            Require(IsClosed(triangles) && IsVolume(triangles, 2 * s_QuadSize * s_QuadSize * s_SlabDepth), "each face is thickened only through the slab");
            Require(GetBounds(triangles).min.z == -s_SlabDepth && GetBounds(triangles).max.z == 0, "the slab bounds both solids");
        }
    }
}

//Coplanar faces sharing edges make one solid with walls only around its outline, and a hole in them stays open.
static void TestCoplanarMerge()
{
    constexpr int s_GridCells = 3;
    constexpr int s_HoleCell  = 1;

    TestPrimitive frame;
    std::uint32_t face{};

    for (int x = 0; x < s_GridCells; ++x)
    {
        for (int y = 0; y < s_GridCells; ++y)
        {
            if (x != s_HoleCell || y != s_HoleCell)
                AddFloor(frame, x * s_QuadSize, y * s_QuadSize, 0, s_QuadSize, face++);
        }
    }

    CTestWorld world;
    world.AddWorldMesh({frame});

    const auto proxy     = Generate(world);
    const auto triangles = NodeTriangles(proxy.proxy, ChunkName(0, 0, 0));

    //The cells front and back, and walls on the twelve outer and four inner edges.
    constexpr std::size_t s_OutlineEdges = 16;
    const std::size_t     frameTriangles = (2 * face + s_OutlineEdges) * s_QuadTriangles;
    Require(triangles.size() == frameTriangles && IsClosed(triangles), "coplanar faces make one closed solid without inner walls");
    Require(IsVolume(triangles, face * s_QuadSize * s_QuadSize * s_Thickness), "the solid is the frame, the thickness deep");

    for (const auto& [a, b, c] : triangles)
    {
        const Vec3 center{(a.x + b.x + c.x) / 3, (a.y + b.y + c.y) / 3, (a.z + b.z + c.z) / 3};
        const bool bInHole = center.x > s_QuadSize && center.x < 2 * s_QuadSize && center.y > s_QuadSize && center.y < 2 * s_QuadSize;
        Require(!bInHole, "the hole stays open");
    }

    //Without face records each triangle is a polygon, and the two of a quad still make one box.
    CTestWorld recordless;
    recordless.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)}, false);
    recordless.Gltf()["asset"]["extras"]["goldsrc"].erase("faceRecordFields");

    const auto single = Generate(recordless);
    const auto box    = NodeTriangles(single.proxy, ChunkName(0, 0, 0));
    Require(box.size() == s_BoxTriangles && IsClosed(box) && Statistic(single, "polygons") == s_QuadTriangles, "triangles without face records join into one box");
}

//An opaque face sharing an edge with a masked one is kept as it is, so that the two meet; the masked caster is copied
//with its texture coordinates and a material named as the world's.
static void TestMaskAdjacency()
{
    CTestWorld world;
    const auto grate = world.AddMaterial(s_GrateName, {{"alphaMode", s_MaskAlphaMode}, {"alphaCutoff", s_GrateAlphaCutoff}, {"pbrMetallicRoughness", {{"baseColorFactor", s_GrateBaseColor}}}});

    auto masked      = MakeFloor(s_QuadSize, 0, 0, s_QuadSize, 1, grate);
    masked.texcoords = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};

    world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0), masked});

    const auto  proxy     = Generate(world);
    const auto  name      = ChunkName(0, 0, 0);
    const auto& materials = proxy.proxy.gltf["materials"];
    Require(NodeTriangles(proxy.proxy, name).size() == s_QuadTriangles && NodeTriangles(proxy.proxy, name, true).size() == s_QuadTriangles, "the opaque face is kept beside the masked one");
    Require(materials.size() == 1 && materials[0]["name"] == s_GrateName && materials[0]["alphaMode"] == s_MaskAlphaMode && materials[0]["alphaCutoff"] == s_GrateAlphaCutoff, "the masked material is named as the world's");

    const auto& entries = proxy.report["maskAdjacentFaces"];
    Require(entries.size() == 1 && entries[0]["face"] == 0 && entries[0]["group"] == 0 && !entries[0].contains("material"), "the kept face is reported");

    //The texture coordinates of the masked caster are its own.
    for (const auto& primitive : proxy.proxy.gltf["meshes"][0]["primitives"])
    {
        if (primitive.contains("material"))
            Require(ReadFloats(proxy.proxy, primitive["attributes"]["TEXCOORD_0"].get<int>(), s_TexcoordSize) == std::vector<float>{0, 0, 1, 0, 1, 1, 0, 1}, "the masked caster keeps its texture coordinates");
    }

    //The renderer finds the world material by name: a name two materials have is an error.
    world.AddMaterial(s_GrateName);

    ShadowProxyBuild build;
    std::string      error;
    Require(!TryGenerate(world, s_DefaultParameters, build, error) && error.find(s_GrateName) != std::string::npos, "a masked material name two materials share is rejected");
}

//Package-owned entities join the static set where they stand; runtime brush models get groups in their own coordinates.
static void TestGroups()
{
    for (const bool bUniqueName : {true, false})
    {
        CTestWorld world;
        world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)});

        const auto prop = world.AddMesh("model_1", {MakeFloor(0, 0, 0, s_QuadSize, 0)});
        const auto door = world.AddMesh("model_2", {MakeFloor(0, 0, 0, s_QuadSize, 0)});
        world.SetModelMesh(1, s_DefaultGeometry, prop);
        world.SetModelMesh(2, s_DefaultGeometry, door);
        world.AddBrushEntity(s_PropName, 1, BSPRenderFlagStaticProp, s_PropOffset, prop);
        world.AddBrushEntity(bUniqueName ? "func_door" : s_PropName, 2, 0, s_DoorOffset, door);

        const auto proxy        = Generate(world);
        const auto staticBounds = GetBounds(NodeTriangles(proxy.proxy, ChunkName(0, 0, 0)));
        const auto doorBounds   = GetBounds(NodeTriangles(proxy.proxy, s_BrushGroupName + std::to_string(2)));
        Require(doorBounds.min.x == 0 && doorBounds.max.x == s_QuadSize, "a runtime brush model's group is in its own coordinates");

        if (bUniqueName)
        {
            Require(staticBounds.max.x == s_PropOffset + s_QuadSize && FindNode(proxy.proxy, s_BrushGroupName + std::to_string(1)) < 0, "a package-owned entity joins the static set where it stands");
            Require(Statistic(proxy, "brushModelGroups") == 1, "only the runtime brush model has a group");
        }
        else
        {
            Require(staticBounds.max.x == s_QuadSize && FindNode(proxy.proxy, s_BrushGroupName + std::to_string(1)) >= 0, "a static prop whose name another node has stays runtime-owned");
            Require(Statistic(proxy, "brushModelGroups") == 2, "both brush models have groups");
        }
    }
}

//Sky and water bound the solid but cast nothing; triggers, BLEND, materials that shadow no light (a brush holding a
//point light, #2495) and primitives other than triangles are left out.
static void TestExclusions()
{
    CTestWorld world;
    const auto sky     = world.AddMaterial("sky", {{"extras", {{"goldsrc", {{"surfaceType", "sky"}}}}}});
    const auto trigger = world.AddMaterial("trigger_unlit", {{"extras", {{"goldsrc", {{"originalTextureName", "AAATRIGGER"}}}}}});
    const auto glass   = world.AddMaterial("glass", {{"alphaMode", s_BlendAlphaMode}});
    const auto lamp    = world.AddMaterial("lamp", {{"extras", {{"goldsrc", {{"occludesLights", false}}}}}});

    auto lines = MakeFloor(0, 0, 0, s_QuadSize, 3);
    lines.mode = s_ModeLines;
    lines.indices.resize(2 * 2);
    lines.faces.clear();

    world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0), MakeFloor(s_FarAway, 0, 0, s_QuadSize, 1, trigger), MakeFloor(-s_FarAway, 0, 0, s_QuadSize, 2, glass), lines, MakeFloor(0, s_FarAway, 0, s_QuadSize, 5, lamp)});

    const auto skyMesh = world.AddMesh("world_sky", {MakeFloor(0, 0, -s_StopperDistance, s_QuadSize, 4, sky)});
    world.SetModelMesh(0, "sky", skyMesh);
    world.AddNode({{"name", "world_sky"}, {"mesh", skyMesh}}, s_WorldNode);

    const auto proxy  = Generate(world);
    const auto bounds = GetBounds(NodeTriangles(proxy.proxy, ChunkName(0, 0, 0)));
    Require(SameVec3(bounds.min, {0, 0, -s_StopperDistance}) && SameVec3(bounds.max, {s_QuadSize, s_QuadSize, 0}), "sky bounds the solid and casts nothing");
    Require(Statistic(proxy, "opaquePrimitives") == 1 && Statistic(proxy, "staticChunks") == 1, "triggers, BLEND, lamps and lines are left out");
}

//A closed box of side s_QuadSize with its corner at origin, every face looking out, its faces numbered from firstFace:
//top, bottom, -x, +x, -y, +y.
static TestPrimitive MakeBox(const Vec3& origin, std::uint32_t firstFace, bool bTopLooksIn = false)
{
    const auto Corner = [&origin](double x, double y, double z) {
        return Vec3{origin.x + x, origin.y + y, origin.z + z};
    };

    const Vec3 corners[] = {Corner(0, 0, 0), Corner(s_QuadSize, 0, 0), Corner(s_QuadSize, s_QuadSize, 0), Corner(0, s_QuadSize, 0),
                            Corner(0, 0, s_QuadSize), Corner(s_QuadSize, 0, s_QuadSize), Corner(s_QuadSize, s_QuadSize, s_QuadSize), Corner(0, s_QuadSize, s_QuadSize)};

    TestPrimitive box;

    if (bTopLooksIn)
        AddQuad(box, corners[7], corners[6], corners[5], corners[4], firstFace);
    else
        AddQuad(box, corners[4], corners[5], corners[6], corners[7], firstFace);

    AddQuad(box, corners[0], corners[3], corners[2], corners[1], firstFace + 1);
    AddQuad(box, corners[0], corners[4], corners[7], corners[3], firstFace + 2);
    AddQuad(box, corners[1], corners[2], corners[6], corners[5], firstFace + 3);
    AddQuad(box, corners[0], corners[1], corners[5], corners[4], firstFace + 4);
    AddQuad(box, corners[3], corners[7], corners[6], corners[2], firstFace + 5);

    return box;
}

//A face whose front looks into solid, with the room it should face behind it, is reported as flipped; a face covered by
//an entity's brush, and a face looking at two faces back to back in one plane, are not.
static void TestFlippedNormal()
{
    constexpr std::uint32_t s_TopFace     = 10;
    constexpr std::uint32_t s_CeilingFace = 20;
    constexpr double        s_RoomHeight  = 2 * s_QuadSize;

    //A block in a room whose top looks into it; the ceiling above closes the room.
    TestPrimitive ceiling;
    AddFloor(ceiling, -s_QuadSize, -s_QuadSize, s_RoomHeight, 3 * s_QuadSize, s_CeilingFace, false);

    CTestWorld world;
    world.AddWorldMesh({MakeBox({0, 0, 0}, s_TopFace, true), ceiling});

    const auto  proxy   = Generate(world);
    const auto& flipped = proxy.report["flippedNormals"];
    Require(Statistic(proxy, "flippedPolygons") == 1 && flipped.size() == 1 && flipped[0]["face"] == s_TopFace, "the face looking into the solid is reported");
    Require(flipped[0]["normal"] == s_DownNormal && flipped[0]["position"] == json::array({s_QuadSize / 2, s_QuadSize / 2, s_QuadSize}), "the report places the flipped face");

    //A package-owned block standing on the floor, sunk into it: the floor's front meets the block's inside.
    CTestWorld covered;
    covered.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)});

    const auto block = covered.AddMesh("model_1", {MakeBox({0, 0, -s_QuadSize / 2}, 0)});
    covered.SetModelMesh(1, s_DefaultGeometry, block);
    covered.AddBrushEntity(s_PropName, 1, BSPRenderFlagStaticProp, 0, block);
    Require(Statistic(Generate(covered), "flippedPolygons") == 0, "a face covered by an entity's brush is not reported");

    //Two sky faces back to back above the floor, the one looking away first: the floor meets the one looking at it. A
    //face below looks at the floor's back, so that the tie alone decides.
    CTestWorld backToBack;
    const auto sky = backToBack.AddMaterial("sky", {{"extras", {{"goldsrc", {{"surfaceType", "sky"}}}}}});

    TestPrimitive skies;
    skies.material = sky;
    AddFloor(skies, 0, 0, s_RoomHeight, s_QuadSize, 1);
    AddFloor(skies, 0, 0, s_RoomHeight, s_QuadSize, 2, false);

    backToBack.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0), MakeFloor(0, 0, -s_RoomHeight, s_QuadSize, 3), skies});
    Require(Statistic(Generate(backToBack), "flippedPolygons") == 0, "of faces back to back in one plane, the one looking at the ray is met");
}

//The floor of a pool under its single-sided water surface, which faces up, with a floor below the pool's: the floor
//looks at the surface's back and its back at the lower floor's front. A thin water surface bounds the solid in front of
//it and makes the floor look flipped; a water volume's surface has water behind it, and the floor is not reported. A
//KHR_materials_volume of zero thickness, or of none, its default, is thin-walled: its surface is thin water.
static void TestWaterVolumeSurfaceIsNotOriented()
{
    constexpr std::uint32_t s_SurfaceFace       = 1;
    constexpr std::uint32_t s_LowerFace         = 2;
    constexpr double        s_PoolQuads         = 2;
    constexpr double        s_PoolDepth         = s_PoolQuads * s_QuadSize;
    constexpr char          s_VolumeExtension[] = "KHR_materials_volume";

    const json waterExtras = {{"goldsrc", {{"surfaceType", "water"}}}};
    const json volume      = {{"thicknessFactor", s_PoolDepth}};
    const json thinWalled  = {{"thicknessFactor", 0}};

    const auto CountFlippedPolygons = [&](const json& material) {
        CTestWorld world;

        TestPrimitive surface;
        surface.material = world.AddMaterial("water", material);
        AddFloor(surface, 0, 0, s_PoolDepth, s_QuadSize, s_SurfaceFace);

        world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0), MakeFloor(0, 0, -s_PoolDepth, s_QuadSize, s_LowerFace), surface});

        return Statistic(Generate(world), "flippedPolygons");
    };

    Require(CountFlippedPolygons({{"extras", waterExtras}}) == 1, "a single-sided thin water surface bounds the solid in front of it");
    Require(CountFlippedPolygons({{"extras", waterExtras}, {"extensions", {{s_VolumeExtension, volume}}}}) == 0, "a water volume's surface has water behind it");
    Require(CountFlippedPolygons({{"extras", waterExtras}, {"extensions", {{s_VolumeExtension, thinWalled}}}}) == 1, "a volume of zero thickness is thin-walled");
    Require(CountFlippedPolygons({{"extras", waterExtras}, {"extensions", {{s_VolumeExtension, json::object()}}}}) == 1, "a volume without a thickness is thin-walled");
}

//The static set is split into chunks by the cell of each polygon's centroid, negative cells included.
static void TestChunks()
{
    CTestWorld world;
    world.AddWorldMesh({MakeFloor(-2 * s_QuadSize, 0, 0, s_QuadSize, 0), MakeFloor(0, 0, 0, s_QuadSize, 1), MakeFloor(s_FarAway, 0, 0, s_QuadSize, 2)});

    const auto proxy       = Generate(world);
    const auto staticGroup = FindNode(proxy.proxy, s_StaticName);

    std::vector<std::string> names;

    for (const auto& child : proxy.proxy.gltf["nodes"][staticGroup]["children"])
        names.push_back(proxy.proxy.gltf["nodes"][child.get<int>()]["name"].get<std::string>());

    const auto farCell = static_cast<int>(s_FarAway / s_ChunkSize);
    Require(names == std::vector<std::string>{ChunkName(-1, 0, 0), ChunkName(0, 0, 0), ChunkName(farCell, 0, 0)}, "each cell is a chunk, in order");
    Require(Statistic(proxy, "staticChunks") == names.size(), "the report counts the chunks");
}

//casterDigest follows what casts, and nothing else (docs/ShadowProxy.md, "Staleness").
struct DigestWorld
{
    double      propOffset{s_PropOffset};
    double      floorHeight{};
    double      skyHeight{-s_StopperDistance};
    std::string floorColor{"white"};
    const char* szFloorAlphaMode{nullptr};
    bool        bUnusedMeshFirst{};
};

static CTestWorld MakeDigestWorld(const DigestWorld& parameters)
{
    CTestWorld world;

    if (parameters.bUnusedMeshFirst)
        world.AddMesh("unused", {MakeFloor(0, 0, 0, s_QuadSize, 0)});

    json floorMaterial = {{"extras", {{"goldsrc", {{"note", parameters.floorColor}}}}}};

    if (parameters.szFloorAlphaMode)
        floorMaterial["alphaMode"] = parameters.szFloorAlphaMode;

    const auto floorMaterialIndex = world.AddMaterial(s_FloorName, floorMaterial);
    const auto sky                = world.AddMaterial("sky", {{"extras", {{"goldsrc", {{"surfaceType", "sky"}}}}}});

    auto floor      = MakeFloor(0, 0, parameters.floorHeight, s_QuadSize, 0, floorMaterialIndex);
    floor.texcoords = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
    world.AddWorldMesh({floor, MakeFloor(0, 0, parameters.skyHeight, s_QuadSize, 1, sky)});

    const auto prop = world.AddMesh("model_1", {MakeFloor(0, 0, 0, s_QuadSize, 0)});
    world.SetModelMesh(1, s_DefaultGeometry, prop);
    world.AddBrushEntity(s_PropName, 1, BSPRenderFlagStaticProp, parameters.propOffset, prop);

    return world;
}

//Writes a world model and the digest the converter gives it, which tests/shadow_proxy_digest.py computes again from
//docs/ShadowProxy.md alone.
static void WriteDigestCase(const std::string& name, const CTestWorld& world)
{
    const auto digest = CasterDigest(world);

    WriteOutput(s_DigestDirectory + name + ".world.json", world.Write());
    WriteOutput(s_DigestDirectory + name + ".sha256", std::vector<std::uint8_t>(digest.begin(), digest.end()));
}

//A world with every kind of caster record: masked and opaque casters, a package-owned entity that is rotated and
//mirrored, a runtime brush model, and the world's mesh shown twice more by nodes of one name, which document order
//sorts.
static CTestWorld MakeGroupsWorld()
{
    constexpr char s_CopyName[] = "world_copy";

    CTestWorld world;
    const auto grate = world.AddMaterial(s_GrateName, {{"alphaMode", s_MaskAlphaMode}, {"alphaCutoff", s_GrateAlphaCutoff}, {"doubleSided", true}});

    auto masked      = MakeFloor(s_QuadSize, 0, 0, s_QuadSize, 1, grate);
    masked.texcoords = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};

    const auto worldMesh = world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0), masked});

    for (const auto offset : {s_DoorOffset, s_PropOffset})
        world.AddNode({{"name", s_CopyName}, {"translation", {0, offset, 0}}, {"mesh", worldMesh}}, s_WorldNode);

    const auto prop = world.AddMesh("model_1", {MakeFloor(0, 0, 0, s_QuadSize, 0)});
    world.SetModelMesh(1, s_DefaultGeometry, prop);

    const auto entity                         = world.AddBrushEntity(s_PropName, 1, BSPRenderFlagStaticProp, s_PropOffset, prop);
    world.Gltf()["nodes"][entity]["rotation"] = {0, 0, s_HalfSqrt2, s_HalfSqrt2};
    world.Gltf()["nodes"][entity]["scale"]    = {-1, 1, 1};

    const auto door = world.AddMesh("model_2", {MakeFloor(0, 0, 0, s_QuadSize, 0)});
    world.SetModelMesh(2, s_DefaultGeometry, door);
    world.AddBrushEntity("func_door", 2, 0, s_DoorOffset, door);

    return world;
}

static void TestCasterDigest()
{
    DigestWorld maskedFloor;
    maskedFloor.szFloorAlphaMode = s_MaskAlphaMode;

    WriteDigestCase("default", MakeDigestWorld({}));
    WriteDigestCase("masked", MakeDigestWorld(maskedFloor));
    WriteDigestCase("groups", MakeGroupsWorld());

    const auto digest = CasterDigest(MakeDigestWorld({}));
    Require(digest.size() == s_SHA256HexLength && digest == CasterDigest(MakeDigestWorld({})), "the digest is deterministic");

    DigestWorld recolored;
    recolored.floorColor = "red";
    Require(CasterDigest(MakeDigestWorld(recolored)) == digest, "material extras do not change the digest");

    DigestWorld reordered;
    reordered.bUnusedMeshFirst = true;
    Require(CasterDigest(MakeDigestWorld(reordered)) == digest, "the order of meshes in the document does not change the digest");

    DigestWorld skyMoved;
    skyMoved.skyHeight = -2 * s_StopperDistance;
    Require(CasterDigest(MakeDigestWorld(skyMoved)) == digest, "sky does not cast and is not digested");

    DigestWorld floorMoved;
    floorMoved.floorHeight = 1;
    Require(CasterDigest(MakeDigestWorld(floorMoved)) != digest, "moving a caster changes the digest");

    DigestWorld propMoved;
    propMoved.propOffset = s_DoorOffset;
    Require(CasterDigest(MakeDigestWorld(propMoved)) != digest, "moving a package-owned entity changes the digest");

    DigestWorld masked;
    masked.szFloorAlphaMode = s_MaskAlphaMode;
    Require(CasterDigest(MakeDigestWorld(masked)) != digest, "turning a caster masked changes the digest");

    //A package-owned lamp holding a point light (#2495), whose material shadows no light, casts nothing.
    auto       lampWorld    = MakeDigestWorld({});
    const auto lampMaterial = lampWorld.AddMaterial("lamp", {{"extras", {{"goldsrc", {{"occludesLights", false}}}}}});
    const auto lamp         = lampWorld.AddMesh("model_2", {MakeFloor(0, 0, 0, s_QuadSize, 0, lampMaterial)});
    lampWorld.SetModelMesh(2, s_DefaultGeometry, lamp);
    lampWorld.AddBrushEntity("func_illusionary", 2, BSPRenderFlagStaticProp, s_DoorOffset, lamp);
    WriteDigestCase("lamp", lampWorld);
    Require(CasterDigest(lampWorld) == digest, "a lamp that shadows no light is not digested");
}

//A world model the proxy cannot be generated from is rejected with a reason.
static void TestInvalidWorlds()
{
    ShadowProxyBuild build;
    std::string      error;

    CTestWorld tableless;
    tableless.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)});
    tableless.Gltf()["asset"]["extras"]["goldsrc"].erase("models");
    Require(!TryGenerate(tableless, s_DefaultParameters, build, error) && error.find("models table") != std::string::npos, "a world model without a models table is rejected");

    CTestWorld twoRoots;
    twoRoots.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)});
    twoRoots.Gltf()["scenes"][0]["nodes"].push_back(s_WorldNode);
    error.clear();
    Require(!TryGenerate(twoRoots, s_DefaultParameters, build, error) && !error.empty(), "a scene with more than one root is rejected");

    CTestWorld untextured;
    const auto grate = untextured.AddMaterial(s_GrateName, {{"alphaMode", s_MaskAlphaMode}});
    untextured.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0, grate)});
    error.clear();
    Require(!TryGenerate(untextured, s_DefaultParameters, build, error) && error.find("TEXCOORD_0") != std::string::npos, "a masked caster without texture coordinates is rejected");

    CTestWorld nanTexcoords;
    const auto nanGrate = nanTexcoords.AddMaterial(s_GrateName, {{"alphaMode", s_MaskAlphaMode}});
    auto       nanFloor = MakeFloor(0, 0, 0, s_QuadSize, 0, nanGrate);
    nanFloor.texcoords  = {{0, 0}, {1, 0}, {std::numeric_limits<float>::quiet_NaN(), 1}, {0, 1}};
    nanTexcoords.AddWorldMesh({nanFloor});
    error.clear();
    Require(!TryGenerate(nanTexcoords, s_DefaultParameters, build, error) && error.find("texture coordinate") != std::string::npos, "a texture coordinate that is not finite is rejected");

    CTestWorld missingMaterial;
    missingMaterial.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0, s_MissingIndex)});
    error.clear();
    Require(!TryGenerate(missingMaterial, s_DefaultParameters, build, error) && error.find("material") != std::string::npos, "a primitive naming a missing material is rejected");

    CTestWorld missingMesh;
    missingMesh.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)});
    missingMesh.AddNode({{"name", "missing"}, {"mesh", s_MissingIndex}});
    error.clear();
    Require(!TryGenerate(missingMesh, s_DefaultParameters, build, error) && error.find("mesh") != std::string::npos, "a node naming a missing mesh is rejected");

    CTestWorld deep;
    deep.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)});

    for (int parent = s_WorldNode, depth = 0; depth < s_TooDeepScene; ++depth)
        parent = deep.AddNode({{"name", "nested"}}, parent);

    error.clear();
    Require(!TryGenerate(deep, s_DefaultParameters, build, error) && error.find("deeper") != std::string::npos, "a scene deeper than the limit is rejected");

    CTestWorld huge;
    const auto prop = huge.AddMesh("model_1", {MakeFloor(0, 0, 0, s_QuadSize, 0)});
    huge.SetModelMesh(1, s_DefaultGeometry, prop);

    const auto entity                     = huge.AddBrushEntity(s_PropName, 1, BSPRenderFlagStaticProp, 0, prop);
    huge.Gltf()["nodes"][entity]["scale"] = {s_BeyondFloatScale, 1, 1};
    error.clear();
    Require(!TryGenerate(huge, s_DefaultParameters, build, error) && error.find("float range") != std::string::npos, "a transform taking a caster beyond the float range is rejected");
}

//Face records that place a triangle twice are not used: the triangles are taken one by one.
static void TestOverlappingFaceRecords()
{
    CTestWorld world;
    const auto mesh = world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)});

    world.Gltf()["meshes"][mesh]["primitives"][0]["extras"]["goldsrc"]["faces"] = json::array({json::array({0, 0, 0, 6}), json::array({0, 1, 0, 6})});

    const auto proxy     = Generate(world);
    const auto triangles = StaticTriangles(proxy.proxy);
    Require(Statistic(proxy, "polygons") == s_QuadTriangles && triangles.size() == s_BoxTriangles && IsClosed(triangles), "overlapping face records fall back to the triangles");
}

//A mirrored entity's faces still face where they did: its floor is thickened downward, behind its face.
static void TestMirroredEntity()
{
    CTestWorld world;
    const auto prop = world.AddMesh("model_1", {MakeFloor(0, 0, 0, s_QuadSize, 0)});
    world.SetModelMesh(1, s_DefaultGeometry, prop);

    const auto entity                      = world.AddBrushEntity(s_PropName, 1, BSPRenderFlagStaticProp, s_QuadSize, prop);
    world.Gltf()["nodes"][entity]["scale"] = {-1, 1, 1};

    const auto triangles = StaticTriangles(Generate(world).proxy);
    const auto bounds    = GetBounds(triangles);
    Require(SameVec3(bounds.min, {0, 0, -s_Thickness}) && SameVec3(bounds.max, {s_QuadSize, s_QuadSize, 0}), "a mirrored floor is thickened behind its face");
    Require(IsClosed(triangles) && IsVolume(triangles, s_QuadSize * s_QuadSize * s_Thickness), "the mirrored floor's solid faces out");
}

//Three faces in one plane on one edge, two of them the same face twice: the solid stays closed.
static void TestSharedEdge()
{
    CTestWorld world;
    world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0), MakeFloor(s_QuadSize, 0, 0, s_QuadSize, 1), MakeFloor(s_QuadSize, 0, 0, s_QuadSize, 2)});

    const auto triangles = StaticTriangles(Generate(world).proxy);
    Require(IsClosed(triangles), "an edge three faces share gets the wall the third needs");
}

//The same world and parameters give the same bytes.
static void TestDeterminism()
{
    const auto world = MakeDigestWorld({});

    ShadowProxyBuild first;
    ShadowProxyBuild second;
    std::string      error;
    Require(TryGenerate(world, s_DefaultParameters, first, error) && TryGenerate(world, s_DefaultParameters, second, error), "the proxy is generated twice");
    Require(first.proxy == second.proxy && first.report == second.report && first.casterDigest == second.casterDigest, "generation is deterministic");

    WriteOutput("shadow_proxy_unit.glb", first.proxy);
}

/*
====================
Package commands

UpdateShadowProxy on a package held in memory: the manifest map.manifest.json beside the asset directory map/, as a
conversion writes it, read through a file reader and written to a sink that records what it receives.
====================
*/
constexpr char s_ManifestPath[]  = "map.manifest.json";
constexpr char s_WorldPath[]     = "map/map.gltf";
constexpr char s_ProxyPath[]     = "map/map.shadow.glb";
constexpr char s_ReportPath[]    = "map/map.shadow.report.json";
constexpr char s_EditedPath[]    = "map/map.shadow.edited.glb";
constexpr char s_GeneratedPath[] = "map/map.shadow.generated.glb";

//The generated path spelled with other letter case.
constexpr char s_GeneratedCaseVariantPath[] = "map/MAP.shadow.generated.glb";

constexpr int    s_ManifestSchema    = 2;
constexpr int    s_ManifestIndent    = 2;
constexpr double s_ThinnerThickness  = 4;
constexpr double s_ThinnestThickness = 2;

//The brush models of MakeGroupsWorld: the package-owned prop and the runtime door.
constexpr std::uint32_t s_PropModel = 1;
constexpr std::uint32_t s_DoorModel = 2;

//A world model buffer in a file whose name needs percent-encoding in its uri.
constexpr char s_BufferFile[]       = "map/map buffer.bin";
constexpr char s_BufferURI[]        = "map%20buffer.bin";
constexpr char s_OutsideBufferURI[] = "../map buffer.bin";

//A buffer whose uri has a literal '+', the file a decoder taking '+' for a space would read instead, and uris whose
//escapes are cut short, not hexadecimal, or a null character.
constexpr char s_PlusBufferFile[]     = "map/map+buffer.bin";
constexpr char s_PlusBufferURI[]      = "map+buffer.bin";
constexpr char s_PlusAsSpaceFile[]    = "map/map buffer.bin";
constexpr char s_TruncatedEscapeURI[] = "map%2";
constexpr char s_NotHexadecimalURI[]  = "map%zzbuffer.bin";
constexpr char s_NullEscapeURI[]      = "map%00buffer.bin";

//The GLB container the edited proxies are written back in.
constexpr std::uint32_t s_GLBVersion  = 2;
constexpr char          s_JSONPadding = ' ';

using PackageFiles = std::map<std::string, std::vector<std::uint8_t>>;

static std::vector<std::uint8_t> ToBytes(const std::string& text)
{
    return {text.begin(), text.end()};
}

static std::vector<std::uint8_t> ToBytes(const json& document)
{
    return ToBytes(document.dump(s_ManifestIndent));
}

class CPackageReader final : public IConversionFileReader
{
public:
    explicit CPackageReader(const PackageFiles& files) :
        m_Files(files)
    {
    }

    bool ReadFile(const char* szPath, const std::uint8_t** ppData, std::uint64_t* pBytes) noexcept override
    {
        const auto file = m_Files.find(szPath);

        if (file == m_Files.end())
            return false;

        *ppData = file->second.data();
        *pBytes = file->second.size();

        return true;
    }

private:
    const PackageFiles& m_Files;
};

//What a command wrote, in order, and the diagnostics it gave.
struct PackageRun
{
    ShadowProxySummary          summary;
    PackageFiles                written;
    std::vector<std::string>    order;
    std::vector<DiagnosticCode> diagnostics;

    bool HasDiagnostic(DiagnosticCode code) const
    {
        return std::find(diagnostics.begin(), diagnostics.end(), code) != diagnostics.end();
    }

    bool MessageHas(const char* szText) const
    {
        return std::string(summary.szErrorMessage).find(szText) != std::string::npos;
    }
};

class CPackageWriter final : public IConversionOutputSink, public IDiagnosticSink
{
public:
    explicit CPackageWriter(PackageRun& run) :
        m_Run(run)
    {
    }

    bool WriteFile(const char* szRelativePath, const std::uint8_t* pData, std::uint64_t bytes) noexcept override
    {
        m_Run.order.push_back(szRelativePath);
        m_Run.written[szRelativePath].assign(pData, pData + bytes);

        return true;
    }

    void OnDiagnostic(const DiagnosticView& diagnostic) noexcept override
    {
        m_Run.diagnostics.push_back(diagnostic.code);
    }

private:
    PackageRun& m_Run;
};

//Runs a request on package, whose files it reads; the manifest path, reader and sinks are filled in.
static PackageRun RunCommand(const PackageFiles& package, ShadowProxyRequestView request)
{
    PackageRun     run;
    CPackageReader reader(package);
    CPackageWriter writer(run);

    if (!request.szManifestPath)
        request.szManifestPath = s_ManifestPath;

    request.pFileReader     = &reader;
    request.pOutputSink     = &writer;
    request.pDiagnosticSink = &writer;
    run.summary             = UpdateShadowProxy(request);

    return run;
}

static PackageRun RunCommand(const PackageFiles& package, ShadowProxyCommand command)
{
    ShadowProxyRequestView request;
    request.command = command;

    return RunCommand(package, request);
}

static void Apply(PackageFiles& package, const PackageRun& run)
{
    for (const auto& [path, bytes] : run.written)
        package[path] = bytes;
}

static json MakeManifest()
{
    const json world = {{"name", "World"}, {"model", 0}, {"role", "world"}};

    return {{"schemaVersion", s_ManifestSchema}, {"unitScale", s_UnitScale}, {"models", json::array({s_WorldPath})}, {"graph", json::array({world})}};
}

static PackageFiles MakePackage(const CTestWorld& world, const json& manifest = MakeManifest())
{
    return {{s_ManifestPath, ToBytes(manifest)}, {s_WorldPath, world.Write()}};
}

static json ReadManifest(const PackageFiles& package)
{
    return json::parse(package.at(s_ManifestPath));
}

static ShadowProxyBuild BuildProxy(const CTestWorld& world, const ShadowProxyParameters& parameters = s_DefaultParameters)
{
    ShadowProxyBuild build;
    std::string      error;
    Require(TryGenerate(world, parameters, build, error), "the proxy is generated");

    return build;
}

static std::string Hash(const std::vector<std::uint8_t>& bytes)
{
    return HashBytes(bytes.data(), bytes.size());
}

//A package whose proxy the rebuild command generated.
static PackageFiles MakeRebuiltPackage(const CTestWorld& world)
{
    auto       package = MakePackage(world);
    const auto run     = RunCommand(package, ShadowProxyCommand::Rebuild);
    Require(run.summary.error == ConversionError::None && run.summary.outcome == ShadowProxyOutcome::Generated, "the package's proxy is generated");
    Apply(package, run);

    return package;
}

//A GLB of document, as GLBTestReader reads it.
static std::vector<std::uint8_t> WriteGLB(const Document& document)
{
    auto text = document.gltf.dump();

    while (text.size() % s_BufferAlignment)
        text += s_JSONPadding;

    auto bin = document.bin;

    while (bin.size() % s_BufferAlignment)
        bin.push_back(0);

    std::vector<std::uint8_t> file;

    const auto AppendUInt32 = [&file](std::size_t value) {
        const auto word = static_cast<std::uint32_t>(value);
        const auto at   = file.size();
        file.resize(at + sizeof(word));
        std::memcpy(file.data() + at, &word, sizeof(word));
    };

    const auto length = GLBHeaderBytes + GLBChunkHeader + text.size() + (bin.empty() ? 0 : GLBChunkHeader + bin.size());

    AppendUInt32(GLBMagic);
    AppendUInt32(s_GLBVersion);
    AppendUInt32(length);
    AppendUInt32(text.size());
    AppendUInt32(GLBChunkJSON);
    file.insert(file.end(), text.begin(), text.end());

    if (!bin.empty())
    {
        AppendUInt32(bin.size());
        AppendUInt32(GLBChunkBIN);
        file.insert(file.end(), bin.begin(), bin.end());
    }

    return file;
}

//The proxy with Edit applied to its JSON, as a person changes it in an editor.
static std::vector<std::uint8_t> EditProxy(const std::vector<std::uint8_t>& proxy, const std::function<void(json&)>& Edit)
{
    auto document = ParseGLB(proxy);
    Edit(document.gltf);

    return WriteGLB(document);
}

static int FindProxyNode(const json& gltf, const std::string& name)
{
    for (std::size_t i = 0; i < gltf["nodes"].size(); ++i)
    {
        if (gltf["nodes"][i].value("name", "") == name)
            return static_cast<int>(i);
    }

    Require(false, "the proxy has the node");

    return -1;
}

//The primitive of the proxy whose material is the masked grate's.
static json& FindMaskedPrimitive(json& gltf)
{
    for (auto& mesh : gltf["meshes"])
    {
        for (auto& primitive : mesh["primitives"])
        {
            if (primitive.value("material", -1) >= 0)
                return primitive;
        }
    }

    Require(false, "the proxy has a masked primitive");

    return gltf;
}

//Hangs a chain of nodes nodes long under BSP_Root, the last nodes deep below it.
static void AddNodeChain(json& gltf, std::size_t nodes)
{
    auto parent = FindProxyNode(gltf, s_RootName);

    for (std::size_t i = 0; i < nodes; ++i)
    {
        const auto node = static_cast<int>(gltf["nodes"].size());
        gltf["nodes"].push_back({{"name", "chain"}});
        gltf["nodes"][parent]["children"].push_back(node);
        parent = node;
    }
}

//Rebuild writes the generated proxy, its report and the entry, the manifest last, as a conversion would.
static void TestRebuildGenerates()
{
    CTestWorld world;
    world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)});

    auto       package = MakePackage(world);
    const auto run     = RunCommand(package, ShadowProxyCommand::Rebuild);
    const auto build   = BuildProxy(world);

    Require(run.summary.error == ConversionError::None && run.summary.outcome == ShadowProxyOutcome::Generated && run.diagnostics.empty(), "rebuild generates a proxy");
    Require(run.order == std::vector<std::string>{s_ProxyPath, s_ReportPath, s_ManifestPath}, "the proxy and report go before the manifest");
    Require(run.written.at(s_ProxyPath) == build.proxy && run.written.at(s_ReportPath) == ToBytes(build.report), "rebuild gives the generator's proxy and report");
    Require(build.casterDigest == run.summary.szCasterDigest, "the summary has the caster digest");

    Apply(package, run);

    const auto entry = ReadManifest(package)["shadowProxy"];
    Require(entry["schemaVersion"] == ShadowProxySchemaVersion && entry["model"] == s_ProxyPath && entry["origin"] == "generated", "the entry names the generated proxy");
    Require(entry["worldModel"]["sha256"] == Hash(package.at(s_WorldPath)) && entry["worldModel"]["buffers"].empty(), "the entry has the world model's digest");
    Require(entry["proxySha256"] == Hash(build.proxy) && entry["casterDigest"] == json{{"version", ShadowProxyCasterDigestVersion}, {"sha256", build.casterDigest}}, "the entry has the digests");
    Require(entry["parameters"]["thickness"] == s_Thickness && entry["parameters"]["chunkSize"] == s_ChunkSize, "the entry has the default parameters");

    const auto again = RunCommand(package, ShadowProxyCommand::Rebuild);
    Require(again.summary.outcome == ShadowProxyOutcome::Generated && again.written.at(s_ProxyPath) == build.proxy && again.diagnostics.empty(), "a generated proxy is replaced by the same one");
}

//Rebuild takes the request's parameters, else the entry's.
static void TestRebuildParameters()
{
    CTestWorld world;
    world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)});

    auto package  = MakeRebuiltPackage(world);
    auto manifest = ReadManifest(package);

    manifest["shadowProxy"]["parameters"]["thickness"] = s_ThinnerThickness;
    package[s_ManifestPath]                            = ToBytes(manifest);

    const auto stored = RunCommand(package, ShadowProxyCommand::Rebuild);
    Require(stored.written.at(s_ProxyPath) == BuildProxy(world, {s_ThinnerThickness, s_ChunkSize}).proxy, "rebuild keeps the entry's thickness");

    ShadowProxyRequestView request;
    request.command   = ShadowProxyCommand::Rebuild;
    request.thickness = static_cast<float>(s_ThinnestThickness);

    const auto given = RunCommand(package, request);
    Require(given.written.at(s_ProxyPath) == BuildProxy(world, {s_ThinnestThickness, s_ChunkSize}).proxy, "rebuild takes the requested thickness");
    Require(json::parse(given.written.at(s_ManifestPath))["shadowProxy"]["parameters"]["thickness"] == s_ThinnestThickness, "the entry records the thickness used");
}

//An edited proxy is kept: stamped again while its casters stay, stale with the new proxy beside it once they move.
static void TestRebuildKeepsEditedProxy()
{
    CTestWorld world;
    world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)});

    auto package = MakeRebuiltPackage(world);
    auto edited  = package.at(s_ProxyPath);
    edited.push_back(0);
    package[s_ProxyPath] = edited;

    const auto before = ReadManifest(package)["shadowProxy"];

    //A change of the world model that moves no caster.
    world.AddMaterial("unused");
    package[s_WorldPath] = world.Write();

    const auto restamped = RunCommand(package, ShadowProxyCommand::Rebuild);
    Require(restamped.summary.outcome == ShadowProxyOutcome::Restamped && restamped.order == std::vector<std::string>{s_ManifestPath}, "a proxy edited in place is kept");

    auto expected                    = before;
    expected["worldModel"]["sha256"] = Hash(package.at(s_WorldPath));
    Require(json::parse(restamped.written.at(s_ManifestPath))["shadowProxy"] == expected, "only the world model's digests are stamped again");

    Apply(package, restamped);

    CTestWorld moved;
    moved.AddWorldMesh({MakeFloor(0, 0, s_SlabDepth, s_QuadSize, 0)});
    package[s_WorldPath] = moved.Write();

    const auto diverged = RunCommand(package, ShadowProxyCommand::Rebuild);
    Require(diverged.summary.outcome == ShadowProxyOutcome::Diverged && diverged.HasDiagnostic(DiagnosticCode::StaleShadowProxy), "an edited proxy whose casters moved is reported stale");
    Require(diverged.order == std::vector<std::string>{s_GeneratedPath, s_ReportPath, s_ManifestPath} && diverged.written.at(s_GeneratedPath) == BuildProxy(moved).proxy, "the new proxy goes beside it");
    Require(json::parse(diverged.written.at(s_ManifestPath))["shadowProxy"] == expected, "the manifest keeps the edited proxy's entry");

    //An edited proxy at the path of the new one cannot be kept.
    auto collision                     = ReadManifest(package);
    collision["shadowProxy"]["model"]  = s_GeneratedPath;
    collision["shadowProxy"]["origin"] = "edited";
    package[s_ManifestPath]            = ToBytes(collision);
    package[s_GeneratedPath]           = edited;
    const auto blocked                 = RunCommand(package, ShadowProxyCommand::Rebuild);
    Require(blocked.summary.error == ConversionError::InvalidPackage && blocked.written.empty(), "the new proxy does not replace an edited proxy at its path");

    //Spelled with other letter case, as a case-insensitive file system finds it, or at the report's path.
    for (const std::string protectedPath : {s_GeneratedCaseVariantPath, s_ReportPath})
    {
        auto variant                    = collision;
        variant["shadowProxy"]["model"] = protectedPath;
        auto variantPackage             = package;
        variantPackage[s_ManifestPath]  = ToBytes(variant);
        variantPackage[protectedPath]   = edited;
        const auto variantRun           = RunCommand(variantPackage, ShadowProxyCommand::Rebuild);
        Require(variantRun.summary.error == ConversionError::InvalidPackage && variantRun.written.empty(), "the new files do not replace an edited proxy at their paths, whatever the case");
    }

    //Without a casterDigest, whether the casters moved cannot be told.
    auto undigested = ReadManifest(package);
    undigested["shadowProxy"].erase("casterDigest");
    package[s_ManifestPath] = ToBytes(undigested);
    const auto unknown      = RunCommand(package, ShadowProxyCommand::Rebuild);
    Require(unknown.summary.error == ConversionError::InvalidPackage && unknown.MessageHas("casterDigest") && unknown.written.empty(), "an edited entry without a casterDigest is refused");
}

//An entry that cannot be used is reported. A file at the proxy's path that the manifest does not name as an unchanged
//generated proxy may be an edit: the package is refused rather than the file replaced, and without the file the proxy
//is generated.
static void TestUnusableEntry()
{
    CTestWorld world;
    world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)});

    const auto base = MakeRebuiltPackage(world);

    const std::vector<std::function<void(json&)>> breakers = {
        [](json& entry) { entry["schemaVersion"] = ShadowProxySchemaVersion + 1; },
        [](json& entry) { entry["model"] = "../map.shadow.glb"; },
        [](json& entry) { entry["model"] = std::string("map/map\0.shadow.glb", sizeof("map/map\0.shadow.glb") - 1); },
        [](json& entry) { entry["origin"] = "unknown"; },
        [](json& entry) { entry["model"] = s_EditedPath; },
        [](json& entry) { entry = nullptr; },
    };

    for (const auto& Break : breakers)
    {
        auto package  = base;
        auto manifest = ReadManifest(package);
        Break(manifest["shadowProxy"]);

        if (manifest["shadowProxy"].is_null())
            manifest.erase("shadowProxy");

        package[s_ManifestPath] = ToBytes(manifest);

        const auto refused = RunCommand(package, ShadowProxyCommand::Rebuild);
        Require(refused.summary.error == ConversionError::InvalidPackage && refused.MessageHas("delete it") && refused.written.empty(), "a proxy no usable entry names is not replaced");

        package.erase(s_ProxyPath);

        const auto generated = RunCommand(package, ShadowProxyCommand::Rebuild);
        Require(generated.summary.outcome == ShadowProxyOutcome::Generated && generated.written.count(s_ProxyPath), "without the file, the proxy is generated");
        Require(generated.HasDiagnostic(DiagnosticCode::UnusableShadowProxyEntry) == manifest.contains("shadowProxy"), "an unusable entry is reported");
    }
}

//A world model's buffer in another file is read through the package and listed with its digest.
static void TestExternalBuffers()
{
    CTestWorld world;
    world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)});

    std::vector<std::uint8_t> buffer;
    auto                      package = MakePackage(world);
    package[s_WorldPath]              = world.WriteWithExternalBuffer(s_BufferURI, buffer);
    package[s_BufferFile]             = buffer;

    const auto run = RunCommand(package, ShadowProxyCommand::Rebuild);
    Require(run.summary.outcome == ShadowProxyOutcome::Generated && run.written.at(s_ProxyPath) == BuildProxy(world).proxy, "a world model with an external buffer is read");

    const auto buffers = json::parse(run.written.at(s_ManifestPath))["shadowProxy"]["worldModel"]["buffers"];
    Require(buffers == json::array({json{{"uri", s_BufferURI}, {"sha256", Hash(buffer)}}}), "the entry lists the buffer by its uri");

    auto missing = package;
    missing.erase(s_BufferFile);
    Require(RunCommand(missing, ShadowProxyCommand::Rebuild).summary.error == ConversionError::InvalidPackage, "a missing buffer fails");

    auto outside         = package;
    outside[s_WorldPath] = world.WriteWithExternalBuffer(s_OutsideBufferURI, buffer);
    const auto escaped   = RunCommand(outside, ShadowProxyCommand::Rebuild);
    Require(escaped.summary.error == ConversionError::InvalidPackage && escaped.MessageHas("not in the package"), "a buffer outside the package fails");

    //'+' names itself, not a space, which a file of that name beside it would be.
    auto plus               = MakePackage(world);
    plus[s_WorldPath]       = world.WriteWithExternalBuffer(s_PlusBufferURI, buffer);
    plus[s_PlusBufferFile]  = buffer;
    plus[s_PlusAsSpaceFile] = {};
    const auto plusRun      = RunCommand(plus, ShadowProxyCommand::Rebuild);
    Require(plusRun.summary.outcome == ShadowProxyOutcome::Generated && plusRun.written.at(s_ProxyPath) == BuildProxy(world).proxy, "a '+' in a buffer's uri is the file's");

    for (const char* szURI : {s_TruncatedEscapeURI, s_NotHexadecimalURI, s_NullEscapeURI})
    {
        auto malformed         = package;
        malformed[s_WorldPath] = world.WriteWithExternalBuffer(szURI, buffer);
        const auto run         = RunCommand(malformed, ShadowProxyCommand::Rebuild);
        Require(run.summary.error == ConversionError::InvalidPackage && run.written.empty(), "a buffer uri with a malformed escape fails");
    }
}

//Reconcile writes a conversion's held files as the rebuild rules decide, against the package as it was.
static void TestReconcile()
{
    CTestWorld world;
    world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)});

    const auto build    = BuildProxy(world);
    const auto worldGLB = world.Write();
    auto       manifest = MakeManifest();

    manifest["shadowProxy"]   = MakeShadowProxyManifestEntry(s_ProxyPath, {Hash(worldGLB), {}}, build, s_DefaultParameters);
    const auto converted      = ToBytes(manifest);
    const auto convertedPlain = ToBytes(MakeManifest());
    const auto report         = ToBytes(build.report);

    const auto Reconcile = [&](const PackageFiles& package, const std::vector<std::uint8_t>* pPrevious, const std::vector<std::uint8_t>& convertedManifest, bool bProxy) {
        ShadowProxyRequestView request;
        request.command                = ShadowProxyCommand::Reconcile;
        request.pPreviousManifest      = pPrevious ? pPrevious->data() : nullptr;
        request.previousManifestBytes  = pPrevious ? pPrevious->size() : 0;
        request.pConvertedManifest     = convertedManifest.data();
        request.convertedManifestBytes = convertedManifest.size();
        request.pGeneratedProxy        = bProxy ? build.proxy.data() : nullptr;
        request.generatedProxyBytes    = bProxy ? build.proxy.size() : 0;
        request.pGeneratedReport       = bProxy ? report.data() : nullptr;
        request.generatedReportBytes   = bProxy ? report.size() : 0;

        return RunCommand(package, request);
    };

    const PackageFiles fresh = {{s_WorldPath, worldGLB}};
    const auto         first = Reconcile(fresh, nullptr, converted, true);
    Require(first.summary.outcome == ShadowProxyOutcome::Generated && first.order == std::vector<std::string>{s_ProxyPath, s_ReportPath, s_ManifestPath}, "a first conversion writes its proxy");
    Require(first.written.at(s_ManifestPath) == converted && first.written.at(s_ProxyPath) == build.proxy, "the conversion's files are written as they are");

    //The package as the first conversion left it, then its proxy edited in place.
    auto package = fresh;
    Apply(package, first);
    auto edited = build.proxy;
    edited.push_back(0);
    package[s_ProxyPath] = edited;

    const auto previous = package.at(s_ManifestPath);
    const auto kept     = Reconcile(package, &previous, converted, true);
    Require(kept.summary.outcome == ShadowProxyOutcome::Restamped && kept.order == std::vector<std::string>{s_ManifestPath}, "converting again keeps the edited proxy");

    const auto withoutProxy = Reconcile(package, &previous, convertedPlain, false);
    Require(withoutProxy.summary.outcome == ShadowProxyOutcome::None && withoutProxy.HasDiagnostic(DiagnosticCode::StaleShadowProxy), "a conversion without a proxy warns of the edited one");
    Require(withoutProxy.written.at(s_ManifestPath) == convertedPlain, "the conversion's manifest is written");

    //Without a previous manifest to read, the edited proxy is not replaced either.
    const auto notJSON    = ToBytes(std::string("not json"));
    const auto unreadable = Reconcile(package, &notJSON, converted, true);
    Require(unreadable.summary.error == ConversionError::InvalidPackage && unreadable.HasDiagnostic(DiagnosticCode::UnusableShadowProxyEntry) && unreadable.written.empty(), "a previous manifest that cannot be read replaces no proxy");

    const auto noPrevious = Reconcile(package, nullptr, converted, true);
    Require(noPrevious.summary.error == ConversionError::InvalidPackage && noPrevious.written.empty(), "a package without a manifest replaces no proxy");

    const auto incomplete = Reconcile(package, &previous, converted, false);
    Require(incomplete.summary.error == ConversionError::InvalidRequest && incomplete.written.empty(), "a converted entry needs the generated proxy");

    ShadowProxyRequestView empty;
    empty.command                = ShadowProxyCommand::Reconcile;
    empty.pConvertedManifest     = converted.data();
    empty.convertedManifestBytes = converted.size();
    empty.pGeneratedProxy        = build.proxy.data();
    empty.pGeneratedReport       = report.data();
    empty.generatedReportBytes   = report.size();
    Require(RunCommand(fresh, empty).summary.error == ConversionError::InvalidRequest, "a generated proxy of no bytes is refused");

    auto other                          = manifest;
    other["shadowProxy"]["proxySha256"] = Hash(edited);
    const auto otherBytes               = ToBytes(other);
    const auto mismatched               = Reconcile(fresh, nullptr, otherBytes, true);
    Require(mismatched.summary.error == ConversionError::InvalidRequest && mismatched.written.empty(), "a generated proxy the converted entry does not name is refused");

    const auto bare = ToBytes(json::object());
    Require(Reconcile(fresh, nullptr, bare, false).summary.error == ConversionError::InvalidRequest, "a converted manifest without a world model is refused");
}

//An edge is open when no triangle bounds it the other way, however often either direction occurs: faces that coincide,
//kept or merged into one as Blender does on import, leave a closed solid closed.
static void TestOpenEdges()
{
    constexpr std::size_t s_TriangleEdges = 3;

    using Triangle = std::array<Vector3d, s_Corners>;

    const Vector3d apex{0, 0, s_QuadSize};
    const Vector3d origin{0, 0, 0};
    const Vector3d alongX{s_QuadSize, 0, 0};
    const Vector3d alongY{0, s_QuadSize, 0};

    //Each face counterclockwise seen from outside.
    const std::vector<Triangle> tetrahedron = {{origin, alongY, alongX}, {origin, alongX, apex}, {origin, apex, alongY}, {alongX, alongY, apex}};

    const auto CountOpen = [](const std::vector<Triangle>& triangles) {
        CShadowProxyEdgeCounter counter;

        for (const auto& triangle : triangles)
            counter.AddTriangle(triangle[0], triangle[1], triangle[2]);

        Vector3d first;
        return counter.CountOpenEdges(first);
    };

    Require(CountOpen(tetrahedron) == 0, "a closed solid has no open edges");

    auto doubled = tetrahedron;
    doubled.insert(doubled.end(), tetrahedron.begin(), tetrahedron.end());
    Require(CountOpen(doubled) == 0, "a solid with every face twice has no open edges");

    //Two copies of one solid, as the generator makes of a thin brush from its two sides, the second with a face split
    //about its centre: merging the faces that coincide leaves the first copy and the split face, whose outline runs
    //the same way as the face it lies on.
    constexpr double s_Thirds = 3;

    const auto& [a, b, c] = tetrahedron.back();
    const Vector3d centre{(a.x + b.x + c.x) / s_Thirds, (a.y + b.y + c.y) / s_Thirds, (a.z + b.z + c.z) / s_Thirds};

    auto merged = tetrahedron;
    merged.insert(merged.end(), {{a, b, centre}, {b, c, centre}, {c, a, centre}});
    Require(CountOpen(merged) == 0, "merging the faces two copies of a solid share leaves it closed");

    const std::vector<Triangle> opened(tetrahedron.begin() + 1, tetrahedron.end());
    Require(CountOpen(opened) == s_TriangleEdges, "a removed face opens its edges");

    const std::vector<Triangle> single = {tetrahedron.front(), tetrahedron.front()};
    Require(CountOpen(single) == s_TriangleEdges, "a one-sided face counts each edge once however often it occurs");

    std::vector<Triangle> reversed;

    for (const auto& triangle : tetrahedron)
        reversed.push_back({triangle[0], triangle[2], triangle[1]});

    reversed.erase(reversed.begin());
    reversed.push_back(tetrahedron.front());
    Require(CountOpen(reversed) == s_TriangleEdges, "a face wound the wrong way opens its edges");
}

//Adopt checks the edited proxy and names it; an invalid one is refused with what is wrong.
static void TestAdopt()
{
    const auto world   = MakeGroupsWorld();
    auto       package = MakeRebuiltPackage(world);
    const auto proxy   = package.at(s_ProxyPath);
    const auto before  = ReadManifest(package)["shadowProxy"];

    package[s_EditedPath] = proxy;

    const auto adopted = RunCommand(package, ShadowProxyCommand::Adopt);
    Require(adopted.summary.error == ConversionError::None && adopted.summary.outcome == ShadowProxyOutcome::Adopted && adopted.order == std::vector<std::string>{s_ManifestPath}, "a valid proxy is adopted");
    Require(adopted.HasDiagnostic(DiagnosticCode::OpenShadowProxyEdges), "the edges of the one-sided floor beside the grate are reported");

    const auto entry = json::parse(adopted.written.at(s_ManifestPath))["shadowProxy"];
    Require(entry["model"] == s_EditedPath && entry["origin"] == "edited" && entry["proxySha256"] == Hash(proxy), "the entry names the edited proxy");
    Require(entry["casterDigest"] == before["casterDigest"] && entry["worldModel"] == before["worldModel"], "the entry has the world model's digests");
    Require(entry["generator"] == before["generator"] && entry["parameters"] == before["parameters"], "generator and parameters stay those of the proxy edited");

    Apply(package, adopted);
    Require(RunCommand(package, ShadowProxyCommand::Rebuild).summary.outcome == ShadowProxyOutcome::Restamped, "rebuild keeps an adopted proxy");

    struct InvalidEdit
    {
        const char*                     szExpected;
        std::function<void(json& gltf)> Edit;
    };

    const std::vector<InvalidEdit> edits = {
        {"duplicate suffix", [](json& gltf) { gltf["nodes"][FindProxyNode(gltf, s_RootName)]["name"] = std::string(s_RootName) + ".001"; }},
        {"root transform",
         [](json& gltf) {
             auto& root = gltf["nodes"][FindProxyNode(gltf, s_RootName)];
             root.erase("rotation");
             root.erase("scale");
         }},
        {"is not a group name", [](json& gltf) { gltf["nodes"][FindProxyNode(gltf, s_StaticName)]["name"] = std::string(s_StaticName) + ".001"; }},
        {"is not a group name", [](json& gltf) { gltf["nodes"][FindProxyNode(gltf, s_BrushGroupName + std::to_string(s_DoorModel))]["name"] = s_BrushGroupName + std::string("0") + std::to_string(s_DoorModel); }},
        {"no runtime brush model", [](json& gltf) { gltf["nodes"][FindProxyNode(gltf, s_BrushGroupName + std::to_string(s_DoorModel))]["name"] = s_BrushGroupName + std::to_string(s_PropModel); }},
        {"appears twice",
         [](json& gltf) {
             gltf["nodes"].push_back({{"name", s_StaticName}});
             gltf["nodes"][FindProxyNode(gltf, s_RootName)]["children"].push_back(gltf["nodes"].size() - 1);
         }},
        {"outside the groups",
         [](json& gltf) {
             gltf["nodes"].push_back({{"name", "camera"}, {"mesh", 0}});
             gltf["nodes"][FindProxyNode(gltf, s_RootName)]["children"].push_back(gltf["nodes"].size() - 1);
         }},
        {"no material", [](json& gltf) { gltf["materials"][0]["name"] = std::string(s_GrateName) + ".001"; }},
        {"alphaMode BLEND", [](json& gltf) { gltf["materials"][0]["alphaMode"] = s_BlendAlphaMode; }},
        {"has no ShadowProxy_Static",
         [](json& gltf) {
             auto& children = gltf["nodes"][FindProxyNode(gltf, s_RootName)]["children"];
             children.erase(std::find(children.begin(), children.end(), json(FindProxyNode(gltf, s_StaticName))));
         }},
        {"one element for each position", [](json& gltf) { gltf["accessors"][FindMaskedPrimitive(gltf)["attributes"][s_TexcoordAttribute].get<int>()]["count"] = 1; }},
        {"outside the min and max",
         [](json& gltf) {
             auto& positions     = gltf["accessors"][gltf["meshes"][0]["primitives"][0]["attributes"][s_PositionAttribute].get<int>()];
             positions["max"][0] = positions["min"][0];
         }},
        {"not whole triangles", [](json& gltf) { gltf["accessors"][gltf["meshes"][0]["primitives"][0]["indices"].get<int>()]["count"] = 0; }},
        {"cannot parse one of its primitives", [](json& gltf) { gltf["meshes"][0]["primitives"].push_back({{"mode", s_ModeTriangles}}); }},
        {"beyond what a float holds", [](json& gltf) { gltf["nodes"][FindProxyNode(gltf, s_StaticName)]["scale"] = {s_BeyondFloatScale, s_BeyondFloatScale, s_BeyondFloatScale}; }},
        {"not a tree", [](json& gltf) { AddNodeChain(gltf, MaxSceneDepth); }},
    };

    for (const auto& edit : edits)
    {
        auto invalid          = package;
        invalid[s_EditedPath] = EditProxy(proxy, edit.Edit);

        const auto run = RunCommand(invalid, ShadowProxyCommand::Adopt);

        if (!run.MessageHas(edit.szExpected))
            std::cerr << run.summary.szErrorMessage << '\n';

        Require(run.summary.error == ConversionError::InvalidShadowProxy && run.MessageHas(edit.szExpected) && run.written.empty(), "an invalid proxy is refused with the reason");
    }

    //A scene as deep as the world model's may be is a tree.
    auto deepest          = package;
    deepest[s_EditedPath] = EditProxy(proxy, [](json& gltf) { AddNodeChain(gltf, MaxSceneDepth - 1); });
    Require(RunCommand(deepest, ShadowProxyCommand::Adopt).summary.outcome == ShadowProxyOutcome::Adopted, "a scene MaxSceneDepth nodes deep is adopted");

    auto text          = package;
    text[s_EditedPath] = ToBytes(ParseGLB(proxy).gltf);
    const auto notGLB  = RunCommand(text, ShadowProxyCommand::Adopt);
    auto       missing = package;
    missing.erase(s_EditedPath);
    const auto notEdited = RunCommand(missing, ShadowProxyCommand::Adopt);
    Require(notGLB.summary.error == ConversionError::InvalidShadowProxy && notEdited.summary.error == ConversionError::InvalidShadowProxy, "a proxy that is not a GLB, or none, is refused");
}

//Requests and packages that cannot be worked on fail before anything is written.
static void TestPackageRequests()
{
    CTestWorld world;
    world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0)});

    const auto package = MakePackage(world);

    ShadowProxyRequestView escaping;
    escaping.szManifestPath = "../map.manifest.json";

    ShadowProxyRequestView negative;
    negative.thickness = -1;

    ShadowProxyRequestView reconcile;
    reconcile.command = ShadowProxyCommand::Reconcile;

    for (const auto& request : {escaping, negative, reconcile})
    {
        const auto run = RunCommand(package, request);
        Require(run.summary.error == ConversionError::InvalidRequest && run.written.empty(), "an invalid request fails");
    }

    ShadowProxyRequestView noReader;
    noReader.szManifestPath = s_ManifestPath;
    Require(UpdateShadowProxy(noReader).error == ConversionError::InvalidRequest, "a request without a reader fails");

    auto noManifest = package;
    noManifest.erase(s_ManifestPath);

    auto noWorld                = MakeManifest();
    noWorld["graph"][0]["role"] = "sky";

    Require(RunCommand(noManifest, ShadowProxyCommand::Rebuild).summary.error == ConversionError::InvalidPackage, "a missing manifest fails");
    Require(RunCommand(MakePackage(world, noWorld), ShadowProxyCommand::Rebuild).summary.error == ConversionError::InvalidPackage, "a manifest without a world model fails");

    auto nested     = MakeManifest();
    nested["graph"] = json::array({json{{"name", "Level"}, {"children", nested["graph"]}}});
    Require(RunCommand(MakePackage(world, nested), ShadowProxyCommand::Rebuild).summary.outcome == ShadowProxyOutcome::Generated, "a world node under another graph node is found");

    auto twice = MakeManifest();
    twice["graph"].push_back(twice["graph"][0]);
    Require(RunCommand(MakePackage(world, twice), ShadowProxyCommand::Rebuild).summary.error == ConversionError::InvalidPackage, "a manifest with two world models fails");
}

/*
====================
Hull check
====================
*/

//The test hull, from a BSP, with a root for each model: the world's and the prop's tree is solid below z = 0, before the
//wall and beyond it down to the ledge; the door's is solid above z = 0. The wall's plane is not axial, so that the
//planes are classified both ways.
static ShadowProxyHull MakeTestHull(const std::vector<std::int32_t>& headNodes = {s_FloorNode, s_FloorNode, s_CeilingNode})
{
    ShadowProxyHull hull;
    hull.source = ShadowProxyHullSource::BSP;
    hull.planes = {{{0, 0, 1}, 0, s_HullPlaneZ}, {{1, 0, 0}, s_HullWallX, s_HullPlaneAnyX}, {{0, 0, 1}, s_HullLedgeZ, s_HullPlaneZ}};

    //Each node's children: in front of its plane, then behind it.
    hull.nodes = {
        {s_FloorPlane, {GetBSPLeafChild(s_EmptyLeaf), s_WallNode}},
        {s_WallPlane, {s_LedgeNode, GetBSPLeafChild(s_SolidLeaf)}},
        {s_LedgePlane, {GetBSPLeafChild(s_SolidLeaf), GetBSPLeafChild(s_EmptyLeaf)}},
        {s_FloorPlane, {GetBSPLeafChild(s_SolidLeaf), GetBSPLeafChild(s_EmptyLeaf)}},
    };

    hull.leafContents = {BSPContentsSolid, s_EmptyContents};
    hull.headNodes    = headNodes;

    return hull;
}

//Writes value at offset of bytes, as the BSP stores it on a little-endian machine.
template <typename Value>
static void PutValue(std::vector<std::uint8_t>& bytes, std::size_t offset, Value value)
{
    std::memcpy(bytes.data() + offset, &value, sizeof(value));
}

//The plane lump of the hull, as the BSP stores it.
static std::vector<std::uint8_t> EncodePlanes(const ShadowProxyHull& hull)
{
    std::vector<std::uint8_t> bytes(hull.planes.size() * BSPPlaneBytes);

    for (std::size_t i = 0; i < hull.planes.size(); ++i)
    {
        const auto& plane  = hull.planes[i];
        auto        offset = i * BSPPlaneBytes;

        for (const auto value : {plane.normal.x, plane.normal.y, plane.normal.z, plane.dist})
        {
            PutValue(bytes, offset, value);
            offset += sizeof(value);
        }

        PutValue(bytes, offset, plane.type);
    }

    return bytes;
}

//The node lump of the hull, as the BSP stores it, without the nodes' bounds and faces.
static std::vector<std::uint8_t> EncodeNodes(const ShadowProxyHull& hull)
{
    std::vector<std::uint8_t> bytes(hull.nodes.size() * BSPNodeBytes);

    for (std::size_t i = 0; i < hull.nodes.size(); ++i)
    {
        PutValue(bytes, i * BSPNodeBytes, static_cast<std::int32_t>(hull.nodes[i].plane));

        for (std::size_t child = 0; child < BSPNodeChildren; ++child)
            PutValue(bytes, i * BSPNodeBytes + s_NodeChildrenOffset + child * sizeof(std::int16_t), static_cast<std::int16_t>(hull.nodes[i].children[child]));
    }

    return bytes;
}

//The leaf lump of the hull, as the BSP stores it, with the leaves' contents only.
static std::vector<std::uint8_t> EncodeLeaves(const ShadowProxyHull& hull)
{
    std::vector<std::uint8_t> bytes(hull.leafContents.size() * BSPLeafBytes);

    for (std::size_t i = 0; i < hull.leafContents.size(); ++i)
        PutValue(bytes, i * BSPLeafBytes, hull.leafContents[i]);

    return bytes;
}

//The description of a lump of the spatial data holding records of recordBytes, in a buffer view of the world.
static json AddHullLump(CTestWorld& world, const std::vector<std::uint8_t>& bytes, std::size_t recordBytes)
{
    return {{"byteLength", bytes.size()}, {"recordBytes", recordBytes}, {"count", bytes.size() / recordBytes}, {"bufferView", world.AddRawView(bytes)}};
}

//The collision data's models: the hull 0 root of each, the other hulls' roots left at 0.
static json MakeCollisionModels(const ShadowProxyHull& hull)
{
    json models = json::array();

    for (std::size_t model = 0; model < hull.headNodes.size(); ++model)
    {
        json headNodes = json::array({hull.headNodes[model]});

        while (headNodes.size() < BSPMaxHulls)
            headNodes.push_back(0);

        models.push_back({{"index", model}, {"headNodes", headNodes}});
    }

    return models;
}

//Embeds the hull in the world model as its spatial data of kind: collision with the roots of every model, or visibility
//with the world's root.
static void EmbedHull(CTestWorld& world, const ShadowProxyHull& hull, const char* szKind)
{
    json data             = {{"present", true}, {"encoding", s_SpatialEncoding}, {"formatVersion", s_SpatialFormatVersion}};
    data["lumps"]         = {{"planes", AddHullLump(world, EncodePlanes(hull), BSPPlaneBytes)}, {"nodes", AddHullLump(world, EncodeNodes(hull), BSPNodeBytes)}, {"leaves", AddHullLump(world, EncodeLeaves(hull), BSPLeafBytes)}};
    const bool bCollision = std::strcmp(szKind, s_CollisionData) == 0;

    if (bCollision)
        data["models"] = MakeCollisionModels(hull);
    else
        data["rootNode"] = hull.headNodes.front();

    world.Gltf()["asset"]["extras"]["goldsrc"]["spatialData"][szKind] = std::move(data);
}

//The spatial data of kind the world model embeds.
static json& SpatialData(CTestWorld& world, const char* szKind)
{
    return world.Gltf()["asset"]["extras"]["goldsrc"]["spatialData"][szKind];
}

//A world whose solids the test hull holds, but three of the map's: a floor beyond the wall, whose solid comes out below
//the ledge; one facing down, whose solid is above z = 0; one across the wall, whose second triangle reaches beyond it.
//A static prop (model 1) and a door (model 2) stand beyond the wall, their floors in solid space in their models'
//coordinates, the door's facing down.
static CTestWorld MakeHullWorld()
{
    TestPrimitive map;
    AddFloor(map, 0, 0, 0, s_QuadSize, s_InsideFace);
    AddFloor(map, s_PropOffset, s_DoorOffset, 0, s_QuadSize, s_BeyondWallFace);
    AddFloor(map, 0, s_DoorOffset, 0, s_QuadSize, s_FacingDownFace, false);

    //Its first triangle's center is before the wall, its second's beyond it.
    const double acrossX = s_HullWallX - s_QuadSize / 2;
    AddQuad(map, {acrossX + s_QuadSize, s_PropOffset + s_QuadSize, 0}, {acrossX, s_PropOffset + s_QuadSize, 0}, {acrossX, s_PropOffset, 0}, {acrossX + s_QuadSize, s_PropOffset, 0}, s_AcrossWallFace);

    TestPrimitive door;
    AddFloor(door, 0, 0, 0, s_QuadSize, 0, false);

    CTestWorld world;
    world.AddWorldMesh({map});

    const auto propMesh = world.AddMesh("model_1", {MakeFloor(0, 0, 0, s_QuadSize, 0)});
    const auto doorMesh = world.AddMesh("model_2", {door});
    world.SetModelMesh(s_PropModel, s_DefaultGeometry, propMesh);
    world.SetModelMesh(s_DoorModel, s_DefaultGeometry, doorMesh);
    world.AddBrushEntity(s_PropName, s_PropModel, BSPRenderFlagStaticProp, s_PropOffset, propMesh);
    world.AddBrushEntity("func_door", s_DoorModel, 0, s_DoorOffset, doorMesh);

    return world;
}

//A count of the report's hull check.
static std::uint64_t HullCount(const json& report, const char* szName)
{
    return report["hullCheck"][szName].get<std::uint64_t>();
}

//The map's three solids outside the hull's solid space are reported with their first sample outside it; the static
//prop's and the door's are checked in their models' coordinates and hold.
static void RequireHullWorldReport(const json& report, const char* szSource)
{
    const auto& check = report["hullCheck"];
    Require(check["source"] == szSource && !check.contains("problem"), "the report names the hull's source");
    Require(HullCount(report, "checkedPolygons") == s_HullWorldSolids && HullCount(report, "uncheckedPolygons") == 0, "every thickened polygon is checked");
    Require(HullCount(report, "checkedPolygons") == report["statistics"]["thickenedPolygons"].get<std::uint64_t>(), "the check covers the thickened polygons");
    Require(HullCount(report, "nonSolidPolygons") == s_HullNonSolidSolids && check["nonSolidFaces"].size() == s_HullNonSolidSolids, "the solids outside solid space are reported");

    const auto& faces      = check["nonSolidFaces"];
    const auto& beyondWall = faces[0];
    const auto& facingDown = faces[1];
    const auto& acrossWall = faces[2];
    Require(beyondWall["group"] == ShadowProxyStaticGroup && beyondWall["face"] == s_BeyondWallFace && beyondWall["contents"] == s_EmptyContents, "the floor beyond the wall is reported");
    Require(beyondWall["sample"][AxisZ] == -s_Thickness * s_HullSampleBack && beyondWall["thickness"] == s_Thickness, "below the ledge, at the back of its solid");
    Require(facingDown["face"] == s_FacingDownFace && facingDown["sample"][AxisZ] == s_Thickness * s_HullSampleMiddle, "the solid of a floor facing down is above it");
    Require(acrossWall["face"] == s_AcrossWallFace && acrossWall["sample"][AxisX].get<double>() > s_HullWallX, "the floor across the wall is reported by its second triangle");
}

//Classification as GoldSrc's: a point on a plane is in front of it, and points are classified in float.
static void TestHullContents()
{
    const auto   hull = MakeTestHull();
    std::int32_t contents{};

    Require(GetPointHullContents(hull, 0, {0, 0, 0}, contents) && contents == s_EmptyContents, "a point on a plane is in front of it");
    Require(GetPointHullContents(hull, 0, {s_PropOffset, 0, s_HullLedgeZ - s_BelowFloatSpacing}, contents) && contents == BSPContentsSolid, "a point is classified in float");
    Require(GetPointHullContents(hull, s_DoorModel, {0, 0, 1}, contents) && contents == BSPContentsSolid, "each model has its own tree");
    Require(!GetPointHullContents(hull, static_cast<std::uint32_t>(s_HullWorldModels), {0, 0, 0}, contents), "a model the hull does not have has no contents");
}

//The hull a conversion passes checks the thickened solids in each model's coordinates; without one none is checked.
static void TestHullCheck()
{
    const auto world = MakeHullWorld();

    const auto unchecked = Generate(world).report;
    Require(unchecked["hullCheck"]["source"] == s_HullSourceNone && HullCount(unchecked, "checkedPolygons") == 0, "without a hull nothing is checked");
    Require(HullCount(unchecked, "uncheckedPolygons") == s_HullWorldSolids && unchecked["hullCheck"]["nonSolidFaces"].empty(), "and every thickened polygon is unchecked");

    const auto hull = MakeTestHull();
    RequireHullWorldReport(Generate(world, s_DefaultParameters, &hull).report, s_HullSourceBSP);

    const auto noDoorRoot = MakeTestHull({s_FloorNode, s_FloorNode, BSPUnknownHeadNode});
    const auto doorReport = Generate(world, s_DefaultParameters, &noDoorRoot).report;
    Require(HullCount(doorReport, "checkedPolygons") == s_HullWorldSolids - 1 && HullCount(doorReport, "uncheckedPolygons") == 1, "a model without a root is not checked");

    const auto worldOnly = MakeTestHull({s_FloorNode});
    const auto onlyWorld = Generate(world, s_DefaultParameters, &worldOnly).report;
    Require(HullCount(onlyWorld, "checkedPolygons") == s_HullMapSolids && HullCount(onlyWorld, "uncheckedPolygons") == s_HullModelSolids, "models the hull does not have are not checked");
}

//Geometry an editor moved away from where the BSP has it is checked where it is now: the world's surface and the nodes
//below an entity are not undone, only the entity's own placement. A world surface outside the worldspawn's node is
//still the world's.
static void TestHullEditedWorld()
{
    const auto hull = MakeTestHull();

    auto movedWorld                                        = MakeHullWorld();
    movedWorld.Gltf()["nodes"][s_WorldNode]["translation"] = {0, 0, s_QuadSize};
    Require(HullCount(Generate(movedWorld, s_DefaultParameters, &hull).report, "nonSolidPolygons") == s_HullMapSolids, "a world surface moved up is outside solid space");

    auto movedProp = MakeHullWorld();

    for (auto& node : movedProp.Gltf()["nodes"])
    {
        if (node.value("name", "") == std::string(s_PropName) + "_surface")
            node["translation"] = {0, 0, s_QuadSize};
    }

    Require(HullCount(Generate(movedProp, s_DefaultParameters, &hull).report, "nonSolidPolygons") == s_HullNonSolidSolids + 1, "a static prop's mesh moved up within its entity is outside solid space");

    auto       reparented = MakeHullWorld();
    auto&      worldNode  = reparented.Gltf()["nodes"][s_WorldNode];
    const auto worldMesh  = worldNode["mesh"];
    worldNode.erase("mesh");
    reparented.AddNode({{"name", "world_surface"}, {"mesh", worldMesh}});
    RequireHullWorldReport(Generate(reparented, s_DefaultParameters, &hull).report, s_HullSourceBSP);
}

//The hull the world model embeds comes first, so that a rebuild checks what the conversion did: collision data, else
//visibility data, which has the world's root only. Data that cannot be used is reported and left for the next source.
static void TestHullFromWorldModel()
{
    const auto hull    = MakeTestHull();
    const auto noRoots = MakeTestHull({BSPUnknownHeadNode, BSPUnknownHeadNode, BSPUnknownHeadNode});

    auto embedded = MakeHullWorld();
    EmbedHull(embedded, hull, s_CollisionData);

    const auto conversion = BuildProxy(embedded);
    RequireHullWorldReport(json::parse(conversion.report), s_HullSourceWorld);
    Require(Generate(embedded, s_DefaultParameters, &noRoots).report == json::parse(conversion.report), "the embedded hull comes before the BSP's");

    const auto rebuild = RunCommand(MakePackage(embedded), ShadowProxyCommand::Rebuild);
    Require(rebuild.summary.outcome == ShadowProxyOutcome::Generated && rebuild.written.at(s_ReportPath) == ToBytes(conversion.report), "a rebuild writes the conversion's report");

    auto visibility = MakeHullWorld();
    EmbedHull(visibility, hull, s_VisibilityData);

    const auto visibilityReport = Generate(visibility).report;
    Require(visibilityReport["hullCheck"]["source"] == s_HullSourceWorld && HullCount(visibilityReport, "checkedPolygons") == s_HullMapSolids, "visibility data checks the world's solids");
    Require(HullCount(visibilityReport, "uncheckedPolygons") == s_HullModelSolids && HullCount(visibilityReport, "nonSolidPolygons") == s_HullNonSolidSolids, "and none of the brush models'");

    auto both = MakeHullWorld();
    EmbedHull(both, hull, s_CollisionData);
    EmbedHull(both, hull, s_VisibilityData);
    SpatialData(both, s_CollisionData)["models"][s_PropModel]["index"] = 0;

    const auto fallback = Generate(both).report;
    Require(fallback["hullCheck"]["source"] == s_HullSourceWorld && HullCount(fallback, "checkedPolygons") == s_HullMapSolids, "collision data naming a model twice leaves the visibility data");
    Require(!fallback["hullCheck"]["problem"].get<std::string>().empty(), "and is reported");

    //Data that is not what the converter writes leaves the BSP's hull, or none.
    auto cyclic                                       = MakeTestHull();
    cyclic.nodes[s_LedgeNode].children[BSPFrontChild] = s_FloorNode;

    auto notFinite           = MakeTestHull();
    notFinite.planes[0].dist = std::numeric_limits<float>::quiet_NaN();

    std::vector<CTestWorld> broken;

    for (const auto* pBroken : {&cyclic, &notFinite})
    {
        broken.push_back(MakeHullWorld());
        EmbedHull(broken.back(), *pBroken, s_CollisionData);
    }

    broken.push_back(MakeHullWorld());
    EmbedHull(broken.back(), hull, s_CollisionData);
    SpatialData(broken.back(), s_CollisionData)["formatVersion"] = s_SpatialFormatVersion + 1;

    broken.push_back(MakeHullWorld());
    EmbedHull(broken.back(), hull, s_CollisionData);
    SpatialData(broken.back(), s_CollisionData)["lumps"]["nodes"]["count"] = hull.nodes.size() + 1;

    for (const auto& brokenWorld : broken)
    {
        const auto check = Generate(brokenWorld, s_DefaultParameters, &hull).report["hullCheck"];
        Require(check["source"] == s_HullSourceBSP && !check["problem"].get<std::string>().empty(), "spatial data that cannot be used is reported, and the BSP's hull checks");
        Require(Generate(brokenWorld).report["hullCheck"]["source"] == s_HullSourceNone, "without a BSP nothing is checked");
    }

    //A rebuild of a world model without spatial data checks nothing.
    const auto plain       = RunCommand(MakePackage(MakeHullWorld()), ShadowProxyCommand::Rebuild);
    const auto plainReport = json::parse(plain.written.at(s_ReportPath));
    Require(plainReport["hullCheck"]["source"] == s_HullSourceNone && HullCount(plainReport, "uncheckedPolygons") == s_HullWorldSolids, "a rebuild without spatial data checks nothing");
}

//Reusing a populated hull across reads leaves no stale records or source: a failed read clears the whole hull.
static void TestHullReuse()
{
    auto hull = MakeTestHull();
    Require(!hull.planes.empty() && hull.source == ShadowProxyHullSource::BSP, "the test hull starts populated");

    auto broken = MakeHullWorld();
    EmbedHull(broken, hull, s_CollisionData);
    SpatialData(broken, s_CollisionData)["formatVersion"] = s_SpatialFormatVersion + 1;

    std::string problem;
    ReadShadowProxyHullFromWorldModel(LoadWorld(broken), hull, problem);

    Require(hull.source == ShadowProxyHullSource::None && hull.planes.empty() && hull.nodes.empty() && hull.leafContents.empty() && hull.headNodes.empty(),
            "a failed read clears a previously populated hull");
    Require(!problem.empty(), "and reports the unusable spatial data");
}

int main(int argc, char** argv)
{
    if (argc > 1)
        TestOutputDirectory() = argv[1];

    TestSingleSidedFloor();
    TestThinSolid();
    TestCoplanarMerge();
    TestMaskAdjacency();
    TestGroups();
    TestExclusions();
    TestFlippedNormal();
    TestWaterVolumeSurfaceIsNotOriented();
    TestChunks();
    TestCasterDigest();
    TestInvalidWorlds();
    TestOverlappingFaceRecords();
    TestMirroredEntity();
    TestSharedEdge();
    TestDeterminism();
    TestRebuildGenerates();
    TestRebuildParameters();
    TestRebuildKeepsEditedProxy();
    TestUnusableEntry();
    TestExternalBuffers();
    TestReconcile();
    TestOpenEdges();
    TestAdopt();
    TestPackageRequests();
    TestHullContents();
    TestHullCheck();
    TestHullEditedWorld();
    TestHullFromWorldModel();
    TestHullReuse();

    std::cout << "UtilGoldSrcAssetConverter shadow proxy tests passed\n";

    return EXIT_SUCCESS;
}
