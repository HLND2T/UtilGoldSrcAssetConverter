//Tests of the shadow proxy generator (docs/ShadowProxy.md) on small world models written as .gltf here, in the shape the
//converter gives them: the caster selection, the thickening, the report and casterDigest. The proxies are read back with
//the independent reader of GLBTestReader.h.
#include "GLBTestReader.h"

#include "BSPConverterInternal.h"
#include "ShadowProxy.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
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

//The relative error SignedVolume's sum of products may have.
constexpr double s_VolumeTolerance = 1e-9;

//A thickened quad: two triangles in front, two behind and two on each of its four sides.
constexpr std::size_t s_BoxTriangles  = 12;
constexpr std::size_t s_QuadTriangles = 2;

//A face record's columns as an asset names them, in an order other than the converter's.
const json s_FaceRecordFields = json::array({"texinfo", "face", "firstIndex", "indexCount"});

constexpr ShadowProxyParameters s_DefaultParameters{s_Thickness, s_ChunkSize};

constexpr char s_RootName[]        = "BSP_Root";
constexpr char s_StaticName[]      = "ShadowProxy_Static";
constexpr char s_BrushGroupName[]  = "ShadowProxy_Model_";
constexpr char s_MaskAlphaMode[]   = "MASK";
constexpr char s_BlendAlphaMode[]  = "BLEND";
constexpr char s_GrateName[]       = "{grate";
constexpr char s_FloorName[]       = "floor";
constexpr char s_PropName[]        = "func_wall_prop";
constexpr char s_DataURIPrefix[]   = "data:application/octet-stream;base64,";
constexpr char s_Base64Alphabet[]  = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
constexpr char s_DefaultGeometry[] = "surface";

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

    std::vector<std::uint8_t> Write() const
    {
        auto gltf       = m_Gltf;
        gltf["buffers"] = json::array({json{{"byteLength", m_Buffer.size()}, {"uri", s_DataURIPrefix + EncodeBase64(m_Buffer)}}});

        const auto text = gltf.dump();

        return {text.begin(), text.end()};
    }

private:
    json& Goldsrc()
    {
        return m_Gltf["asset"]["extras"]["goldsrc"];
    }

    template <typename T>
    int AddAccessor(const std::vector<T>& values, std::size_t components, int componentType, const char* szType, int target)
    {
        while (m_Buffer.size() % s_BufferAlignment)
            m_Buffer.push_back(0);

        const auto offset = m_Buffer.size();
        const auto bytes  = values.size() * sizeof(T);
        m_Buffer.resize(offset + bytes);
        std::memcpy(m_Buffer.data() + offset, values.data(), bytes);

        m_Gltf["bufferViews"].push_back({{"buffer", 0}, {"byteOffset", offset}, {"byteLength", bytes}, {"target", target}});
        m_Gltf["accessors"].push_back({{"bufferView", m_Gltf["bufferViews"].size() - 1}, {"componentType", componentType}, {"count", values.size() / components}, {"type", szType}});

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
    Require(LoadShadowProxyWorldModel(world.Write(), OutputFormat::GLTF, model, error), "the test world loads");

    return model;
}

static bool TryGenerate(const CTestWorld& world, const ShadowProxyParameters& parameters, ShadowProxyBuild& build, std::string& error)
{
    return BuildShadowProxy(LoadWorld(world), parameters, build, error);
}

struct Proxy
{
    Document proxy;
    json     report;
};

static Proxy Generate(const CTestWorld& world, const ShadowProxyParameters& parameters = s_DefaultParameters)
{
    ShadowProxyBuild build;
    std::string      error;

    if (!TryGenerate(world, parameters, build, error))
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

//Sky and water bound the solid but cast nothing; triggers, BLEND and primitives other than triangles are left out.
static void TestExclusions()
{
    CTestWorld world;
    const auto sky     = world.AddMaterial("sky", {{"extras", {{"goldsrc", {{"surfaceType", "sky"}}}}}});
    const auto trigger = world.AddMaterial("trigger_unlit", {{"extras", {{"goldsrc", {{"originalTextureName", "AAATRIGGER"}}}}}});
    const auto glass   = world.AddMaterial("glass", {{"alphaMode", s_BlendAlphaMode}});

    auto lines = MakeFloor(0, 0, 0, s_QuadSize, 3);
    lines.mode = s_ModeLines;
    lines.indices.resize(2 * 2);
    lines.faces.clear();

    world.AddWorldMesh({MakeFloor(0, 0, 0, s_QuadSize, 0), MakeFloor(s_FarAway, 0, 0, s_QuadSize, 1, trigger), MakeFloor(-s_FarAway, 0, 0, s_QuadSize, 2, glass), lines});

    const auto skyMesh = world.AddMesh("world_sky", {MakeFloor(0, 0, -s_StopperDistance, s_QuadSize, 4, sky)});
    world.SetModelMesh(0, "sky", skyMesh);
    world.AddNode({{"name", "world_sky"}, {"mesh", skyMesh}}, s_WorldNode);

    const auto proxy  = Generate(world);
    const auto bounds = GetBounds(NodeTriangles(proxy.proxy, ChunkName(0, 0, 0)));
    Require(SameVec3(bounds.min, {0, 0, -s_StopperDistance}) && SameVec3(bounds.max, {s_QuadSize, s_QuadSize, 0}), "sky bounds the solid and casts nothing");
    Require(Statistic(proxy, "opaquePrimitives") == 1 && Statistic(proxy, "staticChunks") == 1, "triggers, BLEND and lines are left out");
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
    TestChunks();
    TestCasterDigest();
    TestInvalidWorlds();
    TestOverlappingFaceRecords();
    TestMirroredEntity();
    TestSharedEdge();
    TestDeterminism();

    std::cout << "UtilGoldSrcAssetConverter shadow proxy tests passed\n";

    return EXIT_SUCCESS;
}
