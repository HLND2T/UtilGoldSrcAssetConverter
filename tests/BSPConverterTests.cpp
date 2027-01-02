//Tests of UtilGoldSrcAssetConverter's BSP conversion. The converted documents are read back by an independent reader
//(GLBTestReader.h: the GLB container and JSON parsed with nlohmann::json, accessors decoded by hand), so that
//extras.goldsrc and the binary data are checked as a custom runtime reader would see them. Every converted file is also written to the
//output directory given on the command line for the glTF-Validator and DiligentTools loader tests.
#include "BSPConverterTestFile.h"
#include "GoldSrcAssetConverterCore.h"
#include "BSPConverterInternal.h"
#include "BSPWaterTreeSplitter.h"
#include "ConversionCommon.h"
#include "PNGEncoder.h"
#include "PNGTestReader.h"
#include "ShadowProxy.h"
#include "TextureLights.h"
#include "GLBTestReader.h"
#include "TinyGLTF.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <type_traits>
#include <vector>

using namespace GoldSrcConverterTest;
using namespace GoldSrcAssetConverter;

using json = nlohmann::json;

//Tolerances of positions reconstructed through node transforms, and of unit vectors.
constexpr double s_PositionTolerance = 1e-3;
constexpr double s_UnitTolerance     = 1e-5;

//The primitive mode the converter writes.
constexpr int s_ModeTriangles = 4;

//The directory of the external images, beside the asset.
constexpr char s_ExternalImageDirectory[] = "textures/";

//Output layout of the test map maps/converter_test.bsp: the asset directory named after the resource, holding the asset,
//its images and its light probe directory, and the render manifest beside it.
constexpr char s_TestAssetDirectory[]   = "converter_test/";
constexpr char s_TestGLBPath[]          = "converter_test/converter_test.glb";
constexpr char s_TestGLTFPath[]         = "converter_test/converter_test.gltf";
constexpr char s_TestAreaLightPath[]    = "converter_test/converter_test.sh9/area-lights.json";
constexpr char s_TestLightProbeHeader[] = "converter_test/converter_test.sh9/runtime.json";
constexpr char s_TestLightProbeAtlas[]  = "converter_test/converter_test.sh9/atlas_rgba32f.bin";
constexpr char s_TestManifestPath[]     = "converter_test.manifest.json";
constexpr char s_TestShadowProxyPath[]  = "converter_test/converter_test.shadow.glb";
constexpr char s_TestShadowReportPath[] = "converter_test/converter_test.shadow.report.json";

static bool Near(const Vec3& a, const Vec3& b, double tolerance = s_PositionTolerance)
{
    return std::fabs(a.x - b.x) <= tolerance && std::fabs(a.y - b.y) <= tolerance && std::fabs(a.z - b.z) <= tolerance;
}

//Node of an entity, by its extras identity, -1 when it has none.
static int FindEntityNode(const Document& document, std::uint32_t entity)
{
    const auto& nodes = document.gltf["nodes"];

    for (std::size_t i = 0; i < nodes.size(); ++i)
    {
        const auto& extras = nodes[i].value("extras", json::object());

        if (extras.contains("goldsrc") && extras["goldsrc"].contains("entityIndex") && extras["goldsrc"]["entityIndex"] == static_cast<int>(entity))
            return static_cast<int>(i);
    }

    return -1;
}

static int FindChildMesh(const Document& document, int node)
{
    for (const auto& child : document.gltf["nodes"][node].value("children", json::array()))
    {
        const auto& childNode = document.gltf["nodes"][child.get<int>()];

        if (childNode.contains("mesh"))
            return childNode["mesh"].get<int>();
    }

    return -1;
}

//A conversion as the tests write it: the request with standard library callbacks, and what the test sinks collected.
//Without outputSink, the asset (the first file the converter writes) is kept in fileName and data, and the other files
//(images, area light descriptor, render manifest) in externalFiles.
using TestTextureResolver = std::function<bool(const TextureRequest& request, ResolvedTexture& texture)>;
using TestOutputSink      = std::function<bool(const char* szRelativePath, const std::uint8_t* pData, std::uint64_t bytes)>;

struct ConversionRequest
{
    BSPAssetView         asset;
    BSPConversionOptions options;
    TestTextureResolver  textureResolver;
    std::string          resourceName;
    std::string          sourcePath;
    TestOutputSink       outputSink;
    const char*          szGlassTextures{};
    const std::uint8_t*  pWaterNormalMap{};
    std::uint32_t        waterNormalMapBytes{};
    const char*          szSurfaceMaterials{};
};

//The image file of a request's water normal map (BSPConversionRequestView::pWaterNormalMap); none by default.
struct TestWaterNormalMap
{
    const std::uint8_t* pFile{};
    std::uint32_t       bytes{};
};

struct TestDiagnostic
{
    DiagnosticSeverity severity{DiagnosticSeverity::Warning};
    DiagnosticCode     code{DiagnosticCode::ConversionFailure};
    std::string        message;
};

struct TestOutputFile
{
    std::string               relativePath;
    std::vector<std::uint8_t> bytes;
};

struct ConversionResult
{
    bool                        bSuccess{};
    ConversionError             error{ConversionError::None};
    std::string                 errorMessage;
    std::uint32_t               warningCount{};
    std::vector<TestDiagnostic> warnings;
    std::string                 fileName;
    std::vector<std::uint8_t>   data;
    std::vector<TestOutputFile> externalFiles;
    ConversionStatistics        statistics;
    std::uint32_t               converterVersion{};
    std::uint32_t               extrasSchemaVersion{};
    std::string                 sourceHash;
    std::string                 textureHash;
    std::string                 cacheKey;
};

class CTestTextureResolver final : public ITextureResolver
{
public:
    explicit CTestTextureResolver(const TestTextureResolver& resolve) :
        m_Resolve(resolve)
    {
    }

    bool ResolveTexture(const TextureRequest& request, ResolvedTexture* pTexture) noexcept override
    {
        return m_Resolve(request, *pTexture);
    }

private:
    const TestTextureResolver& m_Resolve;
};

class CTestOutputSink final : public IConversionOutputSink
{
public:
    CTestOutputSink(const TestOutputSink& sink, ConversionResult& result) :
        m_Sink(sink), m_Result(result)
    {
    }

    bool WriteFile(const char* szRelativePath, const std::uint8_t* pData, std::uint64_t bytes) noexcept override
    {
        if (m_Sink)
            return m_Sink(szRelativePath, pData, bytes);

        std::vector<std::uint8_t> file(pData, pData + bytes);

        if (m_Result.fileName.empty())
        {
            m_Result.fileName = szRelativePath;
            m_Result.data     = std::move(file);
        }
        else
            m_Result.externalFiles.push_back({szRelativePath, std::move(file)});

        return true;
    }

private:
    const TestOutputSink& m_Sink;
    ConversionResult&     m_Result;
};

class CTestDiagnosticSink final : public IDiagnosticSink
{
public:
    explicit CTestDiagnosticSink(std::vector<TestDiagnostic>& diagnostics) :
        m_Diagnostics(diagnostics)
    {
    }

    void OnDiagnostic(const DiagnosticView& diagnostic) noexcept override
    {
        m_Diagnostics.push_back({diagnostic.severity, diagnostic.code, diagnostic.szMessage});
    }

private:
    std::vector<TestDiagnostic>& m_Diagnostics;
};

static ConversionResult ConvertRequest(const ConversionRequest& request)
{
    ConversionResult result;

    CTestTextureResolver resolver(request.textureResolver);
    CTestOutputSink      outputSink(request.outputSink, result);
    CTestDiagnosticSink  diagnosticSink(result.warnings);

    BSPConversionRequestView view;
    view.asset               = request.asset;
    view.options             = request.options;
    view.pTextureResolver    = request.textureResolver ? &resolver : nullptr;
    view.szResourceName      = request.resourceName.c_str();
    view.szSourcePath        = request.sourcePath.c_str();
    view.pOutputSink         = &outputSink;
    view.pDiagnosticSink     = &diagnosticSink;
    view.szGlassTextures     = request.szGlassTextures;
    view.pWaterNormalMap     = request.pWaterNormalMap;
    view.waterNormalMapBytes = request.waterNormalMapBytes;
    view.szSurfaceMaterials  = request.szSurfaceMaterials;

    const auto summary = ConvertBSP(view);

    result.bSuccess            = summary.error == ConversionError::None;
    result.error               = summary.error;
    result.errorMessage        = summary.szErrorMessage;
    result.warningCount        = summary.warningCount;
    result.statistics          = summary.statistics;
    result.converterVersion    = summary.converterVersion;
    result.extrasSchemaVersion = summary.extrasSchemaVersion;
    result.sourceHash          = summary.szSourceHash;
    result.textureHash         = summary.szTextureHash;
    result.cacheKey            = summary.szCacheKey;

    return result;
}

//Converts with the standard test resolver: floor2 and trigger as RGBA8 images, !water from a WAD, wall never
//resolved; floor and {grate fall back to their embedded pixels.
struct ConversionRun
{
    ConversionResult         result;
    std::vector<std::string> requested;
};

static const std::vector<std::uint8_t>& TestWAD()
{
    static const auto wad = MakeConverterTestWAD("!WATER", TestBSPTextureSize, TestBSPTextureSize);

    return wad;
}

constexpr std::uint8_t s_ResolvedTexel = 128;

static ConversionRun Convert(const std::vector<std::uint8_t>& file, const BSPConversionOptions& options, BSPLayout layout = BSPLayout::GoldSrc, const char* szGlassTextures = nullptr, TestWaterNormalMap waterNormalMap = {}, const char* szSurfaceMaterials = nullptr)
{
    static const std::vector<std::uint8_t> rgba(TestBSPTextureSize * TestBSPTextureSize * GoldSrcRender::RGBABytes, s_ResolvedTexel);

    ConversionRun run;

    ConversionRequest request;
    request.asset.szIdentifier  = "maps/converter_test.bsp";
    request.asset.pFile         = file.data();
    request.asset.fileBytes     = static_cast<std::uint32_t>(file.size());
    request.asset.layout        = layout;
    request.options             = options;
    request.sourcePath          = "maps/converter_test.bsp";
    request.szGlassTextures     = szGlassTextures;
    request.pWaterNormalMap     = waterNormalMap.pFile;
    request.waterNormalMapBytes = waterNormalMap.bytes;
    request.szSurfaceMaterials  = szSurfaceMaterials;

    request.textureResolver = [&run](const TextureRequest& textureRequest, ResolvedTexture& texture) {
        run.requested.push_back(textureRequest.szName);

        const std::string name = textureRequest.szName;

        if (textureRequest.kind == TextureKind::Miptex && (name == "floor2" || name == "trigger"))
        {
            texture.format    = ResolvedTextureFormat::RGBA8;
            texture.width     = TestBSPTextureSize;
            texture.height    = TestBSPTextureSize;
            texture.pData     = rgba.data();
            texture.dataBytes = rgba.size();
            return true;
        }

        if (textureRequest.kind == TextureKind::Miptex && name == "!water")
            return FindWAD3Texture(TestWAD().data(), TestWAD().size(), textureRequest.szName, &texture);

        return false;
    };

    run.result = ConvertRequest(request);

    return run;
}

static bool HasDiagnostic(const ConversionResult& result, DiagnosticCode code)
{
    return std::any_of(result.warnings.begin(), result.warnings.end(), [code](const TestDiagnostic& diagnostic) { return diagnostic.code == code; });
}

//Whether a diagnostic of the code has a message containing the text.
static bool HasDiagnosticSaying(const ConversionResult& result, DiagnosticCode code, const std::string& text)
{
    return std::any_of(result.warnings.begin(), result.warnings.end(), [&](const TestDiagnostic& diagnostic) {
        const bool bCode = diagnostic.code == code;
        const bool bText = diagnostic.message.find(text) != std::string::npos;
        return bCode && bText;
    });
}

//Face records of every primitive of a mesh, by face index, with the primitive they belong to.
struct FaceLocation
{
    std::size_t primitive{};
    json        record;
};

static std::multimap<std::uint32_t, FaceLocation> MeshFaces(const Document& document, int mesh)
{
    std::multimap<std::uint32_t, FaceLocation> faces;

    if (mesh < 0)
        return faces;

    const auto& primitives = document.gltf["meshes"][mesh]["primitives"];

    for (std::size_t i = 0; i < primitives.size(); ++i)
    {
        for (const auto& record : primitives[i]["extras"]["goldsrc"]["faces"])
            faces.insert({record[0].get<std::uint32_t>(), {i, record}});
    }

    return faces;
}

static int ModelMesh(const Document& document, std::uint32_t model, const char* szKind)
{
    return document.Goldsrc()["models"][model]["meshes"][szKind].get<int>();
}

//The structural rules every converted document must follow: valid references, triangle primitives with matching
//attribute counts, indices inside the vertices, unit normals, positions inside their bounds, one parent per node.
static void RequireValidDocument(const Document& document)
{
    const auto& gltf = document.gltf;

    Require(gltf["asset"]["version"] == "2.0", "glTF 2.0 asset");
    Require(gltf["scenes"].size() == 1 && gltf["scene"] == 0, "one default scene");

    NodeParents(document);

    for (const auto& mesh : gltf["meshes"])
    {
        for (const auto& primitive : mesh["primitives"])
        {
            Require(primitive.value("mode", s_ModeTriangles) == s_ModeTriangles, "triangle primitives");
            Require(primitive["material"].get<std::size_t>() < gltf["materials"].size(), "primitives reference a material");

            const auto& attributes = primitive["attributes"];
            const auto  positions  = ReadFloats(document, attributes["POSITION"].get<int>(), 3);
            const auto  normals    = ReadFloats(document, attributes["NORMAL"].get<int>(), 3);
            const auto  texcoords  = ReadFloats(document, attributes["TEXCOORD_0"].get<int>(), 2);
            const auto  vertices   = positions.size() / 3;

            Require(normals.size() == positions.size() && texcoords.size() / 2 == vertices, "attributes have one value per vertex");

            if (attributes.contains("TEXCOORD_1"))
                Require(ReadFloats(document, attributes["TEXCOORD_1"].get<int>(), 2).size() / 2 == vertices, "lightmap coordinates have one value per vertex");

            for (std::size_t i = 0; i < vertices; ++i)
            {
                const auto length = std::sqrt(normals[i * 3] * normals[i * 3] + normals[i * 3 + 1] * normals[i * 3 + 1] + normals[i * 3 + 2] * normals[i * 3 + 2]);
                Require(std::fabs(length - 1) < s_UnitTolerance, "normals are unit vectors");
            }

            const auto& position = gltf["accessors"][attributes["POSITION"].get<int>()];
            const auto  mins     = position["min"].get<std::vector<double>>();
            const auto  maxs     = position["max"].get<std::vector<double>>();

            for (std::size_t i = 0; i < positions.size(); ++i)
                Require(positions[i] >= mins[i % 3] && positions[i] <= maxs[i % 3], "positions lie inside their accessor bounds");

            const auto indices = ReadIndices(document, primitive["indices"].get<int>());
            Require(!indices.empty() && indices.size() % 3 == 0, "whole triangles");

            for (const auto index : indices)
                Require(index < vertices, "indices reference existing vertices");

            for (std::size_t i = 0; i < indices.size(); i += 3)
            {
                const auto a = indices[i] * 3;
                const auto b = indices[i + 1] * 3;
                const auto c = indices[i + 2] * 3;
                const Vec3 ab{static_cast<double>(positions[b]) - positions[a], static_cast<double>(positions[b + 1]) - positions[a + 1], static_cast<double>(positions[b + 2]) - positions[a + 2]};
                const Vec3 ac{static_cast<double>(positions[c]) - positions[a], static_cast<double>(positions[c + 1]) - positions[a + 1], static_cast<double>(positions[c + 2]) - positions[a + 2]};
                const Vec3 cross{ab.y * ac.z - ab.z * ac.y, ab.z * ac.x - ab.x * ac.z, ab.x * ac.y - ab.y * ac.x};

                Require(cross.x * cross.x + cross.y * cross.y + cross.z * cross.z > 0, "triangles have area");
                Require(cross.x * normals[a] + cross.y * normals[a + 1] + cross.z * normals[a + 2] >= 0, "triangle winding agrees with the exported face normal");
            }
        }
    }

    for (const auto& texture : gltf.value("textures", json::array()))
        Require(texture["source"].get<std::size_t>() < gltf["images"].size(), "textures reference an image");

    for (const auto& image : gltf.value("images", json::array()))
    {
        if (!image.contains("bufferView"))
            continue;

        std::size_t bytes{};
        const auto* pPNG = ViewBytes(document, image["bufferView"].get<int>(), bytes);

        Require(image["mimeType"] == "image/png" && ReadPNGChannels(pPNG, bytes), "embedded images are PNG files");
    }
}

static Document ConvertAndParse(const std::vector<std::uint8_t>& file, const BSPConversionOptions& options, ConversionRun& run, BSPLayout layout = BSPLayout::GoldSrc, const char* szGlassTextures = nullptr, TestWaterNormalMap waterNormalMap = {}, const char* szSurfaceMaterials = nullptr)
{
    run = Convert(file, options, layout, szGlassTextures, waterNormalMap, szSurfaceMaterials);
    Require(run.result.bSuccess && run.result.error == ConversionError::None, "the test BSP converts");

    auto document = ParseGLB(run.result.data);
    RequireValidDocument(document);

    tinygltf::TinyGLTF loader;
    loader.SetImageLoader([](tinygltf::Image*, const int, std::string*, std::string*, int, int, const unsigned char*, int, void*) { return true; }, nullptr);

    tinygltf::Model model;
    std::string     error;
    std::string     warning;
    Require(loader.LoadBinaryFromMemory(&model, &error, &warning, run.result.data.data(), static_cast<unsigned int>(run.result.data.size())), "tinygltf loads the GLB");

    return document;
}

//16.1 The world's drawn surfaces are model 0's geometry, every face of the model accounted for.
static void TestWorldGeometry()
{
    ConversionRun run;
    const auto    document = ConvertAndParse(MakeConverterTestBSP(), {}, run);
    WriteOutput("converter_default.glb", run.result.data);

    const auto surfaces = MeshFaces(document, ModelMesh(document, 0, "surface"));
    const auto sky      = MeshFaces(document, ModelMesh(document, 0, "sky"));
    const auto water    = MeshFaces(document, ModelMesh(document, 0, "water"));

    //floor, wall, {grate, floor2 and trigger are drawn; !water is water, sky is sky, face 5 is degenerate.
    for (const std::uint32_t face : {0u, 3u, 4u, 6u, 7u})
        Require(surfaces.count(face) == 1, "drawn faces are world geometry");

    Require(surfaces.size() == 5 && sky.size() == 1 && water.size() == 1, "each face exported once");
    Require(document.Goldsrc()["models"][0]["degenerateFaces"] == json::array({TestBSPDegenerateFace}), "the degenerate face is listed");
    Require(run.result.statistics.worldFaceCount == 7 && run.result.statistics.degenerateFaceCount == 2, "world face statistics");

    const auto worldNode = FindNode(document, "BSP_World");
    Require(worldNode >= 0 && document.gltf["nodes"][worldNode]["extras"]["goldsrc"]["entityIndex"] == ConverterTestWorldspawnEntity, "BSP_World is the worldspawn, which is not entity 0");
    Require(FindNode(document, "World_Geometry") >= 0 && FindNode(document, "World_Sky") >= 0 && FindNode(document, "World_Water") >= 0, "world mesh nodes");

    //Every vertex of the world's surfaces lies on the quad, as in the file.
    const auto& primitives = document.gltf["meshes"][ModelMesh(document, 0, "surface")]["primitives"];

    for (const auto& primitive : primitives)
    {
        const auto positions = ReadFloats(document, primitive["attributes"]["POSITION"].get<int>(), 3);

        for (std::size_t i = 0; i < positions.size(); i += 3)
            Require(positions[i + 2] == 0 && positions[i] >= 0 && positions[i] <= TestBSPQuadSize && positions[i + 1] >= 0 && positions[i + 1] <= TestBSPQuadSize, "world vertices keep the file's coordinates");
    }

    //The floor's diffuse coordinates are its texinfo's, divided by its 64x32 miptex.
    const auto& floor     = surfaces.find(0)->second;
    const auto& primitive = primitives[floor.primitive];
    const auto  positions = ReadFloats(document, primitive["attributes"]["POSITION"].get<int>(), 3);
    const auto  texcoords = ReadFloats(document, primitive["attributes"]["TEXCOORD_0"].get<int>(), 2);
    const auto  indices   = ReadIndices(document, primitive["indices"].get<int>());

    for (auto i = floor.record[1].get<std::uint32_t>(); i < floor.record[1].get<std::uint32_t>() + floor.record[2].get<std::uint32_t>(); ++i)
    {
        const auto vertex = indices[i];
        Require(texcoords[vertex * 2] == positions[vertex * 3] / TestBSPFloorWidth && texcoords[vertex * 2 + 1] == positions[vertex * 3 + 1] / TestBSPFloorHeight, "diffuse coordinates follow the texinfo");
    }
}

//glTF fronts agree with the face normal for either polygon order and either BSP plane side, for every geometry kind.
static void TestTriangleWinding()
{
    constexpr std::uint32_t s_QuadEdges      = 4;
    constexpr std::uint32_t s_FaceSideOffset = sizeof(std::uint16_t);

    for (const bool bBack : {false, true})
    {
        for (const bool bReverse : {false, true})
        {
            auto lumps = MakeConverterTestLumps();

            if (bReverse)
            {
                CBSPWriter surfEdges;

                for (std::int32_t edge = s_QuadEdges; edge > 0; --edge)
                    surfEdges.Int32(-edge);

                lumps[BSPSurfEdgeLump] = std::move(surfEdges.Bytes());
            }

            for (std::uint32_t face = 0; face < TestBSPFaceCount; ++face)
                PatchUInt16(lumps[BSPFaceLump], face * TestBSPFaceBytes + s_FaceSideOffset, bBack ? 1 : 0);

            ConversionRun run;
            const auto    document = ConvertAndParse(AssembleTestBSP(lumps), {}, run);
            const auto    name     = std::string("converter_winding_") + (bReverse ? "cw" : "ccw") + (bBack ? "_back.glb" : "_front.glb");
            WriteOutput(name, run.result.data);

            Require(run.result.statistics.skyFaceCount == 2 && run.result.statistics.waterFaceCount == 2, "winding checks cover world and brush sky and water");

            for (const auto& material : document.gltf["materials"])
                Require(material.value("doubleSided", false) == (material["extras"]["goldsrc"]["surfaceType"] == "water"), "only water is double sided; ordinary faces rely on correct winding");
        }
    }
}

//Triangles without area are left out (#2344 of HLND2T-DiligentGraphics): a vertex in the middle of the quad's first
//edge, as compilers leave where a neighboring face splits an edge, makes the first triangle of every fan collinear, and
//a sky face of only collinear corners loses all of its triangles.
static void TestZeroAreaTriangles()
{
    constexpr std::uint32_t s_QuadEdges           = 4;
    constexpr std::uint32_t s_QuadTriangleIndices = 6;
    constexpr std::uint32_t s_FaceFirstEdgeOffset = TestBSPFaceSideOffset + sizeof(std::int16_t);
    constexpr std::uint16_t s_SplitVertex         = 4;
    constexpr std::uint16_t s_SplitEdges[][2]     = {{0, s_SplitVertex}, {s_SplitVertex, 1}};
    constexpr std::int32_t  s_FirstSplitEdge      = 5;
    constexpr std::uint16_t s_SplitQuadFirstEdge  = 1;
    constexpr std::uint16_t s_SplitQuadEdges      = s_QuadEdges + 1;
    constexpr std::uint16_t s_CollinearFirstEdge  = 0;
    constexpr std::uint16_t s_CollinearFaceEdges  = 3;
    constexpr float         s_SplitVertexX        = TestBSPQuadSize / 2;

    auto lumps = MakeConverterTestLumps();

    CBSPWriter vertices;
    vertices.Vector(s_SplitVertexX, 0, 0);
    lumps[BSPVertexLump].insert(lumps[BSPVertexLump].end(), vertices.Bytes().begin(), vertices.Bytes().end());

    CBSPWriter edges;
    for (const auto& edge : s_SplitEdges)
    {
        edges.UInt16(edge[0]);
        edges.UInt16(edge[1]);
    }
    lumps[BSPEdgeLump].insert(lumps[BSPEdgeLump].end(), edges.Bytes().begin(), edges.Bytes().end());

    //Surfedge 0 runs from corner 1 back to corner 0, so that surfedges 0 to 2 are the collinear corners 1, 0 and the
    //split vertex; surfedges 1 to 5 are the quad with the split vertex after corner 0.
    CBSPWriter surfEdges;
    surfEdges.Int32(-1);
    surfEdges.Int32(s_FirstSplitEdge);
    surfEdges.Int32(s_FirstSplitEdge + 1);
    for (std::int32_t edge = 2; edge <= static_cast<std::int32_t>(s_QuadEdges); ++edge)
        surfEdges.Int32(edge);
    lumps[BSPSurfEdgeLump] = std::move(surfEdges.Bytes());

    //Every first edge is below 2^16, so patching the low half of the little-endian int32 sets it.
    for (std::uint32_t face = 0; face < TestBSPFaceCount; ++face)
    {
        if (face == TestBSPDegenerateFace)
            continue;

        const bool bCollinear = face == TestBSPSkyFace;
        PatchUInt16(lumps[BSPFaceLump], face * TestBSPFaceBytes + s_FaceFirstEdgeOffset, bCollinear ? s_CollinearFirstEdge : s_SplitQuadFirstEdge);
        PatchUInt16(lumps[BSPFaceLump], face * TestBSPFaceBytes + TestBSPFaceEdgesOffset, bCollinear ? s_CollinearFaceEdges : s_SplitQuadEdges);
    }

    //RequireValidDocument checks that every exported triangle has area.
    ConversionRun run;
    const auto    document = ConvertAndParse(AssembleTestBSP(lumps), {}, run);
    WriteOutput("converter_zero_area.glb", run.result.data);

    const auto surfaces = MeshFaces(document, ModelMesh(document, 0, "surface"));
    Require(surfaces.size() == 5, "the split quads are still drawn");

    for (const auto& [face, location] : surfaces)
        Require(location.record[2].get<std::uint32_t>() == s_QuadTriangleIndices, "a split quad keeps the two triangles with area");

    Require(ModelMesh(document, 0, "sky") < 0 && ModelMesh(document, ConverterTestSkyModel, "sky") < 0, "a primitive left without faces is not exported");
    Require(document.Goldsrc()["models"][0]["degenerateFaces"] == json::array({TestBSPSkyFace, TestBSPDegenerateFace}), "a face of collinear corners is degenerate");
}

//16.2 Sky faces become real triangles in the model that lists them: the world's and submodel 2's.
static void TestSkyGeometry()
{
    ConversionRun run;
    const auto    document = ConvertAndParse(MakeConverterTestBSP(), {}, run);

    Require(run.result.statistics.skyFaceCount == 2, "the sky face of the world and of submodel 2 are exported");

    for (const std::uint32_t model : {0u, ConverterTestSkyModel})
    {
        const auto mesh = ModelMesh(document, model, "sky");
        Require(mesh >= 0, "the model has a sky mesh");

        const auto faces = MeshFaces(document, mesh);
        Require(faces.size() == 1 && faces.count(TestBSPSkyFace) == 1, "the sky face keeps its face index");

        const auto& primitive = document.gltf["meshes"][mesh]["primitives"][0];
        const auto  positions = ReadFloats(document, primitive["attributes"]["POSITION"].get<int>(), 3);
        const auto  normals   = ReadFloats(document, primitive["attributes"]["NORMAL"].get<int>(), 3);
        const auto  indices   = ReadIndices(document, primitive["indices"].get<int>());

        Require(positions.size() == 12 && indices.size() == 6 && !primitive["attributes"].contains("TEXCOORD_1"), "a quad of two triangles without lightmap coordinates");
        Require(normals[2] == 1, "the sky keeps its plane normal");

        //The fan keeps the file's winding: (0,0) (64,0) (64,64) is counterclockwise seen from +z.
        Require(positions[3] == TestBSPQuadSize && positions[4] == 0 && positions[6] == TestBSPQuadSize && positions[7] == TestBSPQuadSize, "the sky keeps the corners in the file's order");

        const auto& material = document.gltf["materials"][primitive["material"].get<int>()];
        Require(material["extras"]["goldsrc"]["surfaceType"] == "sky" && material["extras"]["goldsrc"]["isGoldSrcSky"] == true, "the sky material is marked as GoldSrc sky");
        Require(material["extensions"].contains("KHR_materials_unlit") && !material["pbrMetallicRoughness"].contains("baseColorTexture"), "the sky material is an unlit placeholder");
    }

    Require(document.Goldsrc()["sky"]["skyname"] == "desert", "the worldspawn skyname is kept");
    Require(HasDiagnostic(run.result, DiagnosticCode::MissingSkyboxTexture), "missing skybox images are reported, the geometry kept");

    //Without sky geometry the faces are listed instead.
    BSPConversionOptions options;
    options.bPreserveSkyGeometry = false;

    ConversionRun noSkyRun;
    const auto    noSky = ConvertAndParse(MakeConverterTestBSP(), options, noSkyRun);
    Require(ModelMesh(noSky, 0, "sky") < 0 && noSky.Goldsrc()["models"][0]["omittedSkyFaces"] == json::array({TestBSPSkyFace}), "omitted sky faces are listed");
}

//Water surfaces are rebuilt from the face's edges as a fan (see ExtractBSPFace), not from BuildBSPWorld's 64-unit
//subdivision: their vertices are the face's own corners, and their texture coordinates come from the texinfo.
static void TestWaterFaceGeometry()
{
    ConversionRun run;
    const auto    document = ConvertAndParse(MakeConverterTestBSP(), {}, run);

    Require(run.result.statistics.waterFaceCount == 2, "the water face of the world and of submodel 3 are exported");

    constexpr float s_TurbulentTextureSize = 64;

    for (const std::uint32_t model : {0u, ConverterTestWaterModel})
    {
        const auto mesh = ModelMesh(document, model, "water");
        Require(mesh >= 0, "the model has a water mesh");

        const auto faces = MeshFaces(document, mesh);
        Require(faces.size() == 1 && faces.count(TestBSPWaterFace) == 1, "the water face keeps its face index");

        const auto& primitive = document.gltf["meshes"][mesh]["primitives"][0];
        const auto  positions = ReadFloats(document, primitive["attributes"]["POSITION"].get<int>(), 3);
        const auto  normals   = ReadFloats(document, primitive["attributes"]["NORMAL"].get<int>(), 3);
        const auto  texcoords = ReadFloats(document, primitive["attributes"]["TEXCOORD_0"].get<int>(), 2);
        const auto  indices   = ReadIndices(document, primitive["indices"].get<int>());

        Require(positions.size() == 12 && indices.size() == 6 && !primitive["attributes"].contains("TEXCOORD_1"), "a quad of two triangles without lightmap coordinates");
        Require(normals[2] == 1, "the water keeps its plane normal");

        //The fan keeps the file's winding: (0,0) (64,0) (64,64) is counterclockwise seen from +z.
        Require(positions[3] == TestBSPQuadSize && positions[4] == 0 && positions[6] == TestBSPQuadSize && positions[7] == TestBSPQuadSize, "the water keeps the corners in the file's order");

        //The texinfo coordinates divided by 64, though the water miptex is 16x16, as GoldSrc's EmitWaterPolys does.
        for (std::size_t i = 0; i < positions.size(); i += 3)
            Require(texcoords[(i / 3) * 2] == positions[i] / s_TurbulentTextureSize && texcoords[(i / 3) * 2 + 1] == positions[i + 1] / s_TurbulentTextureSize, "a liquid's texture repeats every 64 texels, whatever its size");
    }
}

//Sky box images: every texel of the six faces has its own color, red and green from its column and row, blue from its
//face, so that a sampled texel tells where it comes from.
constexpr std::uint32_t s_SkyImageSize   = 4;
constexpr std::uint8_t  s_SkyTexelStep   = 50;
constexpr std::uint8_t  s_SkyFaceStep    = 40;
constexpr std::uint32_t s_SkyFaceCount   = 6;
constexpr std::uint32_t s_SkyUpFace      = 4;
constexpr std::uint8_t  s_SkyOpaqueAlpha = std::numeric_limits<std::uint8_t>::max();
constexpr double        s_SkyHalfTexel   = 0.5;
//The engine's default sky box: faces sv_zmax (4096 by default) * 0.57735 away from the view.
constexpr double s_SkyFarDistance      = 4096;
constexpr double s_SkyBoxDistanceScale = 0.57735;
constexpr double s_SkyHalfExtent       = s_SkyFarDistance * s_SkyBoxDistanceScale;
constexpr char   s_TestSkyDDSPath[]    = "converter_test/converter_test.sky.dds";
//The default radiance of a white sky texel in the manifest's environment light.
constexpr float s_DefaultSkyRadianceScale = 2.0f;

static const char* const s_SkyFaceSuffixes[s_SkyFaceCount] = {"rt", "bk", "lf", "ft", "up", "dn"};

static std::vector<std::uint8_t> MakeSkyFaceImage(std::uint32_t face)
{
    std::vector<std::uint8_t> texels(s_SkyImageSize * s_SkyImageSize * GoldSrcRender::RGBABytes);

    for (std::uint32_t y = 0; y < s_SkyImageSize; ++y)
    {
        for (std::uint32_t x = 0; x < s_SkyImageSize; ++x)
        {
            auto* pTexel = texels.data() + (y * s_SkyImageSize + x) * GoldSrcRender::RGBABytes;
            pTexel[0]    = static_cast<std::uint8_t>(x * s_SkyTexelStep);
            pTexel[1]    = static_cast<std::uint8_t>(y * s_SkyTexelStep);
            pTexel[2]    = static_cast<std::uint8_t>((face + 1) * s_SkyFaceStep);
            pTexel[3]    = s_SkyOpaqueAlpha;
        }
    }

    return texels;
}

//The engine's sky box faces in GoldSrc axes, rt bk lf ft up dn, as GoldSrc draws them seen from inside the box: the
//axis a face faces, and the axes along which its image's columns and rows advance.
struct TestCubeFace
{
    Vec3 forward;
    Vec3 right;
    Vec3 down;
};

static const TestCubeFace s_TestSkyFaces[s_SkyFaceCount] = {
    {{1, 0, 0}, {0, -1, 0}, {0, 0, -1}},
    {{0, 1, 0}, {1, 0, 0}, {0, 0, -1}},
    {{-1, 0, 0}, {0, 1, 0}, {0, 0, -1}},
    {{0, -1, 0}, {-1, 0, 0}, {0, 0, -1}},
    {{0, 0, 1}, {0, -1, 0}, {1, 0, 0}},
    {{0, 0, -1}, {0, -1, 0}, {-1, 0, 0}}};

static double DotVec3(const Vec3& a, const Vec3& b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

//Converts with a resolver that serves the sky box faces of servedSky, except skippedFace, and records every request.
static ConversionRun ConvertWithSky(const std::vector<std::uint8_t>& file, const BSPConversionOptions& options, const std::string& servedSky, std::uint32_t skippedFace = s_SkyFaceCount)
{
    static std::vector<std::vector<std::uint8_t>> s_Images;

    if (s_Images.empty())
    {
        for (std::uint32_t face = 0; face < s_SkyFaceCount; ++face)
            s_Images.push_back(MakeSkyFaceImage(face));
    }

    ConversionRun run;

    ConversionRequest request;
    request.asset.szIdentifier = "maps/converter_test.bsp";
    request.asset.pFile        = file.data();
    request.asset.fileBytes    = static_cast<std::uint32_t>(file.size());
    request.options            = options;
    request.textureResolver    = [&](const TextureRequest& textureRequest, ResolvedTexture& texture) {
        run.requested.push_back(textureRequest.szName);

        for (std::uint32_t face = 0; face < s_SkyFaceCount; ++face)
        {
            if (textureRequest.kind != TextureKind::SkyboxFace || face == skippedFace || servedSky + s_SkyFaceSuffixes[face] != textureRequest.szName)
                continue;

            texture.format    = ResolvedTextureFormat::RGBA8;
            texture.width     = s_SkyImageSize;
            texture.height    = s_SkyImageSize;
            texture.pData     = s_Images[face].data();
            texture.dataBytes = s_Images[face].size();
            return true;
        }

        return false;
    };

    run.result = ConvertRequest(request);

    return run;
}

static const TestOutputFile* FindOutput(const ConversionResult& result, const std::string& relativePath)
{
    for (const auto& file : result.externalFiles)
    {
        if (file.relativePath == relativePath)
            return &file;
    }

    return nullptr;
}

//DDS cube map written by the converter: DDS_HEADER, then DDS_HEADER_DXT10, then the six faces of RGBA8 texels.
constexpr std::size_t   s_DDSMagicBytes   = 4;
constexpr std::size_t   s_DDSHeaderBytes  = 124;
constexpr std::size_t   s_DDSDX10Bytes    = 20;
constexpr std::size_t   s_DDSDataOffset   = s_DDSMagicBytes + s_DDSHeaderBytes + s_DDSDX10Bytes;
constexpr std::size_t   s_DDSWidthOffset  = 16;
constexpr std::size_t   s_DDSHeightOffset = 12;
constexpr std::size_t   s_DDSFourCCOffset = 84;
constexpr std::size_t   s_DDSCaps2Offset  = 112;
constexpr std::size_t   s_DDSFormatOffset = 128;
constexpr std::size_t   s_DDSMiscOffset   = 136;
constexpr std::uint32_t s_DDSMagic        = 0x20534444;
constexpr std::uint32_t s_DDSFourCCDX10   = 0x30315844;
constexpr std::uint32_t s_DDSCubeAllFaces = 0xFE00;
constexpr std::uint32_t s_DXGIRGBA8SRGB   = 29;
constexpr std::uint32_t s_D3D10MiscCube   = 0x4;

//The face and texel of a Direct3D cube map that a direction samples, with the major axis and face coordinates of the
//Direct3D specification (sc, tc and ma of each face), at the nearest texel.
static std::tuple<std::uint32_t, std::uint32_t, std::uint32_t> CubeMapTexel(const Vec3& direction, std::uint32_t size)
{
    const auto ax = std::fabs(direction.x);
    const auto ay = std::fabs(direction.y);
    const auto az = std::fabs(direction.z);

    std::uint32_t face{};
    double        sc{};
    double        tc{};
    double        ma{};

    if (ax >= ay && ax >= az)
    {
        face = direction.x > 0 ? 0 : 1;
        sc   = direction.x > 0 ? -direction.z : direction.z;
        tc   = -direction.y;
        ma   = ax;
    }
    else if (ay >= az)
    {
        face = direction.y > 0 ? 2 : 3;
        sc   = direction.x;
        tc   = direction.y > 0 ? direction.z : -direction.z;
        ma   = ay;
    }
    else
    {
        face = direction.z > 0 ? 4 : 5;
        sc   = direction.z > 0 ? direction.x : -direction.x;
        tc   = -direction.y;
        ma   = az;
    }

    const auto texel = [size](double coordinate) {
        return std::min(static_cast<std::uint32_t>((coordinate + 1) / 2 * size), size - 1);
    };

    return {face, texel(sc / ma), texel(tc / ma)};
}

//Every texel of every sky box face is found where a renderer sampling the cube map with the scene direction of its
//center looks: the GoldSrc direction (x, y, z) is (x, z, -y) in the scene.
static void RequireCubeMapShowsSky(const std::vector<std::uint8_t>& dds, std::uint32_t skippedFace)
{
    Require(dds.size() == s_DDSDataOffset + s_SkyFaceCount * s_SkyImageSize * s_SkyImageSize * GoldSrcRender::RGBABytes, "the cube map holds six faces of the images' size");
    Require(ReadUInt32(dds, 0) == s_DDSMagic && ReadUInt32(dds, s_DDSWidthOffset) == s_SkyImageSize && ReadUInt32(dds, s_DDSHeightOffset) == s_SkyImageSize, "a DDS file of the images' size");
    Require(ReadUInt32(dds, s_DDSFourCCOffset) == s_DDSFourCCDX10 && ReadUInt32(dds, s_DDSCaps2Offset) == s_DDSCubeAllFaces, "a DX10 cube map with every face");
    Require(ReadUInt32(dds, s_DDSFormatOffset) == s_DXGIRGBA8SRGB && ReadUInt32(dds, s_DDSMiscOffset) == s_D3D10MiscCube, "RGBA8 sRGB texels of a texture cube");

    for (std::uint32_t face = 0; face < s_SkyFaceCount; ++face)
    {
        const auto  image = MakeSkyFaceImage(face);
        const auto& axes  = s_TestSkyFaces[face];

        for (std::uint32_t y = 0; y < s_SkyImageSize; ++y)
        {
            for (std::uint32_t x = 0; x < s_SkyImageSize; ++x)
            {
                const auto s = (2.0 * x + 1) / s_SkyImageSize - 1;
                const auto t = (2.0 * y + 1) / s_SkyImageSize - 1;
                const Vec3 goldsrc{axes.forward.x + s * axes.right.x + t * axes.down.x, axes.forward.y + s * axes.right.y + t * axes.down.y, axes.forward.z + s * axes.right.z + t * axes.down.z};

                const auto [cubeFace, cubeX, cubeY] = CubeMapTexel({goldsrc.x, goldsrc.z, -goldsrc.y}, s_SkyImageSize);

                const auto* pCube   = dds.data() + s_DDSDataOffset + ((cubeFace * s_SkyImageSize + cubeY) * s_SkyImageSize + cubeX) * GoldSrcRender::RGBABytes;
                const auto* pSource = image.data() + (y * s_SkyImageSize + x) * GoldSrcRender::RGBABytes;
                const bool  bBlack  = face == skippedFace;

                for (std::uint32_t c = 0; c < GoldSrcRender::RGBABytes - 1; ++c)
                    Require(pCube[c] == (bBlack ? 0 : pSource[c]), "the cube map shows each sky box texel in its scene direction, a face without image black");
            }
        }
    }
}

//The Sky_Box mesh: a quad per face at the box's distance, seen from inside with its normal toward the center, whose
//texture coordinates follow the face's image axes half a texel inside its edges, and an unlit material showing the
//face's image (black without one), clamped to its edges.
static void RequireSkyBoxMesh(const Document& document, const json& sky, std::uint32_t skippedFace)
{
    const auto& gltf     = document.gltf;
    const auto& mesh     = gltf["meshes"][sky["box"]["mesh"].get<int>()];
    const auto& textures = sky["faceTextures"];
    const auto  inset    = s_SkyHalfTexel / s_SkyImageSize;
    const auto  texCoord = [inset](double coordinate) {
        return inset + (1 - 2 * inset) * (coordinate + 1) / 2;
    };

    Require(mesh["primitives"].size() == s_SkyFaceCount, "a primitive per face");

    for (std::uint32_t face = 0; face < s_SkyFaceCount; ++face)
    {
        const auto& primitive = mesh["primitives"][face];
        const auto& material  = gltf["materials"][primitive["material"].get<int>()];
        const auto& axes      = s_TestSkyFaces[face];
        const bool  bImage    = face != skippedFace;

        Require(material["extensions"].contains("KHR_materials_unlit") && material["extras"]["goldsrc"]["surfaceType"] == "skybox" && material["extras"]["goldsrc"]["skyFace"] == s_SkyFaceSuffixes[face], "an unlit sky box material per face");
        Require(material["extras"]["goldsrc"]["missingTexture"] == !bImage && (textures[face].get<int>() >= 0) == bImage, "faces without image are marked");

        if (bImage)
        {
            const auto& texture = gltf["textures"][material["pbrMetallicRoughness"]["baseColorTexture"]["index"].get<int>()];
            const auto& sampler = gltf["samplers"][texture["sampler"].get<int>()];
            Require(material["pbrMetallicRoughness"]["baseColorTexture"]["index"] == textures[face], "the material shows the face's texture");
            Require(sampler["wrapS"] == TINYGLTF_TEXTURE_WRAP_CLAMP_TO_EDGE && sampler["wrapT"] == TINYGLTF_TEXTURE_WRAP_CLAMP_TO_EDGE, "sky box images clamp to their edges");
        }
        else
            Require(!material["pbrMetallicRoughness"].contains("baseColorTexture") && material["pbrMetallicRoughness"]["baseColorFactor"] == json::array({0.0, 0.0, 0.0, 1.0}), "a face without image is black");

        const auto positions = ReadFloats(document, primitive["attributes"]["POSITION"].get<int>(), 3);
        const auto normals   = ReadFloats(document, primitive["attributes"]["NORMAL"].get<int>(), 3);
        const auto uvs       = ReadFloats(document, primitive["attributes"]["TEXCOORD_0"].get<int>(), 2);

        for (std::size_t v = 0; v < positions.size() / 3; ++v)
        {
            const Vec3 position{positions[v * 3], positions[v * 3 + 1], positions[v * 3 + 2]};
            const Vec3 normal{normals[v * 3], normals[v * 3 + 1], normals[v * 3 + 2]};

            Require(std::fabs(DotVec3(position, axes.forward) - s_SkyHalfExtent) < s_PositionTolerance && Near(normal, {-axes.forward.x, -axes.forward.y, -axes.forward.z}), "the face lies at the box's distance, facing the center");

            if (bImage)
            {
                Require(std::fabs(uvs[v * 2] - texCoord(DotVec3(position, axes.right) / s_SkyHalfExtent)) < s_UnitTolerance, "image columns follow the face's right axis");
                Require(std::fabs(uvs[v * 2 + 1] - texCoord(DotVec3(position, axes.down) / s_SkyHalfExtent)) < s_UnitTolerance, "image rows follow the face's down axis");
            }
        }
    }
}

static json OutputJSON(const ConversionResult& result, const std::string& relativePath);

static std::vector<std::uint8_t> MakeBSPWithWorldspawnSky(const std::string& skyField)
{
    static const std::string s_SkyField = "\"skyname\" \"desert\"\n";

    auto       entities = std::string(ConverterTestEntities);
    const auto position = entities.find(s_SkyField);
    Require(position != std::string::npos, "the test worldspawn names its sky");
    entities.replace(position, s_SkyField.size(), skyField);

    return AssembleTestBSP(MakeConverterTestLumps(entities.c_str()));
}

//The test BSP whose sky miptex is renamed, so that the map has no sky texture.
static std::vector<std::uint8_t> MakeBSPWithoutSkyTexture()
{
    static const std::uint8_t s_SkyName[] = {'s', 'k', 'y', 0};
    constexpr std::uint8_t    s_Renamed   = 'z';

    auto       file  = MakeConverterTestBSP();
    const auto first = std::search(file.begin(), file.end(), std::begin(s_SkyName), std::end(s_SkyName));
    Require(first != file.end() && std::search(first + 1, file.end(), std::begin(s_SkyName), std::end(s_SkyName)) == file.end(), "the test BSP names one sky miptex");
    first[1] = s_Renamed;

    return file;
}

//The sky box of a map with sky faces: the images the engine loads and their cube map, which the render manifest names
//as its environment light, and on request the Sky_Box node.
static void TestSkyBox()
{
    const auto file = MakeConverterTestBSP();
    const auto run  = ConvertWithSky(file, {}, "desert");
    Require(run.result.bSuccess && !HasDiagnostic(run.result, DiagnosticCode::MissingSkyboxTexture), "the test BSP converts with every sky image");

    auto document = ParseGLB(run.result.data);
    RequireValidDocument(document);

    const auto& sky = document.Goldsrc()["sky"];
    Require(sky["skyname"] == "desert" && sky["imageSkyname"] == "desert" && sky["faceOrder"] == json(s_SkyFaceSuffixes), "the sky names its images and their order");
    Require(sky["environmentMap"] == "converter_test.sky.dds" && sky["faceTextures"].size() == s_SkyFaceCount, "the sky names its cube map and images");
    Require(FindNode(document, "Sky_Box") < 0 && !sky.contains("box"), "the Sky_Box node is only exported on request");

    //With the geometry, the Sky_Box node shows the images around the map; the cube map is the same.
    BSPConversionOptions geometry;
    geometry.bExportSkyBoxGeometry = true;

    const auto geometryRun      = ConvertWithSky(file, geometry, "desert");
    auto       geometryDocument = ParseGLB(geometryRun.result.data);
    RequireValidDocument(geometryDocument);

    const auto& geometrySky = geometryDocument.Goldsrc()["sky"];
    Require(geometrySky["box"]["halfExtent"].get<double>() == s_SkyHalfExtent && geometrySky["environmentMap"] == sky["environmentMap"], "the sky describes its box and cube map");

    const auto node = FindNode(geometryDocument, "Sky_Box");
    Require(node == geometrySky["box"]["node"].get<int>() && NodeParents(geometryDocument)[node] == FindNode(geometryDocument, "BSP_Root"), "the Sky_Box node is a child of BSP_Root, outside the world");
    Require(geometryDocument.gltf["nodes"][node]["mesh"] == geometrySky["box"]["mesh"], "the node shows the box mesh");
    RequireSkyBoxMesh(geometryDocument, geometrySky, s_SkyFaceCount);
    Require(geometryRun.result.statistics.meshCount == run.result.statistics.meshCount + 1 && geometryRun.result.cacheKey != run.result.cacheKey, "the box adds a mesh and changes the cache key");
    Require(FindOutput(geometryRun.result, s_TestSkyDDSPath)->bytes == FindOutput(run.result, s_TestSkyDDSPath)->bytes, "the box leaves the cube map alone");

    const auto* pDDS = FindOutput(run.result, s_TestSkyDDSPath);
    Require(pDDS, "the cube map is written in the asset directory");
    RequireCubeMapShowsSky(pDDS->bytes, s_SkyFaceCount);

    const auto ddsOrder  = pDDS - run.result.externalFiles.data();
    const auto areaOrder = FindOutput(run.result, s_TestAreaLightPath) - run.result.externalFiles.data();
    Require(ddsOrder < areaOrder, "the cube map is written before the area light descriptor");

    const auto manifest = OutputJSON(run.result, s_TestManifestPath);
    const json expectedSky{{"name", "Sky"}, {"type", "EnvironmentLight"}, {"path", s_TestSkyDDSPath}, {"radianceScale", json::array({s_DefaultSkyRadianceScale, s_DefaultSkyRadianceScale, s_DefaultSkyRadianceScale})}};
    Require(manifest["graph"].size() == 2 && manifest["graph"][1] == expectedSky, "the manifest's environment light is the sky's cube map");

    WriteOutput("converter_skybox.glb", geometryRun.result.data);
    WriteOutput("converter_skybox.sky.dds", pDDS->bytes);

    //A face without image is black; the others are kept.
    const auto missing = ConvertWithSky(file, geometry, "desert", s_SkyUpFace);
    Require(missing.result.bSuccess && HasDiagnostic(missing.result, DiagnosticCode::MissingSkyboxTexture), "a missing face is reported");
    const auto missingDocument = ParseGLB(missing.result.data);
    RequireSkyBoxMesh(missingDocument, missingDocument.Goldsrc()["sky"], s_SkyUpFace);
    RequireCubeMapShowsSky(FindOutput(missing.result, s_TestSkyDDSPath)->bytes, s_SkyUpFace);

    //A sky none of whose images loads falls back to desert, as does a worldspawn without skyname.
    const auto fallback    = ConvertWithSky(MakeBSPWithWorldspawnSky("\"skyname\" \"nosuch\"\n"), {}, "desert");
    const auto fallbackSky = ParseGLB(fallback.result.data).Goldsrc()["sky"];
    Require(fallbackSky["skyname"] == "nosuch" && fallbackSky["imageSkyname"] == "desert" && fallbackSky.contains("environmentMap"), "an unloadable sky falls back to desert");
    Require(std::count(fallback.requested.begin(), fallback.requested.end(), "nosuchrt") == 1 && std::count(fallback.requested.begin(), fallback.requested.end(), "desertrt") == 1, "both skies are requested");

    const auto unnamed = ConvertWithSky(MakeBSPWithWorldspawnSky(""), {}, "desert");
    Require(ParseGLB(unnamed.result.data).Goldsrc()["sky"]["skyname"] == "desert", "a worldspawn without skyname shows desert");

    //Without the cube map, the images are kept but neither cube map nor environment light is exported.
    BSPConversionOptions noEnvironmentMap;
    noEnvironmentMap.bExportSkyEnvironmentMap = false;

    const auto noEnvironmentMapRun = ConvertWithSky(file, noEnvironmentMap, "desert");
    const auto noEnvironmentMapSky = ParseGLB(noEnvironmentMapRun.result.data).Goldsrc()["sky"];
    Require(!noEnvironmentMapSky.contains("environmentMap") && !noEnvironmentMapSky.contains("box") && noEnvironmentMapSky.contains("faceTextures"), "the option leaves the cube map out");
    Require(!FindOutput(noEnvironmentMapRun.result, s_TestSkyDDSPath) && OutputJSON(noEnvironmentMapRun.result, s_TestManifestPath)["graph"].size() == 1 && noEnvironmentMapRun.result.cacheKey != run.result.cacheKey, "no cube map or environment light, another cache key");

    //The two options are independent: the box alone writes no cube map.
    noEnvironmentMap.bExportSkyBoxGeometry = true;

    const auto boxOnlyRun      = ConvertWithSky(file, noEnvironmentMap, "desert");
    const auto boxOnlyDocument = ParseGLB(boxOnlyRun.result.data);
    Require(FindNode(boxOnlyDocument, "Sky_Box") >= 0 && boxOnlyDocument.Goldsrc()["sky"].contains("box") && !boxOnlyDocument.Goldsrc()["sky"].contains("environmentMap"), "the box is exported without the cube map");
    Require(!FindOutput(boxOnlyRun.result, s_TestSkyDDSPath) && OutputJSON(boxOnlyRun.result, s_TestManifestPath)["graph"].size() == 1, "the box alone is no environment light");

    BSPConversionOptions brighter;
    brighter.skyRadianceScale = 2.5f;

    const auto brighterRun = ConvertWithSky(file, brighter, "desert");
    Require(OutputJSON(brighterRun.result, s_TestManifestPath)["graph"][1]["radianceScale"] == json::array({2.5, 2.5, 2.5}) && brighterRun.result.cacheKey != run.result.cacheKey, "the radiance scale reaches the environment light and the cache key");
    Require(brighterRun.result.data == run.result.data, "the radiance scale leaves the asset alone");

    brighter.skyRadianceScale = -1;
    Require(ConvertWithSky(file, brighter, "desert").result.error == ConversionError::InvalidRequest, "a negative sky radiance scale is rejected");

    //A map without sky texture has no sky box, and no sky image is requested.
    const auto noSkyTexture = ConvertWithSky(MakeBSPWithoutSkyTexture(), {}, "desert");
    const auto noSkySky     = ParseGLB(noSkyTexture.result.data).Goldsrc()["sky"];
    Require(noSkySky["skyname"] == "desert" && !noSkySky.contains("faceTextures") && !noSkySky.contains("box") && !noSkySky.contains("environmentMap"), "a map without sky texture keeps only its skyname");
    Require(std::count(noSkyTexture.requested.begin(), noSkyTexture.requested.end(), "desertrt") == 0 && !FindOutput(noSkyTexture.result, s_TestSkyDDSPath), "no sky image is requested");
}

//16.3 / 16.4 / 16.5 Every entity has a node; brush entities share their submodel's meshes.
static void TestEntityNodes()
{
    ConversionRun run;
    const auto    document = ConvertAndParse(MakeConverterTestBSP(), {}, run);

    for (std::uint32_t entity = 0; entity < ConverterTestEntityCount; ++entity)
        Require(FindEntityNode(document, entity) >= 0, "every entity has a node");

    const auto brushGroup = FindNode(document, "Brush_Entities");
    const auto pointGroup = FindNode(document, "Point_Entities");
    const auto parents    = NodeParents(document);

    for (const auto entity : {ConverterTestTankEntity, ConverterTestDoorEntity, ConverterTestButtonEntity, ConverterTestSharedEntity})
        Require(parents[FindEntityNode(document, entity)] == brushGroup, "brush entities are under Brush_Entities");

    for (const auto entity : {ConverterTestPlayerEntity, ConverterTestLightEntity, ConverterTestInvalidEntity, ConverterTestSpriteEntity, ConverterTestPathEntity})
    {
        const auto node = FindEntityNode(document, entity);
        Require(parents[node] == pointGroup && FindChildMesh(document, node) < 0 && !document.gltf["nodes"][node].contains("mesh"), "point entities are nodes without mesh");
    }

    Require(document.gltf["nodes"][FindEntityNode(document, ConverterTestTankEntity)]["name"] == "ent_0000_func_tank", "node names show the entity index and class");
    Require(run.result.statistics.brushEntityNodeCount == 4 && run.result.statistics.pointEntityNodeCount == 5 && run.result.statistics.entityCount == ConverterTestEntityCount, "entity node statistics");

    //Entities 0 and 4 show model 1: one mesh, two nodes with their own transforms.
    const auto tank   = FindEntityNode(document, ConverterTestTankEntity);
    const auto shared = FindEntityNode(document, ConverterTestSharedEntity);
    const auto mesh   = FindChildMesh(document, tank);

    Require(mesh >= 0 && mesh == FindChildMesh(document, shared) && mesh == ModelMesh(document, ConverterTestSharedModel, "surface"), "brush entities of one model share its mesh");
    Require(document.gltf["nodes"][tank]["translation"] != document.gltf["nodes"][shared]["translation"], "the sharing nodes keep their own transforms");
    Require(document.Goldsrc()["models"][ConverterTestSharedModel]["entities"] == json::array({ConverterTestTankEntity, ConverterTestSharedEntity}), "the model lists the entities showing it");

    //The door, button and tank show models 2, 3 and 1; the door's model also has a sky mesh, the button's water.
    Require(FindChildMesh(document, FindEntityNode(document, ConverterTestDoorEntity)) == ModelMesh(document, ConverterTestSkyModel, "surface"), "the door shows model 2");
    Require(ModelMesh(document, ConverterTestWaterModel, "water") >= 0, "submodel water stays with its submodel");

    //Model 4 is shown by no entity: its mesh stays in the document, out of the scene, and is reported.
    const auto unused = ModelMesh(document, ConverterTestUnusedModel, "surface");
    Require(unused >= 0 && run.result.statistics.unreferencedSubmodelCount == 1 && HasDiagnostic(run.result, DiagnosticCode::UnreferencedSubmodel), "unreferenced submodels are kept and reported");
    Require(document.Goldsrc()["models"][ConverterTestUnusedModel]["entities"] == json::array(), "an unreferenced model lists no entities, as an empty array");

    for (const auto& node : document.gltf["nodes"])
        Require(node.value("mesh", -1) != unused, "no node shows the unreferenced submodel");

    //Entity 7 references *7 of a five-model file: reported, kept as a point entity.
    Require(HasDiagnostic(run.result, DiagnosticCode::InvalidModelReference), "invalid model references are reported");
    Require(document.gltf["nodes"][FindEntityNode(document, ConverterTestInvalidEntity)]["extras"]["goldsrc"]["modelKind"] == "invalid", "the invalid reference is marked");
    Require(document.gltf["nodes"][FindEntityNode(document, ConverterTestSpriteEntity)]["extras"]["goldsrc"]["originalModelString"] == "sprites/glow01.spr", "external model paths are kept");
}

//9.x Key values are kept in order with duplicates, unknown keys and non-UTF-8 text.
static void TestEntityKeyValues()
{
    ConversionRun run;
    const auto    document = ConvertAndParse(MakeConverterTestBSP(), {}, run);

    const auto& world     = document.gltf["nodes"][FindNode(document, "BSP_World")]["extras"]["goldsrc"];
    const auto& keyValues = world["keyvalues"];

    Require(world["classname"] == "worldspawn" && world["bspModelIndex"] == 0, "worldspawn identity");
    Require(keyValues.size() == 7 && keyValues[0] == json::array({"classname", "worldspawn"}) && keyValues[1] == json::array({"wad", "\\valve\\halflife.wad"}), "key values in file order");
    Require(keyValues[3] == json::array({"message", "caf\xC3\xA9", "latin1"}), "non-UTF-8 text is decoded as Latin-1 and marked");
    Require(keyValues[4] == json::array({"_note", "first"}) && keyValues[5] == json::array({"_note", "second"}), "duplicate keys are kept");
    Require(keyValues[6] == json::array({"custom_key", "custom value"}), "unknown keys are kept");
    Require(HasDiagnostic(run.result, DiagnosticCode::NonUTF8Text), "non-UTF-8 text is reported");
    Require(run.result.warnings.size() == run.result.warningCount, "the sink sees every diagnostic");

    const auto& door = document.gltf["nodes"][FindEntityNode(document, ConverterTestDoorEntity)]["extras"]["goldsrc"];
    Require(door["entityIndex"] == ConverterTestDoorEntity && door["classname"] == "func_door" && door["originalModelString"] == "*2" && door["bspModelIndex"] == 2, "brush entity identity");
    Require(door["originalOrigin"] == json::array({10.0, 0.0, 0.0}) && door["originalAngles"] == json::array({0.0, 90.0, 0.0}), "original origin and angles");

    const auto& tank = document.gltf["nodes"][FindEntityNode(document, ConverterTestTankEntity)]["extras"]["goldsrc"];
    Require(tank["render"]["rendermode"] == 4 && tank["render"]["renderamt"] == 200, "render properties");

    //"angle" turns into angles as ED_ParseEntity does: a yaw, or -1 for straight up.
    const auto& player = document.gltf["nodes"][FindEntityNode(document, ConverterTestPlayerEntity)]["extras"]["goldsrc"];
    const auto& path   = document.gltf["nodes"][FindEntityNode(document, ConverterTestPathEntity)]["extras"]["goldsrc"];
    Require(player["originalAngles"] == json::array({0.0, 45.0, 0.0}) && path["originalAngles"] == json::array({-90.0, 0.0, 0.0}), "the angle key");

    //Without key values, the identity remains.
    BSPConversionOptions options;
    options.bPreserveEntityKeyValues = false;

    ConversionRun noKeysRun;
    const auto    noKeys = ConvertAndParse(MakeConverterTestBSP(), options, noKeysRun);
    const auto&   bare   = noKeys.gltf["nodes"][FindEntityNode(noKeys, ConverterTestDoorEntity)]["extras"]["goldsrc"];
    Require(!bare.contains("keyvalues") && bare["entityIndex"] == ConverterTestDoorEntity, "identity without key values");
}

//GoldSrc's rotation of angles (pitch, yaw, roll): yaw about z, pitch about y, roll about x (R_GetEntityTransform).
static Vec3 RotateGoldSrc(const Vec3& angles, const Vec3& v)
{
    constexpr double s_DegreesToRadians = 3.14159265358979323846 / 180.0;

    auto rotate = [](double angle, int axis, const Vec3& p) -> Vec3 {
        const auto c = std::cos(angle);
        const auto s = std::sin(angle);

        if (axis == 2)
            return {c * p.x - s * p.y, s * p.x + c * p.y, p.z};

        if (axis == 1)
            return {c * p.x + s * p.z, p.y, -s * p.x + c * p.z};

        return {p.x, c * p.y - s * p.z, s * p.y + c * p.z};
    };

    //Matrix Rz * Ry * Rx applied to v: roll first.
    auto p = rotate(angles.z * s_DegreesToRadians, 0, v);
    p      = rotate(angles.x * s_DegreesToRadians, 1, p);

    return rotate(angles.y * s_DegreesToRadians, 2, p);
}

//GoldSrc to glTF coordinates as the root node converts them: (x, y, z) -> (x, z, -y), then the scale.
static Vec3 ToGLTF(const Vec3& v, double scale)
{
    return {v.x * scale, v.z * scale, -v.y * scale};
}

//16.6 Converted vertices reach the same world position as GoldSrc places them.
static void TestTransforms()
{
    constexpr float s_Scale = 0.0254f;

    BSPConversionOptions options;
    options.scaleFactor = s_Scale;

    ConversionRun run;
    const auto    document = ConvertAndParse(MakeConverterTestBSP(), options, run);

    struct Expectation
    {
        std::uint32_t entity;
        Vec3          origin;
        Vec3          angles;
    };

    //The tank rotates by its angles; the door's angles are its movement direction (SetMovedir), so it is unrotated.
    const Expectation expectations[] = {
        {ConverterTestTankEntity, {100, 200, 300}, {10, 90, 30}},
        {ConverterTestSharedEntity, {-50, 0, 0}, {0, 0, 0}},
        {ConverterTestDoorEntity, {10, 0, 0}, {0, 0, 0}},
        {ConverterTestButtonEntity, {0, 0, 0}, {0, 0, 0}},
    };

    for (const auto& expectation : expectations)
    {
        const auto entityNode = FindEntityNode(document, expectation.entity);

        for (const auto& child : document.gltf["nodes"][entityNode]["children"])
        {
            const auto  meshNode  = child.get<int>();
            const auto  global    = GlobalMatrix(document, meshNode);
            const auto& mesh      = document.gltf["meshes"][document.gltf["nodes"][meshNode]["mesh"].get<int>()];
            const auto  positions = ReadFloats(document, mesh["primitives"][0]["attributes"]["POSITION"].get<int>(), 3);

            for (std::size_t i = 0; i < positions.size(); i += 3)
            {
                const Vec3 source{positions[i], positions[i + 1], positions[i + 2]};
                const auto rotated = RotateGoldSrc(expectation.angles, source);
                const Vec3 world{rotated.x + expectation.origin.x, rotated.y + expectation.origin.y, rotated.z + expectation.origin.z};

                Require(Near(Transform(global, source), ToGLTF(world, s_Scale), s_PositionTolerance * s_Scale), "converted vertices reach GoldSrc's world position");
            }
        }
    }

    const auto& door = document.gltf["nodes"][FindEntityNode(document, ConverterTestDoorEntity)];
    Require(!door.contains("rotation") && door["extras"]["goldsrc"]["angleUsage"] == "moveDirection", "move direction angles do not rotate");

    //Point entities are placed by their origin too; the world is not moved.
    const auto player = FindEntityNode(document, ConverterTestPlayerEntity);
    Require(Near(Transform(GlobalMatrix(document, player), {0, 0, 0}), ToGLTF({1, 2, 3}, s_Scale), s_PositionTolerance * s_Scale), "point entities are placed by their origin");
    Require(Near(Transform(GlobalMatrix(document, FindNode(document, "World_Geometry")), {1, 2, 3}), ToGLTF({1, 2, 3}, s_Scale), s_PositionTolerance * s_Scale), "the world keeps its coordinates");
    Require(document.Goldsrc()["unitScale"].get<double>() == static_cast<double>(s_Scale) && document.Goldsrc()["coordinateSystem"] == "GoldSrc_Z_UP", "coordinate metadata");
}

//16.7 Lightmaps keep their layers, placement and lightstyles.
static void TestLightmaps()
{
    ConversionRun run;
    const auto    document = ConvertAndParse(MakeConverterTestBSP(), {}, run);

    const auto& lightmaps = document.Goldsrc()["lightmaps"];
    Require(lightmaps["present"] == true && lightmaps["texCoord"] == 1 && lightmaps["layers"].size() == 2, "the two used lightstyle layers are exported");
    Require(run.result.statistics.lightmapCount == 2 && run.result.statistics.lightmapPageCount == 1, "lightmap statistics");

    const auto faces  = MeshFaces(document, ModelMesh(document, 0, "surface"));
    const auto floor2 = faces.find(6)->second.record;

    //Columns: lightmapPage 5, lightmapX 6, lightmapY 7, lightmapWidth 8, lightmapHeight 9, style0-3 10-13.
    Require(floor2[8] == TestBSPLuxelsPerSide && floor2[9] == TestBSPLuxelsPerSide, "the lightmap rectangle size");
    Require(floor2[10] == 0 && floor2[11] == TestBSPAnimatedStyle && floor2[12] == GoldSrcRender::BSPNoLightstyle && floor2[13] == GoldSrcRender::BSPNoLightstyle, "the four lightstyles");

    const auto  atlasColumns = lightmaps["atlasColumns"].get<std::uint32_t>();
    const auto  page         = floor2[5].get<std::uint32_t>();
    const auto  pixelX       = (page % atlasColumns) * GoldSrcRender::BSPLightmapPageSize + floor2[6].get<std::uint32_t>();
    const auto  pixelY       = (page / atlasColumns) * GoldSrcRender::BSPLightmapPageSize + floor2[7].get<std::uint32_t>();
    const auto& expected     = std::array<std::array<std::uint8_t, 3>, 2>{TestBSPFloor2Sample, TestBSPFloor2Style};

    for (std::uint32_t layer = 0; layer < 2; ++layer)
    {
        const auto& texture = document.gltf["textures"][lightmaps["layers"][layer]["texture"].get<int>()];
        const auto& image   = document.gltf["images"][texture["source"].get<int>()];

        std::size_t bytes{};
        const auto* pPNG = ViewBytes(document, image["bufferView"].get<int>(), bytes);

        const auto png = DecodeTestPNG(pPNG, bytes, s_PNGRGBChannels);
        Require(!png.texels.empty() && static_cast<std::uint32_t>(png.width) == lightmaps["atlasSize"][0].get<std::uint32_t>(), "lightmap atlases decode");

        const auto* pTexel = png.texels.data() + (pixelY * png.width + pixelX) * s_PNGRGBChannels;
        Require(pTexel[0] == expected[layer][0] && pTexel[1] == expected[layer][1] && pTexel[2] == expected[layer][2], "each layer keeps the face's samples at its placement");
    }

    //Lightmap coordinates of the face's vertices fall inside its rectangle of the atlas.
    const auto& primitive = document.gltf["meshes"][ModelMesh(document, 0, "surface")]["primitives"][faces.find(6)->second.primitive];
    const auto  uv1       = ReadFloats(document, primitive["attributes"]["TEXCOORD_1"].get<int>(), 2);
    const auto  atlasSize = lightmaps["atlasSize"].get<std::array<double, 2>>();

    for (std::size_t i = 0; i < uv1.size(); i += 2)
    {
        const auto x = uv1[i] * atlasSize[0];
        const auto y = uv1[i + 1] * atlasSize[1];
        Require(x >= pixelX && x <= pixelX + TestBSPLuxelsPerSide && y >= pixelY && y <= pixelY + TestBSPLuxelsPerSide, "lightmap coordinates address the face's rectangle");
    }

    //The unlit trigger has no lightmap coordinates.
    const auto& trigger = document.gltf["meshes"][ModelMesh(document, 0, "surface")]["primitives"][faces.find(TestBSPTriggerFace)->second.primitive];
    Require(!trigger["attributes"].contains("TEXCOORD_1"), "TEX_SPECIAL faces have no lightmap coordinates");
}

static const json& FaceMaterial(const Document& document, int mesh, std::uint32_t face)
{
    const auto faces = MeshFaces(document, mesh);
    const auto found = faces.find(face);
    Require(found != faces.end(), "the mesh holds the face whose material is read");
    const auto index = document.gltf["meshes"][mesh]["primitives"][found->second.primitive]["material"].get<int>();

    return document.gltf["materials"][index];
}

//The texture index a material reads that none names.
constexpr int s_NoTexture = -1;

//The material's base color texture, s_NoTexture without one. The readers below check each key before they read it:
//const json::operator[] on a missing key is undefined, so a regression that drops it fails the comparison instead.
static int BaseColorTexture(const json& material)
{
    if (!material.contains("pbrMetallicRoughness") || !material["pbrMetallicRoughness"].contains("baseColorTexture"))
        return s_NoTexture;

    return material["pbrMetallicRoughness"]["baseColorTexture"].value("index", s_NoTexture);
}

//The value szProperty of the material's extension szExtension, NaN without it.
static double ExtensionProperty(const json& material, const char* szExtension, const char* szProperty)
{
    constexpr double s_Missing = std::numeric_limits<double>::quiet_NaN();

    if (!material.contains("extensions") || !material["extensions"].contains(szExtension))
        return s_Missing;

    return material["extensions"][szExtension].value(szProperty, s_Missing);
}

//Ordinary and alpha-tested surfaces accept new scene lighting without using the BSP's baked lightmaps.
static void TestPBRMaterials()
{
    constexpr std::size_t s_EmissiveComponents = 3;
    constexpr double      s_AlphaCutoff        = 0.5;
    ConversionRun         run;
    const auto            document = ConvertAndParse(MakeConverterTestBSP(), {}, run);

    for (const auto& material : document.gltf["materials"])
    {
        const auto& surfaceType = material["extras"]["goldsrc"]["surfaceType"];

        if (surfaceType == "sky")
            continue;

        Require(!material.value("extensions", json::object()).contains("KHR_materials_unlit"), "ordinary surfaces use lit PBR materials");
        const auto& pbr = material["pbrMetallicRoughness"];
        Require(pbr.value("metallicFactor", 1.0) == 0, "ordinary surfaces are dielectrics");

        //Water is a smooth dielectric boundary whose roughness comes from the water options (see TestSpecialSurfaces).
        if (surfaceType != "water")
            Require(pbr.value("roughnessFactor", 1.0) == 1, "ordinary surfaces are rough dielectrics");

        const auto specularFactor = ExtensionProperty(material, "KHR_materials_specular", "specularFactor");

        if (surfaceType == "water")
            Require(std::isnan(specularFactor), "water keeps its specular reflection");
        else
            Require(specularFactor == 0, "ordinary surfaces reflect light diffusely alone");

        Require(!material.contains("emissiveTexture") && material.value("emissiveFactor", std::vector<double>(s_EmissiveComponents, 0)) == std::vector<double>(s_EmissiveComponents, 0), "unlisted textures do not emit light");
    }

    const auto& grate = FaceMaterial(document, ModelMesh(document, 0, "surface"), TestBSPGrateSlot);
    Require(grate["alphaMode"] == "MASK" && grate.value("alphaCutoff", s_AlphaCutoff) == s_AlphaCutoff && grate["pbrMetallicRoughness"].contains("baseColorTexture"), "lit grates retain alpha clipping and their base texture");

    BSPConversionOptions options;
    options.bPreserveSkyGeometry = false;
    options.bPreserveLightmaps   = false;
    const auto noSky             = ConvertAndParse(MakeConverterTestBSP(), options, run);
    Require(noSky.gltf.value("extensionsUsed", std::vector<std::string>{}) == std::vector<std::string>{"KHR_materials_specular", "KHR_materials_transmission", "KHR_materials_ior", "KHR_lights_punctual"},
            "a map with water but no sky or texture lights needs only the specular, water dielectric and punctual light extensions");
}

//The offset of the record of a miptex slot in a texture lump.
static std::uint32_t GetMiptexRecord(const std::vector<std::uint8_t>& lump, std::uint32_t slot)
{
    constexpr std::size_t s_MiptexTable = sizeof(std::int32_t);

    return ReadUInt32(lump, s_MiptexTable + slot * sizeof(std::int32_t));
}

//Renames the miptex of a slot, which keeps its embedded pixels.
static void RenameMiptex(BSPTestLumps& lumps, std::uint32_t slot, const char* szName)
{
    auto&      lump   = lumps[BSPTextureLump];
    const auto record = GetMiptexRecord(lump, slot);

    std::fill(lump.begin() + record, lump.begin() + record + TestBSPMiptexNameBytes, std::uint8_t{0});
    std::copy(szName, szName + std::strlen(szName), lump.begin() + record);
}

//The converter test file with the miptexes of slots renamed; those of the floor and the grate keep their embedded pixels.
static std::vector<std::uint8_t> MakeBSPWithTextures(std::initializer_list<std::pair<std::uint32_t, const char*>> names, BSPTestLumps lumps = MakeConverterTestLumps())
{
    for (const auto& [slot, szName] : names)
        RenameMiptex(lumps, slot, szName);

    return AssembleTestBSP(lumps);
}

static std::vector<std::uint8_t> MakeBSPWithFloorTexture(const char* szName)
{
    return MakeBSPWithTextures({{TestBSPFloorSlot, szName}});
}

//The average linear color of a test texture of texelCount texels (MakeConverterTestMiptex).
static std::array<double, RGBChannels> TestTextureAverage(std::uint32_t texelCount)
{
    constexpr std::uint8_t    s_OpaqueAlpha = 255;
    std::vector<std::uint8_t> texels;

    for (std::uint32_t i = 0; i < texelCount; ++i)
    {
        const auto color = ConverterTestPaletteColor(ConverterTestTexel(i));
        texels.insert(texels.end(), color.begin(), color.begin() + RGBChannels);
        texels.push_back(s_OpaqueAlpha);
    }

    return AverageLinearColor(texels);
}

//The average linear color of the texture of the floor, whose pixels the test file embeds.
static std::array<double, RGBChannels> FloorTextureAverage()
{
    return TestTextureAverage(TestBSPFloorWidth * TestBSPTextureSize);
}

//The emission the floor has with the texture light rawName of the built-in list, at the default multipliers.
static std::array<double, RGBChannels> ExpectedFloorEmission(const char* szRawName)
{
    TextureLightList list;
    std::string      error;
    Require(ParseTextureLightList(GetBuiltInTextureLights(), "converter_test", list, error), "the built-in texture light list is valid");

    const auto* pLight = FindTextureLight(list, szRawName);
    Require(pLight != nullptr, "the built-in texture light list has the light");

    const auto average = FloorTextureAverage();
    return MakeTextureLightEmission(*pLight, &average, BSPConversionOptions().emissiveScale);
}

static double EmissiveStrength(const json& material)
{
    return material["extensions"]["KHR_materials_emissive_strength"]["emissiveStrength"].get<double>();
}

static bool IsNear(double expected, double actual)
{
    return std::fabs(expected - actual) <= s_UnitTolerance * std::max(1.0, std::fabs(expected));
}

static void TestTextureLightList()
{
    constexpr char s_List[] = R"({"comment": 1, "lights": {"~Lamp": [255, 200, 100, 50000], "tube": [10, 20, 30, 40]},
        "maps": {"Night": {"~LAMP": null, "tube": [1, 2, 3, 4], "sign": [5, 6, 7, 8]}, "day": {"tube": null}}})";

    TextureLightList list;
    std::string      error;
    Require(ParseTextureLightList(s_List, "other", list, error) && !list.bMapEntries && list.lights.size() == 2, "a map without entries has the common lights");

    const auto* pLamp = FindTextureLight(list, "~lAMP");
    Require(pLamp && pLamp->color == std::array<double, RGBChannels>{255, 200, 100} && pLamp->intensity == 50000, "a light is found whatever the case of its name");
    Require(!FindTextureLight(list, "~lamp2") && !FindTextureLight(list, "~lam"), "only whole names match");

    Require(ParseTextureLightList(s_List, "nIGHT", list, error) && list.bMapEntries, "the entries of a map apply whatever the case of its name");
    Require(!FindTextureLight(list, "~lamp"), "null takes a light away from a map");
    Require(FindTextureLight(list, "tube") && FindTextureLight(list, "tube")->intensity == 4 && FindTextureLight(list, "sign"), "a map replaces and adds lights");

    const char* invalidLists[] = {
        "",
        "[]",
        "{}",
        R"({"lights": []})",
        R"({"lights": {"": [1, 2, 3, 4]}})",
        R"({"lights": {"sixteen_bytes_xx": [1, 2, 3, 4]}})",
        R"({"lights": {"a": null}})",
        R"({"lights": {"a": [1, 2, 3]}})",
        R"({"lights": {"a": [1, 2, "3", 4]}})",
        R"({"lights": {"a": [1, 2, -3, 4]}})",
        R"({"lights": {"a": [1, 2, 256, 4]}})",
        R"({"lights": {}, "maps": []})",
        R"({"lights": {}, "maps": {"day": [1]}})",
        R"({"lights": {}, "maps": {"day": {"a": [1]}}})"};

    for (const auto* szList : invalidLists)
    {
        error.clear();
        Require(!ParseTextureLightList(szList, "other", list, error) && !error.empty(), "an invalid texture light list is refused with a message, whichever map the bad entry is for");
    }
}

//The emission makes up for the hue of the texture it multiplies and keeps its brightness.
static void TestTextureLightEmission()
{
    using Color = std::array<double, RGBChannels>;

    constexpr double   s_Scale = 2;
    const TextureLight light{{255, 127.5, 51}, 510};
    const Color        plain{4, 2, 0.8};

    const auto RequireColor = [](const Color& expected, const Color& actual, const char* szMessage) {
        for (std::size_t channel = 0; channel < expected.size(); ++channel)
            Require(IsNear(expected[channel], actual[channel]), szMessage);
    };

    RequireColor(plain, MakeTextureLightEmission(light, nullptr, s_Scale), "without the texture the emission is the light's");

    const Color gray{0.25, 0.25, 0.25};
    RequireColor(plain, MakeTextureLightEmission(light, &gray, s_Scale), "a gray texture changes no hue");

    const Color black{};
    RequireColor(plain, MakeTextureLightEmission(light, &black, s_Scale), "a black texture is left alone");

    const Color  yellow{0.8, 0.6, 0.2};
    const auto   emission = MakeTextureLightEmission(light, &yellow, s_Scale);
    const double emitted  = emission[0] * yellow[0];
    Require(IsNear(emitted * plain[1] / plain[0], emission[1] * yellow[1]) && IsNear(emitted * plain[2] / plain[0], emission[2] * yellow[2]), "on average the face emits the light's color");

    const auto Luminance = [&](const Color& color) {
        return 0.2126 * color[0] * yellow[0] + 0.7152 * color[1] * yellow[1] + 0.0722 * color[2] * yellow[2];
    };
    Require(IsNear(Luminance(plain), Luminance(emission)), "the brightness stays that of the texture");

    const Color red{1, 0, 0};
    for (const auto channel : MakeTextureLightEmission(light, &red, s_Scale))
        Require(std::isfinite(channel) && channel <= plain[0] * MaxTextureLightColorGain, "a channel the texture lacks is raised by a limited factor");
}

//Entries of the texture light list match the stored miptex name, ignoring case and preserving '~'.
static void TestTextureLights()
{
    struct TextureLightCase
    {
        const char* szName;
        bool        bEmissive;
    };

    const TextureLightCase cases[] = {
        {"+0~lIgHt2a", true},
        {"~LiGhT3a", true},
        {"~tRn_Lt1", true},
        {"rEd", true},
        {"+0~LIGHT2AX", false}};
    for (const auto& test : cases)
    {
        ConversionRun run;
        const auto    document   = ConvertAndParse(MakeBSPWithFloorTexture(test.szName), {}, run);
        const auto&   material   = FaceMaterial(document, ModelMesh(document, 0, "surface"), 0);
        const auto    extensions = material.value("extensions", json::object());

        if (!test.bEmissive)
        {
            Require(!material.contains("emissiveTexture") && !extensions.contains("KHR_materials_emissive_strength"), "a prefix match does not make an unlisted texture emit light");
            continue;
        }

        Require(!extensions.contains("KHR_materials_unlit") && extensions.contains("KHR_materials_emissive_strength"), "texture lights retain PBR and use HDR emission");
        Require(material["emissiveTexture"]["index"] == material["pbrMetallicRoughness"]["baseColorTexture"]["index"] && material["emissiveTexture"].value("texCoord", 0) == 0, "emission reuses the base image and texture UVs");

        const auto expected = ExpectedFloorEmission(test.szName);
        const auto factor   = material["emissiveFactor"].get<std::vector<double>>();
        Require(*std::max_element(factor.begin(), factor.end()) == 1, "the emissive factor stays in glTF's range and its strength holds the rest");

        for (std::size_t channel = 0; channel < expected.size(); ++channel)
            Require(IsNear(expected[channel], factor[channel] * EmissiveStrength(material)), "the material has the emission of its light");

        const auto used = document.gltf.value("extensionsUsed", std::vector<std::string>{});
        Require(std::count(used.begin(), used.end(), "KHR_materials_emissive_strength") == 1, "the emission extension is declared once");

        if (&test == &cases[0])
            WriteOutput("converter_emissive.glb", run.result.data);
    }
}

static json AreaSidecar(const ConversionResult& result)
{
    for (const auto& file : result.externalFiles)
        if (file.relativePath.find(".sh9/area-lights.json") != std::string::npos)
            return json::parse(file.bytes);
    Require(false, "area light sidecar exists");
    return {};
}

static void TestAreaLightExport()
{
    const auto file     = MakeBSPWithFloorTexture("+0~LIGHT2A");
    const auto baseline = Convert(file, {});
    const auto area     = AreaSidecar(baseline.result);
    Require(baseline.result.bSuccess && !area["lights"].empty(), "emissive faces produce area lights");
    Require(area == AreaSidecar(Convert(file, {}).result), "area light generation is deterministic");
    CSHA256 hash;
    hash.Update(baseline.result.data.data(), baseline.result.data.size());
    Require(area["modelSha256"] == hash.FinishHex(), "sidecar binds to exact model bytes");
    Require(area["coordinateSystem"] == "GLTF_Y_UP" && area["schemaVersion"] == 1, "sidecar coordinate contract");
    std::set<int> entities;
    for (const auto& light : area["lights"])
    {
        entities.insert(light["entityIndex"].get<int>());
        const auto& q      = light["quaternion"];
        double      length = 0;
        for (const auto& v : q) length += v.get<double>() * v.get<double>();
        Require(std::abs(length - 1) < s_UnitTolerance, "area light orientation is normalized");
        const double x = q[0], y = q[1], z = q[2], w = q[3];
        const double normalY = -2 * (y * z - x * w);
        Require(normalY > 1 - s_UnitTolerance, "floor emitters face glTF positive Y");
    }
    Require(entities.size() > 1, "shared brush models produce separate emitter instances");
    BSPConversionOptions options;
    options.scaleFactor = 0.0254f;
    const auto scaled   = AreaSidecar(Convert(file, options).result);
    Require(area["lights"].size() == scaled["lights"].size(), "scale preserves emitter count");
    for (std::size_t i = 0; i < area["lights"].size(); ++i)
    {
        Require(area["lights"][i]["radianceRGB"] == scaled["lights"][i]["radianceRGB"], "scale preserves radiance");
        Require(std::abs(area["lights"][i]["width"].get<double>() * options.scaleFactor - scaled["lights"][i]["width"].get<double>()) < s_PositionTolerance, "scale applies once to emitter width");
        for (int c = 0; c < 3; ++c)
            Require(std::abs(area["lights"][i]["position"][c].get<double>() * options.scaleFactor - scaled["lights"][i]["position"][c].get<double>()) < s_PositionTolerance, "entity translations use root scale once");
    }
    options                   = {};
    options.bExportAreaLights = false;
    const auto disabled       = Convert(file, options);
    Require(AreaSidecar(disabled.result)["lights"].empty() && !AreaSidecar(disabled.result)["enabled"].get<bool>() && baseline.result.cacheKey != disabled.result.cacheKey, "disable writes current empty descriptor and changes cache key");
    options               = {};
    options.emissiveScale = 0;
    Require(AreaSidecar(Convert(file, options).result)["lights"].empty(), "zero emission has no area lights");
    options         = {};
    options.format  = OutputFormat::GLTF;
    const auto text = Convert(file, options);
    Require(text.result.bSuccess && AreaSidecar(text.result)["modelFile"] == "converter_test.gltf", "text glTF has matching sidecar");
    for (const auto count : {0u, 65u})
    {
        options.maxAreaLightsPerGroup = count;
        const auto invalid            = Convert(file, options);
        Require(invalid.result.error == ConversionError::InvalidRequest && invalid.result.data.empty(), "invalid area budgets fail before publishing");
    }
    Require(AreaSidecar(Convert(MakeConverterTestBSP(), {}).result)["lights"].empty(), "ordinary and unresolved textures do not emit");
}

//extras.goldsrc.animation of the material of the faces with miptex slot.
static const json& AnimationExtras(const Document& document, std::uint32_t slot)
{
    for (const auto& material : document.gltf["materials"])
    {
        const auto& extras = material["extras"]["goldsrc"];
        if (extras["miptexIndex"] == slot && extras.contains("animation"))
            return extras["animation"];
    }

    Require(false, "the miptex has an animated material");
    return document.gltf;
}

//The frames of animated textures emit light by their own names (HLND2T/HLND2T-DiligentGraphics#3030): the area lights of
//those not shown at first are in a list of their own, without those the world never shows.
static void TestAnimatedTextureLights()
{
    constexpr std::size_t s_FrameTexture = 0;

    {
        ConversionRun run;
        const auto    document  = ConvertAndParse(MakeBSPWithTextures({{TestBSPFloorSlot, "+0~LIGHT2A"}, {TestBSPGrateSlot, "+A~LIGHT2A"}}), {}, run);
        const auto&   animation = AnimationExtras(document, TestBSPFloorSlot);
        const auto&   material  = FaceMaterial(document, ModelMesh(document, 0, "surface"), 0);
        const double  strength  = material["extensions"]["KHR_materials_emissive_strength"]["emissiveStrength"];

        for (std::size_t channel = 0; channel < material["emissiveFactor"].size(); ++channel)
        {
            const double expected = material["emissiveFactor"][channel].get<double>() * strength;
            Require(std::fabs(expected - animation["frameEmissions"][0][channel].get<double>()) < s_UnitTolerance, "the frame shown at first has the emission of the material");
        }

        Require(animation["alternateFrameEmissions"] == json::parse("[[0.0,0.0,0.0]]"), "the dark frame of a lamp emits nothing");

        const auto area = AreaSidecar(run.result);
        Require(!area["lights"].empty(), "a lamp that starts lit has area lights");
        for (const auto* szList : {"lights", "frameLights"})
        {
            for (const auto& light : area[szList])
                Require(light["frameTexture"] == animation["frameTextures"][s_FrameTexture], "the lights of a lamp tell the frame that emits them, and a dark frame has none");
        }
    }

    {
        ConversionRun run;
        const auto    document  = ConvertAndParse(MakeBSPWithTextures({{TestBSPFloorSlot, "+A~LIGHT2A"}, {TestBSPGrateSlot, "+0~LIGHT2A"}}), {}, run);
        const auto&   animation = AnimationExtras(document, TestBSPFloorSlot);
        const auto    area      = AreaSidecar(run.result);
        bool          bFloor{};

        Require(!area["frameLights"].empty() && area["frameStatistics"]["rectangleCount"] == area["frameLights"].size(), "a lamp that starts dark has the lights of its lit frame");
        for (const auto& light : area["frameLights"])
        {
            Require(light["modelIndex"] != 0, "the world has no lights of frames only entities show");
            Require(light["radianceRGB"][0].get<double>() > 0, "the lights of a frame have its emission");
            bFloor |= light["frameTexture"] == animation["alternateFrameTextures"][s_FrameTexture];
        }
        Require(bFloor, "the lights of a frame name its texture");
    }

    const auto still = AreaSidecar(Convert(MakeBSPWithFloorTexture("~LIGHT3A"), {}).result);
    Require(!still["lights"].empty() && !still["lights"][0].contains("frameTexture") && still["frameLights"].empty(), "the lights of a texture that is not animated have no frame");
}

//Randomly tiling textures keep the frame their faces pick and list their whole sequence besides (#3029), whose textures
//are exported.
static void TestRandomTilingSequence()
{
    ConversionRun run;
    const auto    document = ConvertAndParse(MakeBSPWithTextures({{TestBSPFloorSlot, "-0lab"}, {TestBSPGrateSlot, "-1lab"}}), {}, run);

    const std::pair<std::uint32_t, std::uint32_t> slots[] = {{TestBSPFloorSlot, 0}, {TestBSPGrateSlot, 1}};
    for (const auto& [slot, frame] : slots)
    {
        const auto& animation = AnimationExtras(document, slot);
        Require(animation["randomTiling"] == true && animation["frames"].size() == 1, "the faces show the one frame they pick");
        Require(animation["sequenceFrames"] == json::array({TestBSPFloorSlot, TestBSPGrateSlot}) && animation["sequenceFrame"] == frame, "the whole sequence and the texture's own frame");
        Require(animation["sequenceFrameEmissions"].size() == animation["sequenceFrames"].size(), "every frame has an emission");

        for (const auto& texture : animation["sequenceFrameTextures"])
            Require(texture.get<int>() >= 0 && texture < document.gltf["textures"].size(), "the textures of the sequence are exported");
    }

    ConversionRun timedRun;
    const auto    timed = ConvertAndParse(MakeBSPWithTextures({{TestBSPFloorSlot, "+0lab"}, {TestBSPGrateSlot, "+1lab"}}), {}, timedRun);
    Require(!AnimationExtras(timed, TestBSPFloorSlot).contains("sequenceFrames"), "the frames of other textures are the whole sequence");
}

static void TestAreaLightFitting()
{
    constexpr std::uint32_t s_ImageSize    = 16;
    constexpr double        s_FitTolerance = 0.01;
    BSPDecodedImage         image{std::vector<std::uint8_t>(s_ImageSize * s_ImageSize * 4, 255), s_ImageSize, s_ImageSize};
    tinygltf::Material      material;
    material.emissiveFactor                                = {1, 1, 1};
    material.extensions["KHR_materials_emissive_strength"] = ToGLTFValue({{"emissiveStrength", 1.0}});
    const auto quad                                        = [](BSPPrimitive& p, float x, float y, float width, float height, float uvScale = 1.0f) {
        const auto    base = static_cast<std::uint32_t>(p.positions.size());
        BSPFaceRecord face;
        face.face       = static_cast<std::uint32_t>(p.faces.size());
        face.firstIndex = static_cast<std::uint32_t>(p.indices.size());
        face.indexCount = 6;
        p.faces.push_back(face);
        for (const auto& v : std::vector<Vector3>{{x, y, 0}, {x + width, y, 0}, {x + width, y + height, 0}, {x, y + height, 0}}) p.positions.push_back(v);
        for (const auto& uv : std::vector<Vector2>{{0, 0}, {uvScale, 0}, {uvScale, uvScale}, {0, uvScale}}) p.texcoords.push_back(uv);
        for (auto i : {0u, 1u, 2u, 0u, 2u, 3u}) p.indices.push_back(base + i);
    };
    const auto fit = [&](const BSPPrimitive& p, std::uint32_t budget = 16) {
        json stats = {{"emissiveFaceCount", 0}, {"groupCount", 0}, {"limitedGroups", json::array()}};
        return FitBSPAreaLightPrimitive(p, material, image, budget, stats, 0);
    };
    const auto energy = [](const json& lights) {
        double sum = 0;
        for (const auto& light : lights) sum += light["width"].get<double>() * light["height"].get<double>() * light["radianceRGB"][0].get<double>();
        return sum;
    };
    BSPPrimitive rectangle;
    quad(rectangle, 0, 0, 1, 1);
    auto result = fit(rectangle);
    Require(result.size() == 1 && std::abs(energy(result) - 1) < s_FitTolerance, "uniform quad fits one energy-preserving rectangle");
    BSPPrimitive tJunction;
    quad(tJunction, 0, 0, 1, 2);
    quad(tJunction, 1, 0, 1, 1);
    quad(tJunction, 1, 1, 1, 1);
    Require(fit(tJunction).size() == 1 && std::abs(energy(fit(tJunction)) - 4) < s_FitTolerance, "partial shared edges merge BSP T junctions");
    BSPPrimitive separated;
    quad(separated, 0, 0, 1, 1);
    quad(separated, 3, 0, 1, 1);
    Require(fit(separated).size() == 2, "disconnected same-material panels remain separate");
    BSPPrimitive shape;
    quad(shape, 0, 0, 1, 2);
    quad(shape, 1, 0, 1, 1);
    Require(fit(shape).size() > 1 && std::abs(energy(fit(shape)) - 3) < s_FitTolerance, "L shape splits and preserves sampled energy");
    for (std::size_t i = 0; i < image.texels.size(); i += 4) image.texels[i] = image.texels[i + 1] = image.texels[i + 2] = 128;
    const double linear = std::pow((128.0 / 255 + 0.055) / 1.055, 2.4);
    Require(std::abs(energy(fit(rectangle)) - linear) < s_FitTolerance, "emissive pixels are decoded to linear light");
    for (std::uint32_t y = 0; y < s_ImageSize; ++y)
        for (std::uint32_t x = 0; x < s_ImageSize; ++x)
        {
            const auto i     = (y * s_ImageSize + x) * 4;
            const auto value = (x >= 2 && x < 5) || (x >= 11 && x < 14) ? 255 : 0;
            image.texels[i] = image.texels[i + 1] = image.texels[i + 2] = static_cast<std::uint8_t>(value);
        }
    result = fit(rectangle);
    Require(result.size() > 1 && result.size() <= 16, "separate texture stripes split within budget");
    Require(std::abs(energy(result) - energy(fit(rectangle, 1))) < s_FitTolerance, "budget does not change sampled emission integral");
    BSPPrimitive repeated;
    quad(repeated, 0, 0, 1, 1, -2);
    Require(std::abs(energy(fit(repeated)) - energy(result)) < s_FitTolerance, "negative repeated UVs preserve average energy");
    material.alphaMode = "MASK";
    for (std::size_t i = 3; i < image.texels.size(); i += 4) image.texels[i] = 0;
    Require(fit(rectangle).empty(), "alpha-clipped samples emit no light");
    BSPPrimitive degenerate;
    quad(degenerate, 0, 0, 0, 0);
    Require(fit(degenerate).empty(), "zero-area geometry is ignored");
}

//A triangle of a real map, 126 units long and 1e-7 high, whose corners double precision cannot tell from collinear ones
//(HLND2T/HLND2T-DiligentGraphics#3118).
static void TestAreaLightSlivers()
{
    constexpr double   s_FitTolerance = 0.01;
    constexpr float    s_PlaneX       = 608;
    constexpr float    s_PanelSize    = 64;
    constexpr float    s_StripWidth   = 0.005f; //Below the tolerance that joins coplanar faces.
    const Vector3      sliver[]       = {{s_PlaneX, -1767.9032f, -28.4096355f}, {s_PlaneX, -1686.16003f, 25.6760674f}, {s_PlaneX, -1663, 41}};
    BSPDecodedImage    image{std::vector<std::uint8_t>(4, 255), 1, 1};
    tinygltf::Material material;
    material.emissiveFactor                                = {1, 1, 1};
    material.extensions["KHR_materials_emissive_strength"] = ToGLTFValue({{"emissiveStrength", 1.0}});

    const auto AddTriangle = [](BSPPrimitive& primitive, const Vector3& a, const Vector3& b, const Vector3& c) {
        BSPFaceRecord face;
        face.face       = static_cast<std::uint32_t>(primitive.faces.size());
        face.firstIndex = static_cast<std::uint32_t>(primitive.indices.size());
        face.indexCount = 3;
        primitive.faces.push_back(face);

        for (const auto& corner : {a, b, c})
        {
            primitive.indices.push_back(static_cast<std::uint32_t>(primitive.positions.size()));
            primitive.positions.push_back(corner);
            primitive.texcoords.push_back({0, 0});
        }
    };
    //A rectangle in the sliver's plane, from y to y + width.
    const auto AddPanel = [&](BSPPrimitive& primitive, float y, float width) {
        const Vector3 corners[] = {{s_PlaneX, y, 0}, {s_PlaneX, y + width, 0}, {s_PlaneX, y + width, s_PanelSize}, {s_PlaneX, y, s_PanelSize}};
        AddTriangle(primitive, corners[0], corners[1], corners[2]);
        AddTriangle(primitive, corners[0], corners[2], corners[3]);
    };
    const auto Fit = [&](const BSPPrimitive& primitive, json& statistics) {
        statistics = {{"emissiveFaceCount", 0}, {"groupCount", 0}, {"limitedGroups", json::array()}};
        return FitBSPAreaLightPrimitive(primitive, material, image, BSPConversionOptions().maxAreaLightsPerGroup, statistics, 0);
    };

    json         statistics;
    BSPPrimitive alone;
    AddTriangle(alone, sliver[0], sliver[1], sliver[2]);
    Require(Fit(alone, statistics).empty() && statistics["emissiveFaceCount"] == 0, "a sliver emits no area light");

    BSPPrimitive panel;
    AddPanel(panel, 0, s_PanelSize);
    json       panelStatistics;
    const auto expected = Fit(panel, panelStatistics);
    Require(expected.size() == 1, "a panel is one area light");

    AddTriangle(panel, sliver[0], sliver[1], sliver[2]);
    Require(expected == Fit(panel, statistics) && panelStatistics == statistics, "a sliver changes none of the lights beside it");

    BSPPrimitive joined;
    AddPanel(joined, 0, s_PanelSize);
    AddPanel(joined, s_PanelSize, s_StripWidth);
    AddPanel(joined, s_PanelSize + s_StripWidth, s_PanelSize);
    const auto lights = Fit(joined, statistics);
    Require(lights.size() == 1 && statistics["groupCount"] == 1, "panels with a sliver between them stay one light");
    Require(std::abs(lights[0]["radianceRGB"][0].get<double>() - 1) < s_FitTolerance, "the sliver between panels leaves no dark gap");
}

static void TestEmissiveScale()
{
    constexpr float s_DefaultScale = 8;
    const auto      file           = MakeBSPWithFloorTexture("+0~LIGHT2A");
    const auto      baseline       = Convert(file, {});
    Require(baseline.result.bSuccess, "the texture light fixture converts");
    const auto  baselineDocument = ParseGLB(baseline.result.data);
    const auto& baselineMaterial = FaceMaterial(baselineDocument, ModelMesh(baselineDocument, 0, "surface"), 0);
    const auto  baselineStrength = EmissiveStrength(baselineMaterial);
    const float scales[]         = {0, 1, 0.5f, 4};

    BSPConversionOptions options;
    Require(options.emissiveScale == s_DefaultScale, "the public default emissive multiplier is eight");

    for (const auto scale : scales)
    {
        options.emissiveScale = scale;
        ConversionRun run;
        const auto    document = ConvertAndParse(file, options, run);
        const auto    surface  = ModelMesh(document, 0, "surface");
        const auto&   material = FaceMaterial(document, surface, 0);
        Require(baseline.result.cacheKey != run.result.cacheKey && baseline.result.sourceHash == run.result.sourceHash && baseline.result.textureHash == run.result.textureHash, "the emissive multiplier changes the cache key without changing source or texture hashes");
        Require(baselineMaterial["pbrMetallicRoughness"]["baseColorTexture"] == material["pbrMetallicRoughness"]["baseColorTexture"], "the emission multiplier preserves the base texture");

        if (scale == 0)
        {
            Require(!material.contains("emissiveTexture") && !material.value("extensions", json::object()).contains("KHR_materials_emissive_strength"), "zero disables texture emission");
            const auto used = document.gltf.value("extensionsUsed", std::vector<std::string>{});
            Require(std::count(used.begin(), used.end(), "KHR_materials_emissive_strength") == 0, "disabled emission does not declare the emission extension");
            WriteOutput("converter_emissive_off.glb", run.result.data);
        }
        else
        {
            Require(baselineMaterial["emissiveFactor"] == material["emissiveFactor"], "the multiplier preserves the emission color");
            Require(IsNear(scale / s_DefaultScale * baselineStrength, EmissiveStrength(material)), "custom and fractional emission multipliers are applied");
        }

        const auto& grate = FaceMaterial(document, surface, TestBSPGrateSlot);
        Require(grate["alphaMode"] == "MASK" && !grate.contains("emissiveTexture"), "emission scaling preserves unlisted masked materials");
    }

    for (const auto invalid : {-1.0f, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), std::numeric_limits<float>::max()})
    {
        options.emissiveScale = invalid;
        const auto run        = Convert(file, options);
        Require(run.result.error == ConversionError::InvalidRequest && !run.result.errorMessage.empty() && run.result.data.empty(), "negative, nonfinite and overflowing emission scales are rejected without output");
    }

    //The multiplier is relative to the point light multiplier (ConverterVersion 36); a point light multiplier of 0, which
    //leaves point lights out, counts as 1.
    struct RelativeCase
    {
        float pointLightScale;
        float pointLightUnits;
    };
    constexpr float    s_PhysicalPointLightScale = 5000;
    const RelativeCase relatives[]               = {{s_PhysicalPointLightScale, s_PhysicalPointLightScale}, {0, 1}};

    options.emissiveScale = s_DefaultScale;

    for (const auto& relative : relatives)
    {
        options.pointLightIntensityScale = relative.pointLightScale;
        ConversionRun run;
        const auto    document = ConvertAndParse(file, options, run);
        const auto&   material = FaceMaterial(document, ModelMesh(document, 0, "surface"), 0);
        Require(IsNear(relative.pointLightUnits * baselineStrength, EmissiveStrength(material)), "texture lights follow the point light multiplier, 0 counting as 1");
    }

    constexpr float s_LargeScale     = 1e20f;
    options.emissiveScale            = s_LargeScale;
    options.pointLightIntensityScale = s_LargeScale;
    const auto overflow              = Convert(file, options);
    Require(overflow.result.error == ConversionError::InvalidRequest && overflow.result.data.empty(), "an emission multiplier that overflows only with the point light multiplier is rejected");
}

static std::vector<std::uint8_t> MakeBSPWithLightFields(const std::string& fields, const std::string& classname = "light")
{
    std::string       entities      = ConverterTestEntities;
    const std::string originalLight = "\"_light\" \"255 255 255 200\"\n";
    entities.replace(entities.find(originalLight), originalLight.size(), fields);
    const std::string originalClass = "\"classname\" \"light\"";
    entities.replace(entities.find(originalClass), originalClass.size(), "\"classname\" \"" + classname + "\"");

    return AssembleTestBSP(MakeConverterTestLumps(entities.c_str()));
}

//The fixture's light entity as classname, its "style" key replaced by fields.
static std::string MakeLightStyleEntities(const std::string& fields, const std::string& classname = "light")
{
    std::string       entities      = ConverterTestEntities;
    const std::string originalStyle = "\"style\" \"5\"\n";
    entities.replace(entities.find(originalStyle), originalStyle.size(), fields);
    const std::string originalClass = "\"classname\" \"light\"";
    entities.replace(entities.find(originalClass), originalClass.size(), "\"classname\" \"" + classname + "\"");

    return entities;
}

static std::size_t PointLightCount(const Document& document)
{
    return document.gltf.value("extensions", json::object()).value("KHR_lights_punctual", json::object()).value("lights", json::array()).size();
}

//Indices of the directional lights of a document.
static std::vector<std::size_t> DirectionalLights(const Document& document)
{
    const auto lights = document.gltf.value("extensions", json::object()).value("KHR_lights_punctual", json::object()).value("lights", json::array());

    std::vector<std::size_t> indices;

    for (std::size_t i = 0; i < lights.size(); ++i)
    {
        if (lights[i]["type"] == "directional")
            indices.push_back(i);
    }

    return indices;
}

//Whether a light child's extras carry only the light's style and name: no duplicate entity identity.
static bool HasOnlyLightExtras(const json& lightNode)
{
    const auto goldsrc = lightNode.value("extras", json::object()).value("goldsrc", json::object());

    return goldsrc.value("schemaVersion", json()) == ExtrasSchemaVersion && goldsrc.value("lightStyle", json()).is_number_integer() && !goldsrc.contains("entityIndex") && !goldsrc.contains("classname");
}

static const json& EntityPointLight(const Document& document)
{
    const auto entity = FindEntityNode(document, ConverterTestLightEntity);
    Require(entity >= 0 && PointLightCount(document) == 1, "the original light entity and one punctual light are exported");
    const auto& node = document.gltf["nodes"][entity];
    Require(!node.contains("mesh") && !node.value("extensions", json::object()).contains("KHR_lights_punctual"), "the original entity remains an empty node");
    Require(node.value("children", json::array()).size() == 1, "the entity has one light child");
    const auto  child     = node["children"][0].get<int>();
    const auto& lightNode = document.gltf["nodes"][child];
    Require(lightNode["name"] == "ent_0006_light_PointLight" && HasOnlyLightExtras(lightNode) && !lightNode.contains("mesh"), "the light child has no duplicate entity identity or mesh");
    Require(NodeMatrix(lightNode) == Identity() && GlobalMatrix(document, child) == GlobalMatrix(document, entity), "the light child inherits the entity transform exactly");
    const auto index = lightNode["extensions"]["KHR_lights_punctual"]["light"].get<int>();
    Require(index == 0, "the child references its exported light");
    const auto& light = document.gltf["extensions"]["KHR_lights_punctual"]["lights"][index];
    Require(light["type"] == "point" && !light.contains("range"), "the light is a point with inverse-square falloff and no range cutoff");

    return light;
}

//GoldSrc's light compiler weighs a point light of peak channel P as P * P^2 / 10 against the sun's brightness, and the
//default sun gives 0.2 lux per unit of it (see BSPConversion.md, "point lights").
constexpr double s_QRADPointLightPeakDivisor  = 10;
constexpr double s_DefaultSunLuxPerBrightness = 0.2;

//The candela of a point light of peak channel peak, at scale 1 and multiplier 1.
static double CalibratedPointLightIntensity(double peak)
{
    return peak * peak * peak / s_QRADPointLightPeakDivisor * s_DefaultSunLuxPerBrightness;
}

//Whether actual is expected within s_UnitTolerance relative to the larger of 1 and expected: the float intensities of
//calibrated lights are too large for an absolute tolerance.
static bool IsNearIntensity(double expected, double actual)
{
    return std::fabs(expected - actual) <= s_UnitTolerance * std::max(1.0, std::fabs(expected));
}

//Light entities that only instruct the light compiler, which renamed them to a light class, shine no light.
static void TestLightCompilerInstructions()
{
    struct InstructionCase
    {
        const char* szFields;
        bool        bShines;
    };
    const InstructionCase cases[] = {
        {"\"_light\" \"20000\"\n\"_tex\" \"~SPOTYELLOW\"\n", false},
        {"\"_light\" \"bad\"\n\"_tex\" \"~SPOTYELLOW\"\n", false},
        {"\"_light\" \"100\"\n\"convertfrom\" \"light_shadow\"\n", false},
        {"\"_light\" \"100\"\n\"convertfrom\" \"light_bounce\"\n", false},
        {"\"_light\" \"100\"\n\"_tex\" \"\"\n", true},
        {"\"_light\" \"100\"\n\"convertfrom\" \"light\"\n", true}};

    for (const auto* szClass : {"light", "light_spot"})
    {
        for (const auto& test : cases)
        {
            ConversionRun run;
            const auto    document = ConvertAndParse(MakeBSPWithLightFields(test.szFields, szClass), {}, run);
            const auto    entity   = FindEntityNode(document, ConverterTestLightEntity);
            Require(entity >= 0, "an entity that instructs the light compiler keeps its node");
            Require(PointLightCount(document) == (test.bShines ? 1 : 0), "only light entities that shine themselves gain a light");
            Require(document.gltf["nodes"][entity].contains("children") == test.bShines, "an entity without a light has no light child");
            Require(!HasDiagnostic(run.result, DiagnosticCode::InvalidEntityValue), "the values of an entity without a light are not read as a light's");
        }
    }
}

static void TestPointLightEntities()
{
    ConversionRun    baselineRun;
    const auto       baseline            = ConvertAndParse(MakeConverterTestBSP(), {}, baselineRun);
    const auto&      baselineLight       = EntityPointLight(baseline);
    constexpr double s_FixtureBrightness = 200;
    Require(IsNearIntensity(CalibratedPointLightIntensity(s_FixtureBrightness), baselineLight.value("intensity", 1.0)), "the fixture light exports its brightness calibrated against the sun");
    Require(BSPConversionOptions{}.environmentLightIntensityScale == static_cast<float>(s_DefaultSunLuxPerBrightness), "point lights are calibrated against the default sun");
    const auto entity = FindEntityNode(baseline, ConverterTestLightEntity);
    Require(Near(Transform(GlobalMatrix(baseline, entity), {}), {0, ConverterTestLightHeight, 0}), "the point light uses the root coordinate conversion");
    const auto used     = baseline.gltf.value("extensionsUsed", std::vector<std::string>{});
    const auto required = baseline.gltf.value("extensionsRequired", std::vector<std::string>{});
    Require(std::count(used.begin(), used.end(), "KHR_lights_punctual") == 1 && std::count(required.begin(), required.end(), "KHR_lights_punctual") == 0, "the light extension is used once and optional");

    struct LightCase
    {
        const char*           fields;
        std::array<double, 3> contribution;
    };
    const LightCase cases[] = {
        {"", {300, 300, 300}},
        {"\"_light\" \"75\"\n", {75, 75, 75}},
        {"\"_light\" \"12 24 48\"\n", {12, 24, 48}},
        {"\"_light\" \"255 128 0 510\"\n", {510, 256, 0}},
        {"\"_light\" \"510 255 0 100\"\n", {200, 100, 0}},
        {"\"_light\" \"0\"\n", {0, 0, 0}},
        {"\"_light\" \"0 0 0\"\n", {0, 0, 0}},
        {"\"_light\" \"255 128 64 0\"\n", {0, 0, 0}},
        {"\"_light\" \"bad\"\n\"_light \" \" 255 128 0 510 \"\n", {510, 256, 0}},
        {"\"_light\" \"1e2\"\n\"spawnflags\" \"1\"\n\"pattern\" \"az\"\n", {100, 100, 100}}};

    for (const auto& test : cases)
    {
        ConversionRun run;
        const auto    document  = ConvertAndParse(MakeBSPWithLightFields(test.fields), {}, run);
        const auto&   light     = EntityPointLight(document);
        const auto    color     = light.value("color", std::array<double, 3>{1, 1, 1});
        const auto    intensity = light.value("intensity", 1.0);

        if (intensity == 0)
            Require(color == std::array<double, 3>{1, 1, 1}, "zero source contributions export a white zero-intensity light");

        //qrad scales every channel by the square of the peak over 10, keeping the color.
        const auto peak       = *std::max_element(test.contribution.begin(), test.contribution.end());
        const auto peakFactor = peak > 0 ? CalibratedPointLightIntensity(peak) / peak : 0.0;

        for (std::size_t channel = 0; channel < color.size(); ++channel)
            Require(color[channel] >= 0 && color[channel] <= 1 && IsNearIntensity(test.contribution[channel] * peakFactor, color[channel] * intensity), "light color times intensity preserves linear source contributions, calibrated");

        Require(!HasDiagnostic(run.result, DiagnosticCode::InvalidEntityValue), "valid light formats and ignored control fields cause no light warning");
        Require(run.result.statistics.entityCount == baselineRun.result.statistics.entityCount && run.result.statistics.pointEntityNodeCount == baselineRun.result.statistics.pointEntityNodeCount, "light children do not change entity statistics");
    }

    for (const auto* szInvalid : {"", "bad", "1 2", "1 2 3 4 5", "1 2 3 junk", "-1", "1 -2 3 4", "1 2 3 -4", "nan", "inf", "1e999", "1+2+3", "1 2 3 4junk"})
    {
        ConversionRun run;
        const auto    document = ConvertAndParse(MakeBSPWithLightFields(std::string("\"_light\" \"") + szInvalid + "\"\n"), {}, run);
        Require(PointLightCount(document) == 0 && FindEntityNode(document, ConverterTestLightEntity) >= 0, "invalid lights retain their original entity without a light child");
        Require(HasDiagnostic(run.result, DiagnosticCode::InvalidEntityValue), "invalid light values are reported as warnings");
    }

    for (const auto* szClass : {"light_environment", "Light", "Light_Spot"})
    {
        ConversionRun run;
        const auto    document = ConvertAndParse(MakeBSPWithLightFields("\"_light\" \"100\"\n", szClass), {}, run);
        Require(PointLightCount(document) == DirectionalLights(document).size() && FindEntityNode(document, ConverterTestLightEntity) >= 0, "only the exact light and light_spot classes are converted to local lights");
    }

    std::string multipleEntities = ConverterTestEntities;
    multipleEntities += "{\n\"classname\" \"light\"\n\"origin\" \"10 20 30\"\n\"_light\" \"0 100 0\"\n}\n";
    ConversionRun multipleRun;
    const auto    multiple = ConvertAndParse(AssembleTestBSP(MakeConverterTestLumps(multipleEntities.c_str())), {}, multipleRun);
    Require(PointLightCount(multiple) == 2, "each light entity generates a separate light");
    const auto other = FindNode(multiple, "ent_0010_light_PointLight");
    Require(other >= 0 && multiple.gltf["nodes"][other]["extensions"]["KHR_lights_punctual"]["light"] == 1, "each child references its own light index");
    Require(Near(Transform(GlobalMatrix(multiple, other), {}), {10, 30, -20}), "multiple lights inherit independent entity positions");
    WriteOutput("converter_point_lights.glb", multipleRun.result.data);
}

//The extras.goldsrc of the light child of the light entity of document.
static json PointLightExtras(const Document& document)
{
    EntityPointLight(document);

    const auto& entity = document.gltf["nodes"][FindEntityNode(document, ConverterTestLightEntity)];

    return document.gltf["nodes"][entity["children"][0].get<int>()].value("extras", json::object()).value("goldsrc", json::object());
}

/*
    The light children carry the style qcsg's SetLightStyles wrote into the entity's "style" key, as CLight::KeyValue
    reads it with atoi, and the targetname; out of range styles are reported and written as 0.
*/
static void TestPointLightStyles()
{
    struct StyleCase
    {
        const char* fields;
        int         lightStyle;
        const char* szTargetname;
        bool        bWarning;
    };
    //A switchable light of qcsg's first targetname, a preset animation (style 1 to 12) without name, an unnamed light
    //without style, atoi's leading digits, and styles outside 0 to 255.
    const StyleCase cases[] = {
        {"\"targetname\" \"red\"\n\"style\" \"32\"\n\"spawnflags\" \"1\"\n", 32, "red", false},
        {"\"style\" \"10\"\n", 10, nullptr, false},
        {"\"style\" \"12\"\n\"targetname\" \"\"\n", 12, nullptr, false},
        {"", 0, nullptr, false},
        {"\"style\" \" 33lights\"\n", 33, nullptr, false},
        {"\"style\" \"255\"\n", 255, nullptr, false},
        {"\"style\" \"256\"\n", 0, nullptr, true},
        {"\"style\" \"-1\"\n", 0, nullptr, true}};

    for (const auto& test : cases)
    {
        ConversionRun run;
        const auto    document = ConvertAndParse(AssembleTestBSP(MakeConverterTestLumps(MakeLightStyleEntities(test.fields).c_str())), {}, run);
        const auto&   extras   = PointLightExtras(document);

        Require(extras.value("lightStyle", json()) == test.lightStyle, "the light child carries the entity's style as atoi reads it");
        Require(test.szTargetname ? extras.value("targetname", json()) == test.szTargetname : !extras.contains("targetname"), "the light child carries a non-empty targetname");
        Require(HasDiagnostic(run.result, DiagnosticCode::InvalidEntityValue) == test.bWarning, "only styles outside 0 to 255 are reported");
    }

    struct CutoffCase
    {
        const char* szValue;
        bool        bValid;
        double      cutoff;
    };

    //Both inclusive limits and surrounding blanks are exported; empty, non-positive, non-finite, out-of-range and
    //trailing text are not.
    const CutoffCase cutoffs[] = {
        {"0.1", true, 0.1},
        {"1e-6", true, MinForwardPlusCutoffLux},
        {"1e6", true, MaxForwardPlusCutoffLux},
        {" 0.25 ", true, 0.25},
        {"", false, 0},
        {"0", false, 0},
        {"-1", false, 0},
        {"nan", false, 0},
        {"inf", false, 0},
        {"1e-30", false, 0},
        {"1e7", false, 0},
        {"0.1junk", false, 0},
        {"1 2", false, 0}};

    for (const auto& test : cutoffs)
    {
        const auto    fields = std::string{"\"_forwardplus_cutoff_lux\" \""} + test.szValue + "\"\n";
        ConversionRun run;
        const auto    document = ConvertAndParse(AssembleTestBSP(MakeConverterTestLumps(MakeLightStyleEntities(fields.c_str()).c_str())), {}, run);
        const auto    extras   = PointLightExtras(document);

        Require(test.bValid == extras.contains("forwardPlus"), "Only valid cutoff overrides are exported on the light child");
        if (test.bValid)
            Require(std::abs(test.cutoff - extras["forwardPlus"]["cutoffLux"].get<double>()) <= s_UnitTolerance, "Cutoff stays an illuminance-equivalent value independent of geometry units");
        Require(!test.bValid == HasDiagnostic(run.result, DiagnosticCode::InvalidEntityValue), "Malformed cutoff values warn and retain the light with global policy");
    }

    //Lights of one targetname share the style qcsg gave the name; each child carries it, without the raw key values.
    auto sharedEntities = MakeLightStyleEntities("\"targetname\" \"office\"\n\"style\" \"33\"\n");
    sharedEntities += "{\n\"classname\" \"light\"\n\"origin\" \"10 20 30\"\n\"targetname\" \"office\"\n\"style\" \"33\"\n}\n";

    ConversionRun sharedRun;
    const auto    shared = ConvertAndParse(AssembleTestBSP(MakeConverterTestLumps(sharedEntities.c_str())), {}, sharedRun);
    Require(PointLightCount(shared) == 2, "both lights of the name are exported");

    for (const auto* szNode : {"ent_0006_light_PointLight", "ent_0010_light_PointLight"})
    {
        const auto node = FindNode(shared, szNode);
        Require(node >= 0, "both lights of the name have their light child");
        const auto extras = shared.gltf["nodes"][node].value("extras", json::object()).value("goldsrc", json::object());
        Require(extras.value("lightStyle", json()) == 33 && extras.value("targetname", json()) == "office", "lights of one name carry its style");
    }

    //The directional light of light_environment carries its style too.
    ConversionRun environmentRun;
    const auto    environmentEntities = MakeLightStyleEntities("\"style\" \"34\"\n\"targetname\" \"sun\"\n", "light_environment");
    const auto    environment         = ConvertAndParse(AssembleTestBSP(MakeConverterTestLumps(environmentEntities.c_str())), {}, environmentRun);
    const auto    directional         = FindNode(environment, "ent_0006_light_environment_DirectionalLight");
    Require(directional >= 0, "the light_environment has its directional light child");
    const auto directionalExtras = environment.gltf["nodes"][directional].value("extras", json::object()).value("goldsrc", json::object());
    Require(directionalExtras.value("lightStyle", json()) == 34 && directionalExtras.value("targetname", json()) == "sun", "the directional light carries the entity's style and targetname");
}

static void TestPointLightIntensityScale()
{
    constexpr double s_FixtureBrightness = 200;
    const auto       file                = MakeConverterTestBSP();
    const auto       baseline            = Convert(file, {});
    Require(baseline.result.bSuccess, "the point light fixture converts");
    const auto           baselineDocument = ParseGLB(baseline.result.data);
    const auto&          baselineEntity   = baselineDocument.gltf["nodes"][FindEntityNode(baselineDocument, ConverterTestLightEntity)];
    BSPConversionOptions options;
    Require(options.pointLightIntensityScale == 1, "the public point light multiplier defaults to one");

    for (const auto scale : {0.0f, 0.5f, 4.0f})
    {
        options.pointLightIntensityScale = scale;
        ConversionRun run;
        const auto    document = ConvertAndParse(file, options, run);
        const auto&   entity   = document.gltf["nodes"][FindEntityNode(document, ConverterTestLightEntity)];
        Require(baselineEntity["name"] == entity["name"] && baselineEntity["extras"] == entity["extras"] && NodeMatrix(baselineEntity) == NodeMatrix(entity), "point light scaling preserves original entity identity, metadata and transform");
        Require(baseline.result.cacheKey != run.result.cacheKey && baseline.result.sourceHash == run.result.sourceHash && baseline.result.textureHash == run.result.textureHash, "the point light multiplier changes only the options part of the cache key");
        Require(baselineDocument.gltf["materials"] == document.gltf["materials"], "point light scaling is independent of materials and texture emission");

        if (scale == 0)
        {
            Require(PointLightCount(document) == 0 && !entity.contains("children"), "zero disables light conversion and keeps the entity empty");
            const auto used = document.gltf.value("extensionsUsed", std::vector<std::string>{});
            Require(std::count(used.begin(), used.end(), "KHR_lights_punctual") == 0, "disabled lights do not declare the extension");
            WriteOutput("converter_point_lights_off.glb", run.result.data);
        }
        else
            Require(IsNearIntensity(CalibratedPointLightIntensity(s_FixtureBrightness) * scale, EntityPointLight(document).value("intensity", 1.0)), "custom light multipliers scale intensity");
    }

    options.pointLightIntensityScale = 1;

    for (const auto scale : {0.5f, 2.0f})
    {
        options.scaleFactor = scale;
        ConversionRun run;
        const auto    document = ConvertAndParse(file, options, run);
        Require(IsNearIntensity(CalibratedPointLightIntensity(s_FixtureBrightness) * scale * scale, EntityPointLight(document).value("intensity", 1.0)), "scene scaling compensates light intensity quadratically");
        const auto child = FindNode(document, "ent_0006_light_PointLight");
        Require(Near(Transform(GlobalMatrix(document, child), {}), {0, ConverterTestLightHeight * scale, 0}), "the light position scales with the scene");
    }

    options.scaleFactor = 1;

    for (const auto invalid : {-1.0f, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), std::numeric_limits<float>::max()})
    {
        options.pointLightIntensityScale = invalid;
        const auto run                   = Convert(file, options);
        Require(run.result.error == ConversionError::InvalidRequest && !run.result.errorMessage.empty() && run.result.data.empty() && run.result.externalFiles.empty(), "invalid or overflowing point light scales fail without publishing output");
    }

    options.pointLightIntensityScale = 1;
    options.scaleFactor              = std::numeric_limits<float>::max();
    Require(Convert(file, options).result.error == ConversionError::InvalidRequest, "scene scale intensity overflow is rejected");
    options.scaleFactor = 1;
    Require(Convert(MakeBSPWithLightFields("\"_light\" \"1e300\"\n"), options).result.error == ConversionError::InvalidRequest, "valid source numbers with unrepresentable final intensity fail");

    options.bEmbedTextures         = false;
    const auto overflowingExternal = Convert(MakeBSPWithLightFields("\"_light\" \"1e300\"\n"), options);
    Require(overflowingExternal.result.error == ConversionError::InvalidRequest && overflowingExternal.result.data.empty() && overflowingExternal.result.externalFiles.empty(), "intensity failure does not publish an asset or external images");
    options.bEmbedTextures = true;

    options.pointLightIntensityScale = 0;
    ConversionRun disabledRun;
    const auto    disabled = ConvertAndParse(MakeBSPWithLightFields("\"_light\" \"bad\"\n"), options, disabledRun);
    Require(PointLightCount(disabled) == 0 && !HasDiagnostic(disabledRun.result, DiagnosticCode::InvalidEntityValue), "disabled conversion skips light parsing and warnings");
    ConversionRun overflowDisabledRun;
    ConvertAndParse(MakeBSPWithLightFields("\"_light\" \"1e300\"\n"), options, overflowDisabledRun);

    options.pointLightIntensityScale = 1;
    options.bPreserveEntityKeyValues = false;
    ConversionRun noKeysRun;
    const auto    noKeys = ConvertAndParse(file, options, noKeysRun);
    Require(PointLightCount(noKeys) == 1 && !noKeys.gltf["nodes"][FindEntityNode(noKeys, ConverterTestLightEntity)]["extras"]["goldsrc"].contains("keyvalues"), "light conversion does not require exporting raw keys");
    options.bPreservePointEntities = false;
    ConversionRun omittedRun;
    const auto    omitted = ConvertAndParse(file, options, omittedRun);
    Require(PointLightCount(omitted) == 0 && FindEntityNode(omitted, ConverterTestLightEntity) < 0, "omitting point entities also omits their lights");
}

//The first entity appended to ConverterTestEntities.
constexpr std::uint32_t s_AppendedEntity = 10;

static std::vector<std::uint8_t> MakeBSPWithEntities(const std::string& appended)
{
    const auto entities = ConverterTestEntities + appended;

    return AssembleTestBSP(MakeConverterTestLumps(entities.c_str()));
}

//Angles of whole turns rotate by no more than rounding: the entity's node has no rotation. Its quaternion is about
//(1.2e-16, 1.2e-16, 1.2e-16, -1), the identity's negation.
static void TestNegligibleEntityRotation()
{
    const auto MakeSprite = [](const char* szAngles) {
        return MakeBSPWithEntities(std::string("{\n\"classname\" \"env_sprite\"\n\"origin\" \"0 0 0\"\n\"angles\" \"") + szAngles + "\"\n}\n");
    };

    ConversionRun wholeTurnsRun;
    const auto    wholeTurns = ConvertAndParse(MakeSprite("360 360 360"), {}, wholeTurnsRun);
    const auto    sprite     = FindEntityNode(wholeTurns, s_AppendedEntity);
    Require(sprite >= 0, "the sprite has its node");
    const auto& unrotated = wholeTurns.gltf["nodes"][sprite];
    Require(unrotated["extras"]["goldsrc"]["angleUsage"] == "rotation" && !unrotated.contains("rotation"), "angles of whole turns do not rotate the entity");

    ConversionRun quarterTurnRun;
    const auto    quarterTurn = ConvertAndParse(MakeSprite("0 90 0"), {}, quarterTurnRun);
    Require(quarterTurn.gltf["nodes"][FindEntityNode(quarterTurn, s_AppendedEntity)].contains("rotation"), "a quarter turn rotates the entity");
}

static std::string MakeEnvironmentEntity(const std::string& fields)
{
    return "{\n\"classname\" \"light_environment\"\n\"origin\" \"-16 32 96\"\n" + fields + "}\n";
}

//The node of the directional light generated for an entity, checked like the point light children.
static int EnvironmentLightNode(const Document& document, std::uint32_t entity)
{
    const auto entityNode = FindEntityNode(document, entity);
    Require(entityNode >= 0 && DirectionalLights(document).size() == 1, "the light_environment entity and one directional light are exported");
    const auto& node = document.gltf["nodes"][entityNode];
    Require(!node.value("extensions", json::object()).contains("KHR_lights_punctual") && node.value("children", json::array()).size() == 1, "the original entity remains an empty node with one light child");
    const auto  child     = node["children"][0].get<int>();
    const auto& lightNode = document.gltf["nodes"][child];
    Require(lightNode["name"] == node["name"].get<std::string>() + "_DirectionalLight" && HasOnlyLightExtras(lightNode) && !lightNode.contains("mesh") && !lightNode.contains("translation"), "the light child has no entity identity, mesh or translation");
    Require(lightNode["extensions"]["KHR_lights_punctual"]["light"].get<std::size_t>() == DirectionalLights(document)[0], "the child references the directional light");

    return child;
}

//The direction a light node shines in: glTF lights shine along their local -z.
static Vec3 LightDirection(const Document& document, int node)
{
    const auto matrix = GlobalMatrix(document, node);
    const auto origin = Transform(matrix, {});
    const auto tip    = Transform(matrix, {0, 0, -1});
    const Vec3 delta  = {tip.x - origin.x, tip.y - origin.y, tip.z - origin.z};
    const auto length = std::sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);

    return {delta.x / length, delta.y / length, delta.z / length};
}

//The glTF direction of the GoldSrc sky vector of a pitch and yaw in degrees: CEnvLight aims along
//(cos p cos y, cos p sin y, sin p), and the root turns GoldSrc (x, y, z) into glTF (x, z, -y).
static Vec3 ExpectedSkyDirection(double pitch, double yaw)
{
    constexpr double s_Pi           = 3.14159265358979323846;
    constexpr double s_HalfTurn     = 180;
    const double     pitchRadians   = pitch * s_Pi / s_HalfTurn;
    const double     yawRadians     = yaw * s_Pi / s_HalfTurn;
    const Vec3       goldSrcForward = {std::cos(pitchRadians) * std::cos(yawRadians), std::cos(pitchRadians) * std::sin(yawRadians), std::sin(pitchRadians)};

    return {goldSrcForward.x, goldSrcForward.z, -goldSrcForward.y};
}

//Whether a node's rotation, if it has one, is valid glTF: four components in [-1, 1] of unit length (the validator's
//VALUE_NOT_IN_RANGE and ROTATION_NON_UNIT).
static bool IsValidRotation(const json& node)
{
    constexpr std::size_t s_RotationComponents = 4;

    if (!node.contains("rotation"))
        return true;

    double lengthSquared = 0;

    for (const auto& component : node["rotation"])
    {
        const auto value = component.get<double>();

        if (value < -1 || value > 1)
            return false;

        lengthSquared += value * value;
    }

    return node["rotation"].size() == s_RotationComponents && std::abs(std::sqrt(lengthSquared) - 1) <= s_UnitTolerance;
}

//The default lux per "_light" brightness unit of the environment light.
constexpr float s_DefaultEnvironmentLightScale = 0.2f;

//The default full angular diameter of the environment light's sun disk, in degrees.
constexpr float s_DefaultEnvironmentLightAngularSizeDegrees = 2.0f;

//The glTF JSON of a converted file of format.
static json ParseConvertedJSON(const std::vector<std::uint8_t>& file, OutputFormat format)
{
    return format == OutputFormat::GLB ? ParseGLB(file).gltf : json::parse(file);
}

static void TestEnvironmentLightAngularSize()
{
    constexpr float s_CustomAngularSizesDegrees[] = {0.0f, 0.53f, 5.0f, MaxEnvironmentLightAngularSizeDegrees};
    const auto      file                          = MakeBSPWithEntities(MakeEnvironmentEntity("\"_light\" \"250 240 200 80\"\n\"pitch\" \"-60\"\n\"style\" \"34\"\n\"targetname\" \"sun\"\n"));
    Require(BSPConversionOptions{}.environmentLightAngularSizeDegrees == s_DefaultEnvironmentLightAngularSizeDegrees, "the public sun angular diameter defaults to two degrees");

    for (const auto format : {OutputFormat::GLB, OutputFormat::GLTF})
    {
        BSPConversionOptions options;
        options.format      = format;
        const auto baseline = Convert(file, options);
        Require(baseline.result.bSuccess, "the sun fixture converts in both formats");
        Document baselineDocument;
        baselineDocument.gltf      = ParseConvertedJSON(baseline.result.data, format);
        const auto  baselineNode   = EnvironmentLightNode(baselineDocument, s_AppendedEntity);
        const auto& baselineExtras = baselineDocument.gltf["nodes"][baselineNode]["extras"]["goldsrc"];
        Require(baselineExtras["angularSize"] == s_DefaultEnvironmentLightAngularSizeDegrees && baselineExtras["lightStyle"] == 34 && baselineExtras["targetname"] == "sun", "the default angular diameter preserves the sun's style and name");

        for (const auto degrees : s_CustomAngularSizesDegrees)
        {
            options.environmentLightAngularSizeDegrees = degrees;
            const auto run                             = Convert(file, options);
            Require(run.result.bSuccess && baseline.result.cacheKey != run.result.cacheKey && baseline.result.sourceHash == run.result.sourceHash, "sun angular size changes the options part of the cache key");
            Document document;
            document.gltf   = ParseConvertedJSON(run.result.data, format);
            const auto node = EnvironmentLightNode(document, s_AppendedEntity);
            Require(document.gltf["nodes"][node]["extras"]["goldsrc"]["angularSize"] == degrees, "GLB and glTF export the full sun angular diameter in degrees, including zero and the upper bound");
            Require(baselineDocument.gltf["extensions"]["KHR_lights_punctual"] == document.gltf["extensions"]["KHR_lights_punctual"] &&
                        Near(LightDirection(baselineDocument, baselineNode), LightDirection(document, node), s_UnitTolerance),
                    "angular size preserves the standard lights' illuminance, colors and direction");
        }
    }

    constexpr float s_InvalidAngularSizesDegrees[] = {-1.0f, MaxEnvironmentLightAngularSizeDegrees + 1.0f, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()};
    for (const auto degrees : s_InvalidAngularSizesDegrees)
    {
        BSPConversionOptions options;
        options.environmentLightAngularSizeDegrees = degrees;
        const auto run                             = Convert(file, options);
        Require(ConversionError::InvalidRequest == run.result.error && !run.result.errorMessage.empty() && run.result.data.empty() && run.result.externalFiles.empty(), "invalid sun angular sizes fail before publishing output");
    }
}

static void TestEnvironmentLight()
{
    BSPConversionOptions defaults;
    Require(defaults.environmentLightIntensityScale == s_DefaultEnvironmentLightScale, "the public environment light multiplier defaults to 0.2");

    ConversionRun baselineRun;
    const auto    baseline = ConvertAndParse(MakeConverterTestBSP(), {}, baselineRun);
    Require(DirectionalLights(baseline).empty(), "maps without light_environment have no directional light");

    //Key orders of stock maps (cs_assault, de_dust2) and the angles key alone, which also rotates the entity node.
    struct DirectionCase
    {
        const char* fields;
        double      pitch;
        double      yaw;
        bool        bUnrotated; //the light shines along the light child's axis, which needs no rotation
    };
    const DirectionCase directions[] = {
        {"\"pitch\" \"-60\"\n\"angle\" \"45\"\n", -60, 45, false},
        {"\"angles\" \"0 0 0\"\n\"angle\" \"43\"\n\"pitch\" \"-60\"\n", -60, 43, false},
        {"\"angles\" \"-30 90 0\"\n", -30, 90, false},
        {"\"angles\" \"-30 90 15\"\n\"pitch\" \"-75\"\n", -75, 90, false},
        {"\"pitch\" \"-50\"\n\"_light\" \"255 240 128 45\"\n\"angles\" \"0 150 0\"\n", -50, 150, false}, //de_piranesi
        {"\"angles\" \"0 150 0\"\n\"pitch\" \"-50\"\n", -50, 150, false},
        {"\"pitch\" \"-45\"\n\"angles\" \"-20 180 0\"\n", -45, 180, false},
        {"\"angle\" \"30\"\n\"angles\" \"-20 180 0\"\n\"pitch\" \"0\"\n", -20, 30, false},
        {"\"pitch\" \"-90\"\n", -90, 0, true},
        {"\"angles\" \"0 45 0\"\n\"pitch\" \"-90\"\n", -90, 45, true},
        {"", 0, 0, false}};

    for (const auto& test : directions)
    {
        ConversionRun run;
        const auto    document = ConvertAndParse(MakeBSPWithEntities(MakeEnvironmentEntity(test.fields)), {}, run);
        const auto    node     = EnvironmentLightNode(document, s_AppendedEntity);
        Require(Near(ExpectedSkyDirection(test.pitch, test.yaw), LightDirection(document, node), s_UnitTolerance), "the light shines along the sky vector of the light angles, cancelling the entity rotation");
        Require(IsValidRotation(document.gltf["nodes"][node]), "the light's rotation is a unit quaternion with components in [-1, 1], as glTF requires");
        Require(document.gltf["nodes"][node].contains("rotation") != test.bUnrotated, "a light straight down, its entity's rotation cancelled, has no rotation");
        Require(!HasDiagnostic(run.result, DiagnosticCode::InvalidEntityValue) && !HasDiagnostic(run.result, DiagnosticCode::DuplicateEnvironmentLight), "valid light_environment keys cause no warning");
        Require(run.result.statistics.entityCount == baselineRun.result.statistics.entityCount + 1 && run.result.statistics.pointEntityNodeCount == baselineRun.result.statistics.pointEntityNodeCount + 1, "the light child does not change entity statistics");
    }

    const auto    aimedFields = MakeEnvironmentEntity("\"pitch\" \"-50\"\n\"target\" \"aim\"\n");
    ConversionRun aimedRun;
    const auto    aimed = ConvertAndParse(MakeBSPWithEntities(aimedFields + "{\n\"classname\" \"info_target\"\n\"targetname\" \"aim\"\n\"origin\" \"-16 132 96\"\n}\n"), {}, aimedRun);
    Require(Near(ExpectedSkyDirection(0, 90), LightDirection(aimed, EnvironmentLightNode(aimed, s_AppendedEntity)), s_UnitTolerance), "a target takes precedence over the sun's angle keys");

    //"_light" is read as for point lights; illuminance ignores the scene scale.
    struct LightCase
    {
        const char*           fields;
        std::array<double, 3> contribution;
    };
    const LightCase lights[] = {
        {"", {300, 300, 300}},
        {"\"_light\" \"155 107 235 50\"\n", {155.0 * 50 / 255, 107.0 * 50 / 255, 235.0 * 50 / 255}},
        {"\"_light\" \"250 240 200\"\n", {250, 240, 200}},
        {"\"_light\" \"0 0 0\"\n", {0, 0, 0}}};

    for (const auto& test : lights)
    {
        for (const auto scale : {1.0f, 2.0f})
        {
            BSPConversionOptions options;
            options.scaleFactor = scale;
            ConversionRun run;
            const auto    document  = ConvertAndParse(MakeBSPWithEntities(MakeEnvironmentEntity(std::string("\"pitch\" \"-60\"\n") + test.fields)), options, run);
            const auto    node      = EnvironmentLightNode(document, s_AppendedEntity);
            const auto&   light     = document.gltf["extensions"]["KHR_lights_punctual"]["lights"][DirectionalLights(document)[0]];
            const auto    color     = light.value("color", std::array<double, 3>{1, 1, 1});
            const auto    intensity = light.value("intensity", 1.0);

            if (intensity == 0)
                Require(color == std::array<double, 3>{1, 1, 1}, "zero source contributions export a white zero-intensity light");

            for (std::size_t channel = 0; channel < color.size(); ++channel)
                Require(color[channel] >= 0 && color[channel] <= 1 && std::fabs(color[channel] * intensity - test.contribution[channel] * s_DefaultEnvironmentLightScale) < s_UnitTolerance, "light color times intensity preserves linear source contributions at any scene scale");

            Require(Near(ExpectedSkyDirection(-60, 0), LightDirection(document, node), s_UnitTolerance), "the scene scale does not change the direction");
        }
    }

    const auto file = MakeBSPWithEntities(MakeEnvironmentEntity("\"_light\" \"100\"\n\"pitch\" \"-60\"\n"));
    const auto run  = Convert(file, {});
    Require(run.result.bSuccess, "the light_environment fixture converts");

    for (const auto scale : {0.0f, 0.5f, 4.0f})
    {
        BSPConversionOptions options;
        options.environmentLightIntensityScale = scale;
        ConversionRun scaledRun;
        const auto    document = ConvertAndParse(file, options, scaledRun);
        Require(run.result.cacheKey != scaledRun.result.cacheKey && run.result.sourceHash == scaledRun.result.sourceHash, "the environment light multiplier changes only the options part of the cache key");
        Require(PointLightCount(document) == DirectionalLights(document).size() + 1, "the environment light multiplier does not change point lights");

        if (scale == 0)
            Require(DirectionalLights(document).empty() && !document.gltf["nodes"][FindEntityNode(document, s_AppendedEntity)].contains("children"), "zero disables the directional light and keeps the entity empty");
        else
        {
            const auto& light = document.gltf["extensions"]["KHR_lights_punctual"]["lights"][DirectionalLights(document)[0]];
            Require(std::fabs(100.0 * scale - light.value("intensity", 1.0)) < s_UnitTolerance, "custom multipliers scale the illuminance");
        }
    }

    //A directional light alone still declares the extension.
    BSPConversionOptions noPointLights;
    noPointLights.pointLightIntensityScale = 0;
    ConversionRun sunOnlyRun;
    const auto    sunOnly = ConvertAndParse(file, noPointLights, sunOnlyRun);
    const auto    used    = sunOnly.gltf.value("extensionsUsed", std::vector<std::string>{});
    const auto    req     = sunOnly.gltf.value("extensionsRequired", std::vector<std::string>{});
    Require(PointLightCount(sunOnly) == 1 && std::count(used.begin(), used.end(), "KHR_lights_punctual") == 1 && std::count(req.begin(), req.end(), "KHR_lights_punctual") == 0, "a lone directional light declares the optional extension");
    WriteOutput("converter_environment_light.glb", sunOnlyRun.result.data);

    BSPConversionOptions options;

    for (const auto invalid : {-1.0f, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()})
    {
        options.environmentLightIntensityScale = invalid;
        const auto invalidRun                  = Convert(file, options);
        Require(invalidRun.result.error == ConversionError::InvalidRequest && !invalidRun.result.errorMessage.empty() && invalidRun.result.data.empty(), "invalid environment light scales fail without publishing output");
    }

    options.environmentLightIntensityScale = 1;
    options.bEmbedTextures                 = false;
    const auto overflow                    = Convert(MakeBSPWithEntities(MakeEnvironmentEntity("\"_light\" \"1e300\"\n")), options);
    Require(overflow.result.error == ConversionError::InvalidRequest && overflow.result.data.empty() && overflow.result.externalFiles.empty(), "an unrepresentable final illuminance fails without publishing an asset or images");
    options.bEmbedTextures = true;

    options.environmentLightIntensityScale = 0;
    ConversionRun disabledRun;
    const auto    disabled = ConvertAndParse(MakeBSPWithEntities(MakeEnvironmentEntity("\"_light\" \"bad\"\n") + MakeEnvironmentEntity("\"_light\" \"1e300\"\n")), options, disabledRun);
    Require(DirectionalLights(disabled).empty() && !HasDiagnostic(disabledRun.result, DiagnosticCode::InvalidEntityValue), "disabled conversion skips light parsing, warnings and overflow");
    options.environmentLightIntensityScale = 1;

    //A malformed entity is warned and skipped; the next one is converted.
    ConversionRun malformedRun;
    const auto    malformed = ConvertAndParse(MakeBSPWithEntities(MakeEnvironmentEntity("\"_light\" \"1 2\"\n") + MakeEnvironmentEntity("\"_light\" \"50\"\n")), {}, malformedRun);
    Require(HasDiagnostic(malformedRun.result, DiagnosticCode::InvalidEntityValue) && FindEntityNode(malformed, s_AppendedEntity) >= 0, "a malformed light_environment is reported and keeps its entity");
    EnvironmentLightNode(malformed, s_AppendedEntity + 1);

    ConversionRun badPitchRun;
    ConvertAndParse(MakeBSPWithEntities(MakeEnvironmentEntity("\"pitch\" \"inf\"\n")), {}, badPitchRun);
    Require(HasDiagnostic(badPitchRun.result, DiagnosticCode::InvalidEntityValue), "a nonnumeric pitch is reported");
    ConversionRun soundPitchRun;
    ConvertAndParse(MakeBSPWithEntities("{\n\"classname\" \"ambient_generic\"\n\"origin\" \"0 0 0\"\n\"pitch\" \"inf\"\n}\n"), {}, soundPitchRun);
    Require(!HasDiagnostic(soundPitchRun.result, DiagnosticCode::InvalidEntityValue), "the pitch key of other classes is not an angle");

    //Repeated entities: only the first adds a light, and only different ones are reported.
    const auto    repeatedFields = std::string("\"_light\" \"250 240 200 80\"\n\"pitch\" \"-60\"\n\"angle\" \"122\"\n");
    ConversionRun sameRun;
    const auto    reordered = MakeEnvironmentEntity("\"_light\" \"250 240 200 80\"\n\"pitch\" \"-60\"\n\"angles\" \"0 122 0\"\n");
    const auto    same      = ConvertAndParse(MakeBSPWithEntities(MakeEnvironmentEntity(repeatedFields) + reordered), {}, sameRun);
    const auto    sameNode  = EnvironmentLightNode(same, s_AppendedEntity);
    const auto&   second    = same.gltf["nodes"][FindEntityNode(same, s_AppendedEntity + 1)];
    Require(sameNode >= 0 && !second.contains("children") && !HasDiagnostic(sameRun.result, DiagnosticCode::DuplicateEnvironmentLight), "an identical repeated light_environment adds no light and no warning");

    for (const auto* szOther : {"\"_light\" \"250 240 200 90\"\n\"pitch\" \"-60\"\n\"angle\" \"122\"\n", "\"_light\" \"250 240 200 80\"\n\"pitch\" \"-50\"\n\"angle\" \"122\"\n"})
    {
        ConversionRun differentRun;
        const auto    different = ConvertAndParse(MakeBSPWithEntities(MakeEnvironmentEntity(repeatedFields) + MakeEnvironmentEntity(szOther)), {}, differentRun);
        EnvironmentLightNode(different, s_AppendedEntity);
        Require(HasDiagnostic(differentRun.result, DiagnosticCode::DuplicateEnvironmentLight), "a different repeated light_environment is reported and not converted");
    }

    options.bPreservePointEntities = false;
    ConversionRun omittedRun;
    const auto    omitted = ConvertAndParse(file, options, omittedRun);
    Require(DirectionalLights(omitted).empty() && FindEntityNode(omitted, s_AppendedEntity) < 0, "omitting point entities also omits the directional light");
}

//A light_spot appended to the fixture's entities (s_AppendedEntity), with fields.
static std::string MakeSpotLightEntity(const std::string& fields)
{
    return "{\n\"classname\" \"light_spot\"\n\"origin\" \"-16 32 96\"\n\"_light\" \"255 255 128 60\"\n" + fields + "}\n";
}

//The spot light of the light child of an entity, checked like the point light children, and the child's node.
static const json& EntitySpotLight(const Document& document, std::uint32_t entity, int& lightNode)
{
    const auto entityNode = FindEntityNode(document, entity);
    Require(entityNode >= 0 && PointLightCount(document) == 2, "the light_spot entity and a light besides the fixture's are exported");
    const auto& node = document.gltf["nodes"][entityNode];
    Require(node.value("children", json::array()).size() == 1, "the light_spot entity has one light child");
    lightNode         = node["children"][0].get<int>();
    const auto& child = document.gltf["nodes"][lightNode];
    Require(child["name"] == node["name"].get<std::string>() + "_SpotLight" && HasOnlyLightExtras(child) && !child.contains("mesh") && !child.contains("translation"), "the spot light child has no entity identity, mesh or translation");
    Require(IsValidRotation(child), "the spot light's rotation is a unit quaternion with components in [-1, 1], as glTF requires");
    const auto& light = document.gltf["extensions"]["KHR_lights_punctual"]["lights"][child["extensions"]["KHR_lights_punctual"]["light"].get<int>()];
    Require(light["type"] == "spot" && !light.contains("range"), "the light is a spot with inverse-square falloff and no range cutoff");

    return light;
}

//The spot cone in degrees, back from the radians glTF writes.
constexpr double s_RadiansToDegrees = 180 / 3.14159265358979323846;

//light_spot entities become glTF spot lights (#2513), calibrated as point lights, with qrad's cone. Spot lights follow
//the point light options.
static void TestSpotLightCones()
{
    constexpr double s_SpotPeak     = 255.0 * 60 / 255;
    constexpr double s_DefaultCone  = 10;
    constexpr double s_RightAngle   = 90;
    constexpr double s_PowerOfTwo   = 32;
    constexpr double s_DenormalCone = 1e-323;

    struct ConeCase
    {
        const char* fields;
        double      inner;
        double      outer;
        const char* szWarnedKey;
    };
    const ConeCase cones[] = {
        {"\"_cone\" \"30\"\n\"_cone2\" \"60\"\n", 30, 60, nullptr},
        {"", s_DefaultCone, s_DefaultCone, nullptr},
        {"\"_cone\" \"0\"\n\"_cone2\" \"25\"\n", s_DefaultCone, 25, nullptr},
        {"\"_cone\" \"40\"\n\"_cone2\" \"20\"\n", 40, 40, nullptr},
        {"\"_cone\" \"32\"\n", s_PowerOfTwo, s_PowerOfTwo, nullptr},
        {"\"_cone\" \"90\"\n", s_RightAngle, s_RightAngle, nullptr},
        {"\"_cone\" \"1e-323\"\n", s_DenormalCone, s_DenormalCone, nullptr},
        {"\"_cone\" \"30\"\n\"_cone2\" \"120\"\n", 30, s_RightAngle, "spot light's cone is wider"},
        {"\"_cone\" \"bad\"\n", s_DefaultCone, s_DefaultCone, "key \"_cone\""},
        {"\"_cone\" \"   \"\n\"_cone2\" \"30\"\n", s_DefaultCone, 30, "key \"_cone\""},
        {"\"_cone2\" \"-5\"\n", s_DefaultCone, s_DefaultCone, "key \"_cone2\""},
        {"\"_cone2\" \"inf\"\n", s_DefaultCone, s_DefaultCone, "key \"_cone2\""}};

    for (std::size_t test = 0; test < std::size(cones); ++test)
    {
        const auto&   cone = cones[test];
        ConversionRun run;
        const auto    document = ConvertAndParse(MakeBSPWithEntities(MakeSpotLightEntity(std::string("\"pitch\" \"-30\"\n\"angles\" \"0 315 0\"\n") + cone.fields)), {}, run);
        int           node{};
        const auto&   light = EntitySpotLight(document, s_AppendedEntity, node);
        const auto    inner = light["spot"].value("innerConeAngle", 0.0);
        const auto    outer = light["spot"].value("outerConeAngle", 0.0);
        Require(std::fabs(cone.outer - outer * s_RadiansToDegrees) < s_UnitTolerance && std::fabs(cone.inner - inner * s_RadiansToDegrees) < s_UnitTolerance, "the cone is qrad's, narrowed to the right angle glTF allows");
        Require(inner >= 0 && inner < outer && outer <= s_RightAngle / s_RadiansToDegrees, "the cone angles are in the order and range glTF requires");
        Require(static_cast<float>(inner) < static_cast<float>(outer), "the cone angles are in order also read as floats");
        Require(IsNearIntensity(CalibratedPointLightIntensity(s_SpotPeak), light.value("intensity", 1.0)), "a spot light is calibrated as a point light");
        Require(Near(ExpectedSkyDirection(-30, 315), LightDirection(document, node), s_UnitTolerance), "the spot light shines along the sky vector of its light angles, cancelling the entity rotation");

        if (cone.szWarnedKey)
            Require(HasDiagnosticSaying(run.result, DiagnosticCode::InvalidEntityValue, cone.szWarnedKey), "a malformed or too wide cone is reported by its key");
        else
            Require(!HasDiagnostic(run.result, DiagnosticCode::InvalidEntityValue), "a valid cone is not reported");

        if (test == 0)
            WriteOutput("converter_spot_lights.glb", run.result.data);
    }

    BSPConversionOptions options;
    options.pointLightIntensityScale = 0;
    ConversionRun offRun;
    const auto    off = ConvertAndParse(MakeBSPWithEntities(MakeSpotLightEntity("")), options, offRun);
    Require(PointLightCount(off) == 0 && FindEntityNode(off, s_AppendedEntity) >= 0, "a point light multiplier of 0 omits spot lights too");
}

//qrad aims a spot light by "pitch" and "angle" before "angles", whatever their order; de_piranesi writes "angles" last.
//Angle keys that are not finite are reported when the entity is read and read as 0 here.
static void TestSpotLightAim()
{
    struct AimCase
    {
        const char* fields;
        double      pitch;
        double      yaw;
        bool        bWarning;
    };
    constexpr double s_StraightUp   = 90;
    constexpr double s_StraightDown = -90;
    const AimCase    aims[]         = {
        {"\"angles\" \"-45 30 0\"\n", -45, 30, false},
        {"\"angles\" \"-45 30 0\"\n\"pitch\" \"-60\"\n", -60, 30, false},
        {"\"angle\" \"60\"\n\"angles\" \"-20 10 0\"\n", -20, 60, false},
        {"\"angle\" \"-1\"\n", s_StraightUp, 0, false},
        {"\"angle\" \"-2\"\n", s_StraightDown, 0, false},
        {"\"angle\" \"-1\"\n\"pitch\" \"-30\"\n", s_StraightDown, 0, false},
        {"\"angle\" \"-1\"\n\"pitch\" \"270\"\n", s_StraightDown, 0, false},
        {"\"angle\" \"-2\"\n\"pitch\" \"-270\"\n", s_StraightUp, 0, false},
        {"\"pitch\" \"nan\"\n\"angles\" \"-30 315 0\"\n", -30, 315, true},
        {"\"angle\" \"inf\"\n\"angles\" \"-20 10 0\"\n", -20, 10, true},
        {"\"pitch\" \"1e100\"\n\"angles\" \"-45 30 0\"\n", -45, 30, true},
        {"\"angles\" \"-45 nan 0\"\n", -45, 0, true}};

    for (const auto& aim : aims)
    {
        ConversionRun run;
        const auto    document = ConvertAndParse(MakeBSPWithEntities(MakeSpotLightEntity(aim.fields)), {}, run);
        int           node{};
        EntitySpotLight(document, s_AppendedEntity, node);
        Require(Near(ExpectedSkyDirection(aim.pitch, aim.yaw), LightDirection(document, node), s_UnitTolerance), "a spot light is aimed by qrad's rule for its keys, a key that is not finite read as 0");
        Require(aim.bWarning == HasDiagnostic(run.result, DiagnosticCode::InvalidEntityValue), "angle keys that are not finite, and only those, are reported");
    }
}

//qrad aims a spot light at the first entity its target names, whatever its angles, at the map's origin when that
//entity has none. A target that names no entity, or one at the light's origin, is reported and the angles aim the light.
static void TestSpotLightTargets()
{
    constexpr double s_LightX = -16;
    constexpr double s_LightY = 32;
    constexpr double s_LightZ = 96;

    const std::string target = "{\n\"classname\" \"info_target\"\n\"targetname\" \"aim\"\n\"origin\" \"-16 132 96\"\n}\n";
    ConversionRun     aimedRun;
    const auto        aimed = ConvertAndParse(MakeBSPWithEntities(MakeSpotLightEntity("\"pitch\" \"-30\"\n\"target\" \"aim\"\n") + target), {}, aimedRun);
    int               aimedNode{};
    EntitySpotLight(aimed, s_AppendedEntity, aimedNode);
    Require(Near(ExpectedSkyDirection(0, 90), LightDirection(aimed, aimedNode), s_UnitTolerance) && !HasDiagnostic(aimedRun.result, DiagnosticCode::InvalidEntityValue), "a spot light shines at its target");

    const std::string unplaced = "{\n\"classname\" \"info_target\"\n\"targetname\" \"aim\"\n}\n";
    ConversionRun     firstRun;
    const auto        first = ConvertAndParse(MakeBSPWithEntities(MakeSpotLightEntity("\"target\" \"aim\"\n") + unplaced + target), {}, firstRun);
    int               firstNode{};
    EntitySpotLight(first, s_AppendedEntity, firstNode);
    const double distance = std::sqrt(s_LightX * s_LightX + s_LightY * s_LightY + s_LightZ * s_LightZ);
    const double pitch    = std::asin(-s_LightZ / distance) * s_RadiansToDegrees;
    const double yaw      = std::atan2(-s_LightY, -s_LightX) * s_RadiansToDegrees;
    Require(Near(ExpectedSkyDirection(pitch, yaw), LightDirection(first, firstNode), s_UnitTolerance) && !HasDiagnostic(firstRun.result, DiagnosticCode::InvalidEntityValue), "a spot light shines at the first entity its target names, at the map's origin without one of its own");

    struct MisaimCase
    {
        const char* fields;
        const char* entities;
        const char* szReason;
    };
    const MisaimCase misaims[] = {
        {"\"target\" \"nowhere\"\n", "", "names no entity"},
        {"\"target\" \"here\"\n", "{\n\"classname\" \"info_target\"\n\"targetname\" \"here\"\n\"origin\" \"-16 32 96\"\n}\n", "at the light's origin"}};

    for (const auto& misaim : misaims)
    {
        ConversionRun run;
        const auto    document = ConvertAndParse(MakeBSPWithEntities(MakeSpotLightEntity(std::string("\"pitch\" \"-30\"\n\"angle\" \"45\"\n") + misaim.fields) + misaim.entities), {}, run);
        int           node{};
        EntitySpotLight(document, s_AppendedEntity, node);
        Require(Near(ExpectedSkyDirection(-30, 45), LightDirection(document, node), s_UnitTolerance), "the light angles aim a spot light whose target cannot");
        Require(HasDiagnosticSaying(run.result, DiagnosticCode::InvalidEntityValue, misaim.szReason), "a target that cannot aim the spot light is reported with the reason");
    }
}

//16.8 Special surfaces keep their GoldSrc semantics; textures come from the resolver, WADs or the BSP itself.
static void TestSpecialSurfaces()
{
    ConversionRun run;
    const auto    document = ConvertAndParse(MakeConverterTestBSP(), {}, run);

    const auto surface = ModelMesh(document, 0, "surface");
    const auto water   = ModelMesh(document, 0, "water");

    const auto& waterMaterial = FaceMaterial(document, water, TestBSPWaterFace);
    Require(waterMaterial["extras"]["goldsrc"]["surfaceType"] == "water" && waterMaterial["extras"]["goldsrc"]["liquidType"] == "water" && waterMaterial["doubleSided"] == true, "water material");

    //Transmission is tinted by the base color: transmissive water keeps it white and names its texture in the extras.
    const std::vector<double> white{1, 1, 1, 1};
    const auto                liquidTexture = waterMaterial["extras"]["goldsrc"].value("liquidTexture", s_NoTexture);
    Require(!waterMaterial["pbrMetallicRoughness"].contains("baseColorTexture") && waterMaterial["pbrMetallicRoughness"].value("baseColorFactor", white) == white, "transmissive water keeps a white base color");
    Require(liquidTexture >= 0 && liquidTexture < static_cast<int>(document.gltf["textures"].size()) && waterMaterial["extras"]["goldsrc"]["missingTexture"] == false, "the water texture is resolved from the WAD and named by the extras");

    //Water is a thin dielectric boundary: water-smooth, fully transmissive, refracting by the default IOR.
    const BSPConversionOptions defaults;
    Require(std::fabs(waterMaterial["pbrMetallicRoughness"]["roughnessFactor"].get<double>() - defaults.waterRoughness) < s_UnitTolerance, "water is smooth by default");
    Require(std::fabs(waterMaterial["extensions"]["KHR_materials_transmission"]["transmissionFactor"].get<double>() - defaults.waterTransmissionFactor) < s_UnitTolerance, "water is fully transmissive by default");
    Require(std::fabs(waterMaterial["extensions"]["KHR_materials_ior"]["ior"].get<double>() - defaults.waterIOR) < s_UnitTolerance, "water refracts by its default IOR");

    const auto& grate = FaceMaterial(document, surface, TestBSPGrateSlot);
    Require(grate["alphaMode"] == "MASK" && grate["extras"]["goldsrc"]["alphaTest"] == true && grate["extras"]["goldsrc"]["embedded"] == true, "masked textures are alpha tested");

    const auto& trigger = FaceMaterial(document, surface, TestBSPTriggerFace);
    Require(trigger["extras"]["goldsrc"]["texSpecial"] == true && trigger["extras"]["goldsrc"]["lightmapped"] == false && trigger["extras"]["goldsrc"]["scroll"]["width"] == TestBSPTextureSize, "TEX_SPECIAL surfaces are unlit and tiled");

    const auto& wall = FaceMaterial(document, surface, TestBSPWallSlot);
    Require(wall["extras"]["goldsrc"]["missingTexture"] == true && !wall["pbrMetallicRoughness"].contains("baseColorTexture"), "unresolved textures use a placeholder");
    Require(wall["extras"]["goldsrc"]["originalTextureName"] == "wall" && wall["extras"]["goldsrc"]["miptexIndex"] == TestBSPWallSlot, "the placeholder keeps the texture's identity");
    Require(HasDiagnostic(run.result, DiagnosticCode::MissingTexture) && run.result.statistics.missingTextureCount == 1, "the missing texture is reported");

    //The floor's embedded pixels go through its palette.
    const auto& floor   = FaceMaterial(document, surface, 0);
    const auto& texture = document.gltf["textures"][floor["pbrMetallicRoughness"]["baseColorTexture"]["index"].get<int>()];
    const auto& image   = document.gltf["images"][texture["source"].get<int>()];

    std::size_t bytes{};
    const auto* pPNG = ViewBytes(document, image["bufferView"].get<int>(), bytes);

    auto png = DecodeTestPNG(pPNG, bytes);
    Require(png.width == static_cast<int>(TestBSPFloorWidth) && png.height == static_cast<int>(TestBSPFloorHeight), "the embedded floor decodes");

    constexpr std::uint32_t s_SampleTexel = 77;
    const auto              color         = ConverterTestPaletteColor(ConverterTestTexel(s_SampleTexel));
    const auto*             pTexels       = png.texels.data();
    Require(pTexels[s_SampleTexel * 4] == color[0] && pTexels[s_SampleTexel * 4 + 1] == color[1] && pTexels[s_SampleTexel * 4 + 2] == color[2] && pTexels[s_SampleTexel * 4 + 3] == 255, "palette colors");

    //The grate's index 255 is transparent black.
    const auto& grateTexture = document.gltf["textures"][grate["pbrMetallicRoughness"]["baseColorTexture"]["index"].get<int>()];
    pPNG                     = ViewBytes(document, document.gltf["images"][grateTexture["source"].get<int>()]["bufferView"].get<int>(), bytes);
    png                      = DecodeTestPNG(pPNG, bytes);
    pTexels                  = png.texels.data();
    Require(!png.texels.empty() && pTexels[ConverterTestTransparent * 4 + 3] == 0 && pTexels[ConverterTestTransparent * 4] == 0 && pTexels[4 + 3] == 255, "index 255 of '{' textures is transparent");

    //Each image is shared: the floor, used by models 0 and 2, is resolved once.
    Require(std::count(run.requested.begin(), run.requested.end(), "floor") == 1, "every texture is resolved once");
}

//A TEX_SPECIAL face wider than GoldSrc's 512-unit surface extent limit (as the aaatrigger brushes of c1a3b and c1a4)
//converts although the caller binds no texture: the file is validated with every miptex slot bound, as the engine
//loads it, so the face keeps its texinfo flags.
static void TestSpecialFaceExtents()
{
    //The trigger's texture axes scaled so that its quad spans 1024 texels on both axes.
    constexpr float       s_AxisScale      = 16;
    constexpr std::size_t s_TexInfoSOffset = 0;
    constexpr std::size_t s_TexInfoTOffset = 5 * sizeof(float);
    const auto            triggerTexInfo   = static_cast<std::size_t>(TestBSPTriggerSlot) * TestBSPTexInfoBytes;

    std::uint32_t scaleBits{};
    std::memcpy(&scaleBits, &s_AxisScale, sizeof(scaleBits));

    auto lumps = MakeConverterTestLumps();
    PatchUInt32(lumps[BSPTexInfoLump], triggerTexInfo + s_TexInfoSOffset, scaleBits);
    PatchUInt32(lumps[BSPTexInfoLump], triggerTexInfo + s_TexInfoTOffset, scaleBits);

    ConversionRun run;
    const auto    document = ConvertAndParse(AssembleTestBSP(lumps), {}, run);

    const auto faces = MeshFaces(document, ModelMesh(document, ConverterTestSharedModel, "surface"));
    Require(faces.count(TestBSPTriggerFace) == 1 && FaceMaterial(document, ModelMesh(document, ConverterTestSharedModel, "surface"), TestBSPTriggerFace)["extras"]["goldsrc"]["texSpecial"] == true,
            "a TEX_SPECIAL face beyond the surface extent limit converts without caller bindings");
}

//A miptex whose name contains '~' is asked for by its stored name, as the engine finds it in the WADs, and keeps the
//engine's name (third character blanked) as its texture name.
static void TestTildeTextureName()
{
    constexpr char        s_StoredName[] = "~wall";
    constexpr char        s_EngineName[] = "~w ll";
    constexpr std::size_t s_MiptexTable  = sizeof(std::int32_t);
    constexpr std::size_t s_NameBytes    = 16;

    auto       lumps  = MakeConverterTestLumps();
    auto&      lump   = lumps[BSPTextureLump];
    const auto record = ReadUInt32(lump, s_MiptexTable + TestBSPWallSlot * sizeof(std::int32_t));

    std::fill(lump.begin() + record, lump.begin() + record + s_NameBytes, std::uint8_t{0});
    std::copy(std::begin(s_StoredName), std::end(s_StoredName) - 1, lump.begin() + record);

    const auto file = AssembleTestBSP(lumps);
    const auto wad  = MakeConverterTestWAD(s_StoredName, TestBSPTextureSize, TestBSPTextureSize);

    std::vector<std::string> requested;

    ConversionRequest request;
    request.asset.szIdentifier = "maps/converter_test.bsp";
    request.asset.pFile        = file.data();
    request.asset.fileBytes    = static_cast<std::uint32_t>(file.size());
    request.textureResolver    = [&wad, &requested](const TextureRequest& textureRequest, ResolvedTexture& texture) {
        requested.push_back(textureRequest.szName);
        return textureRequest.kind == TextureKind::Miptex && FindWAD3Texture(wad.data(), wad.size(), textureRequest.szName, &texture);
    };

    const auto result = ConvertRequest(request);
    Require(result.bSuccess && std::find(requested.begin(), requested.end(), s_StoredName) != requested.end(), "a '~' miptex is asked for by its stored name");

    const auto  document = ParseGLB(result.data);
    const auto& wall     = FaceMaterial(document, ModelMesh(document, 0, "surface"), TestBSPWallSlot);
    Require(wall["pbrMetallicRoughness"].contains("baseColorTexture") && wall["extras"]["goldsrc"]["missingTexture"] == false, "a '~' miptex resolves from the WAD");
    Require(wall["extras"]["goldsrc"]["originalTextureName"] == s_EngineName && wall["extras"]["goldsrc"]["storedTextureName"] == s_StoredName, "a '~' miptex keeps the engine's name and its stored name");
}

//16.9 By default the GLB holds no BSP spatial data, and everything that renders is still there.
static void TestDefaultSpatialDataOff()
{
    ConversionRun run;
    const auto    document = ConvertAndParse(MakeConverterTestBSP(), {}, run);

    Require(!document.Goldsrc().contains("spatialData") && run.result.statistics.visibilityDataBytes == 0 && run.result.statistics.collisionDataBytes == 0, "no spatial data by default");

    //Every buffer view is an accessor's or an image's.
    std::set<int> used;

    for (const auto& accessor : document.gltf["accessors"])
        used.insert(accessor["bufferView"].get<int>());

    for (const auto& image : document.gltf["images"])
        used.insert(image["bufferView"].get<int>());

    Require(used.size() == document.gltf["bufferViews"].size(), "no buffer view holds BSP spatial data");
    Require(!HasDiagnostic(run.result, DiagnosticCode::ConversionFailure) && run.result.statistics.skyFaceCount == 2 && run.result.statistics.waterFaceCount == 2 && run.result.statistics.brushEntityNodeCount == 4, "rendering data is complete without spatial data");
}

//Raw BSP30 records read back from an exported buffer view.
static std::int32_t ReadInt32(const std::uint8_t* pBytes)
{
    std::int32_t value;
    std::memcpy(&value, pBytes, sizeof(value));

    return value;
}

static std::int16_t ReadInt16(const std::uint8_t* pBytes)
{
    std::int16_t value;
    std::memcpy(&value, pBytes, sizeof(value));

    return value;
}

static float ReadFloat(const std::uint8_t* pBytes)
{
    float value;
    std::memcpy(&value, pBytes, sizeof(value));

    return value;
}

//A lump of the spatial data: its bytes and record count.
struct SpatialLump
{
    const std::uint8_t* pData{};
    std::size_t         bytes{};
};

static SpatialLump GetSpatialLump(const Document& document, const json& description)
{
    SpatialLump lump;

    if (description.contains("bufferView"))
    {
        lump.pData = ViewBytes(document, description["bufferView"].get<int>(), lump.bytes);
        Require(lump.bytes == description["byteLength"].get<std::size_t>(), "lump lengths match their buffer view");
    }

    return lump;
}

constexpr std::size_t s_PlaneBytes     = 20;
constexpr std::size_t s_NodeBytes      = 24;
constexpr std::size_t s_LeafBytes      = 28;
constexpr std::size_t s_ClipNodeBytes  = 8;
constexpr std::size_t s_NodeChildren   = 4;
constexpr std::size_t s_LeafVisibility = 4;
constexpr std::size_t s_LeafFirstMark  = 20;
constexpr std::size_t s_LeafMarkCount  = 22;

static double PlaneDistance(const SpatialLump& planes, std::int32_t plane, const Vec3& point)
{
    const auto* pPlane = planes.pData + plane * s_PlaneBytes;

    return ReadFloat(pPlane) * point.x + ReadFloat(pPlane + 4) * point.y + ReadFloat(pPlane + 8) * point.z - ReadFloat(pPlane + 12);
}

//16.10 Exported visibility answers PVS queries as the world built from the BSP does.
static void TestVisibilityExport()
{
    BSPConversionOptions options;
    options.bEmbedBSPVisibilityData = true;

    const auto    file = MakeConverterTestBSP();
    ConversionRun run;
    const auto    document = ConvertAndParse(file, options, run);
    WriteOutput("converter_visibility.glb", run.result.data);

    const auto& visibility = document.Goldsrc()["spatialData"]["visibility"];
    Require(visibility["present"] == true && visibility["encoding"] == "goldsrc-bsp30" && !document.Goldsrc()["spatialData"].contains("collision"), "visibility alone is exported");
    Require(run.result.statistics.visibilityDataBytes == visibility["byteLength"].get<std::uint64_t>() && run.result.statistics.visibilityDataBytes > 0, "visibility byte count");

    const auto& lumps        = visibility["lumps"];
    const auto  planes       = GetSpatialLump(document, lumps["planes"]);
    const auto  nodes        = GetSpatialLump(document, lumps["nodes"]);
    const auto  leaves       = GetSpatialLump(document, lumps["leaves"]);
    const auto  markSurfaces = GetSpatialLump(document, lumps["markSurfaces"]);
    const auto  rows         = GetSpatialLump(document, lumps["visibility"]);
    const auto  rootNode     = visibility["rootNode"].get<std::int32_t>();
    const auto  leafCount    = visibility["visibleLeafCount"].get<std::uint32_t>();

    //The reference: the BSPWorld of the same file.
    BSPAssetView asset;
    asset.pFile     = file.data();
    asset.fileBytes = static_cast<std::uint32_t>(file.size());

    BSPWorld world;
    Require(BuildBSPWorld(asset, world) == ErrorCode::None, "build the reference world");

    const Vec3 points[] = {{10, 10, 5}, {2000, 0, 0}, {10, 10, -5}};

    for (const auto& point : points)
    {
        //Leaf of the point from the exported tree.
        auto child = rootNode;

        while (child >= 0)
        {
            const auto* pNode = nodes.pData + child * s_NodeBytes;
            child             = ReadInt16(pNode + s_NodeChildren + (PlaneDistance(planes, ReadInt32(pNode), point) > 0 ? 0 : sizeof(std::int16_t)));
        }

        const auto leaf = static_cast<std::uint32_t>(-1 - child);
        Require(leaf == FindBSPLeaf(world, {static_cast<float>(point.x), static_cast<float>(point.y), static_cast<float>(point.z)}), "the exported tree finds the same leaf");

        if (leaf == BSPSolidLeaf)
            continue;

        //Decode the leaf's row and collect the faces its visible leaves list.
        const auto           offset = ReadInt32(leaves.pData + leaf * s_LeafBytes + s_LeafVisibility);
        std::vector<uint8_t> row((leafCount + 7) / 8);

        for (std::size_t written = 0, in = static_cast<std::size_t>(offset); written < row.size();)
        {
            const auto value = rows.pData[in++];

            if (value)
                row[written++] = value;
            else
                written += rows.pData[in++];
        }

        std::set<std::uint32_t> faces;

        for (std::uint32_t visible = 0; visible < leafCount; ++visible)
        {
            if (!((row[visible / 8] >> (visible % 8)) & 1))
                continue;

            const auto*   pLeaf = leaves.pData + (visible + 1) * s_LeafBytes;
            std::uint16_t first, count;
            std::memcpy(&first, pLeaf + s_LeafFirstMark, sizeof(first));
            std::memcpy(&count, pLeaf + s_LeafMarkCount, sizeof(count));

            for (std::uint32_t mark = first; mark < first + count; ++mark)
            {
                std::uint16_t face;
                std::memcpy(&face, markSurfaces.pData + mark * sizeof(face), sizeof(face));
                faces.insert(face);
            }
        }

        //The drawn faces among them are the world's visible surfaces.
        std::vector<std::uint8_t> visibleSurfaces;
        std::vector<std::uint8_t> visibleWater;
        FindBSPVisibleSurfaces(world, leaf, visibleSurfaces, visibleWater);

        for (std::uint32_t face = 0; face < TestBSPFaceCount; ++face)
        {
            const auto* pFace = FindBSPSubmodelFace(world, 0, face);

            if (pFace->surface != BSPNoSurface)
                Require((faces.count(face) == 1) == (visibleSurfaces[pFace->surface] != 0), "the exported PVS shows the same surfaces");
        }
    }
}

//16.11 Exported collision data keeps the clipnodes, hulls and contents.
static void TestCollisionExport()
{
    BSPConversionOptions options;
    options.bEmbedBSPCollisionData = true;

    const auto    file = MakeConverterTestBSP();
    ConversionRun run;
    const auto    document = ConvertAndParse(file, options, run);
    WriteOutput("converter_collision.glb", run.result.data);

    const auto& collision = document.Goldsrc()["spatialData"]["collision"];
    Require(collision["present"] == true && !document.Goldsrc()["spatialData"].contains("visibility") && run.result.statistics.collisionDataBytes > 0, "collision alone is exported");
    Require(collision["hulls"].size() == 4 && collision["hulls"][1]["mins"] == json::array({-16.0, -16.0, -36.0}) && collision["models"].size() == ConverterTestModelCount, "hulls and model roots");

    const auto planes    = GetSpatialLump(document, collision["lumps"]["planes"]);
    const auto clipNodes = GetSpatialLump(document, collision["lumps"]["clipNodes"]);
    Require(clipNodes.bytes == 2 * s_ClipNodeBytes, "both clipnodes are exported");

    //Hull 1 point contents through the exported clipnodes from model 0's root.
    auto contents = [&](const Vec3& point) {
        auto node = collision["models"][0]["headNodes"][1].get<std::int32_t>();

        while (node >= 0)
        {
            const auto* pClipNode = clipNodes.pData + node * s_ClipNodeBytes;
            node                  = ReadInt16(pClipNode + sizeof(std::int32_t) + (PlaneDistance(planes, ReadInt32(pClipNode), point) >= 0 ? 0 : sizeof(std::int16_t)));
        }

        return node;
    };

    Require(contents({10, 10, 5}) == ConverterTestContentsEmpty && contents({10, 10, -5}) == ConverterTestContentsSolid && contents({2000, 0, -5}) == ConverterTestContentsEmpty, "hull contents");

    //Both kinds share the lumps they have in common.
    options.bEmbedBSPVisibilityData = true;

    ConversionRun bothRun;
    const auto    both = ConvertAndParse(file, options, bothRun);
    const auto&   data = both.Goldsrc()["spatialData"];
    Require(data["visibility"]["lumps"]["planes"]["bufferView"] == data["collision"]["lumps"]["planes"]["bufferView"], "shared lumps are stored once");
}

//16.12 The Blue Shift layout converts to the same asset.
static void TestBlueShift()
{
    ConversionRun goldsrcRun;
    ConversionRun blueShiftRun;

    auto goldsrc   = ConvertAndParse(MakeConverterTestBSP(BSPLayout::GoldSrc), {}, goldsrcRun);
    auto blueShift = ConvertAndParse(MakeConverterTestBSP(BSPLayout::BlueShift), {}, blueShiftRun, BSPLayout::BlueShift);
    WriteOutput("converter_blueshift.glb", blueShiftRun.result.data);

    Require(blueShift.Goldsrc()["sourceFormat"] == "BSP30_BlueShift", "the layout is recorded");
    Require(goldsrcRun.result.cacheKey != blueShiftRun.result.cacheKey, "the layout is part of the cache key");

    for (auto* pDocument : {&goldsrc, &blueShift})
    {
        auto& extras = pDocument->gltf["asset"]["extras"]["goldsrc"];
        extras.erase("sourceFormat");
        extras.erase("sourceHash");
    }

    Require(goldsrc.gltf == blueShift.gltf && goldsrc.bin == blueShift.bin, "both layouts convert to the same document");
}

//16.13 A Sven Co-op map keeps SvEngine's extents: its floor's T axis starts at -192384 and spans 128 texture units,
//which GoldSrc rejects. GoldSrc's CalcSurfaceExtents, which starts the largest T at -99999, would give the floor
//thousands of lightmap rows; SvEngine's bounds give 9, and the face record has the size the atlas packs.
static void TestSvEngine()
{
    constexpr float         s_TMinimum  = -192384.0f;
    constexpr float         s_TExtent   = 128.0f;
    constexpr std::uint32_t s_LuxelSize = 16;
    const float             tVector[GoldSrcRender::BSPTextureVectorSize]{0, s_TExtent / TestBSPQuadSize, 0, s_TMinimum};

    auto lumps = MakeConverterTestLumps();
    std::memcpy(lumps[GoldSrcRender::BSPTexInfoLump].data() + TestBSPFloorSlot * TestBSPTexInfoBytes + sizeof(tVector), tVector, sizeof(tVector));

    const auto file = AssembleTestBSP(lumps, BSPLayout::SvEngine);
    Require(Convert(file, {}).result.error == ConversionError::InvalidBSP, "GoldSrc rejects the face past its bounds");

    ConversionRun run;
    const auto    document = ConvertAndParse(file, {}, run, BSPLayout::SvEngine);
    WriteOutput("converter_svengine.glb", run.result.data);

    Require(document.Goldsrc()["sourceFormat"] == "BSP30_SvEngine" && run.result.cacheKey.find("BSP30_SvEngine") != std::string::npos, "the layout is recorded and keyed");

    //Columns: textureMinT 16, lightmapHeight 9.
    const auto floor = MeshFaces(document, ModelMesh(document, 0, "surface")).find(TestBSPFloorFace)->second.record;
    Require(floor[16] == static_cast<std::int32_t>(s_TMinimum) && floor[9] == static_cast<std::uint32_t>(s_TExtent) / s_LuxelSize + 1, "the floor keeps SvEngine's extents and lightmap height");
}

//16.13 Invalid input fails with an explicit error.
static void TestInvalidInput()
{
    auto expectError = [](const std::vector<std::uint8_t>& file, ConversionError error, const char* pMessage) {
        const auto run = Convert(file, {});
        Require(!run.result.bSuccess && run.result.error == error && !run.result.errorMessage.empty() && run.result.data.empty(), pMessage);
    };

    auto truncated = MakeConverterTestBSP();
    truncated.resize(truncated.size() / 2);
    expectError(truncated, ConversionError::InvalidBSP, "a truncated file is rejected");

    auto badOffset = MakeConverterTestBSP();
    PatchUInt32(badOffset, BSPLumpTableOffset + BSPFaceLump * BSPLumpEntryBytes, static_cast<std::uint32_t>(badOffset.size()));
    expectError(badOffset, ConversionError::InvalidBSP, "a lump out of the file is rejected");

    auto lumps = MakeConverterTestLumps();
    PatchUInt16(lumps[BSPFaceLump], TestBSPFaceEdgesOffset, std::numeric_limits<std::uint16_t>::max());
    expectError(AssembleTestBSP(lumps), ConversionError::InvalidBSP, "a face with edges out of range is rejected");

    expectError(AssembleTestBSP(MakeConverterTestLumps("{\n\"classname\" \"worldspawn\"\n")), ConversionError::InvalidEntityLump, "an unterminated entity is rejected");
    expectError(AssembleTestBSP(MakeConverterTestLumps("\"classname\" \"worldspawn\"\n}\n")), ConversionError::InvalidEntityLump, "an entity without brace is rejected");
    expectError({}, ConversionError::InvalidRequest, "a request without file is rejected");

    BSPConversionOptions options;
    options.scaleFactor = 0;

    const auto file = MakeConverterTestBSP();
    Require(Convert(file, options).result.error == ConversionError::InvalidRequest, "a zero scale is rejected");

    //Caller bindings name miptex slots the texture lump holds, each once.
    GoldSrcRender::TextureBinding bindings[2];
    bindings[0].slot = TestBSPMiptexCount;

    ConversionRequest request;
    request.asset.szIdentifier = "maps/converter_test.bsp";
    request.asset.pFile        = file.data();
    request.asset.fileBytes    = static_cast<std::uint32_t>(file.size());
    request.asset.pTextures    = bindings;
    request.asset.textureCount = 1;
    Require(ConvertRequest(request).error == ConversionError::InvalidRequest, "a binding of a slot without miptex is rejected");

    bindings[0].slot = bindings[1].slot = TestBSPFloorSlot;
    request.asset.textureCount          = 2;
    Require(ConvertRequest(request).error == ConversionError::InvalidRequest, "a slot bound twice is rejected");

    request.asset.textureCount = 1;
    Require(ConvertRequest(request).bSuccess, "a caller binding is accepted");

    //The request view itself: an output sink is required and its strings are bounded.
    BSPConversionRequestView view;
    view.asset.pFile     = file.data();
    view.asset.fileBytes = static_cast<std::uint32_t>(file.size());

    const auto noSink = ConvertBSP(view);
    Require(noSink.error == ConversionError::InvalidRequest && noSink.szErrorMessage[0], "a request without output sink is rejected");

    request.asset.textureCount = 0;
    request.resourceName.assign(MaxConversionStringLength + 1, 'a');
    Require(ConvertRequest(request).error == ConversionError::InvalidRequest, "an overlong resource name is rejected");

    request.resourceName.clear();
    request.sourcePath.assign(MaxConversionStringLength + 1, 'a');
    Require(ConvertRequest(request).error == ConversionError::InvalidRequest, "an overlong source path is rejected");

    //A missing worldspawn is reported, model 0 still converted.
    ConversionRun run;
    const auto    document = ConvertAndParse(AssembleTestBSP(MakeConverterTestLumps("{\n\"classname\" \"info_null\"\n}\n")), {}, run);
    Require(HasDiagnostic(run.result, DiagnosticCode::MissingWorldspawn) && ModelMesh(document, 0, "surface") >= 0, "a missing worldspawn is reported");
}

//The parsed file the converter wrote at relativePath, after the asset.
static json OutputJSON(const ConversionResult& result, const std::string& relativePath)
{
    for (const auto& file : result.externalFiles)
    {
        if (file.relativePath == relativePath)
            return json::parse(file.bytes);
    }

    Require(false, "the output file exists");
    return {};
}

//The render manifest beside the asset directory: the model, the light probe files of a later bake and the world node,
//with paths relative to the manifest's directory. It is also a Donut / RTXPT scene file.
static void TestRenderManifest()
{
    const auto file = MakeConverterTestBSP();
    const auto run  = Convert(file, {});
    Require(run.result.bSuccess && run.result.externalFiles.back().relativePath == s_TestManifestPath, "the manifest is the last file written");

    const auto manifest = OutputJSON(run.result, s_TestManifestPath);
    Require(manifest["schemaVersion"] == RenderManifestSchemaVersion && manifest["converterVersion"] == ConverterVersion, "the manifest carries its versions");
    Require(manifest["bspSha256"] == run.result.sourceHash, "the manifest binds to the BSP bytes");
    Require(manifest["unitScale"].get<float>() == BSPConversionOptions{}.scaleFactor, "the manifest carries the scale");
    Require(manifest["models"] == json::array({run.result.fileName}), "the manifest names the asset");
    Require(!manifest.contains("files"), "the manifest lists no files: a renderer finds them through the model");
    Require(manifest["graph"] == json::array({json{{"name", "World"}, {"model", 0}, {"role", "world"}}}), "the asset is the world node");
    Require(manifest["models"][0].is_string() && manifest["graph"][0]["model"].is_number_unsigned(), "a scene loader reads models as paths and graph models as unsigned indices");
    Require(manifest["lightProbes"] == json{{"type", "SH9"}, {"header", s_TestLightProbeHeader}, {"atlas", s_TestLightProbeAtlas}}, "the light probes name the declared files");
    Require(run.result.externalFiles.front().relativePath == s_TestAreaLightPath, "the area light descriptor is in the asset's light probe directory");
    Require(OutputJSON(run.result, s_TestAreaLightPath)["modelFile"] == "converter_test.glb", "the area light descriptor names the asset beside its directory");

    BSPConversionOptions options;
    options.format         = OutputFormat::GLTF;
    options.bEmbedTextures = false;
    options.scaleFactor    = 0.0254f;

    const auto external         = Convert(file, options);
    const auto externalManifest = OutputJSON(external.result, s_TestManifestPath);
    Require(externalManifest["models"] == json::array({s_TestGLTFPath}) && externalManifest["unitScale"].get<float>() == options.scaleFactor, "the manifest names the .gltf asset and the scale");
    Require(!externalManifest.contains("files"), "external images are found through the model, not listed");

    //Besides the images: the area light descriptor, the shadow proxy, its report and the manifest.
    constexpr std::size_t s_NonImageFileCount = 4;

    const std::string imageDirectory = std::string(s_TestAssetDirectory) + s_ExternalImageDirectory;
    const auto        images         = std::count_if(external.result.externalFiles.begin(), external.result.externalFiles.end(), [&imageDirectory](const TestOutputFile& output) {
        return output.relativePath.rfind(imageDirectory, 0) == 0 && output.relativePath.find('/', imageDirectory.size()) == std::string::npos;
    });
    Require(images > 0 && static_cast<std::size_t>(images) == external.result.externalFiles.size() - s_NonImageFileCount, "every image is directly under the asset's image directory");

    //The resource name gives the directory and the file names.
    ConversionRequest request;
    request.asset.pFile     = file.data();
    request.asset.fileBytes = static_cast<std::uint32_t>(file.size());
    request.resourceName    = "c1a0";

    const auto named = ConvertRequest(request);
    Require(named.bSuccess && named.fileName == "c1a0/c1a0.glb" && named.externalFiles.back().relativePath == "c1a0.manifest.json", "the resource name gives the layout");
    Require(OutputJSON(named, "c1a0.manifest.json")["lightProbes"]["header"] == "c1a0/c1a0.sh9/runtime.json", "the light probe paths follow the resource name");

    //A name of dots only would put the asset outside the sink's root, whether given or taken from the identifier.
    for (const auto* szName : {".", "..", "..."})
    {
        request.resourceName = szName;

        const auto rejected = ConvertRequest(request);
        Require(rejected.error == ConversionError::InvalidRequest && rejected.fileName.empty() && rejected.externalFiles.empty(), "a resource name of dots is rejected before any output");
    }

    request.resourceName       = "";
    request.asset.szIdentifier = "maps/..bsp";
    Require(ConvertRequest(request).error == ConversionError::InvalidRequest, "an identifier giving a name of dots is rejected");

    request.asset.szIdentifier = nullptr;
    request.resourceName       = "a.b";
    Require(ConvertRequest(request).fileName == "a.b/a.b.glb", "dots inside a name are kept");
}

//The baseline exposure de_dust2's physical lights need (memory/plans/WorldPackageBaselineExposure.md of the game).
constexpr float s_TestBaselineExposureEV = -14.0f;
//Just outside [MinBaselineExposureEV, MaxBaselineExposureEV].
constexpr float s_BaselineExposureOverrunEV = 0.5f;

//The manifest's baselineExposureEV: written when not 0, part of the cache key, and leaving the asset alone.
static void TestBaselineExposure()
{
    const auto file = MakeConverterTestBSP();
    const auto run  = Convert(file, {});
    Require(!OutputJSON(run.result, s_TestManifestPath).contains("baselineExposureEV"), "no baseline exposure is written by default");

    BSPConversionOptions options;
    options.baselineExposureEV = s_TestBaselineExposureEV;

    const auto darker         = Convert(file, options);
    const auto darkerManifest = OutputJSON(darker.result, s_TestManifestPath);
    Require(darker.result.bSuccess && darkerManifest["baselineExposureEV"].is_number() && s_TestBaselineExposureEV == darkerManifest["baselineExposureEV"].get<float>(), "the baseline exposure reaches the manifest");
    Require(darker.result.cacheKey != run.result.cacheKey, "the baseline exposure changes the cache key");
    Require(darker.result.data == run.result.data, "the baseline exposure leaves the asset alone");

    for (const auto ev : {MinBaselineExposureEV, MaxBaselineExposureEV})
    {
        options.baselineExposureEV = ev;

        const auto bound = Convert(file, options);
        Require(bound.result.bSuccess && ev == OutputJSON(bound.result, s_TestManifestPath)["baselineExposureEV"].get<float>(), "a baseline exposure at a bound of its range is written");
    }

    for (const auto ev : {MinBaselineExposureEV - s_BaselineExposureOverrunEV, MaxBaselineExposureEV + s_BaselineExposureOverrunEV, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()})
    {
        options.baselineExposureEV = ev;

        const auto rejected = Convert(file, options);
        Require(ConversionError::InvalidRequest == rejected.result.error && !rejected.result.errorMessage.empty() && rejected.result.data.empty() && rejected.result.externalFiles.empty(), "a baseline exposure that is not finite or out of its range is rejected before any output");
    }
}

//Auto exposure parameters of a map, exact in binary: the key, the limits and the time constants.
constexpr float s_TestAutoExposureKey = 0.25f, s_TestAutoExposureMinEV = -8.0f, s_TestAutoExposureMaxEV = 4.0f;
constexpr float s_TestBrightenSeconds = 0.5f, s_TestDarkenSeconds = 0.125f;

//The manifest's autoExposure: the members the options set and only those, part of the cache key, leaving the asset
//alone; options the renderers would ignore are rejected before any output.
static void TestAutoExposure()
{
    const auto file = MakeConverterTestBSP();
    const auto run  = Convert(file, {});
    Require(!OutputJSON(run.result, s_TestManifestPath).contains("autoExposure"), "no auto exposure is written by default");

    BSPConversionOptions options;
    options.autoExposure.bKey = true;
    options.autoExposure.key  = s_TestAutoExposureKey;

    const auto keyed         = Convert(file, options);
    const auto keyedManifest = OutputJSON(keyed.result, s_TestManifestPath);
    Require(keyed.result.bSuccess && nlohmann::json{{"key", s_TestAutoExposureKey}} == keyedManifest["autoExposure"], "a key alone writes only the key");
    Require(keyed.result.cacheKey != run.result.cacheKey, "the auto exposure changes the cache key");
    Require(keyed.result.data == run.result.data, "the auto exposure leaves the asset alone");

    options.baselineExposureEV               = s_TestBaselineExposureEV;
    options.autoExposure.bLimits             = true;
    options.autoExposure.minEV               = s_TestAutoExposureMinEV;
    options.autoExposure.maxEV               = s_TestAutoExposureMaxEV;
    options.autoExposure.bBrightenTime       = true;
    options.autoExposure.brightenTimeSeconds = s_TestBrightenSeconds;
    options.autoExposure.bDarkenTime         = true;
    options.autoExposure.darkenTimeSeconds   = s_TestDarkenSeconds;

    const auto full         = Convert(file, options);
    const auto fullManifest = OutputJSON(full.result, s_TestManifestPath);
    const auto expected     = nlohmann::json{{"key", s_TestAutoExposureKey}, {"minEV", s_TestAutoExposureMinEV}, {"maxEV", s_TestAutoExposureMaxEV}, {"brightenTimeSeconds", s_TestBrightenSeconds}, {"darkenTimeSeconds", s_TestDarkenSeconds}};
    Require(full.result.bSuccess && expected == fullManifest["autoExposure"], "every member is written as given, the limits before the baseline moves them");
    Require(full.result.cacheKey != keyed.result.cacheKey, "each member is part of the cache key");

    options.autoExposure.minEV = MinAutoExposureEV - s_TestBaselineExposureEV;
    options.autoExposure.maxEV = MaxAutoExposureEV - s_TestBaselineExposureEV;
    Require(Convert(file, options).result.bSuccess, "limits the baseline moves to the ends of the renderers' range are written");

    //Each option the renderers would ignore, from the valid full set.
    const std::function<void(BSPAutoExposureOptions&)> invalidations[] = {
        [](BSPAutoExposureOptions& autoExposure) { autoExposure.key = 0; },
        [](BSPAutoExposureOptions& autoExposure) { autoExposure.key = std::numeric_limits<float>::infinity(); },
        [](BSPAutoExposureOptions& autoExposure) { autoExposure.brightenTimeSeconds = -s_TestBrightenSeconds; },
        [](BSPAutoExposureOptions& autoExposure) { autoExposure.darkenTimeSeconds = std::numeric_limits<float>::quiet_NaN(); },
        [](BSPAutoExposureOptions& autoExposure) { std::swap(autoExposure.minEV, autoExposure.maxEV); },
        [](BSPAutoExposureOptions& autoExposure) { autoExposure.minEV = MinAutoExposureEV; },
        [](BSPAutoExposureOptions& autoExposure) { autoExposure.maxEV = std::numeric_limits<float>::infinity(); },
    };
    for (const auto& invalidate : invalidations)
    {
        auto invalid               = options;
        invalid.autoExposure.minEV = s_TestAutoExposureMinEV;
        invalid.autoExposure.maxEV = s_TestAutoExposureMaxEV;
        invalidate(invalid.autoExposure);

        const auto rejected = Convert(file, invalid);
        Require(ConversionError::InvalidRequest == rejected.result.error && !rejected.result.errorMessage.empty() && rejected.result.data.empty() && rejected.result.externalFiles.empty(),
                "auto exposure options the renderers would ignore are rejected before any output");
    }

    //A member whose flag is off is neither checked nor written.
    BSPConversionOptions unflagged;
    unflagged.autoExposure.key   = -s_TestAutoExposureKey;
    unflagged.autoExposure.minEV = s_TestAutoExposureMaxEV;
    const auto ignored           = Convert(file, unflagged);
    Require(ignored.result.bSuccess && !OutputJSON(ignored.result, s_TestManifestPath).contains("autoExposure") && ignored.result.cacheKey == run.result.cacheKey,
            "values without their flags are neither checked, written nor keyed");
}

//Output formats and delivery: deterministic GLB, .gltf, external images and the output sink.
static void TestOutputs()
{
    const auto file = MakeConverterTestBSP();

    const auto first  = Convert(file, {});
    const auto second = Convert(file, {});
    Require(first.result.data == second.result.data && first.result.cacheKey == second.result.cacheKey, "conversions are deterministic");
    Require(first.result.sourceHash.size() == 64 && first.result.cacheKey.find(first.result.sourceHash) != std::string::npos, "the cache key holds the source digest");
    Require(first.result.fileName == s_TestGLBPath, "the file name comes from the identifier, in a directory named after it");
    Require(first.result.converterVersion == ConverterVersion && first.result.extrasSchemaVersion == ExtrasSchemaVersion, "the summary carries the module's versions");

    BSPConversionOptions options;
    options.format = OutputFormat::GLTF;

    const auto gltf = Convert(file, options);
    Require(gltf.result.bSuccess && gltf.result.data.front() == '{' && gltf.result.fileName == s_TestGLTFPath, ".gltf output");

    const auto parsed = json::parse(gltf.result.data.begin(), gltf.result.data.end());
    Require(parsed["buffers"][0]["uri"].get<std::string>().rfind("data:application/octet-stream;base64,", 0) == 0, "the .gltf buffer is embedded");
    Require(gltf.result.cacheKey != first.result.cacheKey, "the cache key changes with the options");
    WriteOutput("converter_embedded.gltf", gltf.result.data);

    options.format         = OutputFormat::GLB;
    options.bEmbedTextures = false;

    const auto external = Convert(file, options);
    Require(external.result.bSuccess && !external.result.externalFiles.empty(), "external images are returned");

    const auto document = ParseGLB(external.result.data);

    for (const auto& image : document.gltf["images"])
        Require(image.contains("uri") && !image.contains("bufferView"), "external images are referenced by URI");

    //Whatever the resource name, the images are under textures/ beside the asset, which the URIs name relative to it.
    const std::string externalImageDirectory = std::string(s_TestAssetDirectory) + s_ExternalImageDirectory;

    for (const auto& externalFile : external.result.externalFiles)
    {
        const auto& path      = externalFile.relativePath;
        const bool  bImage    = path.rfind(externalImageDirectory, 0) == 0;
        const bool  bSidecar  = path == s_TestAreaLightPath || path == s_TestShadowProxyPath || path == s_TestShadowReportPath;
        const bool  bManifest = path == s_TestManifestPath;
        Require(bImage || bSidecar || bManifest, "external images, the area light descriptor, the shadow proxy and the manifest have their places");
    }

    for (const auto& image : document.gltf["images"])
        Require(image["uri"].get<std::string>().rfind(s_ExternalImageDirectory, 0) == 0, "image URIs are relative to the asset");

    //The loader tests read the asset with its images beside it, as in the asset directory.
    WriteOutput("external/converter_external.glb", external.result.data);

    for (const auto& externalFile : external.result.externalFiles)
    {
        if (externalFile.relativePath.rfind(s_TestAssetDirectory, 0) == 0)
            WriteOutput("external/" + externalFile.relativePath.substr(std::strlen(s_TestAssetDirectory)), externalFile.bytes);
    }

    //The sink receives the asset, then its images, the area light descriptor, and the manifest last.
    std::vector<std::string> sunk;

    ConversionRequest request;
    request.asset.pFile     = file.data();
    request.asset.fileBytes = static_cast<std::uint32_t>(file.size());
    request.options         = options;
    request.resourceName    = "sink";
    request.outputSink      = [&sunk](const char* szPath, const std::uint8_t*, std::uint64_t bytes) {
        sunk.push_back(szPath);
        return bytes > 0;
    };

    const auto sinkResult = ConvertRequest(request);
    Require(sinkResult.bSuccess && sinkResult.data.empty() && sunk.size() > 1 && sunk.front() == "sink/sink.glb" && sunk.back() == "sink.manifest.json", "the output sink receives every file");

    request.outputSink = [](const char*, const std::uint8_t*, std::uint64_t) {
        return false;
    };
    Require(ConvertRequest(request).error == ConversionError::OutputFailed, "a failing sink fails the conversion");

    request.outputSink = [](const char* szPath, const std::uint8_t*, std::uint64_t) {
        return std::string(szPath).find("area-lights.json") == std::string::npos;
    };
    const auto rejectedArea = ConvertRequest(request);
    Require(rejectedArea.error == ConversionError::OutputFailed && rejectedArea.errorMessage.find("area-lights.json") != std::string::npos, "sidecar rejection fails the conversion and names the file");

    request.outputSink = [](const char* szPath, const std::uint8_t*, std::uint64_t) {
        return std::string(szPath) != "sink.manifest.json";
    };
    const auto rejectedManifest = ConvertRequest(request);
    Require(rejectedManifest.error == ConversionError::OutputFailed && rejectedManifest.errorMessage.find("sink.manifest.json") != std::string::npos, "manifest rejection fails the conversion and names the file");

    request.outputSink = [](const char*, const std::uint8_t*, std::uint64_t) {
        return false;
    };

    //The error message names the rejected file; a long one is cut to the summary's capacity.
    request.resourceName.assign(MaxConversionStringLength, 'a');

    const auto truncated = ConvertRequest(request);
    Require(truncated.error == ConversionError::OutputFailed && truncated.errorMessage.size() == ErrorMessageCapacity - 1, "a long error message is truncated");
}

static void TestStaticProps()
{
    constexpr std::uint32_t s_PropEntity   = 1;
    constexpr std::uint32_t s_SharedEntity = 2;
    const auto              entity         = [](const std::string& classname, const std::string& fields) {
        return "{\n\"classname\" \"" + classname + "\"\n\"model\" \"*1\"\n\"origin\" \"100 200 300\"\n\"angles\" \"10 90 30\"\n" + fields + "}\n";
    };
    const std::string world = "{\n\"classname\" \"worldspawn\"\n}\n";
    for (const auto* szClass : {"func_wall", "func_illusionary"})
    {
        ConversionRun        run;
        BSPConversionOptions options;
        options.bPreserveEntityKeyValues = false;
        const auto  document             = ConvertAndParse(AssembleTestBSP(MakeConverterTestLumps((world + entity(szClass, "")).c_str())), options, run);
        const auto& node                 = document.gltf["nodes"][FindEntityNode(document, s_PropEntity)];
        Require(node["extras"]["goldsrc"]["renderFlags"] == BSPRenderFlagStaticProp, "ordinary wall and illusionary brushes are package-owned without raw keys");
        Require(!node["extras"]["goldsrc"].contains("keyvalues"), "static ownership does not require keyvalue export");
        Require(node["translation"] == json::array({100, 200, 300}), "static props retain their origin");
        Require(!node.contains("rotation"), "wall and illusionary spawn both clear rotation");
    }

    for (const auto* szFields : {"\"targetname\" \"lamp\"\n", "\"globalname\" \"persistent\"\n", "\"rendermode\" \"4\"\n", "\"renderfx\" \"1\"\n", "\"effects\" \"128\"\n", "\"frame\" \"1\"\n", "\"spawnflags\" \"1\"\n", "\"frame\" \"bad\"\n", "\"frame\" \"0junk\"\n", "\"frame\" \"nan\"\n", "\"frame\" \"inf\"\n", "\"frame\" \"1e999\"\n", "\"frame\" \"\"\n"})
    {
        ConversionRun run;
        const auto    document = ConvertAndParse(AssembleTestBSP(MakeConverterTestLumps((world + entity("func_wall", szFields)).c_str())), {}, run);
        Require(document.gltf["nodes"][FindEntityNode(document, s_PropEntity)]["extras"]["goldsrc"]["renderFlags"] == 0, "controlled and malformed brushes remain runtime-owned");
    }

    for (const auto* szClass : {"func_wall_toggle", "func_door", "func_breakable"})
    {
        ConversionRun run;
        const auto    document = ConvertAndParse(AssembleTestBSP(MakeConverterTestLumps((world + entity(szClass, "")).c_str())), {}, run);
        Require(document.gltf["nodes"][FindEntityNode(document, s_PropEntity)]["extras"]["goldsrc"]["renderFlags"] == 0, "other brush classes stay runtime-owned");
    }

    for (const bool bMixed : {false, true})
    {
        ConversionRun run;
        const auto    entities = world + entity("func_wall", "\"frame\" \" 0.0 \"\n") + entity("func_illusionary", bMixed ? "\"targetname\" \"controlled\"\n" : "");
        const auto    document = ConvertAndParse(AssembleTestBSP(MakeConverterTestLumps(entities.c_str())), {}, run);
        for (const auto index : {s_PropEntity, s_SharedEntity})
            Require(document.gltf["nodes"][FindEntityNode(document, index)]["extras"]["goldsrc"]["renderFlags"] == (bMixed ? 0 : BSPRenderFlagStaticProp), "a shared submodel has uniform ownership");
        Require(FindChildMesh(document, FindEntityNode(document, s_PropEntity)) == FindChildMesh(document, FindEntityNode(document, s_SharedEntity)), "static instances keep shared geometry");
        if (bMixed)
            Require(HasDiagnostic(run.result, DiagnosticCode::MixedRenderOwnership), "mixed ownership is diagnosed");
    }
}

//The keys of entvars fields count whatever their case, as the game matches them (EntvarsKeyvalue), and those the engine
//matches itself, classname and angle, only as they are.
static void TestEntvarsKeyCase()
{
    constexpr std::uint32_t s_Entity = 1;

    const auto ConvertEntity = [&](const std::string& fields) {
        const auto    text = "{\n\"classname\" \"worldspawn\"\n}\n{\n\"classname\" \"func_wall\"\n" + fields + "}\n";
        ConversionRun run;
        const auto    document = ConvertAndParse(AssembleTestBSP(MakeConverterTestLumps(text.c_str())), {}, run);

        return json(document.gltf["nodes"][FindEntityNode(document, s_Entity)]);
    };

    const std::string model  = "\"Model\" \"*1\"\n";
    const auto        placed = ConvertEntity(model + "\"Origin\" \"100 200 300\"\n");
    Require(placed["extras"]["goldsrc"]["renderFlags"] == BSPRenderFlagStaticProp, "a model key of another case shows the brush model");
    Require(placed["translation"] == json::array({100, 200, 300}), "an origin key of another case places the entity");

    for (const auto* szField : {"\"TargetName\" \"lamp\"\n", "\"GlobalName\" \"persistent\"\n", "\"RenderMode\" \"2\"\n", "\"RenderFX\" \"1\"\n", "\"Effects\" \"128\"\n", "\"Frame\" \"1\"\n", "\"SpawnFlags\" \"1\"\n"})
        Require(ConvertEntity(model + szField)["extras"]["goldsrc"]["renderFlags"] == 0, "a field of another case keeps the brush runtime-owned");

    const auto render = ConvertEntity(model + "\"RenderMode\" \"2\"\n\"RenderAmt\" \"64\"\n\"RenderColor\" \"1 2 3\"\n")["extras"]["goldsrc"]["render"];
    Require(render["rendermode"] == 2 && render["renderamt"] == 64 && render["rendercolor"] == json::array({1, 2, 3}), "render keys of another case are written under the names of their fields");

    BSPEntity entity;
    entity.keyValues = {{"classname", "func_door"}, {"ClassName", "func_wall"}, {"Angles", "10 20 30"}, {"Angle", "90"}};

    std::vector<std::string> invalidValues;
    const auto               info = InterpretBSPEntity(entity, 1, invalidValues);
    Require(info.classname == "func_door", "the engine matches classname with case");
    Require(info.bHasAngles && info.angles.x == 10 && info.angles.y == 20 && info.angles.z == 30, "angles counts whatever its case, angle only as it is");
}

//The entity node of a map of the worldspawn and one brush entity of class classname showing model 1 with fields.
static json ConvertBrushEntityNode(const std::string& classname, const std::string& fields)
{
    constexpr std::uint32_t s_BrushEntity = 1;

    const auto    entities = "{\n\"classname\" \"worldspawn\"\n}\n{\n\"classname\" \"" + classname + "\"\n\"model\" \"*1\"\n" + fields + "}\n";
    ConversionRun run;
    const auto    document = ConvertAndParse(AssembleTestBSP(MakeConverterTestLumps(entities.c_str())), {}, run);

    return document.gltf["nodes"][FindEntityNode(document, s_BrushEntity)];
}

//The classes whose spawn clears their angles unused (CFuncWall::Spawn, CFuncIllusionary::Spawn) are drawn unrotated also
//when they are no static prop, as a targetname makes them; CBreakable::Spawn clears only the yaw, of func_breakable and
//of a func_pushable with SF_PUSH_BREAKABLE, read as atoi reads it (#2524).
static void TestSpawnClearedEntityAngles()
{
    const std::string placement = "\"origin\" \"100 200 300\"\n\"angles\" \"10 90 30\"\n";

    for (const auto* szClass : {"func_wall", "func_wall_toggle", "func_monsterclip", "func_illusionary"})
    {
        const auto node = ConvertBrushEntityNode(szClass, "\"targetname\" \"controlled\"\n" + placement);
        Require(node["extras"]["goldsrc"]["renderFlags"] == 0, "a brush with a targetname is runtime-owned");
        Require(node["extras"]["goldsrc"]["angleUsage"] == "cleared" && !node.contains("rotation"), "a class whose spawn clears its angles is not rotated, whatever its keys");
        Require(node["translation"] == json::array({100, 200, 300}), "a class whose spawn clears its angles keeps its origin");
    }

    //func_tank keeps its angles: its nodes give the rotation of the angles with and without the yaw.
    const auto turned  = ConvertBrushEntityNode("func_tank", placement)["rotation"];
    const auto unyawed = ConvertBrushEntityNode("func_tank", "\"angles\" \"10 0 30\"\n")["rotation"];
    Require(turned != unyawed, "the yaw changes the rotation");

    struct YawCase
    {
        const char* szClass;
        const char* szSpawnFlags;
        bool        bYawCleared;
        const char* szWhat;
    };

    const YawCase cases[] = {
        {"func_breakable", "0", true, "a func_breakable's spawn clears its yaw"},
        {"func_pushable", "128", true, "a breakable func_pushable's spawn clears its yaw"},
        {"func_pushable", "129junk", true, "the spawn flags are read as atoi reads them"},
        {"func_pushable", "1", false, "a func_pushable that is not breakable keeps its yaw"},
    };

    for (const auto& test : cases)
    {
        const auto node = ConvertBrushEntityNode(test.szClass, placement + "\"spawnflags\" \"" + test.szSpawnFlags + "\"\n");
        Require(node["extras"]["goldsrc"]["angleUsage"] == (test.bYawCleared ? "yawCleared" : "rotation"), test.szWhat);
        Require(node["rotation"] == (test.bYawCleared ? unyawed : turned), test.szWhat);
    }
}

//The generated shadow proxy of a map (docs/ShadowProxy.md): its files, its manifest entry, its structure and the options
//that shape it.
constexpr std::size_t s_SHA256HexLength = 64;

constexpr char s_ShadowRootName[]      = "BSP_Root";
constexpr char s_ShadowStaticName[]    = "ShadowProxy_Static";
constexpr char s_ShadowStaticPrefix[]  = "ShadowProxy_Static_";
constexpr char s_ShadowBrushPrefix[]   = "ShadowProxy_Model_";
constexpr char s_ShadowMaskAlphaMode[] = "MASK";

static std::size_t OutputPosition(const ConversionResult& result, const std::string& relativePath)
{
    const auto& files = result.externalFiles;
    const auto  found = std::find_if(files.begin(), files.end(), [&relativePath](const TestOutputFile& file) { return file.relativePath == relativePath; });

    Require(found != files.end(), "the output file exists");

    return static_cast<std::size_t>(found - files.begin());
}

static const std::vector<std::uint8_t>& ShadowProxyBytes(const ConversionResult& result)
{
    const auto* pProxy = FindOutput(result, s_TestShadowProxyPath);
    Require(pProxy != nullptr, "the shadow proxy is written");

    return pProxy->bytes;
}

static bool HasChild(const Document& document, int parent, int child)
{
    const auto children = document.gltf["nodes"][parent].value("children", json::array());

    return std::find(children.begin(), children.end(), json(child)) != children.end();
}

//The proxy's nodes, meshes and materials as the contract has them; returns the names of the root's brush groups.
static std::set<std::string> RequireShadowProxyStructure(const Document& proxy, const Document& world)
{
    const auto root        = FindNode(proxy, s_ShadowRootName);
    const auto staticGroup = FindNode(proxy, s_ShadowStaticName);
    Require(root >= 0 && proxy.gltf["scenes"][proxy.gltf.value("scene", 0)]["nodes"] == json::array({root}), "the proxy's scene holds its root alone");
    Require(staticGroup >= 0 && HasChild(proxy, root, staticGroup), "the static set is under the root");

    const auto& proxyRoot = proxy.gltf["nodes"][root];
    const auto& worldRoot = world.gltf["nodes"][FindNode(world, s_ShadowRootName)];

    for (const auto* szKey : {"matrix", "translation", "rotation", "scale"})
        Require(proxyRoot.value(szKey, json()) == worldRoot.value(szKey, json()), "the proxy's root has the world root's transform");

    std::set<std::string> worldMasks;

    for (const auto& material : world.gltf["materials"])
    {
        if (material.value("alphaMode", std::string()) == s_ShadowMaskAlphaMode)
            worldMasks.insert(material["name"].get<std::string>());
    }

    for (const auto& material : proxy.gltf.value("materials", json::array()))
    {
        Require(material["alphaMode"] == s_ShadowMaskAlphaMode && worldMasks.count(material["name"].get<std::string>()), "a proxy material is a masked material of the world");
        Require(material.value("doubleSided", false), "masked casters are double-sided");
    }

    const auto RequireMeshNode = [&proxy](int node) {
        const auto& gltfNode = proxy.gltf["nodes"][node];
        const auto& mesh     = proxy.gltf["meshes"][gltfNode["mesh"].get<int>()];
        Require(mesh["name"] == gltfNode["name"] && !gltfNode.contains("children"), "a caster node holds its mesh of the same name");

        for (const auto& primitive : mesh["primitives"])
        {
            Require(primitive.value("mode", s_ModeTriangles) == s_ModeTriangles, "proxy primitives are triangles");
            Require(proxy.gltf["accessors"][primitive["indices"].get<int>()]["componentType"] == GLTFComponentUnsignedInt, "proxy indices are 32-bit");

            const bool bMasked = primitive.contains("material");
            Require(primitive["attributes"].contains("TEXCOORD_0") == bMasked, "masked casters, and only they, carry texture coordinates");
        }
    };

    for (const auto& child : proxy.gltf["nodes"][staticGroup].value("children", json::array()))
    {
        Require(proxy.gltf["nodes"][child.get<int>()]["name"].get<std::string>().rfind(s_ShadowStaticPrefix, 0) == 0, "static chunks are named by their cell");
        RequireMeshNode(child.get<int>());
    }

    std::set<std::string> brushGroups;

    for (const auto& child : proxyRoot["children"])
    {
        if (child.get<int>() == staticGroup)
            continue;

        const auto name = proxy.gltf["nodes"][child.get<int>()]["name"].get<std::string>();
        Require(name.rfind(s_ShadowBrushPrefix, 0) == 0, "the other children of the root are brush groups");
        RequireMeshNode(child.get<int>());
        brushGroups.insert(name);
    }

    return brushGroups;
}

constexpr std::size_t s_Corners = 3;

//Whether every directed edge of a triangle primitive has its reverse, its corners compared by position.
static bool IsClosedMesh(const Document& document, const json& primitive)
{
    const auto positions = ReadFloats(document, primitive["attributes"]["POSITION"].get<int>(), s_Corners);
    const auto indices   = ReadIndices(document, primitive["indices"].get<int>());

    using Corner = std::tuple<float, float, float>;

    const auto GetCorner = [&positions](std::uint32_t index) {
        return Corner{positions[index * s_Corners], positions[index * s_Corners + 1], positions[index * s_Corners + 2]};
    };

    std::multiset<std::pair<Corner, Corner>> edges;

    for (std::size_t i = 0; i + s_Corners <= indices.size(); i += s_Corners)
    {
        for (std::size_t corner = 0; corner < s_Corners; ++corner)
            edges.insert({GetCorner(indices[i + corner]), GetCorner(indices[i + (corner + 1) % s_Corners])});
    }

    return !edges.empty() && std::all_of(edges.begin(), edges.end(), [&edges](const std::pair<Corner, Corner>& edge) {
        return edges.count({edge.second, edge.first}) == edges.count(edge);
    });
}

static void TestShadowProxy()
{
    const auto                 file = MakeConverterTestBSP();
    const BSPConversionOptions defaults;

    const auto run = Convert(file, defaults);
    Require(run.result.bSuccess, "a map converts with a shadow proxy");

    //Written after the area light descriptor and before the manifest, which names it.
    const auto areaLights = OutputPosition(run.result, s_TestAreaLightPath);
    const auto proxyFile  = OutputPosition(run.result, s_TestShadowProxyPath);
    const auto reportFile = OutputPosition(run.result, s_TestShadowReportPath);
    Require(areaLights < proxyFile && proxyFile + 1 == reportFile && run.result.externalFiles.back().relativePath == s_TestManifestPath, "the proxy and its report come before the manifest");

    const auto& proxyBytes = ShadowProxyBytes(run.result);
    const auto  manifest   = OutputJSON(run.result, s_TestManifestPath);
    const auto  report     = OutputJSON(run.result, s_TestShadowReportPath);
    const auto& entry      = manifest["shadowProxy"];

    const json parameters = {{"thickness", defaults.shadowProxyThickness}, {"chunkSize", defaults.shadowProxyChunkSize}};
    Require(entry["schemaVersion"] == ShadowProxySchemaVersion && entry["model"] == s_TestShadowProxyPath && entry["origin"] == "generated", "the manifest names the generated proxy");
    Require(entry["worldModel"] == json{{"sha256", HashBytes(run.result.data.data(), run.result.data.size())}, {"buffers", json::array()}}, "the entry binds to the world model's bytes");
    Require(entry["proxySha256"] == HashBytes(proxyBytes.data(), proxyBytes.size()), "the entry binds to the proxy's bytes");
    Require(entry["casterDigest"]["version"] == ShadowProxyCasterDigestVersion && entry["casterDigest"]["sha256"].get<std::string>().size() == s_SHA256HexLength, "the entry carries the caster digest");
    Require(entry["generator"].get<std::string>().rfind("UtilGoldSrcAssetConverter", 0) == 0 && entry["parameters"] == parameters, "the entry names the generator and its parameters");

    Require(report["schemaVersion"] == ShadowProxyReportSchemaVersion && report["generator"] == entry["generator"], "the report names its schema and generator");
    Require(report["casterDigest"] == entry["casterDigest"] && report["parameters"] == parameters, "the report describes the same proxy");
    Require(report["statistics"]["polygons"].get<std::uint64_t>() > 0 && report["statistics"]["opaqueTriangles"].get<std::uint64_t>() > 0, "the report counts the casters");

    const auto proxy       = ParseGLB(proxyBytes);
    const auto world       = ParseGLB(run.result.data);
    const auto brushGroups = RequireShadowProxyStructure(proxy, world);
    WriteOutput("converter_shadow_proxy.glb", proxyBytes);

    //Models 1-4 are the runtime brush models; model 1 holds the masked {grate.
    for (std::uint32_t model = ConverterTestSharedModel; model < ConverterTestModelCount; ++model)
        Require(brushGroups.count(s_ShadowBrushPrefix + std::to_string(model)) == 1, "each runtime brush model has its group");

    Require(report["statistics"]["brushModelGroups"] == brushGroups.size() && report["statistics"]["maskedTriangles"].get<std::uint64_t>() > 0, "the report counts the groups and the masked casters");
    Require(!proxy.gltf.value("materials", json::array()).empty(), "the masked grate gives the proxy a material");

    //Without spatial data in the world model the BSP's hull checks the solids; the door's floor has solid space below.
    auto hullCheck = report["hullCheck"];
    Require(hullCheck["source"] == "bsp" && hullCheck["checkedPolygons"].get<std::uint64_t>() > 0, "the BSP's hull checks the thickened solids");
    Require(hullCheck["checkedPolygons"] == report["statistics"]["thickenedPolygons"] && hullCheck["uncheckedPolygons"] == 0, "every thickened solid is checked");
    Require(hullCheck["nonSolidPolygons"] == 0 && hullCheck["nonSolidFaces"].empty(), "every solid is in solid space");

    //With collision data the world model's own hull checks them, as a rebuild would, and finds the same.
    BSPConversionOptions collisionOptions;
    collisionOptions.bEmbedBSPCollisionData = true;

    auto collisionCheck = OutputJSON(Convert(file, collisionOptions).result, s_TestShadowReportPath)["hullCheck"];
    Require(collisionCheck["source"] == "worldModel", "the world model's collision data comes before the BSP");

    //The two differ in their source only.
    hullCheck.erase("source");
    collisionCheck.erase("source");
    Require(collisionCheck == hullCheck, "the world model's hull is the BSP's");

    //Every world polygon shares an edge with the masked grate on the same spot, so none is thickened; the door's floor
    //has nothing behind it and is thickened by the full thickness into a closed box.
    Require(report["statistics"]["maskAdjacentPolygons"].get<std::uint64_t>() > 0 && !report["maskAdjacentFaces"].empty(), "polygons beside a masked caster are reported");

    const auto  doorNode = FindNode(proxy, s_ShadowBrushPrefix + std::to_string(ConverterTestSkyModel));
    const auto& door     = proxy.gltf["meshes"][proxy.gltf["nodes"][doorNode]["mesh"].get<int>()]["primitives"][0];
    const auto& position = proxy.gltf["accessors"][door["attributes"]["POSITION"].get<int>()];
    Require(position["min"][2].get<double>() == -defaults.shadowProxyThickness && position["max"][2].get<double>() == 0, "the floor is thickened away from its face by the thickness");
    Require(IsClosedMesh(proxy, door), "a thickened polygon is closed");

    //Deterministic, and the same whatever the world model's format: only the casters shape it.
    const auto again = Convert(file, defaults);
    Require(ShadowProxyBytes(again.result) == proxyBytes && OutputJSON(again.result, s_TestShadowReportPath) == report, "the proxy and its report are deterministic");

    BSPConversionOptions options;
    options.format = OutputFormat::GLTF;

    const auto gltf      = Convert(file, options);
    const auto gltfEntry = OutputJSON(gltf.result, s_TestManifestPath)["shadowProxy"];
    Require(ShadowProxyBytes(gltf.result) == proxyBytes && gltfEntry["casterDigest"] == entry["casterDigest"], "a .gltf world model gives the same GLB proxy");
    Require(gltfEntry["worldModel"]["sha256"] == HashBytes(gltf.result.data.data(), gltf.result.data.size()), "the entry binds to the .gltf bytes");

    //The parameters shape the proxy and the cache key, never the caster digest.
    options                      = defaults;
    options.shadowProxyThickness = defaults.shadowProxyThickness / 2;

    const auto thinner      = Convert(file, options);
    const auto thinnerEntry = OutputJSON(thinner.result, s_TestManifestPath)["shadowProxy"];
    Require(ShadowProxyBytes(thinner.result) != proxyBytes && thinnerEntry["parameters"]["thickness"] == options.shadowProxyThickness, "the thickness shapes the proxy");
    Require(thinnerEntry["casterDigest"] == entry["casterDigest"] && thinner.result.cacheKey != run.result.cacheKey, "the thickness changes the cache key, not the caster digest");

    options                      = defaults;
    options.shadowProxyChunkSize = MinShadowProxyChunkSize * TestBSPQuadSize / 2;

    const auto chunked       = Convert(file, options);
    const auto chunkedReport = OutputJSON(chunked.result, s_TestShadowReportPath);
    Require(chunkedReport["statistics"]["staticChunks"].get<std::uint64_t>() > report["statistics"]["staticChunks"].get<std::uint64_t>(), "smaller chunks split the static set");
    Require(chunkedReport["casterDigest"] == report["casterDigest"] && chunked.result.cacheKey != run.result.cacheKey, "the chunk size changes the cache key, not the caster digest");

    options                    = defaults;
    options.bExportShadowProxy = false;

    const auto without = Convert(file, options);
    Require(without.result.bSuccess && !FindOutput(without.result, s_TestShadowProxyPath) && !FindOutput(without.result, s_TestShadowReportPath), "without a proxy, neither file is written");
    Require(!OutputJSON(without.result, s_TestManifestPath).contains("shadowProxy") && without.result.cacheKey != run.result.cacheKey, "without a proxy, the manifest has no entry and the cache key differs");

    constexpr float s_Infinity = std::numeric_limits<float>::infinity();
    constexpr float s_NaN      = std::numeric_limits<float>::quiet_NaN();

    for (const auto thickness : {0.0f, -1.0f, s_NaN, s_Infinity})
    {
        options                      = defaults;
        options.shadowProxyThickness = thickness;

        const auto rejected = Convert(file, options);
        Require(rejected.result.error == ConversionError::InvalidRequest && rejected.result.fileName.empty(), "a thickness that is not finite and positive is rejected");
    }

    for (const auto chunkSize : {MinShadowProxyChunkSize / 2, 0.0f, s_NaN, s_Infinity})
    {
        options                      = defaults;
        options.shadowProxyChunkSize = chunkSize;

        const auto rejected = Convert(file, options);
        Require(rejected.result.error == ConversionError::InvalidRequest && rejected.result.fileName.empty(), "a chunk size below the minimum or not finite is rejected");
    }

    //A sink rejecting the proxy fails the conversion and names it.
    ConversionRequest request;
    request.asset.pFile     = file.data();
    request.asset.fileBytes = static_cast<std::uint32_t>(file.size());
    request.resourceName    = "sink";

    for (const auto* szRejected : {"sink/sink.shadow.glb", "sink/sink.shadow.report.json"})
    {
        request.outputSink = [szRejected](const char* szPath, const std::uint8_t*, std::uint64_t) {
            return std::string(szPath) != szRejected;
        };

        const auto rejected = ConvertRequest(request);
        Require(rejected.error == ConversionError::OutputFailed && rejected.errorMessage.find(szRejected) != std::string::npos, "a rejected proxy file fails the conversion and is named");
    }
}

//Brush entities that hold point lights (#2495). Every model of the fixture is solid below its z = 0: the lamp holds the
//low light, the wall moved down holds neither, the brush water holds the low light but its liquid lets light through,
//and the brush turned by a roll of 180 degrees holds the high light, which its turned solid covers. The light_spot at
//the low light's origin is held as the low light is (#2513). The second lamp shows the lamp's model moved down, below
//both lights: it holds none, but the model it shares shadows no light.
constexpr std::uint32_t s_EnclosureWorldEntity  = 0;
constexpr std::uint32_t s_EnclosureLampEntity   = 1;
constexpr std::uint32_t s_EnclosureWallEntity   = 2;
constexpr std::uint32_t s_EnclosureWaterEntity  = 3;
constexpr std::uint32_t s_EnclosureTurnedEntity = 4;
constexpr std::uint32_t s_EnclosureLowLight     = 5;
constexpr std::uint32_t s_EnclosureHighLight    = 6;
constexpr std::uint32_t s_EnclosureSpotLight    = 7;
constexpr std::uint32_t s_EnclosureSecondLamp   = 8;
constexpr std::size_t   s_EnclosureHolderCount  = 2; //the lamp and the turned brush
constexpr std::size_t   s_EnclosureFloor2Count  = 2; //one material that shadows lights and one that does not
//The proxy group of model 4, which the turned brush shows.
constexpr char s_EnclosureTurnedModel[] = "ShadowProxy_Model_4";

constexpr char s_EnclosureEntities[] = "{\n\"classname\" \"worldspawn\"\n}\n"
                                       "{\n\"classname\" \"func_illusionary\"\n\"model\" \"*1\"\n}\n"
                                       "{\n\"classname\" \"func_wall\"\n\"model\" \"*2\"\n\"origin\" \"0 0 -100\"\n}\n"
                                       "{\n\"classname\" \"func_wall\"\n\"model\" \"*3\"\n\"skin\" \"-3\"\n}\n"
                                       "{\n\"classname\" \"func_tank\"\n\"model\" \"*4\"\n\"angles\" \"0 0 180\"\n}\n"
                                       "{\n\"classname\" \"light\"\n\"origin\" \"32 32 -16\"\n}\n"
                                       "{\n\"classname\" \"light\"\n\"origin\" \"32 32 16\"\n}\n"
                                       "{\n\"classname\" \"light_spot\"\n\"origin\" \"32 32 -16\"\n}\n"
                                       "{\n\"classname\" \"func_illusionary\"\n\"model\" \"*1\"\n\"origin\" \"0 0 -100\"\n}\n";

//The extras.goldsrc of the materials of the meshes under an entity's node.
static std::vector<json> EntityMaterialExtras(const Document& document, std::uint32_t entity)
{
    std::vector<json> extras;

    for (const auto& child : document.gltf["nodes"][FindEntityNode(document, entity)].value("children", json::array()))
    {
        const auto& node = document.gltf["nodes"][child.get<int>()];

        if (!node.contains("mesh"))
            continue;

        for (const auto& primitive : document.gltf["meshes"][node["mesh"].get<int>()]["primitives"])
            extras.push_back(document.gltf["materials"][primitive["material"].get<int>()]["extras"]["goldsrc"]);
    }

    return extras;
}

static bool HasNonOccludingMaterial(const Document& document)
{
    const auto& materials = document.gltf["materials"];

    return std::any_of(materials.begin(), materials.end(), [](const json& material) { return material["extras"]["goldsrc"].contains("occludesLights"); });
}

static std::size_t CountDiagnostics(const ConversionResult& result, DiagnosticCode code)
{
    return static_cast<std::size_t>(std::count_if(result.warnings.begin(), result.warnings.end(), [code](const TestDiagnostic& diagnostic) { return diagnostic.code == code; }));
}

static void TestPointLightEnclosures()
{
    const auto file = AssembleTestBSP(MakeConverterTestLumps(s_EnclosureEntities));

    ConversionRun run;
    const auto    document     = ConvertAndParse(file, {}, run);
    const auto    EntityExtras = [&document](std::uint32_t entity) {
        return document.gltf["nodes"][FindEntityNode(document, entity)]["extras"]["goldsrc"];
    };

    const auto lamp = EntityExtras(s_EnclosureLampEntity);
    Require(lamp.value("occludesLights", true) == false && lamp["enclosedLights"] == json::array({s_EnclosureLowLight, s_EnclosureSpotLight}), "a lamp holding a light and a light_spot shadows no light and names both");

    const auto turned = EntityExtras(s_EnclosureTurnedEntity);
    Require(turned.value("occludesLights", true) == false && turned["enclosedLights"] == json::array({s_EnclosureHighLight}), "a rotated brush holds the light its rotated solid covers");

    for (const auto entity : {s_EnclosureWallEntity, s_EnclosureWaterEntity})
    {
        const auto extras = EntityExtras(entity);
        Require(!extras.contains("occludesLights") && !extras.contains("enclosedLights"), "neither a brush beside the lights nor brush water stops shadowing");
    }

    const auto secondLamp = EntityExtras(s_EnclosureSecondLamp);
    Require(secondLamp.value("occludesLights", true) == false && !secondLamp.contains("enclosedLights"), "a brush sharing a lamp's model shadows no light but holds none");

    for (const auto entity : {s_EnclosureLampEntity, s_EnclosureTurnedEntity, s_EnclosureSecondLamp})
    {
        for (const auto& extras : EntityMaterialExtras(document, entity))
            Require(extras.value("occludesLights", true) == false, "the materials of a brush holding a light shadow no light");
    }

    for (const auto entity : {s_EnclosureWorldEntity, s_EnclosureWallEntity, s_EnclosureWaterEntity})
    {
        for (const auto& extras : EntityMaterialExtras(document, entity))
            Require(!extras.contains("occludesLights"), "the world and the other brushes keep materials that shadow lights");
    }

    std::size_t floor2Materials{};
    std::size_t nonOccludingFloor2{};

    for (const auto& material : document.gltf["materials"])
    {
        const auto& extras = material["extras"]["goldsrc"];

        if (extras.value("originalTextureName", std::string()) == "floor2")
        {
            ++floor2Materials;
            nonOccludingFloor2 += extras.contains("occludesLights");
        }
    }

    Require(floor2Materials == s_EnclosureFloor2Count && nonOccludingFloor2 == 1, "a texture of the world and of the lamps splits into a material that shadows and one shared by the lamps that does not");
    Require(CountDiagnostics(run.result, DiagnosticCode::PointLightEnclosed) == s_EnclosureHolderCount, "each brush holding a light is diagnosed, and no other");

    //The turned brush is the one runtime brush model: none of its primitives casts, so it has no proxy group.
    const auto proxy = ParseGLB(ShadowProxyBytes(run.result));
    Require(RequireShadowProxyStructure(proxy, document).count(s_EnclosureTurnedModel) == 0, "a brush holding a light casts no shadow in the proxy");

    //Without point lights, or without brush entities, no brush holds a light.
    BSPConversionOptions unlit;
    unlit.pointLightIntensityScale = 0;
    ConversionRun unlitRun;
    const auto    unlitDocument = ConvertAndParse(file, unlit, unlitRun);
    Require(!HasNonOccludingMaterial(unlitDocument) && !unlitDocument.gltf["nodes"][FindEntityNode(unlitDocument, s_EnclosureLampEntity)]["extras"]["goldsrc"].contains("occludesLights"), "no point light leaves every brush shadowing");
    Require(RequireShadowProxyStructure(ParseGLB(ShadowProxyBytes(unlitRun.result)), unlitDocument).count(s_EnclosureTurnedModel) == 1, "a brush holding no light casts in the proxy");
    Require(!HasDiagnostic(unlitRun.result, DiagnosticCode::PointLightEnclosed), "no point light is diagnosed as held");

    BSPConversionOptions worldOnly;
    worldOnly.bPreserveBrushEntities = false;
    ConversionRun worldOnlyRun;
    Require(!HasNonOccludingMaterial(ConvertAndParse(file, worldOnly, worldOnlyRun)) && !HasDiagnostic(worldOnlyRun.result, DiagnosticCode::PointLightEnclosed), "brush entities left out hold no light");
}

//Brush entities the game never draws hold no light (#2495): the buyzone and the trigger_multiple by their class, the
//wall whose one face has the trigger texture, named here in other case, by its faces. The lamp, whose model has the
//trigger face among others, still holds the light. Every model is solid below its z = 0.
constexpr std::uint32_t s_HiddenBuyZoneEntity = 1;
constexpr std::uint32_t s_HiddenTriggerEntity = 2;
constexpr std::uint32_t s_HiddenWallEntity    = 3;
constexpr std::uint32_t s_HiddenLampEntity    = 4;
constexpr std::uint32_t s_HiddenLight         = 5;
constexpr char          s_HiddenTriggerName[] = "AAAtrigger";
constexpr char          s_HiddenEntities[]    = "{\n\"classname\" \"worldspawn\"\n}\n"
                                                "{\n\"classname\" \"func_buyzone\"\n\"model\" \"*2\"\n}\n"
                                                "{\n\"classname\" \"trigger_multiple\"\n\"model\" \"*2\"\n}\n"
                                                "{\n\"classname\" \"func_wall\"\n\"model\" \"*4\"\n}\n"
                                                "{\n\"classname\" \"func_illusionary\"\n\"model\" \"*1\"\n}\n"
                                                "{\n\"classname\" \"light\"\n\"origin\" \"32 32 -16\"\n}\n";

static void TestHiddenBrushEnclosures()
{
    auto lumps            = MakeConverterTestLumps(s_HiddenEntities);
    lumps[BSPTextureLump] = MakeConverterTestTextureLump(s_HiddenTriggerName);
    lumps[BSPModelLump]   = MakeConverterTestModelLump(TestBSPTriggerFace);
    const auto file       = AssembleTestBSP(lumps);

    ConversionRun run;
    const auto    document     = ConvertAndParse(file, {}, run);
    const auto    EntityExtras = [&document](std::uint32_t entity) {
        return document.gltf["nodes"][FindEntityNode(document, entity)]["extras"]["goldsrc"];
    };

    for (const auto entity : {s_HiddenBuyZoneEntity, s_HiddenTriggerEntity, s_HiddenWallEntity})
    {
        const auto extras = EntityExtras(entity);
        Require(!extras.contains("occludesLights") && !extras.contains("enclosedLights"), "a brush entity the game never draws holds no light");
    }

    Require(EntityExtras(s_HiddenLampEntity)["enclosedLights"] == json::array({s_HiddenLight}), "a brush with a trigger face among others holds the light");
    Require(CountDiagnostics(run.result, DiagnosticCode::PointLightEnclosed) == 1, "only the drawn brush is diagnosed");
}

//Water options: invalid values are rejected before publishing, and a zero transmission factor keeps the current
//opaque output (no transmission or IOR extension).
static void TestWaterOptions()
{
    const auto file = MakeConverterTestBSP();

    constexpr float s_InvalidTransmissions[] = {-0.01f, 1.01f, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()};
    for (const auto value : s_InvalidTransmissions)
    {
        BSPConversionOptions options;
        options.waterTransmissionFactor = value;
        const auto run                  = Convert(file, options);
        Require(ConversionError::InvalidRequest == run.result.error && !run.result.errorMessage.empty() && run.result.data.empty() && run.result.externalFiles.empty(), "water transmission factors outside [0, 1] are rejected");
    }

    constexpr float s_InvalidIORs[] = {0.5f, 1.0f - 0.0001f, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()};
    for (const auto value : s_InvalidIORs)
    {
        BSPConversionOptions options;
        options.waterIOR = value;
        const auto run   = Convert(file, options);
        Require(ConversionError::InvalidRequest == run.result.error && !run.result.errorMessage.empty() && run.result.data.empty() && run.result.externalFiles.empty(), "water IOR below 1 or nonfinite is rejected");
    }

    constexpr float s_InvalidRoughness[] = {-0.01f, 1.01f, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()};
    for (const auto value : s_InvalidRoughness)
    {
        BSPConversionOptions options;
        options.waterRoughness = value;
        const auto run         = Convert(file, options);
        Require(ConversionError::InvalidRequest == run.result.error && !run.result.errorMessage.empty() && run.result.data.empty() && run.result.externalFiles.empty(), "water roughness outside [0, 1] is rejected");
    }

    //KHR_materials_volume requires a distance above 0; the converter also rejects zero color components, which RTXPT
    //would turn into an infinite absorption coefficient. The values are the bounds themselves (zero of either sign),
    //the floats just past them, and the nonfinite ones.
    constexpr float s_Infinity                      = std::numeric_limits<float>::infinity();
    constexpr float s_LargestNegative               = -std::numeric_limits<float>::denorm_min();
    const float     s_SmallestAboveOne              = std::nextafter(1.0f, s_Infinity);
    constexpr float s_InvalidAttenuationDistances[] = {0.0f, -0.0f, s_LargestNegative, std::numeric_limits<float>::quiet_NaN(), s_Infinity, -s_Infinity};
    for (const auto value : s_InvalidAttenuationDistances)
    {
        BSPConversionOptions options;
        options.waterAttenuationDistance = value;
        const auto run                   = Convert(file, options);
        Require(ConversionError::InvalidRequest == run.result.error && !run.result.errorMessage.empty() && run.result.data.empty() && run.result.externalFiles.empty(), "water attenuation distances not above 0 or nonfinite are rejected");
    }

    const float    s_InvalidAttenuationComponents[] = {0.0f, -0.0f, s_LargestNegative, s_SmallestAboveOne, std::numeric_limits<float>::quiet_NaN(), s_Infinity, -s_Infinity};
    constexpr auto s_AttenuationColorComponents     = std::extent_v<decltype(BSPConversionOptions::waterAttenuationColor)>;
    for (const auto value : s_InvalidAttenuationComponents)
    {
        for (std::size_t component = 0; component < s_AttenuationColorComponents; ++component)
        {
            BSPConversionOptions options;
            options.waterAttenuationColor[component] = value;
            const auto run                           = Convert(file, options);
            Require(ConversionError::InvalidRequest == run.result.error && !run.result.errorMessage.empty() && run.result.data.empty() && run.result.externalFiles.empty(), "water attenuation color components outside (0, 1] are rejected");
        }
    }

    //White absorbs nothing: it is how to turn absorption off.
    BSPConversionOptions clear;
    std::fill(std::begin(clear.waterAttenuationColor), std::end(clear.waterAttenuationColor), 1.0f);
    Require(Convert(file, clear).result.bSuccess, "a white water attenuation color is accepted");

    ConversionRun defaultRun;
    const auto    defaultDocument = ConvertAndParse(file, {}, defaultRun);
    const auto&   defaultMaterial = FaceMaterial(defaultDocument, ModelMesh(defaultDocument, 0, "water"), TestBSPWaterFace);

    BSPConversionOptions opaque;
    opaque.waterTransmissionFactor = 0;
    ConversionRun opaqueRun;
    const auto    document = ConvertAndParse(file, opaque, opaqueRun);
    const auto    water    = ModelMesh(document, 0, "water");
    const auto&   material = FaceMaterial(document, water, TestBSPWaterFace);
    Require(!material.contains("extensions") || material["extensions"].empty(), "a zero water transmission factor writes no material extensions");
    const auto opaqueTexture = BaseColorTexture(material);
    Require(opaqueTexture != s_NoTexture && opaqueTexture == defaultMaterial["extras"]["goldsrc"].value("liquidTexture", s_NoTexture) && !material["extras"]["goldsrc"].contains("liquidTexture"),
            "opaque water shows the texture that transmissive water names in its extras");
}

//The offsets of the z of a BSP model record's bounds: its mins, then its maxs, three floats each.
constexpr std::size_t s_ModelMinsZOffset = BSPAxes - 1;
constexpr std::size_t s_ModelMaxsZOffset = BSPAxes + s_ModelMinsZOffset;

//Writes the z of a bound of a model of the test BSP's model lump, at the float offset of the record.
static void SetModelBoundZ(BSPTestLumps& lumps, std::uint32_t model, std::size_t floatOffset, float z)
{
    std::memcpy(lumps[BSPModelLump].data() + model * GoldSrcRender::BSPModelBytes + floatOffset * sizeof(float), &z, sizeof(z));
}

//The test BSP whose world holds water above its floor: leaf 1, above z = 0, is water, and the world's bounds reach
//s_WaterHeight above the floor. The !water face lies on the floor, under the water, so the water has no surface.
static std::vector<std::uint8_t> MakeBSPWithWorldWater()
{
    constexpr std::uint32_t s_AboveFloorLeaf    = 1;
    constexpr float         s_WaterHeight       = 64.0f;
    constexpr std::int32_t  s_WaterLeafContents = BSPContentsWater;

    auto lumps = MakeConverterTestLumps();
    std::memcpy(lumps[BSPLeafLump].data() + s_AboveFloorLeaf * BSPLeafBytes, &s_WaterLeafContents, sizeof(s_WaterLeafContents));
    SetModelBoundZ(lumps, BSPWorldModel, s_ModelMaxsZOffset, s_WaterHeight);

    return AssembleTestBSP(lumps);
}

//The test BSP whose world holds a pool under its floor: the quad of the faces, [0, 64]^2 on z = 0, is the pool's
//surface, its water down to s_PoolDepth below, and solid around it. Node 1's back child, the solid below the floor,
//becomes a chain of nodes on new planes that leaves the pool in a new leaf of poolContents; the !water face covers the
//pool. lumps are the test BSP's, which the caller may have changed.
static std::vector<std::uint8_t> MakeBSPWithWorldPool(std::int32_t poolContents = BSPContentsWater, BSPTestLumps lumps = MakeConverterTestLumps())
{
    constexpr float         s_PoolDepth          = -64.0f;
    constexpr float         s_PoolSide           = static_cast<float>(TestBSPQuadSize);
    constexpr std::int32_t  s_AxisX              = 0;
    constexpr std::int32_t  s_AxisY              = 1;
    constexpr std::int32_t  s_AxisZ              = 2;
    constexpr std::int16_t  s_SolidChild         = -1;
    constexpr std::int16_t  s_PoolChild          = -4; //leaf 3, appended
    constexpr std::size_t   s_FloorNode          = 1;
    constexpr std::size_t   s_BackChildOffset    = sizeof(std::int32_t) + sizeof(std::int16_t);
    constexpr std::int32_t  s_NoVisibility       = -1;
    constexpr std::uint32_t s_LeafBoundsAndMarks = 2 * BSPAxes + 2; //mins, maxs, first mark surface, mark surface count
    constexpr std::uint32_t s_AmbientLevels      = 4;

    //The planes x = 0, x = 64, y = 0, y = 64 and z = s_PoolDepth, after the file's two.
    struct PoolPlane
    {
        float        normal[BSPAxes];
        float        dist;
        std::int32_t type;
    };
    const PoolPlane planes[]   = {{{1, 0, 0}, 0, s_AxisX}, {{1, 0, 0}, s_PoolSide, s_AxisX}, {{0, 1, 0}, 0, s_AxisY}, {{0, 1, 0}, s_PoolSide, s_AxisY}, {{0, 0, 1}, s_PoolDepth, s_AxisZ}};
    const auto      firstPlane = static_cast<std::int32_t>(lumps[BSPPlaneLump].size() / BSPPlaneBytes);
    const auto      firstNode  = static_cast<std::int16_t>(lumps[BSPNodeLump].size() / BSPNodeBytes);

    CBSPWriter planeWriter;
    CBSPWriter nodeWriter;

    for (std::size_t i = 0; i < std::size(planes); ++i)
    {
        planeWriter.Vector(planes[i].normal[0], planes[i].normal[1], planes[i].normal[2]);
        planeWriter.Float(planes[i].dist);
        planeWriter.Int32(planes[i].type);

        //Each node keeps the pool on its side of the plane and the solid on the other: the pool is in front of x = 0,
        //y = 0 and z = s_PoolDepth, behind x = 64 and y = 64. The next node, or the pool's leaf after the last.
        const bool bLast      = i + 1 == std::size(planes);
        const auto next       = bLast ? s_PoolChild : static_cast<std::int16_t>(firstNode + i + 1);
        const bool bPoolFront = planes[i].dist != s_PoolSide;

        nodeWriter.Int32(firstPlane + static_cast<std::int32_t>(i));
        nodeWriter.Int16(bPoolFront ? next : s_SolidChild);
        nodeWriter.Int16(bPoolFront ? s_SolidChild : next);

        for (std::uint32_t bound = 0; bound < 2 * BSPAxes; ++bound)
            nodeWriter.Int16(0);

        nodeWriter.UInt16(0);
        nodeWriter.UInt16(0);
    }

    CBSPWriter leafWriter;
    leafWriter.Int32(poolContents);
    leafWriter.Int32(s_NoVisibility);

    for (std::uint32_t field = 0; field < s_LeafBoundsAndMarks; ++field)
        leafWriter.Int16(0);

    for (std::uint32_t level = 0; level < s_AmbientLevels; ++level)
        leafWriter.UInt8(0);

    auto& planeLump = lumps[BSPPlaneLump];
    auto& nodeLump  = lumps[BSPNodeLump];
    auto& leafLump  = lumps[BSPLeafLump];
    planeLump.insert(planeLump.end(), planeWriter.Bytes().begin(), planeWriter.Bytes().end());
    nodeLump.insert(nodeLump.end(), nodeWriter.Bytes().begin(), nodeWriter.Bytes().end());
    leafLump.insert(leafLump.end(), leafWriter.Bytes().begin(), leafWriter.Bytes().end());
    std::memcpy(nodeLump.data() + s_FloorNode * BSPNodeBytes + s_BackChildOffset, &firstNode, sizeof(firstNode));

    SetModelBoundZ(lumps, BSPWorldModel, s_ModelMinsZOffset, s_PoolDepth);

    return AssembleTestBSP(lumps);
}


//The skin of brush water, and the model the appended static water shows.
constexpr char          s_WaterSkin[]      = "-3";
constexpr std::uint32_t s_StaticWaterModel = ConverterTestUnusedModel;

//The entity appended after the test entities.
constexpr std::uint32_t s_AppendedWaterEntity = ConverterTestEntityCount;

//The test BSP with three brush water entities: entity 0, a func_tank rendered as additive (not a static prop) and drawn
//rotated, and entity 4, both showing model 1; and an appended func_illusionary showing model 4 with angles, which its
//spawn clears, and the keys illusionaryKeys: a static prop without any. The models reach s_WaterDepth below the floor,
//where their trees' solid leaf, the water, lies.
static std::vector<std::uint8_t> MakeBSPWithBrushWater(const std::string& illusionaryKeys)
{
    static const std::string s_RotatedOrigin = "\"origin\" \"100 200 300\"\n";
    static const std::string s_SharedOrigin  = "\"origin\" \"-50 0 0\"\n";
    static const std::string s_SkinField     = std::string("\"skin\" \"") + s_WaterSkin + "\"\n";

    constexpr float     s_WaterDepth    = -64.0f;
    const std::uint32_t s_WaterModels[] = {ConverterTestSharedModel, s_StaticWaterModel};

    auto entities = std::string(ConverterTestEntities);

    for (const auto* pOrigin : {&s_RotatedOrigin, &s_SharedOrigin})
    {
        const auto position = entities.find(*pOrigin);
        Require(position != std::string::npos && entities.find(*pOrigin, position + 1) == std::string::npos, "each entity of model 1 has its own origin");
        entities.insert(position + pOrigin->size(), s_SkinField);
    }

    entities += "{\n\"classname\" \"func_illusionary\"\n\"model\" \"*" + std::to_string(s_StaticWaterModel) + "\"\n" + s_SkinField + "\"angles\" \"0 45 0\"\n" + illusionaryKeys + "}\n";

    auto lumps = MakeConverterTestLumps(entities.c_str());

    for (const auto model : s_WaterModels)
        SetModelBoundZ(lumps, model, s_ModelMinsZOffset, s_WaterDepth);

    return AssembleTestBSP(lumps);
}

//A brush water entity whose model another entity shows, or which rotates its model, stays thin water; entity 0 is
//brush water like any other; a func_illusionary's angles do not rotate its water, as they do not rotate its node, also
//when a targetname keeps it from being a static prop (#2524).
static void TestBrushWaterVolumeBlocks()
{
    const auto run = Convert(MakeBSPWithBrushWater({}), {});
    Require(run.result.bSuccess && run.result.statistics.waterBodyCount == 3 && run.result.statistics.waterVolumeCount == 0, "each brush water entity's water is a body, none a volume");

    const auto rotated = "the entity rotates its model (body 0 of model " + std::to_string(ConverterTestSharedModel) + " (entity " + std::to_string(ConverterTestTankEntity) + "))";
    const auto shared  = "more than one entity shows the model (body 0 of model " + std::to_string(ConverterTestSharedModel) + " (entity " + std::to_string(ConverterTestSharedEntity) + "))";
    const auto still   = "(body 0 of model " + std::to_string(s_StaticWaterModel) + " (entity " + std::to_string(s_AppendedWaterEntity) + "))";
    Require(HasDiagnosticSaying(run.result, DiagnosticCode::WaterVolumeDegraded, rotated), "entity 0's rotated water stays thin, named by its own index");
    Require(HasDiagnosticSaying(run.result, DiagnosticCode::WaterVolumeDegraded, shared), "the shared model's water stays thin");
    Require(HasDiagnosticSaying(run.result, DiagnosticCode::WaterVolumeDegraded, still) && !HasDiagnosticSaying(run.result, DiagnosticCode::WaterVolumeDegraded, "the entity rotates its model " + still), "the static prop's water is not rotated");

    const auto controlled = Convert(MakeBSPWithBrushWater("\"targetname\" \"pool\"\n"), {});
    Require(controlled.result.bSuccess && controlled.result.statistics.waterBodyCount == 3, "the controlled func_illusionary's water is a body");
    Require(HasDiagnosticSaying(controlled.result, DiagnosticCode::WaterVolumeDegraded, still) && !HasDiagnosticSaying(controlled.result, DiagnosticCode::WaterVolumeDegraded, "the entity rotates its model " + still), "the controlled func_illusionary's water is not rotated");
}

//The entity showing the water model, func_button entity 3, as the test entities write it.
constexpr char s_WaterModelEntity[] = "{\n\"classname\" \"func_button\"\n\"model\" \"*3\"\n}\n";

//The test lumps with entity 3 written as entity instead.
static BSPTestLumps MakeLumpsWithWaterModelEntity(const std::string& entity)
{
    auto       entities = std::string(ConverterTestEntities);
    const auto position = entities.find(s_WaterModelEntity);
    Require(position != std::string::npos, "the test entities write the water model's entity");
    entities.replace(position, std::char_traits<char>::length(s_WaterModelEntity), entity);

    return MakeConverterTestLumps(entities.c_str());
}

//Turns the water face upright: it becomes the square x = 0, y and z in [0, 64], on a plane of its own appended to the
//file's, so that it is a side of model 3's water (and of the world's, which draws every water face).
static void StandWaterFaceUp(BSPTestLumps& lumps)
{
    constexpr std::uint32_t s_FacePlaneOffset     = 0;
    constexpr std::uint32_t s_FaceFirstEdgeOffset = TestBSPFaceSideOffset + sizeof(std::int16_t);
    constexpr std::int32_t  s_PlaneAxialX         = 0;
    constexpr float         s_Side                = static_cast<float>(TestBSPQuadSize);
    constexpr std::uint32_t s_SquareCorners       = 4;

    const auto firstVertex   = static_cast<std::uint16_t>(lumps[BSPVertexLump].size() / BSPVertexBytes);
    const auto firstEdge     = static_cast<std::int32_t>(lumps[BSPEdgeLump].size() / BSPEdgeBytes);
    const auto firstSurfEdge = static_cast<std::uint16_t>(lumps[BSPSurfEdgeLump].size() / BSPSurfEdgeBytes);
    const auto plane         = static_cast<std::uint16_t>(lumps[BSPPlaneLump].size() / BSPPlaneBytes);

    CBSPWriter planes;
    planes.Vector(1, 0, 0);
    planes.Float(0);
    planes.Int32(s_PlaneAxialX);

    CBSPWriter vertices;
    vertices.Vector(0, 0, 0);
    vertices.Vector(0, s_Side, 0);
    vertices.Vector(0, s_Side, s_Side);
    vertices.Vector(0, 0, s_Side);

    CBSPWriter edges;
    CBSPWriter surfEdges;

    for (std::uint32_t corner = 0; corner < s_SquareCorners; ++corner)
    {
        edges.UInt16(static_cast<std::uint16_t>(firstVertex + corner));
        edges.UInt16(static_cast<std::uint16_t>(firstVertex + (corner + 1) % s_SquareCorners));
        surfEdges.Int32(firstEdge + static_cast<std::int32_t>(corner));
    }

    for (auto [lump, pWriter] : {std::pair{BSPPlaneLump, &planes}, std::pair{BSPVertexLump, &vertices}, std::pair{BSPEdgeLump, &edges}, std::pair{BSPSurfEdgeLump, &surfEdges}})
        lumps[lump].insert(lumps[lump].end(), pWriter->Bytes().begin(), pWriter->Bytes().end());

    //Every index is below 2^16, so patching the low half of the little-endian int32 first edge sets it.
    PatchUInt16(lumps[BSPFaceLump], TestBSPWaterFace * TestBSPFaceBytes + s_FacePlaneOffset, plane);
    PatchUInt16(lumps[BSPFaceLump], TestBSPWaterFace * TestBSPFaceBytes + s_FaceFirstEdgeOffset, firstSurfEdge);
}

//The goldsrc extras of the material of the water face in the model's water mesh.
static const json& WaterFaceExtras(const Document& document, std::uint32_t model)
{
    return FaceMaterial(document, ModelMesh(document, model, "water"), TestBSPWaterFace)["extras"]["goldsrc"];
}

//The plane distance of the fixture's water face, horizontal at z = 0, and of the upright one of StandWaterFaceUp, at
//x = 0.
constexpr double s_TestWaterPlaneDistance = 0;

//Whether the model's water face is in its water mesh, in a material that carries the distance of the face's plane.
static bool IsWaterFaceOnItsPlane(const Document& document, std::uint32_t model)
{
    const auto& extras = WaterFaceExtras(document, model);

    return !document.Goldsrc()["models"][model].contains("omittedWaterFaces") && extras.value("waterPlaneDistance", json()) == s_TestWaterPlaneDistance;
}

//GoldSrc's R_DrawBrushModel draws the water of a brush entity only above the bottom of the entity's bounds where it is
//drawn, and its sides (planes that are not horizontal) only with gl_watersides (#2520). The bottom moves with the
//entity (#2523), so the asset keeps every water face of a brush model, in a material with the distance of its plane for
//the renderer to compare. Model 3's horizontal water face lies ConverterTestWaterModelDepth above its bottom; the world
//draws every water face.
static void TestBrushWaterPlanes()
{
    constexpr char  s_RaisedEntity[] = "{\n\"classname\" \"func_button\"\n\"model\" \"*3\"\n\"origin\" \"0 0 64\"\n}\n";
    constexpr float s_ModelBottomZ   = 0;

    ConversionRun run;
    const auto    drawn = ConvertAndParse(MakeConverterTestBSP(), {}, run);
    Require(IsWaterFaceOnItsPlane(drawn, ConverterTestWaterModel) && !WaterFaceExtras(drawn, ConverterTestWaterModel).contains("waterSide"), "water above the bottom of the bounds carries its plane");
    Require(!WaterFaceExtras(drawn, BSPWorldModel).contains("waterPlaneDistance"), "the world's water carries no plane");

    //At the bottom of the bounds where the entity rests, or with the entity's origin raising the bottom to it, the face
    //stays: the entity may move, and its plane distance is in the model's space.
    auto atBottom = MakeConverterTestLumps();
    SetModelBoundZ(atBottom, ConverterTestWaterModel, s_ModelMinsZOffset, s_ModelBottomZ);
    const auto bottom = ConvertAndParse(AssembleTestBSP(atBottom), {}, run);
    Require(IsWaterFaceOnItsPlane(bottom, ConverterTestWaterModel) && !HasDiagnosticSaying(run.result, DiagnosticCode::UnexportedFace, "water"), "water at the bottom of the bounds stays");
    const auto raised = ConvertAndParse(AssembleTestBSP(MakeLumpsWithWaterModelEntity(s_RaisedEntity)), {}, run);
    Require(IsWaterFaceOnItsPlane(raised, ConverterTestWaterModel), "the plane distance is in the model's space");

    auto upright = MakeConverterTestLumps();
    StandWaterFaceUp(upright);
    const auto  side     = ConvertAndParse(AssembleTestBSP(upright), {}, run);
    const auto& extras   = WaterFaceExtras(side, ConverterTestWaterModel);
    const auto& material = FaceMaterial(side, ModelMesh(side, ConverterTestWaterModel, "water"), TestBSPWaterFace);
    Require(extras.value("waterSide", false) && IsWaterFaceOnItsPlane(side, ConverterTestWaterModel) && extras["surfaceType"] == "water" && material["doubleSided"] == true &&
                material["name"].get<std::string>().find("_side") != std::string::npos,
            "an upright water face of a brush model takes a side material of its own");
    Require(!WaterFaceExtras(side, BSPWorldModel).contains("waterSide"), "the world's upright water is no side");
}

//Whether the model's water face is left out because GoldSrc never draws it where the model's static entities rest: the
//model has no water mesh, and the face alone is in its omittedWaterFaces.
static bool IsWaterFaceOmitted(const Document& document, std::uint32_t model)
{
    const auto& entry = document.Goldsrc()["models"][model];

    return ModelMesh(document, model, "water") < 0 && entry.value("omittedWaterFaces", json::array()) == json::array({TestBSPWaterFace});
}

//A brush model shown only by static props (#2523): they never move and the package draws them, so its water is sorted
//where they rest, as GoldSrc draws it there, and carries no plane. A model a static prop and another entity share is
//runtime-owned, and its water carries its plane.
static void TestStaticBrushWater()
{
    constexpr char  s_StaticEntity[]       = "{\n\"classname\" \"func_wall\"\n\"model\" \"*3\"\n}\n";
    constexpr char  s_RaisedStaticEntity[] = "{\n\"classname\" \"func_wall\"\n\"model\" \"*3\"\n\"origin\" \"0 0 64\"\n}\n";
    constexpr char  s_SharedEntities[]     = "{\n\"classname\" \"func_wall\"\n\"model\" \"*3\"\n}\n{\n\"classname\" \"func_button\"\n\"model\" \"*3\"\n}\n";
    constexpr float s_ModelBottomZ         = 0;

    ConversionRun run;
    const auto    drawn  = ConvertAndParse(AssembleTestBSP(MakeLumpsWithWaterModelEntity(s_StaticEntity)), {}, run);
    const auto&   extras = WaterFaceExtras(drawn, ConverterTestWaterModel);
    Require(!extras.contains("waterPlaneDistance") && !extras.contains("waterSide") && !drawn.Goldsrc()["models"][ConverterTestWaterModel].contains("omittedWaterFaces"),
            "a static model's water above the bottom of its bounds is drawn as it is, without a plane");

    auto atBottom = MakeLumpsWithWaterModelEntity(s_StaticEntity);
    SetModelBoundZ(atBottom, ConverterTestWaterModel, s_ModelMinsZOffset, s_ModelBottomZ);
    const auto bottom = ConvertAndParse(AssembleTestBSP(atBottom), {}, run);
    Require(IsWaterFaceOmitted(bottom, ConverterTestWaterModel) && HasDiagnosticSaying(run.result, DiagnosticCode::UnexportedFace, "omittedWaterFaces"), "a static model's water at the bottom of its bounds is left out and listed");

    const auto raised = ConvertAndParse(AssembleTestBSP(MakeLumpsWithWaterModelEntity(s_RaisedStaticEntity)), {}, run);
    Require(IsWaterFaceOmitted(raised, ConverterTestWaterModel), "the bottom is where the static entity rests");

    auto upright = MakeLumpsWithWaterModelEntity(s_StaticEntity);
    StandWaterFaceUp(upright);
    const auto  side       = ConvertAndParse(AssembleTestBSP(upright), {}, run);
    const auto& sideExtras = WaterFaceExtras(side, ConverterTestWaterModel);
    Require(sideExtras.value("waterSide", false) && !sideExtras.contains("waterPlaneDistance"), "an upright water face of a static model takes a side material without a plane");

    auto sharedAtBottom = MakeLumpsWithWaterModelEntity(s_SharedEntities);
    SetModelBoundZ(sharedAtBottom, ConverterTestWaterModel, s_ModelMinsZOffset, s_ModelBottomZ);
    const auto shared = ConvertAndParse(AssembleTestBSP(sharedAtBottom), {}, run);
    Require(IsWaterFaceOnItsPlane(shared, ConverterTestWaterModel), "a model a static prop shares with another entity keeps its water on its plane");
}

//Points of the world pool's water and of the air over it, and the pool's depth.
static const Vec3     s_InPool{TestBSPQuadSize / 2.0, TestBSPQuadSize / 2.0, -(TestBSPQuadSize / 2.0)};
static const Vec3     s_OverPool{TestBSPQuadSize / 2.0, TestBSPQuadSize / 2.0, TestBSPQuadSize / 2.0};
constexpr double      s_WorldPoolDepth  = TestBSPQuadSize;
constexpr const char* s_VolumeExtension = "KHR_materials_volume";

//The components of a cell plane, [x, y, z, dist], and of a vector's coordinates and texture coordinates.
constexpr std::size_t s_CellPlaneComponents = 4;
constexpr std::size_t s_CellPlaneDistance   = 3;
constexpr std::size_t s_X                   = 0;
constexpr std::size_t s_Y                   = 1;
constexpr std::size_t s_Z                   = 2;
constexpr std::size_t s_U                   = 0;
constexpr std::size_t s_V                   = 1;

//Whether the point lies behind every plane of the water volume's cell ([x, y, z, dist], facing out of it).
static bool IsInWaterVolumeCell(const json& cell, const Vec3& point)
{
    for (const auto& plane : cell["planes"])
    {
        Require(plane.size() == s_CellPlaneComponents, "a cell plane is a normal and a distance");

        const Vec3 normal{plane[s_X].get<double>(), plane[s_Y].get<double>(), plane[s_Z].get<double>()};

        if (DotVec3(normal, point) > plane[s_CellPlaneDistance].get<double>())
            return false;
    }

    return true;
}

//The texture coordinates of each position of a primitive, by position.
static std::map<std::tuple<float, float, float>, std::pair<float, float>> MapPrimitiveTexcoords(const Document& document, const json& primitive)
{
    const auto positions = ReadFloats(document, primitive["attributes"]["POSITION"].get<int>(), BSPAxes);
    const auto texcoords = ReadFloats(document, primitive["attributes"]["TEXCOORD_0"].get<int>(), BSPTextureAxes);

    std::map<std::tuple<float, float, float>, std::pair<float, float>> map;

    for (std::size_t vertex = 0; vertex < positions.size() / BSPAxes; ++vertex)
    {
        const auto* pPosition = &positions[vertex * BSPAxes];
        const auto* pTexcoord = &texcoords[vertex * BSPTextureAxes];

        map[{pPosition[s_X], pPosition[s_Y], pPosition[s_Z]}] = {pTexcoord[s_U], pTexcoord[s_V]};
    }

    return map;
}

//The volumes are numbered from 0 in the order of their groups, without the groups that stay thin water.
static void TestNumberWaterVolumes()
{
    BSPWaterVolumes volumes;
    volumes.groups.resize(4);
    volumes.groups[0].block = BSPWaterVolumeBlock::Moves;
    volumes.groups[2].block = BSPWaterVolumeBlock::NotClosed;

    const std::vector<std::uint32_t> expected = {BSPNoWaterVolume, 0, BSPNoWaterVolume, 1};
    Require(NumberWaterVolumes(volumes) == expected, "the volume groups are numbered from 0, the thin ones not at all");
}

//Taking faces out of water primitives keeps the other faces' records, order and vertices, renumbered from 0, and
//removes a primitive left without faces; the taken faces' records come back by face.
static void TestTakeWaterFaces()
{
    constexpr std::uint32_t s_FaceA    = 3;
    constexpr std::uint32_t s_FaceB    = 5;
    constexpr std::uint32_t s_FaceC    = 9;
    constexpr std::uint32_t s_FaceD    = 11;
    constexpr std::uint32_t s_Triangle = 3;
    constexpr std::uint32_t s_TexInfoA = 1;
    constexpr std::uint32_t s_TexInfoC = 2;
    constexpr std::uint32_t s_Vertices = 7;
    constexpr std::uint32_t s_Material = 4;
    constexpr float         s_Lightmap = 0.5f;

    //Faces A, B and C in one primitive, B sharing vertex 2 with A; face D alone in another.
    BSPPrimitive shared;
    shared.material = s_Material;

    for (std::uint32_t vertex = 0; vertex < s_Vertices; ++vertex)
    {
        const auto value = static_cast<float>(vertex);
        shared.positions.push_back({value, value, value});
        shared.normals.push_back({0, 0, 1});
        shared.texcoords.push_back({value, -value});
        shared.lightmapTexcoords.push_back({value, s_Lightmap});
    }

    shared.indices = {0, 1, 2, 2, 3, 4, 4, 5, 6};
    shared.faces   = {{s_FaceA, 0, s_Triangle, s_TexInfoA}, {s_FaceB, s_Triangle, s_Triangle}, {s_FaceC, 2 * s_Triangle, s_Triangle, s_TexInfoC}};

    BSPPrimitive alone;
    alone.positions = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    alone.normals   = {{0, 0, 1}, {0, 0, 1}, {0, 0, 1}};
    alone.texcoords = {{0, 0}, {0, 0}, {0, 0}};
    alone.indices   = {0, 1, 2};
    alone.faces     = {{s_FaceD, 0, s_Triangle}};

    std::vector<BSPPrimitive> primitives = {shared, alone};
    const auto                taken      = TakeWaterFaces(primitives, {s_FaceB, s_FaceD});

    Require(taken.size() == 2 && taken.at(s_FaceB).firstIndex == s_Triangle && taken.at(s_FaceD).face == s_FaceD, "the taken faces' records come back by face");
    Require(primitives.size() == 1, "the primitive left without faces is removed");

    const auto& kept = primitives.front();
    Require(kept.material == s_Material && kept.faces.size() == 2 && kept.faces[0].face == s_FaceA && kept.faces[1].face == s_FaceC, "the other faces keep their order");
    Require(kept.faces[0].firstIndex == 0 && kept.faces[1].firstIndex == s_Triangle && kept.faces[1].indexCount == s_Triangle && kept.faces[1].texInfo == s_TexInfoC, "their records follow their triangles");
    Require(kept.indices.size() == 2 * s_Triangle && kept.positions.size() == 2 * s_Triangle, "only the kept faces' vertices are left");

    for (std::size_t index = 0; index < kept.indices.size(); ++index)
    {
        const auto  vertex   = kept.indices[index];
        const auto  original = index < s_Triangle ? shared.indices[index] : shared.indices[index + s_Triangle];
        const auto& position = kept.positions[vertex];
        const auto  value    = static_cast<float>(original);

        Require(position.x == value && kept.texcoords[vertex].y == -value && kept.lightmapTexcoords[vertex].x == value && kept.normals.size() == kept.positions.size(), "each kept corner keeps its vertex's attributes");
    }

    //The primitives of a water volume are left as they are, even with a face taken from the thin water: its surface,
    //and its shell, which has no face records (#2520: a brush model with a volume and thin water sides).
    constexpr std::uint32_t s_Volume = 2;

    BSPPrimitive surface = alone;
    surface.waterVolume  = s_Volume;

    BSPPrimitive shell;
    shell.waterVolume       = s_Volume;
    shell.bWaterVolumeShell = true;
    shell.positions         = alone.positions;
    shell.indices           = alone.indices;

    std::vector<BSPPrimitive> withVolume = {alone, surface, shell};
    const auto                takenThin  = TakeWaterFaces(withVolume, {s_FaceD});

    Require(takenThin.size() == 1 && withVolume.size() == 2, "only the thin primitive gives up its face and is removed");
    Require(withVolume[0].waterVolume == s_Volume && !withVolume[0].bWaterVolumeShell && withVolume[0].faces.size() == 1 && withVolume[0].indices == alone.indices, "the volume's surface keeps its face");
    Require(withVolume[1].waterVolume == s_Volume && withVolume[1].bWaterVolumeShell && withVolume[1].indices == shell.indices, "the volume's shell stays");
}

//Without brush entities in the asset, their water neither has bodies nor joins the world's volumes.
static void TestWaterVolumesWithoutBrushEntities()
{
    const auto file = MakeBSPWithBrushWater({});

    BSPConversionOptions withoutBrushes;
    withoutBrushes.bPreserveBrushEntities = false;

    const auto run = Convert(file, withoutBrushes);
    Require(run.result.bSuccess && run.result.statistics.waterBodyCount == 0 && !HasDiagnostic(run.result, DiagnosticCode::WaterVolumeDegraded), "brush water left out of the asset has no bodies");
}

//The world's pool is a volume: its !water face leaves the thin water for the volume's surface primitive, which keeps
//the face's record and texture coordinates, and a shell primitive closes it, both drawn with a material of the volume
//whose KHR_materials_volume holds the pool's thickness and the options' attenuation. The model's extras describe the
//volume with the cell of its water. Without volumes, the face stays thin water.
static void TestWaterVolumeOfWorldPool()
{
    const auto    file = MakeBSPWithWorldPool();
    ConversionRun run;
    const auto    document = ConvertAndParse(file, {}, run);

    const auto& statistics = run.result.statistics;
    Require(statistics.waterBodyCount == 1 && statistics.waterVolumeCount == 1 && statistics.waterVolumeBodyCount == 1 && statistics.degradedWaterGroupCount == 0, "the pool is one body, a volume");
    Require(!HasDiagnostic(run.result, DiagnosticCode::WaterVolumeDegraded), "no water stays thin");

    const auto& gltf    = document.gltf;
    const auto& volumes = document.Goldsrc()["models"][BSPWorldModel]["waterVolumes"];
    Require(volumes.size() == 1, "the world has one water volume");

    const auto& volume = volumes.front();
    Require(volume["id"] == 0 && volume["contents"] == BSPContentsWater && volume["liquidType"] == "water", "the volume is group 0 of water");
    Require(volume["omittedFaces"].empty(), "the volume's surface keeps the pool's !water face, which faces out of it");

    const auto  mesh       = ModelMesh(document, BSPWorldModel, "water");
    const auto& primitives = gltf["meshes"][mesh]["primitives"];
    const auto  surface    = volume["surfacePrimitive"].get<std::size_t>();
    const auto  shell      = volume["shellPrimitive"].get<std::size_t>();
    Require(primitives.size() == 2 && surface != shell && surface < primitives.size() && shell < primitives.size(), "the thin water primitive is gone; the surface and the shell are left");

    const auto faces = MeshFaces(document, mesh);
    Require(faces.size() == 1 && faces.count(TestBSPWaterFace) && faces.find(TestBSPWaterFace)->second.primitive == surface, "the surface keeps the face's record");

    const auto& surfaceExtras = primitives[surface]["extras"]["goldsrc"];
    const auto& shellExtras   = primitives[shell]["extras"]["goldsrc"];
    Require(surfaceExtras["waterVolume"] == 0 && !surfaceExtras.contains("waterVolumeShell"), "the surface names its volume");
    Require(shellExtras["waterVolume"] == 0 && shellExtras["waterVolumeShell"] == true && shellExtras["faceCount"] == 0, "the shell names its volume and has no faces");

    const auto materialIndex = volume["material"].get<std::size_t>();
    Require(primitives[surface]["material"] == materialIndex && primitives[shell]["material"] == materialIndex, "the surface and the shell share the volume's material");

    const auto& material  = gltf["materials"][materialIndex];
    const auto  thickness = ExtensionProperty(material, s_VolumeExtension, "thicknessFactor");
    Require(material["extras"]["goldsrc"]["waterVolume"] == 0 && material["extras"]["goldsrc"]["liquidType"] == "water", "the material names its volume and liquid");
    Require(!material.value("doubleSided", false), "the volume's material is single-sided, as KHR_materials_volume asks");
    Require(thickness >= s_WorldPoolDepth && volume["mins"][s_Z].get<double>() <= -s_WorldPoolDepth && volume["maxs"][s_Z].get<double>() == 0,
            "the volume reaches from the pool's surface to its pushed floor, its thickness");

    const BSPConversionOptions defaults;
    const auto&                volumeExtension = material["extensions"][s_VolumeExtension];
    Require(volumeExtension["attenuationDistance"].get<double>() == static_cast<double>(defaults.waterAttenuationDistance) * defaults.scaleFactor, "water absorbs over the options' distance");

    for (std::size_t component = 0; component < BSPAxes; ++component)
        Require(volumeExtension["attenuationColor"][component].get<double>() == static_cast<double>(defaults.waterAttenuationColor[component]), "water absorbs the options' color");

    const auto& extensionsUsed = gltf["extensionsUsed"];
    Require(std::find(extensionsUsed.begin(), extensionsUsed.end(), s_VolumeExtension) != extensionsUsed.end(), "the asset uses KHR_materials_volume");

    const auto& cells = volume["cells"];
    Require(cells.size() == 1 && IsInWaterVolumeCell(cells.front(), s_InPool) && !IsInWaterVolumeCell(cells.front(), s_OverPool), "the volume's cell holds the pool's water, not the air over it");

    WriteOutput("converter_water_volume.glb", run.result.data);

    //The shadow proxy keeps the surface as a stopper and leaves out the shell, all of whose faces lie under it.
    tinygltf::Model world;
    ShadowCasterSet casters;
    std::string     error;
    Require(LoadShadowProxyWorldModel(run.result.data, world, error) && ReadShadowCasters(world, casters, error), "the shadow proxy reads the pool's casters");

    std::size_t stoppers{};

    for (const auto& group : casters.groups)
    {
        for (const auto& primitive : group.primitives)
        {
            if (primitive.role != ShadowPrimitiveRole::Stopper)
                continue;

            ++stoppers;

            for (const auto& position : primitive.positions)
                Require(position.z >= -s_PositionTolerance, "no stopper of the shadow proxy lies under the pool's surface: the shell is left out");
        }
    }

    Require(stoppers > 0, "the pool's surface stops the shadow proxy's rays");

    //Without volumes the face is thin water; the surface maps the texture as it does.
    BSPConversionOptions withoutVolumes;
    withoutVolumes.bExportWaterVolumes = false;

    ConversionRun thinRun;
    const auto    thin       = ConvertAndParse(file, withoutVolumes, thinRun);
    const auto    thinMesh   = ModelMesh(thin, BSPWorldModel, "water");
    const auto    thinFaces  = MeshFaces(thin, thinMesh);
    const auto&   thinVolume = thin.Goldsrc()["models"][BSPWorldModel];
    Require(thinFaces.size() == 1 && thinFaces.count(TestBSPWaterFace) && !thinVolume.contains("waterVolumes"), "without volumes the face stays thin water");

    const auto thinTexcoords = MapPrimitiveTexcoords(thin, thin.gltf["meshes"][thinMesh]["primitives"].front());

    for (const auto& vertex : MapPrimitiveTexcoords(document, primitives[surface]))
    {
        const auto found = thinTexcoords.find(vertex.first);
        Require(found != thinTexcoords.end() && found->second == vertex.second, "the surface maps the face's texture as the thin water does");
    }
}

//Requires material to be murky slime: part of its light passes, the rest is its texture's diffuse reflection.
static void RequireSlimeSurface(const json& material)
{
    const auto transmission = ExtensionProperty(material, "KHR_materials_transmission", "transmissionFactor");
    Require(transmission > 0 && transmission < 1, "slime lets part of the light through");
    Require(BaseColorTexture(material) != s_NoTexture, "slime shows its texture as its base color");
    Require(!material["extras"]["goldsrc"].contains("liquidTexture"), "the extras name no texture the base color shows");
}

//The volume's material of a pool of slime under a !water face: its liquid comes from the leaf's contents, not the
//texture's name, and slime absorbs light by its texture's average color. Scaling the map scales the attenuation
//distances, in the scene's units, but not the thickness, in the mesh's.
static void TestWaterVolumeMaterials()
{
    constexpr float s_Scale = 2.0f;

    ConversionRun run;
    const auto    slime  = ConvertAndParse(MakeBSPWithWorldPool(BSPContentsSlime), {}, run);
    const auto&   volume = slime.Goldsrc()["models"][BSPWorldModel]["waterVolumes"].front();
    Require(volume["contents"] == BSPContentsSlime && volume["liquidType"] == "slime", "the pool's volume is slime by its contents");

    const auto& slimeMaterial = slime.gltf["materials"][volume["material"].get<std::size_t>()];
    const auto& slimeVolume   = slimeMaterial["extensions"][s_VolumeExtension];
    Require(slimeMaterial["extras"]["goldsrc"]["liquidType"] == "slime", "slime's volume material names its liquid");
    RequireSlimeSurface(slimeMaterial);

    //The WAD holds the !water texture.
    const auto average = TestTextureAverage(TestBSPTextureSize * TestBSPTextureSize);

    for (std::size_t channel = 0; channel < RGBChannels; ++channel)
        Require(std::fabs(slimeVolume["attenuationColor"][channel].get<double>() - average[channel]) < s_UnitTolerance, "slime absorbs by its texture's average color");

    BSPConversionOptions scaled;
    scaled.scaleFactor = s_Scale;

    const auto  scaledSlime         = ConvertAndParse(MakeBSPWithWorldPool(BSPContentsSlime), scaled, run);
    const auto& scaledVolume        = scaledSlime.Goldsrc()["models"][BSPWorldModel]["waterVolumes"].front();
    const auto& scaledSlimeMaterial = scaledSlime.gltf["materials"][scaledVolume["material"].get<std::size_t>()];
    Require(ExtensionProperty(slimeMaterial, s_VolumeExtension, "attenuationDistance") > 0, "slime absorbs over a distance");
    Require(ExtensionProperty(scaledSlimeMaterial, s_VolumeExtension, "attenuationDistance") == ExtensionProperty(slimeMaterial, s_VolumeExtension, "attenuationDistance") * s_Scale,
            "slime's attenuation distance scales with the map");

    //Thin slime has no medium to absorb light, but its surface is murky all the same.
    const auto thinSlime     = ConvertAndParse(MakeBSPWithFloorTexture("!slime"), {}, run);
    const auto thinMaterials = thinSlime.gltf["materials"];
    const auto pThinMaterial = std::find_if(thinMaterials.begin(), thinMaterials.end(), [](const json& material) { return material["extras"]["goldsrc"].value("liquidType", std::string{}) == "slime"; });
    Require(pThinMaterial != thinMaterials.end() && !(*pThinMaterial)["extensions"].contains(s_VolumeExtension), "the floor is thin slime by its texture's name");
    RequireSlimeSurface(*pThinMaterial);

    const auto  defaultPool = ConvertAndParse(MakeBSPWithWorldPool(), {}, run);
    const auto  scaledPool  = ConvertAndParse(MakeBSPWithWorldPool(), scaled, run);
    const auto& defaultMaterial =
        defaultPool.gltf["materials"][defaultPool.Goldsrc()["models"][BSPWorldModel]["waterVolumes"].front()["material"].get<std::size_t>()];
    const auto& scaledMaterial = scaledPool.gltf["materials"][scaledPool.Goldsrc()["models"][BSPWorldModel]["waterVolumes"].front()["material"].get<std::size_t>()];
    Require(ExtensionProperty(scaledMaterial, s_VolumeExtension, "attenuationDistance") == ExtensionProperty(defaultMaterial, s_VolumeExtension, "attenuationDistance") * s_Scale,
            "the attenuation distance scales with the map");
    Require(ExtensionProperty(scaledMaterial, s_VolumeExtension, "thicknessFactor") == ExtensionProperty(defaultMaterial, s_VolumeExtension, "thicknessFactor"),
            "the thickness stays in the mesh's units");
}

//The name of the converter's built-in water normal map texture, and the glTF wrap mode it repeats with.
constexpr const char* s_WaterNormalName = "water_normal";
constexpr int         s_GLTFRepeat      = 10497;

//The glTF textures of document named s_WaterNormalName.
static std::vector<int> FindWaterNormalTextures(const Document& document)
{
    std::vector<int> found;
    const auto&      textures = document.gltf["textures"];

    for (std::size_t i = 0; i < textures.size(); ++i)
    {
        if (textures[i].value("name", std::string{}) == s_WaterNormalName)
            found.push_back(static_cast<int>(i));
    }

    return found;
}

//The normal texture of a material, s_NoTexture without one.
static int NormalTexture(const json& material)
{
    return material.contains("normalTexture") ? material["normalTexture"].value("index", s_NoTexture) : s_NoTexture;
}

//The primitives of a mesh whose material reads a normal map have tangents, the others none: unit tangents orthogonal to
//their normals, with a handedness of 1 or -1; along every edge of a triangle U grows with the tangent and V with the
//bitangent, normal x tangent times the handedness, where they change along it (a face is planar); returns how many
//primitives have them.
static std::size_t RequireNormalMapTangents(const Document& document, int mesh)
{
    constexpr std::size_t s_Vec2 = 2;
    constexpr std::size_t s_Vec3 = 3;
    constexpr std::size_t s_Vec4 = 4;
    constexpr double      s_Unit = 1e-4;
    //Edges along which U changes less than this are left out of the direction check.
    constexpr double s_MinEdgeU = 1e-3;

    std::size_t withTangents = 0;

    for (const auto& primitive : document.gltf["meshes"][mesh]["primitives"])
    {
        const auto& attributes = primitive["attributes"];
        const bool  bNormalMap = NormalTexture(document.gltf["materials"][primitive["material"].get<int>()]) != s_NoTexture;
        Require(bNormalMap == attributes.contains("TANGENT"), "exactly the primitives whose material reads a normal map have tangents");

        if (!bNormalMap)
            continue;

        ++withTangents;

        const auto positions = ReadFloats(document, attributes["POSITION"].get<int>(), s_Vec3);
        const auto normals   = ReadFloats(document, attributes["NORMAL"].get<int>(), s_Vec3);
        const auto texcoords = ReadFloats(document, attributes["TEXCOORD_0"].get<int>(), s_Vec2);
        const auto tangents  = ReadFloats(document, attributes["TANGENT"].get<int>(), s_Vec4);
        const auto indices   = ReadIndices(document, primitive["indices"].get<int>());
        Require(tangents.size() / s_Vec4 == positions.size() / s_Vec3, "a tangent for every vertex");

        for (std::size_t i = 0; i < positions.size() / s_Vec3; ++i)
        {
            const auto* pTangent = &tangents[i * s_Vec4];
            const auto* pNormal  = &normals[i * s_Vec3];
            const auto  length   = std::sqrt(pTangent[0] * pTangent[0] + pTangent[1] * pTangent[1] + pTangent[2] * pTangent[2]);
            const auto  dot      = pTangent[0] * pNormal[0] + pTangent[1] * pNormal[1] + pTangent[2] * pNormal[2];
            Require(std::fabs(length - 1) < s_Unit && std::fabs(dot) < s_Unit && std::fabs(pTangent[3]) == 1, "tangents are unit, orthogonal to the normal and handed");
        }

        for (std::size_t i = 0; i < indices.size(); ++i)
        {
            const auto  a           = indices[i];
            const auto  b           = indices[i - i % s_Vec3 + (i + 1) % s_Vec3];
            const auto  u           = texcoords[b * s_Vec2] - texcoords[a * s_Vec2];
            const auto  v           = texcoords[b * s_Vec2 + 1] - texcoords[a * s_Vec2 + 1];
            const auto* pTangent    = &tangents[a * s_Vec4];
            const auto* pNormal     = &normals[a * s_Vec3];
            const float edge[]      = {positions[b * s_Vec3] - positions[a * s_Vec3], positions[b * s_Vec3 + 1] - positions[a * s_Vec3 + 1], positions[b * s_Vec3 + 2] - positions[a * s_Vec3 + 2]};
            const float bitangent[] = {(pNormal[1] * pTangent[2] - pNormal[2] * pTangent[1]) * pTangent[3], (pNormal[2] * pTangent[0] - pNormal[0] * pTangent[2]) * pTangent[3],
                                       (pNormal[0] * pTangent[1] - pNormal[1] * pTangent[0]) * pTangent[3]};

            const auto alongTangent   = pTangent[0] * edge[0] + pTangent[1] * edge[1] + pTangent[2] * edge[2];
            const auto alongBitangent = bitangent[0] * edge[0] + bitangent[1] * edge[1] + bitangent[2] * edge[2];

            if (std::fabs(u) >= s_MinEdgeU)
                Require((alongTangent > 0) == (u > 0), "U grows along the tangent");

            if (std::fabs(v) >= s_MinEdgeU)
                Require((alongBitangent > 0) == (v > 0), "V grows along the bitangent");
        }
    }

    return withTangents;
}

//The handedness of the tangents of the primitives of a mesh whose material reads a normal map.
static std::set<float> TangentHandedness(const Document& document, int mesh)
{
    constexpr std::size_t s_Vec4 = 4;

    std::set<float> handedness;

    for (const auto& primitive : document.gltf["meshes"][mesh]["primitives"])
    {
        if (!primitive["attributes"].contains("TANGENT"))
            continue;

        const auto tangents = ReadFloats(document, primitive["attributes"]["TANGENT"].get<int>(), s_Vec4);
        for (std::size_t i = s_Vec4 - 1; i < tangents.size(); i += s_Vec4)
            handedness.insert(tangents[i]);
    }

    return handedness;
}

//#2547: transmissive liquids take the built-in water normal map, once per asset, on their face texture coordinates,
//scaled by the options' strength, with the scroll velocities of its layers in their extras; the options turn it off,
//as does a zero transmission, and the cache key follows them.
static void TestWaterRipples()
{
    //The built-in map is a tangent space normal map: on average its normals point straight out of the surface.
    constexpr int         s_RGBChannels        = 3;
    constexpr double      s_ByteMax            = 255.0;
    constexpr double      s_MinAverageNormZ    = 0.9;
    constexpr float       s_Strength           = 0.5f;
    constexpr std::size_t s_RippleLayers       = 4;
    constexpr std::size_t s_VelocityComponents = 2;

    const auto file = MakeConverterTestBSP();

    ConversionRun run;
    const auto    document = ConvertAndParse(file, {}, run);
    const auto&   water    = FaceMaterial(document, ModelMesh(document, 0, "water"), TestBSPWaterFace);
    const auto    normals  = FindWaterNormalTextures(document);
    Require(normals.size() == 1 && NormalTexture(water) == normals.front(), "transmissive water reads the one built-in water normal map");

    const BSPConversionOptions defaults;
    Require(water["normalTexture"].value("texCoord", 0) == 0 && water["normalTexture"].value("scale", 1.0) == static_cast<double>(defaults.waterRippleStrength),
            "the normal map is on the face texture coordinates at the default strength");

    Require(RequireNormalMapTangents(document, ModelMesh(document, 0, "water")) > 0 && RequireNormalMapTangents(document, ModelMesh(document, 0, "surface")) == 0,
            "the rippling water has tangents, the other faces none");

    //A texture mapping mirrored along t turns the water's tangent space the other way round.
    constexpr float       s_MirroredAxis    = -1;
    constexpr std::size_t s_TexInfoTYOffset = 5 * sizeof(float);
    std::uint32_t         mirroredBits{};
    std::memcpy(&mirroredBits, &s_MirroredAxis, sizeof(mirroredBits));

    auto lumps = MakeConverterTestLumps();
    PatchUInt32(lumps[BSPTexInfoLump], static_cast<std::size_t>(TestBSPWaterSlot) * TestBSPTexInfoBytes + s_TexInfoTYOffset, mirroredBits);

    ConversionRun mirroredRun;
    const auto    mirrored       = ConvertAndParse(AssembleTestBSP(lumps), {}, mirroredRun);
    const auto    handedness     = TangentHandedness(document, ModelMesh(document, 0, "water"));
    const auto    mirroredHanded = TangentHandedness(mirrored, ModelMesh(mirrored, 0, "water"));
    const auto    IsOppositeOf   = [](float a, float b) {
        return a == -b;
    };
    Require(RequireNormalMapTangents(mirrored, ModelMesh(mirrored, 0, "water")) > 0 && handedness.size() == 1 && mirroredHanded.size() == 1 &&
                IsOppositeOf(*handedness.begin(), *mirroredHanded.begin()),
            "a mirrored texture mapping flips the tangent space's handedness");

    const auto& texture = document.gltf["textures"][normals.front()];
    const auto& sampler = document.gltf["samplers"][texture["sampler"].get<int>()];
    Require(sampler["wrapS"] == s_GLTFRepeat && sampler["wrapT"] == s_GLTFRepeat, "the water normal map repeats");

    std::size_t bytes{};
    const auto* pPNG = ViewBytes(document, document.gltf["images"][texture["source"].get<int>()]["bufferView"].get<int>(), bytes);

    const auto png = DecodeTestPNG(pPNG, bytes, s_RGBChannels);
    Require(!png.texels.empty(), "the water normal map decodes");

    const auto texelCount = png.texels.size() / s_RGBChannels;
    double     sumZ{};
    for (std::size_t i = 0; i < texelCount; ++i)
        sumZ += png.texels[i * s_RGBChannels + 2] / s_ByteMax * 2 - 1;
    Require(sumZ / texelCount > s_MinAverageNormZ, "the water normal map is a tangent space normal map");

    const auto& velocities = water["extras"]["goldsrc"]["waterRipple"]["scrollVelocities"];
    Require(velocities.size() == s_RippleLayers, "the extras give the scroll velocity of every layer");
    for (const auto& velocity : velocities)
    {
        Require(velocity.size() == s_VelocityComponents && std::isfinite(velocity[0].get<double>()) && std::isfinite(velocity[1].get<double>()) && (velocity[0] != 0 || velocity[1] != 0),
                "every layer scrolls");
    }

    //A water volume's material ripples too; its shell shares it.
    ConversionRun poolRun;
    const auto    pool         = ConvertAndParse(MakeBSPWithWorldPool(), {}, poolRun);
    const auto&   poolMaterial = pool.gltf["materials"][pool.Goldsrc()["models"][BSPWorldModel]["waterVolumes"].front()["material"].get<std::size_t>()];
    Require(NormalTexture(poolMaterial) != s_NoTexture && NormalTexture(poolMaterial) == FindWaterNormalTextures(pool).front() && poolMaterial["extras"]["goldsrc"].contains("waterRipple"),
            "a water volume's material ripples");
    Require(RequireNormalMapTangents(pool, ModelMesh(pool, BSPWorldModel, "water")) > 0, "the volume's surface and shell have tangents");

    BSPConversionOptions stronger;
    stronger.waterRippleStrength = s_Strength;
    ConversionRun strongerRun;
    const auto    strongerDocument = ConvertAndParse(file, stronger, strongerRun);
    const auto&   strongerWater    = FaceMaterial(strongerDocument, ModelMesh(strongerDocument, 0, "water"), TestBSPWaterFace);
    Require(strongerWater["normalTexture"].value("scale", 1.0) == static_cast<double>(s_Strength) && strongerRun.result.cacheKey != run.result.cacheKey,
            "the strength scales the normal map and changes the cache key");

    BSPConversionOptions still;
    still.bExportWaterRipples = false;
    ConversionRun stillRun;
    const auto    stillDocument = ConvertAndParse(file, still, stillRun);
    const auto&   stillWater    = FaceMaterial(stillDocument, ModelMesh(stillDocument, 0, "water"), TestBSPWaterFace);
    Require(NormalTexture(stillWater) == s_NoTexture && !stillWater["extras"]["goldsrc"].contains("waterRipple") && FindWaterNormalTextures(stillDocument).empty(),
            "without ripples, water has neither the normal map nor scroll velocities");
    Require(RequireNormalMapTangents(stillDocument, ModelMesh(stillDocument, 0, "water")) == 0, "without ripples, water has no tangents");
    Require(stillRun.result.statistics.textureCount + 1 == run.result.statistics.textureCount && stillRun.result.cacheKey != run.result.cacheKey,
            "the water normal map counts as a texture, and the ripples are in the cache key");

    BSPConversionOptions opaque;
    opaque.waterTransmissionFactor = 0;
    ConversionRun opaqueRun;
    const auto    opaqueDocument = ConvertAndParse(file, opaque, opaqueRun);
    const auto&   opaqueWater    = FaceMaterial(opaqueDocument, ModelMesh(opaqueDocument, 0, "water"), TestBSPWaterFace);
    Require(NormalTexture(opaqueWater) == s_NoTexture && !opaqueWater["extras"]["goldsrc"].contains("waterRipple") && FindWaterNormalTextures(opaqueDocument).empty(),
            "opaque water does not ripple");

    constexpr float s_InvalidStrengths[] = {0.0f, -0.0f, -1.0f, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()};
    for (const auto value : s_InvalidStrengths)
    {
        BSPConversionOptions options;
        options.waterRippleStrength = value;
        const auto invalid          = Convert(file, options);
        Require(ConversionError::InvalidRequest == invalid.result.error && !invalid.result.errorMessage.empty() && invalid.result.data.empty(), "water ripple strengths not above 0 or nonfinite are rejected");
    }
}

//#2547: a request's water normal map replaces the built-in one, as an RGB PNG of its texels in the texture hash and the
//cache key; one that does not decode, or a pointer and byte count that do not go together, is refused, even without
//ripples.
static void TestWaterNormalMapOverride()
{
    constexpr std::uint32_t s_MapSize     = 2;
    constexpr std::uint32_t s_RGBChannels = 3;
    //Four tangent space normals: up, and tilted towards +x, +y and -x.
    constexpr std::uint8_t s_Texels[] = {128, 128, 255, 200, 128, 230, 128, 200, 230, 56, 128, 230};

    std::vector<std::uint8_t> png;
    Require(EncodePNG(s_Texels, s_MapSize, s_MapSize, s_RGBChannels, png), "the test water normal map encodes");

    const auto         file = MakeConverterTestBSP();
    TestWaterNormalMap custom;
    custom.pFile = png.data();
    custom.bytes = static_cast<std::uint32_t>(png.size());

    ConversionRun builtInRun;
    ConvertAndParse(file, {}, builtInRun);

    ConversionRun customRun;
    const auto    document = ConvertAndParse(file, {}, customRun, BSPLayout::GoldSrc, nullptr, custom);
    const auto    normals  = FindWaterNormalTextures(document);
    Require(normals.size() == 1, "the request's map is the one water normal map");

    const auto& image = document.gltf["images"][document.gltf["textures"][normals.front()]["source"].get<int>()];

    std::size_t bytes{};
    const auto* pPNG = ViewBytes(document, image["bufferView"].get<int>(), bytes);

    const auto decoded = DecodeTestPNG(pPNG, bytes, s_RGBChannels);
    Require(decoded.width == static_cast<int>(s_MapSize) && decoded.height == static_cast<int>(s_MapSize) && decoded.storedChannels == static_cast<int>(s_RGBChannels) &&
                std::equal(std::begin(s_Texels), std::end(s_Texels), decoded.texels.begin()),
            "the asset holds the request's map as an RGB PNG of its texels");
    Require(customRun.result.textureHash != builtInRun.result.textureHash && customRun.result.cacheKey != builtInRun.result.cacheKey, "the request's map changes the texture hash and the cache key");

    //The size is checked before the bytes are read.
    constexpr std::uint8_t s_NotAnImage[] = {'n', 'o', 't', ' ', 'a', 'n', ' ', 'i', 'm', 'a', 'g', 'e'};
    TestWaterNormalMap     garbage;
    garbage.pFile = s_NotAnImage;
    garbage.bytes = sizeof(s_NotAnImage);
    TestWaterNormalMap withoutBytes;
    withoutBytes.pFile = png.data();
    TestWaterNormalMap withoutFile;
    withoutFile.bytes = custom.bytes;
    TestWaterNormalMap tooLong;
    tooLong.pFile = png.data();
    tooLong.bytes = MaxWaterNormalMapBytes + 1;

    BSPConversionOptions still;
    still.bExportWaterRipples = false;

    for (const auto& options : {BSPConversionOptions{}, still})
    {
        for (const auto& map : {garbage, withoutBytes, withoutFile, tooLong})
        {
            const auto run = Convert(file, options, BSPLayout::GoldSrc, nullptr, map);
            Require(ConversionError::InvalidRequest == run.result.error && !run.result.errorMessage.empty() && run.result.data.empty(), "a water normal map that is not valid is refused");
        }
    }
}

//The water volume generator runs on the map's water when the options export volumes, and reports each group of
//bodies that stays thin water and counts them; the output is the same whether it runs or not.
static void TestWaterVolumeStatistics()
{
    const auto file = MakeBSPWithWorldWater();

    const auto run = Convert(file, {});
    Require(run.result.bSuccess && run.result.statistics.waterBodyCount == 1, "the world's water above the floor is one body");
    Require(run.result.statistics.waterVolumeCount == 0 && run.result.statistics.waterVolumeBodyCount == 0 && run.result.statistics.degradedWaterGroupCount == 1, "water without a surface is no volume, its group thin water");
    Require(HasDiagnostic(run.result, DiagnosticCode::WaterVolumeDegraded), "the group that stays thin water is reported");

    BSPConversionOptions withoutVolumes;
    withoutVolumes.bExportWaterVolumes = false;
    const auto withoutRun              = Convert(file, withoutVolumes);
    Require(withoutRun.result.bSuccess && withoutRun.result.statistics.waterBodyCount == 0 && withoutRun.result.statistics.degradedWaterGroupCount == 0, "without volumes the generator does not run");
    Require(!HasDiagnostic(withoutRun.result, DiagnosticCode::WaterVolumeDegraded), "nor reports");
    Require(withoutRun.result.data == run.result.data, "the asset is the same either way");

    BSPConversionOptions opaque;
    opaque.waterTransmissionFactor = 0;
    const auto opaqueRun           = Convert(file, opaque);
    Require(opaqueRun.result.bSuccess && opaqueRun.result.statistics.waterBodyCount == 0 && !HasDiagnostic(opaqueRun.result, DiagnosticCode::WaterVolumeDegraded), "opaque water has no volumes to find");

    const auto dry = Convert(MakeConverterTestBSP(), {});
    Require(dry.result.bSuccess && dry.result.statistics.waterBodyCount == 0 && !HasDiagnostic(dry.result, DiagnosticCode::WaterVolumeDegraded), "a map without liquid leaves has no water bodies");
}

//The test BSP, or file made from it, whose water miptex is renamed to szLiquid, a name of the same length or shorter. No WAD holds it, so
//its texture is missing.
static std::vector<std::uint8_t> MakeBSPWithLiquid(const char* szLiquid, std::vector<std::uint8_t> file = MakeConverterTestBSP())
{
    static const std::uint8_t s_WaterName[] = {'!', 'w', 'a', 't', 'e', 'r', 0};

    const auto liquidBytes = std::strlen(szLiquid) + 1;
    Require(liquidBytes <= std::size(s_WaterName), "the liquid name fits in the water miptex name");

    const auto first = std::search(file.begin(), file.end(), std::begin(s_WaterName), std::end(s_WaterName));
    Require(first != file.end() && std::search(first + 1, file.end(), std::begin(s_WaterName), std::end(s_WaterName)) == file.end(), "the test BSP names one water miptex");
    std::fill(first, first + std::size(s_WaterName), std::uint8_t{});
    std::copy(szLiquid, szLiquid + liquidBytes, first);

    return file;
}

//Slime is a thin dielectric boundary with built-in values, whatever transmission water takes. A zero
//waterTransmissionFactor turns it off as it does water. Its texture is missing here, so it keeps the magenta placeholder
//and names no texture.
static void TestLiquidMaterials()
{
    struct LiquidCase
    {
        const char* szMiptex;
        const char* szLiquidType;
        double      ior;
        double      transmission;
    };

    constexpr double     s_SlimeTransmission        = 0.25;
    constexpr float      s_PartialWaterTransmission = 0.5f;
    constexpr double     s_SlimeIOR                 = 1.333;
    constexpr LiquidCase s_Liquids[]                = {{"!slime", "slime", s_SlimeIOR, s_SlimeTransmission}};

    //The converter's magenta for a missing texture.
    const std::vector<double> placeholder{1, 0, 1, 1};

    for (const auto& liquid : s_Liquids)
    {
        const auto file = MakeBSPWithLiquid(liquid.szMiptex);

        BSPConversionOptions partialWater;
        partialWater.waterTransmissionFactor = s_PartialWaterTransmission;

        for (const auto& options : {BSPConversionOptions{}, partialWater})
        {
            ConversionRun transmissiveRun;
            const auto    transmissive = ConvertAndParse(file, options, transmissiveRun);
            const auto&   material     = FaceMaterial(transmissive, ModelMesh(transmissive, 0, "water"), TestBSPWaterFace);
            const auto&   goldsrc      = material["extras"]["goldsrc"];
            Require(goldsrc.value("liquidType", std::string{}) == liquid.szLiquidType && goldsrc.value("missingTexture", false) && !goldsrc.contains("liquidTexture"), "the renamed liquid is typed by its name and has no texture");
            Require(std::fabs(ExtensionProperty(material, "KHR_materials_transmission", "transmissionFactor") - liquid.transmission) < s_UnitTolerance &&
                        std::fabs(ExtensionProperty(material, "KHR_materials_ior", "ior") - liquid.ior) < s_UnitTolerance,
                    "slime takes its built-in transmission and IOR, whatever transmission water takes");
            Require(material["pbrMetallicRoughness"].value("baseColorFactor", std::vector<double>{}) == placeholder, "a transmissive liquid without texture keeps the placeholder");
        }

        BSPConversionOptions opaqueOptions;
        opaqueOptions.waterTransmissionFactor = 0;
        ConversionRun opaqueRun;
        const auto    opaque         = ConvertAndParse(file, opaqueOptions, opaqueRun);
        const auto&   opaqueMaterial = FaceMaterial(opaque, ModelMesh(opaque, 0, "water"), TestBSPWaterFace);
        Require(!opaqueMaterial.contains("extensions") || opaqueMaterial["extensions"].empty(), "a zero water transmission factor keeps slime opaque");
    }

    //Blood is slime by its name in a volume of water as well, which keeps its contents.
    ConversionRun bloodRun;
    const auto    blood         = ConvertAndParse(MakeBSPWithLiquid("!BLOOD", MakeBSPWithWorldPool()), {}, bloodRun);
    const auto&   bloodVolume   = blood.Goldsrc()["models"][BSPWorldModel]["waterVolumes"].front();
    const auto&   bloodMaterial = blood.gltf["materials"][bloodVolume["material"].get<std::size_t>()];
    Require(bloodVolume["contents"] == BSPContentsWater && bloodVolume["liquidType"] == "slime", "a volume of blood keeps its contents and looks like slime");
    Require(bloodMaterial["extras"]["goldsrc"]["liquidType"] == "slime", "blood's volume material names its liquid");
}

//The strength lava emits its texture with at the default baseline exposure.
constexpr double s_LavaEmission = 1.25;

//Requires material to be opaque, rough lava that emits its texture with strength, or nothing when it is 0.
static void RequireLavaSurface(const json& material, double strength)
{
    const auto& goldsrc = material["extras"]["goldsrc"];
    const auto& pbr     = material["pbrMetallicRoughness"];
    Require(goldsrc.value("liquidType", std::string{}) == "lava", "the extras name lava");
    Require(!goldsrc.contains("liquidTexture") && !goldsrc.contains("waterRipple") && !material.contains("normalTexture"), "lava has no ripples, and its texture is its base color, not only named in the extras");

    for (const auto* szExtension : {"KHR_materials_transmission", "KHR_materials_ior", s_VolumeExtension})
        Require(!material["extensions"].contains(szExtension), "lava is opaque");

    Require(ExtensionProperty(material, "KHR_materials_specular", "specularFactor") == 0 && pbr.value("roughnessFactor", 1.0) == 1, "lava is diffuse");
    Require(BaseColorTexture(material) != s_NoTexture, "lava shows its texture");
    Require(material.value("doubleSided", false), "lava is seen from both sides");

    if (strength > 0)
    {
        Require(material["emissiveTexture"]["index"] == BaseColorTexture(material) && material["emissiveFactor"] == json({1, 1, 1}), "lava emits its texture, untinted");
        Require(ExtensionProperty(material, "KHR_materials_emissive_strength", "emissiveStrength") == strength, "lava emits with the strength of the baseline exposure");
    }
    else
    {
        Require(!material.contains("emissiveTexture"), "a zero emissive scale turns the emission of lava off");
    }
}

//Lava is opaque and glows, whatever transmission water takes, as bright on screen at any baseline exposure. It is no area
//light, and its pools are no volumes, whether their contents or their texture is lava.
static void TestLavaMaterials()
{
    constexpr float  s_BaselineEV = -13.0f;
    constexpr double s_FaceOffset = 1.0 / 32;

    const auto file = MakeBSPWithFloorTexture("!lava");

    BSPConversionOptions exposed;
    exposed.baselineExposureEV = s_BaselineEV;

    BSPConversionOptions opaqueWater;
    opaqueWater.waterTransmissionFactor = 0;

    BSPConversionOptions dark;
    dark.emissiveScale = 0;

    const std::pair<BSPConversionOptions, double> s_Cases[] = {
        {{}, s_LavaEmission},
        {exposed, s_LavaEmission * std::exp2(-s_BaselineEV)},
        {opaqueWater, s_LavaEmission},
        {dark, 0},
    };

    for (const auto& [options, strength] : s_Cases)
    {
        ConversionRun run;
        const auto    document = ConvertAndParse(file, options, run);
        RequireLavaSurface(FaceMaterial(document, ModelMesh(document, BSPWorldModel, "water"), TestBSPFloorFace), strength);
        Require(AreaSidecar(run.result)["lights"].empty(), "lava is no area light");
    }

    //The name may hold "lava" anywhere, in any case.
    for (const auto* szName : {"!PRXLAVA", "!mod_lava", "!plava"})
    {
        ConversionRun run;
        const auto    document = ConvertAndParse(MakeBSPWithFloorTexture(szName), {}, run);
        RequireLavaSurface(FaceMaterial(document, ModelMesh(document, BSPWorldModel, "water"), TestBSPFloorFace), s_LavaEmission);
    }

    //A pool of water under !lava is lava, and one of lava under !water looks like water; neither is a volume.
    const std::pair<std::vector<std::uint8_t>, const char*> s_Pools[] = {
        {MakeBSPWithLiquid("!lava", MakeBSPWithWorldPool()), "lava"},
        {MakeBSPWithWorldPool(BSPContentsLava), "water"},
    };

    for (const auto& [pool, szLiquid] : s_Pools)
    {
        const bool bLava = std::strcmp(szLiquid, "lava") == 0;

        ConversionRun run;
        const auto    document   = ConvertAndParse(pool, {}, run);
        const auto&   statistics = run.result.statistics;
        const auto&   material   = FaceMaterial(document, ModelMesh(document, BSPWorldModel, "water"), TestBSPWaterFace);
        Require(!document.Goldsrc()["models"][BSPWorldModel].contains("waterVolumes"), "a pool of lava, by contents or by texture, is no volume");
        Require(statistics.waterBodyCount == 1 && statistics.waterVolumeCount == 0 && statistics.degradedWaterGroupCount == 0, "lava is not degraded water");
        Require(material["extras"]["goldsrc"]["liquidType"] == szLiquid, "the texture's name tells what the pool looks like");

        //The pool's surface is at z = 0 and faces up.
        const auto& primitive = document.gltf["meshes"][ModelMesh(document, BSPWorldModel, "water")]["primitives"].front();

        for (const auto& vertex : MapPrimitiveTexcoords(document, primitive))
            Require(std::fabs(std::get<s_Z>(vertex.first) - (bLava ? s_FaceOffset : 0)) < s_UnitTolerance, "the faces of lava alone stand off their plane, along their normal");

        Require(primitive["attributes"].contains("TANGENT") != bLava, "lava has no ripples to need tangents");
    }
}

//The faces of lava stand off their plane along their own normal, so that a face and its mirror, which the compile tools
//make of most liquid faces, move apart.
static void TestMirroredLavaFaces()
{
    constexpr double      s_FaceOffset     = 1.0 / 32;
    constexpr std::size_t s_FaceSideOffset = sizeof(std::uint16_t); //after the plane

    for (const bool bMirrored : {false, true})
    {
        auto lumps = MakeConverterTestLumps();
        PatchUInt16(lumps[BSPFaceLump], TestBSPWaterFace * TestBSPFaceBytes + s_FaceSideOffset, bMirrored ? 1 : 0);

        ConversionRun run;
        const auto    document  = ConvertAndParse(MakeBSPWithLiquid("!lava", AssembleTestBSP(lumps)), {}, run);
        const auto&   primitive = document.gltf["meshes"][ModelMesh(document, BSPWorldModel, "water")]["primitives"].front();

        for (const auto& vertex : MapPrimitiveTexcoords(document, primitive))
            Require(std::fabs(std::get<s_Z>(vertex.first) - (bMirrored ? -s_FaceOffset : s_FaceOffset)) < s_UnitTolerance, "a face of lava and its mirror move to opposite sides");
    }
}

using TestColor = std::array<std::uint8_t, RGBChannels>;

//The average colors of liquids maps put on lava contents, rounded: of !tloz_5, !dmclva and !hotmetal, which are lava
//or molten metal, and of !BLOOD2, !watersilo2, !fluid2b, !toxicgrn and !PRXWATER1A, which are not.
constexpr TestColor s_RedLavaColor{149, 28, 11};
constexpr TestColor s_LavaColor{177, 63, 1};
constexpr TestColor s_MoltenMetalColor{254, 182, 25};
constexpr TestColor s_BloodColor{120, 0, 0};
constexpr TestColor s_DarkRedColor{68, 17, 14};
constexpr TestColor s_BrownColor{84, 42, 0};
constexpr TestColor s_ToxicColor{73, 130, 47};
constexpr TestColor s_BlueColor{30, 41, 78};

//Lava is a bright, saturated orange.
static void TestLavaColors()
{
    static constexpr double s_ChannelMax = 255.0;
    constexpr TestColor     s_PaleColor{199, 180, 112};
    constexpr TestColor     s_BlackColor{0, 0, 0};

    const auto IsLava = [](const TestColor& color) {
        return IsLavaColor({color[0] / s_ChannelMax, color[1] / s_ChannelMax, color[2] / s_ChannelMax});
    };

    for (const auto& color : {s_RedLavaColor, s_LavaColor, s_MoltenMetalColor})
        Require(IsLava(color), "lava and molten metal have the color of lava");

    for (const auto& color : {s_BloodColor, s_DarkRedColor, s_BrownColor, s_ToxicColor, s_BlueColor, s_PaleColor, s_BlackColor})
        Require(!IsLava(color), "blood, murky, toxic and clear liquids do not have the color of lava");
}

//Gives every texel of the floor's embedded miptex color, and the miptex the name of a liquid.
static void PaintFloorLiquid(BSPTestLumps& lumps, const char* szName, const TestColor& color)
{
    RenameMiptex(lumps, TestBSPFloorSlot, szName);

    std::size_t texels = 0;

    for (std::size_t mip = 0; mip < ConverterTestMiptexMips; ++mip)
        texels += static_cast<std::size_t>(TestBSPFloorWidth >> mip) * (TestBSPFloorHeight >> mip);

    auto&      lump    = lumps[BSPTextureLump];
    const auto palette = GetMiptexRecord(lump, TestBSPFloorSlot) + TestBSPMiptexBytes + texels + sizeof(std::uint16_t);

    for (std::size_t i = 0; i < ConverterTestPaletteColors; ++i)
        std::copy(color.begin(), color.end(), lump.begin() + static_cast<std::ptrdiff_t>(palette + i * color.size()));
}

//The color of a texture averages its texels as they are stored, alpha left out: in linear color, half black and half
//orange would be brighter.
static void TestAverageColor()
{
    constexpr double                s_ChannelMax = 255.0;
    const std::vector<std::uint8_t> texels{200, 80, 0, 255, 0, 0, 0, 0};
    const std::array<double, 3>     expected{100 / s_ChannelMax, 40 / s_ChannelMax, 0};
    const auto                      average = AverageColor(texels);

    for (std::size_t channel = 0; channel < expected.size(); ++channel)
        Require(std::fabs(average[channel] - expected[channel]) < s_UnitTolerance, "the average color is that of the stored texels");

    Require(AverageColor({}) == std::array<double, 3>{}, "no texels average to black");
}

//A liquid whose name does not tell it is lava when both its contents and its texture's color say so, and slime by its
//contents alone; in the world, the contents are those of the leaves beside its faces, whichever way they face. Blood
//and nukage are as murky as slime by their names, whatever their contents.
static void TestWorldLiquidsByContents()
{
    struct PoolCase
    {
        const char*  szName;
        TestColor    color;
        std::int32_t contents;
        const char*  szLiquidType;
    };

    const PoolCase s_Cases[] = {
        {"!magma", s_LavaColor, BSPContentsLava, "lava"},
        {"!magma", s_LavaColor, BSPContentsWater, "water"},
        {"!magma", s_BloodColor, BSPContentsLava, "water"},
        {"!magma", s_BlueColor, BSPContentsLava, "water"},
        {"!magma", s_BlueColor, BSPContentsSlime, "slime"},
        {"!magma", s_LavaColor, BSPContentsSlime, "slime"},
        {"!BLOOD2", s_BloodColor, BSPContentsWater, "slime"},
        {"!NUKAGE", s_ToxicColor, BSPContentsWater, "slime"},
        {"!5_blood01", s_LavaColor, BSPContentsLava, "slime"},
        {"!slime", s_LavaColor, BSPContentsLava, "slime"},
        {"!lava", s_BlueColor, BSPContentsWater, "lava"},
    };

    for (const auto& test : s_Cases)
    {
        auto lumps = MakeConverterTestLumps();
        PaintFloorLiquid(lumps, test.szName, test.color);

        ConversionRun run;
        const auto    document = ConvertAndParse(MakeBSPWithWorldPool(test.contents, std::move(lumps)), {}, run);
        const auto&   material = FaceMaterial(document, ModelMesh(document, BSPWorldModel, "water"), TestBSPFloorFace);
        Require(material["extras"]["goldsrc"]["liquidType"] == test.szLiquidType, "a liquid is lava by its name, or by both its contents and its color, and slime by either its name or its contents");

        if (std::strcmp(test.szLiquidType, "lava") == 0)
            RequireLavaSurface(material, s_LavaEmission);
        else if (std::strcmp(test.szLiquidType, "slime") == 0)
            RequireSlimeSurface(material);

        Require(std::count(run.requested.begin(), run.requested.end(), test.szName) == 1, "reading a liquid's color does not request its image a second time");
    }
}

//A face between lava and slime is lava where its texture has the color of lava, and slime otherwise.
static void TestLiquidBetweenLavaAndSlime()
{
    constexpr std::size_t s_AboveFloorLeaf = 1;

    const std::pair<TestColor, const char*> s_Cases[] = {{s_LavaColor, "lava"}, {s_BlueColor, "slime"}};

    for (const auto& [color, szLiquidType] : s_Cases)
    {
        for (const bool bLavaAbove : {false, true})
        {
            auto lumps = MakeConverterTestLumps();
            PaintFloorLiquid(lumps, "!magma", color);

            const std::int32_t above = bLavaAbove ? BSPContentsLava : BSPContentsSlime;
            std::memcpy(lumps[BSPLeafLump].data() + s_AboveFloorLeaf * BSPLeafBytes, &above, sizeof(above));

            ConversionRun run;
            const auto    document = ConvertAndParse(MakeBSPWithWorldPool(bLavaAbove ? BSPContentsSlime : BSPContentsLava, std::move(lumps)), {}, run);
            const auto&   material = FaceMaterial(document, ModelMesh(document, BSPWorldModel, "water"), TestBSPFloorFace);
            Require(material["extras"]["goldsrc"]["liquidType"] == szLiquidType, "either side of a face makes it lava by its color, and slime without it");
        }
    }
}

//The materials of a volume's surface are one when only the slime beside their faces tells them apart; those of lava and
//of other textures stay apart.
static void TestMergeContentsSlimeMaterials()
{
    BSPMaterialKey named;
    named.kind   = BSPGeometryKind::Water;
    named.miptex = TestBSPFloorSlot;

    auto slime           = named;
    slime.contentsLiquid = BSPContentsLiquid::Slime;
    auto lava            = named;
    lava.contentsLiquid  = BSPContentsLiquid::Lava;
    auto otherTexture    = slime;
    otherTexture.miptex  = TestBSPFloor2Slot;

    CBSPMaterialRegistry registry;
    const auto           slimeMaterial = registry.Register(slime);
    const auto           namedMaterial = registry.Register(named);
    const auto           lavaMaterial  = registry.Register(lava);
    const auto           otherMaterial = registry.Register(otherTexture);

    std::vector<BSPWaterVolumeSource> sources(2);
    sources[0].materials = {slimeMaterial, namedMaterial, lavaMaterial};
    sources[1].materials = {otherMaterial, namedMaterial};
    MergeContentsSlimeMaterials(registry, sources);

    Require(sources[0].materials == std::vector<std::uint32_t>{slimeMaterial, slimeMaterial, lavaMaterial}, "slime by contents does not tell materials apart, lava does");
    Require(sources[1].materials == std::vector<std::uint32_t>{otherMaterial, slimeMaterial}, "the sources share their materials");
}

//Both faces of a mirrored pair over lava are lava, which lies behind one and before the other, and stand off their plane
//along their own normal.
static void TestMirroredLavaByColor()
{
    constexpr double      s_FaceOffset     = 1.0 / 32;
    constexpr std::size_t s_FaceSideOffset = sizeof(std::uint16_t); //after the plane

    for (const bool bMirrored : {false, true})
    {
        auto lumps = MakeConverterTestLumps();
        PaintFloorLiquid(lumps, "!magma", s_LavaColor);
        PatchUInt16(lumps[BSPFaceLump], TestBSPFloorFace * TestBSPFaceBytes + s_FaceSideOffset, bMirrored ? 1 : 0);

        ConversionRun run;
        const auto    document = ConvertAndParse(MakeBSPWithWorldPool(BSPContentsLava, std::move(lumps)), {}, run);
        const auto    mesh     = ModelMesh(document, BSPWorldModel, "water");
        RequireLavaSurface(FaceMaterial(document, mesh, TestBSPFloorFace), s_LavaEmission);

        const auto primitive = MeshFaces(document, mesh).find(TestBSPFloorFace)->second.primitive;
        const auto vertices  = MapPrimitiveTexcoords(document, document.gltf["meshes"][mesh]["primitives"][primitive]);

        for (const auto& vertex : vertices)
            Require(std::fabs(std::get<s_Z>(vertex.first) - (bMirrored ? -s_FaceOffset : s_FaceOffset)) < s_UnitTolerance, "the faces of a mirrored pair of lava move to opposite sides");
    }
}

//A brush model is lava when its entities' skins and its texture's color both say so, and slime when their skins do; neither
//when one entity has another liquid's skin. Other faces with the same texture keep a material of their own.
static void TestBrushLiquidsByContents()
{
    struct BrushCase
    {
        std::vector<const char*> skins;
        TestColor                color;
        const char*              szLiquidType;
    };

    const BrushCase s_Cases[] = {
        {{"-5"}, s_LavaColor, "lava"},
        {{"-5", "-5"}, s_MoltenMetalColor, "lava"},
        {{"-5"}, s_DarkRedColor, "water"},
        {{"-3"}, s_LavaColor, "water"},
        {{"-5", "-3"}, s_LavaColor, "water"},
        {{"-4"}, s_ToxicColor, "slime"},
        {{"-4", "-4"}, s_LavaColor, "slime"},
        {{"-4", "-3"}, s_ToxicColor, "water"},
        {{"-4", "-5"}, s_LavaColor, "water"},
    };

    for (const auto& test : s_Cases)
    {
        std::string entities = "{\n\"classname\" \"worldspawn\"\n}\n";

        for (const auto* szSkin : test.skins)
            entities += std::string("{\n\"classname\" \"func_water\"\n\"model\" \"*2\"\n\"skin\" \"") + szSkin + "\"\n}\n";

        auto lumps = MakeConverterTestLumps(entities.c_str());
        PaintFloorLiquid(lumps, "!magma", test.color);

        constexpr std::uint32_t s_BrushLavaModel = 2;

        ConversionRun run;
        const auto    document = ConvertAndParse(AssembleTestBSP(lumps), {}, run);
        const auto&   brush    = FaceMaterial(document, ModelMesh(document, s_BrushLavaModel, "water"), TestBSPFloorFace);
        const auto&   world    = FaceMaterial(document, ModelMesh(document, BSPWorldModel, "water"), TestBSPFloorFace);

        Require(brush["extras"]["goldsrc"]["liquidType"] == test.szLiquidType, "the skins of its entities make a brush model slime, and with its color lava");
        Require(world["extras"]["goldsrc"]["liquidType"] == "water", "the same texture off these contents stays water");

        if (std::strcmp(test.szLiquidType, "lava") == 0)
            RequireLavaSurface(brush, s_LavaEmission);
        else if (std::strcmp(test.szLiquidType, "slime") == 0)
            RequireSlimeSurface(brush);
    }
}

//Glass tests (docs/BSPConversion.md, "Glass"). The test map with entities after its worldspawn.
static std::vector<std::uint8_t> MakeBSPWithGlassEntities(const std::string& entities)
{
    const auto text = "{\n\"classname\" \"worldspawn\"\n}\n" + entities;
    return AssembleTestBSP(MakeConverterTestLumps(text.c_str()));
}

//A func_breakable showing the shared model, with fields.
static std::string MakeGlassEntity(const std::string& fields)
{
    return "{\n\"classname\" \"func_breakable\"\n\"model\" \"*1\"\n" + fields + "}\n";
}

//The mesh of the glass of a glass model: the one of its glass alone when it has other surfaces too.
static int GlassMesh(const Document& document, std::uint32_t model)
{
    const auto mesh = ModelMesh(document, model, "glass");
    return mesh >= 0 ? mesh : ModelMesh(document, model, "surface");
}

static const json& Floor2Material(const Document& document, std::uint32_t model)
{
    return FaceMaterial(document, GlassMesh(document, model), TestBSPFloor2Face);
}

static bool IsGlassMaterial(const json& material)
{
    return material["extras"]["goldsrc"].value("glass", false);
}

//Glass texture lists of the glass tests.
constexpr char s_Floor2GlassList[]      = R"({"textures": ["FLOOR2"]})";
constexpr char s_LowerFloor2GlassList[] = R"({"textures": ["floor2", "floor2"], "note": "duplicates and other keys"})";
constexpr char s_WallGlassList[]        = R"({"textures": ["wall"]})";
constexpr char s_GrateGlassList[]       = R"({"textures": ["{grate", "floor2"]})";

constexpr char s_LampGlassList[] = R"({"textures": ["+0BUTTONLITE"]})";

//Two lists whose names, joined line by line, read the same: one name holding a line break, and its two halves.
constexpr char s_JoinedNameGlassList[] = R"({"textures": ["ab\ncd"]})";
constexpr char s_SplitNameGlassList[]  = R"({"textures": ["ab", "cd"]})";

//The fields of a func_breakable drawing its model kRenderTransAdd at s_GlassTestAmount.
constexpr char          s_TransAddGlassFields[] = "\"rendermode\" \"5\"\n\"renderamt\" \"64\"\n";
constexpr std::uint32_t s_GlassTestAmount       = 64;

//The {grate face of the shared model, the first of its faces.
constexpr std::uint32_t s_SharedModelGrateFace = TestBSPSubmodelFirstFace;

//Glass emits no light, and neither do the frames of its texture, although they are texture lights.
static void TestGlassLamp()
{
    const auto entities = "{\n\"classname\" \"worldspawn\"\n}\n" + MakeGlassEntity(s_TransAddGlassFields);
    const auto file     = MakeBSPWithTextures({{TestBSPFloor2Slot, "+0BUTTONLITE"}, {TestBSPGrateSlot, "+ABUTTONLITE"}}, MakeConverterTestLumps(entities.c_str()));

    ConversionRun run;
    const auto    document  = ConvertAndParse(file, {}, run, BSPLayout::GoldSrc, s_LampGlassList);
    const auto&   glass     = Floor2Material(document, ConverterTestSharedModel);
    const auto&   animation = glass["extras"]["goldsrc"]["animation"];
    const auto    dark      = json::parse("[[0.0,0.0,0.0]]");

    Require(IsGlassMaterial(glass), "a listed lamp texture is glass");
    Require(!glass.contains("emissiveTexture"), "a lamp texture on glass emits nothing");
    Require(animation["frameEmissions"] == dark && animation["alternateFrameEmissions"] == dark, "the frames of glass emit nothing");
}

//The material of a listed texture of a translucent brush model is smooth thin glass, tinted toward its texture, that
//shadows no light; the world and the unlisted textures of the model keep their materials, and so does a masked texture,
//whose holes glass would lose.
static void TestGlassMaterial()
{
    constexpr double      s_ChannelMax        = 255;
    constexpr double      s_GlassIOR          = 1.5;
    constexpr double      s_GlassTransmission = 1;
    constexpr double      s_FacesCrossed      = 2;
    constexpr std::size_t s_BaseColorAlpha    = 3;

    const auto translucent = MakeBSPWithGlassEntities(MakeGlassEntity(s_TransAddGlassFields));

    ConversionRun run;
    const auto    document = ConvertAndParse(translucent, {}, run, BSPLayout::GoldSrc, s_Floor2GlassList);
    const auto&   glass    = Floor2Material(document, ConverterTestSharedModel);
    const auto&   goldsrc  = glass["extras"]["goldsrc"];

    Require(glass["name"] == "floor2_glass" && IsGlassMaterial(glass) && goldsrc["glassAmount"] == s_GlassTestAmount && goldsrc["occludesLights"] == false,
            "a listed texture of a translucent brush model is glass that shadows no light");
    Require(std::fabs(ExtensionProperty(glass, "KHR_materials_transmission", "transmissionFactor") - s_GlassTransmission) < s_UnitTolerance &&
                std::fabs(ExtensionProperty(glass, "KHR_materials_ior", "ior") - s_GlassIOR) < s_UnitTolerance && glass["pbrMetallicRoughness"]["roughnessFactor"] == 0,
            "glass is smooth thin glass");

    //Light crossing the brush, through two faces, takes white blended toward the texture by renderamt / 255.
    const double blend    = s_GlassTestAmount / s_ChannelMax;
    const double expected = std::pow(1 - blend + blend * SRGBToLinear(s_ResolvedTexel / s_ChannelMax), 1 / s_FacesCrossed);
    const auto   factor   = glass["pbrMetallicRoughness"]["baseColorFactor"].get<std::vector<double>>();
    Require(BaseColorTexture(glass) == s_NoTexture && goldsrc.value("glassTexture", s_NoTexture) >= 0 && factor[s_BaseColorAlpha] == 1, "glass names its texture instead of showing it");

    for (std::size_t channel = 0; channel < s_BaseColorAlpha; ++channel)
        Require(std::fabs(factor[channel] - expected) < s_UnitTolerance, "the glass tint blends white toward the texture by the entity's amount");

    const auto& world = Floor2Material(document, 0);
    Require(!IsGlassMaterial(world) && BaseColorTexture(world) >= 0 && !world["extras"]["goldsrc"].contains("occludesLights"), "the world keeps the material of the same texture");

    const auto& trigger = FaceMaterial(document, ModelMesh(document, ConverterTestSharedModel, "surface"), TestBSPTriggerFace);
    Require(!IsGlassMaterial(trigger), "an unlisted texture of the glass model is no glass");

    const auto used = document.gltf["extensionsUsed"];
    Require(std::find(used.begin(), used.end(), "KHR_materials_transmission") != used.end() && std::find(used.begin(), used.end(), "KHR_materials_ior") != used.end(), "glass declares its extensions");

    ConversionRun maskedRun;
    const auto    maskedDocument = ConvertAndParse(translucent, {}, maskedRun, BSPLayout::GoldSrc, s_GrateGlassList);
    const auto&   grate          = FaceMaterial(maskedDocument, ModelMesh(maskedDocument, ConverterTestSharedModel, "surface"), s_SharedModelGrateFace);
    Require(!IsGlassMaterial(grate) && grate["alphaMode"] == "MASK", "a listed masked texture keeps its alpha tested material");
    Require(IsGlassMaterial(Floor2Material(maskedDocument, ConverterTestSharedModel)), "the other listed texture of the same model is glass");
}

//The glass of a model with other surfaces has a mesh of its own, which every entity showing the model has a node of; the
//model keeps its faces. Without glass there is no such mesh.
static void TestMixedGlassMesh()
{
    const auto entity = MakeGlassEntity(s_TransAddGlassFields);
    const auto file   = MakeBSPWithGlassEntities(entity + entity);

    //The records of the faces of meshes by face, but for where their indices start in their primitive.
    const auto FaceRecords = [](const Document& document, std::initializer_list<int> meshes) {
        constexpr std::size_t         s_FirstIndexColumn = 1;
        std::map<std::uint32_t, json> records;

        for (const auto mesh : meshes)
        {
            for (auto [face, location] : MeshFaces(document, mesh))
            {
                location.record.erase(s_FirstIndexColumn);
                Require(records.emplace(face, location.record).second, "a face is in one mesh");
            }
        }

        return records;
    };

    ConversionRun run;
    const auto    document = ConvertAndParse(file, {}, run, BSPLayout::GoldSrc, s_Floor2GlassList);
    const auto    surface  = ModelMesh(document, ConverterTestSharedModel, "surface");
    const auto    glass    = ModelMesh(document, ConverterTestSharedModel, "glass");
    Require(surface >= 0 && glass >= 0 && document.gltf["meshes"][glass]["name"] == "Model_1_Glass", "the glass of a mixed model has a mesh of its own");

    for (const auto mesh : {surface, glass})
    {
        for (const auto& primitive : document.gltf["meshes"][mesh]["primitives"])
        {
            const auto& material = document.gltf["materials"][primitive["material"].get<std::size_t>()];
            Require(IsGlassMaterial(material) == (mesh == glass), "glass and other surfaces share no mesh");
            Require(primitive["extras"]["goldsrc"]["geometryKind"] == (mesh == glass ? "glass" : "surface"), "a primitive names the kind of its mesh");
            Require(material["extras"]["goldsrc"]["surfaceType"] == "regular", "glass stays a regular surface to its material");
        }
    }

    BSPConversionOptions opaqueOptions;
    opaqueOptions.bExportGlass = false;
    ConversionRun opaqueRun;
    const auto    opaque = ConvertAndParse(file, opaqueOptions, opaqueRun, BSPLayout::GoldSrc, s_Floor2GlassList);
    Require(ModelMesh(opaque, ConverterTestSharedModel, "glass") == -1, "a model without glass has no glass mesh");
    Require(FaceRecords(opaque, {ModelMesh(opaque, ConverterTestSharedModel, "surface")}) == FaceRecords(document, {surface, glass}), "the two meshes have the faces of the model");

    for (const std::uint32_t index : {1u, 2u})
    {
        const auto&   entityNode = document.gltf["nodes"][FindEntityNode(document, index)];
        std::set<int> shown;

        for (const auto& child : entityNode["children"])
        {
            const auto& node       = document.gltf["nodes"][child.get<std::size_t>()];
            const bool  bTransform = node.contains("matrix") || node.contains("translation") || node.contains("rotation") || node.contains("scale");
            Require(!bTransform, "the mesh nodes stand where their entity does");
            shown.insert(node["mesh"].get<int>());
        }

        Require(shown == std::set<int>{surface, glass}, "every entity showing the model shows both its meshes");
    }
}

//The closed box of glass of the volume test (AddGlassBox): [0, s_GlassBoxSide]^2 in x and y, and s_GlassBoxThickness high
//over the floor.
constexpr float         s_GlassBoxSide      = static_cast<float>(TestBSPQuadSize);
constexpr float         s_GlassBoxBottom    = 16.0f;
constexpr float         s_GlassBoxThickness = 4.0f;
constexpr std::uint32_t s_GlassBoxFaces     = 6;

//Appends the faces of the glass box to the test lumps, with the texture of the floor2 face, and gives them to the unused
//model.
static void AddGlassBox(BSPTestLumps& lumps)
{
    constexpr std::uint32_t s_BoxVertices          = 8;
    constexpr std::uint32_t s_SquareCorners        = 4;
    constexpr std::uint32_t s_FaceFirstEdgeOffset  = TestBSPFaceSideOffset + sizeof(std::int16_t);
    constexpr std::uint32_t s_FaceLightOffset      = TestBSPFaceBytes - sizeof(std::int32_t);
    constexpr std::uint32_t s_ModelFirstFaceOffset = GoldSrcRender::BSPModelBytes - 2 * sizeof(std::int32_t);
    constexpr std::uint32_t s_NoLight              = 0xffffffffu;
    constexpr float         s_Top                  = s_GlassBoxBottom + s_GlassBoxThickness;

    //The corners by the bits x, y and z of their numbers, and of each side its normal, the distance and type of its plane
    //and its corners, clockwise seen from outside as the compile tools write them. Every plane faces out.
    struct BoxSide
    {
        Vector3                                    normal;
        float                                      distance;
        std::int32_t                               type;
        std::array<std::uint32_t, s_SquareCorners> corners;
    };

    constexpr std::int32_t s_AxialX = 0;
    constexpr std::int32_t s_AxialY = 1;
    constexpr std::int32_t s_AxialZ = 2;

    const BoxSide sides[s_GlassBoxFaces] = {
        {{-1, 0, 0}, 0, s_AxialX, {0, 2, 6, 4}},
        {{1, 0, 0}, s_GlassBoxSide, s_AxialX, {1, 5, 7, 3}},
        {{0, -1, 0}, 0, s_AxialY, {0, 4, 5, 1}},
        {{0, 1, 0}, s_GlassBoxSide, s_AxialY, {2, 3, 7, 6}},
        {{0, 0, -1}, -s_GlassBoxBottom, s_AxialZ, {0, 1, 3, 2}},
        {{0, 0, 1}, s_Top, s_AxialZ, {4, 6, 7, 5}},
    };

    const auto firstVertex = static_cast<std::uint32_t>(lumps[BSPVertexLump].size() / BSPVertexBytes);
    auto       edge        = static_cast<std::int32_t>(lumps[BSPEdgeLump].size() / BSPEdgeBytes);
    auto       surfEdge    = static_cast<std::uint32_t>(lumps[BSPSurfEdgeLump].size() / BSPSurfEdgeBytes);
    auto       plane       = static_cast<std::uint32_t>(lumps[BSPPlaneLump].size() / BSPPlaneBytes);
    const auto firstFace   = static_cast<std::uint32_t>(lumps[BSPFaceLump].size() / TestBSPFaceBytes);

    CBSPWriter vertices;

    for (std::uint32_t corner = 0; corner < s_BoxVertices; ++corner)
        vertices.Vector(corner & 1 ? s_GlassBoxSide : 0, corner & 2 ? s_GlassBoxSide : 0, corner & 4 ? s_Top : s_GlassBoxBottom);

    CBSPWriter planes, edges, surfEdges;

    for (const auto& side : sides)
    {
        planes.Vector(side.normal);
        planes.Float(side.distance);
        planes.Int32(side.type);

        const auto                floor2 = lumps[BSPFaceLump].begin() + TestBSPFloor2Face * TestBSPFaceBytes;
        std::vector<std::uint8_t> face(floor2, floor2 + TestBSPFaceBytes);
        PatchUInt16(face, 0, static_cast<std::uint16_t>(plane));
        PatchUInt16(face, TestBSPFaceSideOffset, 0);
        PatchUInt32(face, s_FaceFirstEdgeOffset, surfEdge);
        PatchUInt32(face, s_FaceLightOffset, s_NoLight);
        lumps[BSPFaceLump].insert(lumps[BSPFaceLump].end(), face.begin(), face.end());

        for (std::uint32_t corner = 0; corner < s_SquareCorners; ++corner)
        {
            edges.UInt16(static_cast<std::uint16_t>(firstVertex + side.corners[corner]));
            edges.UInt16(static_cast<std::uint16_t>(firstVertex + side.corners[(corner + 1) % s_SquareCorners]));
            surfEdges.Int32(edge++);
        }

        ++plane;
        surfEdge += s_SquareCorners;
    }

    for (auto [lump, pWriter] : {std::pair{BSPPlaneLump, &planes}, std::pair{BSPVertexLump, &vertices}, std::pair{BSPEdgeLump, &edges}, std::pair{BSPSurfEdgeLump, &surfEdges}})
        lumps[lump].insert(lumps[lump].end(), pWriter->Bytes().begin(), pWriter->Bytes().end());

    const auto modelFaces = ConverterTestUnusedModel * GoldSrcRender::BSPModelBytes + s_ModelFirstFaceOffset;
    PatchUInt32(lumps[BSPModelLump], modelFaces, firstFace);
    PatchUInt32(lumps[BSPModelLump], modelFaces + sizeof(std::int32_t), s_GlassBoxFaces);
}

//The material of the first face of the glass box.
static const json& GlassBoxMaterial(const Document& document)
{
    const auto& mesh = ModelMesh(document, ConverterTestUnusedModel, "surface");
    Require(ModelMesh(document, ConverterTestUnusedModel, "glass") == -1, "a model of glass alone keeps it among its surfaces");

    const auto faces = MeshFaces(document, mesh);
    Require(faces.size() == s_GlassBoxFaces, "the glass box keeps its faces");

    return FaceMaterial(document, mesh, faces.begin()->first);
}

//A closed box of glass takes KHR_materials_volume with its thickness, and the tint of both its faces together as its base
//color, which thin glass takes the square root of; without the option, or a face, it stays thin.
static void TestGlassVolumeMaterial()
{
    constexpr double s_ChannelMax = 255;
    const auto       entity       = std::string("{\n\"classname\" \"func_breakable\"\n\"model\" \"*4\"\n") + s_TransAddGlassFields + "}\n";
    const auto       text         = "{\n\"classname\" \"worldspawn\"\n}\n" + entity;

    auto lumps = MakeConverterTestLumps(text.c_str());
    AddGlassBox(lumps);
    const auto file = AssembleTestBSP(lumps);

    ConversionRun run;
    const auto    document = ConvertAndParse(file, {}, run, BSPLayout::GoldSrc, s_Floor2GlassList);
    const auto&   volume   = GlassBoxMaterial(document);
    const auto    used     = document.gltf["extensionsUsed"];
    Require(volume["name"] == "floor2_glass_volume", "the glass volume has a material of its own");
    Require(IsGlassMaterial(volume) && volume["extras"]["goldsrc"]["occludesLights"] == false && !volume.value("doubleSided", false), "a glass volume is glass, of one side");
    Require(std::fabs(ExtensionProperty(volume, s_VolumeExtension, "thicknessFactor") - s_GlassBoxThickness) < s_UnitTolerance, "the volume has the thickness of the box");
    Require(volume["extensions"][s_VolumeExtension].size() == 1, "glass absorbs nothing");
    Require(std::find(used.begin(), used.end(), s_VolumeExtension) != used.end(), "the volume extension is declared");
    Require(!HasDiagnostic(run.result, DiagnosticCode::GlassVolumeDegraded), "no glass stays thin");

    const double blend    = s_GlassTestAmount / s_ChannelMax;
    const double expected = 1 - blend + blend * SRGBToLinear(s_ResolvedTexel / s_ChannelMax);
    const auto   tint     = volume["pbrMetallicRoughness"]["baseColorFactor"][0].get<double>();
    Require(std::fabs(tint - expected) < s_UnitTolerance, "the volume's base color is the tint of both faces together");

    BSPConversionOptions thinOptions;
    thinOptions.bExportGlassVolumes = false;
    ConversionRun thinRun;
    const auto    thinDocument = ConvertAndParse(file, thinOptions, thinRun, BSPLayout::GoldSrc, s_Floor2GlassList);
    const auto&   thin         = GlassBoxMaterial(thinDocument);
    const auto    thinTint     = thin["pbrMetallicRoughness"]["baseColorFactor"][0].get<double>();
    Require(IsGlassMaterial(thin) && !thin["extensions"].contains(s_VolumeExtension), "without the option the box is thin glass");
    Require(std::fabs(thinTint * thinTint - tint) < s_UnitTolerance, "thin glass tints at each face by the square root");
    Require(run.result.cacheKey != thinRun.result.cacheKey, "the glass volume option keys the cache");

    //The shared model's one floor2 face closes nothing.
    ConversionRun openRun;
    const auto    openDocument = ConvertAndParse(MakeBSPWithGlassEntities(MakeGlassEntity(s_TransAddGlassFields)), {}, openRun, BSPLayout::GoldSrc, s_Floor2GlassList);
    Require(!Floor2Material(openDocument, ConverterTestSharedModel)["extensions"].contains(s_VolumeExtension) && HasDiagnostic(openRun.result, DiagnosticCode::GlassVolumeDegraded),
            "a sheet of glass stays thin and is reported");
}

//The glass texture list and the glass option key the cache: the same names alike, whatever their case, order or
//duplicates, and no other list alike, even one whose names join into the same lines.
static void TestGlassCacheKey()
{
    const auto translucent = MakeBSPWithGlassEntities(MakeGlassEntity(s_TransAddGlassFields));

    ConversionRun builtIn;
    const auto    document = ConvertAndParse(translucent, {}, builtIn);
    Require(!IsGlassMaterial(Floor2Material(document, ConverterTestSharedModel)), "the built-in list does not hold the test texture");

    BSPConversionOptions noGlass;
    noGlass.bExportGlass = false;
    ConversionRun disabled;
    const auto    disabledDocument = ConvertAndParse(translucent, noGlass, disabled, BSPLayout::GoldSrc, s_Floor2GlassList);
    Require(!IsGlassMaterial(Floor2Material(disabledDocument, ConverterTestSharedModel)), "bExportGlass false exports no glass");

    ConversionRun listed, lower, wall, joined, split;
    ConvertAndParse(translucent, {}, listed, BSPLayout::GoldSrc, s_Floor2GlassList);
    ConvertAndParse(translucent, {}, lower, BSPLayout::GoldSrc, s_LowerFloor2GlassList);
    ConvertAndParse(translucent, {}, wall, BSPLayout::GoldSrc, s_WallGlassList);
    ConvertAndParse(translucent, {}, joined, BSPLayout::GoldSrc, s_JoinedNameGlassList);
    ConvertAndParse(translucent, {}, split, BSPLayout::GoldSrc, s_SplitNameGlassList);
    Require(listed.result.cacheKey == lower.result.cacheKey, "the same names key the cache alike, whatever their case, order or duplicates");
    Require(listed.result.cacheKey != wall.result.cacheKey && listed.result.cacheKey != builtIn.result.cacheKey && listed.result.cacheKey != disabled.result.cacheKey,
            "the glass texture list and the glass option key the cache");
    Require(joined.result.cacheKey != split.result.cacheKey, "names that join into the same lines key the cache apart");
}

//TransTexture and TransAdd above 0 are glass, at their amount up to 255, with the render keys matched as the game DLL
//matches them; a shared model takes its largest amount, and an entity drawing it otherwise keeps it from being glass.
static void TestGlassAmounts()
{
    constexpr std::uint32_t s_TransTextureAmount = 200;
    constexpr std::uint32_t s_FullAmount         = 255;
    constexpr std::uint32_t s_FractionAmount     = 1;
    constexpr std::uint32_t s_LargerAmount       = 128;

    struct GlassCase
    {
        const char*   szFields;
        std::uint32_t amount;
    };

    const GlassCase cases[] = {
        {"\"rendermode\" \"2\"\n\"renderamt\" \"200\"\n", s_TransTextureAmount},
        {"\"rendermode\" \"5\"\n\"renderamt\" \"300\"\n", s_FullAmount},
        {"\"rendermode\" \"5\"\n\"renderamt\" \"0.5\"\n", s_FractionAmount},
        {"\"rendermode\" \"5\"\n\"renderamt\" \"0\"\n", 0},
        {"\"rendermode\" \"5\"\n", 0},
        {"\"rendermode\" \"4\"\n\"renderamt\" \"255\"\n", 0},
        {"\"rendermode\" \"0\"\n\"renderamt\" \"255\"\n", 0},
        {"", 0},
        //EntvarsKeyvalue matches the fields ignoring case, and ED_ParseEntity strips trailing spaces of the keys.
        {"\"RenderMode\" \"5\"\n\"RENDERAMT \" \"64\"\n", s_GlassTestAmount},
    };

    for (const auto& glassCase : cases)
    {
        ConversionRun run;
        const auto    document = ConvertAndParse(MakeBSPWithGlassEntities(MakeGlassEntity(glassCase.szFields)), {}, run, BSPLayout::GoldSrc, s_Floor2GlassList);
        const auto&   material = Floor2Material(document, ConverterTestSharedModel);
        Require(IsGlassMaterial(material) == (glassCase.amount != 0) && material["extras"]["goldsrc"].value("glassAmount", 0u) == glassCase.amount,
                "TransTexture and TransAdd above 0 are glass, at their amount up to 255");
    }

    const auto    both = MakeGlassEntity(s_TransAddGlassFields) + MakeGlassEntity("\"rendermode\" \"2\"\n\"renderamt\" \"128\"\n");
    ConversionRun bothRun;
    const auto    bothDocument = ConvertAndParse(MakeBSPWithGlassEntities(both), {}, bothRun, BSPLayout::GoldSrc, s_Floor2GlassList);
    Require(Floor2Material(bothDocument, ConverterTestSharedModel)["extras"]["goldsrc"].value("glassAmount", 0u) == s_LargerAmount, "a shared glass model takes its largest amount");

    const auto    mixed = MakeGlassEntity(s_TransAddGlassFields) + MakeGlassEntity("");
    ConversionRun mixedRun;
    const auto    mixedDocument = ConvertAndParse(MakeBSPWithGlassEntities(mixed), {}, mixedRun, BSPLayout::GoldSrc, s_Floor2GlassList);
    Require(!IsGlassMaterial(Floor2Material(mixedDocument, ConverterTestSharedModel)), "a model an entity draws opaque is no glass");
}

//A glass texture list that is not valid is refused, whether glass is exported or not.
static void TestInvalidGlassLists()
{
    const auto        translucent = MakeBSPWithGlassEntities(MakeGlassEntity(s_TransAddGlassFields));
    const std::string tooLong(MaxGlassTextureListLength + 1, ' ');
    const char* const invalidLists[] = {"not json", "[]", R"({"names": ["floor2"]})", R"({"textures": "floor2"})", R"({"textures": [""]})",
                                        R"({"textures": ["sixteen_letters_"]})", R"({"textures": [1]})", tooLong.c_str()};

    for (const auto* szList : invalidLists)
    {
        for (const bool bExportGlass : {true, false})
        {
            BSPConversionOptions options;
            options.bExportGlass = bExportGlass;

            const auto run = Convert(translucent, options, BSPLayout::GoldSrc, szList);
            Require(!run.result.bSuccess && run.result.error == ConversionError::InvalidRequest && run.result.externalFiles.empty(), "an invalid glass texture list is refused");
        }
    }
}

//Surface material tests (docs/BSPConversion.md, "Surface materials"): lists for the shared model, which its glass
//entity draws translucent.
constexpr char s_MirrorSurfaces[]        = R"({"surfaces": [{"model": 1, "texture": "FLOOR2", "material": "mirror"}]})";
constexpr char s_WaterSurfaces[]         = R"({"surfaces": [{"model": 1, "texture": "floor2", "material": "water"}]})";
constexpr char s_MirrorAndWaterList[]    = R"({"surfaces": [{"model": 1, "texture": "floor2", "material": "mirror"}, {"model": 1, "texture": "{grate", "material": "water"}]})";
constexpr char s_ReorderedSurfacesList[] = R"({"surfaces": [{"model": 1, "texture": "{GRATE", "material": "water"}, {"model": 1, "texture": "floor2", "material": "mirror"}]})";

//A listed mirror is a smooth metal of its texture, and the same texture elsewhere keeps its material. It is a mirror
//rather than glass where both lists name its texture.
static void TestMirrorSurfaces()
{
    const auto file = MakeBSPWithGlassEntities(MakeGlassEntity(s_TransAddGlassFields));

    ConversionRun run;
    const auto    document = ConvertAndParse(file, {}, run, BSPLayout::GoldSrc, s_Floor2GlassList, {}, s_MirrorSurfaces);
    const auto&   mirror   = Floor2Material(document, ConverterTestSharedModel);
    const auto&   pbr      = mirror["pbrMetallicRoughness"];

    //glTF's default metallicFactor is 1.
    Require(mirror["name"] == "floor2_mirror" && mirror["extras"]["goldsrc"].value("mirror", false) && !IsGlassMaterial(mirror), "a listed face is a mirror, not glass");
    Require(pbr.value("metallicFactor", 1.0) == 1 && pbr.value("roughnessFactor", 1.0) == 0 && BaseColorTexture(mirror) >= 0 && !mirror.contains("extensions"), "a mirror is a smooth metal of its texture");

    const auto& world = Floor2Material(document, 0);
    Require(!world["extras"]["goldsrc"].contains("mirror") && world["pbrMetallicRoughness"].value("metallicFactor", 1.0) == 0, "the world keeps the material of the same texture");
}

//A listed water face moves to the water mesh of its model as thin rippling water, which neither joins a water volume nor
//follows GoldSrc's rules of brush water.
static void TestWaterSurfaces()
{
    const auto file = MakeBSPWithGlassEntities(MakeGlassEntity(s_TransAddGlassFields));

    ConversionRun plainRun, run;
    const auto    plain    = ConvertAndParse(file, {}, plainRun);
    const auto    document = ConvertAndParse(file, {}, run, BSPLayout::GoldSrc, nullptr, {}, s_WaterSurfaces);
    const auto&   water    = FaceMaterial(document, ModelMesh(document, ConverterTestSharedModel, "water"), TestBSPFloor2Face);
    const auto&   goldsrc  = water["extras"]["goldsrc"];

    Require(MeshFaces(document, ModelMesh(document, ConverterTestSharedModel, "surface")).count(TestBSPFloor2Face) == 0, "a water face leaves the surfaces of its model");
    Require(goldsrc["surfaceType"] == "water" && goldsrc["liquidType"] == "water" && goldsrc["turbulent"] == false && goldsrc.contains("waterRipple"), "a listed face is rippling water");
    Require(ExtensionProperty(water, "KHR_materials_transmission", "transmissionFactor") == 1 && !water["extensions"].contains("KHR_materials_volume") && water.value("doubleSided", false), "listed water is thin");
    Require(!goldsrc.contains("waterPlaneDistance") && !goldsrc.contains("waterSide"), "listed water is not sorted by its plane");

    //GoldSrc draws the face as an ordinary surface: its texture coordinates stay those of one.
    const auto GetTexcoords = [](const Document& converted, const char* szKind) {
        const int  mesh  = ModelMesh(converted, ConverterTestSharedModel, szKind);
        const auto faces = MeshFaces(converted, mesh);
        return MapPrimitiveTexcoords(converted, converted.gltf["meshes"][mesh]["primitives"][faces.find(TestBSPFloor2Face)->second.primitive]);
    };
    const auto surfaceTexcoords = GetTexcoords(plain, "surface");

    for (const auto& vertex : GetTexcoords(document, "water"))
    {
        const auto found = surfaceTexcoords.find(vertex.first);
        Require(found != surfaceTexcoords.end() && found->second == vertex.second, "listed water keeps the texture coordinates of the surface");
    }

    Require(run.result.statistics.waterBodyCount == plainRun.result.statistics.waterBodyCount && run.result.statistics.waterFaceCount > plainRun.result.statistics.waterFaceCount, "listed water bounds no water body");
}

//A texture HLRAD made for a face, "__rad" and the number of its original texinfo, goes by the name of the original in the
//surface material and glass texture lists, whose materials do not show its light.
static void TestEmbeddedLightmapNames()
{
    constexpr std::size_t  s_NameCapacity = 16;
    constexpr std::size_t  s_TexInfoBytes = 40;
    static constexpr float s_LightScale   = 4;

    const auto entities = MakeGlassEntity(s_TransAddGlassFields);

    ConversionRun baseRun;
    const auto    base     = ConvertAndParse(MakeBSPWithGlassEntities(entities), {}, baseRun);
    const auto    texInfos = base.Goldsrc()["texInfos"];
    const auto    floor2   = std::find_if(texInfos.begin(), texInfos.end(), [](const json& texInfo) { return texInfo[0] == TestBSPFloor2Slot; });
    Require(floor2 != texInfos.end(), "the test map has a texinfo of floor2");

    //The texture of the light has a mapping of its own.
    const auto trigger = std::find_if(texInfos.begin(), texInfos.end(), [](const json& texInfo) { return texInfo[0] == TestBSPTriggerSlot; });
    Require(trigger != texInfos.end(), "the test map has a texinfo of trigger");
    const auto triggerVectors = static_cast<std::size_t>(trigger - texInfos.begin()) * s_TexInfoBytes;

    const auto MakeFile = [&entities, triggerVectors](unsigned texInfo) {
        char szName[s_NameCapacity]{};
        std::snprintf(szName, sizeof(szName), "__rad%05uAb1cD", texInfo);

        const auto text       = "{\n\"classname\" \"worldspawn\"\n}\n" + entities;
        auto       lumps      = MakeConverterTestLumps(text.c_str());
        lumps[BSPTextureLump] = MakeConverterTestTextureLump(szName);

        auto& scale = lumps[BSPTexInfoLump];
        float value{};
        std::memcpy(&value, scale.data() + triggerVectors, sizeof(value));
        value *= s_LightScale;
        std::memcpy(scale.data() + triggerVectors, &value, sizeof(value));
        return AssembleTestBSP(lumps);
    };
    const auto TriggerFaceMaterial = [](const Document& document, const char* szKind) -> const json& {
        return FaceMaterial(document, ModelMesh(document, ConverterTestSharedModel, szKind), TestBSPTriggerFace);
    };

    const auto file = MakeFile(static_cast<unsigned>(floor2 - texInfos.begin()));

    ConversionRun waterRun, glassRun;
    const auto    water       = ConvertAndParse(file, {}, waterRun, BSPLayout::GoldSrc, nullptr, {}, s_WaterSurfaces);
    const auto&   waterExtras = TriggerFaceMaterial(water, "water")["extras"]["goldsrc"];
    const int     floor2Image = BaseColorTexture(Floor2Material(water, 0));
    Require(waterExtras["originalTextureName"] == "floor2" && floor2Image >= 0 && waterExtras.value("liquidTexture", s_NoTexture) == floor2Image, "a surface material finds the original texture");

    //In the test map without the light's texture, the trigger face has the mapping of floor2.
    const auto GetTexcoords = [](const Document& document, const char* szKind) {
        const int  mesh  = ModelMesh(document, ConverterTestSharedModel, szKind);
        const auto faces = MeshFaces(document, mesh);
        return MapPrimitiveTexcoords(document, document.gltf["meshes"][mesh]["primitives"][faces.find(TestBSPTriggerFace)->second.primitive]);
    };
    const auto waterTexcoords = GetTexcoords(water, "water");

    for (const auto& vertex : GetTexcoords(base, "surface"))
    {
        const auto found = waterTexcoords.find(vertex.first);
        Require(found != waterTexcoords.end() && found->second == vertex.second, "water has the texture coordinates of the original texinfo");
    }

    const auto  glass       = ConvertAndParse(file, {}, glassRun, BSPLayout::GoldSrc, s_Floor2GlassList);
    const auto& glassExtras = TriggerFaceMaterial(glass, "glass")["extras"]["goldsrc"];
    Require(glassExtras.value("glass", false) && glassExtras["originalTextureName"] == "floor2" && glassExtras.value("glassTexture", s_NoTexture) == BaseColorTexture(Floor2Material(glass, 0)),
            "the glass texture list finds the original texture");

    ConversionRun unknownRun;
    const auto    unknown = ConvertAndParse(MakeFile(static_cast<unsigned>(texInfos.size())), {}, unknownRun, BSPLayout::GoldSrc, s_Floor2GlassList);
    Require(!IsGlassMaterial(TriggerFaceMaterial(unknown, "surface")), "a texinfo the map does not have is no original");
}

//The name of a listed water face's texture does not choose its liquid, though water names do ("!lava").
static void TestWaterSurfaceLiquid()
{
    constexpr char s_LavaSurfaces[] = R"({"surfaces": [{"model": 1, "texture": "xlava", "material": "water"}]})";

    const auto text       = std::string("{\n\"classname\" \"worldspawn\"\n}\n") + MakeGlassEntity(s_TransAddGlassFields);
    auto       lumps      = MakeConverterTestLumps(text.c_str());
    lumps[BSPTextureLump] = MakeConverterTestTextureLump("xlava");

    BSPConversionOptions options;
    ConversionRun        run;
    const auto           document = ConvertAndParse(AssembleTestBSP(lumps), options, run, BSPLayout::GoldSrc, nullptr, {}, s_LavaSurfaces);
    const auto&          water    = FaceMaterial(document, ModelMesh(document, ConverterTestSharedModel, "water"), TestBSPTriggerFace);
    Require(water["extras"]["goldsrc"]["liquidType"] == "water" && std::fabs(ExtensionProperty(water, "KHR_materials_ior", "ior") - options.waterIOR) < s_UnitTolerance, "listed water is water whatever its texture's name");
}

//The longest cache key fits the summary: every optional part, on the layout with the longest name.
static void TestLongestCacheKey()
{
    //The capacity before the surface material list, which such a key does not fit.
    constexpr std::size_t s_EarlierCapacity = 768;

    BSPConversionOptions options;
    options.autoExposure.bKey                = true;
    options.autoExposure.key                 = s_TestAutoExposureKey;
    options.autoExposure.bLimits             = true;
    options.autoExposure.minEV               = s_TestAutoExposureMinEV;
    options.autoExposure.maxEV               = s_TestAutoExposureMaxEV;
    options.autoExposure.bBrightenTime       = true;
    options.autoExposure.brightenTimeSeconds = s_TestBrightenSeconds;
    options.autoExposure.bDarkenTime         = true;

    const auto run = Convert(MakeConverterTestBSP(BSPLayout::BlueShift), options, BSPLayout::BlueShift, s_Floor2GlassList, {}, s_MirrorSurfaces);
    Require(run.result.bSuccess && run.result.cacheKey.size() > s_EarlierCapacity, "a conversion with every optional cache key part succeeds");
}

//The surface material list keys the cache by its entries alone, and a list that is not valid, or names faces the map does
//not have, is refused.
static void TestSurfaceMaterialLists()
{
    const auto file = MakeBSPWithGlassEntities(MakeGlassEntity(s_TransAddGlassFields));

    const auto GetCacheKey = [&file](const char* szSurfaceMaterials) {
        const auto run = Convert(file, {}, BSPLayout::GoldSrc, nullptr, {}, szSurfaceMaterials);
        Require(run.result.bSuccess, "a valid surface material list converts");
        return run.result.cacheKey;
    };

    Require(GetCacheKey(nullptr) == GetCacheKey(R"({"surfaces": []})"), "an empty list is none");
    Require(GetCacheKey(s_MirrorAndWaterList) == GetCacheKey(s_ReorderedSurfacesList), "the order and case of a list do not key the cache");
    Require(GetCacheKey(nullptr) != GetCacheKey(s_MirrorSurfaces) && GetCacheKey(s_MirrorSurfaces) != GetCacheKey(s_WaterSurfaces), "the entries of a list key the cache");

    const std::string tooLong(MaxSurfaceMaterialListLength + 1, ' ');
    const char* const invalidLists[] = {
        "not json",
        "[]",
        R"({"faces": []})",
        R"({"surfaces": [{"texture": "floor2", "material": "mirror"}]})",
        R"({"surfaces": [{"model": -1, "texture": "floor2", "material": "mirror"}]})",
        R"({"surfaces": [{"model": 1, "texture": "", "material": "mirror"}]})",
        R"({"surfaces": [{"model": 1, "texture": "floor2", "material": "gold"}]})",
        R"({"surfaces": [{"model": 1, "texture": "floor2\u0000", "material": "mirror"}]})",
        R"({"surfaces": [{"model": 1, "texture": "floor2", "material": "water"}, {"model": 1, "texture": "FLOOR2", "material": "mirror"}]})",
        R"({"surfaces": [{"model": 99, "texture": "floor2", "material": "mirror"}]})",
        R"({"surfaces": [{"model": 2, "texture": "floor2", "material": "mirror"}]})",
        R"({"surfaces": [{"model": 3, "texture": "!water", "material": "water"}]})",
        tooLong.c_str(),
    };

    for (const auto* szList : invalidLists)
    {
        const auto run = Convert(file, {}, BSPLayout::GoldSrc, nullptr, {}, szList);
        Require(!run.result.bSuccess && run.result.error == ConversionError::InvalidRequest && run.result.externalFiles.empty(), "an invalid surface material list is refused");
    }
}

int main(int argc, char** argv)
{
    if (argc > 1)
        TestOutputDirectory() = argv[1];

    //The test map as a file, which tests/shadow_proxy_cli.py converts with the command line tool.
    WriteOutput("converter_test.bsp", MakeConverterTestBSP());

    TestWorldGeometry();
    TestTriangleWinding();
    TestZeroAreaTriangles();
    TestSkyGeometry();
    TestWaterFaceGeometry();
    TestSkyBox();
    TestEntityNodes();
    TestEntityKeyValues();
    TestStaticProps();
    TestEntvarsKeyCase();
    TestSpawnClearedEntityAngles();
    TestPointLightEntities();
    TestLightCompilerInstructions();
    TestPointLightStyles();
    TestPointLightIntensityScale();
    TestEnvironmentLight();
    TestSpotLightCones();
    TestSpotLightAim();
    TestSpotLightTargets();
    TestEnvironmentLightAngularSize();
    TestTransforms();
    TestNegligibleEntityRotation();
    TestLightmaps();
    TestPBRMaterials();
    TestTextureLightList();
    TestTextureLightEmission();
    TestTextureLights();
    TestEmissiveScale();
    TestAreaLightExport();
    TestAnimatedTextureLights();
    TestRandomTilingSequence();
    TestAreaLightFitting();
    TestAreaLightSlivers();
    TestSpecialSurfaces();
    TestWaterOptions();
    TestWaterVolumeStatistics();
    TestBrushWaterVolumeBlocks();
    TestBrushWaterPlanes();
    TestStaticBrushWater();
    TestNumberWaterVolumes();
    TestTakeWaterFaces();
    TestWaterVolumesWithoutBrushEntities();
    TestWaterVolumeOfWorldPool();
    TestWaterVolumeMaterials();
    TestWaterRipples();
    TestWaterNormalMapOverride();
    TestLiquidMaterials();
    TestLavaMaterials();
    TestMirroredLavaFaces();
    TestLavaColors();
    TestAverageColor();
    TestWorldLiquidsByContents();
    TestLiquidBetweenLavaAndSlime();
    TestMergeContentsSlimeMaterials();
    TestMirroredLavaByColor();
    TestBrushLiquidsByContents();
    TestGlassMaterial();
    TestMixedGlassMesh();
    TestGlassLamp();
    TestGlassVolumeMaterial();
    TestGlassCacheKey();
    TestGlassAmounts();
    TestInvalidGlassLists();
    TestMirrorSurfaces();
    TestWaterSurfaces();
    TestEmbeddedLightmapNames();
    TestWaterSurfaceLiquid();
    TestLongestCacheKey();
    TestSurfaceMaterialLists();
    TestSpecialFaceExtents();
    TestTildeTextureName();
    TestDefaultSpatialDataOff();
    TestVisibilityExport();
    TestCollisionExport();
    TestBlueShift();
    TestSvEngine();
    TestInvalidInput();
    TestOutputs();
    TestRenderManifest();
    TestBaselineExposure();
    TestAutoExposure();
    TestShadowProxy();
    TestPointLightEnclosures();
    TestHiddenBrushEnclosures();

    std::cout << "UtilGoldSrcAssetConverter BSP tests passed\n";

    return EXIT_SUCCESS;
}
