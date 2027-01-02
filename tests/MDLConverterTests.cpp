//Tests of UtilGoldSrcAssetConverter's studio model conversion. The packages are read back as written, by the
//independent reader of GLBTestReader.h, and checked against GoldSrcRenderCore's reading of the source model: an oracle
//poses the skeleton at random, skins the GLB's vertices through the skin it finds by the extras.goldsrc mapping, and
//compares every triangle with the model's own, posed as GoldSrc poses it. Every converted file is also written to the
//output directory given on the command line for the glTF-Validator test.
#include "BC7Encoder.h"
#include "GLBTestReader.h"
#include "GlassTextures.h"
#include "GoldSrcAssetConverterCore.h"
#include "GoldSrcRenderAssetUtil.h"
#include "GoldSrcRenderMDLTestFile.h"
#include "PNGEncoder.h"
#include "PNGTestReader.h"
#include "SHA256.h"
#include "TextureMips.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace GoldSrcConverterTest;
using namespace GoldSrcAssetConverter;
using namespace GoldSrcRenderTest;

//Where the test model goes: its source model path, and the package's files relative to the output root.
constexpr char s_TestSourceModel[]  = "models/test/test_model.mdl";
constexpr char s_TestRenderAsset[]  = "models/test/test_model/test_model.glb";
constexpr char s_TestManifest[]     = "models/test/test_model.manifest.json";
constexpr char s_TestManifestGLB[]  = "test_model/test_model.glb";
constexpr char s_TestRootNodeName[] = "Studio_Root";

//Record layouts the tests patch beyond GoldSrcRenderMDLTestFile.h: the skin reference of a mesh and the flags of a
//texture.
constexpr std::uint32_t s_MeshSkinRefOffset   = 8;
constexpr std::uint32_t s_TextureFlagsOffset  = 64;
constexpr std::uint32_t s_TextureHeightOffset = 72;
constexpr std::uint32_t s_TestPaletteChannels = 3;
constexpr std::uint8_t  s_TestMaskedIndex     = 255;
constexpr std::uint32_t s_InfluenceComponents = 4;
constexpr std::uint32_t s_MatrixElements      = 16;
constexpr std::uint32_t s_TriangleVertices    = 3;
constexpr std::size_t   s_PositionComponents  = 3;
constexpr std::size_t   s_TangentComponents   = 4;
constexpr std::size_t   s_HandednessComponent = 3;
constexpr std::size_t   s_TexcoordComponents  = 2;
constexpr std::uint32_t s_TestSHA256HexLength = SHA256HexCapacity - 1;
constexpr std::uint32_t s_ConvertedFileCount  = 2;
constexpr int           s_DefaultScene        = 0;
constexpr int           s_AllVariantsScene    = 1;
constexpr double        s_TestAlphaCutoff     = 0.5;
constexpr int           s_FilterLinear        = 9729;
constexpr int           s_FilterLinearMipmaps = 9987;
constexpr int           s_WrapRepeat          = 10497;

//Handedness of a TANGENT, and the U directions the tangent tests expect.
constexpr float s_RightHanded = 1;
constexpr float s_LeftHanded  = -1;
constexpr float s_IncreasingU = 1;
constexpr float s_DecreasingU = -1;

//The oracle: random poses, their range of translations, and the tolerances of skinned positions (relative to their
//size, at least this much) and of skinned normals (the cosine of the angle between them).
constexpr std::uint32_t s_PoseCount          = 16;
constexpr std::uint32_t s_PoseSeed           = 2270;
constexpr double        s_PoseMaxTranslation = 64;
constexpr double        s_PositionTolerance  = 1e-4;
constexpr double        s_NormalMinDot       = 0.99999;
constexpr double        s_MinNormalLength    = 1e-6;

//Bone values of the posed test model: both bones moved and turned, so that the bind pose is not the identity.
constexpr Vector3 s_RootPosition{1, 2, 3};
constexpr Vector3 s_RootRotation{0.4f, -0.2f, 1.1f};
constexpr Vector3 s_ChildPosition{-2, 5, 0.5f};
constexpr Vector3 s_ChildRotation{-1.3f, 0.6f, 0.2f};

//Files and summary of one conversion.
struct ConvertedFile
{
    std::string               path;
    std::vector<std::uint8_t> bytes;
};

struct MDLRun
{
    MDLConversionSummary        summary;
    std::vector<ConvertedFile>  files;
    std::vector<DiagnosticCode> diagnostics;
};

class CTestOutputSink final : public IConversionOutputSink
{
public:
    CTestOutputSink(std::vector<ConvertedFile>& files, std::uint32_t acceptedFiles) :
        m_Files(files), m_AcceptedFiles(acceptedFiles)
    {
    }

    bool WriteFile(const char* szRelativePath, const std::uint8_t* pData, std::uint64_t bytes) noexcept override
    {
        if (m_Files.size() >= m_AcceptedFiles)
            return false;

        m_Files.push_back({szRelativePath, std::vector<std::uint8_t>(pData, pData + bytes)});

        return true;
    }

private:
    std::vector<ConvertedFile>& m_Files;
    std::uint32_t               m_AcceptedFiles{};
};

class CTestDiagnosticSink final : public IDiagnosticSink
{
public:
    explicit CTestDiagnosticSink(std::vector<DiagnosticCode>& diagnostics) :
        m_Diagnostics(diagnostics)
    {
    }

    void OnDiagnostic(const DiagnosticView& diagnostic) noexcept override
    {
        m_Diagnostics.push_back(diagnostic.code);
    }

private:
    std::vector<DiagnosticCode>& m_Diagnostics;
};

//The files of a game directory, which a conversion reads through IConversionFileReader, and the paths it asked for, in
//order.
class CTestFileReader final : public IConversionFileReader
{
public:
    bool ReadFile(const char* szPath, const std::uint8_t** ppData, std::uint64_t* pBytes) noexcept override
    {
        m_Asked.push_back(szPath);

        const auto found = m_Files.find(szPath);

        if (found == m_Files.end())
            return false;

        *ppData = found->second.data();
        *pBytes = found->second.size();

        return true;
    }

    std::map<std::string, std::vector<std::uint8_t>> m_Files;
    std::vector<std::string>                         m_Asked;
};

//A request for a model, with its texture model when it is not empty, and its material file and file reader when given.
struct TestRequest
{
    const std::vector<std::uint8_t>* pModel{};
    const std::vector<std::uint8_t>* pTextureModel{};
    const std::string*               pMaterialFile{};
    IConversionFileReader*           pFileReader{};
    MDLConversionOptions             options;
    const char*                      szSourceModelPath{s_TestSourceModel};
    const char*                      szGlassTextures{};
    std::uint32_t                    acceptedFiles{std::numeric_limits<std::uint32_t>::max()};
    //The byte count given for the texture model instead of its size.
    std::optional<std::uint32_t> textureModelBytes;
};

//The view of request, writing to pOutputSink and reporting to pDiagnosticSink.
static MDLConversionRequestView MakeRequestView(const TestRequest& request, IConversionOutputSink* pOutputSink, IDiagnosticSink* pDiagnosticSink)
{
    MDLConversionRequestView view;
    view.pModelFile        = request.pModel ? request.pModel->data() : nullptr;
    view.modelFileBytes    = request.pModel ? static_cast<std::uint32_t>(request.pModel->size()) : 0;
    view.options           = request.options;
    view.szSourceModelPath = request.szSourceModelPath;
    view.pOutputSink       = pOutputSink;
    view.pDiagnosticSink   = pDiagnosticSink;
    view.szGlassTextures   = request.szGlassTextures;

    if (request.pTextureModel)
    {
        view.pTextureModelFile     = request.pTextureModel->data();
        view.textureModelFileBytes = request.textureModelBytes.value_or(static_cast<std::uint32_t>(request.pTextureModel->size()));
    }

    if (request.pMaterialFile)
    {
        view.pMaterialFile     = reinterpret_cast<const std::uint8_t*>(request.pMaterialFile->data());
        view.materialFileBytes = static_cast<std::uint32_t>(request.pMaterialFile->size());
    }

    view.pFileReader = request.pFileReader;

    return view;
}

static MDLRun ConvertModel(const TestRequest& request)
{
    MDLRun run;

    CTestOutputSink     outputSink(run.files, request.acceptedFiles);
    CTestDiagnosticSink diagnosticSink(run.diagnostics);

    run.summary = ConvertMDL(MakeRequestView(request, &outputSink, &diagnosticSink));

    return run;
}

//The cache key of a request computed without converting it, and the diagnostics given to its sink.
struct MDLCacheKeyRun
{
    MDLCacheKeySummary          summary;
    std::vector<DiagnosticCode> diagnostics;
};

//The cache key of request, computed without an output sink.
static MDLCacheKeyRun ComputeModelCacheKey(const TestRequest& request)
{
    MDLCacheKeyRun run;

    CTestDiagnosticSink diagnosticSink(run.diagnostics);

    run.summary = ComputeMDLCacheKey(MakeRequestView(request, nullptr, &diagnosticSink));

    return run;
}

static MDLRun ConvertModel(const std::vector<std::uint8_t>& model)
{
    TestRequest request;
    request.pModel = &model;

    return ConvertModel(request);
}

static bool HasDiagnostic(const MDLRun& run, DiagnosticCode code)
{
    return std::find(run.diagnostics.begin(), run.diagnostics.end(), code) != run.diagnostics.end();
}

static std::string HashBytes(const std::vector<std::uint8_t>& bytes)
{
    CSHA256 hash;
    hash.Update(bytes.data(), bytes.size());

    return hash.FinishHex();
}

//Sets the default values of bone of a test model.
static void PatchBoneValues(TestMDLFile& file, std::uint32_t bone, const Vector3& position, const Vector3& rotation)
{
    auto offset = file.bones + bone * TestMDLBoneBytes + TestMDLBoneValueOffset;

    for (const auto value : {position.x, position.y, position.z, rotation.x, rotation.y, rotation.z})
    {
        std::uint32_t bits;
        std::memcpy(&bits, &value, sizeof(bits));

        PatchUInt32(file.bytes, offset, bits);
        offset += sizeof(bits);
    }
}

//The bytes of a texture's name, and the name the tests give the test model's second texture, "Packed_D0_N1", to convert
//it as a texture of one image.
constexpr std::uint32_t s_TextureNameBytes   = 64;
constexpr char          s_PlainTextureName[] = "skin_b";

//Writes name over the name of texture texture of file, padded with null characters.
static void PatchTextureName(TestMDLFile& file, std::uint32_t texture, const std::string& name)
{
    const auto record = file.textures + texture * TestMDLTextureBytes;

    std::fill_n(file.bytes.begin() + record, s_TextureNameBytes, 0);
    std::copy(name.begin(), name.end(), file.bytes.begin() + record);
}

//The test model with textures of one image each, so that both normalize texture coordinates by the same size, the second flat
//shaded instead of chrome, which becomes metal (see TestChromeMaterials).
static TestMDLFile MakePlainTestMDL()
{
    auto file = MakeTestMDL();
    PatchTextureName(file, 1, s_PlainTextureName);
    PatchUInt32(file.bytes, file.textures + TestMDLTextureBytes + s_TextureFlagsOffset, MDLTextureFlatShade);

    return file;
}

//The test model with both bones moved and turned, and the main submodel's normals bound to the other bone than their
//vertices.
static TestMDLFile MakePosedTestMDL()
{
    auto file = MakeTestMDL();
    PatchBoneValues(file, 0, s_RootPosition, s_RootRotation);
    PatchBoneValues(file, 1, s_ChildPosition, s_ChildRotation);

    for (std::uint32_t i = 0; i < TestMDLMainVertices; ++i)
        file.bytes[file.mainNormalBones + i] = static_cast<std::uint8_t>(TestMDLBoneCount - 1 - file.bytes[file.mainVertexBones + i]);

    return file;
}

//A converted package as the files say: the GLB, its extras.goldsrc and the manifest.
struct Package
{
    Document document;
    json     manifest;

    const json& Goldsrc() const
    {
        return document.Goldsrc();
    }
};

static Package ReadPackage(const MDLRun& run, const char* szOutputName)
{
    Require(run.summary.error == ConversionError::None, "the test model converts");
    Require(run.files.size() >= s_ConvertedFileCount && run.files.front().path == s_TestRenderAsset && run.files.back().path == s_TestManifest, "the render asset first, the manifest last");

    WriteOutput(szOutputName, run.files.front().bytes);

    //The external images, by their paths relative to the render asset.
    const auto directory = std::string(s_TestRenderAsset).substr(0, std::string(s_TestRenderAsset).rfind('/') + 1);
    for (std::size_t i = 1; i + 1 < run.files.size(); ++i)
    {
        Require(run.files[i].path.compare(0, directory.size(), directory) == 0, "external images are beside the render asset");
        WriteOutput(run.files[i].path.substr(directory.size()).c_str(), run.files[i].bytes);
    }

    Package package;
    package.document = ParseGLB(run.files[0].bytes);
    package.manifest = json::parse(run.files.back().bytes.begin(), run.files.back().bytes.end());

    return package;
}

//The elements of an unsigned byte VEC4 accessor.
static std::vector<std::array<std::uint8_t, s_InfluenceComponents>> ReadByte4(const Document& document, int accessorIndex)
{
    const auto& accessor = document.gltf["accessors"][accessorIndex];
    Require(accessor["componentType"] == GLTFComponentUnsignedByte && accessor["type"] == "VEC4", "unsigned byte VEC4 accessor");

    std::size_t bytes{};
    const auto* pData = ViewBytes(document, accessor["bufferView"].get<int>(), bytes);
    const auto  count = accessor["count"].get<std::size_t>();

    Require(count * s_InfluenceComponents <= bytes, "the accessor fits its buffer view");

    std::vector<std::array<std::uint8_t, s_InfluenceComponents>> values(count);
    std::memcpy(values.data(), pData, count * s_InfluenceComponents);

    return values;
}

static Vec3 RotateVector(const Matrix& m, const Vec3& v)
{
    return {m[0] * v.x + m[4] * v.y + m[8] * v.z, m[1] * v.x + m[5] * v.y + m[9] * v.z, m[2] * v.x + m[6] * v.y + m[10] * v.z};
}

static double Length(const Vec3& v)
{
    return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

static Vec3 Normalize(const Vec3& v)
{
    const auto length = Length(v);

    return {v.x / length, v.y / length, v.z / length};
}

static bool SamePosition(const Vec3& expected, const Vec3& actual)
{
    const Vec3 difference{expected.x - actual.x, expected.y - actual.y, expected.z - actual.z};

    return Length(difference) <= s_PositionTolerance * std::max(1.0, Length(expected));
}

static bool SameMatrix(const Matrix& expected, const Matrix& actual)
{
    for (std::size_t i = 0; i < expected.size(); ++i)
    {
        if (std::fabs(expected[i] - actual[i]) > s_PositionTolerance)
            return false;
    }

    return true;
}

static Vec3 ToVec3(const Vector3& vector)
{
    return {vector.x, vector.y, vector.z};
}

//A rigid transform as glTF stores node transforms.
static Matrix MakeRigidMatrix(const std::array<double, 4>& rotation, const Vec3& translation)
{
    json node;
    node["rotation"]    = rotation;
    node["translation"] = {translation.x, translation.y, translation.z};

    return NodeMatrix(node);
}

//Model space matrices of every bone of a random pose: random local transforms chained from the parents, as GoldSrc
//chains animated bones.
static std::vector<Matrix> MakeRandomPose(const GoldSrcRender::MDLSkeleton& skeleton, std::mt19937& random)
{
    std::normal_distribution<double>       component;
    std::uniform_real_distribution<double> translation(-s_PoseMaxTranslation, s_PoseMaxTranslation);

    std::vector<Matrix> pose;

    for (const auto& bone : skeleton.bones)
    {
        std::array<double, 4> rotation{component(random), component(random), component(random), component(random)};

        const auto length = std::sqrt(rotation[0] * rotation[0] + rotation[1] * rotation[1] + rotation[2] * rotation[2] + rotation[3] * rotation[3]);

        for (auto& value : rotation)
            value /= length;

        const auto local = MakeRigidMatrix(rotation, {translation(random), translation(random), translation(random)});

        pose.push_back(bone.parent < 0 ? local : Multiply(pose[static_cast<std::size_t>(bone.parent)], local));
    }

    return pose;
}

//The source model as GoldSrcRenderCore reads it.
struct SourceModel
{
    GoldSrcRender::MDLModel    model;
    GoldSrcRender::MDLSkeleton skeleton;
};

static SourceModel ReadSourceModel(const std::vector<std::uint8_t>& file, const std::vector<std::uint8_t>* pTextureModel = nullptr)
{
    GoldSrcRender::MDLAssetView asset;
    asset.pFile     = file.data();
    asset.fileBytes = static_cast<std::uint32_t>(file.size());

    if (pTextureModel)
    {
        asset.pTextureFile     = pTextureModel->data();
        asset.textureFileBytes = static_cast<std::uint32_t>(pTextureModel->size());
    }

    SourceModel source;
    Require(GoldSrcRender::Succeeded(GoldSrcRender::BuildMDLModel(asset, source.model)) && GoldSrcRender::Succeeded(GoldSrcRender::BuildMDLSkeleton(asset, source.skeleton)), "read the source model");

    return source;
}

//Whether the package reproduces the source model: the skin found through the bones' extras records, every joint's
//bind matrix undoing its inverse bind matrix, and for random poses every triangle of every mesh skinned from the GLB
//where GoldSrc draws it, with the normals of the normal bones, the texel coordinates as stored and the source bones.
static bool MatchesSourceModel(const Document& document, const SourceModel& source)
{
    const auto& goldsrc = document.Goldsrc();
    const auto& gltf    = document.gltf;
    const auto& bones   = goldsrc["skeleton"]["bones"];
    const auto& skin    = gltf["skins"][goldsrc["skeleton"]["skin"].get<int>()];
    const auto  root    = goldsrc["skeleton"]["rootNode"].get<int>();

    if (bones.size() != source.skeleton.bones.size())
        return false;

    const auto inverseBindMatrices = ReadFloats(document, skin["inverseBindMatrices"].get<int>(), s_MatrixElements);
    const auto rootMatrix          = GlobalMatrix(document, root);

    //The bone of every skin joint, and the inverse bind matrix of every bone.
    std::vector<int>    jointBones(skin["joints"].size(), -1);
    std::vector<Matrix> boneInverseBinds(bones.size());

    for (std::size_t i = 0; i < bones.size(); ++i)
    {
        const auto joint = bones[i]["joint"].get<std::size_t>();

        if (joint >= jointBones.size() || skin["joints"][joint] != bones[i]["node"])
            return false;

        jointBones[joint] = static_cast<int>(i);
        std::copy_n(inverseBindMatrices.begin() + joint * s_MatrixElements, s_MatrixElements, boneInverseBinds[i].begin());

        //The bind pose: the joint's node, under Studio_Root, times its inverse bind matrix is Studio_Root.
        if (!SameMatrix(rootMatrix, Multiply(GlobalMatrix(document, bones[i]["node"].get<int>()), boneInverseBinds[i])))
            return false;
    }

    std::mt19937 random(s_PoseSeed);

    std::vector<std::vector<Matrix>> poses;

    for (std::uint32_t i = 0; i < s_PoseCount; ++i)
        poses.push_back(MakeRandomPose(source.skeleton, random));

    const auto& model = source.model;

    for (std::size_t part = 0; part < model.bodyParts.size(); ++part)
    {
        const auto& bodyPart = model.bodyParts[part];

        for (std::uint32_t j = 0; j < bodyPart.submodelCount; ++j)
        {
            const auto& submodel = model.submodels[bodyPart.firstSubmodel + j];
            const auto& record   = goldsrc["bodyParts"][part]["submodels"][j];

            for (std::uint32_t k = 0; k < submodel.meshCount; ++k)
            {
                const auto& mesh            = model.meshes[submodel.firstMesh + k];
                const auto& primitiveRecord = record["primitives"][k];

                if (primitiveRecord["sourceMesh"] != k || primitiveRecord["skinRef"] != mesh.skinref)
                    return false;

                if (primitiveRecord["primitive"] == -1)
                {
                    if (mesh.indexCount)
                        return false;

                    continue;
                }

                const auto& primitive        = gltf["meshes"][record["mesh"].get<int>()]["primitives"][primitiveRecord["primitive"].get<int>()];
                const auto& attributes       = primitive["attributes"];
                const auto  indices          = ReadIndices(document, primitive["indices"].get<int>());
                const auto  positions        = ReadFloats(document, attributes["POSITION"].get<int>(), s_PositionComponents);
                const auto  normals          = ReadFloats(document, attributes["NORMAL"].get<int>(), s_PositionComponents);
                const auto  smoothNormalName = goldsrc["attributes"]["smoothNormal"].get<std::string>();
                const bool  bBakedFrames     = attributes.contains("TANGENT") && attributes.contains(smoothNormalName);
                Require(bBakedFrames, "bake both vertex directions");

                const auto tangents = ReadFloats(document, attributes.at("TANGENT").get<int>(), s_TangentComponents);
                const auto smooth   = ReadFloats(document, attributes.at(smoothNormalName).get<int>(), s_PositionComponents);
                const auto texels   = ReadFloats(document, attributes[goldsrc["attributes"]["texelTexcoord"].get<std::string>()].get<int>(), s_TexcoordComponents);
                const auto joints   = ReadByte4(document, attributes["JOINTS_0"].get<int>());
                const auto weights  = ReadFloats(document, attributes["WEIGHTS_0"].get<int>(), s_InfluenceComponents);
                const auto boneIDs  = ReadByte4(document, attributes[goldsrc["attributes"]["bones"].get<std::string>()].get<int>());

                const auto vertexCount        = positions.size() / s_PositionComponents;
                const bool bOneFramePerVertex = smooth.size() == positions.size() && tangents.size() == vertexCount * s_TangentComponents;
                Require(bOneFramePerVertex, "one frame per vertex");

                if (indices.size() != mesh.indexCount)
                    return false;

                for (std::size_t t = 0; t < indices.size(); ++t)
                {
                    //glTF's triangle (a, b, c) is GoldSrc's (a, c, b).
                    const auto  corner       = t % s_TriangleVertices;
                    const auto  sourceCorner = corner == 0 ? 0 : s_TriangleVertices - corner;
                    const auto& point        = model.vertices[model.indices[mesh.firstIndex + t - corner + sourceCorner]];
                    const auto  vertex       = indices[t];

                    const auto positionBone = jointBones[joints[vertex][0]];
                    const auto normalBone   = boneIDs[vertex][1];

                    if (positionBone != point.positionBone || boneIDs[vertex][0] != point.positionBone || normalBone != point.normalBone)
                        return false;

                    const auto texel = vertex * s_TexcoordComponents;

                    if (texels[texel] != point.texcoord.x || texels[texel + 1] != point.texcoord.y)
                        return false;

                    const auto first = vertex * s_PositionComponents;
                    const Vec3 position{positions[first], positions[first + 1], positions[first + 2]};
                    const Vec3 normal{normals[first], normals[first + 1], normals[first + 2]};
                    const auto offset = vertex * s_TangentComponents;
                    const Vec3 tangent{tangents[offset], tangents[offset + 1], tangents[offset + 2]};
                    const Vec3 direction{smooth[first], smooth[first + 1], smooth[first + 2]};

                    const double dot              = normal.x * tangent.x + normal.y * tangent.y + normal.z * tangent.z;
                    const bool   bUnitTangent     = std::abs(Length(tangent) - 1) < s_PositionTolerance;
                    const bool   bOrthogonal      = std::abs(dot) < s_PositionTolerance;
                    const bool   bValidHandedness = s_RightHanded == std::abs(tangents[offset + s_HandednessComponent]);
                    const bool   bCancelled       = 0 == Length(direction);
                    const bool   bUnitDirection   = std::abs(Length(direction) - 1) < s_PositionTolerance;
                    Require(bUnitTangent && bOrthogonal, "unit orthogonal tangent");
                    Require(bValidHandedness, "tangent handedness");
                    Require(bCancelled || bUnitDirection, "smooth direction or cancellation");

                    for (const auto& pose : poses)
                    {
                        const auto& positionPose = pose[point.positionBone];
                        const auto& normalPose   = pose[point.normalBone];

                        //The skin matrix glTF defines: the joint matrices weighted by WEIGHTS_0.
                        Matrix skinMatrix{};

                        for (std::size_t c = 0; c < s_InfluenceComponents; ++c)
                        {
                            const auto weight = weights[vertex * s_InfluenceComponents + c];
                            const auto joint  = joints[vertex][c];
                            const auto bone   = joint < jointBones.size() ? jointBones[joint] : -1;

                            if (!weight)
                                continue;

                            if (bone < 0)
                                return false;

                            const auto jointMatrix = Multiply(pose[static_cast<std::size_t>(bone)], boneInverseBinds[static_cast<std::size_t>(bone)]);

                            for (std::size_t e = 0; e < skinMatrix.size(); ++e)
                                skinMatrix[e] += weight * jointMatrix[e];
                        }

                        const auto drawn   = Transform(positionPose, ToVec3(point.position));
                        const auto skinned = Transform(skinMatrix, position);

                        if (!SamePosition(drawn, skinned))
                            return false;

                        if (Length(ToVec3(point.normal)) < s_MinNormalLength)
                            continue;

                        const auto drawnNormal   = Normalize(RotateVector(normalPose, ToVec3(point.normal)));
                        const auto skinnedNormal = Normalize(RotateVector(Multiply(normalPose, boneInverseBinds[point.normalBone]), normal));

                        if (drawnNormal.x * skinnedNormal.x + drawnNormal.y * skinnedNormal.y + drawnNormal.z * skinnedNormal.z < s_NormalMinDot)
                            return false;
                    }
                }
            }
        }
    }

    return true;
}

//The skinned mesh nodes are scene roots without transforms, so the skin alone places their vertices.
static void RequireRootMeshNodes(const Document& document)
{
    const auto parents = NodeParents(document);

    for (std::size_t i = 0; i < document.gltf["nodes"].size(); ++i)
    {
        const auto& node = document.gltf["nodes"][i];

        if (node.contains("mesh"))
            Require(parents[i] < 0 && node.contains("skin") && !node.contains("translation") && !node.contains("rotation") && !node.contains("scale") && !node.contains("matrix"), "skinned mesh nodes are roots without transforms");
    }
}

//The package of the posed test model reproduces GoldSrc's drawing of it in every pose.
static void TestBindPoseEquivalence()
{
    const auto file    = MakePosedTestMDL();
    const auto package = ReadPackage(ConvertModel(file.bytes), "mdl_posed.glb");

    RequireRootMeshNodes(package.document);
    Require(MatchesSourceModel(package.document, ReadSourceModel(file.bytes)), "the package reproduces the posed model");

    const auto& gltf = package.document.gltf;
    const auto  root = FindNode(package.document, s_TestRootNodeName);
    Require(root >= 0 && package.Goldsrc()["skeleton"]["rootNode"] == root, "Studio_Root holds the skeleton");

    //Studio_Root turns GoldSrc's z up into glTF's y up: (x, y, z) -> (x, z, -y).
    const auto turned = Transform(GlobalMatrix(package.document, root), {1, 2, 3});
    Require(SamePosition({1, 3, -2}, turned), "Studio_Root turns GoldSrc coordinates into glTF's");

    //Both bones are nodes of the skeleton, with their default values.
    const auto& bones = package.Goldsrc()["skeleton"]["bones"];
    Require(bones.size() == TestMDLBoneCount && bones[0]["name"] == "root" && bones[1]["name"] == "child" && bones[1]["parent"] == 0, "bone records");

    const auto& child = gltf["nodes"][bones[1]["node"].get<int>()];
    Require(child["translation"] == json::array({s_ChildPosition.x, s_ChildPosition.y, s_ChildPosition.z}), "bone translation");
    Require(gltf["nodes"][root]["children"] == json::array({bones[0]["node"]}) && gltf["nodes"][bones[0]["node"].get<int>()]["children"] == json::array({bones[1]["node"]}), "bone hierarchy");

    //Normals with their own bones are kept, in _GOLDSRC_BONES.
    Require(package.Goldsrc()["attributes"]["bones"] == "_GOLDSRC_BONES" && package.Goldsrc()["attributes"]["texelTexcoord"] == "_GOLDSRC_TEXEL_UV", "compatibility attributes");
    Require(package.Goldsrc()["attributes"].value("smoothNormal", "") == "_GOLDSRC_SMOOTH_NORMAL", "name of the baked smooth normal");
    Require(package.Goldsrc()["skinningProfile"] == "GoldSrcRigid", "skinning profile");

    //Two root bones: the child moved to the root.
    auto twoRoots = file;
    PatchUInt32(twoRoots.bytes, twoRoots.bones + TestMDLBoneBytes + TestMDLBoneParentOffset, static_cast<std::uint32_t>(-1));

    const auto twoRootPackage = ReadPackage(ConvertModel(twoRoots.bytes), "mdl_two_roots.glb");
    Require(twoRootPackage.document.gltf["nodes"][root]["children"].size() == TestMDLBoneCount, "both roots under Studio_Root");
    Require(MatchesSourceModel(twoRootPackage.document, ReadSourceModel(twoRoots.bytes)), "the package reproduces a model with two roots");
}

using TestUVs = std::array<std::array<std::uint16_t, s_TexcoordComponents>, TestMDLMainVertices>;

static void PatchTexcoords(TestMDLFile& file, std::uint32_t commands, const TestUVs& coords)
{
    //A command point holds its vertex and normal indices, then its texture coordinates.
    constexpr std::uint32_t PointIndexFields = 2;
    constexpr std::uint32_t TexcoordOffset   = PointIndexFields * sizeof(std::int16_t);
    for (std::uint32_t i = 0; i < coords.size(); ++i)
    {
        const auto offset = commands + TestMDLCommandCountBytes + i * TestMDLCommandPointBytes + TexcoordOffset;
        PatchUInt16(file.bytes, offset, coords[i][0]);
        PatchUInt16(file.bytes, offset + sizeof(std::uint16_t), coords[i][1]);
    }
}

//The strip and fan share a point at UV (1, 1). A half turn of the fan's chart reverses both derivatives
//without changing the tangent sign. Averaging the two directions would erase both.
static void TestOpposingTangents()
{
    constexpr TestUVs StripChart{{{1, 1}, {2, 1}, {1, 2}, {2, 2}}};
    constexpr TestUVs HalfTurnFanChart{{{1, 1}, {0, 1}, {1, 0}, {0, 0}}};

    auto       file = MakeTestMDL();
    const auto fan  = GoldSrcRender::ReadUInt32(file.bytes.data(), file.meshes + TestMDLMeshBytes + TestMDLMeshCommandsOffset);
    PatchTexcoords(file, file.mainCommands, StripChart);
    PatchTexcoords(file, fan, HalfTurnFanChart);

    const auto  package    = ReadPackage(ConvertModel(file.bytes), "mdl_opposing.glb");
    const auto& primitives = package.document.gltf.at("meshes")[0].at("primitives");
    for (std::size_t i = 0; i < primitives.size(); ++i)
    {
        const auto& primitive = primitives[i];
        const auto  indices   = ReadIndices(package.document, primitive.at("indices").get<int>());
        const auto  tangents  = ReadFloats(package.document, primitive.at("attributes").at("TANGENT").get<int>(), s_TangentComponents);
        const auto  offset    = indices.front() * s_TangentComponents;
        const bool  bStrip    = i == 0;
        Require((bStrip ? s_IncreasingU : s_DecreasingU) == tangents[offset], "opposing U directions stay separate");
        Require(s_RightHanded == tangents[offset + s_HandednessComponent], "a half turn keeps the handedness");
    }
}

//Mirror the second triangle of the unit square across the shared UV edge. Its two common corners
//keep their positions, normals and UVs, but must split because their tangent orientation changes.
static void TestMirroredTangents()
{
    constexpr TestUVs     MirroredSquareChart{{{0, 0}, {1, 0}, {0, 1}, {0, 0}}};
    constexpr std::size_t StripTriangles = 2;

    auto file = MakeTestMDL();
    PatchTexcoords(file, file.mainCommands, MirroredSquareChart);

    const auto  package   = ReadPackage(ConvertModel(file.bytes), "mdl_mirrored.glb");
    const auto& primitive = package.document.gltf.at("meshes")[0].at("primitives")[0];
    const auto  indices   = ReadIndices(package.document, primitive.at("indices").get<int>());
    const auto  tangents  = ReadFloats(package.document, primitive.at("attributes").at("TANGENT").get<int>(), s_TangentComponents);

    Require(StripTriangles * s_TriangleVertices == indices.size(), "two triangles of the mirrored strip");
    for (std::size_t i = 0; i < indices.size(); ++i)
    {
        const auto offset    = indices[i] * s_TangentComponents;
        const bool bMirrored = i >= s_TriangleVertices;
        const Vec3 tangent{tangents[offset], tangents[offset + 1], tangents[offset + 2]};
        Require(SamePosition(bMirrored ? Vec3{0, -1, 0} : Vec3{1, 0, 0}, tangent), "tangent follows increasing U");
        Require((bMirrored ? s_LeftHanded : s_RightHanded) == tangents[offset + s_HandednessComponent], "consistent orientation on either side of a mirrored seam");
    }
}

//The oracle follows the bone mapping of the extras rather than assuming joint slots: reordering the skin's joints, with
//the inverse bind matrices, JOINTS_0 and the mapping, keeps the package valid; reordering the joints alone does not.
static void TestJointMapping()
{
    const auto file    = MakePosedTestMDL();
    const auto source  = ReadSourceModel(file.bytes);
    const auto package = ReadPackage(ConvertModel(file.bytes), "mdl_joint_mapping.glb");

    auto        reordered = package.document;
    auto&       skin      = reordered.gltf["skins"][0];
    const auto  ibm       = skin["inverseBindMatrices"].get<int>();
    std::size_t ibmBytes{};
    auto*       pIBM = const_cast<std::uint8_t*>(ViewBytes(reordered, reordered.gltf["accessors"][ibm]["bufferView"].get<int>(), ibmBytes));

    //Swap joints 0 and 1 everywhere.
    std::swap(skin["joints"][0], skin["joints"][1]);
    std::swap_ranges(pIBM, pIBM + s_MatrixElements * sizeof(float), pIBM + s_MatrixElements * sizeof(float));

    Require(!MatchesSourceModel(reordered, source), "the oracle notices joints that no longer match the mapping");

    for (auto& bone : reordered.gltf["asset"]["extras"]["goldsrc"]["skeleton"]["bones"])
        bone["joint"] = 1 - bone["joint"].get<int>();

    //The primitives of a mesh share their JOINTS_0 accessor.
    std::set<int> jointAccessors;

    for (const auto& mesh : reordered.gltf["meshes"])
    {
        for (const auto& primitive : mesh["primitives"])
            jointAccessors.insert(primitive["attributes"]["JOINTS_0"].get<int>());
    }

    for (const auto index : jointAccessors)
    {
        std::size_t bytes{};
        const auto& accessor = reordered.gltf["accessors"][index];
        auto*       pJoints  = const_cast<std::uint8_t*>(ViewBytes(reordered, accessor["bufferView"].get<int>(), bytes));

        for (std::size_t i = 0; i < accessor["count"].get<std::size_t>(); ++i)
            pJoints[i * s_InfluenceComponents] = static_cast<std::uint8_t>(1 - pJoints[i * s_InfluenceComponents]);
    }

    Require(MatchesSourceModel(reordered, source), "reordered joints with their mapping still reproduce the model");

    //Swap bone nodes independently of joint order. The source bone and the joint slots stay the same.
    auto&      nodes  = reordered.gltf["nodes"];
    auto&      bones  = reordered.gltf["asset"]["extras"]["goldsrc"]["skeleton"]["bones"];
    const auto first  = bones[0]["node"].get<int>();
    const auto second = bones[1]["node"].get<int>();
    std::swap(nodes[first], nodes[second]);
    for (auto& node : nodes)
    {
        if (node.contains("children"))
        {
            for (auto& child : node["children"])
            {
                if (child == first || child == second)
                    child = child == first ? second : first;
            }
        }
    }
    std::swap(skin["joints"][0], skin["joints"][1]);
    Require(!MatchesSourceModel(reordered, source), "stale bone node mapping");
    std::swap(bones[0]["node"], bones[1]["node"]);
    Require(MatchesSourceModel(reordered, source), "node order is independent of joint and bone order");
}

//The package: the render asset, then the manifest beside its directory, which names it and records the digests of the
//sources, the skeleton and the render asset, as the summary and the GLB's extras do.
static void TestPackage()
{
    //Equal points of meshes drawing textures of one size merge.
    auto file = MakePosedTestMDL();
    PatchTextureName(file, 1, s_PlainTextureName);

    const auto run     = ConvertModel(file.bytes);
    const auto package = ReadPackage(run, "mdl_package.glb");

    const auto& manifest = package.manifest;
    const auto& goldsrc  = package.Goldsrc();
    const auto& summary  = run.summary;

    GoldSrcRender::MDLAssetView asset;
    asset.pFile     = file.bytes.data();
    asset.fileBytes = static_cast<std::uint32_t>(file.bytes.size());

    GoldSrcRender::MDLSkeleton skeleton;
    Require(GoldSrcRender::Succeeded(GoldSrcRender::BuildMDLSkeleton(asset, skeleton)), "build the test skeleton");

    CSHA256    signatureHash;
    const auto signature = GoldSrcRender::SerializeMDLSkeletonSignature(skeleton);
    signatureHash.Update(signature.data(), signature.size());
    const auto skeletonSignature = signatureHash.FinishHex();

    Require(manifest["schemaVersion"] == StudioManifestSchemaVersion && manifest["assetType"] == "studio" && manifest["animationSource"] == "originalMDL", "manifest kind");
    Require(manifest["sourceModel"] == s_TestSourceModel && manifest["renderAsset"] == s_TestManifestGLB, "manifest paths, the render asset relative to the manifest");
    Require(manifest["sourceMDLSHA256"] == HashBytes(file.bytes) && manifest["sourceTextureMDLSHA256"].is_null(), "manifest source digests");
    Require(manifest["renderAssetSHA256"] == HashBytes(run.files[0].bytes) && manifest["renderAssetSHA256"] == summary.szRenderAssetHash, "manifest render asset digest");
    Require(manifest["skeletonSignature"] == skeletonSignature && summary.szSkeletonSignature == skeletonSignature && goldsrc["skeleton"]["signature"] == skeletonSignature, "skeleton signature everywhere");
    Require(goldsrc["skeleton"]["signatureVersion"] == GoldSrcRender::MDLSkeletonSignatureVersion, "skeleton signature version");
    Require(manifest["cacheKey"] == summary.szCacheKey && goldsrc["cacheKey"] == summary.szCacheKey, "cache key everywhere");
    Require(manifest["converterVersion"] == StudioConverterVersion && manifest["studioExtrasSchemaVersion"] == StudioExtrasSchemaVersion, "manifest versions");
    Require(manifest["unitScale"] == 1.0 && manifest["coordinateSystem"] == "GoldSrc_Z_UP", "manifest coordinates");

    Require(summary.converterVersion == StudioConverterVersion && summary.extrasSchemaVersion == StudioExtrasSchemaVersion, "summary versions");
    Require(std::strlen(summary.szSourceHash) == s_TestSHA256HexLength && summary.szSourceHash == HashBytes(file.bytes) && !*summary.szTextureModelHash, "summary digests");
    Require(goldsrc["sourceHash"] == summary.szSourceHash && !goldsrc.contains("textureModelHash") && goldsrc["sourceModel"] == s_TestSourceModel, "extras sources");
    Require(goldsrc["schemaVersion"] == StudioExtrasSchemaVersion && goldsrc["assetType"] == "studio" && goldsrc["sourceFormat"] == "MDL10", "extras kind");

    //The GLB holds no value computed after it: not its own digest.
    const std::string glbText(run.files[0].bytes.begin(), run.files[0].bytes.end());
    Require(glbText.find(summary.szRenderAssetHash) == std::string::npos, "the GLB does not hold its own digest");

    const auto& statistics = summary.statistics;
    Require(statistics.boneCount == TestMDLBoneCount && statistics.bodyPartCount == TestMDLBodyPartCount && statistics.submodelCount == TestMDLSubmodelCount, "statistics of the records");
    Require(statistics.meshCount == TestMDLMeshCount && statistics.primitiveCount == TestMDLMeshCount && statistics.emptySubmodelCount == 1, "statistics of the meshes");
    Require(statistics.textureCount == TestMDLTextureCount && statistics.skinFamilyCount == TestMDLSkinFamilyCount && statistics.undrawnMeshCount == 0, "statistics of the textures");
    Require(statistics.sourceVertexCount == TestMDLMainVertices * 2 + TestMDLHeadVertices && statistics.vertexCount < statistics.sourceVertexCount, "points of the commands, merged");

    //Path separators are normalized and the case kept.
    TestRequest request;
    request.pModel            = &file.bytes;
    request.szSourceModelPath = "Models\\Test\\Test_Model.MDL";

    const auto cased = ConvertModel(request);
    Require(cased.summary.error == ConversionError::None && cased.files[0].path == "Models/Test/Test_Model/Test_Model.glb" && cased.files[1].path == "Models/Test/Test_Model.manifest.json", "the package keeps the case of the source path");

    //A model at the root of the game directory.
    request.szSourceModelPath = "rooted.mdl";
    const auto rooted         = ConvertModel(request);
    Require(rooted.summary.error == ConversionError::None && rooted.files[0].path == "rooted/rooted.glb" && rooted.files[1].path == "rooted.manifest.json", "a package at the root");

    //The source model path is in the GLB, so it is part of the cache key.
    Require(std::string(rooted.summary.szCacheKey) != summary.szCacheKey && std::string(cased.summary.szCacheKey) != summary.szCacheKey, "the source model path is part of the cache key");
}

//Every bodypart and submodel is in the extras, with its mesh, node and primitives: a submodel without triangles has
//none. Default shows each bodypart's first submodel, AllVariants every submodel.
static void TestBodyPartsAndScenes()
{
    auto file = MakeTestMDL();

    const auto  package   = ReadPackage(ConvertModel(file.bytes), "mdl_bodyparts.glb");
    const auto& goldsrc   = package.Goldsrc();
    const auto& bodyParts = goldsrc["bodyParts"];

    Require(bodyParts.size() == TestMDLBodyPartCount && bodyParts[0]["name"] == "body" && bodyParts[0]["base"] == TestMDLBodyBase && bodyParts[1]["base"] == TestMDLHeadBase, "bodypart records");
    Require(bodyParts[0]["submodels"].size() == TestMDLBodySubmodels && bodyParts[1]["submodels"].size() == TestMDLHeadSubmodels, "submodel records");

    const auto& main  = bodyParts[0]["submodels"][0];
    const auto& blank = bodyParts[0]["submodels"][1];
    const auto& head  = bodyParts[1]["submodels"][0];

    Require(main["name"] == "main" && main["primitives"].size() == 2 && main["primitives"][1]["sourceMesh"] == 1 && main["primitives"][1]["skinRef"] == 1, "primitive records");
    Require(blank["name"] == "blank" && blank["mesh"] == -1 && blank["node"] == -1 && blank["primitives"] == json::array(), "a submodel without triangles");

    const auto& gltf = package.document.gltf;
    Require(gltf["nodes"][main["node"].get<int>()]["mesh"] == main["mesh"] && gltf["meshes"][main["mesh"].get<int>()]["name"] == "main", "submodel nodes and meshes");

    const auto root = goldsrc["skeleton"]["rootNode"];
    Require(gltf["scene"] == s_DefaultScene && goldsrc["scenes"]["default"] == s_DefaultScene && goldsrc["scenes"]["allVariants"] == s_AllVariantsScene, "scenes");
    Require(gltf["scenes"][s_DefaultScene]["nodes"] == json::array({root, main["node"], head["node"]}), "Default shows the first submodels");

    //The blank submodel made a copy of the main one: a second variant, only in AllVariants.
    std::copy_n(file.bytes.begin() + file.submodels + TestMDLNameBytes, TestMDLSubmodelBytes - TestMDLNameBytes, file.bytes.begin() + file.submodels + TestMDLSubmodelBytes + TestMDLNameBytes);

    const auto  variants = ReadPackage(ConvertModel(file.bytes), "mdl_variants.glb");
    const auto& copy     = variants.Goldsrc()["bodyParts"][0]["submodels"][1];
    const auto& scenes   = variants.document.gltf["scenes"];

    Require(copy["node"] != -1 && copy["mesh"] != variants.Goldsrc()["bodyParts"][0]["submodels"][0]["mesh"], "every variant has a mesh of its own");
    Require(scenes[s_DefaultScene]["nodes"].size() == TestMDLBodyPartCount + 1 && scenes[s_AllVariantsScene]["nodes"].size() == TestMDLSubmodelCount + 1, "AllVariants shows every submodel");
    Require(MatchesSourceModel(variants.document, ReadSourceModel(file.bytes)), "the variants reproduce the model");
}

//The texels of image imageIndex of the document, decoded to channels channels.
static std::vector<std::uint8_t> DecodeImage(const Document& document, int imageIndex, int channels, int& width, int& height)
{
    const auto& image = document.gltf["images"][imageIndex];

    std::size_t bytes{};
    const auto* pPNG = ViewBytes(document, image["bufferView"].get<int>(), bytes);

    auto png = DecodeTestPNG(pPNG, bytes, static_cast<std::size_t>(channels));
    Require(!png.texels.empty(), "the image decodes");

    width  = png.width;
    height = png.height;

    return std::move(png.texels);
}

//The RGBA8 texels of the base color image of material, with its size.
static std::vector<std::uint8_t> DecodeBaseColor(const Document& document, const json& material, int& width, int& height)
{
    const auto& texture = document.gltf["textures"][material["pbrMetallicRoughness"]["baseColorTexture"]["index"].get<int>()];

    return DecodeImage(document, texture["source"].get<int>(), static_cast<int>(GoldSrcRender::RGBABytes), width, height);
}

//A material per texture with its embedded image, as GoldSrc shows its palette indices, and the skin families as
//stored. Primitives draw the first family's texture, with texture coordinates normalized by its size.
static void TestMaterials()
{
    auto file = MakePlainTestMDL();

    //Texture 0: palette index 1 at its first texel, index 255 at its second, masked, double sided and unmipmapped.
    //Texture 1, not masked: index 255 at its first texel.
    constexpr std::uint8_t                                    s_TestIndex = 1;
    constexpr std::array<std::uint8_t, s_TestPaletteChannels> s_TestColor{10, 20, 30};

    const auto pixels     = TestMDLTextureSize * TestMDLTextureSize;
    const auto palette    = file.textureData + pixels;
    const auto plainData  = file.textureData + pixels + TestMDLPaletteBytes;
    const auto plainColor = plainData + pixels + s_TestMaskedIndex * s_TestPaletteChannels;

    file.bytes[file.textureData]     = s_TestIndex;
    file.bytes[file.textureData + 1] = s_TestMaskedIndex;
    file.bytes[plainData]            = s_TestMaskedIndex;
    std::copy(s_TestColor.begin(), s_TestColor.end(), file.bytes.begin() + palette + s_TestIndex * s_TestPaletteChannels);
    std::copy(s_TestColor.begin(), s_TestColor.end(), file.bytes.begin() + plainColor);
    PatchUInt32(file.bytes, file.textures + s_TextureFlagsOffset, MDLTextureMasked | MDLTextureDoubleFace | MDLTextureNoMips);

    const auto  package  = ReadPackage(ConvertModel(file.bytes), "mdl_materials.glb");
    const auto& gltf     = package.document.gltf;
    const auto& textures = package.Goldsrc()["textures"];

    Require(textures.size() == TestMDLTextureCount && textures[0]["name"] == "skin_a" && textures[1]["name"] == s_PlainTextureName && textures[1]["flags"] == MDLTextureFlatShade, "texture records");
    Require(textures[0]["width"] == TestMDLTextureSize && textures[0]["height"] == TestMDLTextureSize, "texture sizes");
    Require(package.Goldsrc()["skinFamilies"] == json::array({json::array({0, 1}), json::array({1, 0})}), "skin families as stored");

    const auto& masked = gltf["materials"][textures[0]["material"].get<int>()];
    const auto& plain  = gltf["materials"][textures[1]["material"].get<int>()];

    Require(masked["alphaMode"] == "MASK" && masked.value("alphaCutoff", s_TestAlphaCutoff) == s_TestAlphaCutoff && masked["doubleSided"] == true, "masked, double sided material");
    Require(!plain.contains("alphaMode") && !plain.contains("doubleSided"), "opaque, single sided material");
    //glTF's defaults, 0.5 for the cutoff and 1 for the roughness, may be left out.
    Require(plain["pbrMetallicRoughness"]["metallicFactor"] == 0 && plain["pbrMetallicRoughness"].value("roughnessFactor", 1.0) == 1 && plain["extras"]["goldsrc"]["textureIndex"] == 1, "material values");

    const auto& maskedTexture = gltf["textures"][masked["pbrMetallicRoughness"]["baseColorTexture"]["index"].get<int>()];
    const auto& plainTexture  = gltf["textures"][plain["pbrMetallicRoughness"]["baseColorTexture"]["index"].get<int>()];
    const auto& unmipmapped   = gltf["samplers"][maskedTexture["sampler"].get<int>()];
    const auto& mipmapped     = gltf["samplers"][plainTexture["sampler"].get<int>()];

    Require(unmipmapped["minFilter"] == s_FilterLinear && mipmapped["minFilter"] == s_FilterLinearMipmaps && mipmapped["wrapS"] == s_WrapRepeat && mipmapped["wrapT"] == s_WrapRepeat, "samplers");

    //The image as GoldSrc shows it: palette colors, opaque, index 255 of a masked texture transparent.
    int        width{}, height{};
    const auto texels = DecodeBaseColor(package.document, masked, width, height);
    Require(width == static_cast<int>(TestMDLTextureSize) && height == static_cast<int>(TestMDLTextureSize), "the image has the texture's size");

    Require(std::equal(s_TestColor.begin(), s_TestColor.end(), texels.begin()) && texels[s_TestPaletteChannels] == std::numeric_limits<std::uint8_t>::max(), "palette color, opaque");
    Require(std::all_of(texels.begin() + GoldSrcRender::RGBABytes, texels.begin() + 2 * GoldSrcRender::RGBABytes, [](std::uint8_t value) { return value == 0; }), "index 255 of a masked texture is transparent black");

    const auto plainTexels = DecodeBaseColor(package.document, plain, width, height);
    Require(std::equal(s_TestColor.begin(), s_TestColor.end(), plainTexels.begin()) && plainTexels[s_TestPaletteChannels] == std::numeric_limits<std::uint8_t>::max(), "index 255 of a texture that is not masked is its opaque palette color");

    //The main submodel's strip draws texture 0, its fan texture 1; texture coordinates are divided by their size.
    const auto& main      = package.Goldsrc()["bodyParts"][0]["submodels"][0];
    const auto& mesh      = gltf["meshes"][main["mesh"].get<int>()];
    const auto  texcoords = ReadFloats(package.document, mesh["primitives"][0]["attributes"]["TEXCOORD_0"].get<int>(), 2);
    const auto  texels2   = ReadFloats(package.document, mesh["primitives"][0]["attributes"]["_GOLDSRC_TEXEL_UV"].get<int>(), 2);

    Require(mesh["primitives"][0]["material"] == textures[0]["material"] && mesh["primitives"][1]["material"] == textures[1]["material"], "primitives draw the first skin family");

    for (std::size_t i = 0; i < texcoords.size(); ++i)
        Require(texcoords[i] == texels2[i] / TestMDLTextureSize, "texture coordinates normalized by the texture size");

    //s is divided by the width and t by the height.
    constexpr std::uint32_t s_NarrowTextureHeight = TestMDLTextureSize / 2;

    auto narrowFile = MakePlainTestMDL();
    PatchUInt32(narrowFile.bytes, narrowFile.textures + s_TextureHeightOffset, s_NarrowTextureHeight);

    const auto  narrow          = ReadPackage(ConvertModel(narrowFile.bytes), "mdl_narrow_texture.glb");
    const auto& narrowMain      = narrow.Goldsrc()["bodyParts"][0]["submodels"][0];
    const auto& narrowPrimitive = narrow.document.gltf["meshes"][narrowMain["mesh"].get<int>()]["primitives"][0];
    const auto  narrowTexcoords = ReadFloats(narrow.document, narrowPrimitive["attributes"]["TEXCOORD_0"].get<int>(), 2);
    const auto  narrowTexels    = ReadFloats(narrow.document, narrowPrimitive["attributes"]["_GOLDSRC_TEXEL_UV"].get<int>(), 2);

    //The primitives of a submodel share its vertices: only those of the strip, which draws texture 0, are checked.
    for (const auto vertex : ReadIndices(narrow.document, narrowPrimitive["indices"].get<int>()))
    {
        const auto offset = std::size_t(vertex) * 2;
        Require(narrowTexcoords[offset] == narrowTexels[offset] / TestMDLTextureSize && narrowTexcoords[offset + 1] == narrowTexels[offset + 1] / s_NarrowTextureHeight, "texture coordinates normalized by the width and the height");
    }
}

//Skin families as material variants (see SetVariantMappings), and the remap masks of player colors (see
//TestRemapTextures): the extensions, the bytes of a texture's name, the family count without variants, and a remap mask,
//one channel of 8 bits (PNG color type 0, its IHDR's bit depth and color type at these offsets), of which the tests
//check the first texels.
constexpr char          s_VariantsExtension[]  = "KHR_materials_variants";
constexpr char          s_TransformExtension[] = "KHR_texture_transform";
constexpr std::uint32_t s_SingleFamilyCount    = 1;
constexpr int           s_RemapMaskChannels    = 1;
constexpr std::size_t   s_PNGBitDepthOffset    = 24;
constexpr std::uint8_t  s_PNGBitDepth          = 8;
constexpr std::uint8_t  s_PNGGrayscale         = 0;
constexpr std::size_t   s_TestRemapTexels      = 4;
constexpr std::int32_t  s_TestRemapWithoutHigh = 0;

using RemapTexels = std::array<std::uint8_t, s_TestRemapTexels>;
using Texcoord    = std::array<double, s_TexcoordComponents>;

static bool UsesExtension(const json& gltf, const char* szExtension)
{
    const auto used  = gltf.value("extensionsUsed", json::array());
    const auto found = std::find(used.begin(), used.end(), szExtension);

    return found != used.end();
}

constexpr char s_SpecularExtension[] = "KHR_materials_specular";

//Whether the material reflects light diffusely alone.
static bool IsDiffuseMaterial(const json& material)
{
    const auto extensions = material.value("extensions", json::object());

    return extensions.contains(s_SpecularExtension) && extensions[s_SpecularExtension]["specularFactor"] == 0;
}

//The material every skin family draws a primitive with, by its KHR_materials_variants mappings; -1 for a family no
//mapping names, which keeps the primitive's material.
static std::vector<int> ReadVariantMaterials(const json& primitive, std::uint32_t families)
{
    std::vector<int> materials(families, -1);

    for (const auto& mapping : primitive.value("extensions", json::object()).value(s_VariantsExtension, json::object()).value("mappings", json::array()))
    {
        for (const auto& variant : mapping["variants"])
            materials.at(variant.get<std::size_t>()) = mapping["material"].get<int>();
    }

    return materials;
}

//Every skin family is a variant. A primitive maps the families that draw it with another material than its own. A family
//whose texture differs in size from the one that normalizes a primitive's texture coordinates draws a copy of the
//material that scales them by the ratio of the sizes, as GoldSrc divides texel coordinates by the size of the texture
//it draws.
static void TestSkinVariants()
{
    const auto  package    = ReadPackage(ConvertModel(MakePlainTestMDL().bytes), "mdl_variants.glb");
    const auto& gltf       = package.document.gltf;
    const auto& textures   = package.Goldsrc()["textures"];
    const auto  material0  = textures[0]["material"].get<int>();
    const auto  material1  = textures[1]["material"].get<int>();
    const auto& submodel   = package.Goldsrc()["bodyParts"][0]["submodels"][0];
    const auto& primitives = gltf["meshes"][submodel["mesh"].get<int>()]["primitives"];

    const auto variants = json::array({{{"name", "Skin0"}}, {{"name", "Skin1"}}});
    Require(gltf["extensions"][s_VariantsExtension]["variants"] == variants && UsesExtension(gltf, s_VariantsExtension), "a variant per skin family");
    Require(!UsesExtension(gltf, s_TransformExtension) && gltf["materials"].size() == TestMDLTextureCount, "textures of one size need no scaled material");

    //The strip has skin reference 0, the fan 1; the second family swaps the textures (TestMDLSkinRefs). The first family
    //draws the primitives' own materials, which need no mapping.
    Require(primitives[0]["material"] == material0 && ReadVariantMaterials(primitives[0], TestMDLSkinFamilyCount) == std::vector<int>{-1, material1}, "the strip's materials by family");
    Require(primitives[1]["material"] == material1 && ReadVariantMaterials(primitives[1], TestMDLSkinFamilyCount) == std::vector<int>{-1, material0}, "the fan's materials by family");

    //Two plain textures, texture 0 half as high: the strip's coordinates are normalized by texture 0, so the second family
    //samples texture 1 at t scaled by 1/2; the fan's by texture 1, so the second family samples texture 0 at t scaled by
    //2.
    constexpr std::uint32_t s_NarrowTextureHeight = TestMDLTextureSize / 2;
    constexpr Texcoord      s_StripScale{1.0, 0.5};
    constexpr Texcoord      s_FanScale{1.0, 2.0};
    constexpr std::uint32_t s_ScaledMaterialCount = 2;

    auto narrowFile = MakePlainTestMDL();
    PatchUInt32(narrowFile.bytes, narrowFile.textures + s_TextureHeightOffset, s_NarrowTextureHeight);
    PatchUInt32(narrowFile.bytes, narrowFile.textures + TestMDLTextureBytes + s_TextureFlagsOffset, 0);

    const auto  narrow           = ReadPackage(ConvertModel(narrowFile.bytes), "mdl_variants_scaled.glb");
    const auto& narrowGLTF       = narrow.document.gltf;
    const auto& narrowSubmodel   = narrow.Goldsrc()["bodyParts"][0]["submodels"][0];
    const auto& narrowPrimitives = narrowGLTF["meshes"][narrowSubmodel["mesh"].get<int>()]["primitives"];

    Require(UsesExtension(narrowGLTF, s_TransformExtension) && narrowGLTF["materials"].size() == TestMDLTextureCount + s_ScaledMaterialCount, "a scaled material for each texture and scale");

    //The second family's material of a primitive: a copy of its texture's, sampled at scaled coordinates, which are those
    //GoldSrc samples that texture at: its texels divided by the texture's size.
    const auto CheckScaledPrimitive = [&narrow, &narrowGLTF](const json& primitive, std::uint32_t texture, std::uint32_t textureHeight, const Texcoord& expectedScale) {
        const auto  scaledMaterial = ReadVariantMaterials(primitive, TestMDLSkinFamilyCount)[1];
        const auto& material       = narrowGLTF["materials"][scaledMaterial];
        const auto& baseColor      = material["pbrMetallicRoughness"]["baseColorTexture"];
        const auto& original       = narrowGLTF["materials"][texture]["pbrMetallicRoughness"]["baseColorTexture"];
        const auto  scale          = baseColor["extensions"][s_TransformExtension]["scale"].get<Texcoord>();

        Require(baseColor["index"] == original["index"] && scale == expectedScale, "the texture sampled at scaled coordinates");
        Require(material["extras"]["goldsrc"]["textureIndex"] == texture && material["extras"]["goldsrc"]["texcoordScale"] == json(expectedScale), "the scaled material's records");

        const auto texcoords = ReadFloats(narrow.document, primitive["attributes"]["TEXCOORD_0"].get<int>(), s_TexcoordComponents);
        const auto texels    = ReadFloats(narrow.document, primitive["attributes"]["_GOLDSRC_TEXEL_UV"].get<int>(), s_TexcoordComponents);

        for (const auto vertex : ReadIndices(narrow.document, primitive["indices"].get<int>()))
        {
            const auto s = std::size_t(vertex) * s_TexcoordComponents;
            const auto t = s + 1;

            Require(texcoords[s] * scale[0] == texels[s] / TestMDLTextureSize && texcoords[t] * scale[1] == texels[t] / textureHeight, "scaled coordinates sample the second family's texture as GoldSrc");
        }
    };

    CheckScaledPrimitive(narrowPrimitives[0], 1, TestMDLTextureSize, s_StripScale);
    CheckScaledPrimitive(narrowPrimitives[1], 0, s_NarrowTextureHeight, s_FanScale);

    //Families that draw a primitive with the same material need no mappings.
    constexpr std::array<std::int16_t, TestMDLSkinRefCount * TestMDLSkinFamilyCount> s_SameFamilies{0, 1, 0, 1};

    auto sameFile = MakeTestMDL();

    for (std::size_t i = 0; i < s_SameFamilies.size(); ++i)
        PatchUInt16(sameFile.bytes, sameFile.skins + i * sizeof(std::int16_t), static_cast<std::uint16_t>(s_SameFamilies[i]));

    const auto same = ReadPackage(ConvertModel(sameFile.bytes), "mdl_same_families.glb");
    Require(UsesExtension(same.document.gltf, s_VariantsExtension), "two families are two variants");

    for (const auto& primitive : same.document.gltf["meshes"][0]["primitives"])
        Require(!primitive.contains("extensions"), "no mappings when every family draws the same material");

    //One family: no variants.
    auto singleFile = MakeTestMDL();
    PatchUInt32(singleFile.bytes, TestMDLSkinFamilyCountOffset, s_SingleFamilyCount);

    const auto single = ReadPackage(ConvertModel(singleFile.bytes), "mdl_single_family.glb");
    Require(!UsesExtension(single.document.gltf, s_VariantsExtension) && !single.document.gltf.contains("extensions"), "one family has no variants");

    for (const auto& primitive : single.document.gltf["meshes"][0]["primitives"])
        Require(!primitive.contains("extensions"), "no mappings without variants");
}

//Checks a texture's remap record: its entries, and its mask, a PNG image of one 8-bit channel with the texture's size
//whose first texels are expected.
static void CheckRemap(const Document& document, const json& record, std::int32_t low, std::int32_t mid, std::int32_t high, const RemapTexels& expected)
{
    Require(record["low"] == low && record["mid"] == mid && record["high"] == high, "the entries as the name gives them");

    const auto  maskImage = record["mask"].get<int>();
    std::size_t bytes{};
    const auto* pPNG = ViewBytes(document, document.gltf["images"][maskImage]["bufferView"].get<int>(), bytes);

    Require(bytes > s_PNGColorTypeOffset && pPNG[s_PNGBitDepthOffset] == s_PNGBitDepth && pPNG[s_PNGColorTypeOffset] == s_PNGGrayscale, "the mask is one 8-bit channel");

    int        width{};
    int        height{};
    const auto mask = DecodeImage(document, maskImage, s_RemapMaskChannels, width, height);

    Require(width == static_cast<int>(TestMDLTextureSize) && height == static_cast<int>(TestMDLTextureSize), "the mask has the texture's size");
    Require(std::equal(expected.begin(), expected.end(), mask.begin()), "the color that remaps each texel");
}

//Textures a player's colors remap keep which palette entries each color remaps, in a mask of one channel.
static void TestRemapTextures()
{
    //Texture 0 remaps entries 0 to 2 (from -5, clamped) to the top color and 3 to 255 (to 999, clamped) to the bottom
    //color; texture 1, top color only, entries 4 and 5.
    constexpr RemapTexels  s_FirstIndices{0, 3, 255, 2};
    constexpr RemapTexels  s_FirstMask{1, 2, 2, 1};
    constexpr RemapTexels  s_SecondIndices{4, 6, 5, 3};
    constexpr RemapTexels  s_SecondMask{1, 0, 1, 0};
    constexpr std::int32_t s_FirstLow  = -5;
    constexpr std::int32_t s_FirstMid  = 2;
    constexpr std::int32_t s_FirstHigh = 999;
    constexpr std::int32_t s_SecondLow = 4;
    constexpr std::int32_t s_SecondMid = 5;

    const auto pixels     = TestMDLTextureSize * TestMDLTextureSize;
    const auto secondData = pixels + TestMDLPaletteBytes;

    auto file = MakeTestMDL();
    PatchTextureName(file, 0, "Remap1_-05_002_999.bmp");
    PatchTextureName(file, 1, "remapc_004_005.bmp");
    std::copy(s_FirstIndices.begin(), s_FirstIndices.end(), file.bytes.begin() + file.textureData);
    std::copy(s_SecondIndices.begin(), s_SecondIndices.end(), file.bytes.begin() + file.textureData + secondData);

    const auto  package  = ReadPackage(ConvertModel(file.bytes), "mdl_remap.glb");
    const auto& textures = package.Goldsrc()["textures"];

    CheckRemap(package.document, textures[0]["remap"], s_FirstLow, s_FirstMid, s_FirstHigh, s_FirstMask);
    CheckRemap(package.document, textures[1]["remap"], s_SecondLow, s_SecondMid, s_TestRemapWithoutHigh, s_SecondMask);

    //Without high the bottom color remaps nothing, even where mid + 1 to high would hold entry 0.
    constexpr std::int32_t s_NegativeLow = -3;
    constexpr std::int32_t s_NegativeMid = -1;
    constexpr RemapTexels  s_NegativeMask{0, 0, 0, 0};

    auto negativeFile = MakeTestMDL();
    PatchTextureName(negativeFile, 0, "remapc_-03_-01.bmp");
    negativeFile.bytes[negativeFile.textureData] = 0;

    const auto negative = ReadPackage(ConvertModel(negativeFile.bytes), "mdl_remap_negative.glb");
    CheckRemap(negative.document, negative.Goldsrc()["textures"][0]["remap"], s_NegativeLow, s_NegativeMid, s_TestRemapWithoutHigh, s_NegativeMask);

    const auto plain = ReadPackage(ConvertModel(MakeTestMDL().bytes), "mdl_remap_none.glb");
    Require(!plain.Goldsrc()["textures"][0].contains("remap") && !plain.Goldsrc()["textures"][1].contains("remap"), "other textures have no remap");
}

using ChromeTexels = std::array<std::uint8_t, TestMDLTextureSize * TestMDLTextureSize>;

//Converts the plain test model whose first texture has flags and the texels indices, its palette in colors from entry 0, with
//the material file pMaterialFile and the reader of its images, null for none.
template <std::size_t Colors>
static Package ConvertChromeModel(std::uint32_t flags, const ChromeTexels& indices, const std::array<std::array<std::uint8_t, s_TestPaletteChannels>, Colors>& colors, const char* szTextureName = nullptr, const std::string* pMaterialFile = nullptr, IConversionFileReader* pFileReader = nullptr)
{
    auto file = MakePlainTestMDL();
    PatchUInt32(file.bytes, file.textures + s_TextureFlagsOffset, flags);
    std::copy(indices.begin(), indices.end(), file.bytes.begin() + file.textureData);

    for (std::size_t i = 0; i < colors.size(); ++i)
        std::copy(colors[i].begin(), colors[i].end(), file.bytes.begin() + file.textureData + indices.size() + i * s_TestPaletteChannels);

    if (szTextureName)
        PatchTextureName(file, 0, szTextureName);

    TestRequest request;
    request.pModel        = &file.bytes;
    request.pMaterialFile = pMaterialFile;
    request.pFileReader   = pFileReader;

    return ReadPackage(ConvertModel(request), "mdl_chrome.glb");
}

//#3087: a chrome texture becomes metal of its bright color that no highlight washes out, whose one texel every vertex samples,
//which emits half of it where it is fullbright. Textures with a look of their own, and gloves, keep their maps.
static void TestChromeMaterials()
{
    using Color = std::array<std::uint8_t, s_TestPaletteChannels>;

    //A dark gold, a bright one and the painted highlight.
    constexpr std::array<Color, 3> s_Gold{Color{39, 30, 9}, Color{207, 161, 46}, Color{245, 235, 210}};
    constexpr ChromeTexels         s_Texels{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2};
    constexpr double               s_ChromeRoughness = 0.1;
    constexpr double               s_ChromeEmission  = 0.5;
    constexpr auto                 s_ChromeFlags     = MDLTextureChrome | MDLTextureFullbright;

    //The center of the first bright gold texel.
    const auto expectedOffset = json::array({0.625, 0.625});

    const auto GetMaterial = [](const Package& package) {
        return package.document.gltf.at("materials").at(0);
    };
    const auto IsChrome = [&](const Package& package) {
        return GetMaterial(package).at("extras").at("goldsrc").contains("chrome");
    };

    const auto  package  = ConvertChromeModel(s_ChromeFlags, s_Texels, s_Gold);
    const auto  material = GetMaterial(package);
    const auto& pbr      = material.at("pbrMetallicRoughness");
    const auto& goldsrc  = material.at("extras").at("goldsrc");

    //glTF's defaults, 1 for the metallic factor and white for the color, may be left out.
    Require(pbr.value("metallicFactor", 1.0) == 1 && pbr.at("roughnessFactor") == s_ChromeRoughness && !pbr.contains("baseColorFactor"), "chrome is smooth metal in the color of its texture");
    Require(material.at("emissiveTexture") == pbr.at("baseColorTexture") && material.at("emissiveFactor") == json::array({s_ChromeEmission, s_ChromeEmission, s_ChromeEmission}), "fullbright chrome emits half of its color");
    Require(goldsrc.at("chrome") == true && goldsrc.at("flags") == s_ChromeFlags, "the extras mark chrome and keep its flags");

    const auto GetTransform = [&](const Package& converted) {
        return GetMaterial(converted).at("pbrMetallicRoughness").at("baseColorTexture").at("extensions").at("KHR_texture_transform");
    };

    const auto transform = GetTransform(package);
    Require(transform.at("scale") == json::array({0, 0}) && transform.at("offset") == expectedOffset, "every vertex samples the bright texel without highlight");

    const auto lit = GetMaterial(ConvertChromeModel(MDLTextureChrome, s_Texels, s_Gold));
    Require(!lit.contains("emissiveTexture") && !lit.contains("emissiveFactor"), "other chrome emits nothing");

    //An image in gray has no color to tell highlights by: its brighter texels give the color, and black chrome has one too.
    constexpr std::array<Color, 3> s_Gray{Color{20, 20, 20}, Color{200, 200, 200}, Color{90, 90, 90}};
    Require(GetTransform(ConvertChromeModel(MDLTextureChrome, s_Texels, s_Gray)).at("offset") == expectedOffset, "gray chrome is metal of its brighter color");
    constexpr std::array<Color, 1> s_Black{};
    Require(IsChrome(ConvertChromeModel(MDLTextureChrome, ChromeTexels{}, s_Black)), "black chrome is metal");

    //A saturation of exactly 0.9 times the median is no highlight: 0.72 of the brighter color, the last 7 texels, to 0.8.
    constexpr std::array<Color, 2> s_Threshold{Color{100, 20, 20}, Color{200, 56, 56}};
    constexpr ChromeTexels         s_ThresholdTexels{0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1};
    Require(GetTransform(ConvertChromeModel(MDLTextureChrome, s_ThresholdTexels, s_Threshold)).at("offset") == json::array({0.375, 0.625}), "the threshold of highlights is exact");

    //A player's colors remap entry 1 alone, neither the brightest nor the most common one. Entries that no texel uses do not count.
    constexpr std::array<Color, 3> s_Remapped{Color{60, 10, 10}, Color{90, 15, 15}, Color{240, 40, 40}};
    Require(GetTransform(ConvertChromeModel(MDLTextureChrome, s_Texels, s_Remapped, "remapc_001_001.bmp")).at("offset") == expectedOffset, "the metal takes a color that a player's colors remap");
    Require(GetTransform(ConvertChromeModel(MDLTextureChrome, s_Texels, s_Gold, "remapc_100_110.bmp")).at("offset") == expectedOffset, "without remapped texels the others count");

    for (const auto other : {MDLTextureAdditive, MDLTextureAlpha, MDLTextureMasked, MDLTextureCelshade})
        Require(!IsChrome(ConvertChromeModel(MDLTextureChrome | other, s_Texels, s_Gold)), "blended, masked and cel shaded chrome keeps its maps");

    Require(!IsChrome(ConvertChromeModel(MDLTextureFullbright, s_Texels, s_Gold)), "other textures are no chrome");
    Require(!IsChrome(ConvertChromeModel(MDLTextureChrome, s_Texels, s_Gold, "Packed_D0_N1")), "a packed texture holds maps of its own");
    Require(!IsChrome(ConvertChromeModel(MDLTextureChrome, s_Texels, s_Gold, "RubbergloveCHROME.bmp")), "the chrome of a glove is no metal");

    //A material file that only names the texture leaves it chrome; its base specular tells how it reflects, and clearing the
    //flag makes it an ordinary texture.
    const std::string entity   = "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_a\"\n";
    const std::string named    = entity + "\"flags\" \"STUDIO_NF_DOUBLE_FACE\"\n}\n";
    const std::string specular = entity + "\"base_specular\" \"1 2\"\n}\n";
    const std::string cleared  = entity + "\"flags\" \"-STUDIO_NF_CHROME\"\n}\n";

    const auto doubleSided = ConvertChromeModel(MDLTextureChrome, s_Texels, s_Gold, nullptr, &named);
    Require(IsChrome(doubleSided) && GetMaterial(doubleSided).at("doubleSided") == true, "chrome takes the sides the material file gives it");
    Require(!IsChrome(ConvertChromeModel(MDLTextureChrome, s_Texels, s_Gold, nullptr, &specular)), "a base specular keeps the maps");
    Require(!IsChrome(ConvertChromeModel(MDLTextureChrome, s_Texels, s_Gold, nullptr, &cleared)), "clearing the flag makes an ordinary texture");
}

//A main model without textures takes its T.mdl's; without one it is converted untextured, which is reported.
static void TestTextureModel()
{
    const auto model    = MakeTestMDL(TestMDLParts::Model);
    const auto textures = MakeTestMDL(TestMDLParts::Textures);

    TestRequest request;
    request.pModel        = &model.bytes;
    request.pTextureModel = &textures.bytes;

    const auto run     = ConvertModel(request);
    const auto package = ReadPackage(run, "mdl_texture_model.glb");

    Require(package.Goldsrc()["textures"].size() == TestMDLTextureCount && run.summary.statistics.textureCount == TestMDLTextureCount, "the T.mdl's textures");
    Require(package.manifest["sourceTextureMDLSHA256"] == HashBytes(textures.bytes) && run.summary.szTextureModelHash == HashBytes(textures.bytes), "the T.mdl's digest");
    Require(package.Goldsrc()["textureModelHash"] == HashBytes(textures.bytes), "the T.mdl's digest in the extras");
    Require(MatchesSourceModel(package.document, ReadSourceModel(model.bytes, &textures.bytes)), "the package reproduces the split model");

    const auto untextured = ConvertModel(model.bytes);
    const auto bare       = ReadPackage(untextured, "mdl_untextured.glb");

    Require(HasDiagnostic(untextured, DiagnosticCode::MissingTextureModel) && HasDiagnostic(untextured, DiagnosticCode::UndrawnMesh), "a missing T.mdl is reported");
    Require(untextured.summary.statistics.undrawnMeshCount == TestMDLMeshCount && bare.Goldsrc()["textures"] == json::array() && bare.Goldsrc()["skinFamilies"] == json::array(), "every mesh undrawn; no textures and no skin families, as empty arrays");
    Require(untextured.summary.szCacheKey != std::string(run.summary.szCacheKey), "the T.mdl is part of the cache key");

    for (const auto& mesh : bare.document.gltf["meshes"])
    {
        for (const auto& primitive : mesh["primitives"])
            Require(!primitive.contains("material"), "undrawn meshes have no material");
    }

    //A T.mdl beside a model with textures of its own, which the engine does not load, and a T.mdl alone.
    const auto complete = MakeTestMDL();

    request.pModel = &complete.bytes;
    Require(ConvertModel(request).summary.error == ConversionError::InvalidRequest, "a T.mdl for a textured model is rejected");

    request.pModel        = &textures.bytes;
    request.pTextureModel = nullptr;
    Require(ConvertModel(request).summary.error == ConversionError::InvalidRequest, "a T.mdl is not a main model");
}

//The corners of a square of two triangles, extent from its center to its sides, height above the origin: a sheet.
static std::vector<Vector3> MakeSheet(float extent, float height)
{
    return {{-extent, -extent, height}, {extent, extent, height}, {extent, -extent, height}, {-extent, -extent, height}, {-extent, extent, height}, {extent, extent, height}};
}

static std::vector<Vector3> JoinCorners(std::vector<Vector3> corners, const std::vector<Vector3>& others)
{
    corners.insert(corners.end(), others.begin(), others.end());

    return corners;
}

//The names of the materials a conversion of model marks, whose mark is always true.
static std::set<std::string> FindDoubleSidedOccluders(const std::vector<std::uint8_t>& model, const char* szSourceModelPath)
{
    TestRequest request;
    request.pModel            = &model;
    request.szSourceModelPath = szSourceModelPath;

    const auto run = ConvertModel(request);
    Require(run.summary.error == ConversionError::None && !run.files.empty(), "the model converts");

    const auto            document = ParseGLB(run.files.front().bytes);
    std::set<std::string> names;

    for (const auto& material : document.gltf["materials"])
    {
        const auto& goldsrc = material["extras"]["goldsrc"];

        if (!goldsrc.contains("doubleSidedOcclusion"))
            continue;

        Require(goldsrc["doubleSidedOcclusion"] == true && !material.value("doubleSided", false), "a marked material still draws one side");
        names.insert(material["name"].get<std::string>());
    }

    return names;
}

//The opaque, single sided materials of the closed surfaces of a player or a carried weapon occlude light with both faces:
//those of a cube, also one whose sides two textures share, or whose few triangles in a sheet are lost among it, but not
//those of a sheet or of a cube with too large a sheet beside it, nor materials that are not opaque or draw both sides.
static void TestDoubleSidedOcclusion()
{
    constexpr float BodyExtent   = 10;
    constexpr float SplitExtent  = 8;
    constexpr float MixedExtent  = 6;
    constexpr float MostlyExtent = 4;
    constexpr float InnerExtent  = 3;
    constexpr float OtherExtent  = 2;
    constexpr float SheetHeight  = 20;
    constexpr float SheetStep    = 1;

    //The halves of a cube, one beside the other by less than the distance that joins corners.
    constexpr float SeamWidth = 0.0006f;

    auto       split = TestMDLCube(SplitExtent, false);
    const auto half  = split.begin() + static_cast<std::ptrdiff_t>(split.size() / 2);

    for (auto corner = half; corner != split.end(); ++corner)
        corner->x -= SeamWidth;

    //Two triangles whose corners lie on a line, which show from no side.
    const std::vector<Vector3> lines = {{0, 0, -SheetHeight}, {1, 0, -SheetHeight}, {3, 0, -SheetHeight}, {0, 1, -SheetHeight}, {1, 1, -SheetHeight}, {3, 1, -SheetHeight}};
    const auto                 body  = JoinCorners(TestMDLCube(BodyExtent, false), lines);

    //A sheet of 2 triangles beside a cube of 12 is a seventh of them, beside two cubes a thirteenth.
    const auto mixed  = JoinCorners(TestMDLCube(MixedExtent, false), MakeSheet(OtherExtent, SheetHeight + SheetStep));
    const auto mostly = JoinCorners(JoinCorners(TestMDLCube(MostlyExtent, false), TestMDLCube(InnerExtent, false)), MakeSheet(OtherExtent, SheetHeight + 2 * SheetStep));

    TestMDLGeometry geometry;
    geometry.textures = {{"body.bmp", 0, false}, {"upper.bmp", 0, false}, {"lower.bmp", 0, false}, {"eyes.bmp", 0, false}, {"mixed.bmp", 0, false}, {"mostly.bmp", 0, false}, {"masked.bmp", MDLTextureMasked, false}, {"alpha.bmp", MDLTextureAlpha, false}, {"additive.bmp", MDLTextureAdditive, false}, {"cape.bmp", MDLTextureDoubleFace, false}, {"skin2.bmp", 0, false}};

    TestMDLMeshes meshes = {
        {body, 0},
        {{split.begin(), half}, 1},
        {{half, split.end()}, 2},
        {MakeSheet(OtherExtent, SheetHeight), 3},
        {mixed, 4},
        {mostly, 5}};

    //Cubes of their own, inside the others.
    constexpr std::int32_t FirstOtherTexture = 6;
    constexpr std::int32_t OtherTextures     = 4;

    for (std::int32_t i = 0; i < OtherTextures; ++i)
        meshes.push_back({TestMDLCube(OtherExtent - static_cast<float>(i) / OtherTextures, false), FirstOtherTexture + i});

    //The second skin family draws the body with another texture of another size, by a scaled material.
    constexpr std::uint32_t WideTextureIndex = 10;
    geometry.bodyParts                       = {{meshes}};
    geometry.skinFamilies                    = {{0, 1, 2, 3, 4, 5, 6, 7, 8, 9}, {WideTextureIndex, 1, 2, 3, 4, 5, 6, 7, 8, 9}};

    auto       file     = MakeTestMDLGeometry(geometry);
    const auto textures = ReadUInt32(file, TestMDLTextureIndexOffset);
    PatchUInt32(file, textures + WideTextureIndex * TestMDLTextureBytes + s_TextureHeightOffset, TestMDLTextureSize / 2);

    const auto marked = FindDoubleSidedOccluders(file, "models/player/test/Test.mdl");

    const std::set<std::string> expected = {"body.bmp", "upper.bmp", "lower.bmp", "mostly.bmp", "skin2.bmp", "skin2.bmp@4x4"};
    Require(expected == marked, "the closed, opaque, single sided materials of a player are marked");

    for (const auto* szPath : {"models/player.mdl", "Models/Player/test.mdl", "models/P_test.mdl", "models/custom/p_test.mdl"})
        Require(expected == FindDoubleSidedOccluders(file, szPath), "a first person body holds the model");

    for (const auto* szPath : {"models/test.mdl", "models/v_test.mdl", "models/w_test.mdl", "models/players/test.mdl", "models/cap_test.mdl"})
        Require(FindDoubleSidedOccluders(file, szPath).empty(), "no first person body holds the model");
}

//An outline shell, the second mesh of a model with one submodel, leaves only its record.
static void TestOutlineShells()
{
    constexpr float BodyExtent  = 10;
    constexpr float ShellExtent = 10.1f;

    TestMDLGeometry geometry;
    geometry.bodyParts    = {{{{TestMDLCube(BodyExtent, false), 0}, {TestMDLCube(ShellExtent, true), 1}, {TestMDLCube(BodyExtent / 2, false), 0}}}};
    geometry.textures     = {{"body.bmp", 0, false}, {"outline.bmp", 0, true}};
    geometry.skinFamilies = {{0, 1}};

    const auto  file     = MakeTestMDLGeometry(geometry);
    const auto  package  = ReadPackage(ConvertModel(file), "mdl_outline_shell.glb");
    const auto& gltf     = package.document.gltf;
    const auto& submodel = package.Goldsrc()["bodyParts"][0]["submodels"][0];
    const auto& records  = submodel["primitives"];

    Require(records.size() == 3 && gltf["meshes"][submodel["mesh"].get<int>()]["primitives"].size() == 2, "a shell has no primitive");
    Require(records[1]["primitive"] == -1 && records[1]["outlineShell"] == true && records[1]["skinRef"] == 1, "a shell keeps its record");
    Require(records[2]["primitive"] == 1 && !records[0].contains("outlineShell") && !records[2].contains("outlineShell"), "the other meshes keep their primitives");
    Require(gltf["materials"].size() == 2, "the material of a shell is kept");
    Require(MatchesSourceModel(package.document, ReadSourceModel(file)), "the package matches the source model without its shell");
}

static void TestDiagnostics()
{
    //A mesh whose skin reference names no texture: kept, without material, and reported.
    auto undrawn = MakeTestMDL();
    PatchUInt32(undrawn.bytes, undrawn.meshes + TestMDLMeshBytes + s_MeshSkinRefOffset, TestMDLSkinRefCount);

    const auto  undrawnRun     = ConvertModel(undrawn.bytes);
    const auto  undrawnPackage = ReadPackage(undrawnRun, "mdl_undrawn.glb");
    const auto& main           = undrawnPackage.Goldsrc()["bodyParts"][0]["submodels"][0];

    Require(HasDiagnostic(undrawnRun, DiagnosticCode::UndrawnMesh) && undrawnRun.summary.statistics.undrawnMeshCount == 1, "an undrawn mesh is reported");
    Require(!undrawnPackage.document.gltf["meshes"][main["mesh"].get<int>()]["primitives"][main["primitives"][1]["primitive"].get<int>()].contains("material"), "an undrawn mesh has no material");

    //A normal without direction, written as the model's up axis.
    auto zero = MakeTestMDL();
    PatchUInt32(zero.bytes, zero.mainNormalBones - TestMDLVectorBytes + 2 * sizeof(float), 0);

    const auto zeroRun = ConvertModel(zero.bytes);
    ReadPackage(zeroRun, "mdl_zero_normal.glb");
    Require(HasDiagnostic(zeroRun, DiagnosticCode::ZeroLengthNormal), "a zero normal is reported");

    //A bone name that is not UTF-8, stored decoded as Latin-1.
    constexpr std::uint8_t s_Latin1Letter = 0xE9;

    auto latin1                                   = MakeTestMDL();
    latin1.bytes[latin1.bones + TestMDLBoneBytes] = s_Latin1Letter;

    const auto  latin1Run     = ConvertModel(latin1.bytes);
    const auto  latin1Package = ReadPackage(latin1Run, "mdl_latin1.glb");
    const auto& bone          = latin1Package.Goldsrc()["skeleton"]["bones"][1];

    Require(HasDiagnostic(latin1Run, DiagnosticCode::NonUTF8Text) && bone["nameLatin1"] == true && bone["name"] == "\xC3\xA9hild", "a Latin-1 bone name");
}

//Requests and models that cannot be converted, and sinks that reject files: nothing is published past a failure.
static void TestInvalidRequests()
{
    const auto file = MakeTestMDL();

    const auto Rejected = [&file](const char* szPath) {
        TestRequest request;
        request.pModel            = &file.bytes;
        request.szSourceModelPath = szPath;

        const auto run = ConvertModel(request);

        return run.summary.error == ConversionError::InvalidRequest && run.files.empty();
    };

    for (const auto* szPath : {"", "/models/a.mdl", "C:/models/a.mdl", "models/../a.mdl", "models/./a.mdl", "models//a.mdl", "models/a.txt", "models/.mdl", "models/a .mdl", "models./a.mdl", "models/a?.mdl", "models/a\x01.mdl"})
        Require(Rejected(szPath), "a source model path that cannot place a package");

    //Windows reserves device names whatever their case and extension, in the package directory and in directories.
    for (const auto* szPath : {"models/CON.mdl", "models/con.mdl", "models/Lpt1.mdl", "nul/a.mdl", "models/aux.x/a.mdl", "COM9.mdl"})
        Require(Rejected(szPath), "a source model path naming a device Windows reserves");

    for (const auto* szPath : {"models/console.mdl", "models/com10.mdl", "models/xcon.mdl"})
    {
        TestRequest request;
        request.pModel            = &file.bytes;
        request.szSourceModelPath = szPath;
        Require(ConvertModel(request).summary.error == ConversionError::None, "a name that only starts like a device name is accepted");
    }

    TestRequest request;
    request.pModel            = &file.bytes;
    request.szSourceModelPath = nullptr;
    Require(ConvertModel(request).summary.error == ConversionError::InvalidRequest, "no source model path");

    request.szSourceModelPath   = s_TestSourceModel;
    request.options.scaleFactor = 0;
    Require(ConvertModel(request).summary.error == ConversionError::InvalidRequest, "a zero scale");

    request.options.scaleFactor = std::numeric_limits<float>::quiet_NaN();
    Require(ConvertModel(request).summary.error == ConversionError::InvalidRequest, "a scale that is not a number");

    request.options = {};
    request.pModel  = nullptr;
    Require(ConvertModel(request).summary.error == ConversionError::InvalidRequest, "no model");

    const auto untextured     = MakeTestMDL(TestMDLParts::Model);
    const auto textureModel   = MakeTestMDL(TestMDLParts::Textures);
    request.pModel            = &untextured.bytes;
    request.pTextureModel     = &textureModel.bytes;
    request.textureModelBytes = 0;
    Require(ConvertModel(request).summary.error == ConversionError::InvalidRequest, "a texture model without bytes");
    request.pTextureModel     = nullptr;
    request.textureModelBytes = std::nullopt;

    //A texture without texels has no image and no size to normalize texture coordinates by.
    for (const auto offset : {TestMDLTextureWidthOffset, s_TextureHeightOffset})
    {
        auto empty = MakeTestMDL();
        PatchUInt32(empty.bytes, empty.textures + offset, 0);
        request.pModel = &empty.bytes;
        Require(ConvertModel(request).summary.error == ConversionError::InvalidMDL, "a texture whose width or height is 0");
    }

    auto truncated = file.bytes;
    truncated.pop_back();
    request.pModel = &truncated;
    Require(ConvertModel(request).summary.error == ConversionError::InvalidMDL, "a truncated model");

    auto            extreme              = file.bytes;
    constexpr float OutsidePositionRange = 1e25f;
    const auto      positions            = file.mainVertexBones - TestMDLMainVertices * TestMDLVectorBytes;
    std::memcpy(extreme.data() + positions, &OutsidePositionRange, sizeof(OutsidePositionRange));
    request.pModel = &extreme;
    Require(ConversionError::InvalidMDL == ConvertModel(request).summary.error, "reject finite coordinates outside the smoothing grid");

    //A parent after its child, which the engine's loader accepts but the skeleton cannot chain.
    auto later = file.bytes;
    PatchUInt32(later, file.bones + TestMDLBoneParentOffset, 1);
    PatchUInt32(later, file.bones + TestMDLBoneBytes + TestMDLBoneParentOffset, static_cast<std::uint32_t>(-1));
    request.pModel = &later;
    Require(ConvertModel(request).summary.error == ConversionError::InvalidMDL, "a parent after its child");

    //The sink rejects the render asset: no manifest follows. It rejects the manifest: the conversion fails.
    request.pModel        = &file.bytes;
    request.acceptedFiles = 0;

    const auto noAsset = ConvertModel(request);
    Require(noAsset.summary.error == ConversionError::OutputFailed && noAsset.files.empty(), "a rejected render asset publishes nothing");

    request.acceptedFiles = 1;

    const auto noManifest = ConvertModel(request);
    Require(noManifest.summary.error == ConversionError::OutputFailed && noManifest.files.size() == 1 && noManifest.files[0].path == s_TestRenderAsset, "a rejected manifest fails the conversion");
}

//The same inputs and options give the same bytes and cache key; the scale is the root's and part of the key.
//A header without skin references has no skin table, whatever family count it stores; GoldSrcRender::ValidateMDLFile
//leaves that count unbounded, so a model of a few bytes could otherwise make the converter walk every family.
static void TestEmptySkinTable()
{
    auto file = MakeTestMDL();
    PatchUInt32(file.bytes, TestMDLSkinRefCountOffset, 0);
    PatchUInt32(file.bytes, TestMDLSkinFamilyCountOffset, static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max()));

    const auto run     = ConvertModel(file.bytes);
    const auto package = ReadPackage(run, "mdl_empty_skin_table.glb");

    Require(run.summary.statistics.skinFamilyCount == 0 && package.Goldsrc()["skinFamilies"] == json::array(), "no skin families without a skin table");
    Require(run.summary.statistics.undrawnMeshCount == TestMDLMeshCount && HasDiagnostic(run, DiagnosticCode::UndrawnMesh), "meshes draw no texture without a skin table");
}

static void TestDeterminism()
{
    const auto file   = MakePosedTestMDL();
    const auto first  = ConvertModel(file.bytes);
    const auto second = ConvertModel(file.bytes);

    Require(first.files.size() == s_ConvertedFileCount && second.files.size() == s_ConvertedFileCount, "both conversions publish");
    Require(first.files[0].bytes == second.files[0].bytes && first.files[1].bytes == second.files[1].bytes, "identical bytes");
    Require(std::string(first.summary.szCacheKey) == second.summary.szCacheKey, "identical cache key");

    constexpr float s_TestScale = 0.0254f;

    TestRequest request;
    request.pModel              = &file.bytes;
    request.options.scaleFactor = s_TestScale;

    const auto scaled  = ConvertModel(request);
    const auto package = ReadPackage(scaled, "mdl_scaled.glb");
    const auto root    = package.Goldsrc()["skeleton"]["rootNode"].get<int>();

    Require(std::string(scaled.summary.szCacheKey) != first.summary.szCacheKey, "the scale is part of the cache key");
    Require(package.document.gltf["nodes"][root]["scale"] == json::array({s_TestScale, s_TestScale, s_TestScale}) && package.manifest["unitScale"] == s_TestScale, "Studio_Root scales the model");
    Require(MatchesSourceModel(package.document, ReadSourceModel(file.bytes)), "the scaled package reproduces the model");

    auto changed = file.bytes;
    changed[file.textureData] ^= 1;
    Require(std::string(ConvertModel(changed).summary.szCacheKey) != first.summary.szCacheKey, "the model's bytes are part of the cache key");
}

//Material files (see TestMaterialFile): an uncompressed TGA file of 32-bit texels stored top row first, as its header's
//fields at these offsets give it, and the alpha of every test texel.
constexpr std::size_t  s_TGAHeaderBytes      = 18;
constexpr std::size_t  s_TGAImageTypeOffset  = 2;
constexpr std::size_t  s_TGAWidthOffset      = 12;
constexpr std::size_t  s_TGAHeightOffset     = 14;
constexpr std::size_t  s_TGABitsOffset       = 16;
constexpr std::size_t  s_TGADescriptorOffset = 17;
constexpr std::uint8_t s_TGATrueColor        = 2;
constexpr std::uint8_t s_TGABitsPerTexel     = 32;
constexpr std::uint8_t s_TGATopLeftAlpha8    = 0x28;
constexpr std::size_t  s_TGARedChannel       = 0;
constexpr std::size_t  s_TGABlueChannel      = 2;
constexpr std::uint8_t s_TestOpaqueAlpha     = std::numeric_limits<std::uint8_t>::max();
constexpr std::size_t  s_AlphaChannel        = 3;

//RGBA8 texels of a width * height test image, every color byte distinct from its neighbours, starting at first.
static std::vector<std::uint8_t> MakeTestTexels(std::uint32_t width, std::uint32_t height, std::uint8_t first)
{
    std::vector<std::uint8_t> texels(std::size_t(width) * height * GoldSrcRender::RGBABytes);

    for (std::size_t i = 0; i < texels.size(); ++i)
        texels[i] = i % GoldSrcRender::RGBABytes == s_AlphaChannel ? s_TestOpaqueAlpha : static_cast<std::uint8_t>(first + i);

    return texels;
}

static std::vector<std::uint8_t> EncodeTestPNG(const std::vector<std::uint8_t>& texels, std::uint32_t width, std::uint32_t height)
{
    std::vector<std::uint8_t> png;
    Require(EncodePNG(texels.data(), width, height, GoldSrcRender::RGBABytes, png), "encode a test PNG");

    return png;
}

static std::vector<std::uint8_t> EncodeTestTGA(const std::vector<std::uint8_t>& texels, std::uint32_t width, std::uint32_t height)
{
    std::vector<std::uint8_t> tga(s_TGAHeaderBytes);
    tga[s_TGAImageTypeOffset] = s_TGATrueColor;
    PatchUInt16(tga, s_TGAWidthOffset, static_cast<std::uint16_t>(width));
    PatchUInt16(tga, s_TGAHeightOffset, static_cast<std::uint16_t>(height));
    tga[s_TGABitsOffset]       = s_TGABitsPerTexel;
    tga[s_TGADescriptorOffset] = s_TGATopLeftAlpha8;

    //TGA texels are BGRA.
    for (std::size_t i = 0; i < texels.size(); i += GoldSrcRender::RGBABytes)
    {
        const auto first = tga.size();
        tga.insert(tga.end(), texels.begin() + i, texels.begin() + i + GoldSrcRender::RGBABytes);
        std::swap(tga[first + s_TGARedChannel], tga[first + s_TGABlueChannel]);
    }

    return tga;
}

//The texels of the image of a glTF texture.
static std::vector<std::uint8_t> DecodeTexture(const Document& document, int texture, int& width, int& height)
{
    return DecodeImage(document, document.gltf["textures"][texture]["source"].get<int>(), static_cast<int>(GoldSrcRender::RGBABytes), width, height);
}

//Whether every vertex of primitive has TEXCOORD_0 equal to its texel coordinates divided by size.
static bool HasTexcoordsNormalizedBy(const Document& document, const json& primitive, const Texcoord& size)
{
    const auto texcoords = ReadFloats(document, primitive["attributes"]["TEXCOORD_0"].get<int>(), s_TexcoordComponents);
    const auto texels    = ReadFloats(document, primitive["attributes"]["_GOLDSRC_TEXEL_UV"].get<int>(), s_TexcoordComponents);

    for (const auto vertex : ReadIndices(document, primitive["indices"].get<int>()))
    {
        const auto s = std::size_t(vertex) * s_TexcoordComponents;

        if (texcoords[s] != static_cast<float>(texels[s] / size[0]) || texcoords[s + 1] != static_cast<float>(texels[s + 1] / size[1]))
            return false;
    }

    return true;
}

//A value, by key, of the KHR_texture_transform of a texture of a material, none when it has none.
static std::optional<Texcoord> ReadTextureTransform(const json& textureInfo, const char* szKey)
{
    const auto extensions = textureInfo.value("extensions", json::object());

    if (!extensions.contains(s_TransformExtension) || !extensions[s_TransformExtension].contains(szKey))
        return std::nullopt;

    return extensions[s_TransformExtension][szKey].get<Texcoord>();
}

static std::optional<Texcoord> ReadTextureScale(const json& textureInfo)
{
    return ReadTextureTransform(textureInfo, "scale");
}

static std::optional<Texcoord> ReadTextureOffset(const json& textureInfo)
{
    return ReadTextureTransform(textureInfo, "offset");
}

//The material file "<model>_external.txt" of the plain test model:
//- texture 0, skin_a, masked and unmipmapped, drawn as an 8x2 TGA replacement spanning twice the texture's size
//  (replace scale -2), with a PNG normal map, a parallax map that is missing, a KTX specular map, which ends its lookup
//  as GoldSrc would load it, and a base specular;
//- texture 1, skin_b, named twice: its first replacement, a 16x8 TGA image, loads, the second does not decode, so the
//  first is drawn, with the replace scale of the second, the last entity naming the texture, which also names a PNG
//  parallax map;
//- the model flags, shading parameters and a bone's flags.
//The replacements, of other sizes than their textures, normalize texture coordinates by other sizes, and the second
//skin family, which swaps the textures, draws scaled copies of their materials.
constexpr std::uint32_t s_ReplaceWidth     = 8;
constexpr std::uint32_t s_ReplaceHeight    = 2;
constexpr float         s_TextureSizeScale = 2;
constexpr std::uint32_t s_FirstWidth       = 16;
constexpr std::uint32_t s_FirstHeight      = 8;
constexpr Texcoord      s_FirstScale{0.5, 0.25};
constexpr std::uint32_t s_NormalSize        = 2;
constexpr std::uint8_t  s_ReplaceFirstByte  = 1;
constexpr std::uint8_t  s_FirstFirstByte    = 50;
constexpr std::uint8_t  s_NormalFirstByte   = 100;
constexpr double        s_TestOutlineSize   = 2;
constexpr double        s_TestBaseSpecularS = 0.5;
constexpr double        s_TestBaseSpecularT = 3;
constexpr std::uint32_t s_MaterialTextures  = 2;
constexpr std::uint32_t s_MaterialImages    = 4;

static std::string MakeTestMaterialFile()
{
    return "// The test model's material file\n"
           "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_a\"\n\"flags\" \"STUDIO_NF_MASKED\"\n\"flags\" \"STUDIO_NF_NOMIPS\"\n"
           "\"replacetexture\" \"models/test/skin_a_hd\"\n\"replacescale\" \"-" +
        std::to_string(static_cast<int>(s_TextureSizeScale)) +
        "\"\n"
        "\"normaltexture\" \"skin_a_n.png\"\n\"parallaxtexture\" \"missing\"\n\"speculartexture\" \"models/test/spec.ktx\"\n"
        "\"base_specular\" \"0.5 3\"\n}\n"
        "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_b\"\n\"replacetexture\" \"models/test/first.tga\"\n}\n"
        "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_b\"\n\"replacetexture\" \"models\\test\\broken.png\"\n"
        "\"replacescale\" \"0.5 0.25\"\n\"parallaxtexture\" \"models/test/p.png\"\n}\n"
        "{\n\"classname\" \"studio_efx\"\n\"flags\" \"FMODEL_OUTLINE\"\n}\n"
        "{\n\"classname\" \"studio_celshade_control\"\n\"outline_size\" \"2\"\n\"rimlight_color\" \"255 0 0\"\n}\n"
        "{\n\"classname\" \"studio_bone\"\n\"name\" \"child\"\n\"flags\" \"STUDIO_BF_LOWERBODY\"\n}\n";
}

//The game directory of the test material file: the images it names, by the paths GoldSrc finds them at, and a file that
//is not an image where the second replacement of skin_b is.
static CTestFileReader MakeTestMaterialReader()
{
    CTestFileReader reader;
    reader.m_Files["models/test/skin_a_hd.tga"] = EncodeTestTGA(MakeTestTexels(s_ReplaceWidth, s_ReplaceHeight, s_ReplaceFirstByte), s_ReplaceWidth, s_ReplaceHeight);
    reader.m_Files["gfx/skin_a_n.png"]          = EncodeTestPNG(MakeTestTexels(s_NormalSize, s_NormalSize, s_NormalFirstByte), s_NormalSize, s_NormalSize);
    reader.m_Files["models/test/spec.ktx"]      = {'K', 'T', 'X', ' '};
    reader.m_Files["models/test/broken.png"]    = {'n', 'o', 't', ' ', 'a', 'n', ' ', 'i', 'm', 'a', 'g', 'e'};
    reader.m_Files["models/test/first.tga"]     = EncodeTestTGA(MakeTestTexels(s_FirstWidth, s_FirstHeight, s_FirstFirstByte), s_FirstWidth, s_FirstHeight);
    reader.m_Files["models/test/p.png"]         = EncodeTestPNG(MakeTestTexels(s_NormalSize, s_NormalSize, s_NormalFirstByte), s_NormalSize, s_NormalSize);

    return reader;
}

//What a material file sets: flags, replacements drawn at the sizes their replace scales give, normal maps, base
//specular, the model's and bones' flags and the shading parameters, each image the last one that loads, and every file
//it looked up recorded with its digest in the manifest and the cache key.
static void TestMaterialFile()
{
    const auto file     = MakePlainTestMDL();
    const auto text     = MakeTestMaterialFile();
    auto       reader   = MakeTestMaterialReader();
    const auto source   = ReadSourceModel(file.bytes);
    const auto textHash = HashBytes(std::vector<std::uint8_t>(text.begin(), text.end()));

    TestRequest request;
    request.pModel        = &file.bytes;
    request.pMaterialFile = &text;
    request.pFileReader   = &reader;

    const auto  run      = ConvertModel(request);
    const auto  package  = ReadPackage(run, "mdl_material_file.glb");
    const auto& gltf     = package.document.gltf;
    const auto& goldsrc  = package.Goldsrc();
    const auto& textures = goldsrc["textures"];

    Require(HasDiagnostic(run, DiagnosticCode::MissingMaterialImage) && HasDiagnostic(run, DiagnosticCode::UnsupportedMaterialImage) && !HasDiagnostic(run, DiagnosticCode::InvalidMaterialFile), "missing and unsupported images are reported");
    Require(run.summary.statistics.materialTextureCount == s_MaterialTextures && run.summary.statistics.materialImageCount == s_MaterialImages, "material statistics");

    //Texture 0: masked by the file, drawn as its replacement, which spans twice the texture's size.
    const Texcoord replacedSize{TestMDLTextureSize * s_TextureSizeScale, TestMDLTextureSize * s_TextureSizeScale};
    const auto&    first = gltf["materials"][textures[0]["material"].get<int>()];

    Require(first["alphaMode"] == "MASK" && first["extras"]["goldsrc"]["flags"] == (MDLTextureMasked | MDLTextureNoMips | source.model.textures[0].flags), "the file's flags make the material masked");
    Require(textures[0]["flags"] == source.model.textures[0].flags && textures[0]["materialFile"]["flags"] == first["extras"]["goldsrc"]["flags"], "the texture's own flags and the file's");
    Require(textures[0]["texcoordSize"] == json(replacedSize) && textures[0]["materialFile"]["replaceScale"] == json::array({-s_TextureSizeScale, -s_TextureSizeScale}), "a negative replace scale scales the texture's size");
    Require(first["extras"]["goldsrc"]["baseSpecular"] == json::array({s_TestBaseSpecularS, s_TestBaseSpecularT}) && textures[0]["materialFile"]["baseSpecular"] == first["extras"]["goldsrc"]["baseSpecular"], "the base specular");
    Require(!first["extras"]["goldsrc"].contains("parallaxMap") && !first["extras"]["goldsrc"].contains("specularMap"), "a missing and an unsupported image leave their maps out");

    int        width{}, height{};
    const auto replacement = DecodeTexture(package.document, first["pbrMetallicRoughness"]["baseColorTexture"]["index"].get<int>(), width, height);
    Require(width == static_cast<int>(s_ReplaceWidth) && height == static_cast<int>(s_ReplaceHeight) && replacement == MakeTestTexels(s_ReplaceWidth, s_ReplaceHeight, s_ReplaceFirstByte), "the replacement is the base color, decoded from TGA");
    Require(!ReadTextureScale(first["pbrMetallicRoughness"]["baseColorTexture"]), "the texture's own material samples at its coordinates");

    const auto normal = DecodeTexture(package.document, first["normalTexture"]["index"].get<int>(), width, height);
    Require(normal == MakeTestTexels(s_NormalSize, s_NormalSize, s_NormalFirstByte) && !ReadTextureScale(first["normalTexture"]), "the normal map, at the coordinates of the whole replacement");

    const auto& images = textures[0]["materialFile"]["images"];
    Require(images["replacetexture"]["path"] == "models/test/skin_a_hd.tga" && images["normaltexture"]["path"] == "gfx/skin_a_n.png" && !images.contains("parallaxtexture") && !images.contains("speculartexture"), "the paths of the images that loaded");

    //The replacements are mipmapped as the textures' flags say after the file's.
    const auto SamplerOf = [&gltf](const json& material) {
        const auto& texture = gltf["textures"][material["pbrMetallicRoughness"]["baseColorTexture"]["index"].get<int>()];

        return gltf["samplers"][texture["sampler"].get<int>()]["minFilter"];
    };

    //Texture 1: the first replacement, the second not decoding, at the second entity's replace scale.
    const Texcoord firstSize{s_FirstWidth * s_FirstScale[0], s_FirstHeight * s_FirstScale[1]};
    const auto&    second = gltf["materials"][textures[1]["material"].get<int>()];
    const auto     drawn  = DecodeTexture(package.document, second["pbrMetallicRoughness"]["baseColorTexture"]["index"].get<int>(), width, height);

    Require(drawn == MakeTestTexels(s_FirstWidth, s_FirstHeight, s_FirstFirstByte) && textures[1]["materialFile"]["images"]["replacetexture"]["path"] == "models/test/first.tga", "the last replacement that loads");
    Require(textures[1]["texcoordSize"] == json(firstSize) && textures[1]["materialFile"]["replaceScale"] == json(s_FirstScale), "the last entity's replace scale scales the replacement's size");
    Require(!second.contains("alphaMode") && !second.contains("normalTexture"), "an entity without flags or normal map");
    Require(SamplerOf(first) == s_FilterLinear && SamplerOf(second) == s_FilterLinearMipmaps, "replacements mipmapped unless the flags say otherwise");

    //The strip draws texture 0, the fan texture 1; the second family swaps them, sampling the other replacement at the
    //primitive's coordinates scaled by the ratio of the sizes.
    const auto& submodel   = goldsrc["bodyParts"][0]["submodels"][0];
    const auto& primitives = gltf["meshes"][submodel["mesh"].get<int>()]["primitives"];

    Require(HasTexcoordsNormalizedBy(package.document, primitives[0], replacedSize) && HasTexcoordsNormalizedBy(package.document, primitives[1], firstSize), "texture coordinates normalized by the replacements' sizes");

    const Texcoord stripScale{replacedSize[0] / firstSize[0], replacedSize[1] / firstSize[1]};
    const Texcoord fanScale{firstSize[0] / replacedSize[0], firstSize[1] / replacedSize[1]};
    const auto&    stripCopy = gltf["materials"][ReadVariantMaterials(primitives[0], TestMDLSkinFamilyCount)[1]];
    const auto&    fanCopy   = gltf["materials"][ReadVariantMaterials(primitives[1], TestMDLSkinFamilyCount)[1]];

    Require(ReadTextureScale(stripCopy["pbrMetallicRoughness"]["baseColorTexture"]) == stripScale && stripCopy["extras"]["goldsrc"]["textureIndex"] == 1, "the strip's second family samples the other replacement at its size");
    const auto replacedName = std::to_string(static_cast<int>(replacedSize[0])) + "x" + std::to_string(static_cast<int>(replacedSize[1]));
    Require(stripCopy["name"] == std::string(s_PlainTextureName) + "@" + replacedName, "a scaled material is named after the size normalizing its coordinates");
    Require(ReadTextureScale(fanCopy["pbrMetallicRoughness"]["baseColorTexture"]) == fanScale && ReadTextureScale(fanCopy["normalTexture"]) == fanScale, "the fan's second family scales the base color and normal maps alike");
    Require(second["extras"]["goldsrc"]["parallaxMap"]["texcoordScale"] == json::array({1.0, 1.0}) && stripCopy["extras"]["goldsrc"]["parallaxMap"]["texcoordScale"] == json(stripScale), "a parallax map scaled as the base color");

    //The model: the flags it adds, the bones' flags and the shading parameters, colors normalized.
    const auto& materialFile = goldsrc["materialFile"];
    Require(materialFile["hash"] == textHash && materialFile["applied"] == true && materialFile["extraModelFlags"] == (MDLModelOutline & ~source.model.flags), "the material file's model record");
    Require(materialFile["boneFlags"] == json::array({source.model.boneFlags[0], source.model.boneFlags[1] | MDLBoneLowerBody}), "the bones' flags");
    Require(materialFile["shading"] == json({{"outline_size", json::array({s_TestOutlineSize})}, {"rimlight_color", json::array({1.0, 0.0, 0.0})}}), "the shading parameters by their keys");

    //Every file looked up, in order, with the digests of those there; the cache key covers them.
    const auto Digest = [&reader](const std::string& path) {
        return HashBytes(reader.m_Files.at(path));
    };

    const auto expectedDependencies = json::array({
        {{"path", "models/test/skin_a_hd.tga"}, {"sha256", Digest("models/test/skin_a_hd.tga")}},
        {{"path", "gfx/skin_a_n.png"}, {"sha256", Digest("gfx/skin_a_n.png")}},
        {{"path", "gfx/missing.tga"}, {"sha256", nullptr}},
        {{"path", "models/test/spec.ktx"}, {"sha256", Digest("models/test/spec.ktx")}},
        {{"path", "models/test/broken.png"}, {"sha256", Digest("models/test/broken.png")}},
        {{"path", "gfx/models/test/broken.png"}, {"sha256", nullptr}},
        {{"path", "models/test/first.tga"}, {"sha256", Digest("models/test/first.tga")}},
        {{"path", "models/test/p.png"}, {"sha256", Digest("models/test/p.png")}},
    });

    Require(package.manifest["materialDependencies"] == expectedDependencies && package.manifest["materialFileSHA256"] == textHash && run.summary.szMaterialFileHash == textHash, "the manifest records the material file and its images");
    Require(std::string(run.summary.szCacheKey).find(":material=" + textHash + ":images=") != std::string::npos, "the cache key holds the material file's digest");

    //The cache key of the conversion with the file at path changed to bytes, which it must ask for.
    const auto CacheKeyWith = [&](const std::string& path, std::vector<std::uint8_t> bytes) {
        auto changed               = MakeTestMaterialReader();
        changed.m_Files[path]      = std::move(bytes);
        auto changedRequest        = request;
        changedRequest.pFileReader = &changed;

        const auto changedRun = ConvertModel(changedRequest);
        Require(changedRun.summary.error == ConversionError::None && std::count(changed.m_Asked.begin(), changed.m_Asked.end(), path) == 1, "the changed file is read once");

        return std::string(changedRun.summary.szCacheKey);
    };

    Require(CacheKeyWith("models/test/first.tga", EncodeTestTGA(MakeTestTexels(s_FirstWidth, s_FirstHeight, s_NormalFirstByte), s_FirstWidth, s_FirstHeight)) != run.summary.szCacheKey, "an image's bytes change the cache key");
    Require(CacheKeyWith("models/test/spec.ktx", {'K', 'T', 'X'}) != run.summary.szCacheKey, "an unsupported image's bytes change the cache key");

    //Without the file, the model converts as before and records none.
    const auto plain = ReadPackage(ConvertModel(file.bytes), "mdl_material_none.glb");
    Require(plain.manifest["materialFileSHA256"].is_null() && plain.manifest["materialDependencies"] == json::array() && !plain.Goldsrc().contains("materialFile"), "no material file, no records");
    Require(!plain.Goldsrc()["textures"][0].contains("materialFile") && plain.Goldsrc()["textures"][0]["texcoordSize"] == json::array({TestMDLTextureSize, TestMDLTextureSize}), "textures without material file");
}

//DDS files of one mip chain of s_DDSSize texels square, whose blocks all hold one color.
constexpr std::uint32_t s_DDSSize              = 8;
constexpr std::uint32_t s_DDSMipCount          = 4;
constexpr std::size_t   s_DDSBlocks            = 4 + 1 + 1 + 1;
constexpr std::size_t   s_DDSHeaderEnd         = 128;
constexpr std::size_t   s_DDSExtendedEnd       = 148;
constexpr std::uint32_t s_DDSHeaderFlags       = 0xA1007;
constexpr std::uint32_t s_DDSFourCCFlag        = 0x4;
constexpr std::uint32_t s_DDSTextureCaps       = 0x401008;
constexpr std::uint32_t s_DDSTexture2D         = 3;
constexpr std::uint32_t s_DXGIBC1              = 71;
constexpr std::uint32_t s_DXGIBC6HUF16         = 95;
constexpr std::uint32_t s_DXGIBC7              = 98;
constexpr std::uint32_t s_DXGIBC7SRGB          = 99;
constexpr std::size_t   s_DDSHeightOffset      = 12;
constexpr std::size_t   s_DDSWidthOffset       = 16;
constexpr std::size_t   s_DDSMipOffset         = 28;
constexpr std::size_t   s_DDSFourCCOffset      = 84;
constexpr std::size_t   s_DDSFormatOffset      = 128;
constexpr std::size_t   s_DDSFlagsOffset       = 8;
constexpr std::uint32_t s_DDSFlagsWithoutPitch = 0x1007;
constexpr std::size_t   s_DDSCaps2Offset       = 112;
constexpr std::uint32_t s_DDSCubeMapCaps       = 0xFE00;
constexpr std::size_t   s_DDSArraySizeOffset   = 140;
constexpr std::size_t   s_DDSAlphaModeOffset   = 144;
constexpr std::size_t   s_LargeBlockBytes      = 16;

using TestTexel = std::array<std::uint8_t, GoldSrcRender::RGBABytes>;

//Appends the low count bits of values to a block, least significant bit first, as BC6H and BC7 store their fields.
class CBlockBitWriter
{
public:
    void Write(std::uint32_t value, unsigned count)
    {
        for (unsigned i = 0; i < count; ++i, ++m_Position)
        {
            if (value >> i & 1)
                m_Block[m_Position / s_BitsPerByte] |= static_cast<std::uint8_t>(1 << m_Position % s_BitsPerByte);
        }
    }

    const std::array<std::uint8_t, s_LargeBlockBytes>& GetBlock() const
    {
        return m_Block;
    }

private:
    static constexpr unsigned                   s_BitsPerByte = 8;
    std::array<std::uint8_t, s_LargeBlockBytes> m_Block{};
    unsigned                                    m_Position{};
};

//A BC7 block of texel, whose channels must share their lowest bit: mode 6, both endpoints texel, every index 0.
static std::vector<std::uint8_t> MakeBC7Block(const TestTexel& texel)
{
    constexpr std::uint32_t s_Mode6        = 0x40;
    constexpr unsigned      s_ModeBits     = 7;
    constexpr unsigned      s_EndpointBits = 7;
    constexpr unsigned      s_Endpoints    = 2;

    CBlockBitWriter writer;
    writer.Write(s_Mode6, s_ModeBits);

    for (const auto channel : texel)
    {
        for (unsigned endpoint = 0; endpoint < s_Endpoints; ++endpoint)
            writer.Write(channel >> 1, s_EndpointBits);
    }

    for (unsigned endpoint = 0; endpoint < s_Endpoints; ++endpoint)
        writer.Write(texel[0] & 1, 1);

    return {writer.GetBlock().begin(), writer.GetBlock().end()};
}

//A BC6H block of one color, given as 10-bit endpoints: mode 11, both endpoints alike, every index 0.
static std::vector<std::uint8_t> MakeBC6HBlock(const std::array<std::uint32_t, 3>& color)
{
    constexpr std::uint32_t s_Mode11       = 0x3;
    constexpr unsigned      s_ModeBits     = 5;
    constexpr unsigned      s_EndpointBits = 10;
    constexpr unsigned      s_Endpoints    = 2;

    CBlockBitWriter writer;
    writer.Write(s_Mode11, s_ModeBits);

    for (unsigned endpoint = 0; endpoint < s_Endpoints; ++endpoint)
    {
        for (const auto channel : color)
            writer.Write(channel, s_EndpointBits);
    }

    return {writer.GetBlock().begin(), writer.GetBlock().end()};
}

//A BC1 block of one RGB565 color.
static std::vector<std::uint8_t> MakeBC1Block(std::uint16_t color)
{
    const auto low  = static_cast<std::uint8_t>(color);
    const auto high = static_cast<std::uint8_t>(color >> 8);

    return {low, high, low, high, 0, 0, 0, 0};
}

//A DDS file whose every block is block. A format of 0 leaves the extended header out, for BC1.
static std::vector<std::uint8_t> MakeTestDDS(const std::vector<std::uint8_t>& block, std::uint32_t format)
{
    constexpr std::size_t   s_HeaderSizeOffset      = 4;
    constexpr std::size_t   s_FlagsOffset           = 8;
    constexpr std::size_t   s_PixelFormatSizeOffset = 76;
    constexpr std::size_t   s_PixelFormatOffset     = 80;
    constexpr std::size_t   s_CapsOffset            = 108;
    constexpr std::size_t   s_DimensionOffset       = 132;
    constexpr std::size_t   s_ArraySizeOffset       = 140;
    constexpr std::uint32_t s_HeaderSize            = 124;
    constexpr std::uint32_t s_PixelFormatSize       = 32;
    constexpr std::size_t   s_FourCCBytes           = 4;

    std::vector<std::uint8_t> file(format ? s_DDSExtendedEnd : s_DDSHeaderEnd);
    std::memcpy(file.data(), "DDS ", s_FourCCBytes);
    PatchUInt32(file, s_HeaderSizeOffset, s_HeaderSize);
    PatchUInt32(file, s_FlagsOffset, s_DDSHeaderFlags);
    PatchUInt32(file, s_DDSHeightOffset, s_DDSSize);
    PatchUInt32(file, s_DDSWidthOffset, s_DDSSize);
    PatchUInt32(file, s_DDSMipOffset, s_DDSMipCount);
    PatchUInt32(file, s_PixelFormatSizeOffset, s_PixelFormatSize);
    PatchUInt32(file, s_PixelFormatOffset, s_DDSFourCCFlag);
    PatchUInt32(file, s_CapsOffset, s_DDSTextureCaps);
    std::memcpy(file.data() + s_DDSFourCCOffset, format ? "DX10" : "DXT1", s_FourCCBytes);

    if (format)
    {
        PatchUInt32(file, s_DDSFormatOffset, format);
        PatchUInt32(file, s_DimensionOffset, s_DDSTexture2D);
        PatchUInt32(file, s_ArraySizeOffset, 1);
    }

    for (std::size_t i = 0; i < s_DDSBlocks; ++i)
        file.insert(file.end(), block.begin(), block.end());

    return file;
}

//Whether file is dds under an extended header naming format: the same blocks.
static bool IsDDSCopy(const std::vector<std::uint8_t>& file, const std::vector<std::uint8_t>& dds, std::uint32_t format)
{
    const bool bExtended = std::memcmp(dds.data() + s_DDSFourCCOffset, "DX10", 4) == 0;
    const auto blocks    = dds.begin() + (bExtended ? s_DDSExtendedEnd : s_DDSHeaderEnd);

    return ReadUInt32(file, s_DDSFormatOffset) == format && std::memcmp(file.data() + s_DDSFourCCOffset, "DX10", 4) == 0 && std::equal(file.begin() + s_DDSExtendedEnd, file.end(), blocks, dds.end());
}

//The DDS files of a material file: texture 0 is replaced by a BC7 image, with a BC1 normal map and a BC7 specular map,
//texture 1 by a BC6H image with a value above 1. Each is embedded as the PNG image of its texels, and all but the BC6H
//image, which has no sRGB format, are written beside the GLB with the encoding of their maps and recorded in the
//manifest.
static void TestDDSImages()
{
    constexpr TestTexel                    s_ReplaceTexel{201, 101, 51, 129};
    constexpr TestTexel                    s_SpecularTexel{11, 21, 31, 41};
    constexpr std::uint16_t                s_NormalColor = 0xF800;
    constexpr TestTexel                    s_NormalTexel{255, 0, 0, 255};
    constexpr std::array<std::uint32_t, 3> s_FloatColor{600, 462, 0}; //About 9, 0.5 and 0.
    constexpr int                          s_HalfLevel = 128;

    const auto file     = MakePlainTestMDL();
    const auto replace  = MakeTestDDS(MakeBC7Block(s_ReplaceTexel), s_DXGIBC7);
    const auto specular = MakeTestDDS(MakeBC7Block(s_SpecularTexel), s_DXGIBC7SRGB);
    const auto normal   = MakeTestDDS(MakeBC1Block(s_NormalColor), 0);

    CTestFileReader reader;
    reader.m_Files["models/test/a.dds"]   = replace;
    reader.m_Files["models/test/a_n.dds"] = normal;
    reader.m_Files["models/test/a_s.dds"] = specular;
    reader.m_Files["models/test/b.dds"]   = MakeTestDDS(MakeBC6HBlock(s_FloatColor), s_DXGIBC6HUF16);

    const std::string text =
        "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_a\"\n\"replacetexture\" \"models/test/a.dds\"\n"
        "\"normaltexture\" \"models/test/a_n.dds\"\n\"speculartexture\" \"models/test/a_s.dds\"\n}\n"
        "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_b\"\n\"replacetexture\" \"models/test/b.dds\"\n}\n";

    TestRequest request;
    request.pModel        = &file.bytes;
    request.pMaterialFile = &text;
    request.pFileReader   = &reader;

    const auto  run      = ConvertModel(request);
    const auto  package  = ReadPackage(run, "mdl_dds_images.glb");
    const auto& gltf     = package.document.gltf;
    const auto& textures = package.Goldsrc()["textures"];
    const auto& first    = gltf["materials"][textures[0]["material"].get<int>()];
    const auto& second   = gltf["materials"][textures[1]["material"].get<int>()];

    Require(run.diagnostics.empty(), "DDS images load without diagnostics");

    const auto IsFilledWith = [&](const std::vector<std::uint8_t>& texels, const TestTexel& texel) {
        for (std::size_t i = 0; i < texels.size(); ++i)
        {
            if (texels[i] != texel[i % texel.size()])
                return false;
        }

        return texels.size() == s_DDSSize * s_DDSSize * texel.size();
    };

    int width{}, height{};
    Require(IsFilledWith(DecodeTexture(package.document, first["pbrMetallicRoughness"]["baseColorTexture"]["index"].get<int>(), width, height), s_ReplaceTexel), "the BC7 replacement, with its alpha");
    Require(IsFilledWith(DecodeTexture(package.document, first["normalTexture"]["index"].get<int>(), width, height), s_NormalTexel), "the BC1 normal map");

    const auto& specularMap = first["extras"]["goldsrc"]["specularMap"];
    Require(IsFilledWith(DecodeImage(package.document, specularMap["image"].get<int>(), GoldSrcRender::RGBABytes, width, height), s_SpecularTexel), "the BC7 specular map, its values as stored");

    const auto& floatTexture = gltf["textures"][second["pbrMetallicRoughness"]["baseColorTexture"]["index"].get<int>()];
    const auto  floatTexels  = DecodeImage(package.document, floatTexture["source"].get<int>(), GoldSrcRender::RGBABytes, width, height);
    Require(floatTexels[0] == 255 && floatTexels[1] == s_HalfLevel && floatTexels[2] == 0 && floatTexels[3] == 255, "the BC6H replacement, its values cut at 1");
    Require(!floatTexture.contains("extensions"), "a BC6H image has no DDS copy");

    //The external files, by the images naming them.
    const auto FindFile = [&](int image) -> const std::vector<std::uint8_t>& {
        const auto path  = "models/test/test_model/" + gltf["images"][image]["uri"].get<std::string>();
        const auto pFile = std::find_if(run.files.begin(), run.files.end(), [&path](const ConvertedFile& candidate) { return candidate.path == path; });
        Require(pFile != run.files.end(), "a DDS image is written where the GLB names it");

        return pFile->bytes;
    };

    const auto TextureDDS = [&](const json& textureInfo) {
        return gltf["textures"][textureInfo["index"].get<int>()]["extensions"]["MSFT_texture_dds"]["source"].get<int>();
    };

    Require(IsDDSCopy(FindFile(TextureDDS(first["pbrMetallicRoughness"]["baseColorTexture"])), replace, s_DXGIBC7SRGB), "the replacement's file is read as sRGB");
    Require(IsDDSCopy(FindFile(TextureDDS(first["normalTexture"])), normal, s_DXGIBC1), "the normal map's file is read as data");
    Require(IsDDSCopy(FindFile(specularMap["ddsImage"].get<int>()), specular, s_DXGIBC7), "the specular map's file is read as data");

    const auto& externalImages = package.manifest["externalImages"];
    Require(externalImages.size() == run.files.size() - 2 && externalImages.size() == 3, "the manifest lists every external image");

    for (const auto& image : externalImages)
    {
        const auto path     = "models/test/" + image["path"].get<std::string>();
        const auto IsListed = [&](const ConvertedFile& candidate) {
            return candidate.path == path && HashBytes(candidate.bytes) == image["sha256"];
        };
        Require(std::any_of(run.files.begin(), run.files.end(), IsListed), "an external image with its digest");
    }
}

//DDS files that decode without a copy, or do not decode: a file cut in its smaller mip levels, one whose size is no
//multiple of the blocks', and one cut in its largest level, which the lookup passes over.
static void TestDDSImageEdges()
{
    constexpr TestTexel     s_Texel{201, 101, 51, 129};
    constexpr std::uint32_t s_OddSize = 7;

    const auto file  = MakePlainTestMDL();
    const auto whole = MakeTestDDS(MakeBC7Block(s_Texel), s_DXGIBC7);

    auto cutMips = whole;
    cutMips.pop_back();

    auto odd = whole;
    PatchUInt32(odd, s_DDSWidthOffset, s_OddSize);

    auto cutImage = whole;
    cutImage.resize(s_DDSExtendedEnd + s_LargeBlockBytes);

    const std::string text = "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_a\"\n\"replacetexture\" \"models/test/a.dds\"\n}\n";

    const auto ConvertWith = [&](const std::vector<std::uint8_t>& dds) {
        CTestFileReader reader;
        reader.m_Files["models/test/a.dds"] = dds;

        TestRequest request;
        request.pModel        = &file.bytes;
        request.pMaterialFile = &text;
        request.pFileReader   = &reader;

        return ConvertModel(request);
    };

    for (const auto& dds : {cutMips, odd})
    {
        const auto run = ConvertWith(dds);
        Require(run.summary.statistics.materialImageCount == 1 && run.diagnostics.empty() && run.files.size() == 2, "a DDS file that only gives a PNG image");
    }

    //An array and a cube map, which GoldSrc does not load either.
    auto array = whole;
    PatchUInt32(array, s_DDSArraySizeOffset, 2);

    auto cubeMap = whole;
    PatchUInt32(cubeMap, s_DDSCaps2Offset, s_DDSCubeMapCaps);

    for (const auto& dds : {cutImage, array, cubeMap})
    {
        const auto run = ConvertWith(dds);
        Require(run.summary.statistics.materialImageCount == 0 && HasDiagnostic(run, DiagnosticCode::MissingMaterialImage), "a truncated DDS file and one of several images do not decode");
    }

    //The alpha mode of the extended header is kept.
    constexpr std::uint32_t s_PremultipliedAlpha = 2;
    auto                    premultiplied        = whole;
    PatchUInt32(premultiplied, s_DDSAlphaModeOffset, s_PremultipliedAlpha);
    const auto premultipliedRun = ConvertWith(premultiplied);
    Require(premultipliedRun.files.size() == 3 && ReadUInt32(premultipliedRun.files[1].bytes, s_DDSAlphaModeOffset) == s_PremultipliedAlpha, "the copy keeps the file's alpha mode");
}

//Pixel layouts of DDS files, decoded alone: a BC1 block whose rows differ, cut by an odd size, and 16-bit pixels with
//alpha.
static void TestDDSPixels()
{
    constexpr std::uint16_t         s_Red       = 0xF800;
    constexpr std::uint16_t         s_Blue      = 0x001F;
    constexpr std::uint32_t         s_CutWidth  = 3;
    constexpr std::uint32_t         s_CutHeight = 2;
    constexpr std::uint8_t          s_FirstRow  = 0x04; //Red, blue, red, red.
    constexpr std::uint8_t          s_SecondRow = 0x55; //Blue.
    const std::vector<std::uint8_t> block       = {s_Red & 0xFF, s_Red >> 8, s_Blue & 0xFF, s_Blue >> 8, s_FirstRow, s_SecondRow, 0, 0};

    auto blocks = MakeTestDDS(block, 0);
    PatchUInt32(blocks, s_DDSWidthOffset, s_CutWidth);
    PatchUInt32(blocks, s_DDSHeightOffset, s_CutHeight);

    const std::vector<std::uint8_t> blockTexels = {255, 0, 0, 255, 0, 0, 255, 255, 255, 0, 0, 255, 0, 0, 255, 255, 0, 0, 255, 255, 0, 0, 255, 255};

    DecodedImage image;
    Require(GoldSrcAssetConverter::DecodeImage(blocks.data(), blocks.size(), image) && image.width == s_CutWidth && image.height == s_CutHeight && image.texels == blockTexels, "a BC1 block, its rows top to bottom, cut to the image");

    constexpr std::size_t   s_PixelFormatOffset = 80;
    constexpr std::uint32_t s_RGBAlphaFlags     = 0x41;
    constexpr std::uint32_t s_PixelBits         = 16;
    constexpr std::uint32_t s_PixelFormat[]     = {s_RGBAlphaFlags, 0, s_PixelBits, 0x7C00, 0x03E0, 0x001F, 0x8000};
    auto                    pixels              = MakeTestDDS({}, 0);
    PatchUInt32(pixels, s_DDSWidthOffset, 2);
    PatchUInt32(pixels, s_DDSHeightOffset, 1);
    for (std::size_t i = 0; i < std::size(s_PixelFormat); ++i)
        PatchUInt32(pixels, s_PixelFormatOffset + i * sizeof(std::uint32_t), s_PixelFormat[i]);
    PatchUInt32(pixels, s_DDSFlagsOffset, s_DDSFlagsWithoutPitch);
    pixels.insert(pixels.end(), {0x00, 0xFC, 0x1F, 0x00}); //Opaque red, transparent blue.

    const std::vector<std::uint8_t> pixelTexels = {255, 0, 0, 255, 0, 0, 255, 0};
    Require(GoldSrcAssetConverter::DecodeImage(pixels.data(), pixels.size(), image) && image.texels == pixelTexels, "A1R5G5B5 pixels keep their alpha");
}

//The translucent replacement TestBlendedMaterials draws texture 1 as: s_GlassSize texels square, its colors starting at
//s_GlassFirstByte, its alpha s_GlassAlpha.
constexpr std::uint32_t s_GlassSize      = 2;
constexpr std::uint8_t  s_GlassFirstByte = 150;
constexpr std::uint8_t  s_GlassAlpha     = 128;

//Textures with MDLTextureAlpha are blended by the alpha of their base color, whether the model or its material file
//flags them, without an alpha cutoff: texture 0, flagged by the model and also masked, is blended, as the masked texels
//of its own image are transparent either way; texture 1, flagged by the material file, is drawn as a replacement whose
//translucent alpha the package keeps.
static void TestBlendedMaterials()
{
    auto file = MakePlainTestMDL();
    PatchUInt32(file.bytes, file.textures + s_TextureFlagsOffset, MDLTextureAlpha | MDLTextureMasked);

    const std::string text = "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_b\"\n\"flags\" \"STUDIO_NF_ALPHA\"\n\"replacetexture\" \"models/test/glass.png\"\n}\n";

    auto glass = MakeTestTexels(s_GlassSize, s_GlassSize, s_GlassFirstByte);
    for (std::size_t i = s_AlphaChannel; i < glass.size(); i += GoldSrcRender::RGBABytes)
        glass[i] = s_GlassAlpha;

    CTestFileReader reader;
    reader.m_Files["models/test/glass.png"] = EncodeTestPNG(glass, s_GlassSize, s_GlassSize);

    TestRequest request;
    request.pModel        = &file.bytes;
    request.pMaterialFile = &text;
    request.pFileReader   = &reader;

    const auto  package  = ReadPackage(ConvertModel(request), "mdl_blended_materials.glb");
    const auto& gltf     = package.document.gltf;
    const auto& textures = package.Goldsrc()["textures"];
    const auto& masked   = gltf["materials"][textures[0]["material"].get<int>()];
    const auto& replaced = gltf["materials"][textures[1]["material"].get<int>()];
    const auto  flags    = textures[1]["flags"].get<std::uint32_t>() | MDLTextureAlpha;

    Require(masked["alphaMode"] == "BLEND", "the model's alpha flag blends its texture, though masked");
    Require(replaced["alphaMode"] == "BLEND" && replaced["extras"]["goldsrc"]["flags"] == flags, "the material file's alpha flag blends the texture");
    Require(!masked.contains("alphaCutoff") && !replaced.contains("alphaCutoff"), "blended materials have no alpha cutoff");

    int        width{}, height{};
    const auto drawn = DecodeTexture(package.document, replaced["pbrMetallicRoughness"]["baseColorTexture"]["index"].get<int>(), width, height);
    Require(drawn == glass, "the replacement keeps its translucent alpha");
}

constexpr char   s_EmissiveStrengthExtension[] = "KHR_materials_emissive_strength";
constexpr double s_ExpectedFullbrightStrength  = 4.0;

static void CheckEmissiveMaterial(const json& material, bool bFullbright)
{
    Require(material.contains("emissiveTexture") && material.contains("emissiveFactor"), "the material exports an emissive texture and factor");
    const auto& pbr = material.at("pbrMetallicRoughness");
    Require(json::array({0, 0, 0, 1}) == pbr.at("baseColorFactor") && json::array({1, 1, 1}) == material.at("emissiveFactor"), "only emission supplies the texture color");
    Require(pbr.at("baseColorTexture") == material.at("emissiveTexture"), "emission and alpha share the texture and transforms");
    const bool bHasStrength = material.contains("extensions") && material.at("extensions").contains(s_EmissiveStrengthExtension);
    Require(bFullbright == bHasStrength, "only fullbright textures have an emission multiplier");
    if (bFullbright)
        Require(s_ExpectedFullbrightStrength == material.at("extensions").at(s_EmissiveStrengthExtension).at("emissiveStrength"), "fullbright emission strength");
}

//Fullbright alone keeps the original image and coverage. An external replacement keeps its own translucent alpha.
static void TestFullbrightMaterials()
{
    auto file = MakePlainTestMDL();
    PatchUInt32(file.bytes, file.textures + s_TextureFlagsOffset, MDLTextureFullbright);
    const auto  plain  = ReadPackage(ConvertModel(file.bytes), "mdl_fullbright.glb");
    const auto& opaque = plain.document.gltf.at("materials").at(0);
    CheckEmissiveMaterial(opaque, true);
    Require(UsesExtension(plain.document.gltf, s_EmissiveStrengthExtension), "declare the emissive strength extension");
    Require("OPAQUE" == opaque.value("alphaMode", "OPAQUE") && !opaque.contains("alphaCutoff"), "fullbright alone stays opaque");
    Require(!plain.document.gltf.at("materials").at(1).contains("emissiveTexture"), "ordinary materials stay lit");

    PatchUInt32(file.bytes, file.textures + s_TextureFlagsOffset, MDLTextureFullbright | MDLTextureMasked);
    file.bytes[file.textureData] = s_TestMaskedIndex;
    PatchUInt32(file.bytes, file.textures + TestMDLTextureBytes + s_TextureFlagsOffset, MDLTextureAlpha);
    const std::string text  = "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_b\"\n\"flags\" \"STUDIO_NF_FULLBRIGHT\"\n\"replacetexture\" \"models/test/glass.png\"\n}\n";
    auto              glass = MakeTestTexels(s_GlassSize, s_GlassSize, s_GlassFirstByte);
    glass[s_AlphaChannel]   = s_GlassAlpha;
    CTestFileReader reader;
    reader.m_Files["models/test/glass.png"] = EncodeTestPNG(glass, s_GlassSize, s_GlassSize);
    TestRequest request;
    request.pModel        = &file.bytes;
    request.pMaterialFile = &text;
    request.pFileReader   = &reader;

    const auto  package = ReadPackage(ConvertModel(request), "mdl_fullbright_alpha.glb");
    const auto& gltf    = package.document.gltf;
    const auto& masked  = gltf.at("materials").at(0);
    const auto& blended = gltf.at("materials").at(1);
    CheckEmissiveMaterial(masked, true);
    CheckEmissiveMaterial(blended, true);
    const auto& used = gltf.at("extensionsUsed");
    Require(1 == std::count(used.begin(), used.end(), s_EmissiveStrengthExtension), "declare the strength extension exactly once for multiple materials");
    Require("MASK" == masked.at("alphaMode") && s_TestAlphaCutoff == masked.value("alphaCutoff", s_TestAlphaCutoff), "fullbright retains the mask cutoff");
    Require("BLEND" == blended.at("alphaMode") && !blended.contains("alphaCutoff"), "fullbright retains alpha blending");
    const auto texture = masked.at("emissiveTexture").at("index").get<int>();
    Require(package.Goldsrc().at("textures").at(0).at("image") == gltf.at("textures").at(texture).at("source"), "the masked texture uses its original image");
    int width{}, height{};
    Require(0 == DecodeBaseColor(package.document, masked, width, height).at(s_AlphaChannel), "the masked texel stays transparent");
    Require(glass == DecodeBaseColor(package.document, blended, width, height), "fullbright preserves the replacement RGBA");
}

//Additive takes precedence over alpha and mask. The two glTF slots share a derived image and UVs, while the source
//images and the normal column of a packed replacement retain their original texels.
static void TestAdditiveMaterials()
{
    //Only texture 0 is also fullbright; the first two texels of its derived image are checked.
    constexpr std::uint32_t s_FullbrightTextureIndex = 0;
    constexpr std::size_t   s_CheckedTexels          = 2;

    auto file = MakeTestMDL();
    PatchUInt32(file.bytes, file.textures + s_TextureFlagsOffset, MDLTextureAdditive | MDLTextureMasked | MDLTextureAlpha | MDLTextureFullbright);
    PatchTextureName(file, 1, "Packed_D1_N0");

    constexpr std::uint8_t                                    s_OrangeIndex = 1;
    constexpr std::array<std::uint8_t, s_TestPaletteChannels> s_Orange{128, 64, 0};

    const auto palette               = file.textureData + TestMDLTextureSize * TestMDLTextureSize;
    file.bytes[file.textureData]     = s_OrangeIndex;
    file.bytes[file.textureData + 1] = s_TestMaskedIndex;
    std::copy(s_Orange.begin(), s_Orange.end(), file.bytes.begin() + palette + s_OrangeIndex * s_TestPaletteChannels);

    const std::string text = "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"Packed_D1_N0\"\n\"flags\" \"STUDIO_NF_ADDITIVE\"\n\"replacetexture\" \"models/test/glow.png\"\n}\n";
    //A zero source alpha alone does not suppress additive RGB.
    constexpr std::uint32_t         s_GlowSize = 2;
    const std::vector<std::uint8_t> glow{
        0, 0, 0, 255, 0, 255, 0, 0,
        32, 32, 32, 255, 255, 112, 169, 255};
    CTestFileReader reader;
    reader.m_Files["models/test/glow.png"] = EncodeTestPNG(glow, s_GlowSize, s_GlowSize);

    TestRequest request;
    request.pModel        = &file.bytes;
    request.pMaterialFile = &text;
    request.pFileReader   = &reader;

    const auto  package  = ReadPackage(ConvertModel(request), "mdl_additive_materials.glb");
    const auto& gltf     = package.document.gltf;
    const auto& textures = package.Goldsrc()["textures"];
    const auto& masked   = gltf["materials"][textures[0]["material"].get<int>()];
    const auto& replaced = gltf["materials"][textures[1]["material"].get<int>()];
    for (const auto& material : gltf["materials"])
    {
        Require("BLEND" == material.value("alphaMode", "") && !material.contains("alphaCutoff"), "additive uses blend without a cutoff");
        const bool bFullbright = s_FullbrightTextureIndex == material.at("extras").at("goldsrc").at("textureIndex");
        CheckEmissiveMaterial(material, bFullbright);
    }

    //Linear peak of sRGB 128 is 0.216, and the green to red ratio is 0.237 in linear space.
    constexpr std::array<std::uint8_t, s_CheckedTexels * GoldSrcRender::RGBABytes> s_Expected{255, 134, 0, 55, 0, 0, 0, 0};

    int        width{}, height{};
    const auto drawn = DecodeBaseColor(package.document, masked, width, height);
    Require(drawn.size() >= s_Expected.size() && std::equal(s_Expected.begin(), s_Expected.end(), drawn.begin()), "linear peak alpha, normalized emission and transparent masked texel");
    const auto original = DecodeImage(package.document, textures[0]["image"].get<int>(), GoldSrcRender::RGBABytes, width, height);
    Require(std::equal(s_Orange.begin(), s_Orange.end(), original.begin()), "the original palette image stays available");

    const std::vector<std::uint8_t> expected{
        0, 0, 0, 0, 0, 255, 0, 255,
        255, 255, 255, 4, 255, 112, 169, 255};
    Require(expected == DecodeBaseColor(package.document, replaced, width, height), "black, saturated, dim and full intensity replacement texels");
    Require(ReadTextureOffset(replaced.at("emissiveTexture")).has_value(), "the emissive map selects the diffuse column");
    Require(glow == DecodeTexture(package.document, replaced.at("normalTexture").at("index").get<int>(), width, height), "the normal map still samples the packed source");

    PatchUInt32(file.bytes, file.textures + TestMDLTextureBytes + s_TextureFlagsOffset, MDLTextureMasked);
    const auto  cutout         = ReadPackage(ConvertModel(request), "mdl_additive_masked.glb");
    const auto& cutoutMaterial = cutout.document.gltf.at("materials").at(cutout.Goldsrc()["textures"][1]["material"].get<int>());
    auto        maskedGlow     = expected;
    std::fill_n(maskedGlow.begin() + GoldSrcRender::RGBABytes, GoldSrcRender::RGBABytes, 0);
    Require(maskedGlow == DecodeBaseColor(cutout.document, cutoutMaterial, width, height), "a mask discards the transparent green replacement texel");
}

//Glass (docs/MDLConversion.md, "Glass"): the glass texture list of the tests, naming the test model's first texture,
//whatever the case, the built-in list's glass texture of glassgibs.mdl and the tolerance of the tint.
constexpr char   s_GlassTexturesList[]      = R"({"textures": ["SKIN_A"]})";
constexpr char   s_ReorderedGlassTextures[] = R"({"textures": ["skin_a", "Skin_A"]})";
constexpr char   s_OtherGlassTextures[]     = R"({"textures": ["skin_b"]})";
constexpr char   s_InvalidGlassTextures[]   = R"({"textures": "skin_a"})";
constexpr char   s_GlassTextureName[]       = "Skin_A.BMP";
constexpr char   s_BuiltInGlassTexture[]    = "chome_glass.bmp";
constexpr char   s_GlassMaterialName[]      = "Skin_A.BMP_glass";
constexpr double s_ExpectedGlassIOR         = 1.5;
constexpr double s_ExpectedTransmission     = 1;
constexpr double s_TintTolerance            = 1e-6;
constexpr double s_TestChannelMax           = 255.0;
constexpr char   s_GlassWordTextureName[]   = "Mask_GLASS1.bmp";

static const json s_ClearFactor = json::array({1.0, 1.0, 1.0, 1.0});

//The sRGB decoding of a channel in [0, 1], written out again rather than taken from SRGBToLinear, so that the tint is
//checked against a reference independent of the conversion.
static double DecodeSRGB(double value)
{
    constexpr double s_LinearSegmentEnd = 0.04045;
    constexpr double s_LinearSlope      = 12.92;
    constexpr double s_Offset           = 0.055;
    constexpr double s_Gamma            = 2.4;

    return value <= s_LinearSegmentEnd ? value / s_LinearSlope : std::pow((value + s_Offset) / (1 + s_Offset), s_Gamma);
}

//Whether material is thin glass, whatever its tint, that names its glTF texture glassTexture without sampling it.
static bool IsThinGlassMaterial(const json& material)
{
    const auto& goldsrc = material["extras"]["goldsrc"];
    const auto& pbr     = material["pbrMetallicRoughness"];

    const bool bGlassExtras = goldsrc.value("glass", false) && goldsrc.contains("occludesLights") && !goldsrc["occludesLights"].get<bool>() && goldsrc.contains("glassTexture");
    const bool bExtensions  = material.contains("extensions") && material["extensions"].contains(TransmissionExtension) && material["extensions"].contains(IorExtension);

    if (!bGlassExtras || !bExtensions || pbr.contains("baseColorTexture"))
        return false;

    return material["extensions"][TransmissionExtension]["transmissionFactor"] == s_ExpectedTransmission &&
        material["extensions"][IorExtension]["ior"] == s_ExpectedGlassIOR && pbr["roughnessFactor"] == 0 && pbr["metallicFactor"] == 0;
}

//Whether material is glass that lets all light through and emits none.
static bool IsClearGlassMaterial(const json& material)
{
    return IsThinGlassMaterial(material) && material["pbrMetallicRoughness"].value("baseColorFactor", s_ClearFactor) == s_ClearFactor && !material.contains("emissiveFactor");
}

//Whether material is glass, tinted by the square root of the average linear color of the texels of its glTF texture
//glassTexture.
static bool IsGlassMaterial(const Document& document, const json& material)
{
    if (!IsThinGlassMaterial(material))
        return false;

    const auto& pbr = material["pbrMetallicRoughness"];

    int        width{}, height{};
    const auto texels = DecodeTexture(document, material["extras"]["goldsrc"]["glassTexture"].get<int>(), width, height);
    const auto count  = texels.size() / GoldSrcRender::RGBABytes;

    bool bTint = count != 0;

    for (std::size_t channel = 0; channel < s_TestPaletteChannels; ++channel)
    {
        double sum{};

        for (std::size_t i = 0; i < count; ++i)
            sum += DecodeSRGB(texels[i * GoldSrcRender::RGBABytes + channel] / s_TestChannelMax);

        const double expected = std::sqrt(sum / static_cast<double>(count));
        bTint                 = bTint && std::fabs(pbr["baseColorFactor"][channel].get<double>() - expected) < s_TintTolerance;
    }

    return bTint && pbr["baseColorFactor"][s_AlphaChannel] == 1;
}

//A texture on the glass texture list, named whatever the case of its letters and with or without ".bmp", becomes thin
//glass, its material named after it; another texture keeps its material. The built-in list applies without a list, a
//masked texture is no glass, and bExportGlass false exports none. The list is part of the cache key, whatever the order
//and case of its names, and one that is not valid is InvalidRequest, even without glass.
static void TestGlassMaterials()
{
    auto file = MakePlainTestMDL();
    PatchTextureName(file, 0, s_GlassTextureName);

    TestRequest request;
    request.pModel          = &file.bytes;
    request.szGlassTextures = s_GlassTexturesList;

    const auto  run     = ConvertModel(request);
    const auto  package = ReadPackage(run, "mdl_glass_materials.glb");
    const auto& gltf    = package.document.gltf;
    const auto& glass   = gltf["materials"][package.Goldsrc()["textures"][0]["material"].get<int>()];
    const auto& plain   = gltf["materials"][package.Goldsrc()["textures"][1]["material"].get<int>()];

    Require(IsGlassMaterial(package.document, glass) && glass["name"] == s_GlassMaterialName, "a texture on the list becomes glass named after it");
    Require(glass["extras"]["goldsrc"]["textureIndex"] == 0, "the glass material keeps its texture index");
    Require(plain["extensions"].size() == 1 && IsDiffuseMaterial(plain) && plain["pbrMetallicRoughness"].contains("baseColorTexture"), "a texture off the list keeps its material");
    Require(!glass["extensions"].contains(s_SpecularExtension) && UsesExtension(gltf, s_SpecularExtension), "glass keeps its specular reflection");
    Require(UsesExtension(gltf, TransmissionExtension) && UsesExtension(gltf, IorExtension), "the glass extensions are declared");

    //The built-in list names the glass texture of glassgibs.mdl.
    auto gibs = MakePlainTestMDL();
    PatchTextureName(gibs, 0, s_BuiltInGlassTexture);

    const auto builtIn = ReadPackage(ConvertModel(gibs.bytes), "mdl_glass_builtin.glb");
    Require(IsGlassMaterial(builtIn.document, builtIn.document.gltf["materials"][0]), "the built-in list applies without a list");

    //A masked texture's holes are alpha tested, which glass would lose.
    auto masked = file;
    PatchUInt32(masked.bytes, masked.textures + s_TextureFlagsOffset, MDLTextureMasked);

    auto maskedRequest   = request;
    maskedRequest.pModel = &masked.bytes;

    const auto maskedPackage = ReadPackage(ConvertModel(maskedRequest), "mdl_glass_masked.glb");
    Require(maskedPackage.document.gltf["materials"][0]["alphaMode"] == "MASK", "a masked texture is no glass");

    //An additive texture on the list is glass too, clear and naming its diffuse image, not the additive image the
    //converter would derive from it, whose colors are scaled to full intensity: its texels, all of palette entry 0, take
    //an unsaturated color that the scaling changes.
    constexpr std::array<std::uint8_t, s_TestPaletteChannels> s_UnsaturatedColor{128, 64, 32};

    auto additive = file;
    PatchUInt32(additive.bytes, additive.textures + s_TextureFlagsOffset, MDLTextureAdditive);
    std::copy(s_UnsaturatedColor.begin(), s_UnsaturatedColor.end(), additive.bytes.begin() + additive.textureData + TestMDLTextureSize * TestMDLTextureSize);

    auto additiveRequest   = request;
    additiveRequest.pModel = &additive.bytes;

    const auto  additivePackage = ReadPackage(ConvertModel(additiveRequest), "mdl_glass_additive.glb");
    const auto& additiveGlass   = additivePackage.document.gltf["materials"][0];
    Require(IsClearGlassMaterial(additiveGlass), "an additive texture on the list is clear glass");

    int        width{}, height{};
    const auto texels = DecodeTexture(additivePackage.document, additiveGlass["extras"]["goldsrc"]["glassTexture"].get<int>(), width, height);
    Require(std::equal(s_UnsaturatedColor.begin(), s_UnsaturatedColor.end(), texels.begin()), "the glass of an additive texture names its diffuse image");

    auto noGlass                 = request;
    noGlass.options.bExportGlass = false;

    const auto noGlassRun = ConvertModel(noGlass);
    const auto unglazed   = ReadPackage(noGlassRun, "mdl_glass_off.glb");
    Require(!UsesExtension(unglazed.document.gltf, TransmissionExtension), "without glass, no texture becomes glass");
    Require(std::string(noGlassRun.summary.szCacheKey) != run.summary.szCacheKey, "turning glass off changes the cache key");

    auto reordered            = request;
    reordered.szGlassTextures = s_ReorderedGlassTextures;
    Require(std::string(ConvertModel(reordered).summary.szCacheKey) == run.summary.szCacheKey, "the same names give the same cache key");

    auto other            = request;
    other.szGlassTextures = s_OtherGlassTextures;
    Require(std::string(ConvertModel(other).summary.szCacheKey) != run.summary.szCacheKey, "another list changes the cache key");

    auto invalid            = noGlass;
    invalid.szGlassTextures = s_InvalidGlassTextures;
    Require(ConvertModel(invalid).summary.error == ConversionError::InvalidRequest, "a list that is not valid fails the conversion, even without glass");
    Require(ComputeModelCacheKey(invalid).summary.error == ConversionError::InvalidRequest, "a list that is not valid fails the cache key");
}

//An additive texture with "glass" in its name, whatever its case, or with "Lens" or "_lens", as written, becomes clear thin glass without being on the glass
//texture list. A texture that is not additive, is fullbright or is masked as well, or has another name does not, nor
//does any with bExportGlass false.
static void TestGlassReflectionTextures()
{
    const auto IsGlassWith = [](const char* szName, std::uint32_t flags, bool bExportGlass) {
        auto file = MakePlainTestMDL();
        PatchTextureName(file, 0, szName);
        PatchUInt32(file.bytes, file.textures + s_TextureFlagsOffset, flags);

        TestRequest request;
        request.pModel               = &file.bytes;
        request.szGlassTextures      = s_OtherGlassTextures;
        request.options.bExportGlass = bExportGlass;

        const auto  package  = ReadPackage(ConvertModel(request), "mdl_glass_reflections.glb");
        const auto& material = package.document.gltf["materials"][0];
        Require(material["extras"]["goldsrc"]["flags"] == flags, "the material keeps the flags of its texture");

        return IsClearGlassMaterial(material);
    };

    Require(IsGlassWith(s_GlassWordTextureName, MDLTextureAdditive, true), "an additive texture named after glass is clear glass");
    Require(IsGlassWith(s_GlassWordTextureName, MDLTextureAdditive | MDLTextureChrome, true), "an additive chrome texture named after glass is clear glass");
    Require(IsGlassWith("Goggle_Lens.bmp", MDLTextureAdditive, true), "an additive texture of a lens is clear glass");
    Require(IsGlassWith("GoggleLens.bmp", MDLTextureAdditive, true), "a lens needs no separator before a capital");
    Require(IsGlassWith("goggle_lens.bmp", MDLTextureAdditive, true), "a lens in lower case follows a separator");
    Require(!IsGlassWith("gogglelens.bmp", MDLTextureAdditive, true), "the letters of a lens within a word are no glass");
    Require(!IsGlassWith(s_GlassWordTextureName, 0, true), "a texture that is not additive is no glass for its name");
    Require(!IsGlassWith(s_GlassWordTextureName, MDLTextureAdditive | MDLTextureFullbright, true), "a fullbright texture glows");
    Require(!IsGlassWith(s_GlassWordTextureName, MDLTextureAdditive | MDLTextureMasked, true), "a masked texture is no glass");
    Require(!IsGlassWith(s_GlassTextureName, MDLTextureAdditive, true), "an additive texture of another name is no glass");
    Require(!IsGlassWith(s_GlassWordTextureName, MDLTextureAdditive, false), "without glass, no texture becomes glass");
}

//The size of the images the converter encodes in these tests, the smallest it does, and the levels and bytes of their
//BC7 blocks: 16 for every 4 by 4 texels, and at least one block a level.
constexpr std::uint32_t s_EncodedSize     = 256;
constexpr std::uint32_t s_EncodedLevels   = 9;
constexpr std::uint32_t s_BlockSize       = 4;
constexpr std::uint8_t  s_EncodedAlphaMin = 128;

//An opaque or, with bAlpha, translucent image of smooth gradients with a little noise, as painted textures have. Whole
//numbers only: every platform makes the same one.
static DecodedImage MakeGradientImage(std::uint32_t width, std::uint32_t height, bool bAlpha)
{
    constexpr std::uint32_t s_NoiseFactor = 2654435761u;
    constexpr unsigned      s_NoiseShift  = 29;
    constexpr std::uint32_t s_ColorRange  = 240;

    DecodedImage image;
    image.width  = width;
    image.height = height;

    for (std::uint32_t y = 0; y < height; ++y)
    {
        for (std::uint32_t x = 0; x < width; ++x)
        {
            const auto noise = (y * width + x) * s_NoiseFactor >> s_NoiseShift;
            const auto red   = x * s_ColorRange / width + noise;
            const auto green = y * s_ColorRange / height + noise;
            const auto blue  = (x + y) * s_ColorRange / (width + height) + noise;
            const auto alpha = bAlpha ? x * s_ColorRange / width : s_TestOpaqueAlpha;

            for (const auto channel : {red, green, blue, alpha})
                image.texels.push_back(static_cast<std::uint8_t>(channel));
        }
    }

    return image;
}

static std::vector<std::uint8_t> EncodeTestPNG(const DecodedImage& image)
{
    return EncodeTestPNG(image.texels, image.width, image.height);
}

static std::vector<std::uint8_t> EncodeTestTGA(const DecodedImage& image)
{
    return EncodeTestTGA(image.texels, image.width, image.height);
}

//The texels of a level of a BC7 file, decoded by FreeImage from a file of that level alone.
static DecodedImage DecodeBC7Level(const std::vector<std::uint8_t>& dds, std::uint32_t level)
{
    auto width  = ReadUInt32(dds, s_DDSWidthOffset);
    auto height = ReadUInt32(dds, s_DDSHeightOffset);
    auto offset = s_DDSExtendedEnd;

    const auto GetBytes = [&] {
        return std::size_t((width + s_BlockSize - 1) / s_BlockSize) * ((height + s_BlockSize - 1) / s_BlockSize) * s_LargeBlockBytes;
    };

    for (std::uint32_t i = 0; i < level; ++i)
    {
        offset += GetBytes();
        width  = std::max(width / 2, 1u);
        height = std::max(height / 2, 1u);
    }

    std::vector<std::uint8_t> single(dds.begin(), dds.begin() + s_DDSExtendedEnd);
    PatchUInt32(single, s_DDSWidthOffset, width);
    PatchUInt32(single, s_DDSHeightOffset, height);
    PatchUInt32(single, s_DDSMipOffset, 1);
    single.insert(single.end(), dds.begin() + offset, dds.begin() + offset + GetBytes());

    DecodedImage image;
    Require(GoldSrcAssetConverter::DecodeImage(single.data(), single.size(), image) && image.width == width && image.height == height, "a level of an encoded image decodes");

    return image;
}

//The peak signal-to-noise ratio of actual to expected, over every channel.
static double GetPSNR(const DecodedImage& expected, const DecodedImage& actual)
{
    constexpr double s_Peak       = 255;
    constexpr double s_DecibelBel = 10;
    constexpr double s_MinError   = 1e-6;

    Require(expected.texels.size() == actual.texels.size(), "images of one size compare");

    double sum = 0;

    for (std::size_t i = 0; i < expected.texels.size(); ++i)
    {
        const auto difference = double(expected.texels[i]) - actual.texels[i];
        sum += difference * difference;
    }

    return s_DecibelBel * std::log10(s_Peak * s_Peak / std::max(sum / static_cast<double>(expected.texels.size()), s_MinError));
}

//The part of the texels of image that pass the alpha test.
static double GetAlphaCoverage(const DecodedImage& image)
{
    std::size_t passing = 0;

    for (std::size_t i = s_AlphaChannel; i < image.texels.size(); i += GoldSrcRender::RGBABytes)
        passing += image.texels[i] >= s_EncodedAlphaMin;

    return static_cast<double>(passing * GoldSrcRender::RGBABytes) / static_cast<double>(image.texels.size());
}

//An image with holes: scattered opaque texels, two in five, the others transparent; and the level that shows whether
//averaging has thinned them out.
constexpr std::uint32_t s_LeavesLevel = 3;

static DecodedImage MakeLeavesImage()
{
    constexpr std::uint32_t s_LeavesSeed   = 2796;
    constexpr std::uint32_t s_LeavesPeriod = 5;
    constexpr std::uint32_t s_LeavesFilled = 2;

    auto         image = MakeGradientImage(s_EncodedSize, s_EncodedSize, false);
    std::mt19937 random(s_LeavesSeed);

    for (std::size_t i = s_AlphaChannel; i < image.texels.size(); i += GoldSrcRender::RGBABytes)
        image.texels[i] = random() % s_LeavesPeriod < s_LeavesFilled ? s_TestOpaqueAlpha : 0;

    return image;
}

//Mip levels: colors are averaged as light and data as it is, every size is halved rounding down with each texel of an
//odd size counted, and a masked image keeps its coverage.
static void TestSmallerMipLevels()
{
    constexpr std::uint8_t  s_AverageLight = 188;
    constexpr std::uint8_t  s_AverageData  = 128;
    constexpr std::uint32_t s_Width        = 12;
    constexpr std::uint32_t s_Height       = 4;

    DecodedImage checkers;
    checkers.width = checkers.height = 2;
    checkers.texels                  = {255, 255, 255, 255, 0, 0, 0, 0, 0, 0, 0, 0, 255, 255, 255, 255};

    const auto light = MakeSmallerMipLevels(checkers, TextureEncoding::SRGB, false);
    const auto data  = MakeSmallerMipLevels(checkers, TextureEncoding::Linear, false);
    Require(light.size() == 1 && light[0].texels == std::vector<std::uint8_t>({s_AverageLight, s_AverageLight, s_AverageLight, s_AverageData}), "colors average as light, alpha as it is");
    Require(data.size() == 1 && data[0].texels == std::vector<std::uint8_t>(GoldSrcRender::RGBABytes, s_AverageData), "data averages as it is");

    const auto                                                 levels = MakeSmallerMipLevels(MakeGradientImage(s_Width, s_Height, false), TextureEncoding::Linear, false);
    const std::vector<std::pair<std::uint32_t, std::uint32_t>> sizes{{6, 2}, {3, 1}, {1, 1}};
    Require(levels.size() == sizes.size(), "levels down to one texel");

    for (std::size_t i = 0; i < sizes.size(); ++i)
        Require(levels[i].width == sizes[i].first && levels[i].height == sizes[i].second, "every level has half the size of the one before");

    //A third of a row of three lights the texel it becomes, wherever it is.
    constexpr std::uint8_t s_Third = 85;

    for (std::size_t lit = 0; lit < s_PositionComponents; ++lit)
    {
        DecodedImage row;
        row.width  = s_PositionComponents;
        row.height = 1;
        row.texels.resize(s_PositionComponents * GoldSrcRender::RGBABytes);
        std::fill_n(row.texels.begin() + lit * GoldSrcRender::RGBABytes, GoldSrcRender::RGBABytes, s_TestOpaqueAlpha);

        Require(MakeSmallerMipLevels(row, TextureEncoding::Linear, false)[0].texels == std::vector<std::uint8_t>(GoldSrcRender::RGBABytes, s_Third), "every texel of an odd size counts alike");
    }

    //Halving five texels, each new one covers two and a half: (0 + 50 + 100 / 2) / 2.5 and (100 / 2 + 150 + 200) / 2.5.
    constexpr std::uint8_t s_FiveTexels[]   = {0, 50, 100, 150, 200};
    constexpr std::uint8_t s_FiveAverages[] = {40, 160};

    DecodedImage five;
    five.width  = static_cast<std::uint32_t>(std::size(s_FiveTexels));
    five.height = 1;

    for (const auto texel : s_FiveTexels)
        five.texels.insert(five.texels.end(), GoldSrcRender::RGBABytes, texel);

    std::vector<std::uint8_t> averages;

    for (const auto average : s_FiveAverages)
        averages.insert(averages.end(), GoldSrcRender::RGBABytes, average);

    Require(MakeSmallerMipLevels(five, TextureEncoding::Linear, false)[0].texels == averages, "a texel split between two counts for its part in each");

    //One texel in four is opaque. The averages of the left three quarters and of the right one, 63.75 and 64.25, both
    //round to 64, but only those of the right one pass.
    constexpr std::uint32_t s_FaintSize  = 8;
    constexpr std::uint32_t s_FaintStart = 6;
    constexpr std::uint8_t  s_FaintAlpha = 2;
    constexpr double        s_OneInFour  = 0.25;

    auto faint = MakeGradientImage(s_FaintSize, s_FaintSize, false);

    for (std::uint32_t y = 0; y < s_FaintSize; ++y)
    {
        for (std::uint32_t x = 0; x < s_FaintSize; ++x)
        {
            const bool bOpaque = x % 2 == 0 && y % 2 == 0;
            const bool bFaint  = x % 2 == 1 && y % 2 == 1 && x >= s_FaintStart;

            faint.texels[(y * s_FaintSize + x) * GoldSrcRender::RGBABytes + s_AlphaChannel] = bOpaque ? s_TestOpaqueAlpha : (bFaint ? s_FaintAlpha : 0);
        }
    }

    Require(GetAlphaCoverage(faint) == s_OneInFour && GetAlphaCoverage(MakeSmallerMipLevels(faint, TextureEncoding::SRGB, true)[0]) == s_OneInFour, "alphas that round alike are told apart");

    //Averaging alone thins out scattered leaves.
    constexpr double      s_CoverageError = 0.13;
    constexpr double      s_ThinCoverage  = 0.1;
    constexpr std::size_t s_CheckedLevels = 5;

    const auto leaves       = MakeLeavesImage();
    const auto coverage     = GetAlphaCoverage(leaves);
    const auto plainLevels  = MakeSmallerMipLevels(leaves, TextureEncoding::SRGB, false);
    const auto maskedLevels = MakeSmallerMipLevels(leaves, TextureEncoding::SRGB, true);
    Require(GetAlphaCoverage(plainLevels[s_LeavesLevel - 1]) < s_ThinCoverage, "averaged leaves thin out");

    for (std::size_t i = 0; i < s_CheckedLevels; ++i)
        Require(std::abs(GetAlphaCoverage(maskedLevels[i]) - coverage) < s_CoverageError, "the levels of a masked image keep its coverage");
}

//The DDS image of a texture of gltf, -1 without one.
static int GetTextureDDS(const json& gltf, const json& textureInfo)
{
    const auto& texture = gltf["textures"][textureInfo["index"].get<int>()];

    return texture.contains("extensions") ? texture["extensions"]["MSFT_texture_dds"]["source"].get<int>() : -1;
}

//The file of an external image of the test model's package.
static const std::vector<std::uint8_t>& FindExternalFile(const MDLRun& run, const json& gltf, int image)
{
    const auto path  = "models/test/test_model/" + gltf["images"][image]["uri"].get<std::string>();
    const auto pFile = std::find_if(run.files.begin(), run.files.end(), [&path](const ConvertedFile& candidate) { return candidate.path == path; });
    Require(pFile != run.files.end(), "an external image is written where the GLB names it");

    return pFile->bytes;
}

//The external images a package writes: every file but the GLB and the manifest.
static std::size_t GetExternalImageCount(const MDLRun& run)
{
    return run.files.size() - s_ConvertedFileCount;
}

//The images of a material file that are no DDS files: each stays embedded as PNG and is also written as BC7, with mip
//levels, colors as sRGB and the other maps as data, once for all the textures that name it. The digests of the files
//hold on every platform.
static void TestEncodedImages()
{
    //A block of the smallest levels covers most of the image's gradients, more than its two colors blend.
    constexpr double        s_MinPSNR      = 38;
    constexpr double        s_MinSmallPSNR = 20;
    constexpr std::uint32_t s_SmallLevel   = 3;

    const auto file     = MakePlainTestMDL();
    const auto replace  = MakeGradientImage(s_EncodedSize, s_EncodedSize, true);
    const auto normal   = MakeGradientImage(s_EncodedSize, s_EncodedSize, false);
    const auto specular = MakeGradientImage(s_EncodedSize * 2, s_EncodedSize, false);

    CTestFileReader reader;
    reader.m_Files["models/test/a.png"]   = EncodeTestPNG(replace);
    reader.m_Files["models/test/a_n.tga"] = EncodeTestTGA(normal);
    reader.m_Files["models/test/a_s.png"] = EncodeTestPNG(specular);
    reader.m_Files["models/test/a_p.png"] = EncodeTestPNG(normal);

    const std::string text =
        "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_a\"\n\"replacetexture\" \"models/test/a.png\"\n\"normaltexture\" \"models/test/a_n.tga\"\n"
        "\"parallaxtexture\" \"models/test/a_p.png\"\n\"speculartexture\" \"models/test/a_s.png\"\n}\n"
        "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_b\"\n\"replacetexture\" \"models/test/a.png\"\n}\n";

    TestRequest request;
    request.pModel        = &file.bytes;
    request.pMaterialFile = &text;
    request.pFileReader   = &reader;

    const auto  run       = ConvertModel(request);
    const auto  package   = ReadPackage(run, "mdl_encoded_images.glb");
    const auto& gltf      = package.document.gltf;
    const auto& textures  = package.Goldsrc()["textures"];
    const auto& first     = gltf["materials"][textures[0]["material"].get<int>()];
    const auto& second    = gltf["materials"][textures[1]["material"].get<int>()];
    const auto& goldsrc   = first["extras"]["goldsrc"];
    const auto& baseColor = first["pbrMetallicRoughness"]["baseColorTexture"];

    Require(run.diagnostics.empty(), "the images load without diagnostics");
    Require(GetExternalImageCount(run) == 3 && package.manifest["externalImages"].size() == 3, "an image named twice is written once");
    Require(GetTextureDDS(gltf, baseColor) == GetTextureDDS(gltf, second["pbrMetallicRoughness"]["baseColorTexture"]), "both textures name it");
    Require(!goldsrc["parallaxMap"].contains("ddsImage"), "a parallax map is not encoded");

    int width{}, height{};
    Require(DecodeTexture(package.document, baseColor["index"].get<int>(), width, height) == replace.texels, "the PNG image stays");

    struct EncodedMap
    {
        int                 image;
        const DecodedImage& source;
        std::uint32_t       format;
        std::uint32_t       levels;
        const char*         szSHA256;
    };

    const EncodedMap maps[] = {
        {GetTextureDDS(gltf, baseColor), replace, s_DXGIBC7SRGB, s_EncodedLevels, "b416b66cfffbbf58bc4f4966b79e1245c1223fe87cc6a85c361ea7b8865f292f"},
        {GetTextureDDS(gltf, first["normalTexture"]), normal, s_DXGIBC7, s_EncodedLevels, "b352f445513084eff989bc8c27bff7af643df8b6b5067ecee4c03651d5a55b62"},
        {goldsrc["specularMap"]["ddsImage"].get<int>(), specular, s_DXGIBC7, s_EncodedLevels + 1, "03a2ee103debbc304b8f8f13f1449c231976d052b4eddb74045eb172b9943502"},
    };

    for (const auto& map : maps)
    {
        const auto& dds      = FindExternalFile(run, gltf, map.image);
        const auto  encoding = map.format == s_DXGIBC7SRGB ? TextureEncoding::SRGB : TextureEncoding::Linear;
        Require(ReadUInt32(dds, s_DDSFormatOffset) == map.format && ReadUInt32(dds, s_DDSMipOffset) == map.levels, "the format of the map's use, with every mip level");

        auto expected = MakeSmallerMipLevels(map.source, encoding, false);
        expected.insert(expected.begin(), map.source);
        Require(expected.size() == map.levels, "levels down to one texel");

        for (std::uint32_t level = 0; level < map.levels; ++level)
            Require(GetPSNR(expected[level], DecodeBC7Level(dds, level)) > (level < s_SmallLevel ? s_MinPSNR : s_MinSmallPSNR), "the encoded levels are close to the image's");

        const auto digest = HashBytes(dds);
        if (digest != map.szSHA256)
            std::cerr << "encoded image digest: " << digest << "\n";
        Require(digest == map.szSHA256, "the same file on every platform");
    }
}

constexpr char s_ReplacedTextureName[] = "panel";

//Converts the plain test model with a material file of one entity for a texture, textureName, whose replacement is image and whose
//other lines are entity.
static MDLRun ConvertReplacement(const DecodedImage& image, const std::string& entity, const std::string& textureName = s_ReplacedTextureName)
{
    auto file = MakePlainTestMDL();
    PatchTextureName(file, 0, textureName);

    CTestFileReader reader;
    reader.m_Files["models/test/a.png"] = EncodeTestPNG(image);

    const std::string text = "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"" + textureName + "\"\n" + entity + "}\n";

    TestRequest request;
    request.pModel          = &file.bytes;
    request.pMaterialFile   = &text;
    request.pFileReader     = &reader;
    request.szGlassTextures = s_GlassTexturesList;

    return ConvertModel(request);
}

constexpr char s_ReplaceLine[] = "\"replacetexture\" \"models/test/a.png\"\n";

//The external images of the test model when both its textures have the same replacement, one of them drawn alpha
//tested, and entity in their entities.
static std::size_t GetSharedReplacementCount(const std::string& entity)
{
    const auto file = MakePlainTestMDL();

    CTestFileReader reader;
    reader.m_Files["models/test/a.png"] = EncodeTestPNG(MakeLeavesImage());

    const std::string text = "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_a\"\n" + entity + s_ReplaceLine +
        "}\n{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_b\"\n\"flags\" \"STUDIO_NF_MASKED\"\n" + entity + s_ReplaceLine + "}\n";

    TestRequest request;
    request.pModel        = &file.bytes;
    request.pMaterialFile = &text;
    request.pFileReader   = &reader;

    return GetExternalImageCount(ConvertModel(request));
}

//The flags of a texture reach its encoded image: without mipmapping it has one level, and one drawn alpha tested keeps
//its coverage where a blended one does not.
static void TestEncodedImageSettings()
{
    const auto unmipmapped = ConvertReplacement(MakeGradientImage(s_EncodedSize, s_EncodedSize, false), std::string("\"flags\" \"STUDIO_NF_NOMIPS\"\n") + s_ReplaceLine);
    Require(GetExternalImageCount(unmipmapped) == 1, "an unmipmapped replacement is encoded");
    Require(ReadUInt32(unmipmapped.files[1].bytes, s_DDSMipOffset) == 1 && unmipmapped.files[1].bytes.size() == s_DDSExtendedEnd + s_EncodedSize * s_EncodedSize, "it has one level");

    constexpr double s_KeptCoverage = 0.25;
    constexpr double s_ThinCoverage = 0.15;

    const auto GetLeavesCoverage = [&](const std::string& flags) {
        const auto run = ConvertReplacement(MakeLeavesImage(), flags + s_ReplaceLine);
        Require(GetExternalImageCount(run) == 1, "a replacement with holes is encoded");

        return GetAlphaCoverage(DecodeBC7Level(run.files[1].bytes, s_LeavesLevel));
    };

    Require(GetLeavesCoverage("\"flags\" \"STUDIO_NF_MASKED\"\n") > s_KeptCoverage, "leaves drawn alpha tested stay");
    Require(GetLeavesCoverage("\"flags\" \"STUDIO_NF_MASKED\"\n\"flags\" \"STUDIO_NF_ALPHA\"\n") < s_ThinCoverage, "the alpha of blended ones is averaged");

    Require(GetSharedReplacementCount("") == 2, "alpha tested and other textures need different mip levels");
    Require(GetSharedReplacementCount("\"flags\" \"STUDIO_NF_NOMIPS\"\n") == 1, "without mip levels they share an image");
}

//Images that only stay PNG: sizes that are no multiple of the blocks' or too small, and texels that are converted or
//hold colors and data. The maps of glass, but for its base color, are left out as those of DDS files are.
static void TestImagesNotEncoded()
{
    const auto image = MakeGradientImage(s_EncodedSize, s_EncodedSize, false);

    const auto IsEncoded = [&](const DecodedImage& replacement, const std::string& entity, const std::string& textureName) {
        return GetExternalImageCount(ConvertReplacement(replacement, entity, textureName)) != 0;
    };

    Require(IsEncoded(image, s_ReplaceLine, s_ReplacedTextureName), "the image of these tests is encoded");
    Require(!IsEncoded(MakeGradientImage(s_EncodedSize + 2, s_EncodedSize, false), s_ReplaceLine, s_ReplacedTextureName), "a width that is no multiple of 4");
    Require(!IsEncoded(MakeGradientImage(s_EncodedSize, s_EncodedSize + 1, false), s_ReplaceLine, s_ReplacedTextureName), "a height that is no multiple of 4");
    Require(!IsEncoded(MakeGradientImage(s_EncodedSize, s_EncodedSize - s_BlockSize, false), s_ReplaceLine, s_ReplacedTextureName), "a small image");
    Require(!IsEncoded(image, std::string("\"flags\" \"STUDIO_NF_ADDITIVE\"\n") + s_ReplaceLine, s_ReplacedTextureName), "an additive replacement");
    Require(!IsEncoded(image, s_ReplaceLine, "Packed_D0_N1"), "a packed replacement");
    Require(!IsEncoded(image, "\"normaltexture\" \"models/test/a.png\"\n", s_GlassTextureName), "the normal map of glass");
    Require(IsEncoded(image, s_ReplaceLine, s_GlassTextureName), "the base color of glass");
}

//The engine converts models on several threads at once.
static void TestConcurrentEncoding()
{
    constexpr std::size_t s_Threads = 4;

    const auto             image = MakeGradientImage(s_EncodedSize, s_EncodedSize, true);
    const BC7EncodeOptions options{TextureEncoding::SRGB, true, false};
    const auto             expected = EncodeBC7DDS(image, options);

    std::vector<std::vector<std::uint8_t>> files(s_Threads);
    std::vector<std::thread>               threads;

    for (auto& file : files)
        threads.emplace_back([&] { file = EncodeBC7DDS(image, options); });

    for (auto& thread : threads)
        thread.join();

    Require(std::all_of(files.begin(), files.end(), [&](const std::vector<std::uint8_t>& file) { return file == expected; }), "conversions on several threads give the same files");
}

//The cache key computed without converting: for each kind of request, the cache key, digests and versions of the
//conversion, the same files read in the same order, and the diagnostics the conversion gives before it builds the
//package; a request the conversion rejects before that is rejected with the same error.
static void TestCacheKeyWithoutConversion()
{
    const auto plain    = MakePlainTestMDL();
    const auto model    = MakeTestMDL(TestMDLParts::Model);
    const auto textures = MakeTestMDL(TestMDLParts::Textures);
    const auto text     = MakeTestMaterialFile();

    //Whether request, its images read from files, gives the conversion's cache key without converting.
    const auto IsKeyOfConversion = [](const TestRequest& request, const CTestFileReader& files) {
        auto converting = files;
        auto keying     = files;

        auto convertRequest        = request;
        convertRequest.pFileReader = &converting;

        auto keyRequest        = request;
        keyRequest.pFileReader = &keying;

        const auto  run        = ConvertModel(convertRequest);
        const auto  key        = ComputeModelCacheKey(keyRequest);
        const auto& conversion = run.summary;
        const auto& computed   = key.summary;

        const bool bSucceeded  = conversion.error == ConversionError::None && computed.error == ConversionError::None && !computed.szErrorMessage[0];
        const bool bSameKey    = std::string(computed.szCacheKey) == conversion.szCacheKey && computed.szCacheKey[0];
        const bool bSameHashes = std::string(computed.szSourceHash) == conversion.szSourceHash && std::string(computed.szTextureModelHash) == conversion.szTextureModelHash &&
            std::string(computed.szMaterialFileHash) == conversion.szMaterialFileHash;
        const bool bSameVersions = computed.converterVersion == conversion.converterVersion && computed.extrasSchemaVersion == conversion.extrasSchemaVersion;
        const bool bSameReads    = keying.m_Asked == converting.m_Asked;

        //The conversion reports what it finds while building the package after what it finds reading the sources.
        const bool bLeadingDiagnostics = key.diagnostics.size() <= run.diagnostics.size() && std::equal(key.diagnostics.begin(), key.diagnostics.end(), run.diagnostics.begin()) &&
            computed.warningCount == key.diagnostics.size();

        return bSucceeded && bSameKey && bSameHashes && bSameVersions && bSameReads && bLeadingDiagnostics;
    };

    constexpr float       s_KeyedScale = 0.0254f;
    const CTestFileReader noFiles;

    TestRequest request;
    request.pModel = &plain.bytes;
    Require(IsKeyOfConversion(request, noFiles), "a model with textures of its own");

    request.options.scaleFactor = s_KeyedScale;
    Require(IsKeyOfConversion(request, noFiles), "a scaled model");

    request.options = {};
    request.pModel  = &model.bytes;
    Require(IsKeyOfConversion(request, noFiles), "a model without textures and without its texture model");

    request.pTextureModel = &textures.bytes;
    Require(IsKeyOfConversion(request, noFiles), "a model with its texture model");

    request.pModel        = &plain.bytes;
    request.pTextureModel = nullptr;
    request.pMaterialFile = &text;
    Require(IsKeyOfConversion(request, MakeTestMaterialReader()), "a model with its material file and images");

    request.szGlassTextures = s_GlassTexturesList;
    Require(IsKeyOfConversion(request, MakeTestMaterialReader()), "a model with a glass texture list");

    //Rejected before the package is built, with the conversion's error.
    const auto IsRejectedAsConversion = [&noFiles](const TestRequest& rejected) {
        auto converting = noFiles;
        auto keying     = noFiles;

        auto convertRequest        = rejected;
        convertRequest.pFileReader = &converting;

        auto keyRequest        = rejected;
        keyRequest.pFileReader = &keying;

        const auto conversion = ConvertModel(convertRequest).summary;
        const auto computed   = ComputeModelCacheKey(keyRequest).summary;

        return computed.error != ConversionError::None && computed.error == conversion.error && computed.szErrorMessage[0] && !computed.szCacheKey[0];
    };

    TestRequest rejected;
    rejected.pModel            = &plain.bytes;
    rejected.szSourceModelPath = nullptr;
    Require(IsRejectedAsConversion(rejected), "no source model path");

    rejected.szSourceModelPath   = s_TestSourceModel;
    rejected.options.scaleFactor = 0;
    Require(IsRejectedAsConversion(rejected), "a zero scale");

    rejected.options       = {};
    rejected.pTextureModel = &textures.bytes;
    Require(IsRejectedAsConversion(rejected), "a texture model for a model with textures of its own");

    rejected.pModel        = &textures.bytes;
    rejected.pTextureModel = nullptr;
    Require(IsRejectedAsConversion(rejected), "a texture model as the main model");

    rejected.pModel = nullptr;
    Require(IsRejectedAsConversion(rejected), "no model");

    //Only the conversion writes, so only it needs an output sink.
    TestRequest unwritten;
    unwritten.pModel = &plain.bytes;
    Require(ConvertMDL(MakeRequestView(unwritten, nullptr, nullptr)).error == ConversionError::InvalidRequest, "the conversion needs an output sink");
    Require(ComputeMDLCacheKey(MakeRequestView(unwritten, nullptr, nullptr)).error == ConversionError::None, "the cache key needs none");
}

//A material file with a syntax error sets nothing, as GoldSrc ignores it, but its digest is recorded; one whose images
//cannot be read leaves them out.
static void TestInvalidMaterialFile()
{
    const auto file   = MakePlainTestMDL();
    const auto broken = std::string("{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_a\"\n\"flags\" \"STUDIO_NF_MASKED\"\n");

    TestRequest request;
    request.pModel        = &file.bytes;
    request.pMaterialFile = &broken;

    const auto  run          = ConvertModel(request);
    const auto  package      = ReadPackage(run, "mdl_material_broken.glb");
    const auto& gltf         = package.document.gltf;
    const auto& materialFile = package.Goldsrc()["materialFile"];

    Require(HasDiagnostic(run, DiagnosticCode::InvalidMaterialFile) && materialFile["applied"] == false && !materialFile.contains("shading"), "a syntax error is reported and the file sets nothing");
    Require(!gltf["materials"][0].contains("alphaMode") && !package.Goldsrc()["textures"][0].contains("materialFile"), "the textures keep their flags");

    //Without a file reader the images are missing.
    const auto text       = MakeTestMaterialFile();
    request.pMaterialFile = &text;

    const auto unread = ConvertModel(request);
    Require(unread.summary.error == ConversionError::None && HasDiagnostic(unread, DiagnosticCode::MissingMaterialImage) && unread.summary.statistics.materialImageCount == 0, "no reader, no images");

    //A material file without bytes is refused, as a texture model without bytes is.
    const std::string empty;
    request.pMaterialFile = &empty;

    Require(ConvertModel(request).summary.error == ConversionError::InvalidRequest, "a material file without bytes");
}

//Gives every texel of texture texture of file a palette entry and color of its own.
static void WriteDistinctTexels(TestMDLFile& file, std::uint32_t texture)
{
    const auto pixels = TestMDLTextureSize * TestMDLTextureSize;
    const auto data   = file.textureData + texture * (pixels + TestMDLPaletteBytes);

    for (std::uint32_t i = 0; i < pixels; ++i)
    {
        file.bytes[data + i] = static_cast<std::uint8_t>(i);

        for (std::uint32_t channel = 0; channel < s_TestPaletteChannels; ++channel)
            file.bytes[data + pixels + i * s_TestPaletteChannels + channel] = static_cast<std::uint8_t>(i * s_TestPaletteChannels + channel + 1);
    }
}

//A "Packed_" texture keeps its whole image: GoldSrc samples column i of count at the texture coordinates, normalized
//by the size of the whole image, plus i / count, so every map samples it with that offset. The diffuse column is the
//base color, the normal column the normal map, and the specular and parallax columns replace the material file's maps.
//A column past the last one is reported and sampled wrapped around, as GoldSrc samples it.
static void TestPackedTextures()
{
    static constexpr std::uint32_t s_TestColumns   = 2;
    static constexpr std::uint32_t s_OddColumns    = 3;
    static constexpr std::uint32_t s_PackedTexture = 1;
    static constexpr std::uint32_t s_SecondColumn  = 1;
    static constexpr std::uint32_t s_ThirdColumn   = 2;
    static constexpr double        s_NoOffset      = 0;
    static const Texcoord          s_SecondOffset{static_cast<double>(static_cast<float>(s_SecondColumn) / s_TestColumns), s_NoOffset};
    static const Texcoord          s_WrappedOffset{static_cast<double>(static_cast<float>(s_ThirdColumn) / s_TestColumns), s_NoOffset};
    static const Texcoord          s_OddSecondOffset{static_cast<double>(static_cast<float>(s_SecondColumn) / s_OddColumns), s_NoOffset};
    static const Texcoord          s_OddThirdOffset{static_cast<double>(static_cast<float>(s_ThirdColumn) / s_OddColumns), s_NoOffset};

    //The test model's texture 1 is "Packed_D0_N1"; every texel of it gets a color of its own.
    auto file = MakeTestMDL();
    WriteDistinctTexels(file, s_PackedTexture);

    const auto  run      = ConvertModel(file.bytes);
    const auto  package  = ReadPackage(run, "mdl_packed.glb");
    const auto& gltf     = package.document.gltf;
    const auto& textures = package.Goldsrc()["textures"];
    const auto& texture  = textures[s_PackedTexture];
    const auto& packed   = texture["packed"];

    Require(packed == json({{"count", s_TestColumns}, {"diffuse", 0}, {"normal", s_SecondColumn}, {"parallax", -1}, {"specular", -1}}), "the packed record");
    Require(!textures[0].contains("packed") && texture["texcoordSize"] == json::array({TestMDLTextureSize, TestMDLTextureSize}) && !HasDiagnostic(run, DiagnosticCode::InvalidPackedTexture), "the size of the whole image");

    //The base color and normal maps sample the texture's own image, whole, through one texture: the diffuse column at
    //no offset, the normal column offset to it.
    const auto& material   = gltf["materials"][texture["material"].get<int>()];
    const auto& baseColor  = material["pbrMetallicRoughness"]["baseColorTexture"];
    const auto  ImageOfMap = [&gltf](const json& textureInfo) {
        return gltf["textures"][textureInfo["index"].get<int>()]["source"];
    };

    Require(ImageOfMap(baseColor) == texture["image"] && !ReadTextureOffset(baseColor) && !ReadTextureScale(baseColor), "the diffuse column is the whole image at no offset");
    Require(material["normalTexture"]["index"] == baseColor["index"] && ReadTextureOffset(material["normalTexture"]) == s_SecondOffset && !ReadTextureScale(material["normalTexture"]), "the normal column is the whole image offset to it");
    Require(UsesExtension(gltf, s_TransformExtension) && !material["extras"]["goldsrc"].contains("texcoordOffset"), "the offset is a texture transform");

    const auto&    submodel   = package.Goldsrc()["bodyParts"][0]["submodels"][0];
    const auto&    primitives = gltf["meshes"][submodel["mesh"].get<int>()]["primitives"];
    const Texcoord textureSize{TestMDLTextureSize, TestMDLTextureSize};

    Require(HasTexcoordsNormalizedBy(package.document, primitives[0], textureSize) && HasTexcoordsNormalizedBy(package.document, primitives[1], textureSize), "coordinates normalized by the whole image");
    Require(ReadVariantMaterials(primitives[0], TestMDLSkinFamilyCount)[1] == texture["material"], "a texture of the same size draws its own material in another family");

    //A diffuse and a specular column, the diffuse past the last column, and a normal map from the material file, which
    //spans the whole image too.
    auto specularFile = MakeTestMDL();
    PatchTextureName(specularFile, s_PackedTexture, "Packed_D2_S1");

    const auto text             = std::string("{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"Packed_D2_S1\"\n\"normaltexture\" \"n.png\"\n}\n");
    auto       reader           = CTestFileReader();
    reader.m_Files["gfx/n.png"] = EncodeTestPNG(MakeTestTexels(s_NormalSize, s_NormalSize, s_NormalFirstByte), s_NormalSize, s_NormalSize);

    TestRequest request;
    request.pModel        = &specularFile.bytes;
    request.pMaterialFile = &text;
    request.pFileReader   = &reader;

    const auto  specularRun      = ConvertModel(request);
    const auto  specular         = ReadPackage(specularRun, "mdl_packed_specular.glb");
    const auto& specularTexture  = specular.Goldsrc()["textures"][s_PackedTexture];
    const auto& specularMaterial = specular.document.gltf["materials"][specularTexture["material"].get<int>()];
    const auto& specularGoldsrc  = specularMaterial["extras"]["goldsrc"];

    Require(HasDiagnostic(specularRun, DiagnosticCode::InvalidPackedTexture), "a column past the last one is reported");
    Require(ReadTextureOffset(specularMaterial["pbrMetallicRoughness"]["baseColorTexture"]) == s_WrappedOffset && specularGoldsrc["texcoordOffset"] == json(s_WrappedOffset), "it is sampled past the last column, as GoldSrc samples it");
    Require(!ReadTextureScale(specularMaterial["normalTexture"]) && !ReadTextureOffset(specularMaterial["normalTexture"]), "a material file's normal map spans the whole packed image");
    Require(specularGoldsrc["specularMap"] == json({{"image", specularTexture["image"]}, {"texcoordScale", json::array({1.0, 1.0})}, {"texcoordOffset", json(s_SecondOffset)}}), "the specular column");
    Require(!specularMaterial.value("extensions", json::object()).contains(s_SpecularExtension), "a material with a specular map keeps its specular reflection");

    //Three columns of 4 texels, a parallax and a specular column: GoldSrc's offsets are fractions of a texel, which the
    //records keep.
    auto oddFile = MakeTestMDL();
    PatchTextureName(oddFile, s_PackedTexture, "Packed_D0_P1_S2");

    const auto  odd         = ConvertModel(oddFile.bytes);
    const auto  oddRead     = ReadPackage(odd, "mdl_packed_odd.glb");
    const auto& oddTexture  = oddRead.Goldsrc()["textures"][s_PackedTexture];
    const auto& oddMaterial = oddRead.document.gltf["materials"][oddTexture["material"].get<int>()];

    const auto& oddGoldsrc = oddMaterial["extras"]["goldsrc"];

    Require(!HasDiagnostic(odd, DiagnosticCode::InvalidPackedTexture) && oddTexture["packed"]["count"] == s_OddColumns, "columns that do not divide the image");
    Require(oddGoldsrc["parallaxMap"]["texcoordOffset"] == json(s_OddSecondOffset) && oddGoldsrc["specularMap"]["texcoordOffset"] == json(s_OddThirdOffset), "the parallax and specular columns");
}

//An image of any kind that the material file gives a chrome texture tells what it looks like, so that it is no metal. One that is
//missing does not.
static void TestChromeMaterialImages()
{
    constexpr std::array<std::array<std::uint8_t, s_TestPaletteChannels>, 1> s_Color{{{200, 40, 40}}};

    CTestFileReader reader;
    reader.m_Files["models/test/image.tga"] = EncodeTestTGA(MakeTestTexels(s_ReplaceWidth, s_ReplaceHeight, s_ReplaceFirstByte), s_ReplaceWidth, s_ReplaceHeight);

    const auto IsChrome = [&](const std::string& key, const std::string& path) {
        const auto text    = "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_a\"\n\"" + key + "\" \"" + path + "\"\n}\n";
        const auto package = ConvertChromeModel(MDLTextureChrome, ChromeTexels{}, s_Color, nullptr, &text, &reader);

        return package.document.gltf.at("materials").at(0).at("extras").at("goldsrc").contains("chrome");
    };

    for (const auto* szKey : {"replacetexture", "normaltexture", "parallaxtexture", "speculartexture"})
    {
        Require(!IsChrome(szKey, "models/test/image"), "chrome with an image of its material file keeps its maps");
        Require(IsChrome(szKey, "models/test/missing"), "chrome whose image is missing is metal");
    }
}

//Edges of the images of a material file: a path that is not UTF-8 is stored decoded as Latin-1 and marked, a truncated
//TGA file does not decode, and a replace scale that leaves texture coordinates no finite value is reported and spans
//the texture's size.
static void TestMaterialImageEdges()
{
    static constexpr char s_Latin1Path[] = "models/test/\xE9.tga";
    static constexpr char s_UTF8Path[]   = "models/test/\xC3\xA9.tga";

    const auto file      = MakePlainTestMDL();
    const auto replace   = EncodeTestTGA(MakeTestTexels(s_ReplaceWidth, s_ReplaceHeight, s_ReplaceFirstByte), s_ReplaceWidth, s_ReplaceHeight);
    auto       truncated = replace;
    truncated.pop_back();

    CTestFileReader reader;
    reader.m_Files[s_Latin1Path]          = replace;
    reader.m_Files["models/test/cut.tga"] = truncated;
    reader.m_Files["models/test/far.tga"] = replace;

    const auto text = std::string("{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_a\"\n\"replacetexture\" \"") + s_Latin1Path +
        "\"\n\"normaltexture\" \"models/test/cut\"\n}\n"
        "{\n\"classname\" \"studio_texture\"\n\"basetexture\" \"skin_b\"\n\"replacetexture\" \"models/test/far\"\n\"replacescale\" \"1e-30\"\n}\n";

    TestRequest request;
    request.pModel        = &file.bytes;
    request.pMaterialFile = &text;
    request.pFileReader   = &reader;

    const auto  run      = ConvertModel(request);
    const auto  package  = ReadPackage(run, "mdl_material_edges.glb");
    const auto& textures = package.Goldsrc()["textures"];
    const auto& images   = textures[0]["materialFile"]["images"];

    Require(run.summary.error == ConversionError::None, "the conversion succeeds");
    Require(images["replacetexture"]["path"] == s_UTF8Path && images["replacetexture"]["pathLatin1"] == true, "a Latin-1 image path");
    Require(package.manifest["materialDependencies"][0] == json({{"path", s_UTF8Path}, {"sha256", HashBytes(replace)}, {"pathLatin1", true}}), "a Latin-1 dependency path");
    Require(HasDiagnostic(run, DiagnosticCode::MissingMaterialImage) && !images.contains("normaltexture"), "a truncated TGA file does not decode");
    Require(HasDiagnostic(run, DiagnosticCode::InvalidMaterialFile) && textures[1]["texcoordSize"] == json::array({TestMDLTextureSize, TestMDLTextureSize}), "an unusable replace scale spans the texture's size");
}

static bool MatchesStudioMaterials(const Document& document, const GoldSrcRender::MDLModel& model, const json& primitive, std::int32_t skinRef)
{
    const auto& families  = document.Goldsrc().at("skinFamilies");
    const auto  materials = ReadVariantMaterials(primitive, model.skinFamilyCount);
    bool        bDrawn    = false;
    for (std::uint32_t family = 0; family < model.skinFamilyCount; ++family)
    {
        const auto texture = GoldSrcRender::ResolveMDLTexture(model, family, skinRef);
        if (texture < 0)
            continue;

        bDrawn = true;
        if (families.at(family).at(skinRef) != texture)
            return false;

        const auto  material = materials[family] < 0 ? primitive.at("material").get<int>() : materials[family];
        const auto& record   = document.gltf.at("materials").at(material);
        if (record.at("extras").at("goldsrc").at("textureIndex") != texture)
            return false;
    }
    return bDrawn == primitive.contains("material");
}

static bool MatchesStudioSubmodel(const Document& document, const GoldSrcRender::MDLModel& model, const GoldSrcRender::MDLSubmodel& submodel, const json& record)
{
    const auto& mappings = record.at("primitives");
    if (mappings.size() != submodel.meshCount)
        return false;

    const auto meshIndex = record.at("mesh").get<int>();
    if (meshIndex == -1)
        return record.at("node") == -1 && !submodel.meshCount;

    const auto& node = document.gltf.at("nodes").at(record.at("node").get<std::size_t>());
    if (node.at("mesh") != meshIndex || node.at("skin") != document.Goldsrc().at("skeleton").at("skin"))
        return false;

    const auto& primitives = document.gltf.at("meshes").at(meshIndex).at("primitives");
    std::size_t primitiveCount{};
    for (std::size_t k = 0; k < submodel.meshCount; ++k)
    {
        const auto& mesh    = model.meshes[submodel.firstMesh + k];
        const auto& mapping = mappings.at(k);
        if (mapping.at("sourceMesh") != k || mapping.at("skinRef") != mesh.skinref)
            return false;

        if (!mesh.indexCount)
        {
            if (mapping.at("primitive") != -1)
                return false;
            continue;
        }
        if (mapping.at("primitive") != primitiveCount)
            return false;
        const auto& primitive = primitives.at(primitiveCount++);
        if (!MatchesStudioMaterials(document, model, primitive, mesh.skinref))
            return false;
    }
    return primitiveCount == primitives.size();
}

//Check the published package against the source fixture before any unchecked accessor reads in the pose oracle.
static bool MatchesStudioReferences(const Package& package, const SourceModel& source)
{
    try
    {
        const auto& extras   = package.document.gltf.at("asset").at("extras").at("goldsrc");
        const auto& manifest = package.manifest;
        const auto& model    = source.model;
        for (const auto* szField : {"assetType", "sourceModel", "cacheKey", "converterVersion", "coordinateSystem", "unitScale"})
        {
            if (manifest.at(szField) != extras.at(szField))
                return false;
        }

        const auto signature = GoldSrcRender::SerializeMDLSkeletonSignature(source.skeleton);
        if (manifest.at("schemaVersion") != StudioManifestSchemaVersion || manifest.at("studioExtrasSchemaVersion") != StudioExtrasSchemaVersion ||
            extras.at("schemaVersion") != StudioExtrasSchemaVersion || manifest.at("sourceMDLSHA256") != extras.at("sourceHash") ||
            manifest.at("skeletonSignature") != HashBytes(signature) || extras.at("skeleton").at("signature") != manifest.at("skeletonSignature"))
            return false;

        const auto& skeleton = extras.at("skeleton");
        const auto& nodes    = package.document.gltf.at("nodes");
        const auto& skin     = package.document.gltf.at("skins").at(skeleton.at("skin").get<std::size_t>());
        if (skeleton.at("rootNode") != skin.at("skeleton") || skin.at("joints").size() != source.skeleton.bones.size())
            return false;
        std::set<std::size_t> joints;
        for (const auto& bone : skeleton.at("bones"))
        {
            const auto joint = bone.at("joint").get<std::size_t>();
            if (!joints.insert(joint).second || skin.at("joints").at(joint) != bone.at("node") || bone.at("node").get<std::size_t>() >= nodes.size())
                return false;
        }
        if (joints.size() != source.skeleton.bones.size())
            return false;

        const auto& parts    = extras.at("bodyParts");
        const auto& families = extras.at("skinFamilies");
        if (parts.size() != model.bodyParts.size() || families.size() != model.skinFamilyCount)
            return false;
        for (std::size_t i = 0; i < parts.size(); ++i)
        {
            const auto& part     = model.bodyParts[i];
            const auto& variants = parts.at(i).at("submodels");
            if (parts.at(i).at("base") != part.base || variants.size() != part.submodelCount)
                return false;
            for (std::size_t j = 0; j < variants.size(); ++j)
            {
                const auto& submodel = model.submodels[part.firstSubmodel + j];
                if (!MatchesStudioSubmodel(package.document, model, submodel, variants.at(j)))
                    return false;
            }
        }
        return true;
    }
    catch (const json::exception&)
    {
        return false;
    }
    catch (const std::out_of_range&)
    {
        return false;
    }
}

static void CheckStudioPackage(const std::filesystem::path& path)
{
    const auto    file   = MakePosedTestMDL();
    const auto    source = ReadSourceModel(file.bytes);
    std::ifstream stream(path, std::ios::binary);
    Package       package;
    stream >> package.manifest;
    const auto& manifest = package.manifest;
    Require(manifest.at("renderAsset") == s_TestManifestGLB && manifest.at("sourceMDLSHA256") == HashBytes(file.bytes), "source and relative GLB path");
    std::ifstream             payload(path.parent_path() / manifest.at("renderAsset").get<std::string>(), std::ios::binary);
    std::vector<std::uint8_t> bytes(std::istreambuf_iterator<char>{payload}, {});
    Require(!bytes.empty() && manifest.at("renderAssetSHA256") == HashBytes(bytes), "published payload digest");
    package.document = ParseGLB(bytes);
    Require(MatchesStudioReferences(package, source), "manifest, skeleton, body parts and skin materials agree");
    Require(MatchesSourceModel(package.document, source), "CLI package reproduces every posed triangle");

    auto changed                          = package;
    changed.manifest["skeletonSignature"] = "";
    Require(!MatchesStudioReferences(changed, source), "a mismatched skeleton signature");
    changed                                                                             = package;
    changed.document.gltf["asset"]["extras"]["goldsrc"]["skeleton"]["bones"][0]["node"] = package.document.gltf.at("nodes").size();
    Require(!MatchesStudioReferences(changed, source), "a missing bone node");
    changed                                                                                                           = package;
    changed.document.gltf["asset"]["extras"]["goldsrc"]["bodyParts"][0]["submodels"][0]["primitives"][0]["primitive"] = -1;
    Require(!MatchesStudioReferences(changed, source), "a missing primitive");
    changed                                                         = package;
    changed.document.gltf["meshes"][0]["primitives"][0]["material"] = package.document.gltf.at("materials").size();
    Require(!MatchesStudioReferences(changed, source), "a missing material");
}

int main(int argc, char** argv)
{
    constexpr int s_CommandWithPath = 3;
    if (argc == s_CommandWithPath && std::strcmp(argv[1], "--fixture") == 0)
    {
        const auto path       = std::filesystem::path(argv[2]);
        TestOutputDirectory() = path.parent_path();
        WriteOutput(path.filename().string(), MakePosedTestMDL().bytes);
        return EXIT_SUCCESS;
    }
    if (argc == s_CommandWithPath && std::strcmp(argv[1], "--check") == 0)
    {
        CheckStudioPackage(argv[2]);
        return EXIT_SUCCESS;
    }
    if (argc > 1)
        TestOutputDirectory() = argv[1];

    TestBindPoseEquivalence();
    TestJointMapping();
    TestMirroredTangents();
    TestOpposingTangents();
    TestPackage();
    TestBodyPartsAndScenes();
    TestMaterials();
    TestSkinVariants();
    TestRemapTextures();
    TestMaterialFile();
    TestDDSImages();
    TestDDSImageEdges();
    TestDDSPixels();
    TestSmallerMipLevels();
    TestEncodedImages();
    TestEncodedImageSettings();
    TestImagesNotEncoded();
    TestConcurrentEncoding();
    TestBlendedMaterials();
    TestFullbrightMaterials();
    TestAdditiveMaterials();
    TestChromeMaterials();
    TestGlassMaterials();
    TestGlassReflectionTextures();
    TestInvalidMaterialFile();
    TestCacheKeyWithoutConversion();
    TestPackedTextures();
    TestChromeMaterialImages();
    TestMaterialImageEdges();
    TestTextureModel();
    TestDiagnostics();
    TestOutlineShells();
    TestDoubleSidedOcclusion();
    TestInvalidRequests();
    TestEmptySkinTable();
    TestDeterminism();

    std::cout << "UtilGoldSrcAssetConverter MDL tests passed\n";

    return EXIT_SUCCESS;
}
