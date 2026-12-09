//Tests of UtilGoldSrcAssetConverter's studio model conversion. The packages are read back as written, by the
//independent reader of GLBTestReader.h, and checked against GoldSrcRenderCore's reading of the source model: an oracle
//poses the skeleton at random, skins the GLB's vertices through the skin it finds by the extras.goldsrc mapping, and
//compares every triangle with the model's own, posed as GoldSrc poses it. Every converted file is also written to the
//output directory given on the command line for the glTF-Validator test.
#include "GLBTestReader.h"
#include "GoldSrcAssetConverterCore.h"
#include "GoldSrcRenderMDLTestFile.h"
#include "SHA256.h"

#include <nlohmann/json.hpp>

#define STB_IMAGE_STATIC
#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <optional>
#include <random>
#include <set>
#include <string>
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
constexpr std::size_t   s_TexcoordComponents  = 2;
constexpr std::uint32_t s_TestSHA256HexLength = SHA256HexCapacity - 1;
constexpr std::uint32_t s_ConvertedFileCount  = 2;
constexpr int           s_DefaultScene        = 0;
constexpr int           s_AllVariantsScene    = 1;
constexpr double        s_TestAlphaCutoff     = 0.5;
constexpr int           s_FilterLinear        = 9729;
constexpr int           s_FilterLinearMipmaps = 9987;
constexpr int           s_WrapRepeat          = 10497;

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

//A request for a model, with its texture model when it is not empty.
struct TestRequest
{
    const std::vector<std::uint8_t>* pModel{};
    const std::vector<std::uint8_t>* pTextureModel{};
    MDLConversionOptions             options;
    const char*                      szSourceModelPath{s_TestSourceModel};
    std::uint32_t                    acceptedFiles{s_ConvertedFileCount};
    //The byte count given for the texture model instead of its size.
    std::optional<std::uint32_t> textureModelBytes;
};

static MDLRun ConvertModel(const TestRequest& request)
{
    MDLRun run;

    CTestOutputSink     outputSink(run.files, request.acceptedFiles);
    CTestDiagnosticSink diagnosticSink(run.diagnostics);

    MDLConversionRequestView view;
    view.pModelFile        = request.pModel ? request.pModel->data() : nullptr;
    view.modelFileBytes    = request.pModel ? static_cast<std::uint32_t>(request.pModel->size()) : 0;
    view.options           = request.options;
    view.szSourceModelPath = request.szSourceModelPath;
    view.pOutputSink       = &outputSink;
    view.pDiagnosticSink   = &diagnosticSink;

    if (request.pTextureModel)
    {
        view.pTextureModelFile     = request.pTextureModel->data();
        view.textureModelFileBytes = request.textureModelBytes.value_or(static_cast<std::uint32_t>(request.pTextureModel->size()));
    }

    run.summary = ConvertMDL(view);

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
    Require(run.files.size() == s_ConvertedFileCount && run.files[0].path == s_TestRenderAsset && run.files[1].path == s_TestManifest, "the render asset, then the manifest");

    WriteOutput(szOutputName, run.files[0].bytes);

    Package package;
    package.document = ParseGLB(run.files[0].bytes);
    package.manifest = json::parse(run.files[1].bytes.begin(), run.files[1].bytes.end());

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

                const auto& primitive  = gltf["meshes"][record["mesh"].get<int>()]["primitives"][primitiveRecord["primitive"].get<int>()];
                const auto& attributes = primitive["attributes"];
                const auto  indices    = ReadIndices(document, primitive["indices"].get<int>());
                const auto  positions  = ReadFloats(document, attributes["POSITION"].get<int>(), s_PositionComponents);
                const auto  normals    = ReadFloats(document, attributes["NORMAL"].get<int>(), s_PositionComponents);
                const auto  texels     = ReadFloats(document, attributes[goldsrc["attributes"]["texelTexcoord"].get<std::string>()].get<int>(), s_TexcoordComponents);
                const auto  joints     = ReadByte4(document, attributes["JOINTS_0"].get<int>());
                const auto  weights    = ReadFloats(document, attributes["WEIGHTS_0"].get<int>(), s_InfluenceComponents);
                const auto  boneIDs    = ReadByte4(document, attributes[goldsrc["attributes"]["bones"].get<std::string>()].get<int>());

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
    Require(package.Goldsrc()["skinningProfile"] == "GoldSrcRigid", "skinning profile");

    //Two root bones: the child moved to the root.
    auto twoRoots = file;
    PatchUInt32(twoRoots.bytes, twoRoots.bones + TestMDLBoneBytes + TestMDLBoneParentOffset, static_cast<std::uint32_t>(-1));

    const auto twoRootPackage = ReadPackage(ConvertModel(twoRoots.bytes), "mdl_two_roots.glb");
    Require(twoRootPackage.document.gltf["nodes"][root]["children"].size() == TestMDLBoneCount, "both roots under Studio_Root");
    Require(MatchesSourceModel(twoRootPackage.document, ReadSourceModel(twoRoots.bytes)), "the package reproduces a model with two roots");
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
}

//The package: the render asset, then the manifest beside its directory, which names it and records the digests of the
//sources, the skeleton and the render asset, as the summary and the GLB's extras do.
static void TestPackage()
{
    const auto file    = MakePosedTestMDL();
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

    int   storedChannels{};
    auto* pTexels = stbi_load_from_memory(pPNG, static_cast<int>(bytes), &width, &height, &storedChannels, channels);
    Require(pTexels, "the image decodes");

    std::vector<std::uint8_t> texels(pTexels, pTexels + std::size_t(width) * height * channels);
    stbi_image_free(pTexels);

    return texels;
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
    auto file = MakeTestMDL();

    //Texture 0: palette index 1 at its first texel, index 255 at its second, masked, double sided and unmipmapped.
    //Texture 1, not masked: index 255 at its first texel.
    constexpr std::uint8_t                                    s_TestIndex = 1;
    constexpr std::array<std::uint8_t, s_TestPaletteChannels> s_TestColor{10, 20, 30};

    const auto pixels      = TestMDLTextureSize * TestMDLTextureSize;
    const auto palette     = file.textureData + pixels;
    const auto chromeData  = file.textureData + pixels + TestMDLPaletteBytes;
    const auto chromeColor = chromeData + pixels + s_TestMaskedIndex * s_TestPaletteChannels;

    file.bytes[file.textureData]     = s_TestIndex;
    file.bytes[file.textureData + 1] = s_TestMaskedIndex;
    file.bytes[chromeData]           = s_TestMaskedIndex;
    std::copy(s_TestColor.begin(), s_TestColor.end(), file.bytes.begin() + palette + s_TestIndex * s_TestPaletteChannels);
    std::copy(s_TestColor.begin(), s_TestColor.end(), file.bytes.begin() + chromeColor);
    PatchUInt32(file.bytes, file.textures + s_TextureFlagsOffset, MDLTextureMasked | MDLTextureDoubleFace | MDLTextureNoMips);

    const auto  package  = ReadPackage(ConvertModel(file.bytes), "mdl_materials.glb");
    const auto& gltf     = package.document.gltf;
    const auto& textures = package.Goldsrc()["textures"];

    Require(textures.size() == TestMDLTextureCount && textures[0]["name"] == "skin_a" && textures[1]["name"] == "Packed_D0_N1" && textures[1]["flags"] == MDLTextureChrome, "texture records");
    Require(textures[0]["width"] == TestMDLTextureSize && textures[0]["height"] == TestMDLTextureSize, "texture sizes");
    Require(package.Goldsrc()["skinFamilies"] == json::array({json::array({0, 1}), json::array({1, 0})}), "skin families as stored");

    const auto& masked = gltf["materials"][textures[0]["material"].get<int>()];
    const auto& chrome = gltf["materials"][textures[1]["material"].get<int>()];

    Require(masked["alphaMode"] == "MASK" && masked.value("alphaCutoff", s_TestAlphaCutoff) == s_TestAlphaCutoff && masked["doubleSided"] == true, "masked, double sided material");
    Require(!chrome.contains("alphaMode") && !chrome.contains("doubleSided"), "opaque, single sided material");
    //glTF's defaults, 0.5 for the cutoff and 1 for the roughness, may be left out.
    Require(chrome["pbrMetallicRoughness"]["metallicFactor"] == 0 && chrome["pbrMetallicRoughness"].value("roughnessFactor", 1.0) == 1 && chrome["extras"]["goldsrc"]["textureIndex"] == 1, "material values");

    const auto& maskedTexture = gltf["textures"][masked["pbrMetallicRoughness"]["baseColorTexture"]["index"].get<int>()];
    const auto& chromeTexture = gltf["textures"][chrome["pbrMetallicRoughness"]["baseColorTexture"]["index"].get<int>()];
    const auto& unmipmapped   = gltf["samplers"][maskedTexture["sampler"].get<int>()];
    const auto& mipmapped     = gltf["samplers"][chromeTexture["sampler"].get<int>()];

    Require(unmipmapped["minFilter"] == s_FilterLinear && mipmapped["minFilter"] == s_FilterLinearMipmaps && mipmapped["wrapS"] == s_WrapRepeat && mipmapped["wrapT"] == s_WrapRepeat, "samplers");

    //The image as GoldSrc shows it: palette colors, opaque, index 255 of a masked texture transparent.
    int        width{}, height{};
    const auto texels = DecodeBaseColor(package.document, masked, width, height);
    Require(width == static_cast<int>(TestMDLTextureSize) && height == static_cast<int>(TestMDLTextureSize), "the image has the texture's size");

    Require(std::equal(s_TestColor.begin(), s_TestColor.end(), texels.begin()) && texels[s_TestPaletteChannels] == std::numeric_limits<std::uint8_t>::max(), "palette color, opaque");
    Require(std::all_of(texels.begin() + GoldSrcRender::RGBABytes, texels.begin() + 2 * GoldSrcRender::RGBABytes, [](std::uint8_t value) { return value == 0; }), "index 255 of a masked texture is transparent black");

    const auto chromeTexels = DecodeBaseColor(package.document, chrome, width, height);
    Require(std::equal(s_TestColor.begin(), s_TestColor.end(), chromeTexels.begin()) && chromeTexels[s_TestPaletteChannels] == std::numeric_limits<std::uint8_t>::max(), "index 255 of a texture that is not masked is its opaque palette color");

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

    auto narrowFile = MakeTestMDL();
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
constexpr std::uint32_t s_TextureNameBytes     = 64;
constexpr std::uint32_t s_SingleFamilyCount    = 1;
constexpr int           s_RemapMaskChannels    = 1;
constexpr std::size_t   s_PNGBitDepthOffset    = 24;
constexpr std::size_t   s_PNGColorTypeOffset   = 25;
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

//Writes name over the name of texture texture of file, padded with null characters.
static void PatchTextureName(TestMDLFile& file, std::uint32_t texture, const std::string& name)
{
    const auto record = file.textures + texture * TestMDLTextureBytes;

    std::fill_n(file.bytes.begin() + record, s_TextureNameBytes, 0);
    std::copy(name.begin(), name.end(), file.bytes.begin() + record);
}

//Every skin family is a variant. A primitive maps the families that draw it with another material than its own. A family
//whose texture differs in size from the one that normalizes a primitive's texture coordinates draws a copy of the
//material that scales them by the ratio of the sizes, as GoldSrc divides texel coordinates by the size of the texture
//it draws.
static void TestSkinVariants()
{
    const auto  package    = ReadPackage(ConvertModel(MakeTestMDL().bytes), "mdl_variants.glb");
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

    auto narrowFile = MakeTestMDL();
    PatchUInt32(narrowFile.bytes, narrowFile.textures + s_TextureHeightOffset, s_NarrowTextureHeight);
    PatchUInt32(narrowFile.bytes, narrowFile.textures + TestMDLTextureBytes + s_TextureFlagsOffset, 0);
    PatchTextureName(narrowFile, 1, "skin_b");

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

//Diagnostics of what is converted without being exact.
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

int main(int argc, char** argv)
{
    if (argc > 1)
        TestOutputDirectory() = argv[1];

    TestBindPoseEquivalence();
    TestJointMapping();
    TestPackage();
    TestBodyPartsAndScenes();
    TestMaterials();
    TestSkinVariants();
    TestRemapTextures();
    TestTextureModel();
    TestDiagnostics();
    TestInvalidRequests();
    TestEmptySkinTable();
    TestDeterminism();

    std::cout << "UtilGoldSrcAssetConverter MDL tests passed\n";

    return EXIT_SUCCESS;
}
