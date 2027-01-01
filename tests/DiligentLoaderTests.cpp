//Loads the converter's test outputs with the DiligentTools GLTF loader (the prebuilt DiligentEngine of the main build),
//without a render device: the documents must be readable by GLTF::Model as DiligentFX's GLTF_PBR_Renderer and the
//RTXPT scene graph consume them. The converter tests write the files first (CTest fixture).
#include "DiligentTools/AssetLoader/interface/GLTFLoader.hpp"
#include "DiligentTools/TextureLoader/interface/TextureLoader.h"

#include <nlohmann/json.hpp>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

using namespace Diligent;

static void Require(bool bCondition, const char* pMessage)
{
    if (!bCondition)
    {
        std::cerr << "FAILED: " << pMessage << '\n';
        std::exit(EXIT_FAILURE);
    }
}

constexpr float s_Tolerance = 1e-3f;

//What the converter writes for the test BSP (see BSPConverterTestFile.h and BSPConverterTests.cpp): 5 models, 9
//meshes (model 0: surface, sky, water; model 1: surface; model 2: surface, sky; model 3: surface, water; model 4:
//surface) and 23 nodes (root, world and its 3 mesh nodes, 2 groups, 9 entity nodes, 7 brush mesh nodes and a light). The loader
//only builds the meshes the scene's nodes show, so model 4's (no entity shows it) is left out.
constexpr size_t s_TestSceneMeshCount = 8;
constexpr size_t s_TestNodeCount      = 23;

//The converter calibrates a point light of peak channel P against the default sun as GoldSrc's light compiler weighs
//it, P * P^2 / 10 times 0.2 lux (see BSPConverterTests.cpp, CalibratedPointLightIntensity).
constexpr float s_QRADPointLightPeakDivisor  = 10;
constexpr float s_DefaultSunLuxPerBrightness = 0.2f;

static float CalibratedPointLightIntensity(float peak)
{
    return peak * peak * peak / s_QRADPointLightPeakDivisor * s_DefaultSunLuxPerBrightness;
}

//Whether a calibrated intensity is expected within s_Tolerance relative to it: the intensities are too large for an
//absolute float tolerance.
static bool IsNearIntensity(float expected, float actual)
{
    return std::fabs(expected - actual) <= s_Tolerance * expected;
}

static const GLTF::Node* FindNode(const GLTF::Model& model, const char* szName)
{
    for (const auto& node : model.Nodes)
    {
        if (node.Name == szName)
            return &node;
    }

    return nullptr;
}

static void TestDocument(const std::filesystem::path& path)
{
    const auto fileName = path.string();

    GLTF::ModelCreateInfo createInfo;
    createInfo.FileName = fileName.c_str();

    //A null device and context load the scene graph, meshes and materials without GPU resources.
    GLTF::Model model{nullptr, nullptr, createInfo};

    Require(model.Meshes.size() == s_TestSceneMeshCount && model.Nodes.size() == s_TestNodeCount, "meshes and nodes are loaded");
    Require(model.Scenes.size() == 1 && model.Scenes[0].RootNodes.size() == 1 && model.Scenes[0].RootNodes[0]->Name == "BSP_Root", "one scene rooted at BSP_Root");
    //Without a device no texture objects are created: the materials' texture references are checked instead.
    const auto baseColorAttribute = model.GetTextureAttributeIndex(GLTF::BaseColorTextureName);
    Require(!model.Materials.empty() && baseColorAttribute >= 0, "materials are loaded");

    size_t texturedMaterialCount = 0;

    for (const auto& material : model.Materials)
    {
        if (material.GetTextureId(static_cast<Uint32>(baseColorAttribute)) >= 0)
            ++texturedMaterialCount;
    }

    Require(texturedMaterialCount > 0, "materials reference their base color textures");

    for (const auto& mesh : model.Meshes)
    {
        Require(!mesh.Primitives.empty(), "every mesh has primitives");

        for (const auto& primitive : mesh.Primitives)
        {
            Require(primitive.IndexCount > 0 && primitive.IndexCount % 3 == 0 && primitive.VertexCount > 0 && primitive.MaterialId < model.Materials.size(), "primitives are triangles with a material");

            const auto& material = model.Materials[primitive.MaterialId];
            const auto  workflow = mesh.Name.find("_Sky") != std::string::npos ? GLTF::Material::PBR_WORKFLOW_UNLIT : GLTF::Material::PBR_WORKFLOW_METALL_ROUGH;
            Require(material.Attribs.Workflow == workflow, "ordinary surfaces load as metallic-roughness PBR; sky placeholders remain unlit");
        }
    }

    //The tank entity: origin (100, 200, 300) under the root's -90 degree rotation about x.
    const auto* pTank = FindNode(model, "ent_0000_func_tank");
    Require(pTank && pTank->Children.size() == 1 && pTank->Children[0]->pMesh, "the brush entity node shows its mesh through a child");
    Require(std::fabs(pTank->Translation.x - 100) < s_Tolerance && std::fabs(pTank->Translation.y - 200) < s_Tolerance && std::fabs(pTank->Translation.z - 300) < s_Tolerance, "entity translation");

    const auto* pShared = FindNode(model, "ent_0004_func_wall");
    Require(pShared && pShared->Children[0]->pMesh == pTank->Children[0]->pMesh, "entities of one model share its mesh");

    GLTF::ModelTransforms transforms;
    model.ComputeTransforms(0, transforms);

    //GoldSrc (100, 200, 300) is glTF (100, 300, -200).
    const auto& global = transforms.NodeGlobalMatrices[pTank->Index];
    Require(std::fabs(global._41 - 100) < s_Tolerance && std::fabs(global._42 - 300) < s_Tolerance && std::fabs(global._43 + 200) < s_Tolerance, "the root turns GoldSrc coordinates into glTF's");

    Require(FindNode(model, "ent_0005_info_player_start") && !FindNode(model, "ent_0005_info_player_start")->pMesh, "point entities load as nodes without mesh");

    const auto* pLightEntity = FindNode(model, "ent_0006_light");
    const auto* pLightNode   = FindNode(model, "ent_0006_light_PointLight");
    Require(model.Lights.size() == 1 && pLightEntity && !pLightEntity->pLight && pLightEntity->Children.size() == 1 && pLightEntity->Children[0] == pLightNode,
            "the original light entity remains empty with one light child");
    Require(pLightNode && pLightNode->pLight == &model.Lights[0] && pLightNode->pLight->Type == GLTF::Light::TYPE::POINT, "the light child loads its punctual point light");
    constexpr float s_TestLightBrightness = 200;
    const auto&     light                 = *pLightNode->pLight;
    Require(IsNearIntensity(CalibratedPointLightIntensity(s_TestLightBrightness), light.Intensity) && std::fabs(1 - light.Color.x) < s_Tolerance && std::fabs(1 - light.Color.y) < s_Tolerance && std::fabs(1 - light.Color.z) < s_Tolerance,
            "the loader preserves point light color and intensity");
    const auto& lightGlobal = transforms.NodeGlobalMatrices[pLightNode->Index];
    //Keep in sync with ConverterTestLightHeight (BSPConverterTestFile.h).
    constexpr float s_TestLightHeight = 1000;
    Require(std::fabs(lightGlobal._41) < s_Tolerance && std::fabs(s_TestLightHeight - lightGlobal._42) < s_Tolerance && std::fabs(lightGlobal._43) < s_Tolerance, "the light inherits the converted entity position");
}

//The water material loads as a thin transmissive dielectric with the default transmission factor and IOR.
static void TestWaterMaterial(const std::filesystem::path& path)
{
    const auto fileName = path.string();

    GLTF::ModelCreateInfo createInfo;
    createInfo.FileName = fileName.c_str();

    GLTF::Model model{nullptr, nullptr, createInfo};

    constexpr float s_TransmissionFactor = 1.0f;
    constexpr float s_WaterIOR           = 1.333f;

    const auto baseColorAttribute = model.GetTextureAttributeIndex(GLTF::BaseColorTextureName);
    Require(baseColorAttribute >= 0, "the loader knows the base color texture attribute");

    bool bWater{};

    for (const auto& material : model.Materials)
    {
        if (!material.Transmission)
            continue;

        Require(std::fabs(material.Transmission->Factor - s_TransmissionFactor) < s_Tolerance && std::fabs(material.Attribs.IOR - s_WaterIOR) < s_Tolerance,
                "the water material loads its transmission factor and IOR");

        //Transmission is tinted by the base color, which the converter keeps white for a transmissive liquid.
        const float4 white{1, 1, 1, 1};
        Require(material.Attribs.BaseColorFactor == white && material.GetTextureId(static_cast<Uint32>(baseColorAttribute)) < 0,
                "the water material loads a white base color without texture");
        bWater = true;
    }

    Require(bWater, "the loader finds the transmissive water material");
}

static void TestColoredPointLight(const std::filesystem::path& path)
{
    const auto            fileName = path.string();
    GLTF::ModelCreateInfo createInfo;
    createInfo.FileName = fileName.c_str();
    GLTF::Model model{nullptr, nullptr, createInfo};
    const auto* pNode = FindNode(model, "ent_0010_light_PointLight");
    Require(model.Lights.size() == 2 && pNode && pNode->pLight == &model.Lights[1], "multiple light children load their independent definitions");
    constexpr float s_GreenLightBrightness = 100;
    const auto&     light                  = *pNode->pLight;
    Require(light.Type == GLTF::Light::TYPE::POINT && IsNearIntensity(CalibratedPointLightIntensity(s_GreenLightBrightness), light.Intensity) &&
                std::fabs(light.Color.x) < s_Tolerance && std::fabs(1 - light.Color.y) < s_Tolerance && std::fabs(light.Color.z) < s_Tolerance,
            "the loader preserves a colored point light");
}

static void TestDirectionalLight(const std::filesystem::path& path)
{
    const auto            fileName = path.string();
    GLTF::ModelCreateInfo createInfo;
    createInfo.FileName = fileName.c_str();
    GLTF::Model model{nullptr, nullptr, createInfo};
    const auto* pNode = FindNode(model, "ent_0010_light_environment_DirectionalLight");
    Require(model.Lights.size() == 1 && pNode && pNode->pLight == &model.Lights[0] && pNode->pLight->Type == GLTF::Light::TYPE::DIRECTIONAL, "the light_environment child loads its directional light");
    //"_light" 100 times the default multiplier 0.2.
    constexpr float s_SunIlluminance = 20;
    Require(std::fabs(s_SunIlluminance - pNode->pLight->Intensity) < s_Tolerance, "the loader preserves the directional light illuminance");

    //Pitch -60, yaw 0: GoldSrc (cos 60, 0, -sin 60) is glTF (cos 60, -sin 60, 0); lights shine along their -z row.
    GLTF::ModelTransforms transforms;
    model.ComputeTransforms(0, transforms);
    const auto&     global     = transforms.NodeGlobalMatrices[pNode->Index];
    constexpr float s_CosPitch = 0.5f;
    constexpr float s_SinPitch = 0.8660254f;
    const float     scale      = std::sqrt(global._31 * global._31 + global._32 * global._32 + global._33 * global._33);
    const float     directionX = -global._31 / scale;
    const float     directionY = -global._32 / scale;
    const float     directionZ = -global._33 / scale;
    Require(std::fabs(s_CosPitch - directionX) < s_Tolerance && std::fabs(s_SinPitch + directionY) < s_Tolerance && std::fabs(directionZ) < s_Tolerance, "the directional light points along the converted sky vector");
}

//The JSON of the GLB at path: its first chunk, after the file header and the chunk's own header.
static nlohmann::json ReadGLBDocument(const std::filesystem::path& path)
{
    constexpr std::size_t s_LengthOffset = 12;
    constexpr std::size_t s_JSONOffset   = 20;

    std::ifstream           file(path, std::ios::binary);
    const std::vector<char> bytes{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
    Require(bytes.size() > s_JSONOffset, "the GLB has a chunk");

    std::uint32_t length{};
    std::memcpy(&length, bytes.data() + s_LengthOffset, sizeof(length));
    Require(length <= bytes.size() - s_JSONOffset, "the JSON chunk lies in the file");

    return nlohmann::json::parse(bytes.begin() + s_JSONOffset, bytes.begin() + s_JSONOffset + length);
}

static void TestTextureLight(const std::filesystem::path& path)
{
    const auto            fileName = path.string();
    GLTF::ModelCreateInfo createInfo;
    createInfo.FileName = fileName.c_str();
    GLTF::Model model{nullptr, nullptr, createInfo};
    const auto  emissiveAttribute = model.GetTextureAttributeIndex(GLTF::EmissiveTextureName);
    Require(emissiveAttribute >= 0, "the loader has an emissive texture attribute");

    const auto document = ReadGLBDocument(path);
    bool       bFound{};

    for (const auto& material : model.Materials)
    {
        if (material.GetTextureId(static_cast<Uint32>(emissiveAttribute)) < 0)
            continue;

        const auto& factor = material.Attribs.EmissiveFactor;
        Require(material.Attribs.Workflow == GLTF::Material::PBR_WORKFLOW_METALL_ROUGH, "emitting surfaces remain PBR");
        const auto& source   = document["materials"][static_cast<std::size_t>(&material - model.Materials.data())];
        const float strength = source["extensions"]["KHR_materials_emissive_strength"]["emissiveStrength"];
        Require(strength > 1, "the light is brighter than glTF's emissive factor can tell");

        const float loaded[] = {factor.x, factor.y, factor.z};
        for (std::size_t channel = 0; channel < std::size(loaded); ++channel)
        {
            const float expected = source["emissiveFactor"][channel].get<float>() * strength;
            Require(std::fabs(expected - loaded[channel]) <= s_Tolerance * strength, "the loader preserves HDR emission color and strength");
        }

        bFound = true;
    }

    Require(bFound, "the loader finds a texture light");
}

//The Sky_Box node beside the world: a child of BSP_Root showing a mesh of six unlit faces.
static void TestSkyBox(const std::filesystem::path& path)
{
    constexpr size_t s_SkyFaceCount = 6;

    const auto fileName = path.string();

    GLTF::ModelCreateInfo createInfo;
    createInfo.FileName = fileName.c_str();

    GLTF::Model model{nullptr, nullptr, createInfo};

    const auto* pSkyBox = FindNode(model, "Sky_Box");
    Require(pSkyBox && pSkyBox->Parent && pSkyBox->Parent->Name == "BSP_Root" && pSkyBox->pMesh && pSkyBox->pMesh->Primitives.size() == s_SkyFaceCount, "the loader finds the sky box beside the world");

    for (const auto& primitive : pSkyBox->pMesh->Primitives)
        Require(model.Materials[primitive.MaterialId].Attribs.Workflow == GLTF::Material::PBR_WORKFLOW_UNLIT, "the sky box faces are unlit");
}

//The sky's cube map, read by DiligentTools' DDS loader as the renderers read it: an sRGB RGBA8 cube with one mip level
//whose faces, +x -x +y -y +z -z in the scene's axes (y up, BSP_Root's rotation), show the sky box faces rt lf up dn ft
//bk. The test images' blue channel names their face: (face + 1) * 40, face in rt bk lf ft up dn order.
static void TestSkyEnvironmentMap(const std::filesystem::path& path)
{
    constexpr Uint32 s_SkyImageSize                     = 4;
    constexpr Uint32 s_CubeFaceCount                    = 6;
    constexpr Uint32 s_SkyFaceStep                      = 40;
    constexpr Uint32 s_RGBABytes                        = 4;
    constexpr Uint32 s_BlueChannel                      = 2;
    constexpr Uint32 s_CubeFaceSkyFace[s_CubeFaceCount] = {0, 2, 4, 5, 3, 1};

    std::ifstream file(path, std::ios::binary);
    Require(file.good(), "the sky cube map is written");
    const std::vector<char> bytes{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};

    TextureLoadInfo loadInfo;
    loadInfo.GenerateMips = false;

    RefCntAutoPtr<ITextureLoader> pLoader;
    CreateTextureLoaderFromMemory(bytes.data(), bytes.size(), false, loadInfo, &pLoader);
    Require(pLoader, "the DDS loader reads the sky cube map");

    const auto& desc = pLoader->GetTextureDesc();
    Require(desc.Type == RESOURCE_DIM_TEX_CUBE && desc.Width == s_SkyImageSize && desc.Height == s_SkyImageSize && desc.ArraySize == s_CubeFaceCount && desc.MipLevels == 1 && desc.Format == TEX_FORMAT_RGBA8_UNORM_SRGB,
            "the sky cube map is an sRGB RGBA8 cube without mips");

    for (Uint32 face = 0; face < s_CubeFaceCount; ++face)
    {
        const auto& subresource = pLoader->GetSubresourceData(0, face);
        const auto* pTexels     = static_cast<const Uint8*>(subresource.pData);
        Require(pTexels && subresource.Stride >= s_SkyImageSize * s_RGBABytes, "each cube face has its texels");

        for (Uint32 y = 0; y < s_SkyImageSize; ++y)
        {
            for (Uint32 x = 0; x < s_SkyImageSize; ++x)
                Require(pTexels[y * subresource.Stride + x * s_RGBABytes + s_BlueChannel] == (s_CubeFaceSkyFace[face] + 1) * s_SkyFaceStep, "each cube face shows its sky box face");
        }
    }
}

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::cerr << "usage: UtilGoldSrcAssetConverterDiligentLoaderTests <converter test output directory>\n";
        return EXIT_FAILURE;
    }

    const std::filesystem::path directory = argv[1];

    for (const auto* szFile : {"converter_default.glb", "converter_blueshift.glb", "converter_visibility.glb", "converter_collision.glb", "converter_embedded.gltf", "external/converter_external.glb"})
        TestDocument(directory / szFile);

    TestDocument(directory / "converter_emissive.glb");
    TestTextureLight(directory / "converter_emissive.glb");
    TestWaterMaterial(directory / "converter_default.glb");
    TestColoredPointLight(directory / "converter_point_lights.glb");
    TestDirectionalLight(directory / "converter_environment_light.glb");
    TestSkyBox(directory / "converter_skybox.glb");
    TestSkyEnvironmentMap(directory / "converter_skybox.sky.dds");

    std::cout << "DiligentTools GLTF loader tests passed\n";

    return EXIT_SUCCESS;
}
