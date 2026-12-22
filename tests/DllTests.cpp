//Tests of UtilGoldSrcAssetConverter.dll through its published interface only: the module given on the command line is
//loaded as a game would load it, the interface resolved through CreateInterface, and a conversion run with
//caller-implemented resolver and sinks. The conversion itself is covered by the BSP and MDL tests, which link the
//converter.
#include "BSPConverterTestFile.h"
#include "GoldSrcRenderMDLTestFile.h"
#include "IUtilGoldSrcAssetConverter.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <future>
#include <iostream>
#include <string>
#include <vector>

using namespace GoldSrcConverterTest;
using namespace GoldSrcAssetConverter;

static void Require(bool bCondition, const char* pMessage)
{
    if (!bCondition)
    {
        std::cerr << "FAILED: " << pMessage << '\n';
        std::exit(EXIT_FAILURE);
    }
}

//"glTF", the first word of a .glb file.
constexpr std::uint32_t s_GLBMagic = 0x46546C67;

constexpr std::size_t s_SHA256HexLength = SHA256HexCapacity - 1;

//Files of a conversion with embedded images: the asset, the area light descriptor, the shadow proxy, its report and the
//render manifest.
constexpr std::size_t s_ConvertedFileCount = 5;

//Files of a studio model conversion: the asset and the render manifest.
constexpr std::size_t s_ConvertedModelFileCount = 2;

class CWADTextureResolver final : public ITextureResolver
{
public:
    CWADTextureResolver(IUtilGoldSrcAssetConverter* pConverter, const std::vector<std::uint8_t>& wad) :
        m_pConverter(pConverter), m_Wad(wad)
    {
    }

    bool ResolveTexture(const TextureRequest& request, ResolvedTexture* pTexture) noexcept override
    {
        return request.kind == TextureKind::Miptex && m_pConverter->FindWAD3Texture(m_Wad.data(), m_Wad.size(), request.szName, pTexture);
    }

private:
    IUtilGoldSrcAssetConverter*      m_pConverter{};
    const std::vector<std::uint8_t>& m_Wad;
};

//Keeps the name and bytes of every file, or rejects them all.
class CCollectingOutputSink final : public IConversionOutputSink
{
public:
    explicit CCollectingOutputSink(bool bAccept) :
        m_bAccept(bAccept)
    {
    }

    bool WriteFile(const char* szRelativePath, const std::uint8_t* pData, std::uint64_t bytes) noexcept override
    {
        if (!m_bAccept)
            return false;

        m_Names.emplace_back(szRelativePath);
        m_Files.emplace_back(pData, pData + bytes);

        return true;
    }

    std::vector<std::string>               m_Names;
    std::vector<std::vector<std::uint8_t>> m_Files;

private:
    bool m_bAccept{};
};

class CCountingDiagnosticSink final : public IDiagnosticSink
{
public:
    void OnDiagnostic(const DiagnosticView& diagnostic) noexcept override
    {
        if (diagnostic.szMessage && diagnostic.szMessage[0])
            ++m_Count;
    }

    std::uint32_t m_Count{};
};

class CMissingStudioImage final : public IConversionFileReader
{
public:
    bool ReadFile(const char* szPath, const std::uint8_t**, std::uint64_t*) noexcept override
    {
        if (std::strcmp(szPath, "models/test/missing.tga") == 0)
            m_bRequested = true;
        return false;
    }

    bool m_bRequested{};
};

//Reads the files a conversion gave a collecting sink, by their paths.
class CCollectedPackageReader final : public IConversionFileReader
{
public:
    explicit CCollectedPackageReader(const CCollectingOutputSink& package) :
        m_Package(package)
    {
    }

    bool ReadFile(const char* szPath, const std::uint8_t** ppData, std::uint64_t* pBytes) noexcept override
    {
        const auto file = std::find(m_Package.m_Names.begin(), m_Package.m_Names.end(), szPath);

        if (file == m_Package.m_Names.end())
            return false;

        const auto& bytes = m_Package.m_Files[static_cast<std::size_t>(file - m_Package.m_Names.begin())];
        *ppData           = bytes.data();
        *pBytes           = bytes.size();

        return true;
    }

private:
    const CCollectingOutputSink& m_Package;
};

//Rebuilds the shadow proxy of a converted package through the interface: the same world model gives the conversion's
//proxy again.
static void TestShadowProxyRebuild(IUtilGoldSrcAssetConverter* pConverter, const CCollectingOutputSink& package)
{
    static constexpr char s_ManifestPath[] = "converter_test.manifest.json";
    static constexpr char s_ProxyPath[]    = "converter_test/converter_test.shadow.glb";

    CCollectedPackageReader reader(package);
    CCollectingOutputSink   rebuilt(true);

    ShadowProxyRequestView request;
    request.command        = ShadowProxyCommand::Rebuild;
    request.szManifestPath = s_ManifestPath;
    request.pFileReader    = &reader;
    request.pOutputSink    = &rebuilt;

    const auto summary = pConverter->UpdateShadowProxy(request);
    Require(summary.error == ConversionError::None && summary.outcome == ShadowProxyOutcome::Generated && std::strlen(summary.szCasterDigest) == s_SHA256HexLength, "the DLL rebuilds the shadow proxy");

    const auto converted = std::find(package.m_Names.begin(), package.m_Names.end(), s_ProxyPath);
    Require(converted != package.m_Names.end() && !rebuilt.m_Names.empty() && rebuilt.m_Names.front() == s_ProxyPath, "the rebuilt proxy replaces the converted one");
    Require(rebuilt.m_Files.front() == package.m_Files[static_cast<std::size_t>(converted - package.m_Names.begin())], "rebuild gives the conversion's proxy");

    request.pFileReader = nullptr;
    Require(pConverter->UpdateShadowProxy(request).error == ConversionError::InvalidRequest, "a shadow proxy request without a reader is rejected");
}

static void TestStudioCallbacks(IUtilGoldSrcAssetConverter* pConverter, const MDLConversionRequestView& model)
{
    static constexpr char s_Material[] = R"({ "classname" "studio_texture" "basetexture" "skin_a" "replacetexture" "models/test/missing.tga" })";
    const auto            Convert      = [pConverter, &model]() {
        auto                    request = model;
        CMissingStudioImage     reader;
        CCountingDiagnosticSink diagnostics;
        CCollectingOutputSink   sink(true);
        request.pFileReader       = &reader;
        request.pMaterialFile     = reinterpret_cast<const std::uint8_t*>(s_Material);
        request.materialFileBytes = sizeof(s_Material) - 1;
        request.pDiagnosticSink   = &diagnostics;
        request.pOutputSink       = &sink;
        const auto result         = pConverter->ConvertMDL(request);
        Require(result.error == ConversionError::None && reader.m_bRequested, "DLL calls the model file reader");
        Require(diagnostics.m_Count && diagnostics.m_Count == result.warningCount, "missing image diagnostics reach the caller");
        Require(sink.m_Files.size() == s_ConvertedModelFileCount, "a missing replacement keeps the model texture");
        return sink.m_Files;
    };

    auto                  rejected = model;
    CCollectingOutputSink sink(false);
    rejected.pOutputSink = &sink;
    Require(pConverter->ConvertMDL(rejected).error == ConversionError::OutputFailed, "the DLL propagates a failed model write");
    const auto expected   = Convert();
    auto       concurrent = std::async(std::launch::async, Convert);
    Require(expected == Convert() && expected == concurrent.get(), "concurrent DLL conversions use independent callbacks and produce identical files");
}

int main(int argc, char** argv)
{
    Require(argc > 1, "the converter module path is given");

    auto* hModule = Sys_LoadModule(argv[1]);
    Require(hModule, "the converter module loads");

    const auto factory = Sys_GetFactory(hModule);
    Require(factory, "the converter module exports CreateInterface");
    Require(!factory("UtilGoldSrcAssetConverterAPI_000", nullptr), "an unknown interface version is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_001", nullptr), "the request layout without emissiveScale is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_002", nullptr), "the request layout without pointLightIntensityScale is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_003", nullptr), "the request layout without area light options is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_004", nullptr), "the request layout without environmentLightIntensityScale is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_005", nullptr), "the request layout without sky box options is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_006", nullptr), "the request layout with one option for the sky box and its cube map is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_007", nullptr), "the request layout without the sun angular size is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_008", nullptr), "the interface without studio model conversion is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_009", nullptr), "the model request layout without material file is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_010", nullptr), "the interface without the studio cache key is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_011", nullptr), "the request layout without shadow proxy options is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_012", nullptr), "the interface without UpdateShadowProxy is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_013", nullptr), "the request layout without water options is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_014", nullptr), "the statistics without water volume counts are refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_015", nullptr), "the request layout without the baseline exposure is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_016", nullptr), "the request layout without the auto exposure is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_017", nullptr), "the absolute emissive multiplier is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_018", nullptr), "the request layout without the glass texture list is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_020", nullptr), "the request layout without water ripple options is refused");
    Require(!factory("UtilGoldSrcAssetConverterAPI_021", nullptr), "the request layout without the glass volume option is refused");

    auto* pConverter = static_cast<IUtilGoldSrcAssetConverter*>(factory(UTIL_GOLDSRC_ASSET_CONVERTER_INTERFACE_VERSION, nullptr));
    Require(pConverter, "the converter interface is published");

    //WAD lookup ignores case, as the engine's does.
    const auto wad = MakeConverterTestWAD("!WATER", TestBSPTextureSize, TestBSPTextureSize);

    ResolvedTexture texture;
    Require(pConverter->FindWAD3Texture(wad.data(), wad.size(), "!water", &texture) && texture.format == ResolvedTextureFormat::Miptex && texture.width == TestBSPTextureSize,
            "a WAD texture is found through the interface");
    Require(!pConverter->FindWAD3Texture(wad.data(), wad.size(), "missing", &texture), "a missing WAD texture is not found");

    const auto file = MakeConverterTestBSP();

    CWADTextureResolver     resolver(pConverter, wad);
    CCollectingOutputSink   outputSink(true);
    CCountingDiagnosticSink diagnosticSink;

    BSPConversionRequestView request;
    request.asset.szIdentifier = "maps/converter_test.bsp";
    request.asset.pFile        = file.data();
    request.asset.fileBytes    = static_cast<std::uint32_t>(file.size());
    request.pTextureResolver   = &resolver;
    request.szSourcePath       = "maps/converter_test.bsp";
    request.pOutputSink        = &outputSink;
    request.pDiagnosticSink    = &diagnosticSink;

    const auto summary = pConverter->ConvertBSP(request);
    Require(summary.error == ConversionError::None && !summary.szErrorMessage[0], "the test BSP converts through the interface");
    const std::vector<std::string> expectedNames = {"converter_test/converter_test.glb", "converter_test/converter_test.sh9/area-lights.json", "converter_test/converter_test.shadow.glb",
                                                    "converter_test/converter_test.shadow.report.json", "converter_test.manifest.json"};
    Require(outputSink.m_Names.size() == s_ConvertedFileCount && outputSink.m_Names == expectedNames,
            "the sink receives the asset, the area light descriptor, the shadow proxy and its report, and the render manifest");

    std::uint32_t magic{};
    Require(outputSink.m_Files.front().size() > sizeof(magic), "the asset has a header");
    std::memcpy(&magic, outputSink.m_Files.front().data(), sizeof(magic));
    Require(magic == s_GLBMagic, "the asset is a .glb file");

    Require(summary.warningCount > 0 && summary.warningCount == diagnosticSink.m_Count, "every diagnostic reaches the sink");
    Require(summary.converterVersion > 0 && summary.extrasSchemaVersion > 0, "the summary carries the module's versions");
    Require(std::strlen(summary.szSourceHash) == s_SHA256HexLength && std::strlen(summary.szTextureHash) == s_SHA256HexLength, "the summary carries both digests");
    Require(std::strstr(summary.szCacheKey, summary.szSourceHash) != nullptr, "the cache key holds the source digest");
    Require(summary.statistics.modelCount == ConverterTestModelCount, "the summary carries the statistics");

    TestShadowProxyRebuild(pConverter, outputSink);

    const std::string defaultAsset(outputSink.m_Files.front().begin(), outputSink.m_Files.front().end());
    Require(defaultAsset.find("KHR_lights_punctual") != std::string::npos, "the real DLL exports a punctual light by default");
    CCollectingOutputSink disabledLightSink(true);
    request.pOutputSink                      = &disabledLightSink;
    request.options.pointLightIntensityScale = 0;
    const auto disabledLights                = pConverter->ConvertBSP(request);
    Require(disabledLights.error == ConversionError::None && disabledLightSink.m_Files.size() == s_ConvertedFileCount, "the DLL accepts the new point light scale option");
    const std::string disabledAsset(disabledLightSink.m_Files.front().begin(), disabledLightSink.m_Files.front().end());
    Require(disabledAsset.find("KHR_lights_punctual") == std::string::npos && std::strcmp(summary.szCacheKey, disabledLights.szCacheKey) != 0, "the DLL option disables lights and changes the cache key");
    request.options.pointLightIntensityScale = 1;

    CCollectingOutputSink disabledEnvironmentSink(true);
    request.pOutputSink                            = &disabledEnvironmentSink;
    request.options.environmentLightIntensityScale = 0;
    const auto disabledEnvironment                 = pConverter->ConvertBSP(request);
    Require(disabledEnvironment.error == ConversionError::None && std::strcmp(summary.szCacheKey, disabledEnvironment.szCacheKey) != 0, "the DLL accepts the environment light scale option, which changes the cache key");
    request.options.environmentLightIntensityScale = BSPConversionOptions{}.environmentLightIntensityScale;

    CCollectingOutputSink angularSizeSink(true);
    request.pOutputSink                                = &angularSizeSink;
    constexpr float s_CustomSunAngularSizeDegrees      = 5.0f;
    request.options.environmentLightAngularSizeDegrees = s_CustomSunAngularSizeDegrees;
    const auto angularSize                             = pConverter->ConvertBSP(request);
    Require(ConversionError::None == angularSize.error && std::strcmp(summary.szCacheKey, angularSize.szCacheKey) != 0, "the DLL accepts the sun angular size option, which changes the cache key");
    request.options.environmentLightAngularSizeDegrees = MaxEnvironmentLightAngularSizeDegrees + 1.0f;
    const auto invalidAngularSize                      = pConverter->ConvertBSP(request);
    Require(ConversionError::InvalidRequest == invalidAngularSize.error, "the DLL validates the appended sun angular size option");
    request.options = BSPConversionOptions{};

    //The sky box options reach the DLL: each changes the cache key.
    for (auto setOption : {+[](BSPConversionOptions& options) { options.bExportSkyEnvironmentMap = false; }, +[](BSPConversionOptions& options) { options.bExportSkyBoxGeometry = true; }, +[](BSPConversionOptions& options) { options.skyRadianceScale = 0; }})
    {
        CCollectingOutputSink skySink(true);
        request.pOutputSink = &skySink;
        setOption(request.options);

        const auto sky = pConverter->ConvertBSP(request);
        Require(sky.error == ConversionError::None && std::strcmp(summary.szCacheKey, sky.szCacheKey) != 0, "the DLL accepts the sky box options, which change the cache key");
        request.options = BSPConversionOptions{};
    }

    //The appended baseline exposure reaches the DLL: it changes the cache key, and one out of its range is refused.
    CCollectingOutputSink baselineSink(true);
    constexpr float       s_CustomBaselineExposureEV = -14.0f;
    request.pOutputSink                              = &baselineSink;
    request.options.baselineExposureEV               = s_CustomBaselineExposureEV;
    const auto baseline                              = pConverter->ConvertBSP(request);
    Require(ConversionError::None == baseline.error && std::strcmp(summary.szCacheKey, baseline.szCacheKey) != 0, "the DLL accepts the baseline exposure option, which changes the cache key");
    request.options.baselineExposureEV = MaxBaselineExposureEV + 1.0f;
    const auto invalidBaseline         = pConverter->ConvertBSP(request);
    Require(ConversionError::InvalidRequest == invalidBaseline.error, "the DLL validates the appended baseline exposure option");
    request.options = BSPConversionOptions{};

    //The appended auto exposure reaches the DLL: it changes the cache key, and limits the renderers would ignore are refused.
    CCollectingOutputSink autoExposureSink(true);
    constexpr float       s_CustomAutoExposureKey = 0.18f;
    request.pOutputSink                           = &autoExposureSink;
    request.options.autoExposure.bKey             = true;
    request.options.autoExposure.key              = s_CustomAutoExposureKey;
    const auto autoExposure                       = pConverter->ConvertBSP(request);
    Require(ConversionError::None == autoExposure.error && std::strcmp(summary.szCacheKey, autoExposure.szCacheKey) != 0, "the DLL accepts the auto exposure option, which changes the cache key");
    request.options.autoExposure.bLimits = true;
    request.options.autoExposure.minEV   = MaxAutoExposureEV;
    request.options.autoExposure.maxEV   = MinAutoExposureEV;
    const auto invalidAutoExposure       = pConverter->ConvertBSP(request);
    Require(ConversionError::InvalidRequest == invalidAutoExposure.error, "the DLL validates the appended auto exposure option");
    request.options = BSPConversionOptions{};

    //The appended glass texture list reaches the DLL: it changes the cache key, and a list that is not valid is refused.
    CCollectingOutputSink glassSink(true);
    request.pOutputSink     = &glassSink;
    request.szGlassTextures = R"({"textures": ["floor2"]})";
    const auto glass        = pConverter->ConvertBSP(request);
    Require(ConversionError::None == glass.error && std::strcmp(summary.szCacheKey, glass.szCacheKey) != 0, "the DLL accepts the glass texture list, which changes the cache key");
    request.szGlassTextures = R"({"textures": [""]})";
    const auto invalidGlass = pConverter->ConvertBSP(request);
    Require(ConversionError::InvalidRequest == invalidGlass.error, "the DLL validates the appended glass texture list");
    request.szGlassTextures = nullptr;

    //Requests without output sink fail with a message.
    request.pOutputSink = nullptr;

    const auto noSink = pConverter->ConvertBSP(request);
    Require(noSink.error == ConversionError::InvalidRequest && noSink.szErrorMessage[0], "a request without output sink is rejected");

    //A rejected file fails the conversion; the message naming it is cut to the summary's capacity.
    const std::string longName(MaxConversionStringLength, 'a');

    CCollectingOutputSink rejectingSink(false);
    request.pOutputSink    = &rejectingSink;
    request.szResourceName = longName.c_str();

    const auto rejected = pConverter->ConvertBSP(request);
    Require(rejected.error == ConversionError::OutputFailed && std::strlen(rejected.szErrorMessage) == ErrorMessageCapacity - 1, "a rejected file fails with a truncated message");

    //A studio model converts through the interface into its asset and manifest.
    const auto model = GoldSrcRenderTest::MakeTestMDL();

    CCollectingOutputSink   modelSink(true);
    CCountingDiagnosticSink modelDiagnosticSink;

    MDLConversionRequestView modelRequest;
    modelRequest.pModelFile        = model.bytes.data();
    modelRequest.modelFileBytes    = static_cast<std::uint32_t>(model.bytes.size());
    modelRequest.szSourceModelPath = "models/converter_test.mdl";
    modelRequest.pOutputSink       = &modelSink;
    modelRequest.pDiagnosticSink   = &modelDiagnosticSink;

    const auto modelSummary = pConverter->ConvertMDL(modelRequest);
    Require(modelSummary.error == ConversionError::None && !modelSummary.szErrorMessage[0], "the test model converts through the interface");
    Require(modelSink.m_Names.size() == s_ConvertedModelFileCount && modelSink.m_Names.front() == "models/converter_test/converter_test.glb" && modelSink.m_Names.back() == "models/converter_test.manifest.json",
            "the sink receives the asset, then the manifest");
    std::memcpy(&magic, modelSink.m_Files.front().data(), sizeof(magic));
    Require(magic == s_GLBMagic, "the model asset is a .glb file");
    Require(modelSummary.warningCount == modelDiagnosticSink.m_Count && modelSummary.converterVersion > 0 && modelSummary.extrasSchemaVersion > 0, "the model summary carries diagnostics and versions");
    Require(std::strlen(modelSummary.szSourceHash) == s_SHA256HexLength && std::strlen(modelSummary.szRenderAssetHash) == s_SHA256HexLength && std::strstr(modelSummary.szCacheKey, modelSummary.szSourceHash) != nullptr,
            "the model summary carries the digests and cache key");
    Require(modelSummary.statistics.boneCount == GoldSrcRenderTest::TestMDLBoneCount, "the model summary carries the statistics");

    //The cache key without conversion needs no output sink and matches the conversion's.
    auto keyRequest        = modelRequest;
    keyRequest.pOutputSink = nullptr;

    const auto keySummary = pConverter->ComputeMDLCacheKey(keyRequest);
    Require(keySummary.error == ConversionError::None && std::strcmp(keySummary.szCacheKey, modelSummary.szCacheKey) == 0 && std::strcmp(keySummary.szSourceHash, modelSummary.szSourceHash) == 0,
            "the cache key computed through the interface is the conversion's");
    Require(keySummary.converterVersion == modelSummary.converterVersion && keySummary.extrasSchemaVersion == modelSummary.extrasSchemaVersion, "the cache key summary carries the versions");

    TestStudioCallbacks(pConverter, modelRequest);
    modelRequest.options.scaleFactor = 0;
    const auto invalidScale          = pConverter->ConvertMDL(modelRequest);
    Require(invalidScale.error == ConversionError::InvalidRequest && invalidScale.szErrorMessage[0], "the DLL validates the model scale");

    keyRequest.options.scaleFactor = 0;
    const auto invalidKeyScale     = pConverter->ComputeMDLCacheKey(keyRequest);
    Require(invalidKeyScale.error == ConversionError::InvalidRequest && invalidKeyScale.szErrorMessage[0] && !invalidKeyScale.szCacheKey[0], "the cache key validates the model scale");

    Sys_UnloadModule(hModule);

    std::cout << "UtilGoldSrcAssetConverter DLL tests passed\n";

    return EXIT_SUCCESS;
}
