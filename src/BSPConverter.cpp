#include "BSPConverterInternal.h"
#include "BSPGlass.h"
#include "BSPGlassVolume.h"
#include "BSPContentsLiquids.h"
#include "BSPSurfaceMaterials.h"
#include "CoordinateConverter.h"
#include "PNGEncoder.h"
#include "ShadowProxy.h"
#include "ShadowProxyHull.h"
#include "Vector3d.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <new>
#include <optional>
#include <set>
#include <stdexcept>
#include <string_view>

namespace GoldSrcAssetConverter
{
//Placeholder colors of materials without image: sky faces, which GoldSrc covers with the sky box, and faces whose
//texture could not be resolved.
constexpr std::size_t s_ColorComponents                            = 4;
static const double   s_SkyPlaceholderColor[s_ColorComponents]     = {0.5, 0.7, 1.0, 1.0};
static const double   s_MissingPlaceholderColor[s_ColorComponents] = {1.0, 0.0, 1.0, 1.0};

//Alpha tested texels are those whose alpha is below this; '{' textures only have alpha 0 or 1.
constexpr double s_AlphaCutoff = 0.5;

//GoldSrc's default "_light" brightness and RGB normalization of light entities, used as a relighting starting point.
constexpr double      s_DefaultLightBrightness = 300;
constexpr double      s_LightRGBNormalization  = 255;
constexpr std::size_t s_LightColorComponents   = 3;
constexpr std::size_t s_LightMaxComponents     = s_LightColorComponents + 1;

//GoldSrc's light compiler (qrad) multiplies every channel of a light other than the sun by the square of its peak
//channel over this divisor, so that a point light grows with the cube of its brightness while the sun keeps its own;
//both then add to the lightmap alike, a point light divided by the squared distance in units.
constexpr double s_QRADPointLightPeakDivisor = 10;

//Lux per unit of that lightmap contribution: the sun's at the default environmentLightIntensityScale, which point
//lights are calibrated against, whatever sun a request converts.
static const double s_PointLightLuxPerLightmapUnit = BSPConversionOptions{}.environmentLightIntensityScale;

//The point light multiplier texture lights follow when a request leaves point lights out (a multiplier of 0): the
//default one, of the units at the default sun.
static const double s_DefaultPointLightIntensityScale = BSPConversionOptions{}.pointLightIntensityScale;

//glTF directional and spot lights shine along their local -z; this rotation about y turns -z into +x, the forward axis
//that GoldSrc angles rotate.
constexpr double s_LightAxisToForwardRotationY = -90.0;

//The half angle of a light_spot's cone, in degrees, that qrad takes when "_cone" is missing or 0.
constexpr double s_DefaultSpotConeDegrees = 10;

//The widest half angle of a glTF spot light's cone, in degrees: KHR_lights_punctual limits outerConeAngle to pi / 2.
constexpr double s_MaxSpotConeDegrees = 90;

//The "angle" values by which qrad aims a light_spot straight up and down.
constexpr double s_QRADAngleUp   = -1;
constexpr double s_QRADAngleDown = -2;

//The pitches of light angles (see GetLightDirection) that point straight up and down.
constexpr float s_LightPitchUp   = 90;
constexpr float s_LightPitchDown = -90;

//Largest component difference of two light_environment directions still taken as the same direction.
constexpr double s_EnvironmentLightDirectionTolerance = 1e-6;
constexpr double s_Pi                                 = 3.14159265358979323846;
constexpr double s_DegreesToRadians                   = s_Pi / 180.0;
constexpr double s_RadiansToDegrees                   = 180.0 / s_Pi;

//x, y, z, w of a glTF node rotation.
constexpr std::size_t s_QuaternionComponents = 4;

//Normals shorter than this are rebuilt (see NormalizePrimitiveNormals).
constexpr float s_MinNormalLength = 1e-6f;

constexpr char s_DefaultResourceName[]    = "map";
constexpr char s_ExternalImageDirectory[] = "textures/";
constexpr char s_UnlitExtension[]         = "KHR_materials_unlit";

//Dielectric defaults of slime; the water* options cover water only. Slime is murky: most of its light is its
//texture's diffuse reflection, and its medium takes the average color of its texture from light over
//s_SlimeAttenuationDistance GoldSrc units. s_MinSlimeAttenuation keeps the absorption of black texels finite.
constexpr float  s_SlimeTransmission        = 0.25f;
constexpr double s_SlimeAttenuationDistance = 256.0;
constexpr double s_MinSlimeAttenuation      = 1e-4;

constexpr float s_SlimeIOR            = 1.333f;
constexpr float s_LiquidRoughness     = 0.02f;
constexpr int   s_NodeNameIndexDigits = 4;

//What lava emits of its texture, relative to the radiance the map's baseline exposure shows as 1. GoldSrc draws lava at
//its texture's full brightness, whatever the light around it; the value matches that in game on q1_start.
constexpr double s_LavaEmission = 1.25;

//How far the faces of lava stand off their planes, in GoldSrc units (see OffsetLavaFaces).
constexpr float s_LavaFaceOffset = 1.0f / 32;

//The layers of a transmissive liquid's water normal map, and the components of a velocity in its texture coordinates.
constexpr std::size_t s_WaterRippleLayers  = 4;
constexpr std::size_t s_TexcoordComponents = 2;

//The scroll velocities of the layers, in texture coordinates per second (extras.goldsrc.waterRipple.scrollVelocities):
//those of the water shader of MetaHookSv's Renderer plugin, which averages the four layers.
constexpr std::array<std::array<double, s_TexcoordComponents>, s_WaterRippleLayers> s_WaterRippleScrollVelocities = {{{0.2, 0.15}, {-0.13, 0.11}, {-0.14, -0.16}, {0.17, 0.15}}};

//Files beside the asset, in <resource>/: the light probe directory <resource>.sh9/ holds the area light descriptor
//written here and the SH9 files a later bake writes. The render manifest is <resource>.manifest.json beside <resource>/.
constexpr char s_LightProbeDirectoryExtension[] = ".sh9/";
constexpr char s_AreaLightFileName[]            = "area-lights.json";
constexpr char s_LightProbeHeaderFileName[]     = "runtime.json";
constexpr char s_LightProbeAtlasFileName[]      = "atlas_rgba32f.bin";
constexpr char s_ManifestExtension[]            = ".manifest.json";
constexpr char s_ManifestWorldRole[]            = "world";
constexpr char s_ManifestWorldNodeName[]        = "World";
constexpr char s_ManifestLightProbeType[]       = "SH9";
constexpr char s_ManifestSkyNodeName[]          = "Sky";
constexpr char s_ManifestEnvironmentLightType[] = "EnvironmentLight";
constexpr char s_SkyEnvironmentMapExtension[]   = ".sky.dds";

//The suffix of the second material of a name (see MakeUniqueMaterialName).
constexpr std::uint32_t s_FirstMaterialNameSuffix = 2;

//Columns of a face record (MakePrimitiveExtras), named in the asset's extras.
static const char* const s_FaceRecordFields[] = {"face", "firstIndex", "indexCount", "texInfo", "sourceSurface", "lightmapPage", "lightmapX", "lightmapY", "lightmapWidth",
                                                 "lightmapHeight", "style0", "style1", "style2", "style3", "lightOffset", "textureMinS", "textureMinT"};

const char* GetGeometryKindName(BSPGeometryKind kind)
{
    switch (kind)
    {
        case BSPGeometryKind::Sky:
            return "sky";
        case BSPGeometryKind::Water:
            return "water";
        case BSPGeometryKind::Glass:
            return "glass";
        case BSPGeometryKind::Surface:
            break;
    }

    return "surface";
}

//Node and mesh name part of a kind.
static const char* GetGeometryKindNodeName(BSPGeometryKind kind)
{
    switch (kind)
    {
        case BSPGeometryKind::Sky:
            return "Sky";
        case BSPGeometryKind::Water:
            return "Water";
        case BSPGeometryKind::Glass:
            return "Glass";
        case BSPGeometryKind::Surface:
            break;
    }

    return "Geometry";
}

std::uint32_t CBSPMaterialRegistry::Register(const BSPMaterialKey& key)
{
    const auto it = m_Indices.find(key);

    if (it != m_Indices.end())
        return it->second;

    const auto index = static_cast<std::uint32_t>(m_Keys.size());

    m_Indices.emplace(key, index);
    m_Keys.push_back(key);

    return index;
}

//Characters of output file names: letters, digits, '-', '_' and '.'.
static std::string MakeSafeFileName(const std::string& name)
{
    std::string safe;

    for (const auto c : name)
        safe.push_back(std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' || c == '.' ? c : '_');

    return safe;
}

//The request's resource name, otherwise the identifier's file name without extension.
static std::string GetResourceName(const BSPConversionRequestView& request)
{
    if (request.szResourceName && *request.szResourceName)
        return MakeSafeFileName(request.szResourceName);

    if (!request.asset.szIdentifier || !*request.asset.szIdentifier)
        return s_DefaultResourceName;

    std::string name = request.asset.szIdentifier;

    const auto separator = name.find_last_of("/\\");

    if (separator != std::string::npos)
        name = name.substr(separator + 1);

    const auto extension = name.find_last_of('.');

    if (extension != std::string::npos && extension)
        name = name.substr(0, extension);

    return name.empty() ? std::string(s_DefaultResourceName) : MakeSafeFileName(name);
}

//The resource name also names the asset's directory, so "." and ".." would leave the sink's root.
static bool IsValidResourceDirectory(const std::string& resourceName)
{
    return resourceName.find_first_not_of('.') != std::string::npos;
}

//The render manifest's autoExposure entry: the members whose flags autoExposure sets, as the shortest decimals of their
//floats, an empty object for none.
static nlohmann::json MakeAutoExposureEntry(const BSPAutoExposureOptions& autoExposure)
{
    auto entry = nlohmann::json::object();

    if (autoExposure.bKey)
        entry["key"] = ToShortestDecimal(autoExposure.key);

    if (autoExposure.bLimits)
    {
        entry["minEV"] = ToShortestDecimal(autoExposure.minEV);
        entry["maxEV"] = ToShortestDecimal(autoExposure.maxEV);
    }

    if (autoExposure.bBrightenTime)
        entry["brightenTimeSeconds"] = ToShortestDecimal(autoExposure.brightenTimeSeconds);

    if (autoExposure.bDarkenTime)
        entry["darkenTimeSeconds"] = ToShortestDecimal(autoExposure.darkenTimeSeconds);

    return entry;
}

//Why the auto exposure options of a map of the baseline exposure baselineEV cannot be written, or null: the renderers
//would ignore them (see BSPAutoExposureOptions).
static const char* FindAutoExposureOptionsError(const BSPAutoExposureOptions& autoExposure, float baselineEV)
{
    const bool bKeyValid = !autoExposure.bKey || (std::isfinite(autoExposure.key) && autoExposure.key > 0);
    if (!bKeyValid)
        return "the auto exposure key must be finite and above 0";

    const bool bBrightenTimeValid = !autoExposure.bBrightenTime || (std::isfinite(autoExposure.brightenTimeSeconds) && autoExposure.brightenTimeSeconds >= 0);
    const bool bDarkenTimeValid   = !autoExposure.bDarkenTime || (std::isfinite(autoExposure.darkenTimeSeconds) && autoExposure.darkenTimeSeconds >= 0);
    if (!bBrightenTimeValid || !bDarkenTimeValid)
        return "the auto exposure time constants must be finite and at least 0 seconds";

    if (autoExposure.bLimits)
    {
        const bool bFinite  = std::isfinite(autoExposure.minEV) && std::isfinite(autoExposure.maxEV);
        const bool bOrdered = autoExposure.minEV <= autoExposure.maxEV;
        const bool bInRange = autoExposure.minEV + baselineEV >= MinAutoExposureEV && autoExposure.maxEV + baselineEV <= MaxAutoExposureEV;
        if (!bFinite || !bOrdered || !bInRange)
            return "the auto exposure limits must be finite, the lower not above the upper, and within [-32, 32] EV once the baseline exposure moves them";
    }

    return nullptr;
}

//The render manifest of an asset (docs/BSPConversion.md, "Render manifest"). Paths are relative to the manifest's
//directory, which holds the asset directory. A renderer reads the model and, through it, its buffers and images; the
//light probe files are named before a bake writes them, so that the manifest stays valid once they exist. The manifest
//is also a Donut / RTXPT scene file: models are path strings and graph nodes index them, which is all a scene loader
//reads. With the sky's cube map, the sky node is the scene's environment light: the cube map, whose texels times
//skyRadianceScale are the radiance seen in the directions they show. shadowProxy is the shadowProxy entry, null without
//a shadow proxy. baselineExposureEV is written only when it is not 0, which readers take its absence for, and
//autoExposure only when the options set one of its members (see MakeAutoExposureEntry).
static nlohmann::json MakeRenderManifest(const BSPConversionOptions& options, const std::string& assetPath, const std::string& lightProbeDirectory, const std::string& environmentMapPath, const std::string& sourceDigest, const nlohmann::json& shadowProxy)
{
    const auto lightProbeHeader = lightProbeDirectory + s_LightProbeHeaderFileName;
    const auto lightProbeAtlas  = lightProbeDirectory + s_LightProbeAtlasFileName;

    nlohmann::json world;
    world["name"]  = s_ManifestWorldNodeName;
    world["model"] = 0;
    world["role"]  = s_ManifestWorldRole;

    nlohmann::json lightProbes;
    lightProbes["type"]   = s_ManifestLightProbeType;
    lightProbes["header"] = lightProbeHeader;
    lightProbes["atlas"]  = lightProbeAtlas;

    nlohmann::json manifest;
    manifest["schemaVersion"]    = RenderManifestSchemaVersion;
    manifest["converterVersion"] = ConverterVersion;
    manifest["bspSha256"]        = sourceDigest;
    manifest["unitScale"]        = options.scaleFactor;
    manifest["models"]           = nlohmann::json::array({assetPath});
    manifest["graph"]            = nlohmann::json::array({std::move(world)});
    manifest["lightProbes"]      = std::move(lightProbes);

    if (!environmentMapPath.empty())
    {
        nlohmann::json sky;
        sky["name"]          = s_ManifestSkyNodeName;
        sky["type"]          = s_ManifestEnvironmentLightType;
        sky["path"]          = environmentMapPath;
        sky["radianceScale"] = nlohmann::json::array({options.skyRadianceScale, options.skyRadianceScale, options.skyRadianceScale});

        manifest["graph"].push_back(std::move(sky));
    }

    if (options.baselineExposureEV != 0)
        manifest["baselineExposureEV"] = options.baselineExposureEV;

    auto autoExposure = MakeAutoExposureEntry(options.autoExposure);
    if (!autoExposure.empty())
        manifest["autoExposure"] = std::move(autoExposure);

    if (!shadowProxy.is_null())
        manifest["shadowProxy"] = shadowProxy;

    return manifest;
}

//The multiplier of normalized RAD texture light intensity: emissiveScale relative to the point light multiplier, so
//that texture lights keep their ratio to point lights in the units the request gives point lights. A point light
//multiplier of 0, which only leaves point lights out, counts as s_DefaultPointLightIntensityScale.
static double GetTextureLightScale(const BSPConversionOptions& options)
{
    const bool   bPointLightsScaled = options.pointLightIntensityScale != 0;
    const double pointLightScale    = bPointLightsScaled ? options.pointLightIntensityScale : s_DefaultPointLightIntensityScale;

    return options.emissiveScale * pointLightScale;
}

static bool ValidateOptions(const BSPConversionOptions& options, std::string& error)
{
    if (options.format != OutputFormat::GLB && options.format != OutputFormat::GLTF)
    {
        error = "unknown output format";
        return false;
    }

    if (!std::isfinite(options.scaleFactor) || !(options.scaleFactor > 0))
    {
        error = "the scale factor must be finite and above 0";
        return false;
    }

    if (!std::isfinite(options.emissiveScale) || options.emissiveScale < 0)
    {
        error = "the emissive scale must be finite and nonnegative";
        return false;
    }

    if (options.maxAreaLightsPerGroup < 1 || options.maxAreaLightsPerGroup > 64)
    {
        error = "area lights per group must be in [1, 64]";
        return false;
    }

    if (!std::isfinite(options.pointLightIntensityScale) || options.pointLightIntensityScale < 0)
    {
        error = "the point light intensity scale must be finite and nonnegative";
        return false;
    }

    if (!std::isfinite(options.environmentLightIntensityScale) || options.environmentLightIntensityScale < 0)
    {
        error = "the environment light intensity scale must be finite and nonnegative";
        return false;
    }

    if (!std::isfinite(options.environmentLightAngularSizeDegrees) || options.environmentLightAngularSizeDegrees < 0 ||
        options.environmentLightAngularSizeDegrees > MaxEnvironmentLightAngularSizeDegrees)
    {
        error = "the environment light angular size must be finite and in [0, " + std::to_string(static_cast<int>(MaxEnvironmentLightAngularSizeDegrees)) + "] degrees";
        return false;
    }

    if (!std::isfinite(options.skyRadianceScale) || options.skyRadianceScale < 0)
    {
        error = "the sky radiance scale must be finite and nonnegative";
        return false;
    }

    if (!std::isfinite(options.baselineExposureEV) || options.baselineExposureEV < MinBaselineExposureEV || options.baselineExposureEV > MaxBaselineExposureEV)
    {
        error = "the baseline exposure must be finite and in [" + std::to_string(static_cast<int>(MinBaselineExposureEV)) + ", " + std::to_string(static_cast<int>(MaxBaselineExposureEV)) + "] EV";
        return false;
    }

    //After the baseline exposure, which moves the limits.
    const auto* szAutoExposureError = FindAutoExposureOptionsError(options.autoExposure, options.baselineExposureEV);
    if (szAutoExposureError)
    {
        error = szAutoExposureError;
        return false;
    }

    if (!std::isfinite(options.shadowProxyThickness) || !(options.shadowProxyThickness > 0))
    {
        error = "the shadow proxy thickness must be finite and above 0";
        return false;
    }

    if (!std::isfinite(options.shadowProxyChunkSize) || options.shadowProxyChunkSize < MinShadowProxyChunkSize)
    {
        error = "the shadow proxy chunk size must be finite and at least " + std::to_string(static_cast<int>(MinShadowProxyChunkSize));
        return false;
    }

    if (!std::isfinite(options.waterTransmissionFactor) || options.waterTransmissionFactor < 0 || options.waterTransmissionFactor > 1)
    {
        error = "the water transmission factor must be finite and in [0, 1]";
        return false;
    }

    if (!std::isfinite(options.waterIOR) || options.waterIOR < 1)
    {
        error = "the water IOR must be finite and at least 1";
        return false;
    }

    if (!std::isfinite(options.waterRoughness) || options.waterRoughness < 0 || options.waterRoughness > 1)
    {
        error = "the water roughness must be finite and in [0, 1]";
        return false;
    }

    //KHR_materials_volume allows a zero component, which absorbs that channel entirely; RTXPT's absorption coefficient
    //-log(color) / distance is then infinite. Colors are in (0, 1]: white absorbs nothing, which is how to turn
    //absorption off. The distance is finite and above 0, as the extension requires.
    for (const auto component : options.waterAttenuationColor)
    {
        if (!std::isfinite(component) || !(component > 0) || component > 1)
        {
            error = "the water attenuation color components must be finite and in (0, 1]";
            return false;
        }
    }

    if (!std::isfinite(options.waterAttenuationDistance) || !(options.waterAttenuationDistance > 0))
    {
        error = "the water attenuation distance must be finite and above 0";
        return false;
    }

    if (!std::isfinite(options.waterRippleStrength) || !(options.waterRippleStrength > 0))
    {
        error = "the water ripple strength must be finite and above 0";
        return false;
    }

    return true;
}

//The caller's bindings, completed with a binding for every other present miptex slot (slots, ascending), so that
//BuildBSPWorld gives every face its texture's size, category and texinfo flags, as the engine names every texture it
//loads. The added bindings carry GoldSrcRender::InvalidAssetId: the converter resolves images by slot, not by asset.
//Returns false when a caller binding names a slot without miptex or a slot bound twice.
static bool BindEveryMiptex(BSPConversionSource& source, const std::vector<std::uint32_t>& slots, std::string& error)
{
    constexpr std::uint32_t s_Unbound = std::numeric_limits<std::uint32_t>::max();

    const auto& asset = source.pRequest->asset;

    source.bindings.clear();
    source.bindingSlots.clear();

    if (asset.textureCount && !asset.pTextures)
    {
        error = "the request has texture bindings without an array";
        return false;
    }

    //Caller binding of each present slot.
    std::vector<std::uint32_t> callerBindings(slots.size(), s_Unbound);

    for (std::uint32_t i = 0; i < asset.textureCount; ++i)
    {
        const auto slot = asset.pTextures[i].slot;
        const auto it   = std::lower_bound(slots.begin(), slots.end(), slot);

        if (it == slots.end() || *it != slot)
        {
            error = "texture binding " + std::to_string(i) + " names miptex slot " + std::to_string(slot) + ", which the texture lump does not hold";
            return false;
        }

        auto& callerBinding = callerBindings[static_cast<std::size_t>(it - slots.begin())];

        if (callerBinding != s_Unbound)
        {
            error = "miptex slot " + std::to_string(slot) + " is bound twice";
            return false;
        }

        callerBinding = i;
    }

    for (std::size_t i = 0; i < slots.size(); ++i)
    {
        GoldSrcRender::TextureBinding binding;
        binding.slot = slots[i];

        if (callerBindings[i] != s_Unbound)
            binding.texture = asset.pTextures[callerBindings[i]].texture;

        source.bindings.push_back(binding);
        source.bindingSlots.push_back(slots[i]);
    }

    return true;
}

static void ReadEntities(BSPConversionSource& source, CConversionDiagnostics& diagnostics)
{
    const auto modelCount = static_cast<std::uint32_t>(source.world.submodels.size());

    source.entityInfos.clear();

    for (const auto& entity : source.entities)
    {
        std::vector<std::string> invalidValues;
        source.entityInfos.push_back(InterpretBSPEntity(entity, modelCount, invalidValues));

        const auto& info = source.entityInfos.back();

        bool       bLatin1{};
        const auto label = "entity " + std::to_string(entity.index) + " (" + MakeJSONString(info.classname, bLatin1) + ")";

        for (const auto& key : invalidValues)
            diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::InvalidEntityValue, label + ": key \"" + key + "\" is not a vector of numbers; missing components are 0");

        if (info.modelKind == BSPEntityModelKind::Invalid)
            diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::InvalidModelReference, label + ": model \"" + MakeJSONString(info.model, bLatin1) + "\" names no model of the file (" + std::to_string(modelCount) + " models); the entity is kept as a point entity");
    }
}

//The entity mapped to model 0: the first worldspawn, or none.
static std::uint32_t FindWorldspawn(const BSPConversionSource& source, CConversionDiagnostics& diagnostics)
{
    auto worldspawn = static_cast<std::uint32_t>(source.entityInfos.size());

    for (std::uint32_t i = 0; i < source.entityInfos.size(); ++i)
    {
        if (!source.entityInfos[i].bWorldspawn)
            continue;

        if (worldspawn == source.entityInfos.size())
            worldspawn = i;
        else
            diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::DuplicateWorldspawn, "entity " + std::to_string(i) + " is another worldspawn; only entity " + std::to_string(worldspawn) + " owns model 0, this one is kept as a point entity");
    }

    if (worldspawn == source.entityInfos.size())
        diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::MissingWorldspawn, "the entity lump has no worldspawn; model 0 is still converted, without entity data");

    return worldspawn;
}

//Unit normals for glTF: BSP plane normals are unit vectors up to rounding; a zero normal, which a valid file does not
//have, is replaced by +z and counted.
static std::uint32_t NormalizePrimitiveNormals(BSPPrimitive& primitive)
{
    std::uint32_t replaced = 0;

    for (auto& normal : primitive.normals)
    {
        const auto length = std::sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);

        if (!(length > s_MinNormalLength))
        {
            normal = {0, 0, 1};
            ++replaced;
            continue;
        }

        normal = {normal.x / length, normal.y / length, normal.z / length};
    }

    return replaced;
}

//Double precision avoids float cancellation on the nearly collinear edges of compiled BSP polygons.
void AlignPrimitiveWinding(BSPPrimitive& primitive)
{
    constexpr std::size_t s_TriangleVertices = 3;

    for (std::size_t i = 0; i < primitive.indices.size(); i += s_TriangleVertices)
    {
        const auto& a      = primitive.positions[primitive.indices[i]];
        const auto& b      = primitive.positions[primitive.indices[i + 1]];
        const auto& c      = primitive.positions[primitive.indices[i + 2]];
        const auto& normal = primitive.normals[primitive.indices[i]];

        const double ab[] = {static_cast<double>(b.x) - a.x, static_cast<double>(b.y) - a.y, static_cast<double>(b.z) - a.z};
        const double ac[] = {static_cast<double>(c.x) - a.x, static_cast<double>(c.y) - a.y, static_cast<double>(c.z) - a.z};
        const auto   dot  = (ab[1] * ac[2] - ab[2] * ac[1]) * normal.x +
            (ab[2] * ac[0] - ab[0] * ac[2]) * normal.y +
            (ab[0] * ac[1] - ab[1] * ac[0]) * normal.z;

        if (dot < 0)
            std::swap(primitive.indices[i + 1], primitive.indices[i + 2]);
    }
}

//TANGENT holds the unit tangent, then its handedness (glTF 2.0, "Meshes").
constexpr std::size_t s_TangentComponents = 4;
//Triangles whose texture coordinates span less area than this, such as those of a water volume's shell, all at zero,
//give no tangent.
constexpr double s_MinTexcoordArea = 1e-12;
//Tangent sums shorter than this, once the normal is taken out, give no tangent either.
constexpr double s_MinTangentLength = 1e-6;

//A unit direction perpendicular to a unit normal: the normal crossed with the axis it is least aligned with.
static Vector3d MakePerpendicular(const Vector3d& normal)
{
    const double ax = std::fabs(normal.x);
    const double ay = std::fabs(normal.y);
    const double az = std::fabs(normal.z);

    Vector3d axis{0, 0, 1};

    if (ax <= ay && ax <= az)
        axis = {1, 0, 0};
    else if (ay <= az)
        axis = {0, 1, 0};

    const auto perpendicular = Cross(normal, axis);

    return perpendicular * (1 / Length(perpendicular));
}

//The tangents of a primitive whose material reads a normal map, which glTF asks the mesh to provide: at each vertex,
//the direction of increasing U of its triangles (a face is planar, so its triangles agree) made orthogonal to the
//vertex's unit normal, with the handedness that turns normal x tangent towards increasing V. A vertex whose triangles'
//texture coordinates span nothing takes MakePerpendicular of its normal.
static std::vector<std::array<float, s_TangentComponents>> MakePrimitiveTangents(const BSPPrimitive& primitive)
{
    constexpr float s_RightHanded = 1.0f;
    constexpr float s_LeftHanded  = -1.0f;

    const auto            vertexCount = primitive.positions.size();
    std::vector<Vector3d> uSums(vertexCount);
    std::vector<Vector3d> vSums(vertexCount);

    for (std::size_t i = 0; i + BSPTriangleCorners <= primitive.indices.size(); i += BSPTriangleCorners)
    {
        const auto a = primitive.indices[i];
        const auto b = primitive.indices[i + 1];
        const auto c = primitive.indices[i + 2];

        const auto   edgeB = ToVector3d(primitive.positions[b]) - ToVector3d(primitive.positions[a]);
        const auto   edgeC = ToVector3d(primitive.positions[c]) - ToVector3d(primitive.positions[a]);
        const double duB   = static_cast<double>(primitive.texcoords[b].x) - primitive.texcoords[a].x;
        const double dvB   = static_cast<double>(primitive.texcoords[b].y) - primitive.texcoords[a].y;
        const double duC   = static_cast<double>(primitive.texcoords[c].x) - primitive.texcoords[a].x;
        const double dvC   = static_cast<double>(primitive.texcoords[c].y) - primitive.texcoords[a].y;
        const double area  = duB * dvC - duC * dvB;

        if (!(std::fabs(area) > s_MinTexcoordArea))
            continue;

        const auto uDirection = (edgeB * dvC - edgeC * dvB) * (1 / area);
        const auto vDirection = (edgeC * duB - edgeB * duC) * (1 / area);

        for (const auto corner : {a, b, c})
        {
            uSums[corner] = uSums[corner] + uDirection;
            vSums[corner] = vSums[corner] + vDirection;
        }
    }

    std::vector<std::array<float, s_TangentComponents>> tangents;
    tangents.reserve(vertexCount);

    for (std::size_t i = 0; i < vertexCount; ++i)
    {
        const auto   normal   = ToVector3d(primitive.normals[i]);
        const auto   inPlane  = uSums[i] - normal * Dot(normal, uSums[i]);
        const double length   = Length(inPlane);
        const bool   bSpanned = length > s_MinTangentLength;
        const auto   tangent  = bSpanned ? inPlane * (1 / length) : MakePerpendicular(normal);

        const float handedness = Dot(Cross(normal, tangent), vSums[i]) < 0 ? s_LeftHanded : s_RightHanded;

        tangents.push_back({static_cast<float>(tangent.x), static_cast<float>(tangent.y), static_cast<float>(tangent.z), handedness});
    }

    return tangents;
}

static void SetPlaceholderColor(tinygltf::Material& material, const double (&color)[s_ColorComponents])
{
    material.pbrMetallicRoughness.baseColorFactor.assign(std::begin(color), std::end(color));
}

//What the name of a glass volume's material adds to that of thin glass.
constexpr char s_GlassVolumeSuffix[] = "_volume";

//What the name of a mirror's material adds to its texture's.
constexpr char s_MirrorSuffix[] = "_mirror";

//A mirror (BSPSurfaceMaterial::Mirror): a smooth metal, of the color of its texture.
constexpr double s_MirrorMetallic  = 1;
constexpr double s_MirrorRoughness = 0;

static std::string MakeMaterialName(const BSPConversionSource& source, const BSPMaterialKey& key)
{
    auto name = GetMiptexName(source, key.miptex);

    if (key.kind != BSPGeometryKind::Surface)
        name += std::string("_") + GetGeometryKindName(key.kind);
    else if (!key.bLightmapped)
        name += "_unlit";

    if (key.bWaterSide)
        name += "_side";

    if (key.glassAmount)
        name += GlassMaterialSuffix;

    if (key.glassThickness > 0)
        name += s_GlassVolumeSuffix;

    if (key.surfaceMaterial == BSPSurfaceMaterial::Mirror)
        name += s_MirrorSuffix;

    return name;
}

std::array<double, 3> GetMiptexEmission(const BSPConversionSource& source, std::uint32_t slot, const CBSPTextureConverter& textures)
{
    const auto&           miptexes = source.reader.GetMiptexes();
    const bool            bMiptex  = slot < miptexes.size() && miptexes[slot].bPresent;
    const auto*           pLight   = bMiptex ? FindTextureLight(source.textureLights, miptexes[slot].rawName) : nullptr;
    std::array<double, 3> emission{};

    if (pLight)
        emission = MakeTextureLightEmission(*pLight, textures.GetMiptexLinearAverage(slot), GetTextureLightScale(source.pRequest->options));

    return emission;
}

//Makes the material of a texture light emit emission (GetMiptexEmission) through its base color texture; black leaves it
//as it is. HDR emission on a PBR surface lets path tracers light nearby geometry; never mark emitters as unlit. The
//factor's largest channel is 1, and the strength holds the rest.
static void AddTextureLight(tinygltf::Material& material, const std::array<double, 3>& emission)
{
    const double strength = *std::max_element(emission.begin(), emission.end());

    if (strength > 0)
    {
        material.emissiveTexture.index    = material.pbrMetallicRoughness.baseColorTexture.index;
        material.emissiveTexture.texCoord = 0;
        material.emissiveFactor.clear();

        for (const auto channel : emission)
            material.emissiveFactor.push_back(channel / strength);

        SetEmissiveStrength(material, strength);
    }
}

//A material name no earlier material has: name, or name with the first free suffix _2, _3 and so on. A shadow proxy
//names the world material its masked casters take their texture from (docs/ShadowProxy.md).
static std::string MakeUniqueMaterialName(const std::string& name, std::set<std::string>& usedNames)
{
    auto unique = name;

    for (std::uint32_t suffix = s_FirstMaterialNameSuffix; usedNames.count(unique); ++suffix)
        unique = name + "_" + std::to_string(suffix);

    usedNames.insert(unique);

    return unique;
}

//The liquid type of water (GetLiquidType), which the water* options cover.
constexpr char s_WaterLiquid[] = "water";
constexpr char s_SlimeLiquid[] = "slime";
constexpr char s_LavaLiquid[]  = "lava";

bool IsWaterLiquid(const char* szLiquid)
{
    return std::strcmp(szLiquid, s_WaterLiquid) == 0;
}

static bool IsSlimeLiquid(const char* szLiquid)
{
    return std::strcmp(szLiquid, s_SlimeLiquid) == 0;
}

bool IsLavaLiquid(const char* szLiquid)
{
    return std::strcmp(szLiquid, s_LavaLiquid) == 0;
}

//The emission of lava through its texture. It follows the baseline exposure rather than the light multipliers, so that
//lava looks the same on maps of every light unit; a zero emissiveScale turns it off with the texture lights.
static std::array<double, RGBChannels> MakeLavaEmission(const BSPConversionOptions& options)
{
    const double strength = options.emissiveScale > 0 ? s_LavaEmission * std::exp2(-static_cast<double>(options.baselineExposureEV)) : 0;

    return {strength, strength, strength};
}

//Moves the faces of lava off their planes, each along its normal. The compile tools mirror most liquid faces, and a path
//tracer that hits one of two coincident faces at random sees the back of the mirrored one, which emits nothing: apart,
//the face towards the viewer comes first from either side.
static void OffsetLavaFaces(const BSPConversionSource& source, const CBSPMaterialRegistry& registry, const std::vector<BSPWaterVolumeMedium>& media, std::vector<BSPModelGeometry>& models)
{
    for (auto& model : models)
    {
        for (auto& primitive : model.primitives[static_cast<std::size_t>(BSPGeometryKind::Water)])
        {
            if (!IsLavaLiquid(GetMaterialLiquidType(source, registry.GetKeys()[primitive.material], media)))
                continue;

            for (std::size_t vertex = 0; vertex < primitive.positions.size(); ++vertex)
            {
                auto&       position = primitive.positions[vertex];
                const auto& normal   = primitive.normals[vertex];

                position.x += normal.x * s_LavaFaceOffset;
                position.y += normal.y * s_LavaFaceOffset;
                position.z += normal.z * s_LavaFaceOffset;
            }
        }
    }
}

//Transmission, IOR and roughness of the boundary of water or slime. The water* options cover water only; slime takes
//the defaults above. A zero waterTransmissionFactor keeps both opaque.
static void GetLiquidDielectric(const BSPConversionOptions& options, const char* szLiquid, float& transmission, float& ior, float& roughness)
{
    if (IsWaterLiquid(szLiquid))
    {
        transmission = options.waterTransmissionFactor;
        ior          = options.waterIOR;
        roughness    = options.waterRoughness;
        return;
    }

    transmission = s_SlimeTransmission;
    ior          = s_SlimeIOR;
    roughness    = s_LiquidRoughness;

    if (options.waterTransmissionFactor <= 0)
        transmission = 0;
}

const char* GetMaterialLiquidType(const BSPConversionSource& source, const BSPMaterialKey& key, const std::vector<BSPWaterVolumeMedium>& media)
{
    if (key.waterVolume != BSPNoWaterVolume)
        return media[key.waterVolume].szLiquid;

    //The name of a surface material's texture follows no convention of liquids.
    if (key.surfaceMaterial == BSPSurfaceMaterial::Water)
        return s_WaterLiquid;

    if (key.contentsLiquid == BSPContentsLiquid::Lava)
        return s_LavaLiquid;

    if (key.contentsLiquid == BSPContentsLiquid::Slime)
        return s_SlimeLiquid;

    const auto& miptexes = source.reader.GetMiptexes();
    const bool  bMiptex  = key.miptex < miptexes.size() && miptexes[key.miptex].bPresent;

    return bMiptex ? GetLiquidType(miptexes[key.miptex].name) : s_WaterLiquid;
}

const char* GetWaterVolumeLiquidType(const BSPConversionSource& source, const BSPMaterialKey& thinKey, std::int32_t contents)
{
    const bool bSlime = IsSlimeLiquid(GetMaterialLiquidType(source, thinKey, {}));
    return bSlime ? s_SlimeLiquid : GetLiquidContentsType(contents);
}

//Adds to volume, a KHR_materials_volume, the color light keeps over distance GoldSrc units, in the scene's units.
static void SetVolumeAttenuation(tinygltf::Value::Object& volume, const std::array<double, RGBChannels>& color, double distance, double scaleFactor)
{
    tinygltf::Value::Array components;

    for (const auto component : color)
        components.push_back(tinygltf::Value(component));

    volume["attenuationColor"]    = tinygltf::Value(std::move(components));
    volume["attenuationDistance"] = tinygltf::Value(distance * scaleFactor);
}

//The attenuation color of slime whose texture averages average, in linear color.
static std::array<double, RGBChannels> MakeSlimeAttenuationColor(const std::array<double, RGBChannels>& average)
{
    auto color = average;

    for (auto& component : color)
        component = std::clamp(component, s_MinSlimeAttenuation, 1.0);

    return color;
}

//KHR_materials_volume of a water volume's material: its medium's thickness in the mesh's units (GoldSrc units, which
//the root node scales), and its attenuation: the options' for water, and for slime that of its texture, whose linear
//average is *pAverage, null for a missing one. Slime without texture absorbs nothing.
static tinygltf::Value MakeVolumeExtension(const BSPConversionOptions& options, const char* szLiquid, const BSPWaterVolumeMedium& medium, const std::array<double, RGBChannels>* pAverage)
{
    tinygltf::Value::Object volume;
    volume["thicknessFactor"] = tinygltf::Value(medium.thickness);

    if (IsWaterLiquid(szLiquid))
    {
        std::array<double, RGBChannels> color{};
        std::copy(std::begin(options.waterAttenuationColor), std::end(options.waterAttenuationColor), color.begin());

        SetVolumeAttenuation(volume, color, options.waterAttenuationDistance, options.scaleFactor);
    }
    else if (IsSlimeLiquid(szLiquid) && pAverage)
    {
        SetVolumeAttenuation(volume, MakeSlimeAttenuationColor(*pAverage), s_SlimeAttenuationDistance, options.scaleFactor);
    }

    return tinygltf::Value(std::move(volume));
}

//KHR_materials_volume of a glass volume's material: its thickness in the mesh's units. Glass absorbs nothing along the
//way, which the extension's defaults say; its base color tints the light.
static tinygltf::Value MakeGlassVolumeExtension(float thickness)
{
    tinygltf::Value::Object volume;
    volume["thicknessFactor"] = tinygltf::Value(static_cast<double>(thickness));

    return tinygltf::Value(std::move(volume));
}

//extras.goldsrc.waterRipple of a transmissive liquid's material: the scroll velocities of the layers of its normal map.
static nlohmann::json MakeWaterRippleExtras()
{
    auto velocities = nlohmann::json::array();

    for (const auto& velocity : s_WaterRippleScrollVelocities)
        velocities.push_back({velocity[0], velocity[1]});

    nlohmann::json ripple;
    ripple["scrollVelocities"] = std::move(velocities);

    return ripple;
}

static void AddMaterials(const BSPConversionSource& source, const CBSPMaterialRegistry& registry, const std::vector<BSPWaterVolumeMedium>& media, CBSPTextureConverter& textures, CGLTFDocumentBuilder& document)
{
    const auto& options = source.pRequest->options;
    auto&       model   = document.GetModel();
    bool        bSkyMaterial{};
    bool        bEmissiveMaterial{};
    bool        bDiffuseMaterial{};
    bool        bDielectric{};
    bool        bVolume{};

    std::set<std::string> usedNames;

    for (const auto& key : registry.GetKeys())
    {
        tinygltf::Material material;
        material.name                                 = MakeUniqueMaterialName(MakeMaterialName(source, key), usedNames);
        material.pbrMetallicRoughness.metallicFactor  = 0;
        material.pbrMetallicRoughness.roughnessFactor = 1;

        const auto slot = key.binding == MissingBinding ? NoMiptexIndex : source.bindingSlots[key.binding];

        //Water and slime are thin dielectric boundaries, and a water volume's material closes its medium. The water*
        //options cover water only, and a zero transmission factor keeps both opaque (the roughness below still
        //applies). Lava is opaque and glows, as diffuse as the surfaces around it.
        float       transmission{};
        float       ior{};
        float       roughness{};
        const char* szLiquid{};
        bool        bLava{};

        if (key.kind == BSPGeometryKind::Water)
        {
            szLiquid = GetMaterialLiquidType(source, key, media);
            bLava    = IsLavaLiquid(szLiquid);

            if (!bLava)
                GetLiquidDielectric(options, szLiquid, transmission, ior, roughness);
        }

        //Glass faces are glass of their own (FindBSPGlassModels), thin or a volume (AddBSPGlassVolumes).
        if (key.glassAmount)
        {
            transmission = GlassTransmission;
            ior          = GlassIOR;
            roughness    = GlassRoughness;
        }

        //Transmission is tinted by the base color, and GoldSrc liquid textures are dark (linear 0.02 to 0.1): a
        //transmissive liquid keeps the default white base color, and the material extras name its texture
        //(liquidTexture), which stays in the asset. Slime, which mostly reflects light diffusely, shows its texture as
        //its base color all the same. A missing texture still shows the placeholder. Glass takes the
        //tint of its texture at its entities' amount (MakeGlassTint), which a volume takes for both its faces together
        //(MakeGlassTransmittance), and its extras name the texture (glassTexture).
        const auto texture        = key.kind == BSPGeometryKind::Sky || slot == NoMiptexIndex ? -1 : textures.GetMiptexTexture(slot);
        const bool bClearLiquid   = key.kind == BSPGeometryKind::Water && transmission > 0 && !IsSlimeLiquid(szLiquid);
        const bool bLiquidTexture = bClearLiquid && texture >= 0;
        //A transmissive liquid ripples: the built-in water normal map, whose layers a renderer scrolls over time. The
        //shell of a water volume shares the material, with zero texture coordinates (see MakePrimitiveTangents).
        const bool bWaterRipples = key.kind == BSPGeometryKind::Water && transmission > 0 && options.bExportWaterRipples;
        const bool bGlassTexture = key.glassAmount && texture >= 0;

        if (key.kind == BSPGeometryKind::Sky)
        {
            //The sky remains a placeholder until the caller replaces it with an environment.
            SetPlaceholderColor(material, s_SkyPlaceholderColor);
            material.extensions[s_UnlitExtension] = tinygltf::Value(tinygltf::Value::Object());
            bSkyMaterial                          = true;
        }
        else if (key.glassAmount)
        {
            const auto* pAverage = textures.GetMiptexLinearAverage(slot);
            const auto  tint     = key.glassThickness > 0 ? MakeGlassTransmittance(pAverage, key.glassAmount) : MakeGlassTint(pAverage, key.glassAmount);
            material.pbrMetallicRoughness.baseColorFactor.assign(tint.begin(), tint.end());
            material.pbrMetallicRoughness.baseColorFactor.push_back(OpaqueBaseColorAlpha);
        }
        else if (texture < 0)
        {
            SetPlaceholderColor(material, s_MissingPlaceholderColor);
        }
        else if (!bLiquidTexture)
        {
            material.pbrMetallicRoughness.baseColorTexture.index    = texture;
            material.pbrMetallicRoughness.baseColorTexture.texCoord = 0;

            if (textures.HasAlpha(slot))
            {
                material.alphaMode   = "MASK";
                material.alphaCutoff = s_AlphaCutoff;
            }

            if (key.kind == BSPGeometryKind::Surface)
                AddTextureLight(material, GetMiptexEmission(source, slot, textures));
            else if (bLava)
                AddTextureLight(material, MakeLavaEmission(options));

            bEmissiveMaterial |= material.extensions.count(EmissiveStrengthExtension) != 0;
        }

        const bool bDielectricBoundary = (key.kind == BSPGeometryKind::Water && !bLava) || key.glassAmount;

        if (bDielectricBoundary)
        {
            material.pbrMetallicRoughness.roughnessFactor = roughness;

            if (transmission > 0)
            {
                tinygltf::Value::Object transmissionExt;
                transmissionExt["transmissionFactor"]      = tinygltf::Value(static_cast<double>(transmission));
                material.extensions[TransmissionExtension] = tinygltf::Value(std::move(transmissionExt));

                tinygltf::Value::Object iorExt;
                iorExt["ior"]                     = tinygltf::Value(static_cast<double>(ior));
                material.extensions[IorExtension] = tinygltf::Value(std::move(iorExt));

                bDielectric = true;
            }

            if (key.waterVolume != BSPNoWaterVolume)
            {
                material.extensions[VolumeExtension] = MakeVolumeExtension(options, szLiquid, media[key.waterVolume], textures.GetMiptexLinearAverage(slot));
                bVolume                              = true;
            }
            else if (key.glassThickness > 0)
            {
                material.extensions[VolumeExtension] = MakeGlassVolumeExtension(key.glassThickness);
                bVolume                              = true;
            }
        }

        const bool bMirror = key.surfaceMaterial == BSPSurfaceMaterial::Mirror;

        if (bMirror)
        {
            material.pbrMetallicRoughness.metallicFactor  = s_MirrorMetallic;
            material.pbrMetallicRoughness.roughnessFactor = s_MirrorRoughness;
        }

        //Water, slime, glass and mirrors shine; every other surface but the unlit sky reflects light as GoldSrc's do,
        //diffusely alone.
        const bool bDiffuse = !bDielectricBoundary && !bMirror && key.kind != BSPGeometryKind::Sky;

        if (bDiffuse)
        {
            DisableSpecularReflection(material);
            bDiffuseMaterial = true;
        }

        if (bWaterRipples)
        {
            material.normalTexture.index    = textures.GetWaterNormalTexture();
            material.normalTexture.texCoord = 0;
            material.normalTexture.scale    = options.waterRippleStrength;
        }

        //GoldSrc draws water from both sides (EmitWaterPolys reverses the pieces seen from behind). A water volume's
        //material is single-sided, as KHR_materials_volume asks: its faces face out of the medium, and a renderer hits
        //them from inside as its boundary all the same (RTXPT never culls a volume's back faces).
        material.doubleSided = key.kind == BSPGeometryKind::Water && key.waterVolume == BSPNoWaterVolume;

        nlohmann::json extras;
        extras["goldsrc"] = MakeMaterialExtras(source, key, textures);

        if (bLiquidTexture)
            extras["goldsrc"]["liquidTexture"] = texture;

        if (bGlassTexture)
            extras["goldsrc"]["glassTexture"] = texture;

        if (bWaterRipples)
            extras["goldsrc"]["waterRipple"] = MakeWaterRippleExtras();

        if (key.kind == BSPGeometryKind::Water)
            extras["goldsrc"]["liquidType"] = szLiquid;

        if (key.waterVolume != BSPNoWaterVolume)
            extras["goldsrc"]["waterVolume"] = key.waterVolume;

        material.extras = ToGLTFValue(extras);

        model.materials.push_back(std::move(material));
    }

    if (bSkyMaterial)
        model.extensionsUsed.push_back(s_UnlitExtension);

    if (bEmissiveMaterial)
        model.extensionsUsed.push_back(EmissiveStrengthExtension);

    if (bDiffuseMaterial)
        model.extensionsUsed.push_back(SpecularExtension);

    if (bDielectric)
    {
        model.extensionsUsed.push_back(TransmissionExtension);
        model.extensionsUsed.push_back(IorExtension);
    }

    if (bVolume)
        model.extensionsUsed.push_back(VolumeExtension);
}

//Lightmap atlases of the exported lightstyle layers: every layer a surface uses, or only layer 0 without
//BSPConversionOptions::bPreserveLightstyles.
static nlohmann::json AddLightmaps(const BSPConversionSource& source, const BSPLightmapAtlasLayout& atlas, CGLTFDocumentBuilder& document, ConversionStatistics& statistics)
{
    const auto& options = source.pRequest->options;
    const auto& world   = source.world;

    nlohmann::json lightmaps;
    lightmaps["fullbright"] = world.bFullbright;

    if (!options.bPreserveLightmaps || world.bFullbright || !atlas.pageCount)
    {
        lightmaps["present"] = false;
        return lightmaps;
    }

    const auto sampler = document.AddSampler(TINYGLTF_TEXTURE_FILTER_LINEAR, TINYGLTF_TEXTURE_FILTER_LINEAR, TINYGLTF_TEXTURE_WRAP_CLAMP_TO_EDGE, TINYGLTF_TEXTURE_WRAP_CLAMP_TO_EDGE);

    nlohmann::json layers = nlohmann::json::array();

    for (std::uint32_t layer = 0; layer < GoldSrcRender::BSPLightmapStyles; ++layer)
    {
        const bool bUsed = (world.usedStyleLayers >> layer) & 1;

        if (!bUsed || (layer && !options.bPreserveLightstyles))
            continue;

        std::vector<std::uint8_t> texels;
        BuildLightmapAtlas(world, layer, atlas, texels);

        constexpr std::uint32_t s_RGBChannels = 3;

        std::vector<std::uint8_t> png;

        if (!EncodePNG(texels.data(), atlas.width, atlas.height, s_RGBChannels, png))
            throw std::runtime_error("PNG encoding of lightmap layer " + std::to_string(layer) + " failed");

        const auto name    = "lightmap_layer" + std::to_string(layer);
        const auto image   = document.AddPNGImage(name, std::move(png));
        const auto texture = document.AddTexture(image, sampler, name);

        layers.push_back({{"layer", layer}, {"texture", texture}});
        ++statistics.lightmapCount;
    }

    statistics.lightmapPageCount = atlas.pageCount;

    lightmaps["present"]      = true;
    lightmaps["texCoord"]     = 1;
    lightmaps["encoding"]     = "rgb8";
    lightmaps["pageSize"]     = GoldSrcRender::BSPLightmapPageSize;
    lightmaps["pageCount"]    = atlas.pageCount;
    lightmaps["atlasColumns"] = atlas.columns;
    lightmaps["atlasRows"]    = atlas.rows;
    lightmaps["atlasSize"]    = nlohmann::json::array({atlas.width, atlas.height});
    lightmaps["layers"]       = std::move(layers);
    lightmaps["luxelSize"]    = BSPLuxelSize;

    return lightmaps;
}

static void AddMeshes(const BSPConversionSource& source, std::vector<BSPModelGeometry>& models, CGLTFDocumentBuilder& document, CConversionDiagnostics& diagnostics, ConversionStatistics& statistics)
{
    auto& gltf = document.GetModel();

    for (auto& geometry : models)
    {
        std::uint32_t replacedNormals = 0;

        for (std::uint32_t kindIndex = 0; kindIndex < BSPGeometryKindCount; ++kindIndex)
        {
            const auto kind       = static_cast<BSPGeometryKind>(kindIndex);
            auto&      primitives = geometry.primitives[kindIndex];

            if (primitives.empty())
                continue;

            tinygltf::Mesh mesh;
            mesh.name = "Model_" + std::to_string(geometry.model) + "_" + GetGeometryKindNodeName(kind);

            for (auto& primitive : primitives)
            {
                replacedNormals += NormalizePrimitiveNormals(primitive);
                AlignPrimitiveWinding(primitive);

                const auto vertexCount = static_cast<std::uint32_t>(primitive.positions.size());

                tinygltf::Primitive gltfPrimitive;
                gltfPrimitive.mode                     = TINYGLTF_MODE_TRIANGLES;
                gltfPrimitive.material                 = static_cast<int>(primitive.material);
                gltfPrimitive.attributes["POSITION"]   = document.AddVec3Accessor(primitive.positions, true);
                gltfPrimitive.attributes["NORMAL"]     = document.AddVec3Accessor(primitive.normals, false);
                gltfPrimitive.attributes["TEXCOORD_0"] = document.AddVec2Accessor(primitive.texcoords);

                if (!primitive.lightmapTexcoords.empty())
                    gltfPrimitive.attributes["TEXCOORD_1"] = document.AddVec2Accessor(primitive.lightmapTexcoords);

                //A normal map needs a tangent space, which the faces' texture axes give (water ripples).
                if (gltf.materials[primitive.material].normalTexture.index >= 0)
                {
                    const auto tangents                 = MakePrimitiveTangents(primitive);
                    gltfPrimitive.attributes["TANGENT"] = document.AddAccessor(tangents.data(), tangents.size(), sizeof(tangents[0]), TINYGLTF_COMPONENT_TYPE_FLOAT, TINYGLTF_TYPE_VEC4, TINYGLTF_TARGET_ARRAY_BUFFER);
                }

                gltfPrimitive.indices = document.AddIndexAccessor(primitive.indices, vertexCount);

                nlohmann::json extras;
                extras["goldsrc"]    = MakePrimitiveExtras(source, geometry.model, kind, primitive);
                gltfPrimitive.extras = ToGLTFValue(extras);

                mesh.primitives.push_back(std::move(gltfPrimitive));

                //Emitter extraction needs the corrected geometry after scene transforms have been built.
                const auto& material  = gltf.materials[primitive.material];
                const bool  bEmissive = material.emissiveTexture.index >= 0 || !GetEmissiveFrames(material, geometry.model == 0).empty();
                if (!source.pRequest->options.bExportAreaLights || kind != BSPGeometryKind::Surface || !bEmissive)
                    primitive = {};
            }

            geometry.meshes[kindIndex] = static_cast<int>(gltf.meshes.size());
            gltf.meshes.push_back(std::move(mesh));
            ++statistics.meshCount;
        }

        if (replacedNormals)
            diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::ZeroLengthNormal, "model " + std::to_string(geometry.model) + ": " + std::to_string(replacedNormals) + " vertices had a zero normal, replaced by +z");
    }
}

static int AddNode(tinygltf::Model& gltf, tinygltf::Node&& node)
{
    gltf.nodes.push_back(std::move(node));

    return static_cast<int>(gltf.nodes.size()) - 1;
}

//Child nodes of a model's meshes under parent; the meshes are shared by every node that shows the model.
static void AddModelMeshNodes(tinygltf::Model& gltf, const BSPModelGeometry& geometry, const char* szPrefix, int parent)
{
    for (std::uint32_t kind = 0; kind < BSPGeometryKindCount; ++kind)
    {
        if (geometry.meshes[kind] < 0)
            continue;

        tinygltf::Node node;
        node.name = std::string(szPrefix) + GetGeometryKindNodeName(static_cast<BSPGeometryKind>(kind));
        node.mesh = geometry.meshes[kind];

        const auto index = AddNode(gltf, std::move(node));
        gltf.nodes[parent].children.push_back(index);
    }
}

static std::string MakeEntityNodeName(const BSPConversionSource& source, std::uint32_t entity)
{
    char szIndex[s_NodeNameIndexDigits + 1 + sizeof(std::uint32_t) * CHAR_BIT]{};
    std::snprintf(szIndex, sizeof(szIndex), "%0*u", s_NodeNameIndexDigits, entity);

    bool bLatin1{};

    return "ent_" + std::string(szIndex) + "_" + MakeJSONString(source.entityInfos[entity].classname, bLatin1);
}

GoldSrcRender::Vector3 GetEntityDrawnAngles(const BSPEntityInfo& info)
{
    switch (info.angleUsage)
    {
        case BSPEntityAngleUsage::Rotation:
            return info.angles;
        case BSPEntityAngleUsage::YawCleared:
            return {info.angles.x, 0, info.angles.z};
        case BSPEntityAngleUsage::MoveDirection:
        case BSPEntityAngleUsage::Cleared:
            break;
    }

    return {};
}

bool IsEntityDrawnRotated(const BSPEntityInfo& info)
{
    return !IsNegligibleRotation(MakeGoldSrcAnglesRotation(GetEntityDrawnAngles(info)));
}

//Entity transform: the origin, and the rotation of the angles when the entity is drawn rotated by them.
static void SetEntityTransform(const BSPEntityInfo& info, tinygltf::Node& node)
{
    if (info.origin.x || info.origin.y || info.origin.z)
        node.translation = {info.origin.x, info.origin.y, info.origin.z};

    if (!IsEntityDrawnRotated(info))
        return;

    const auto rotation = MakeGoldSrcAnglesRotation(GetEntityDrawnAngles(info));
    node.rotation       = {rotation.x, rotation.y, rotation.z, rotation.w};
}

struct BSPSceneNodes
{
    std::uint32_t brushEntityNodes{};
    std::uint32_t pointEntityNodes{};

    //Entities showing each model.
    std::vector<std::vector<std::uint32_t>> modelEntities;

    //Original entity nodes only, -1 for omitted entities; generated light children have no entity identity.
    std::vector<int> entityNodes;
};

/*
====================
AddSceneNodes

BSP_Root turns GoldSrc coordinates into glTF's. Under it, BSP_World is the worldspawn entity and shows model 0;
Brush_Entities holds a node per entity whose model is an inline submodel, placed by its origin and angles, with child
nodes sharing the submodel's meshes; Point_Entities holds a node per other entity. Every entity of the lump has
exactly one node (unless the options leave out its kind), whose extras carry its identity and key values. The extras of
a brush entity whose model shadows no light (see BSPPointLightHolders) say so, and those of one that holds point lights
name them.
====================
*/
static BSPSceneNodes AddSceneNodes(const BSPConversionSource& source, const std::vector<BSPModelGeometry>& models, std::uint32_t worldspawn, const std::vector<std::uint32_t>& renderFlags, const BSPPointLightHolders& lightHolders, CGLTFDocumentBuilder& document, CConversionDiagnostics& diagnostics)
{
    auto&       gltf    = document.GetModel();
    const auto& options = source.pRequest->options;

    BSPSceneNodes nodes;
    nodes.modelEntities.resize(models.size());
    nodes.entityNodes.resize(source.entities.size(), -1);

    tinygltf::Node root;
    root.name = "BSP_Root";

    const auto rotation = MakeGoldSrcToGLTFRotation();
    root.rotation       = {rotation.x, rotation.y, rotation.z, rotation.w};

    if (options.scaleFactor != 1.0f)
        root.scale = {options.scaleFactor, options.scaleFactor, options.scaleFactor};

    const auto rootIndex = AddNode(gltf, std::move(root));

    tinygltf::Node worldNode;
    worldNode.name = "BSP_World";

    nlohmann::json worldExtras;

    if (worldspawn < source.entities.size())
    {
        worldExtras["goldsrc"] = MakeEntityExtras(source, worldspawn, diagnostics);
        nodes.modelEntities[0].push_back(worldspawn);
    }
    else
        worldExtras["goldsrc"] = {{"schemaVersion", ExtrasSchemaVersion}, {"entityIndex", -1}, {"bspModelIndex", 0}};

    worldNode.extras = ToGLTFValue(worldExtras);

    const auto worldIndex = AddNode(gltf, std::move(worldNode));
    gltf.nodes[rootIndex].children.push_back(worldIndex);

    if (worldspawn < source.entities.size())
        nodes.entityNodes[worldspawn] = worldIndex;

    if (!models.empty())
        AddModelMeshNodes(gltf, models[0], "World_", worldIndex);

    tinygltf::Node brushGroup;
    brushGroup.name       = "Brush_Entities";
    const auto brushIndex = AddNode(gltf, std::move(brushGroup));
    gltf.nodes[rootIndex].children.push_back(brushIndex);

    tinygltf::Node pointGroup;
    pointGroup.name       = "Point_Entities";
    const auto pointIndex = AddNode(gltf, std::move(pointGroup));
    gltf.nodes[rootIndex].children.push_back(pointIndex);

    for (std::uint32_t entity = 0; entity < source.entities.size(); ++entity)
    {
        if (entity == worldspawn)
            continue;

        const auto& info   = source.entityInfos[entity];
        const bool  bBrush = info.modelKind == BSPEntityModelKind::Inline;

        if ((bBrush && !options.bPreserveBrushEntities) || (!bBrush && !options.bPreservePointEntities))
            continue;

        tinygltf::Node node;
        node.name = MakeEntityNodeName(source, entity);
        SetEntityTransform(info, node);

        nlohmann::json extras;
        extras["goldsrc"]                = MakeEntityExtras(source, entity, diagnostics);
        extras["goldsrc"]["renderFlags"] = renderFlags[entity];

        if (bBrush && lightHolders.lightHoldingModels[info.modelIndex])
            extras["goldsrc"]["occludesLights"] = false;

        if (!lightHolders.entityLights[entity].empty())
            extras["goldsrc"]["enclosedLights"] = lightHolders.entityLights[entity];

        node.extras = ToGLTFValue(extras);

        const auto index          = AddNode(gltf, std::move(node));
        nodes.entityNodes[entity] = index;

        if (bBrush)
        {
            gltf.nodes[brushIndex].children.push_back(index);
            nodes.modelEntities[info.modelIndex].push_back(entity);

            const auto prefix = "Model_" + std::to_string(info.modelIndex) + "_";
            AddModelMeshNodes(gltf, models[info.modelIndex], prefix.c_str(), index);

            ++nodes.brushEntityNodes;
        }
        else
        {
            gltf.nodes[pointIndex].children.push_back(index);
            ++nodes.pointEntityNodes;
        }
    }

    tinygltf::Scene scene;
    scene.name  = "BSP";
    scene.nodes = {rootIndex};

    gltf.scenes.push_back(std::move(scene));
    gltf.defaultScene = 0;

    return nodes;
}

//Read the "_light" key of a light entity: exactly one, three or four whitespace-separated finite nonnegative numbers,
//the default brightness when missing. GoldSrc light RGB is linear;
//keep its unscaled peak separate from color so HDR channels can be represented by glTF's bounded color multiplier.
static bool ParseLightValue(const BSPEntity& entity, tinygltf::Light& light)
{
    light.color        = {1, 1, 1};
    light.intensity    = s_DefaultLightBrightness;
    const auto* pValue = entity.FindValue("_light");

    if (!pValue)
        return true;

    std::array<double, s_LightMaxComponents> values{};
    std::size_t                              count{};
    const char*                              pText = pValue->c_str();

    for (;;)
    {
        while (std::isspace(static_cast<unsigned char>(*pText)))
            ++pText;

        if (!*pText)
            break;

        if (count == values.size())
            return false;

        char*      pEnd{};
        const auto value = std::strtod(pText, &pEnd);

        if (pEnd == pText || !std::isfinite(value) || value < 0 || (*pEnd && !std::isspace(static_cast<unsigned char>(*pEnd))))
            return false;

        values[count++] = value;
        pText           = pEnd;
    }

    if (count == 1)
    {
        light.intensity = values[0];
        return true;
    }

    if (count != s_LightColorComponents && count != s_LightMaxComponents)
        return false;

    const auto peak = *std::max_element(values.begin(), values.begin() + s_LightColorComponents);

    if (peak > 0)
    {
        for (std::size_t channel = 0; channel < s_LightColorComponents; ++channel)
            light.color[channel] = values[channel] / peak;
    }

    light.intensity = peak;

    if (count == s_LightMaxComponents)
        light.intensity *= values[s_LightColorComponents] / s_LightRGBNormalization;

    if (light.intensity == 0)
        light.color.assign(s_LightColorComponents, 1);

    return true;
}

//Whether the entity is a light entity AddLocalLights exports as a point light: of class "light", without a brush model.
static bool IsPointLightEntity(const BSPEntityInfo& info)
{
    return info.classname == "light" && info.modelKind != BSPEntityModelKind::Inline;
}

//Whether the entity is a light entity AddLocalLights exports as a spot light: of class "light_spot", without a brush
//model.
static bool IsSpotLightEntity(const BSPEntityInfo& info)
{
    return info.classname == "light_spot" && info.modelKind != BSPEntityModelKind::Inline;
}

//Whether a light entity only instructs the light compiler and shines no light itself. VHLT-derived compilers write such
//an entity into the BSP under a light class: a light_surface, which sets the texture light of the faces showing the
//texture "_tex", and a light_shadow or light_bounce, which "convertfrom" names.
static bool IsLightCompilerInstruction(const BSPEntity& entity)
{
    const auto* pTexture = entity.FindValue("_tex");

    if (pTexture && !pTexture->empty())
        return true;

    const auto* pOriginalClass = entity.FindValue("convertfrom");

    return pOriginalClass && (*pOriginalClass == "light_shadow" || *pOriginalClass == "light_bounce");
}

//Whether the entity is a light entity AddLocalLights may export: a point or a spot light entity that shines itself.
static bool IsLocalLightEntity(const BSPEntity& entity, const BSPEntityInfo& info)
{
    return (IsPointLightEntity(info) || IsSpotLightEntity(info)) && !IsLightCompilerInstruction(entity);
}

//Whether the options export point and spot lights: they keep point entities, and their point light multiplier is not 0.
static bool ArePointLightsExported(const BSPConversionOptions& options)
{
    return options.bPreservePointEntities && options.pointLightIntensityScale != 0;
}

//The entities of the point and spot lights AddLocalLights exports, in lump order: none when the options export no
//point lights (ArePointLightsExported), else every local light entity whose "_light" key ParseLightValue reads.
static std::vector<std::uint32_t> FindExportedLocalLights(const BSPConversionSource& source)
{
    std::vector<std::uint32_t> lights;

    if (ArePointLightsExported(source.pRequest->options))
    {
        for (std::uint32_t entity = 0; entity < source.entities.size(); ++entity)
        {
            tinygltf::Light light;

            if (IsLocalLightEntity(source.entities[entity], source.entityInfos[entity]) && ParseLightValue(source.entities[entity], light))
                lights.push_back(entity);
        }
    }

    return lights;
}

//The direction qrad aims a light in GoldSrc coordinates. A negative pitch points down.
static std::array<double, 3> GetLightDirection(const GoldSrcRender::Vector3& lightAngles)
{
    const double pitch = lightAngles.x * s_DegreesToRadians;
    const double yaw   = lightAngles.y * s_DegreesToRadians;

    return {std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw), std::sin(pitch)};
}

//Rotation of the light child of an entity node: the aim rotation turns +x into the direction above, so it is applied
//after the rotation that turns glTF's light axis -z into +x; the entity node's rotation is cancelled first. The product
//is normalized: a light straight down (pitch -90) cancels the axis rotation, which rounding would leave with w over 1.
static Quaternion MakeLightAimRotation(const tinygltf::Node& entityNode, const GoldSrcRender::Vector3& lightAngles)
{
    Quaternion entityRotation;

    if (entityNode.rotation.size() == s_QuaternionComponents)
        entityRotation = {entityNode.rotation[0], entityNode.rotation[1], entityNode.rotation[2], entityNode.rotation[3]};

    const auto lightAxisToForward = MakeAxisRotation(s_LightAxisToForwardRotationY, 0, 1, 0);
    const auto aim                = MakeGoldSrcAnglesRotation({-lightAngles.x, lightAngles.y, 0});

    return NormalizeRotation(MultiplyQuaternions(InvertRotation(entityRotation), MultiplyQuaternions(aim, lightAxisToForward)));
}

//The first entity in lump order whose "targetname" matches the light's "target" in qrad.
static std::optional<std::size_t> FindFirstEntityNamed(const BSPConversionSource& source, const std::string& name)
{
    for (std::size_t other = 0; other < source.entities.size(); ++other)
    {
        const auto* pName = source.entities[other].FindValue("targetname");

        if (pName && *pName == name)
            return other;
    }

    return std::nullopt;
}

//The value of an angle key as the game reads it: 0 when missing, not a number or not finite (InterpretBSPEntity warns
//of a value that is not finite).
static float ReadEntityAngle(const BSPEntity& entity, const char* szKey)
{
    const auto* pValue = entity.FindValue(szKey);
    const auto  value  = pValue ? static_cast<float>(std::atof(pValue->c_str())) : 0.0f;

    return std::isfinite(value) ? value : 0.0f;
}

/*
    The light angles (see GetLightDirection) qrad uses when no target aims the light, whatever the order of
    its keys, unlike the game's light angles: the yaw of "angle", or of "angles" when "angle" is 0 or missing, and the
    pitch of "pitch", or of "angles" when "pitch" is 0 or missing. "angle" -1 and -2 aim it straight up and down; qrad
    still applies a nonzero pitch then, which keeps only the sign of its sine, turning the light up or down by it.
*/
static GoldSrcRender::Vector3 GetLightAnglesFromKeys(const BSPEntity& entity)
{
    GoldSrcRender::Vector3 angles;

    if (const auto* pAngles = entity.FindValue("angles"))
        ParseBSPEntityVector(*pAngles, angles);

    const auto angle        = ReadEntityAngle(entity, "angle");
    const auto keyPitch     = ReadEntityAngle(entity, "pitch");
    const auto pitchDegrees = keyPitch != 0 ? keyPitch : angles.x;
    const bool bUp          = angle == s_QRADAngleUp;
    const bool bDown        = angle == s_QRADAngleDown;

    if (bUp || bDown)
    {
        const auto pitchSine = std::sin(pitchDegrees * s_DegreesToRadians);
        const bool bPitched  = pitchSine != 0;
        const bool bPointsUp = bPitched ? pitchSine > 0 : bUp;

        return {bPointsUp ? s_LightPitchUp : s_LightPitchDown, 0, 0};
    }

    const auto yawDegrees = angle != 0 ? angle : angles.y;

    return {pitchDegrees, yawDegrees, 0};
}

//The light angles that aim a light from its origin toward target, which must be away from it.
static GoldSrcRender::Vector3 GetLightAnglesToward(const GoldSrcRender::Vector3& origin, const GoldSrcRender::Vector3& target)
{
    const double dx       = static_cast<double>(target.x) - origin.x;
    const double dy       = static_cast<double>(target.y) - origin.y;
    const double dz       = static_cast<double>(target.z) - origin.z;
    const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);

    return {static_cast<float>(std::asin(dz / distance) * s_RadiansToDegrees), static_cast<float>(std::atan2(dy, dx) * s_RadiansToDegrees), 0};
}

/*
    qrad aims light_spot and light_environment at the first entity named by "target", using the map's origin
    when that entity has none. A missing or coincident target is warned and the angle keys aim the light.
*/
static GoldSrcRender::Vector3 GetQRADLightAngles(const BSPConversionSource& source, std::size_t entity, CConversionDiagnostics& diagnostics)
{
    const auto* pTarget = source.entities[entity].FindValue("target");

    if (!pTarget || pTarget->empty())
        return GetLightAnglesFromKeys(source.entities[entity]);

    const auto& origin = source.entityInfos[entity].origin;
    const auto  target = FindFirstEntityNamed(source, *pTarget);
    const auto  label  = "entity " + std::to_string(entity) + ": key \"target\" ";

    if (!target)
    {
        diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::InvalidEntityValue, label + "names no entity; the light is aimed by its angles");
        return GetLightAnglesFromKeys(source.entities[entity]);
    }

    const auto& targetOrigin = source.entityInfos[*target].origin;
    const bool  bAtLight     = targetOrigin.x == origin.x && targetOrigin.y == origin.y && targetOrigin.z == origin.z;

    if (!bAtLight)
        return GetLightAnglesToward(origin, targetOrigin);

    diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::InvalidEntityValue, label + "names an entity at the light's origin; the light is aimed by its angles");

    return GetLightAnglesFromKeys(source.entities[entity]);
}

//The half angles of a spot light's cone, in radians, as glTF writes them.
struct SpotLightCone
{
    double innerRadians{};
    double outerRadians{};
};

//The degrees of a cone key of a light_spot, 0 when missing as qrad reads it. A value that is not one finite
//nonnegative number is warned and read as missing.
static double ReadSpotConeKey(const BSPEntity& entity, std::size_t entityIndex, const char* szKey, CConversionDiagnostics& diagnostics)
{
    const auto* pValue = entity.FindValue(szKey);

    if (!pValue)
        return 0;

    const char* pText = pValue->c_str();
    char*       pEnd{};
    const auto  value   = std::strtod(pText, &pEnd);
    const bool  bNumber = pEnd != pText;

    while (std::isspace(static_cast<unsigned char>(*pEnd)))
        ++pEnd;

    const bool bValid = bNumber && !*pEnd && std::isfinite(value) && value >= 0;

    if (!bValid)
        diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::InvalidEntityValue, "entity " + std::to_string(entityIndex) + ": key \"" + szKey + "\" must be a finite nonnegative number of degrees; it is read as missing");

    return bValid ? value : 0;
}

/*
    The cone of a light_spot as qrad lights the lightmaps with it: full brightness within "_cone" degrees of its axis
    (s_DefaultSpotConeDegrees when missing or 0), fading to dark at "_cone2" degrees, linearly in the cosine of the
    angle; without a fade when "_cone2" is missing, 0 or not wider. glTF fades between innerConeAngle and
    outerConeAngle, which must be in order and at most a right angle: a cone without a fade has an inner angle just
    below its outer one, and a wider cone is narrowed to a right angle with a warning. The order holds for the radians
    written, also read as floats: the outer angle is at least the smallest positive float, and the inner one below the
    float nearest the outer one.
*/
static SpotLightCone ReadSpotLightCone(const BSPEntity& entity, std::size_t entityIndex, CConversionDiagnostics& diagnostics)
{
    const auto cone  = ReadSpotConeKey(entity, entityIndex, "_cone", diagnostics);
    const auto cone2 = ReadSpotConeKey(entity, entityIndex, "_cone2", diagnostics);

    const auto innerDegrees = cone != 0 ? cone : s_DefaultSpotConeDegrees;
    auto       outerDegrees = std::max(cone2, innerDegrees);

    if (outerDegrees > s_MaxSpotConeDegrees)
    {
        diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::InvalidEntityValue, "entity " + std::to_string(entityIndex) + ": the spot light's cone is wider than the right angle glTF allows and is narrowed to it");
        outerDegrees = s_MaxSpotConeDegrees;
    }

    SpotLightCone result;
    result.outerRadians        = std::max(outerDegrees * s_DegreesToRadians, static_cast<double>(std::numeric_limits<float>::denorm_min()));
    const auto maxInnerRadians = std::nextafter(static_cast<float>(result.outerRadians), 0.0f);
    result.innerRadians        = std::min(innerDegrees * s_DegreesToRadians, static_cast<double>(maxInnerRadians));

    return result;
}

/*
====================
AddLocalLights

Only preserved point entities of class "light" and "light_spot" gain a child with a point or a spot light, but not
those that only instruct the light compiler (see IsLightCompilerInstruction). The original node and metadata stay
intact. The child's extras name the entity's lightstyle, which a renderer scales the light by as GoldSrc scales the
lightmap layer of the style (switched and animated lights), and its targetname. The
intensity is calibrated against the sun as qrad weighs the two (see s_QRADPointLightPeakDivisor), times the request's
multiplier; a spot light is calibrated as a point light, which matches qrad's spot light on its axis (qrad also
dims it by the cosine of the angle off its axis, which glTF's spot cone does not). Compensate intensity for the root scale
explicitly: KHR_lights_punctual does not scale light intensity with node transforms. A point light's child has the
identity transform; a spot light's child is turned to shine along the entity's aim (see GetQRADLightAngles), with the
cone of ReadSpotLightCone. All validation finishes before any output is sent to the caller; a malformed entity is
warned and kept, while overflowing final intensity fails.
====================
*/
static bool AddLocalLights(const BSPConversionSource& source, const BSPSceneNodes& nodes, CGLTFDocumentBuilder& document, CConversionDiagnostics& diagnostics, std::string& error)
{
    const auto& options = source.pRequest->options;

    //FindExportedLocalLights finds the same lights.
    if (!ArePointLightsExported(options))
        return true;

    auto&        gltf           = document.GetModel();
    const double scale          = options.scaleFactor;
    const double intensityScale = s_PointLightLuxPerLightmapUnit * options.pointLightIntensityScale * scale * scale;

    for (std::size_t entity = 0; entity < source.entities.size(); ++entity)
    {
        const auto  index = nodes.entityNodes[entity];
        const auto& info  = source.entityInfos[entity];

        if (index < 0 || !IsLocalLightEntity(source.entities[entity], info))
            continue;

        const bool      bSpot = IsSpotLightEntity(info);
        tinygltf::Light light;

        if (!ParseLightValue(source.entities[entity], light))
        {
            diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::InvalidEntityValue, "entity " + std::to_string(entity) + ": key \"_light\" must contain 1, 3 or 4 finite nonnegative numbers; " + (bSpot ? "spot" : "point") + " light skipped");
            continue;
        }

        //light.intensity is the peak channel P (see ParseLightValue), which qrad turns into P * P^2 / 10 lightmap units at
        //a distance of one unit.
        const double peak = light.intensity;
        light.intensity   = peak * peak * peak / s_QRADPointLightPeakDivisor * intensityScale;

        if (!std::isfinite(light.intensity) || light.intensity > std::numeric_limits<float>::max())
        {
            error = "entity " + std::to_string(entity) + ": the scaled " + std::string(bSpot ? "spot" : "point") + " light intensity is too large for a float";
            return false;
        }

        tinygltf::Node child;

        if (bSpot)
        {
            const auto cone           = ReadSpotLightCone(source.entities[entity], entity, diagnostics);
            const auto rotation       = MakeLightAimRotation(gltf.nodes[index], GetQRADLightAngles(source, entity, diagnostics));
            light.name                = gltf.nodes[index].name + "_SpotLight";
            light.type                = "spot";
            light.spot.innerConeAngle = cone.innerRadians;
            light.spot.outerConeAngle = cone.outerRadians;

            if (!IsNegligibleRotation(rotation))
                child.rotation = {rotation.x, rotation.y, rotation.z, rotation.w};
        }
        else
        {
            light.name = gltf.nodes[index].name + "_PointLight";
            light.type = "point";
        }

        nlohmann::json extras;
        extras["goldsrc"] = MakeLightExtras(source, static_cast<std::uint32_t>(entity), diagnostics);
        child.name        = light.name;
        child.light       = static_cast<int>(gltf.lights.size());
        child.extras      = ToGLTFValue(extras);
        gltf.lights.push_back(std::move(light));
        const auto childIndex = AddNode(gltf, std::move(child));
        gltf.nodes[index].children.push_back(childIndex);
    }

    return true;
}

/*
====================
AddEnvironmentLight

The first preserved light_environment entity, in lump order, gains a child with a directional light: the sun
HLRAD bakes into the surfaces that see the sky. Maps often repeat the entity with the same values, so later entities
add no light; a warning names those whose direction, color or brightness differ. The color and brightness come from
"_light" as for point lights, and the intensity is illuminance, which the root scale does not change. A malformed
entity is warned and kept, and the next one is tried; an overflowing final intensity fails before any output is sent.
The child's extras name the entity's lightstyle and targetname, as those of point lights do.
====================
*/
static bool AddEnvironmentLight(const BSPConversionSource& source, const BSPSceneNodes& nodes, CGLTFDocumentBuilder& document, CConversionDiagnostics& diagnostics, std::string& error)
{
    const auto& options = source.pRequest->options;

    if (options.environmentLightIntensityScale == 0)
        return true;

    auto& gltf = document.GetModel();

    //The values of the converted entity, before scaling.
    std::size_t           convertedEntity = source.entities.size();
    std::vector<double>   convertedColor;
    double                convertedBrightness{};
    std::array<double, 3> convertedDirection{};

    for (std::size_t entity = 0; entity < source.entities.size(); ++entity)
    {
        const auto  index = nodes.entityNodes[entity];
        const auto& info  = source.entityInfos[entity];

        if (index < 0 || info.classname != "light_environment" || info.modelKind == BSPEntityModelKind::Inline)
            continue;

        tinygltf::Light light;

        if (!ParseLightValue(source.entities[entity], light))
        {
            diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::InvalidEntityValue, "entity " + std::to_string(entity) + ": key \"_light\" must contain 1, 3 or 4 finite nonnegative numbers; directional light skipped");
            continue;
        }

        const auto lightAngles = GetQRADLightAngles(source, entity, diagnostics);
        const auto direction   = GetLightDirection(lightAngles);

        if (convertedEntity < source.entities.size())
        {
            bool bSameDirection = true;

            for (std::size_t axis = 0; axis < direction.size(); ++axis)
                bSameDirection = bSameDirection && std::fabs(direction[axis] - convertedDirection[axis]) <= s_EnvironmentLightDirectionTolerance;

            const bool bSameLight = light.color == convertedColor && light.intensity == convertedBrightness;

            if (!bSameDirection || !bSameLight)
                diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::DuplicateEnvironmentLight, "entity " + std::to_string(entity) + ": light_environment with another direction, color or brightness; only entity " + std::to_string(convertedEntity) + " is converted");

            continue;
        }

        convertedEntity     = entity;
        convertedColor      = light.color;
        convertedBrightness = light.intensity;
        convertedDirection  = direction;

        light.intensity *= options.environmentLightIntensityScale;

        if (!std::isfinite(light.intensity) || light.intensity > std::numeric_limits<float>::max())
        {
            error = "entity " + std::to_string(entity) + ": the scaled environment light intensity is too large for a float";
            return false;
        }

        const auto rotation = MakeLightAimRotation(gltf.nodes[index], lightAngles);

        light.name             = gltf.nodes[index].name + "_DirectionalLight";
        light.type             = "directional";
        auto goldsrc           = MakeLightExtras(source, static_cast<std::uint32_t>(entity), diagnostics);
        goldsrc["angularSize"] = options.environmentLightAngularSizeDegrees;
        nlohmann::json extras;
        extras["goldsrc"] = std::move(goldsrc);
        tinygltf::Node child;
        child.name   = light.name;
        child.extras = ToGLTFValue(extras);

        if (!IsNegligibleRotation(rotation))
            child.rotation = {rotation.x, rotation.y, rotation.z, rotation.w};

        child.light = static_cast<int>(gltf.lights.size());
        gltf.lights.push_back(std::move(light));
        const auto childIndex = AddNode(gltf, std::move(child));
        gltf.nodes[index].children.push_back(childIndex);
    }

    return true;
}

static nlohmann::json MakeVectorJSON(const Vector3& vector)
{
    return nlohmann::json::array({vector.x, vector.y, vector.z});
}

static nlohmann::json MakeVectorJSON(const Vector3d& vector)
{
    return nlohmann::json::array({vector.x, vector.y, vector.z});
}

//The cells of a water volume: each its leaf and its planes, as [x, y, z, dist] of a unit normal facing out of it.
static nlohmann::json MakeWaterVolumeCells(const std::vector<BSPWaterVolumeCell>& cells)
{
    nlohmann::json table = nlohmann::json::array();

    for (const auto& cell : cells)
    {
        nlohmann::json planes = nlohmann::json::array();

        for (const auto& plane : cell.planes)
            planes.push_back(nlohmann::json::array({plane.normal.x, plane.normal.y, plane.normal.z, plane.dist}));

        table.push_back({{"leaf", cell.leaf}, {"planes", std::move(planes)}});
    }

    return table;
}

//The water volumes of a model (BSPModelWaterVolume), in its coordinates.
static nlohmann::json MakeWaterVolumeTable(const std::vector<BSPModelWaterVolume>& volumes)
{
    nlohmann::json table = nlohmann::json::array();

    for (const auto& volume : volumes)
    {
        nlohmann::json entry;
        entry["id"]               = volume.id;
        entry["contents"]         = volume.contents;
        entry["liquidType"]       = volume.szLiquid;
        entry["material"]         = volume.material;
        entry["surfacePrimitive"] = volume.surfacePrimitive;
        entry["shellPrimitive"]   = volume.shellPrimitive;
        entry["mins"]             = MakeVectorJSON(volume.bounds.mins);
        entry["maxs"]             = MakeVectorJSON(volume.bounds.maxs);
        entry["omittedFaces"]     = volume.omittedFaces;
        entry["cells"]            = MakeWaterVolumeCells(volume.cells);

        table.push_back(std::move(entry));
    }

    return table;
}

//extras.goldsrc sourceFormat of a layout, which also tells the layouts apart in the cache key: the same bytes convert
//differently in each, as their extents and water bounds differ.
static const char* GetSourceFormat(GoldSrcRender::BSPLayout layout)
{
    switch (layout)
    {
        case GoldSrcRender::BSPLayout::BlueShift:
            return "BSP30_BlueShift";
        case GoldSrcRender::BSPLayout::SvEngine:
            return "BSP30_SvEngine";
        case GoldSrcRender::BSPLayout::GoldSrc:
            break;
    }

    return "BSP30";
}

//The cache key part of the auto exposure options: each member the options write, as its float bits.
static std::string MakeAutoExposureKey(const BSPAutoExposureOptions& autoExposure)
{
    std::string key;

    if (autoExposure.bKey)
        key += "key" + MakeFloatBitsKey(autoExposure.key);

    if (autoExposure.bLimits)
        key += "min" + MakeFloatBitsKey(autoExposure.minEV) + "max" + MakeFloatBitsKey(autoExposure.maxEV);

    if (autoExposure.bBrightenTime)
        key += "brighten" + MakeFloatBitsKey(autoExposure.brightenTimeSeconds);

    if (autoExposure.bDarkenTime)
        key += "darken" + MakeFloatBitsKey(autoExposure.darkenTimeSeconds);

    return key;
}

static std::string MakeOptionsKey(const BSPConversionOptions& options)
{
    const bool flags[] = {options.bPreserveSkyGeometry, options.bPreserveBrushEntities, options.bPreservePointEntities, options.bPreserveLightmaps, options.bPreserveLightstyles,
                          options.bPreserveSurfaceMetadata, options.bPreserveEntityKeyValues, options.bEmbedTextures, options.bEmbedBSPVisibilityData, options.bEmbedBSPCollisionData,
                          options.bExportSkyEnvironmentMap, options.bExportSkyBoxGeometry};

    std::string key = options.format == OutputFormat::GLB ? "glb;" : "gltf;";

    for (const auto bFlag : flags)
        key.push_back(bFlag ? '1' : '0');

    return key +
        ";scale=" + MakeFloatBitsKey(options.scaleFactor) +
        ";emissive=" + MakeFloatBitsKey(options.emissiveScale) +
        ";pointLight=" + MakeFloatBitsKey(options.pointLightIntensityScale) +
        ";environmentLight=" + MakeFloatBitsKey(options.environmentLightIntensityScale) +
        ";environmentLightAngularSize=" + MakeFloatBitsKey(options.environmentLightAngularSizeDegrees) +
        ";sky=" + MakeFloatBitsKey(options.skyRadianceScale) +
        ";baselineExposure=" + MakeFloatBitsKey(options.baselineExposureEV) +
        ";autoExposure=" + MakeAutoExposureKey(options.autoExposure) +
        ";areaLights=" + (options.bExportAreaLights ? "1" : "0") +
        ";areaBudget=" + std::to_string(options.maxAreaLightsPerGroup) +
        ";shadowProxy=" + (options.bExportShadowProxy ? "1" : "0") +
        ";shadowThickness=" + MakeFloatBitsKey(options.shadowProxyThickness) +
        ";shadowChunk=" + MakeFloatBitsKey(options.shadowProxyChunkSize) +
        ";waterTransmission=" + MakeFloatBitsKey(options.waterTransmissionFactor) +
        ";waterIOR=" + MakeFloatBitsKey(options.waterIOR) +
        ";waterRoughness=" + MakeFloatBitsKey(options.waterRoughness) +
        ";waterVolumes=" + (options.bExportWaterVolumes ? "1" : "0") +
        ";waterAttenuationColor=" + MakeFloatBitsKey(options.waterAttenuationColor[0]) + "," + MakeFloatBitsKey(options.waterAttenuationColor[1]) + "," + MakeFloatBitsKey(options.waterAttenuationColor[2]) +
        ";waterAttenuationDistance=" + MakeFloatBitsKey(options.waterAttenuationDistance) +
        ";waterRipples=" + (options.bExportWaterRipples ? "1" : "0") +
        ";waterRippleStrength=" + MakeFloatBitsKey(options.waterRippleStrength) +
        ";glassVolumes=" + (options.bExportGlassVolumes ? "1" : "0");
}

//The cache key part of the glass the options export: the glass texture list's (MakeGlassTexturesKey), or NoGlassKey
//without.
static std::string MakeGlassKey(const BSPConversionSource& source)
{
    return GoldSrcAssetConverter::MakeGlassKey(source.pRequest->options.bExportGlass, source.glassTextures);
}

//Face counts of the statistics, and diagnostics for the faces that are not exported.
static void CountFaces(const std::vector<BSPModelGeometry>& models, ConversionStatistics& statistics, CConversionDiagnostics& diagnostics)
{
    for (const auto& geometry : models)
    {
        for (std::uint32_t kind = 0; kind < BSPGeometryKindCount; ++kind)
        {
            std::uint32_t faceCount = 0;

            for (const auto& primitive : geometry.primitives[kind])
                faceCount += static_cast<std::uint32_t>(primitive.faces.size());

            if (geometry.model == 0)
                statistics.worldFaceCount += faceCount;

            if (static_cast<BSPGeometryKind>(kind) == BSPGeometryKind::Sky)
                statistics.skyFaceCount += faceCount;
            else if (static_cast<BSPGeometryKind>(kind) == BSPGeometryKind::Water)
                statistics.waterFaceCount += faceCount;
        }

        statistics.degenerateFaceCount += static_cast<std::uint32_t>(geometry.degenerateFaces.size());

        const auto label = "model " + std::to_string(geometry.model) + ": ";

        if (!geometry.degenerateFaces.empty())
            diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::DegenerateFace, label + std::to_string(geometry.degenerateFaces.size()) + " faces have no area (fewer than 3 edges, or collinear corners); they are listed in the model's degenerateFaces");

        if (!geometry.unexportedFaces.empty())
            diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::UnexportedFace, label + std::to_string(geometry.unexportedFaces.size()) + " faces are neither drawn, water nor sky surfaces; they are listed in the model's unexportedFaces");

        if (!geometry.omittedSkyFaces.empty())
            diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::UnexportedFace, label + std::to_string(geometry.omittedSkyFaces.size()) + " sky faces are left out by the options; they are listed in the model's omittedSkyFaces");
    }
}

//The models table of the asset's extras: bounds, origin, face range, meshes, the entities showing each model and its
//faces that are not exported. Submodels no entity shows are reported; their meshes stay in the document.
static nlohmann::json MakeModelTable(const BSPConversionSource& source, const std::vector<BSPModelGeometry>& models, const BSPSceneNodes& nodes, ConversionStatistics& statistics, CConversionDiagnostics& diagnostics)
{
    nlohmann::json table = nlohmann::json::array();

    for (const auto& geometry : models)
    {
        const auto  data          = source.reader.ReadModel(geometry.model);
        const auto& modelEntities = nodes.modelEntities[geometry.model];

        nlohmann::json model;
        model["index"]     = geometry.model;
        model["mins"]      = MakeVectorJSON(data.mins);
        model["maxs"]      = MakeVectorJSON(data.maxs);
        model["origin"]    = MakeVectorJSON(data.origin);
        model["firstFace"] = data.firstFace;
        model["faceCount"] = data.faceCount;
        model["entities"]  = modelEntities;

        nlohmann::json meshes;

        for (std::uint32_t kind = 0; kind < BSPGeometryKindCount; ++kind)
            meshes[GetGeometryKindName(static_cast<BSPGeometryKind>(kind))] = geometry.meshes[kind];

        model["meshes"] = std::move(meshes);

        if (!geometry.degenerateFaces.empty())
            model["degenerateFaces"] = geometry.degenerateFaces;

        if (!geometry.unexportedFaces.empty())
            model["unexportedFaces"] = geometry.unexportedFaces;

        if (!geometry.omittedSkyFaces.empty())
            model["omittedSkyFaces"] = geometry.omittedSkyFaces;

        if (!geometry.omittedWaterFaces.empty())
            model["omittedWaterFaces"] = geometry.omittedWaterFaces;

        if (!geometry.waterVolumes.empty())
            model["waterVolumes"] = MakeWaterVolumeTable(geometry.waterVolumes);

        if (geometry.model && modelEntities.empty())
        {
            ++statistics.unreferencedSubmodelCount;
            diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::UnreferencedSubmodel, "model " + std::to_string(geometry.model) + " is shown by no entity; its meshes are kept outside the scene");
        }

        table.push_back(std::move(model));
    }

    return table;
}

static void ConvertBSPInternal(const BSPConversionRequestView& request, CConversionDiagnostics& diagnostics, BSPConversionSummary& result)
{
    std::string error;

    if (!ValidateOptions(request.options, error))
        return Fail(result, ConversionError::InvalidRequest, error);

    if (!request.asset.pFile || !request.asset.fileBytes)
        return Fail(result, ConversionError::InvalidRequest, "the request has no BSP file");

    if (!request.pOutputSink)
        return Fail(result, ConversionError::InvalidRequest, "the request has no output sink");

    if (!ValidRequestString(request.szResourceName) || !ValidRequestString(request.szSourcePath))
        return Fail(result, ConversionError::InvalidRequest, "the resource name or the source path is longer than " + std::to_string(MaxConversionStringLength) + " bytes");

    const auto resourceName = GetResourceName(request);

    if (!IsValidResourceDirectory(resourceName))
        return Fail(result, ConversionError::InvalidRequest, "the resource name \"" + resourceName + "\" cannot name the asset directory");

    static const char s_InvalidBSPMessage[] = "the BSP file failed validation (truncated file, lump out of range, invalid index or face)";

    BSPConversionSource source;
    source.pRequest = &request;

    if (!ValidRequestString(request.szGlassTextures, MaxGlassTextureListLength))
        return Fail(result, ConversionError::InvalidRequest, "the glass texture list is longer than " + std::to_string(MaxGlassTextureListLength) + " bytes");

    if (!ParseGlassTextureList(request.szGlassTextures ? request.szGlassTextures : GetBuiltInGlassTextures(), source.glassTextures, error))
        return Fail(result, ConversionError::InvalidRequest, error);

    if (!ParseTextureLightList(GetBuiltInTextureLights(), resourceName, source.textureLights, error))
        return Fail(result, ConversionError::InternalError, error);

    if (!TextureLightsFitFloat(source.textureLights, GetTextureLightScale(request.options)))
        return Fail(result, ConversionError::InvalidRequest, "the emissive scale times the point light intensity scale is too large for float texture light strengths");

    if (!ValidRequestString(request.szSurfaceMaterials, MaxSurfaceMaterialListLength))
        return Fail(result, ConversionError::InvalidRequest, "the surface material list is longer than " + std::to_string(MaxSurfaceMaterialListLength) + " bytes");

    if (request.szSurfaceMaterials && !ParseBSPSurfaceMaterials(request.szSurfaceMaterials, source.surfaceMaterials, error))
        return Fail(result, ConversionError::InvalidRequest, error);

    if (!DecodeWaterNormalMap(request, source.waterNormalMap, error))
        return Fail(result, ConversionError::InvalidRequest, error);

    std::vector<std::uint32_t> miptexSlots;

    if (!ScanBSPMiptexSlots(request.asset.pFile, request.asset.fileBytes, miptexSlots))
        return Fail(result, ConversionError::InvalidBSP, s_InvalidBSPMessage);

    if (!BindEveryMiptex(source, miptexSlots, error))
        return Fail(result, ConversionError::InvalidRequest, error);

    auto asset         = request.asset;
    asset.pTextures    = source.bindings.data();
    asset.textureCount = static_cast<std::uint32_t>(source.bindings.size());

    //The whole file is checked before anything is read from it, with the bindings the conversion uses: lump table,
    //record sizes, every index and offset, face extents, lightmap ranges, the world tree and every visibility row (see
    //GoldSrcRender::ValidateBSPFile).
    auto code = GoldSrcRender::ValidateBSPAsset(asset);

    if (!GoldSrcRender::Succeeded(code))
        return Fail(result, ConversionError::InvalidBSP, s_InvalidBSPMessage);

    source.reader.Open(request.asset.pFile, request.asset.fileBytes, request.asset.layout);

    code = GoldSrcRender::BuildBSPWorld(asset, source.world);

    if (code == GoldSrcRender::ErrorCode::LimitExceeded)
        return Fail(result, ConversionError::LimitExceeded, "the lightmaps need more than " + std::to_string(GoldSrcRender::BSPMaxLightmapPages) + " pages");

    if (!GoldSrcRender::Succeeded(code))
        return Fail(result, ConversionError::InvalidBSP, "the BSP world could not be built");

    if (!CheckBSPSurfaceMaterials(source, error))
        return Fail(result, ConversionError::InvalidRequest, error);

    if (!ParseBSPEntityLump(source.reader.ReadEntityText(), source.entities, error))
        return Fail(result, ConversionError::InvalidEntityLump, "entity lump: " + error);

    ReadEntities(source, diagnostics);

    const auto worldspawn = FindWorldspawn(source, diagnostics);
    const auto atlas      = MakeLightmapAtlasLayout(request.options.bPreserveLightmaps && !source.world.bFullbright ? source.world.lightmapPages : 0);

    //The light enclosures, the water volumes and the scene nodes place the entities' models alike.
    const auto renderFlags = MakeEntityRenderFlags(source, diagnostics);

    //The models that hold point lights take materials of their own as their geometry is built.
    const auto lightHolders = FindBSPPointLightHolders(source, FindExportedLocalLights(source), diagnostics);

    //The faces of translucent brush models that are on the glass texture list take glass materials.
    const auto glass = request.options.bExportGlass ? FindBSPGlassModels(source, diagnostics) : std::vector<BSPGlassModel>(source.world.submodels.size());

    const auto fileName = resourceName + (request.options.format == OutputFormat::GLB ? ".glb" : ".gltf");

    CGLTFDocumentBuilder document(request.options.bEmbedTextures, s_ExternalImageDirectory);
    CBSPTextureConverter textures(source, document, diagnostics);

    //The water faces whose contents make them lava or slime take the materials of these.
    const auto contentsLiquids = FindBSPContentsLiquids(source, textures);

    CBSPMaterialRegistry          materials;
    std::vector<BSPModelGeometry> models;
    BuildBSPModelGeometry(source, atlas, lightHolders, glass, contentsLiquids, materials, models);
    AddBSPGlassVolumes(source, glass, materials, models, diagnostics);
    SeparateMixedGlass(materials, models);

    auto& statistics = result.statistics;
    CountFaces(models, statistics, diagnostics);

    //The volume groups replace their thin water faces with their surfaces and shells.
    auto water = BuildBSPWaterVolumes(source, materials, models, diagnostics, statistics);
    AddBSPWaterVolumeGeometry(source, water, materials, models);

    //The thin water of the brush models is sorted by its planes, for GoldSrc's rules of a brush entity's water.
    SeparateBrushWaterPlanes(source, renderFlags, materials, models, diagnostics);
    OffsetLavaFaces(source, materials, water.media, models);

    AddMaterials(source, materials, water.media, textures, document);
    textures.RetainEmissiveImages(document.GetModel());

    const auto lightmaps = AddLightmaps(source, atlas, document, statistics);

    AddMeshes(source, models, document, diagnostics, statistics);

    const auto nodes = AddSceneNodes(source, models, worldspawn, renderFlags, lightHolders, document, diagnostics);

    if (!AddLocalLights(source, nodes, document, diagnostics, error))
        return Fail(result, ConversionError::InvalidRequest, error);

    if (!AddEnvironmentLight(source, nodes, document, diagnostics, error))
        return Fail(result, ConversionError::InvalidRequest, error);

    statistics.modelCount           = static_cast<std::uint32_t>(models.size());
    statistics.brushModelCount      = models.empty() ? 0 : statistics.modelCount - 1;
    statistics.entityCount          = static_cast<std::uint32_t>(source.entities.size());
    statistics.brushEntityNodeCount = nodes.brushEntityNodes;
    statistics.pointEntityNodeCount = nodes.pointEntityNodes;

    nlohmann::json texInfos = nlohmann::json::array();

    for (std::uint32_t i = 0; i < source.reader.GetRecordCount(GoldSrcRender::BSPTexInfoLump, BSPTexInfoBytes); ++i)
    {
        const auto texInfo = source.reader.ReadTexInfo(i);
        texInfos.push_back(nlohmann::json::array({texInfo.miptex, texInfo.flags}));
    }

    bool bLatin1{};

    nlohmann::json goldsrc;
    goldsrc["schemaVersion"]    = ExtrasSchemaVersion;
    goldsrc["converterVersion"] = ConverterVersion;
    goldsrc["assetType"]        = "BSP";
    goldsrc["sourceFormat"]     = GetSourceFormat(request.asset.layout);
    goldsrc["coordinateSystem"] = "GoldSrc_Z_UP";
    goldsrc["unitScale"]        = request.options.scaleFactor;
    goldsrc["resourceName"]     = resourceName;

    if (request.szSourcePath && *request.szSourcePath)
        goldsrc["sourcePath"] = MakeJSONString(request.szSourcePath, bLatin1);

    goldsrc["faceRecordFields"] = s_FaceRecordFields;
    goldsrc["worldspawnEntity"] = worldspawn < source.entities.size() ? nlohmann::json(worldspawn) : nlohmann::json(-1);
    goldsrc["entityCount"]      = source.entities.size();
    goldsrc["models"]           = MakeModelTable(source, models, nodes, statistics, diagnostics);
    goldsrc["texInfos"]         = std::move(texInfos);
    goldsrc["lightmaps"]        = lightmaps;

    //The sky box comes from the resolver's images; the sky faces are kept whatever they are.
    const auto environmentMapName = resourceName + s_SkyEnvironmentMapExtension;
    auto       sky                = AddSkyBox(source, worldspawn, environmentMapName, textures, document, statistics);

    if (!sky.extras.is_null())
        goldsrc["sky"] = std::move(sky.extras);

    statistics.materialCount = static_cast<std::uint32_t>(document.GetModel().materials.size());

    const auto spatial = AppendBSPSpatialData(source, document, statistics);

    if (!spatial.is_null())
        goldsrc["spatialData"] = spatial;

    statistics.textureCount        = textures.GetTextureCount() + statistics.lightmapCount;
    statistics.missingTextureCount = textures.GetMissingCount();

    CSHA256 sourceHash;
    sourceHash.Update(request.asset.pFile, request.asset.fileBytes);

    //The lightmaps derive from the BSP itself; the texture digest covers the resolved images and the water normal map
    //only.
    const auto sourceDigest  = sourceHash.FinishHex();
    const auto textureDigest = textures.FinishHash();
    const auto cacheKey      = "bsp:" + sourceDigest + ":" + textureDigest + ":converter" + std::to_string(ConverterVersion) + ":schema" + std::to_string(ExtrasSchemaVersion) + ":" + MakeOptionsKey(request.options) + ";textureLights=" + (source.textureLights.bMapEntries ? ToLowerASCII(resourceName) : std::string()) + ";glass=" + MakeGlassKey(source) + ";surfaces=" + MakeBSPSurfaceMaterialsKey(source.surfaceMaterials) + ":layout=" + GetSourceFormat(request.asset.layout);

    if (sourceDigest.size() >= SHA256HexCapacity || textureDigest.size() >= SHA256HexCapacity || cacheKey.size() >= CacheKeyCapacity)
        return Fail(result, ConversionError::InternalError, "the digests or the cache key do not fit the summary");

    CopyTruncatedString(result.szSourceHash, sourceDigest);
    CopyTruncatedString(result.szTextureHash, textureDigest);
    CopyTruncatedString(result.szCacheKey, cacheKey);

    goldsrc["sourceHash"]  = sourceDigest;
    goldsrc["textureHash"] = textureDigest;

    auto& gltf           = document.GetModel();
    gltf.asset.version   = "2.0";
    gltf.asset.generator = std::string(GeneratorName) + " " + std::to_string(ConverterVersion);

    nlohmann::json assetExtras;
    assetExtras["goldsrc"] = std::move(goldsrc);
    gltf.asset.extras      = ToGLTFValue(assetExtras);

    std::vector<std::uint8_t> file;

    nlohmann::json areaLights;
    const auto     areaError = BuildBSPAreaLights(source, models, textures, gltf, areaLights, error);
    if (areaError != ConversionError::None)
        return Fail(result, areaError, error);

    if (!document.Write(request.options.format, file, error))
        return Fail(result, ConversionError::InternalError, error);

    const auto modelDigest         = HashBytes(file.data(), file.size());
    areaLights["modelFile"]        = fileName;
    areaLights["modelSha256"]      = modelDigest;
    areaLights["cacheKey"]         = cacheKey;
    areaLights["converterVersion"] = ConverterVersion;
    const auto areaText            = areaLights.dump(2);

    //Everything goes into the asset directory, the render manifest beside it, last: it is only written once the files
    //it names have been accepted.
    const auto assetDirectory      = resourceName + "/";
    const auto assetPath           = assetDirectory + fileName;
    const auto lightProbeDirectory = assetDirectory + resourceName + s_LightProbeDirectoryExtension;
    const auto areaPath            = lightProbeDirectory + s_AreaLightFileName;
    const auto environmentMapPath  = sky.environmentMap.empty() ? std::string() : assetDirectory + environmentMapName;
    const auto shadowProxyPath     = assetDirectory + resourceName + ShadowProxyExtension;
    const auto shadowReportPath    = assetDirectory + resourceName + ShadowProxyReportExtension;
    const auto manifestPath        = resourceName + s_ManifestExtension;

    //The proxy is generated from the world model as it was written, as a later rebuild reads it.
    ShadowProxyBuild shadowProxy;
    nlohmann::json   shadowProxyEntry;

    if (request.options.bExportShadowProxy)
    {
        const ShadowProxyParameters parameters{request.options.shadowProxyThickness, request.options.shadowProxyChunkSize};

        //The BSP's hull checks the solids when the world model embeds no spatial data of its own.
        ShadowProxyHull bspHull;
        ReadShadowProxyHullFromBSP(source.reader, bspHull);

        tinygltf::Model world;
        const bool      bLoaded = LoadShadowProxyWorldModel(file, world, error);
        const bool      bBuilt  = bLoaded && BuildShadowProxy(world, parameters, &bspHull, shadowProxy, error);

        if (!bBuilt)
            return Fail(result, ConversionError::InternalError, "the shadow proxy could not be generated: " + error);

        shadowProxyEntry = MakeShadowProxyManifestEntry(shadowProxyPath, {modelDigest, {}}, shadowProxy, parameters);
    }

    const auto manifestText = MakeRenderManifest(request.options, assetPath, lightProbeDirectory, environmentMapPath, sourceDigest, shadowProxyEntry).dump(2);

    if (!request.pOutputSink->WriteFile(assetPath.c_str(), file.data(), file.size()))
        return Fail(result, ConversionError::OutputFailed, "the output sink rejected " + assetPath);

    for (const auto& external : document.GetExternalFiles())
    {
        const auto externalPath = assetDirectory + external.relativePath;

        if (!request.pOutputSink->WriteFile(externalPath.c_str(), external.bytes.data(), external.bytes.size()))
            return Fail(result, ConversionError::OutputFailed, "the output sink rejected " + externalPath);
    }

    if (!environmentMapPath.empty() && !request.pOutputSink->WriteFile(environmentMapPath.c_str(), sky.environmentMap.data(), sky.environmentMap.size()))
        return Fail(result, ConversionError::OutputFailed, "the output sink rejected " + environmentMapPath);

    if (!request.pOutputSink->WriteFile(areaPath.c_str(), reinterpret_cast<const std::uint8_t*>(areaText.data()), areaText.size()))
        return Fail(result, ConversionError::OutputFailed, "the output sink rejected " + areaPath);

    if (request.options.bExportShadowProxy)
    {
        const auto* pReport = reinterpret_cast<const std::uint8_t*>(shadowProxy.report.data());

        if (!request.pOutputSink->WriteFile(shadowProxyPath.c_str(), shadowProxy.proxy.data(), shadowProxy.proxy.size()))
            return Fail(result, ConversionError::OutputFailed, "the output sink rejected " + shadowProxyPath);

        if (!request.pOutputSink->WriteFile(shadowReportPath.c_str(), pReport, shadowProxy.report.size()))
            return Fail(result, ConversionError::OutputFailed, "the output sink rejected " + shadowReportPath);
    }

    if (!request.pOutputSink->WriteFile(manifestPath.c_str(), reinterpret_cast<const std::uint8_t*>(manifestText.data()), manifestText.size()))
        return Fail(result, ConversionError::OutputFailed, "the output sink rejected " + manifestPath);

    result.error = ConversionError::None;
}

BSPConversionSummary ConvertBSP(const BSPConversionRequestView& request) noexcept
{
    BSPConversionSummary   summary;
    CConversionDiagnostics diagnostics(request.pDiagnosticSink);

    summary.converterVersion    = ConverterVersion;
    summary.extrasSchemaVersion = ExtrasSchemaVersion;

    try
    {
        ConvertBSPInternal(request, diagnostics, summary);
    }
    catch (const std::bad_alloc&)
    {
        Fail(summary, ConversionError::OutOfMemory, "out of memory");
    }
    catch (const std::exception& exception)
    {
        Fail(summary, ConversionError::InternalError, exception.what());
    }
    catch (...)
    {
        Fail(summary, ConversionError::InternalError, "unknown exception");
    }

    summary.warningCount = diagnostics.GetCount();

    return summary;
}
} // namespace GoldSrcAssetConverter
