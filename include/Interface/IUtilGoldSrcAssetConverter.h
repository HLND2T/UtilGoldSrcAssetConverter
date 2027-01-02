#if !defined(IUTIL_GOLDSRC_ASSET_CONVERTER_H)
#    define IUTIL_GOLDSRC_ASSET_CONVERTER_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "GoldSrcRenderBSPTypes.h"
#    include "interface.h"

#    include <cstdint>

//Converts GoldSrc assets into glTF 2.0 scene assets on the CPU, without a render device or a running engine: BSP30 maps
//(BSPLayout::GoldSrc and BSPLayout::BlueShift) and studio models (MDL version 10). The converter lives in
//UtilGoldSrcAssetConverter.dll and is published only through EXPOSE_SINGLE_INTERFACE; callers resolve
//UTIL_GOLDSRC_ASSET_CONVERTER_INTERFACE_VERSION through CreateInterface. Every type reachable from the interface is
//ABI stable across modules and build configurations: nothing the converter allocates outlives a call, and the
//converted files, diagnostics and texture images go through interfaces the caller implements.
//The glTF layouts and the extras.goldsrc schemas are described in UtilGoldSrcAssetConverter/docs.
namespace GoldSrcAssetConverter
{
//The largest BSPConversionOptions::environmentLightAngularSizeDegrees: a sun disk that covers a hemisphere.
constexpr float MaxEnvironmentLightAngularSizeDegrees = 180.0f;

//The smallest BSPConversionOptions::shadowProxyChunkSize, in GoldSrc units.
constexpr float MinShadowProxyChunkSize = 1.0f;

//The range of BSPConversionOptions::baselineExposureEV, the render manifest's baselineExposureEV: half the auto
//exposure range of the renderers that read it, so that the auto exposure limits the baseline moves stay in that range.
constexpr float MinBaselineExposureEV = -16.0f;
constexpr float MaxBaselineExposureEV = 16.0f;

//The range of the auto exposure limits of the renderers that read the render manifest, which BSPAutoExposureOptions'
//limits must stay within once the baseline exposure moves them.
constexpr float MinAutoExposureEV = -32.0f;
constexpr float MaxAutoExposureEV = 32.0f;

//The render manifest's autoExposure entry (docs/BSPConversion.md, "Render manifest"): the auto exposure parameters of
//the map, which replace the player's while auto exposure is on. Each flag writes its member: key, finite and above 0;
//minEV and maxEV together, finite, the lower not above the upper, and within [MinAutoExposureEV, MaxAutoExposureEV]
//once BSPConversionOptions::baselineExposureEV moves them; brightenTimeSeconds and darkenTimeSeconds, finite and at
//least 0. No flag, the default, writes no entry.
struct BSPAutoExposureOptions
{
    bool  bKey{};
    float key{};

    bool  bLimits{};
    float minEV{};
    float maxEV{};

    bool  bBrightenTime{};
    float brightenTimeSeconds{};

    bool  bDarkenTime{};
    float darkenTimeSeconds{};
};

enum class OutputFormat : std::uint32_t
{
    //A .gltf JSON document whose binary buffer is embedded as a data URI.
    GLTF,
    //A binary .glb container: JSON chunk and BIN chunk.
    GLB
};

//What a conversion keeps. Everything a renderer needs is kept by default; the BSP spatial structures, which the
//engine keeps reading from the original BSP, are only embedded on request.
struct BSPConversionOptions
{
    OutputFormat format{OutputFormat::GLB};

    //Geometry and entities. Sky faces are converted to real triangles; brush entities and point entities each get a
    //node of their own.
    bool bPreserveSkyGeometry{true};
    bool bPreserveBrushEntities{true};
    bool bPreservePointEntities{true};

    //Rendering metadata: lightmap atlases (TEXCOORD_1), the lightstyle of every lightmap layer, face/surface mapping
    //tables and the ordered entity key values.
    bool bPreserveLightmaps{true};
    bool bPreserveLightstyles{true};
    bool bPreserveSurfaceMetadata{true};
    bool bPreserveEntityKeyValues{true};

    //Images are stored in the binary buffer; otherwise they are written as external PNG files under textures/ beside
    //the asset.
    bool bEmbedTextures{true};

    //Optional raw BSP spatial data, stored in the binary buffer and indexed by extras.goldsrc.spatialData.
    //Visibility: planes, nodes, leaves, marksurfaces and the compressed PVS. Collision: planes, clipnodes, nodes,
    //leaves and the hull roots of every model.
    bool bEmbedBSPVisibilityData{false};
    bool bEmbedBSPCollisionData{false};

    //Uniform scale applied by the root node, in glTF units per GoldSrc unit; finite and above 0.
    float scaleFactor{1.0f};

    //Multiplier of normalized RAD texture light intensity relative to pointLightIntensityScale, so that texture lights
    //follow the point lights' units: the emission is RAD color / 255 * RAD intensity / 255 * emissiveScale *
    //pointLightIntensityScale, with the hue of the texture made up for, a pointLightIntensityScale of 0 counting as 1
    //(docs/BSPConversion.md, "Texture lights"). Finite and nonnegative; 0 disables texture
    //emission. The resulting emissive strengths must fit in a float. This does not affect base colors or lightmap
    //metadata.
    float emissiveScale{8.0f};

    //Multiplier for constant point lights generated as children of preserved "light" entities, whose intensity in
    //candela is 0.02 * P^3 for the peak channel P of "_light": GoldSrc's light compiler weighs point lights by the cube
    //of their brightness over 10 against the sun, here at the default environmentLightIntensityScale. Finite and
    //nonnegative; 0 disables conversion and leaves the entity nodes intact. Intensity is also multiplied by
    //scaleFactor squared to preserve illumination when scaling the map. Final intensities must fit in a float.
    float pointLightIntensityScale{1.0f};

    //Multiplier for the constant directional light generated as a child of the first preserved "light_environment"
    //entity, in lux per unit of its "_light" brightness. Finite and nonnegative; 0 disables conversion and leaves the
    //entity nodes intact. Directional illuminance does not depend on scaleFactor. The final intensity must fit in a
    //float. The default 0.2 matches the ratio of shaded to sky brightness in the GoldSrc lightmaps of de_dust2 when
    //the sky lights the scene at the default skyRadianceScale.
    float environmentLightIntensityScale{0.2f};

    //Write <resource>/<resource>.sh9/area-lights.json, including an empty list when disabled to replace stale
    //descriptors.
    bool          bExportAreaLights{true};
    std::uint32_t maxAreaLightsPerGroup{16}; //Valid range: 1-64.

    //Export the sky box the engine draws for a map with sky faces, when the resolver provides an image of its faces.
    //bExportSkyEnvironmentMap writes the cube map <resource>/<resource>.sky.dds that the render manifest names as its
    //environment light, which renderers draw around the view and path tracers light the scene with.
    //bExportSkyBoxGeometry adds the Sky_Box node, a textured cube around the map for viewers that show the glTF as it
    //stands; renderers and bakers leave it out, so it is off by default. The map's own sky faces are
    //bPreserveSkyGeometry's.
    bool bExportSkyEnvironmentMap{true};
    bool bExportSkyBoxGeometry{false};

    //Radiance of a white sky texel in the manifest's environment light; finite and nonnegative. Path tracers light the
    //scene with it; it does not change the sky box's images. The default 2 matches the sky's brightness on screen in
    //GoldSrc, whose display gamma brightens it.
    float skyRadianceScale{2.0f};

    //Full angular diameter of the light_environment sun, in degrees; finite and in [0, 180]. Exported on the
    //directional light child as extras.goldsrc.angularSize. Zero requests the hard-shadow limit. Renderers that
    //understand this metadata distribute the same illuminance over the sun disk; node scale does not affect it.
    float environmentLightAngularSizeDegrees{2.0f};

    //Write the shadow proxy <resource>/<resource>.shadow.glb, geometry that only casts shadows, with its report
    //<resource>/<resource>.shadow.report.json, and name it in the render manifest's shadowProxy entry
    //(docs/ShadowProxy.md). The opaque casters become closed solids reaching shadowProxyThickness GoldSrc units behind
    //their faces, less where another face is nearer; finite and above 0. The static set is split into chunks of about
    //shadowProxyChunkSize units; finite and at least MinShadowProxyChunkSize.
    bool  bExportShadowProxy{true};
    float shadowProxyThickness{8.0f};
    float shadowProxyChunkSize{1024.0f};

    //Water surfaces are exported as thin dielectric boundaries (KHR_materials_transmission + KHR_materials_ior): a
    //transmission strength, an index of refraction and a roughness; slime takes built-in values. Transmissive water
    //keeps a white base color, since transmission is tinted by it (its texture is named by the material extras); slime,
    //which is murky, lets little light through and shows its texture as its base color. Lava is always opaque: it shows
    //its texture and emits it, at a brightness that follows baselineExposureEV, unless emissiveScale is 0.
    //waterTransmissionFactor is finite and in [0, 1]; 0 keeps every liquid opaque and textured, with
    //no transmission, IOR or volume extension (the roughness below still applies) and, once volume export lands, no
    //artificial shell either. waterIOR is finite and at least 1. waterRoughness is finite and in [0, 1]; RTXPT takes
    //values below 0.04 as delta transmission and loses thin-transmission samples above it, so the default stays low.
    float waterTransmissionFactor{1.0f};
    float waterIOR{1.333f};
    float waterRoughness{0.02f};

    //Volume attributes for the closed water volumes generated from the BSP contents. bExportWaterVolumes enables them:
    //the converter finds the volumes and exports each as a surface and a shell with a material of its own
    //(KHR_materials_volume), reports the water that stays thin (WaterVolumeDegraded) and counts both in the statistics.
    //A zero waterTransmissionFactor exports no volumes, and lava, which is opaque, has none. The attenuation applies to
    //water; slime absorbs by the average color of its texture, over a built-in distance.
    //waterAttenuationColor is the Beer-Lambert attenuation color, every component finite and in (0, 1]: white absorbs
    //nothing, and a zero component, which would absorb that channel entirely, is rejected.
    //waterAttenuationDistance is its distance in GoldSrc units, finite and above 0.
    bool  bExportWaterVolumes{true};
    float waterAttenuationColor[3]{0.65f, 0.85f, 0.90f};
    float waterAttenuationDistance{64.0f};

    //Ripples on transmissive liquids: bExportWaterRipples gives their material the converter's built-in water normal
    //map (normalTexture, on the faces' texture coordinates) and the scroll velocities of its layers
    //(extras.goldsrc.waterRipple), which a renderer moves over time (docs/BSPConversion.md, "Water ripples"); the
    //request's pWaterNormalMap replaces the built-in map. A zero waterTransmissionFactor exports none.
    //waterRippleStrength is the normal map's scale, finite and above 0.
    bool  bExportWaterRipples{true};
    float waterRippleStrength{1.0f};

    //The display exposure, in EV, that shows the map at a renderer's manual exposure multiplier of 1 and no compensation,
    //written as the render manifest's baselineExposureEV (docs/BSPConversion.md, "Render manifest"); finite and in
    //[MinBaselineExposureEV, MaxBaselineExposureEV]. The renderer adds it to every view's exposure, so that lights in
    //physical units, such as a sun of 100000 lux, need no exposure setting by hand. 0, the default, writes no key. In the
    //asset it only sets the emission of lava, which is as bright on screen at any exposure.
    float baselineExposureEV{0.0f};

    //The map's own auto exposure parameters, written as the render manifest's autoExposure. They leave the asset alone.
    BSPAutoExposureOptions autoExposure;

    //Glass: the faces of a brush model whose texture is on the glass texture list (BSPConversionRequestView::
    //szGlassTextures) become thin glass (KHR_materials_transmission + KHR_materials_ior), when every entity showing the
    //model draws it translucent: kRenderTransTexture or kRenderTransAdd with a renderamt above 0. The faces take a
    //material of their own, which shadows no light; the same texture elsewhere keeps its material (docs/BSPConversion.md,
    //"Glass").
    bool bExportGlass{true};

    //Glass volumes: the glass of a brush model that closes a solid piece of glass, and meets no glass of another entity,
    //takes KHR_materials_volume with its thickness, so that path tracers bend light through it; the rest stays thin
    //glass (GlassVolumeDegraded). Without bExportGlass there are none.
    bool bExportGlassVolumes{true};
};

enum class ConversionError : std::uint32_t
{
    None,
    InvalidRequest,
    InvalidBSP,
    InvalidEntityLump,
    LimitExceeded,
    OutOfMemory,
    OutputFailed,
    InternalError,
    //The studio model or its texture model failed validation, or its bones cannot be chained.
    InvalidMDL,
    //The manifest, its world model or one of the world model's buffers is missing or is not a converted map's.
    InvalidPackage,
    //The proxy adopt checks is missing or is not a valid proxy of the world model (docs/ShadowProxy.md).
    InvalidShadowProxy
};

enum class DiagnosticSeverity : std::uint32_t
{
    Info,
    Warning,
    Error
};

//Why something could not be converted exactly. Every warning names its source object in the message.
enum class DiagnosticCode : std::uint32_t
{
    MissingTexture,
    InvalidTextureData,
    MissingDetailTexture,
    MissingSkyboxTexture,
    MissingWorldspawn,
    DuplicateWorldspawn,
    InvalidModelReference,
    UnreferencedSubmodel,
    DegenerateFace,
    UnexportedFace,
    NonUTF8Text,
    InvalidEntityValue,
    ZeroLengthNormal,
    ConversionFailure,
    //A "light_environment" after the first exported one, with a different direction, color or brightness; only the
    //first is converted.
    DuplicateEnvironmentLight,
    //A BSP submodel has both static prop and runtime references; all references remain runtime-owned.
    MixedRenderOwnership,
    //A studio model without textures of its own was converted without its texture model: its meshes have no material.
    MissingTextureModel,
    //A mesh of a studio model that no skin family draws: its skin reference names no texture of the texture header.
    UndrawnMesh,
    //A studio model's material file has a syntax error, after which it sets nothing, or an entity or key it leaves out.
    InvalidMaterialFile,
    //An image a material file names that no path of it gives, or none that decodes: the texture keeps the image of an
    //earlier entity naming it, or none.
    MissingMaterialImage,
    //An image a material file names in a format the converter does not decode, which the engine may load: any but TGA,
    //PNG, BMP, JPEG and DDS, by its extension, such as WebP. The texture keeps the image of an earlier entity naming it, or
    //none.
    UnsupportedMaterialImage,
    //A "Packed_" texture whose image does not divide into its columns: it is converted as a texture of one image.
    InvalidPackedTexture,
    //The manifest's shadowProxy entry is not valid or names a proxy that cannot be read: it is replaced as if there were
    //none.
    UnusableShadowProxyEntry,
    //A proxy edited by hand is kept although its casters moved: the renderer finds it stale until it is merged with the
    //new proxy and adopted again.
    StaleShadowProxy,
    //The opaque casters of a proxy being adopted have edges that no triangle bounds the other way: their solid is open there.
    OpenShadowProxyEdges,
    //A group of water bodies, or a model's water, that the converter keeps as thin water faces instead of a closed
    //volume, with the reason; the map's water when its hull 0 cannot be read.
    WaterVolumeDegraded,
    //A brush entity whose model holds point lights in solid, as GoldSrc maps put a light inside the brush of its lamp:
    //the model's materials shadow no light. A warning when the map's hull 0 cannot be read to check the brush entities.
    PointLightEnclosed,
    //A glass brush model (BSPConversionOptions::bExportGlass) whose glass faces lie against solid world, as the back of a
    //pane of glass in front of a poster: they are moved off it, so that what lies on the solid stays visible through the
    //glass. A warning when the map's hull 0 cannot be read to check the glass, and nothing is moved.
    GlassMovedOffSolid,
    //Glass of a brush model that stays thin although BSPConversionOptions::bExportGlassVolumes is on, with the reason: its
    //faces of one texture do not close it, it has no thickness, or it meets the glass of another entity.
    GlassVolumeDegraded
};

//szMessage is borrowed for the duration of the sink call.
struct DiagnosticView
{
    DiagnosticSeverity severity{DiagnosticSeverity::Warning};
    DiagnosticCode     code{DiagnosticCode::ConversionFailure};
    const char*        szMessage{};
};

//The images a conversion asks the caller for. Miptex: the texture of a miptex slot of the BSP's texture lump, as the
//engine loads it from the BSP or a WAD. Detail: the detail texture of a slot (see GoldSrcRender::DetailTextureBinding).
//SkyboxFace: one face of the sky box, named "<skyname><suffix>" with the suffixes rt, bk, lf, ft, up, dn, for a map with
//sky faces; skyname is the worldspawn's, "desert" without one, and "desert" again when no face of the first resolves,
//as the engine loads gfx/env/<skyname><suffix> images.
enum class TextureKind : std::uint32_t
{
    Miptex,
    Detail,
    SkyboxFace
};

constexpr std::uint32_t NoMiptexIndex = 0xFFFFFFFF;

//Strings are borrowed for the duration of the resolver call. szName of a Miptex request is the name the BSP stores,
//which the engine looks up in WADs (before it blanks the third character of names containing '~'); that of a Detail
//request is the engine's texture name, which detail texture lists match. assetId is the binding's texture (or detail texture)
//of the request's BSPAssetView, GoldSrcRender::InvalidAssetId when the caller did not bind the slot. width and height
//are the miptex header's for Miptex and Detail requests, 0 for skybox faces. bEmbedded tells that the BSP itself holds
//the miptex pixels; the converter decodes them when the resolver declines.
struct TextureRequest
{
    TextureKind            kind{TextureKind::Miptex};
    const char*            szName{};
    std::uint32_t          miptexIndex{NoMiptexIndex};
    GoldSrcRender::AssetId assetId{GoldSrcRender::InvalidAssetId};
    std::uint32_t          width{};
    std::uint32_t          height{};
    bool                   bEmbedded{};
};

//RGBA8: width * height texels, 4 bytes each, rows top to bottom, in texture gamma. Miptex: a whole GoldSrc miptex
//record as WAD3 and BSP texture lumps store it (header, four mips, palette); width and height are read from it and the
//palette is applied as the engine does, palette index 255 of '{' textures being transparent.
enum class ResolvedTextureFormat : std::uint32_t
{
    RGBA8,
    Miptex
};

//pData is borrowed until the resolver is called again or the conversion returns.
struct ResolvedTexture
{
    ResolvedTextureFormat format{ResolvedTextureFormat::RGBA8};
    std::uint32_t         width{};
    std::uint32_t         height{};
    const std::uint8_t*   pData{};
    std::uint64_t         dataBytes{};
};

//Supplies the images a conversion asks for, on the converting thread.
class ITextureResolver : public IBaseInterface
{
public:
    //Returns false when the caller has no image for the request.
    virtual bool ResolveTexture(const TextureRequest& request, ResolvedTexture* pTexture) noexcept = 0;
};

//Receives the converted files, on the converting thread, with paths relative to the sink's root. A map: the asset itself
//first, <resource>/<resource>.glb or .gltf, then its external images under <resource>/textures/, the sky's cube map
//<resource>/<resource>.sky.dds when it is exported, the area light descriptor
//<resource>/<resource>.sh9/area-lights.json, the shadow proxy <resource>/<resource>.shadow.glb and its report
//<resource>/<resource>.shadow.report.json when it is exported, and last the render manifest <resource>.manifest.json,
//which names the others relative to the root. Assets written to one root need distinct resource names. A studio model, whose source
//model path <directory>/<name>.mdl places it: the render asset <directory>/<name>/<name>.glb, then its DDS images
//under <directory>/<name>/textures/, and last the package's manifest <directory>/<name>.manifest.json (docs/MDLConversion.md). szRelativePath and pData are borrowed for the call.
class IConversionOutputSink : public IBaseInterface
{
public:
    //Returns false to fail the conversion with ConversionError::OutputFailed.
    virtual bool WriteFile(const char* szRelativePath, const std::uint8_t* pData, std::uint64_t bytes) noexcept = 0;
};

//Receives every diagnostic as it is found, on the converting thread.
class IDiagnosticSink : public IBaseInterface
{
public:
    virtual void OnDiagnostic(const DiagnosticView& diagnostic) noexcept = 0;
};

//Bytes of szResourceName and szSourcePath, without their terminator.
constexpr std::uint32_t MaxConversionStringLength = 4096;

//Bytes of the glass texture list of a request (BSPConversionRequestView::szGlassTextures,
//MDLConversionRequestView::szGlassTextures), without its terminator.
constexpr std::uint32_t MaxGlassTextureListLength = 65536;

//Bytes of the surface material list of a request (BSPConversionRequestView::szSurfaceMaterials), without its terminator.
constexpr std::uint32_t MaxSurfaceMaterialListLength = 65536;

//Bytes of the image file of the water normal map of a request (BSPConversionRequestView::pWaterNormalMap).
constexpr std::uint32_t MaxWaterNormalMapBytes = 16 * 1024 * 1024;

//Everything is borrowed for the call. asset's bindings name the textures the caller knows (each a slot the texture
//lump holds, at most once), and the converter binds every other miptex slot itself, so that every face keeps its
//texture name, size and texinfo flags, as the engine loads the map. pOutputSink is required; pTextureResolver and
//pDiagnosticSink may be null. szResourceName names the asset directory and the output files (see IConversionOutputSink),
//characters other than letters, digits, '-', '_' and '.' replaced by '_'; null or empty selects the asset's identifier
//file name, or "map". A name of dots only is InvalidRequest. szSourcePath is only recorded in the metadata and may be
//null. Both are null-terminated UTF-8 of at most MaxConversionStringLength bytes. szGlassTextures is the glass texture
//list options.bExportGlass uses, the JSON text of a list in the format of the converter's own data/GlassTextures.json,
//null-terminated UTF-8 of at most MaxGlassTextureListLength bytes; null uses the list built into the converter, which
//is that file. A list that is not valid is InvalidRequest, even with options.bExportGlass false. pWaterNormalMap is the
//image file of the water normal map options.bExportWaterRipples uses, waterNormalMapBytes long: a tangent space normal
//map as a PNG, TGA, BMP or JPEG file of at most MaxWaterNormalMapBytes bytes and GoldSrcRender::MaxTextureDimension
//texels a side, which the asset holds as an RGB PNG; null with 0 bytes uses the map built into the converter, which is
//its data/WaterNormal.png. An image that does not decode, or a null pointer with bytes or bytes without pointer, is
//InvalidRequest, even with options.bExportWaterRipples false. Its texels are part of the texture hash. szSurfaceMaterials
//is the surface material list of the map, null for none: the JSON text of {"surfaces": [{"model": 317, "texture":
//"generic027", "material": "mirror"}, ...]}, null-terminated UTF-8 of at most MaxSurfaceMaterialListLength bytes, which
//makes the drawn faces of a BSP model with a texture a mirror or thin water ("water") (docs/BSPConversion.md, "Surface
//materials"). A list that is not valid, or an entry no drawn face matches, is InvalidRequest.
struct BSPConversionRequestView
{
    GoldSrcRender::BSPAssetView asset;
    BSPConversionOptions        options;
    ITextureResolver*           pTextureResolver{};
    const char*                 szResourceName{};
    const char*                 szSourcePath{};
    IConversionOutputSink*      pOutputSink{};
    IDiagnosticSink*            pDiagnosticSink{};
    const char*                 szGlassTextures{};
    const std::uint8_t*         pWaterNormalMap{};
    std::uint32_t               waterNormalMapBytes{};
    const char*                 szSurfaceMaterials{};
};

//Counts of the converted asset. Faces count face entries of models: a face listed by two models counts twice. The
//water volume generator counts the connected bodies of the water of the world and of brush water entities, the groups
//of bodies that are closed volumes and their bodies, and the groups that stay thin water faces, without those of lava,
//which never is a volume; all are 0 when the options export no volumes.
struct ConversionStatistics
{
    std::uint32_t modelCount{};
    std::uint32_t brushModelCount{};
    std::uint32_t worldFaceCount{};
    std::uint32_t skyFaceCount{};
    std::uint32_t waterFaceCount{};
    std::uint32_t waterBodyCount{};
    std::uint32_t waterVolumeCount{};
    std::uint32_t waterVolumeBodyCount{};
    std::uint32_t degradedWaterGroupCount{};
    std::uint32_t degenerateFaceCount{};
    std::uint32_t entityCount{};
    std::uint32_t brushEntityNodeCount{};
    std::uint32_t pointEntityNodeCount{};
    std::uint32_t unreferencedSubmodelCount{};
    std::uint32_t meshCount{};
    std::uint32_t materialCount{};
    std::uint32_t textureCount{};
    std::uint32_t missingTextureCount{};
    std::uint32_t lightmapPageCount{};
    std::uint32_t lightmapCount{};
    std::uint64_t visibilityDataBytes{};
    std::uint64_t collisionDataBytes{};
};

//Capacities of the strings of a summary, terminator included: a lowercase hex SHA-256 digest, the cache key and the
//error message.
constexpr std::uint32_t SHA256HexCapacity    = 65;
constexpr std::uint32_t CacheKeyCapacity     = 1024;
constexpr std::uint32_t ErrorMessageCapacity = 1024;

//error is ConversionError::None on success, when every file has been written to the output sink. szErrorMessage is
//truncated at a UTF-8 character boundary. warningCount counts the diagnostics given to the sink. converterVersion
//changes whenever the same input converts to different output; extrasSchemaVersion is the version of the
//extras.goldsrc schema (docs/GoldSrcBSPExtrasSchema.md); both are the loaded module's. szSourceHash and szTextureHash
//are SHA-256 digests of the BSP file and of every resolved image; szCacheKey combines them with both versions and the
//options, so that two conversions with the same cache key produce the same bytes. Strings are empty when a conversion
//fails before they are known.
struct BSPConversionSummary
{
    ConversionError      error{ConversionError::None};
    char                 szErrorMessage[ErrorMessageCapacity]{};
    std::uint32_t        warningCount{};
    ConversionStatistics statistics;
    std::uint32_t        converterVersion{};
    std::uint32_t        extrasSchemaVersion{};
    char                 szSourceHash[SHA256HexCapacity]{};
    char                 szTextureHash[SHA256HexCapacity]{};
    char                 szCacheKey[CacheKeyCapacity]{};
};

static_assert(GoldSrcRender::IsABIStable<BSPAutoExposureOptions> && GoldSrcRender::IsABIStable<BSPConversionOptions> && GoldSrcRender::IsABIStable<DiagnosticView>);
static_assert(GoldSrcRender::IsABIStable<TextureRequest> && GoldSrcRender::IsABIStable<ResolvedTexture>);
static_assert(GoldSrcRender::IsABIStable<BSPConversionRequestView> && GoldSrcRender::IsABIStable<ConversionStatistics>);
static_assert(GoldSrcRender::IsABIStable<BSPConversionSummary>);

//What a studio model conversion writes besides the model itself, which it always converts whole: every bodypart,
//submodel, bone and texture.
struct MDLConversionOptions
{
    //Uniform scale applied by the Studio_Root node, in glTF units per GoldSrc unit; finite and above 0.
    float scaleFactor{1.0f};

    //Glass: a texture whose name, without its ".bmp", is on the glass texture list (MDLConversionRequestView::
    //szGlassTextures), or that is additive, not fullbright and named after glass or a lens, becomes thin glass
    //(KHR_materials_transmission + KHR_materials_ior), which shadows no light, unless it is masked. The average color of
    //its image tints it, but for an additive one, which is clear (docs/MDLConversion.md, "Glass").
    bool bExportGlass{true};
};

//Reads the files a studio model's material file names (see MDLConversionRequestView), on the converting thread.
class IConversionFileReader : public IBaseInterface
{
public:
    //szPath is relative to the game directory, with '/' separators, as the engine looks it up through the game's search
    //paths. Returns false when there is no such file or it cannot be read. *ppData is borrowed until the reader is
    //called again or the conversion returns.
    virtual bool ReadFile(const char* szPath, const std::uint8_t** ppData, std::uint64_t* pBytes) noexcept = 0;
};

//Everything is borrowed for the call. pModelFile is the main studio model as stored on disk. pTextureModelFile is its
//texture model "<model>T.mdl", which the engine loads for a main file without textures of its own; null otherwise, and
//InvalidRequest for a main file that has textures. szSourceModelPath, required, is the main file's path relative to the
//game directory, such as "models/player/gign/gign.mdl": components separated by '/' or '\', none empty, "." or "..",
//not absolute, without control characters or any of <>:"|?*, ending in ".mdl" in any case. It places the package
//(see IConversionOutputSink), keeping its case, and the manifest records it with '/' separators. It is null-terminated
//UTF-8 of at most MaxConversionStringLength bytes. pMaterialFile is the model's material file "<model>_external.txt",
//which the engine reads beside the main file, null without one; its text ends at its first null byte. pFileReader reads
//the images it names and may be null, leaving them missing. pOutputSink is required by ConvertMDL; pDiagnosticSink
//may be null. szGlassTextures is the glass texture list options.bExportGlass uses, as BSPConversionRequestView's: null
//uses the list built into the converter, and a list that is not valid is InvalidRequest, even with options.bExportGlass
//false.
struct MDLConversionRequestView
{
    const std::uint8_t*    pModelFile{};
    std::uint32_t          modelFileBytes{};
    const std::uint8_t*    pTextureModelFile{};
    std::uint32_t          textureModelFileBytes{};
    const std::uint8_t*    pMaterialFile{};
    std::uint32_t          materialFileBytes{};
    IConversionFileReader* pFileReader{};
    MDLConversionOptions   options;
    const char*            szSourceModelPath{};
    IConversionOutputSink* pOutputSink{};
    IDiagnosticSink*       pDiagnosticSink{};
    const char*            szGlassTextures{};
};

//Counts of a converted studio model. sourceVertexCount counts the points of the triangle commands, vertexCount the
//vertices written once equal ones are merged. emptySubmodelCount counts the submodels without triangles, which have no
//mesh; undrawnMeshCount the meshes no skin family draws. materialTextureCount counts the textures the material file
//sets, materialImageCount the images of it the converter loaded.
struct MDLConversionStatistics
{
    std::uint32_t boneCount{};
    std::uint32_t bodyPartCount{};
    std::uint32_t submodelCount{};
    std::uint32_t emptySubmodelCount{};
    std::uint32_t meshCount{};
    std::uint32_t primitiveCount{};
    std::uint32_t triangleCount{};
    std::uint32_t sourceVertexCount{};
    std::uint32_t vertexCount{};
    std::uint32_t textureCount{};
    std::uint32_t skinFamilyCount{};
    std::uint32_t undrawnMeshCount{};
    std::uint32_t materialTextureCount{};
    std::uint32_t materialImageCount{};
};

//As BSPConversionSummary. converterVersion and extrasSchemaVersion are the studio model conversion's, which change
//independently of the map conversion's. szSourceHash and szTextureModelHash are SHA-256 digests of the main file and of
//the texture model (empty without one), szMaterialFileHash that of the material file (empty without one),
//szSkeletonSignature that of the skeleton signature (see
//GoldSrcRender::SerializeMDLSkeletonSignature) and szRenderAssetHash that of the GLB written; szCacheKey combines the
//inputs' digests, those of the images the material file names among them, with both versions and the options.
struct MDLConversionSummary
{
    ConversionError         error{ConversionError::None};
    char                    szErrorMessage[ErrorMessageCapacity]{};
    std::uint32_t           warningCount{};
    MDLConversionStatistics statistics;
    std::uint32_t           converterVersion{};
    std::uint32_t           extrasSchemaVersion{};
    char                    szSourceHash[SHA256HexCapacity]{};
    char                    szTextureModelHash[SHA256HexCapacity]{};
    char                    szMaterialFileHash[SHA256HexCapacity]{};
    char                    szSkeletonSignature[SHA256HexCapacity]{};
    char                    szRenderAssetHash[SHA256HexCapacity]{};
    char                    szCacheKey[CacheKeyCapacity]{};
};

//The cache key of a studio model conversion, without converting it (see IUtilGoldSrcAssetConverter::ComputeMDLCacheKey):
//error, szErrorMessage, warningCount, the versions and the digests as MDLConversionSummary has them for the same
//request.
struct MDLCacheKeySummary
{
    ConversionError error{ConversionError::None};
    char            szErrorMessage[ErrorMessageCapacity]{};
    std::uint32_t   warningCount{};
    std::uint32_t   converterVersion{};
    std::uint32_t   extrasSchemaVersion{};
    char            szSourceHash[SHA256HexCapacity]{};
    char            szTextureModelHash[SHA256HexCapacity]{};
    char            szMaterialFileHash[SHA256HexCapacity]{};
    char            szCacheKey[CacheKeyCapacity]{};
};

static_assert(GoldSrcRender::IsABIStable<MDLConversionOptions> && GoldSrcRender::IsABIStable<MDLConversionRequestView>);
static_assert(GoldSrcRender::IsABIStable<MDLConversionStatistics> && GoldSrcRender::IsABIStable<MDLConversionSummary>);
static_assert(GoldSrcRender::IsABIStable<MDLCacheKeySummary>);

//What IUtilGoldSrcAssetConverter::UpdateShadowProxy does with a converted map's package (docs/ShadowProxy.md, "Rebuild
//and adopt").
enum class ShadowProxyCommand : std::uint32_t
{
    //Generates the proxy from the world model as it is now and applies the rebuild rules to the manifest's entry.
    Rebuild,
    //Checks the proxy <resource>.shadow.edited.glb beside the world model and names it in the manifest as edited.
    Adopt,
    //Applies the rebuild rules to the files of a conversion that replaces the package, given in the request, so that
    //converting a map again keeps a proxy edited by hand.
    Reconcile
};

//What UpdateShadowProxy left in the package. None: no proxy is named, as after a conversion without one. Generated: the
//generated proxy and its entry were written. Restamped: an edited proxy is kept, its entry naming the world model as it
//is now, since its casters did not move. Diverged: an edited proxy is kept although its casters moved, and the new proxy
//was written beside it as <resource>.shadow.generated.glb. Adopted: the edited proxy is named.
enum class ShadowProxyOutcome : std::uint32_t
{
    None,
    Generated,
    Restamped,
    Diverged,
    Adopted
};

//Everything is borrowed for the call. szManifestPath, required, is the render manifest's path, such as
//"c1a0.manifest.json"; pFileReader, required, reads it and the package's files by their paths relative to the same root,
//the manifest's directory joined to the paths the manifest gives, with '/' separators. pOutputSink, required, receives
//the files written at those paths, the manifest last. pDiagnosticSink may be null. szManifestPath is null-terminated
//UTF-8 of at most MaxConversionStringLength bytes, with the components of a relative path.
//Rebuild takes thickness and chunkSize as BSPConversionOptions::shadowProxyThickness and shadowProxyChunkSize; 0 takes
//those of the manifest's entry, and BSPConversionOptions' defaults without one.
//Reconcile takes the conversion's files, which the caller has not written yet: the manifest it replaces
//(pPreviousManifest, null when there was none) and those it wrote (pConvertedManifest, and pGeneratedProxy and
//pGeneratedReport when the conversion generated a proxy); szManifestPath is the converted manifest's path, and
//pFileReader still reads the package as it was.
struct ShadowProxyRequestView
{
    ShadowProxyCommand     command{ShadowProxyCommand::Rebuild};
    const char*            szManifestPath{};
    IConversionFileReader* pFileReader{};
    float                  thickness{};
    float                  chunkSize{};
    const std::uint8_t*    pPreviousManifest{};
    std::uint64_t          previousManifestBytes{};
    const std::uint8_t*    pConvertedManifest{};
    std::uint64_t          convertedManifestBytes{};
    const std::uint8_t*    pGeneratedProxy{};
    std::uint64_t          generatedProxyBytes{};
    const std::uint8_t*    pGeneratedReport{};
    std::uint64_t          generatedReportBytes{};
    IConversionOutputSink* pOutputSink{};
    IDiagnosticSink*       pDiagnosticSink{};
};

//error is ConversionError::None on success, when every file has been written to the output sink; szErrorMessage and
//warningCount as BSPConversionSummary has them. szCasterDigest is the casterDigest of the world model's casters when
//the command read them (Rebuild and Adopt) or the conversion gave them (Reconcile), empty otherwise.
struct ShadowProxySummary
{
    ConversionError    error{ConversionError::None};
    char               szErrorMessage[ErrorMessageCapacity]{};
    std::uint32_t      warningCount{};
    ShadowProxyOutcome outcome{ShadowProxyOutcome::None};
    char               szCasterDigest[SHA256HexCapacity]{};
};

static_assert(GoldSrcRender::IsABIStable<ShadowProxyRequestView> && GoldSrcRender::IsABIStable<ShadowProxySummary>);
} // namespace GoldSrcAssetConverter

//Stateless: conversions may run on several threads at once, each calling back on its own thread.
class IUtilGoldSrcAssetConverter : public IBaseInterface
{
public:
    //Converts one BSP map into a glTF scene asset (see docs/BSPConversion.md).
    virtual GoldSrcAssetConverter::BSPConversionSummary ConvertBSP(const GoldSrcAssetConverter::BSPConversionRequestView& request) noexcept = 0;

    //Finds a texture lump named szName (compared without case, as the engine's W_GetLumpinfo does) in a WAD3 file held
    //in memory and returns it as a ResolvedTextureFormat::Miptex texture borrowing the file's bytes. Returns false when
    //the file is not a valid WAD3 or has no such miptex lump. A helper for texture resolvers.
    virtual bool FindWAD3Texture(const std::uint8_t* pWad, std::uint64_t wadBytes, const char* szName, GoldSrcAssetConverter::ResolvedTexture* pTexture) noexcept = 0;

    //Converts one studio model into a Studio Runtime Replacement package: a self-contained GLB with every bodypart,
    //submodel, skin family and bone of the model, and the manifest naming it (see docs/MDLConversion.md).
    virtual GoldSrcAssetConverter::MDLConversionSummary ConvertMDL(const GoldSrcAssetConverter::MDLConversionRequestView& request) noexcept = 0;

    //The cache key ConvertMDL gives request, without building or writing the package: the request is checked, the
    //model and its texture model read, and the material file's images read and decoded through the file reader as
    //ConvertMDL does, since which files the key covers depends on which images decode. The output sink is not used and
    //may be null. A request that fails here fails ConvertMDL with the same error; one that passes can still fail
    //ConvertMDL on what only building the package finds, such as a vertex that is not finite. Callers use it to find
    //a package converted before (see "Cache key" in docs/MDLConversion.md).
    virtual GoldSrcAssetConverter::MDLCacheKeySummary ComputeMDLCacheKey(const GoldSrcAssetConverter::MDLConversionRequestView& request) noexcept = 0;

    //Rebuilds or adopts the shadow proxy of a converted map's package, or reconciles a new conversion with the proxy the
    //package had, leaving the world model alone (see ShadowProxyCommand and docs/ShadowProxy.md, "Rebuild and adopt").
    virtual GoldSrcAssetConverter::ShadowProxySummary UpdateShadowProxy(const GoldSrcAssetConverter::ShadowProxyRequestView& request) noexcept = 0;
};

#    define UTIL_GOLDSRC_ASSET_CONVERTER_INTERFACE_VERSION "UtilGoldSrcAssetConverterAPI_023"

#endif
