//Studio model (MDL version 10) to Studio Runtime Replacement package: a self-contained GLB holding the model's
//geometry in the bind pose, skinned to a skeleton of its bones, with every bodypart, submodel and texture, and the
//manifest naming it. See docs/MDLConversion.md and docs/GoldSrcStudioExtrasSchema.md.
#include "BC7Encoder.h"
#include "CompressedDDS.h"
#include "ConversionCommon.h"
#include "CoordinateConverter.h"
#include "GLTFDocumentBuilder.h"
#include "GlassTextures.h"
#include "GoldSrcAssetConverterCore.h"
#include "GoldSrcRenderAssetUtil.h"
#include "GoldSrcRenderMDL.h"
#include "GoldSrcRenderMDLVertexFrames.h"
#include "MDLMaterialFile.h"
#include "PNGEncoder.h"
#include "StudioChrome.h"
#include "StudioDoubleSidedOcclusion.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <limits>
#include <locale>
#include <map>
#include <new>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace GoldSrcAssetConverter
{
using GoldSrcRender::MDLModel;
using GoldSrcRender::MDLSkeleton;
using GoldSrcRender::Vector2;
using GoldSrcRender::Vector3;

//Paths of a package (see MakeStudioPackagePaths): the extension of a studio model and of the package's files, and the
//characters no path component may hold, as Windows file names forbid them.
constexpr char        s_ModelExtension[]           = ".mdl";
constexpr char        s_ManifestExtension[]        = ".manifest.json";
constexpr char        s_RenderAssetExtension[]     = ".glb";
constexpr char        s_MaterialFileSuffix[]       = "_external.txt";
constexpr char        s_ExternalImageDirectory[]   = "textures/"; //Relative to the render asset's directory.
constexpr char        s_ReservedPathCharacters[]   = "<>:\"|?*";
constexpr char        s_TrimmedPathEndCharacters[] = ". ";
constexpr std::size_t s_ModelExtensionLength       = sizeof(s_ModelExtension) - 1;
constexpr unsigned    s_FirstPrintableCharacter    = 0x20;

//The extension of studio texture names, which the glass texture list leaves out (see IsStudioGlassTexture).
constexpr char        s_TextureNameExtension[]     = ".bmp";
constexpr std::size_t s_TextureNameExtensionLength = sizeof(s_TextureNameExtension) - 1;

//Device names Windows reserves, whatever their case and extension: a file or directory cannot be named so.
constexpr const char* s_ReservedDeviceNames[] = {"CON", "PRN", "AUX", "NUL", "COM1", "COM2", "COM3", "COM4", "COM5", "COM6", "COM7",
                                                 "COM8", "COM9", "LPT1", "LPT2", "LPT3", "LPT4", "LPT5", "LPT6", "LPT7", "LPT8", "LPT9"};

//Names of the document's objects and the values of extras.goldsrc and the manifest that name the package's kind.
constexpr char s_RootNodeName[]           = "Studio_Root";
constexpr char s_SkinName[]               = "Studio_Skeleton";
constexpr char s_DefaultSceneName[]       = "Default";
constexpr char s_AllVariantsSceneName[]   = "AllVariants";
constexpr char s_AssetType[]              = "studio";
constexpr char s_SourceFormat[]           = "MDL10";
constexpr char s_CoordinateSystem[]       = "GoldSrc_Z_UP";
constexpr char s_SkinningProfile[]        = "GoldSrcRigid";
constexpr char s_AnimationSource[]        = "originalMDL";
constexpr char s_BonesAttribute[]         = "_GOLDSRC_BONES";
constexpr char s_TexelTexcoordAttribute[] = "_GOLDSRC_TEXEL_UV";
constexpr char s_SmoothNormalAttribute[]  = "_GOLDSRC_SMOOTH_NORMAL";

//The manifest is written indented, for people to read.
constexpr int s_ManifestIndent = 2;

//Scene 0 shows the default variant of the model, scene 1 every submodel at once.
constexpr int s_DefaultScene     = 0;
constexpr int s_AllVariantsScene = 1;

//Skinning attributes: JOINTS_0, WEIGHTS_0 and _GOLDSRC_BONES hold four components, of which GoldSrcRigid uses the first,
//with the whole weight.
constexpr std::size_t                              s_InfluenceComponents = 4;
constexpr std::array<float, s_InfluenceComponents> s_RigidWeights{1, 0, 0, 0};

//TANGENT holds the unit tangent, then its handedness.
constexpr std::size_t s_TangentComponents = 4;

//The scale Studio_Root leaves out.
constexpr float s_UnitScale = 1.0f;

//Inverse bind matrices are 4x4 matrices, stored column by column.
constexpr std::size_t s_MatrixDimension = 4;
constexpr std::size_t s_MatrixElements  = s_MatrixDimension * s_MatrixDimension;

//Points of a triangle, of which the converter swaps the last two (see MakeGLTFPrimitiveIndices).
constexpr std::size_t s_TriangleVertices = 3;

//Masked textures are alpha tested at this cutoff; palette index 255 of a masked texture is transparent.
constexpr double       s_AlphaCutoff     = 0.5;
constexpr std::uint8_t s_MaskedIndex     = 255;
constexpr std::uint8_t s_OpaqueAlpha     = 255;
constexpr std::size_t  s_PaletteChannels = 3;

//An RGBA8 texel: three color channels, then alpha, each up to s_MaxChannelValue (see MakeAdditiveImage).
constexpr std::size_t  s_ColorChannels   = 3;
constexpr std::size_t  s_AlphaChannel    = s_ColorChannels;
constexpr std::uint8_t s_MaxChannelValue = 255;

//Fullbright textures emit their linear color times this strength (KHR_materials_emissive_strength).
constexpr double s_FullbrightEmissiveStrength = 4.0;

//The metal of chrome textures (see MakeChromeMaterial): smooth, yet not a mirror, which would show how coarse the
//reflections of a renderer are. HLND2T-DiligentGraphics traces rays for all of the reflection up to this roughness.
constexpr double s_ChromeMetallic  = 1.0;
constexpr double s_ChromeRoughness = 0.1;

//The share of its color the metal of a fullbright chrome texture emits: about as bright as GoldSrc shows it in a dark place, and
//dim enough for its reflections to stand out.
constexpr double s_ChromeFullbrightEmission = 0.5;

//The offset of a texel's center from its corner, in texels.
constexpr float s_TexelCenter = 0.5f;

//Name suffixes of the image an additive texture derives and of the texture its packed normal column samples (see
//AddTextureMaps).
constexpr char s_AdditiveImageSuffix[]       = "_additive";
constexpr char s_PackedSourceTextureSuffix[] = "_packed";

//Player colors (see MakeRemapMask): what a remap mask holds for a palette entry that neither of a player's colors, the
//top color or the bottom color remaps, its one channel, the last entry of the palette, to which remapped entries are
//clamped, and the suffix of the mask image's name.
constexpr std::uint8_t  s_RemapNone         = 0;
constexpr std::uint8_t  s_RemapTop          = 1;
constexpr std::uint8_t  s_RemapBottom       = 2;
constexpr std::uint32_t s_RemapMaskChannels = 1;
constexpr std::int32_t  s_LastPaletteEntry  = GoldSrcRender::MDLPaletteColors - 1;
constexpr char          s_RemapMaskSuffix[] = "_remap";
constexpr std::int32_t  s_RemapWithoutHigh  = 0;

//Skin families as material variants (see SetVariantMappings): the extensions, the family count from which a model has
//variants, and the name of a family's variant, followed by its index.
constexpr char          s_MaterialsVariantsExtension[] = "KHR_materials_variants";
constexpr char          s_TextureTransformExtension[]  = "KHR_texture_transform";
constexpr std::uint32_t s_MinVariantFamilies           = 2;
constexpr char          s_VariantNamePrefix[]          = "Skin";

//The name of a scaled material (see ResolveFamilyMaterial): its texture's, then this separator and the size that
//normalizes its texture coordinates, width and height separated by the second.
constexpr char s_ScaledMaterialSeparator[] = "@";
constexpr char s_SizeSeparator[]           = "x";

//Where a package goes: the source model path as given, with '/' separators, the name of its file without extension, and
//the render asset and the manifest, the render asset also relative to the manifest's directory; and the path of the
//model's material file, which the engine reads beside it.
struct StudioPackagePaths
{
    std::string sourceModel;
    std::string materialFile;
    std::string name;
    std::string renderAsset;
    std::string renderAssetPath;
    std::string manifestPath;
};

//path up to and including its last separator, empty without one.
static std::string GetDirectoryPrefix(const std::string& path)
{
    return path.substr(0, path.rfind(PathSeparator) + 1);
}

static bool IsSameLetter(char a, char b)
{
    return std::tolower(static_cast<unsigned char>(a)) == std::tolower(static_cast<unsigned char>(b));
}

//A component whose name before its first '.' is a device name Windows reserves.
static bool IsReservedDeviceName(const std::string& component)
{
    const auto stem         = component.substr(0, component.find('.'));
    const auto IsDeviceName = [&stem](const char* szName) {
        return stem.size() == std::strlen(szName) && std::equal(stem.begin(), stem.end(), szName, IsSameLetter);
    };

    return std::any_of(std::begin(s_ReservedDeviceNames), std::end(s_ReservedDeviceNames), IsDeviceName);
}

//A component of a source model path: not empty, "." or "..", none of the reserved or control characters, no '.' or
//' ' at its end, which Windows drops from file names, and no device name Windows reserves.
static bool IsValidPathComponent(const std::string& component)
{
    const auto IsReserved = [](char c) {
        return static_cast<unsigned char>(c) < s_FirstPrintableCharacter || std::strchr(s_ReservedPathCharacters, c);
    };

    return !component.empty() && std::none_of(component.begin(), component.end(), IsReserved) && !std::strchr(s_TrimmedPathEndCharacters, component.back()) &&
        !IsReservedDeviceName(component);
}

//The paths of the package of a studio model at szSourceModelPath (see MDLConversionRequestView): the render asset
//<directory>/<name>/<name>.glb and the manifest <directory>/<name>.manifest.json. False for a path that cannot name one.
static bool MakeStudioPackagePaths(const char* szSourceModelPath, StudioPackagePaths& paths)
{
    std::string path = szSourceModelPath;
    std::replace(path.begin(), path.end(), WindowsPathSeparator, PathSeparator);

    std::vector<std::string> components;

    for (std::size_t start = 0;;)
    {
        const auto end = path.find(PathSeparator, start);

        components.push_back(path.substr(start, end == std::string::npos ? std::string::npos : end - start));

        if (end == std::string::npos)
            break;

        start = end + 1;
    }

    const auto& fileName = components.back();

    if (!std::all_of(components.begin(), components.end(), IsValidPathComponent) || !HasExtensionIgnoringCase(fileName, s_ModelExtension))
        return false;

    const auto name      = fileName.substr(0, fileName.size() - s_ModelExtensionLength);
    const auto directory = path.substr(0, path.size() - fileName.size());

    if (!IsValidPathComponent(name))
        return false;

    paths.sourceModel     = path;
    paths.materialFile    = path.substr(0, path.size() - s_ModelExtensionLength) + s_MaterialFileSuffix;
    paths.name            = name;
    paths.renderAsset     = name + PathSeparator + name + s_RenderAssetExtension;
    paths.renderAssetPath = directory + paths.renderAsset;
    paths.manifestPath    = directory + name + s_ManifestExtension;

    return true;
}

static bool ValidateOptions(const MDLConversionOptions& options, std::string& error)
{
    if (!std::isfinite(options.scaleFactor) || options.scaleFactor <= 0)
    {
        error = "the scale factor must be finite and above 0";
        return false;
    }

    return true;
}

//extras.goldsrc name of a record: the name itself, decoded as Latin-1 and marked when it is not UTF-8, which is
//reported.
static void SetRecordName(nlohmann::json& record, const std::string& name, const std::string& source, CConversionDiagnostics& diagnostics)
{
    bool bLatin1{};
    record["name"] = MakeJSONString(name, bLatin1);

    if (bLatin1)
    {
        record["nameLatin1"] = true;
        diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::NonUTF8Text, source + ": the name is not UTF-8 and is stored decoded as Latin-1");
    }
}

//RGBA8 texels of a texture as GoldSrc's renderer shows it: the palette color of every index, opaque, except palette
//index 255 of a masked texture, which is transparent black.
static std::vector<std::uint8_t> MakeTextureTexels(const GoldSrcRender::MDLTextureImage& image, bool bMasked)
{
    std::vector<std::uint8_t> texels;
    texels.reserve(image.indices.size() * GoldSrcRender::RGBABytes);

    for (const auto index : image.indices)
    {
        if (bMasked && index == s_MaskedIndex)
        {
            texels.insert(texels.end(), GoldSrcRender::RGBABytes, 0);
            continue;
        }

        const auto* pColor = &image.palette[std::size_t(index) * s_PaletteChannels];

        texels.insert(texels.end(), pColor, pColor + s_PaletteChannels);
        texels.push_back(s_OpaqueAlpha);
    }

    return texels;
}

using RemapEntries = std::array<std::uint8_t, GoldSrcRender::MDLPaletteColors>;

//Marks the entries first to last of the palette, those of them that are in it, as value.
static void MarkRemapEntries(std::int32_t first, std::int32_t last, std::uint8_t value, RemapEntries& entries)
{
    for (auto i = std::max(first, 0); i <= std::min(last, s_LastPaletteEntry); ++i)
        entries[static_cast<std::size_t>(i)] = value;
}

//The color that remaps each palette entry of a texture a player's colors remap: s_RemapTop for entries low to mid,
//s_RemapBottom for entries mid + 1 to high unless high is 0, s_RemapNone for the others (see
//GoldSrcRender::MDLRemapTexture).
static RemapEntries MakeRemapEntries(const GoldSrcRender::MDLRemapTexture& remap)
{
    RemapEntries entries;
    entries.fill(s_RemapNone);

    MarkRemapEntries(remap.low, remap.mid, s_RemapTop, entries);

    const bool bBottomColor = remap.high != s_RemapWithoutHigh;

    if (bBottomColor)
        MarkRemapEntries(remap.mid + 1, remap.high, s_RemapBottom, entries);

    return entries;
}

//The remap mask of a texture a player's colors remap: for every texel, row by row from the top row as the texture, the
//color that remaps its palette entry (see MakeRemapEntries).
static std::vector<std::uint8_t> MakeRemapMask(const GoldSrcRender::MDLTextureImage& image, const GoldSrcRender::MDLRemapTexture& remap)
{
    const auto entries = MakeRemapEntries(remap);

    std::vector<std::uint8_t> mask;
    mask.reserve(image.indices.size());

    for (const auto index : image.indices)
        mask.push_back(entries[index]);

    return mask;
}

//The remap record of a texture a player's colors remap: its entries as its name gives them, and its remap mask (see
//MakeRemapMask), embedded as a PNG image of one channel named after the texture.
static nlohmann::json MakeRemapRecord(const GoldSrcRender::MDLTextureImage& image, const GoldSrcRender::MDLRemapTexture& remap, const std::string& name, CGLTFDocumentBuilder& document)
{
    const auto mask = MakeRemapMask(image, remap);

    std::vector<std::uint8_t> png;

    if (!EncodePNG(mask.data(), image.width, image.height, s_RemapMaskChannels, png))
        throw std::runtime_error("the remap mask of texture " + name + " cannot be encoded");

    nlohmann::json record;
    record["low"]  = remap.low;
    record["mid"]  = remap.mid;
    record["high"] = remap.high;
    record["mask"] = document.AddPNGImage(name + s_RemapMaskSuffix, std::move(png));

    return record;
}

//A texture of a material: the glTF texture it samples (-1 for none, as for parallax and specular maps, which glTF has
//no slot for), its image (-1 for none), the extent in texels its image spans, by which GoldSrc normalizes the texel
//coordinates it samples the image at, and the offset it adds to those normalized coordinates, which picks a column of a
//"Packed_" texture (see SetPackedMaps). ddsImage is the DDS image of the same texels, -1 for none; a map with a texture
//names it there.
struct StudioMap
{
    int     texture{-1};
    int     image{-1};
    int     ddsImage{-1};
    Vector2 size;
    Vector2 offset;
};

//How a texture of the texture header is drawn: its flags, as the material file leaves them, its maps, and its base
//specular when the material file sets one. The primitives that draw it with its own material have TEXCOORD_0 normalized
//by the size of its base color map; every other map is sampled at those coordinates scaled to its own size. A glass
//texture (see IsStudioGlassTexture) has the base color factor its transmission tints light by (see MakeGlassMaterial).
//A chrome texture (see IsChromeMetalTexture) has the texture coordinates of the one texel whose color its metal takes (see
//MakeChromeMaterial).
//sheets counts the triangles that any skin family draws it on, once for each mesh (see CountSheetTriangles).
struct StudioTextureMaterial
{
    std::uint32_t                                  flags{};
    StudioMap                                      baseColor;
    StudioMap                                      normal;
    StudioMap                                      parallax;
    StudioMap                                      specular;
    bool                                           bBaseSpecular{};
    Vector2                                        baseSpecular;
    std::optional<std::array<double, RGBChannels>> glassTint;
    std::optional<Vector2>                         chromeTexcoord;
    int                                            material{-1};
    StudioSheetCount                               sheets;
};

//A copy of a texture's material that samples its maps at scaled texture coordinates (see ResolveFamilyMaterial): the
//texture, and the bits of the scale of s and t of its base color map.
struct ScaledMaterialKey
{
    std::uint32_t texture{};
    std::uint32_t scaleSBits{};
    std::uint32_t scaleTBits{};

    bool operator<(const ScaledMaterialKey& other) const
    {
        return std::tie(texture, scaleSBits, scaleTBits) < std::tie(other.texture, other.scaleSBits, other.scaleTBits);
    }
};

//An image encoded for the maps of a model (see AddFileDDSImage): the path it was read from and how it is encoded.
struct EncodedImageKey
{
    std::string      path;
    BC7EncodeOptions options;

    bool operator<(const EncodedImageKey& other) const
    {
        return std::tie(path, options.encoding, options.bMipmapped, options.bMasked) < std::tie(other.path, other.options.encoding, other.options.bMipmapped, other.options.bMasked);
    }
};

//How every texture of the texture header is drawn, in texture order, the textures' extras.goldsrc records, the copies
//of materials that sample their maps at scaled texture coordinates, the DDS images encoded, which textures naming the
//same file share, the samplers of mipmapped and unmipmapped images (-1 until added), and whether the model may have
//materials that occlude light with both faces (see IsPlayerBodyModel).
struct StudioMaterials
{
    std::vector<StudioTextureMaterial> textures;
    nlohmann::json                     records = nlohmann::json::array();
    std::map<ScaledMaterialKey, int>   scaledMaterials;
    std::map<EncodedImageKey, int>     encodedImages;
    int                                mipmappedSampler{-1};
    int                                unmipmappedSampler{-1};
    bool                               bPlayerBody{};
};

//The sampler of mipmapped or unmipmapped images, added the first time it is asked for. GoldSrc repeats studio textures
//and mipmaps them unless they have MDLTextureNoMips.
static int GetOrAddSampler(bool bMipmapped, CGLTFDocumentBuilder& document, StudioMaterials& materials)
{
    auto& sampler = bMipmapped ? materials.mipmappedSampler : materials.unmipmappedSampler;

    if (sampler < 0)
        sampler = document.AddSampler(TINYGLTF_TEXTURE_FILTER_LINEAR, bMipmapped ? TINYGLTF_TEXTURE_FILTER_LINEAR_MIPMAP_LINEAR : TINYGLTF_TEXTURE_FILTER_LINEAR, TINYGLTF_TEXTURE_WRAP_REPEAT, TINYGLTF_TEXTURE_WRAP_REPEAT);

    return sampler;
}

//An embedded image a map samples, with the extent in texels it spans (see StudioMap), whether it is mipmapped and its
//DDS image, -1 for none (see AddFileDDSImage).
struct StudioMapImage
{
    int     image{-1};
    Vector2 size;
    bool    bMipmapped{};
    int     ddsImage{-1};
};

//Embeds image as a PNG image named name. Returns its index.
static int AddRGBAImage(const DecodedImage& image, const std::string& name, CGLTFDocumentBuilder& document)
{
    std::vector<std::uint8_t> png;

    if (!EncodePNG(image.texels.data(), image.width, image.height, GoldSrcRender::RGBABytes, png))
        throw std::runtime_error("image " + name + " cannot be encoded");

    return document.AddPNGImage(name, std::move(png));
}

//glTF BLEND scales emission by coverage. The peak linear channel is the smallest coverage that can reproduce all
//three source channels with unit-range emission. Black contributes nothing. GoldSrc's additive blend ignores the
//source alpha except for the separate mask test. Keep the original image for extras and packed data maps.
static DecodedImage MakeAdditiveImage(const DecodedImage& source, bool bMasked)
{
    DecodedImage image = source;
    for (std::size_t i = 0; i < image.texels.size(); i += GoldSrcRender::RGBABytes)
    {
        auto* pColor = image.texels.data() + i;
        auto& alpha  = pColor[s_AlphaChannel];
        if (bMasked && alpha < s_AlphaCutoff * s_MaxChannelValue)
        {
            std::fill_n(pColor, GoldSrcRender::RGBABytes, 0);
            continue;
        }

        const auto peak     = *std::max_element(pColor, pColor + s_ColorChannels);
        const auto coverage = SRGBToLinear(static_cast<double>(peak) / s_MaxChannelValue);
        alpha               = static_cast<std::uint8_t>(std::lround(coverage * s_MaxChannelValue));

        //Black has no coverage to divide by, and a saturated peak leaves the color unchanged.
        const bool bNormalize = peak != 0 && peak != s_MaxChannelValue;
        if (bNormalize)
        {
            for (std::size_t channel = 0; channel < s_ColorChannels; ++channel)
            {
                const auto linear = SRGBToLinear(static_cast<double>(pColor[channel]) / s_MaxChannelValue);
                pColor[channel]   = static_cast<std::uint8_t>(std::lround(LinearToSRGB(linear / coverage) * s_MaxChannelValue));
            }
        }
    }

    return image;
}

//The map of an image that glTF has no texture slot for (see StudioMap).
static StudioMap MakeImageMap(const StudioMapImage& source)
{
    StudioMap map;
    map.image    = source.image;
    map.ddsImage = source.ddsImage;
    map.size     = source.size;

    return map;
}

//The map of an image that glTF samples, through a texture named name.
static StudioMap MakeTextureMap(const StudioMapImage& source, const std::string& name, CGLTFDocumentBuilder& document, StudioMaterials& materials)
{
    auto map    = MakeImageMap(source);
    map.texture = document.AddTexture(source.image, GetOrAddSampler(source.bMipmapped, document, materials), name);

    if (source.ddsImage >= 0)
        document.SetTextureDDS(map.texture, source.ddsImage);

    return map;
}

//The extent in texels a replacement image of replacementSize texels spans, for a texture of size texels and a replace
//scale (see GoldSrcRender::StudioMaterial::replaceScale): the replacement's size times a positive scale, the texture's
//size times the absolute value of a negative one, the texture's size for zero.
static float GetReplacedSize(float size, float replacementSize, float scale)
{
    if (scale > 0)
        return replacementSize * scale;

    if (scale < 0)
        return size * -scale;

    return size;
}

//Whether texture coordinates normalized by a replaced extent, and their ratios to those of the other maps, stay finite:
//texel coordinates are 16-bit numbers and images at most GoldSrcRender::MaxTextureDimension texels wide, so extents
//from its inverse to its square keep every such value far from the largest float. False for NaN.
constexpr float s_MinReplacedExtent = 1.0f / GoldSrcRender::MaxTextureDimension;
constexpr float s_MaxReplacedExtent = static_cast<float>(GoldSrcRender::MaxTextureDimension) * GoldSrcRender::MaxTextureDimension;

static bool IsUsableExtent(float extent)
{
    return extent >= s_MinReplacedExtent && extent <= s_MaxReplacedExtent;
}

//The material file's image of kind for a texture, null when none loaded.
static const StudioMaterialImageFile* FindFileImage(const StudioTextureMaterialFile& file, GoldSrcRender::StudioMaterialImage kind)
{
    const auto& image = file.images[static_cast<std::size_t>(kind)];

    return image ? &*image : nullptr;
}

//The suffixes of the names of the images a material file names, in StudioMaterialImage order.
constexpr const char* s_FileImageSuffixes[] = {"_replace", "_normal", "_parallax", "_specular"};
static_assert(std::size(s_FileImageSuffixes) == GoldSrcRender::StudioMaterialImageCount, "a suffix per image");

//The indices of the embedded images of a texture's material file, in StudioMaterialImage order, -1 for none.
using StudioFileImages = std::array<int, GoldSrcRender::StudioMaterialImageCount>;

//Embeds every image the material file loaded for a texture named name.
static StudioFileImages AddFileImages(const StudioTextureMaterialFile& file, const std::string& name, CGLTFDocumentBuilder& document)
{
    StudioFileImages images;
    images.fill(-1);

    for (std::size_t kind = 0; kind < images.size(); ++kind)
    {
        if (const auto& loaded = file.images[kind])
            images[kind] = AddRGBAImage(loaded->image, name + s_FileImageSuffixes[kind], document);
    }

    return images;
}

//extras.goldsrc record of what the material file sets for a texture it names: its flags, replace scale, base specular
//and the images, by key, with the path each was read from, decoded as Latin-1 and marked when it is not UTF-8.
static nlohmann::json MakeTextureFileRecord(const StudioTextureMaterialFile& file, const StudioFileImages& images)
{
    nlohmann::json record;
    record["flags"]        = file.flags;
    record["replaceScale"] = {file.replaceScale.x, file.replaceScale.y};

    if (file.bBaseSpecular)
        record["baseSpecular"] = {file.baseSpecular.x, file.baseSpecular.y};

    nlohmann::json imageRecords = nlohmann::json::object();

    for (std::size_t kind = 0; kind < images.size(); ++kind)
    {
        const auto& loaded = file.images[kind];

        if (!loaded)
            continue;

        bool           bLatin1{};
        nlohmann::json imageRecord;
        imageRecord["path"]  = MakeJSONString(loaded->path, bLatin1);
        imageRecord["image"] = images[kind];

        if (bLatin1)
            imageRecord["pathLatin1"] = true;

        imageRecords[StudioMaterialImageKeys[kind]] = std::move(imageRecord);
    }

    record["images"] = std::move(imageRecords);

    return record;
}

//What a texture's maps are made of (see AddTextureMaps): its index and entry of the texture header, what the material
//file sets for it, its own image decoded and embedded, the material file's images embedded, and its name.
struct StudioTextureSources
{
    std::uint32_t                    index{};
    const GoldSrcRender::MDLTexture* pTexture{};
    const StudioTextureMaterialFile* pFile{};
    const DecodedImage*              pOwnTexels{};
    int                              ownImage{-1};
    StudioFileImages                 fileImages{};
    std::string                      name;
};

//The image a texture's base color map samples: the material file's replacement, spanning the size its replace scale
//gives (see GetReplacedSize), else the texture's own image, mipmapped as the flags of its file say, since the engine
//uploads it before reading the material file. A replaced size that is no usable extent (see IsUsableExtent) is
//reported, and the replacement spans the texture's size.
static StudioMapImage GetBaseImage(const StudioTextureSources& sources, CConversionDiagnostics& diagnostics)
{
    const auto& texture = *sources.pTexture;
    const auto& file    = *sources.pFile;

    const Vector2 textureSize{static_cast<float>(texture.width), static_cast<float>(texture.height)};
    const auto*   pReplace = FindFileImage(file, GoldSrcRender::StudioMaterialImage::Replace);

    if (!pReplace)
        return {sources.ownImage, textureSize, !(texture.flags & GoldSrcRender::MDLTextureNoMips)};

    const auto&   replacement = pReplace->image;
    const Vector2 replacedSize{GetReplacedSize(textureSize.x, static_cast<float>(replacement.width), file.replaceScale.x), GetReplacedSize(textureSize.y, static_cast<float>(replacement.height), file.replaceScale.y)};

    StudioMapImage base{sources.fileImages[static_cast<std::size_t>(GoldSrcRender::StudioMaterialImage::Replace)], replacedSize, pReplace->bMipmap};

    if (!IsUsableExtent(replacedSize.x) || !IsUsableExtent(replacedSize.y))
    {
        diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::InvalidMaterialFile,
                           "texture " + std::to_string(sources.index) + ": its replace scale makes its replacement span " + std::to_string(replacedSize.x) + " x " + std::to_string(replacedSize.y) +
                               " texels, which leaves its texture coordinates no finite value; the replacement spans the texture's size");
        base.size = textureSize;
    }

    return base;
}

//Adds loaded, an image that is no DDS file, encoded as BC7 (see EncodeBC7DDS), as an external DDS image named name, the
//first time it is asked for with these options. Returns its index, -1 for a size that is not encoded (see
//IsBC7EncodedSize).
static int GetOrAddEncodedImage(const StudioMaterialImageFile& loaded, const BC7EncodeOptions& options, const std::string& name, CGLTFDocumentBuilder& document, StudioMaterials& materials)
{
    if (!IsBC7EncodedSize(loaded.image.width, loaded.image.height))
        return -1;

    const EncodedImageKey key{loaded.path, options};
    const auto            found = materials.encodedImages.find(key);

    if (found != materials.encodedImages.end())
        return found->second;

    const auto image = document.AddDDSImage(name, EncodeBC7DDS(loaded.image, options));
    materials.encodedImages.emplace(key, image);

    return image;
}

//Adds the material file's image of kind as an external DDS image read with encoding: a copy of a DDS file, any other
//image encoded, but for parallax maps, which no renderer is known to sample. bMasked tells that the image is drawn alpha
//tested. Returns its index, -1 when there is no image, the DDS file has no such copy (see MakeCompressedDDS) or the
//image is not encoded.
static int AddFileDDSImage(const StudioTextureSources& sources, GoldSrcRender::StudioMaterialImage kind, TextureEncoding encoding, bool bMasked, CGLTFDocumentBuilder& document, StudioMaterials& materials)
{
    const auto* pLoaded = FindFileImage(*sources.pFile, kind);

    if (!pLoaded)
        return -1;

    const auto name = sources.name + s_FileImageSuffixes[static_cast<std::size_t>(kind)];

    if (pLoaded->ddsFile.empty())
    {
        const bool bEncoded = kind != GoldSrcRender::StudioMaterialImage::Parallax;

        //Only the smaller levels of a masked image differ from those of another.
        const BC7EncodeOptions options{encoding, pLoaded->bMipmap, bMasked && pLoaded->bMipmap};

        return bEncoded ? GetOrAddEncodedImage(*pLoaded, options, name, document, materials) : -1;
    }

    std::vector<std::uint8_t> dds;

    if (!MakeCompressedDDS(pLoaded->ddsFile.data(), pLoaded->ddsFile.size(), encoding, dds))
        return -1;

    return document.AddDDSImage(name, std::move(dds));
}

//The texels of the image GetBaseImage picks: the material file's replacement, else the texture's own image.
static const DecodedImage& GetBaseTexels(const StudioTextureSources& sources)
{
    const auto* pReplace = FindFileImage(*sources.pFile, GoldSrcRender::StudioMaterialImage::Replace);

    return pReplace ? pReplace->image : *sources.pOwnTexels;
}

//The offset of column column of a "Packed_" texture of count columns: GoldSrc samples it at the texture coordinates
//plus column / count.
static Vector2 GetColumnOffset(std::int32_t column, std::uint32_t count)
{
    return {static_cast<float>(column) / static_cast<float>(count), 0};
}

//The names of the images of a "Packed_" texture, for diagnostics, in the order of the indices CheckPackedColumns reads.
constexpr const char* s_PackedImageNames[] = {"diffuse", "normal", "parallax", "specular"};

//Reports every image of a "Packed_" texture whose column is not below the count: GoldSrc samples it past the last
//column, where the repeating sampler wraps around to another one.
static void CheckPackedColumns(std::uint32_t index, const GoldSrcRender::MDLPackedTexture& packed, CConversionDiagnostics& diagnostics)
{
    const std::int32_t columns[] = {packed.diffuse, packed.normal, packed.parallax, packed.specular};
    static_assert(std::size(columns) == std::size(s_PackedImageNames), "a name per image");

    for (std::size_t i = 0; i < std::size(columns); ++i)
    {
        if (columns[i] >= static_cast<std::int32_t>(packed.count))
        {
            diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::InvalidPackedTexture,
                               "texture " + std::to_string(index) + ": its " + s_PackedImageNames[i] + " image is column " + std::to_string(columns[i]) + " of " + std::to_string(packed.count) +
                                   ", past the last one; it is sampled wrapped around, as GoldSrc samples it");
        }
    }
}

//The maps of a "Packed_" texture (see GoldSrcRender::MDLPackedTexture), whose base color image holds count columns
//side by side: GoldSrc samples the whole image at the texture coordinates plus column / count, so every map samples it
//offset to its column. The base color map samples the diffuse column, the first without one; the normal, parallax and
//specular columns replace the material file's images. The normal map samples source, the base color image before an
//additive conversion (see AddTextureMaps). The image stays whole, so that filtering and mipmapping match GoldSrc's,
//which samples across the columns' borders.
static void SetPackedMaps(const GoldSrcRender::MDLPackedTexture& packed, const StudioMapImage& base, const StudioMap& source, StudioTextureMaterial& textureMaterial)
{
    if (packed.diffuse >= 0)
        textureMaterial.baseColor.offset = GetColumnOffset(packed.diffuse, packed.count);

    //A map of the whole base color image, offset to column.
    const auto ColumnMap = [&](std::int32_t column, const StudioMap& map) {
        auto columnMap   = map;
        columnMap.offset = GetColumnOffset(column, packed.count);

        return columnMap;
    };

    if (packed.normal >= 0)
        textureMaterial.normal = ColumnMap(packed.normal, source);

    if (packed.parallax >= 0)
        textureMaterial.parallax = ColumnMap(packed.parallax, MakeImageMap(base));

    if (packed.specular >= 0)
        textureMaterial.specular = ColumnMap(packed.specular, MakeImageMap(base));
}

//extras.goldsrc record of a "Packed_" texture: its column count and the column of each image, -1 for none.
static nlohmann::json MakePackedRecord(const GoldSrcRender::MDLPackedTexture& packed)
{
    nlohmann::json record;
    record["count"]    = packed.count;
    record["diffuse"]  = packed.diffuse;
    record["normal"]   = packed.normal;
    record["parallax"] = packed.parallax;
    record["specular"] = packed.specular;

    return record;
}

//The maps of a texture of the texture header (see StudioTextureMaterial). The base color comes from the image
//GetBaseImage picks, converted for an additive texture (see MakeAdditiveImage); the other maps are the material file's
//images, spanning the size of the base color image, as GoldSrc samples them at the coordinates normalized by it. A
//"Packed_" texture's columns replace them (see SetPackedMaps), and its record tells its columns. A map also gets its
//image as a DDS file (see AddFileDDSImage), unless its texels are converted or it is one image of colors and data, as a
//"Packed_" texture's, which no DDS format reads both ways.
static void AddTextureMaps(const StudioTextureSources& sources, CGLTFDocumentBuilder& document, CConversionDiagnostics& diagnostics, StudioMaterials& materials, StudioTextureMaterial& textureMaterial, nlohmann::json& record)
{
    using GoldSrcRender::StudioMaterialImage;

    auto       base   = GetBaseImage(sources, diagnostics);
    const auto packed = GoldSrcRender::ParseMDLPackedTextureName(sources.pTexture->name);

    //The image the material file loaded for kind, spanning the base color image's size; none when it loaded none.
    const auto FindFileMapImage = [&](StudioMaterialImage kind) -> std::optional<StudioMapImage> {
        const auto* pLoaded = FindFileImage(*sources.pFile, kind);

        if (!pLoaded)
            return std::nullopt;

        //Glass has no maps (see MakeGlassMaterial).
        const bool bCopied  = !packed.count && !textureMaterial.glassTint;
        const auto ddsImage = !bCopied ? -1 : AddFileDDSImage(sources, kind, TextureEncoding::Linear, false, document, materials);

        return StudioMapImage{sources.fileImages[static_cast<std::size_t>(kind)], base.size, pLoaded->bMipmap, ddsImage};
    };

    //Glass does not add its color (see MakeGlassMaterial): its base color map stays the diffuse image it is tinted by.
    const bool bAdditive = (textureMaterial.flags & GoldSrcRender::MDLTextureAdditive) && !textureMaterial.glassTint;

    //Drawn alpha tested, neither blended nor as glass (see MakeTexturedMaterial).
    const bool bMasked = (textureMaterial.flags & GoldSrcRender::MDLTextureMasked) && !(textureMaterial.flags & GoldSrcRender::MDLTextureAlpha) && !textureMaterial.glassTint;

    if (!bAdditive && !packed.count)
        base.ddsImage = AddFileDDSImage(sources, StudioMaterialImage::Replace, TextureEncoding::SRGB, bMasked, document, materials);

    auto baseColorImage = base;
    if (bAdditive)
    {
        const auto additive  = MakeAdditiveImage(GetBaseTexels(sources), textureMaterial.flags & GoldSrcRender::MDLTextureMasked);
        baseColorImage.image = AddRGBAImage(additive, sources.name + s_AdditiveImageSuffix, document);
    }
    textureMaterial.baseColor = MakeTextureMap(baseColorImage, sources.name, document, materials);

    if (const auto normal = FindFileMapImage(StudioMaterialImage::Normal))
        textureMaterial.normal = MakeTextureMap(*normal, sources.name + s_FileImageSuffixes[static_cast<std::size_t>(StudioMaterialImage::Normal)], document, materials);

    if (const auto parallax = FindFileMapImage(StudioMaterialImage::Parallax))
        textureMaterial.parallax = MakeImageMap(*parallax);

    if (const auto specular = FindFileMapImage(StudioMaterialImage::Specular))
        textureMaterial.specular = MakeImageMap(*specular);

    if (packed.count)
    {
        CheckPackedColumns(sources.index, packed, diagnostics);

        //The normal column samples the image before the additive conversion, through a texture of its own.
        const bool bSeparateSource = bAdditive && packed.normal >= 0;
        const auto source          = bSeparateSource ? MakeTextureMap(base, sources.name + s_PackedSourceTextureSuffix, document, materials) : textureMaterial.baseColor;
        SetPackedMaps(packed, base, source, textureMaterial);

        record["packed"] = MakePackedRecord(packed);
    }
}

//The scale from texture coordinates normalized by texcoordSize to those of map.
static Vector2 GetMapScale(const StudioMap& map, const Vector2& texcoordSize)
{
    return {texcoordSize.x / map.size.x, texcoordSize.y / map.size.y};
}

static bool IsUnitScale(const Vector2& scale)
{
    return scale.x == s_UnitScale && scale.y == s_UnitScale;
}

static bool IsZeroOffset(const Vector2& offset)
{
    return offset.x == 0 && offset.y == 0;
}

//Samples the texture of extensions at its texture coordinates scaled by scale, then offset by offset, with
//KHR_texture_transform, unless the scale is 1 and the offset 0.
static void SetTextureTransform(const Vector2& scale, const Vector2& offset, tinygltf::ExtensionMap& extensions, tinygltf::Model& gltf)
{
    if (IsUnitScale(scale) && IsZeroOffset(offset))
        return;

    tinygltf::Value::Object transform;

    if (!IsUnitScale(scale))
        transform["scale"] = tinygltf::Value(tinygltf::Value::Array{tinygltf::Value(static_cast<double>(scale.x)), tinygltf::Value(static_cast<double>(scale.y))});

    if (!IsZeroOffset(offset))
        transform["offset"] = tinygltf::Value(tinygltf::Value::Array{tinygltf::Value(static_cast<double>(offset.x)), tinygltf::Value(static_cast<double>(offset.y))});

    extensions[s_TextureTransformExtension] = tinygltf::Value(std::move(transform));
    AddExtensionUsed(gltf, s_TextureTransformExtension);
}

//extras.goldsrc record of a parallax or specular map: its image, its DDS image if it has one, and the scale and then
//the offset of the texture coordinates it is sampled at.
static nlohmann::json MakeMapRecord(const StudioMap& map, const Vector2& texcoordSize)
{
    const auto scale = GetMapScale(map, texcoordSize);

    nlohmann::json record;
    record["image"]          = map.image;
    record["texcoordScale"]  = {scale.x, scale.y};
    record["texcoordOffset"] = {map.offset.x, map.offset.y};

    if (map.ddsImage >= 0)
        record["ddsImage"] = map.ddsImage;

    return record;
}

//The material of texture, drawn at texture coordinates normalized by texcoordSize: the base color and normal maps
//sampled at them scaled to their own sizes and offset (see SetTextureTransform). Fullbright and additive textures
//share the base color map with emission. Only additive derives coverage from RGB (see MakeAdditiveImage). Other
//textures with MDLTextureAlpha are blended by the alpha of their base color, as GoldSrc draws them, even when also
//masked, without a cutoff: the masked texels of their own image are transparent either way, though GoldSrc discards the
//alpha below its cutoff that a replacement or filtering gives, which BLEND keeps; other masked textures alpha tested;
//textures with MDLTextureDoubleFace double sided. Metallic 0, roughness 1 and no specular reflection (see
//DisableSpecularReflection), unless the texture has a base specular or a specular map; what glTF has no counterpart for is kept in extras.goldsrc.
static tinygltf::Material MakeTexturedMaterial(std::uint32_t texture, const StudioTextureMaterial& textureMaterial, const Vector2& texcoordSize, const std::string& name, tinygltf::Model& gltf)
{
    const auto& baseColor      = textureMaterial.baseColor;
    const auto  baseColorScale = GetMapScale(baseColor, texcoordSize);
    const bool  bFullbright    = textureMaterial.flags & GoldSrcRender::MDLTextureFullbright;
    const bool  bAdditive      = textureMaterial.flags & GoldSrcRender::MDLTextureAdditive;
    const bool  bAlpha         = textureMaterial.flags & GoldSrcRender::MDLTextureAlpha;
    const bool  bMasked        = textureMaterial.flags & GoldSrcRender::MDLTextureMasked;

    tinygltf::Material material;
    material.name                                        = name;
    material.pbrMetallicRoughness.baseColorTexture.index = baseColor.texture;
    material.pbrMetallicRoughness.metallicFactor         = 0;
    material.pbrMetallicRoughness.roughnessFactor        = 1;
    material.doubleSided                                 = textureMaterial.flags & GoldSrcRender::MDLTextureDoubleFace;

    SetTextureTransform(baseColorScale, baseColor.offset, material.pbrMetallicRoughness.baseColorTexture.extensions, gltf);

    if (textureMaterial.normal.texture >= 0)
    {
        material.normalTexture.index = textureMaterial.normal.texture;
        SetTextureTransform(GetMapScale(textureMaterial.normal, texcoordSize), textureMaterial.normal.offset, material.normalTexture.extensions, gltf);
    }

    if (bFullbright || bAdditive)
    {
        material.pbrMetallicRoughness.baseColorFactor = {0, 0, 0, 1};
        material.emissiveTexture                      = material.pbrMetallicRoughness.baseColorTexture;
        material.emissiveFactor                       = {1, 1, 1};

        if (bFullbright)
        {
            SetEmissiveStrength(material, s_FullbrightEmissiveStrength);
            AddExtensionUsed(gltf, EmissiveStrengthExtension);
        }
    }

    //A material file may ask for highlights, which glTF has no counterpart of: its material keeps glTF's reflection.
    const bool bSpecular = textureMaterial.bBaseSpecular || textureMaterial.specular.image >= 0;

    if (!bSpecular)
    {
        DisableSpecularReflection(material);
        AddExtensionUsed(gltf, SpecularExtension);
    }

    if (bAdditive || bAlpha)
    {
        material.alphaMode = "BLEND";
    }
    else if (bMasked)
    {
        material.alphaMode   = "MASK";
        material.alphaCutoff = s_AlphaCutoff;
    }

    nlohmann::json extras;
    auto&          goldsrc  = extras["goldsrc"];
    goldsrc["textureIndex"] = texture;
    goldsrc["flags"]        = textureMaterial.flags;

    if (!IsUnitScale(baseColorScale))
        goldsrc["texcoordScale"] = {baseColorScale.x, baseColorScale.y};

    if (!IsZeroOffset(baseColor.offset))
        goldsrc["texcoordOffset"] = {baseColor.offset.x, baseColor.offset.y};

    if (textureMaterial.bBaseSpecular)
        goldsrc["baseSpecular"] = {textureMaterial.baseSpecular.x, textureMaterial.baseSpecular.y};

    if (textureMaterial.parallax.image >= 0)
        goldsrc["parallaxMap"] = MakeMapRecord(textureMaterial.parallax, texcoordSize);

    if (textureMaterial.specular.image >= 0)
        goldsrc["specularMap"] = MakeMapRecord(textureMaterial.specular, texcoordSize);

    material.extras = ToGLTFValue(extras);

    return material;
}

//The material of a glass texture (see IsStudioGlassTexture): thin glass, which lets light through tinted by
//textureMaterial.glassTint (KHR_materials_transmission and KHR_materials_ior), smooth and without maps, double sided as
//the texture's flags say. Its extras name the glTF texture of its base color map (glassTexture), which it does not
//sample, and tell renderers to leave it out of shadow rays (occludesLights), as the glass of a map.
static tinygltf::Material MakeGlassMaterial(std::uint32_t texture, const StudioTextureMaterial& textureMaterial, const std::string& name, tinygltf::Model& gltf)
{
    const auto& tint = *textureMaterial.glassTint;

    tinygltf::Material material;
    material.name = name;
    material.pbrMetallicRoughness.baseColorFactor.assign(tint.begin(), tint.end());
    material.pbrMetallicRoughness.baseColorFactor.push_back(OpaqueBaseColorAlpha);
    material.pbrMetallicRoughness.metallicFactor  = 0;
    material.pbrMetallicRoughness.roughnessFactor = GlassRoughness;
    material.doubleSided                          = textureMaterial.flags & GoldSrcRender::MDLTextureDoubleFace;

    tinygltf::Value::Object transmission;
    transmission["transmissionFactor"]         = tinygltf::Value(static_cast<double>(GlassTransmission));
    material.extensions[TransmissionExtension] = tinygltf::Value(std::move(transmission));
    AddExtensionUsed(gltf, TransmissionExtension);

    tinygltf::Value::Object ior;
    ior["ior"]                        = tinygltf::Value(static_cast<double>(GlassIOR));
    material.extensions[IorExtension] = tinygltf::Value(std::move(ior));
    AddExtensionUsed(gltf, IorExtension);

    nlohmann::json extras;
    auto&          goldsrc    = extras["goldsrc"];
    goldsrc["textureIndex"]   = texture;
    goldsrc["flags"]          = textureMaterial.flags;
    goldsrc["glass"]          = true;
    goldsrc["glassTexture"]   = textureMaterial.baseColor.texture;
    goldsrc["occludesLights"] = false;

    material.extras = ToGLTFValue(extras);

    return material;
}

//The material of a chrome texture (see IsChromeMetalTexture): smooth metal of one color, which also emits a part of
//it where the texture is fullbright, as its surroundings may be dark. GoldSrc looks such a texture up by the normal, so the texture coordinates of its meshes mean nothing
//and the image holds a painted reflection, which takes the place of the scene's. Every vertex samples the texel at
//textureMaterial.chromeTexcoord instead, by a texture transform of scale 0. A renderer that replaces the image, as for the
//colors of a player, thus finds the replaced color there. Its extras tell renderers that it is chrome.
static tinygltf::Material MakeChromeMaterial(std::uint32_t texture, const StudioTextureMaterial& textureMaterial, const std::string& name, tinygltf::Model& gltf)
{
    tinygltf::Material material;
    material.name                                        = name;
    material.pbrMetallicRoughness.baseColorTexture.index = textureMaterial.baseColor.texture;
    material.pbrMetallicRoughness.metallicFactor         = s_ChromeMetallic;
    material.pbrMetallicRoughness.roughnessFactor        = s_ChromeRoughness;
    material.doubleSided                                 = textureMaterial.flags & GoldSrcRender::MDLTextureDoubleFace;

    SetTextureTransform({0, 0}, *textureMaterial.chromeTexcoord, material.pbrMetallicRoughness.baseColorTexture.extensions, gltf);

    if (textureMaterial.flags & GoldSrcRender::MDLTextureFullbright)
    {
        material.emissiveTexture = material.pbrMetallicRoughness.baseColorTexture;
        material.emissiveFactor  = {s_ChromeFullbrightEmission, s_ChromeFullbrightEmission, s_ChromeFullbrightEmission};
    }

    nlohmann::json extras;
    auto&          goldsrc  = extras["goldsrc"];
    goldsrc["textureIndex"] = texture;
    goldsrc["flags"]        = textureMaterial.flags;
    goldsrc["chrome"]       = true;

    material.extras = ToGLTFValue(extras);

    return material;
}

//The material of texture, drawn at texture coordinates normalized by texcoordSize: glass for a glass texture (see
//MakeGlassMaterial), metal for a chrome texture (see MakeChromeMaterial), else its maps (see MakeTexturedMaterial).
static tinygltf::Material MakeMaterial(std::uint32_t texture, const StudioTextureMaterial& textureMaterial, const Vector2& texcoordSize, const std::string& name, tinygltf::Model& gltf)
{
    if (textureMaterial.glassTint)
        return MakeGlassMaterial(texture, textureMaterial, name, gltf);

    if (textureMaterial.chromeTexcoord)
        return MakeChromeMaterial(texture, textureMaterial, name, gltf);

    return MakeTexturedMaterial(texture, textureMaterial, texcoordSize, name, gltf);
}

//Whether the texture textureName, drawn with flags, shows the reflections of glass: GoldSrc models paint them on a black
//texture named after the glass and add them to what lies behind. A fullbright one glows by itself, as the light of a
//lamp or a display does.
static bool IsGlassReflectionTexture(std::string_view textureName, std::uint32_t flags)
{
    const bool bAdditive   = flags & GoldSrcRender::MDLTextureAdditive;
    const bool bFullbright = flags & GoldSrcRender::MDLTextureFullbright;

    return bAdditive && !bFullbright && IsNamedAfterGlass(textureName);
}

//Whether the texture textureName, drawn with flags, is glass: its name, without the extension s_TextureNameExtension,
//is on glassTextures (see IsGlassTextureName) or it shows the reflections of glass (see IsGlassReflectionTexture), and
//it is not masked, as alpha testing cuts out the holes of a masked texture, which glass, drawn blended, would lose.
static bool IsStudioGlassTexture(const std::set<std::string>& glassTextures, std::string_view textureName, std::uint32_t flags)
{
    std::string_view name = textureName;

    if (HasExtensionIgnoringCase(name, s_TextureNameExtension))
        name.remove_suffix(s_TextureNameExtensionLength);

    const bool bMasked = flags & GoldSrcRender::MDLTextureMasked;
    const bool bGlass  = IsGlassTextureName(glassTextures, name) || IsGlassReflectionTexture(name, flags);

    return bGlass && !bMasked;
}

//The base color factor of the glass of a texture drawn with flags, whose base color image has texels: tinted by their
//average color, as light crossing a closed piece of glass takes that color (see MakeGlassTint). An additive texture is
//black where nothing covers what lies behind, so its color is no tint: its glass is clear.
static std::array<double, RGBChannels> MakeStudioGlassTint(const std::vector<std::uint8_t>& texels, std::uint32_t flags)
{
    if (flags & GoldSrcRender::MDLTextureAdditive)
        return MakeGlassTint(nullptr, MaxRenderAmount);

    const auto average = AverageLinearColor(texels);

    return MakeGlassTint(&average, MaxRenderAmount);
}

//Whether the texture of sources, drawn with flags, becomes metal: chrome that is neither blended, masked nor cel shaded, all
//of which need the texture's own look, and for which the material file gives neither an image nor a specular reflection, by
//which its author says what it looks like. A "Packed_" texture holds such images itself. The chrome of a glove is no metal (see
//IsNamedAfterGlove).
static bool IsChromeMetalTexture(const StudioTextureSources& sources, std::uint32_t flags)
{
    constexpr std::uint32_t s_OtherLooks = GoldSrcRender::MDLTextureAdditive | GoldSrcRender::MDLTextureAlpha | GoldSrcRender::MDLTextureMasked | GoldSrcRender::MDLTextureCelshade;

    const auto IsLoaded = [](int image) {
        return image >= 0;
    };

    const bool bChrome     = (flags & GoldSrcRender::MDLTextureChrome) && !(flags & s_OtherLooks);
    const bool bFileImages = std::any_of(sources.fileImages.begin(), sources.fileImages.end(), IsLoaded);
    const bool bPacked     = GoldSrcRender::ParseMDLPackedTextureName(sources.pTexture->name).count != 0;

    return bChrome && !bFileImages && !sources.pFile->bBaseSpecular && !bPacked && !IsNamedAfterGlove(sources.pTexture->name);
}

//The texel of image, that of texture, whose color the metal of a chrome texture takes (see FindChromeColorTexel): of those a
//player's colors remap when there are any, so that the metal shows these colors, else of the opaque ones. None for an image
//without either.
static std::optional<std::size_t> FindChromeTexel(const GoldSrcRender::MDLTexture& texture, const GoldSrcRender::MDLTextureImage& image)
{
    GoldSrcRender::MDLRemapTexture remap;

    if (GoldSrcRender::ResolveMDLRemapTexture(texture.name, remap))
    {
        const auto entries = MakeRemapEntries(remap);

        PaletteSelection remapped{};
        std::transform(entries.begin(), entries.end(), remapped.begin(), [](std::uint8_t color) { return color != s_RemapNone; });

        if (const auto texel = FindChromeColorTexel(image, remapped))
            return texel;
    }

    PaletteSelection opaque;
    opaque.fill(true);
    opaque[s_MaskedIndex] = !(texture.flags & GoldSrcRender::MDLTextureMasked);

    return FindChromeColorTexel(image, opaque);
}

//The texture coordinates of the center of that texel.
static std::optional<Vector2> FindChromeTexcoord(const GoldSrcRender::MDLTexture& texture, const GoldSrcRender::MDLTextureImage& image)
{
    const auto texel = FindChromeTexel(texture, image);

    if (!texel)
        return std::nullopt;

    const auto column = static_cast<float>(*texel % image.width);
    const auto row    = static_cast<float>(*texel / image.width);

    return Vector2{(column + s_TexelCenter) / static_cast<float>(image.width), (row + s_TexelCenter) / static_cast<float>(image.height)};
}

//A material per texture (see AddTextureMaps and MakeMaterial), drawn at texture coordinates normalized by the size of
//its base color map. The texture's own image is embedded as PNG whatever draws it, with the flags of its file, as the
//engine uploads it before the material file changes them. A glass texture (see IsStudioGlassTexture) becomes glass, its
//material's name the texture's with GlassMaterialSuffix appended, unless bExportGlass is false.
static void AddMaterials(const GoldSrcRender::MDLAssetView& asset, const MDLModel& model, const StudioMaterialFileData& materialFile, bool bExportGlass, const std::set<std::string>& glassTextures, CGLTFDocumentBuilder& document, CConversionDiagnostics& diagnostics, StudioMaterials& materials)
{
    auto& gltf = document.GetModel();

    for (std::uint32_t i = 0; i < model.textures.size(); ++i)
    {
        const auto& texture = model.textures[i];
        const auto& file    = materialFile.textures[i];

        GoldSrcRender::MDLTextureImage image;

        if (!GoldSrcRender::Succeeded(GoldSrcRender::ReadMDLTextureImage(asset, i, image)))
            throw std::runtime_error("texture " + std::to_string(i) + " of a validated model cannot be read");

        DecodedImage ownTexels;
        ownTexels.width  = image.width;
        ownTexels.height = image.height;
        ownTexels.texels = MakeTextureTexels(image, texture.flags & GoldSrcRender::MDLTextureMasked);

        nlohmann::json record;
        SetRecordName(record, texture.name, "texture " + std::to_string(i), diagnostics);

        StudioTextureSources sources;
        sources.index      = i;
        sources.pTexture   = &texture;
        sources.pFile      = &file;
        sources.pOwnTexels = &ownTexels;
        sources.name       = record["name"].get<std::string>();
        sources.ownImage   = AddRGBAImage(ownTexels, sources.name, document);
        sources.fileImages = AddFileImages(file, sources.name, document);

        if (file.bNamed)
            record["materialFile"] = MakeTextureFileRecord(file, sources.fileImages);

        StudioTextureMaterial textureMaterial;
        textureMaterial.flags         = file.flags;
        textureMaterial.bBaseSpecular = file.bBaseSpecular;
        textureMaterial.baseSpecular  = file.baseSpecular;

        auto materialName = sources.name;

        if (bExportGlass && IsStudioGlassTexture(glassTextures, texture.name, textureMaterial.flags))
        {
            textureMaterial.glassTint = MakeStudioGlassTint(GetBaseTexels(sources).texels, textureMaterial.flags);
            materialName += GlassMaterialSuffix;
        }
        else if (IsChromeMetalTexture(sources, textureMaterial.flags))
        {
            textureMaterial.chromeTexcoord = FindChromeTexcoord(texture, image);
        }

        AddTextureMaps(sources, document, diagnostics, materials, textureMaterial, record);

        gltf.materials.push_back(MakeMaterial(i, textureMaterial, textureMaterial.baseColor.size, materialName, gltf));
        textureMaterial.material = static_cast<int>(gltf.materials.size()) - 1;

        record["flags"]        = texture.flags;
        record["width"]        = texture.width;
        record["height"]       = texture.height;
        record["material"]     = textureMaterial.material;
        record["image"]        = sources.ownImage;
        record["texcoordSize"] = {textureMaterial.baseColor.size.x, textureMaterial.baseColor.size.y};

        GoldSrcRender::MDLRemapTexture remap;

        if (GoldSrcRender::ResolveMDLRemapTexture(texture.name, remap))
            record["remap"] = MakeRemapRecord(image, remap, sources.name, document);

        materials.textures.push_back(textureMaterial);
        materials.records.push_back(std::move(record));
    }
}

//A mesh of a submodel as a primitive: its index in the submodel and skin reference, the material of the texture the
//first skin family draws it with (-1 for none), the texture whose size normalizes its texture coordinates (see
//GoldSrcRender::FindMDLDrawnTexture, -1 for none), and its triangles over the submodel's vertices.
struct StudioPrimitive
{
    std::uint32_t              sourceMesh{};
    std::int32_t               skinRef{};
    int                        material{-1};
    std::int32_t               texcoordTexture{-1};
    std::vector<std::uint32_t> indices;
};

//The triangles of primitives over the positions of frames, each numbered by its primitive.
static std::vector<StudioOcclusionTriangle> CollectOcclusionTriangles(const std::vector<StudioPrimitive>& primitives, const GoldSrcRender::MDLSubmodelFrames& frames)
{
    std::vector<StudioOcclusionTriangle> triangles;

    for (std::size_t i = 0; i < primitives.size(); ++i)
    {
        const auto& indices = primitives[i].indices;

        for (std::size_t first = 0; first + s_TriangleVertices <= indices.size(); first += s_TriangleVertices)
        {
            StudioOcclusionTriangle triangle;
            triangle.draw = static_cast<std::uint32_t>(i);

            for (std::size_t j = 0; j < s_TriangleVertices; ++j)
                triangle.positions[j] = frames.vertices[indices[first + j]].position;

            triangles.push_back(triangle);
        }
    }

    return triangles;
}

//The families of the model's skin table. A header without skin references has no table, whatever family count it
//stores: GoldSrcRender::ValidateMDLFile leaves that count unbounded, and GoldSrc reads no family of it.
static std::uint32_t CountSkinFamilies(const MDLModel& model)
{
    return model.skinRefCount ? model.skinFamilyCount : 0;
}

//The bits of a float, which tell scales apart exactly (see ScaledMaterialKey).
static std::uint32_t FloatBits(float value)
{
    std::uint32_t bits{};
    std::memcpy(&bits, &value, sizeof(bits));

    return bits;
}

//The text of a size in texels of a scaled material's name: the shortest that reads back as the same float, an integer
//as an integer.
static std::string FormatSize(float size)
{
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::setprecision(std::numeric_limits<float>::max_digits10) << size;

    return stream.str();
}

//The material that draws texture at texture coordinates normalized by the base color size of texcoordTexture. GoldSrc
//normalizes a mesh's texel coordinates by the size of the texture it draws: when the sizes differ, the material is a
//copy of the texture's whose maps scale the coordinates by their ratio (see MakeMaterial), added once for each texture
//and scale and named after the size that normalizes them.
static int ResolveFamilyMaterial(std::uint32_t texture, std::uint32_t texcoordTexture, CGLTFDocumentBuilder& document, StudioMaterials& materials)
{
    const auto& textureMaterial = materials.textures[texture];
    const auto& texcoordSize    = materials.textures[texcoordTexture].baseColor.size;
    const auto  scale           = GetMapScale(textureMaterial.baseColor, texcoordSize);

    if (IsUnitScale(scale))
        return textureMaterial.material;

    const auto [found, bAdded] = materials.scaledMaterials.emplace(ScaledMaterialKey{texture, FloatBits(scale.x), FloatBits(scale.y)}, -1);

    if (bAdded)
    {
        auto&      gltf = document.GetModel();
        const auto name = gltf.materials[static_cast<std::size_t>(textureMaterial.material)].name + s_ScaledMaterialSeparator + FormatSize(texcoordSize.x) + s_SizeSeparator + FormatSize(texcoordSize.y);

        gltf.materials.push_back(MakeMaterial(texture, textureMaterial, texcoordSize, name, gltf));
        found->second = static_cast<int>(gltf.materials.size()) - 1;
    }

    return found->second;
}

//The skin families that draw a primitive with another material than its own, by material: variant f is skin family f
//(see AddSkinVariants). Families that draw its own material, and families that draw no texture for its mesh, which
//GoldSrc then leaves out, are left out: their variants keep the primitive's material, as glTF cannot leave a primitive
//out; extras.goldsrc.skinFamilies tells.
static std::map<int, std::vector<std::uint32_t>> CollectFamilyMaterials(const MDLModel& model, const StudioPrimitive& primitive, CGLTFDocumentBuilder& document, StudioMaterials& materials)
{
    std::map<int, std::vector<std::uint32_t>> skinsByMaterial;

    const auto families  = CountSkinFamilies(model);
    const bool bVariants = families >= s_MinVariantFamilies && primitive.texcoordTexture >= 0;

    if (bVariants)
    {
        const auto texcoordTexture = static_cast<std::uint32_t>(primitive.texcoordTexture);

        for (std::uint32_t skin = 0; skin < families; ++skin)
        {
            const auto texture  = GoldSrcRender::ResolveMDLTexture(model, skin, primitive.skinRef);
            const auto material = texture >= 0 ? ResolveFamilyMaterial(static_cast<std::uint32_t>(texture), texcoordTexture, document, materials) : primitive.material;

            if (material != primitive.material)
                skinsByMaterial[material].push_back(skin);
        }
    }

    return skinsByMaterial;
}

//The textures the skin families draw the mesh of skinRef with, each once.
static std::set<std::uint32_t> CollectFamilyTextures(const MDLModel& model, std::int32_t skinRef)
{
    std::set<std::uint32_t> textures;

    for (std::uint32_t skin = 0; skin < CountSkinFamilies(model); ++skin)
    {
        const auto texture = GoldSrcRender::ResolveMDLTexture(model, skin, skinRef);

        if (texture >= 0)
            textures.insert(static_cast<std::uint32_t>(texture));
    }

    return textures;
}

//Adds the triangles of primitives, those of one submodel, to the counts of the textures that draw them.
static void AddSheetCounts(const MDLModel& model, const std::vector<StudioPrimitive>& primitives, const GoldSrcRender::MDLSubmodelFrames& frames, StudioMaterials& materials)
{
    const auto counts = CountSheetTriangles(CollectOcclusionTriangles(primitives, frames), primitives.size());

    for (std::size_t i = 0; i < primitives.size(); ++i)
    {
        if (!counts[i].triangles)
            continue;

        for (const auto texture : CollectFamilyTextures(model, primitives[i].skinRef))
        {
            auto& sheets = materials.textures[texture].sheets;
            sheets.triangles += counts[i].triangles;
            sheets.sheetTriangles += counts[i].sheetTriangles;
        }
    }
}

//Whether the material of a texture is opaque and culls its back faces, which glass, blended, masked and double sided ones
//do not.
static bool IsOpaqueSingleSided(const StudioTextureMaterial& textureMaterial)
{
    constexpr auto s_OtherFlags = GoldSrcRender::MDLTextureAdditive | GoldSrcRender::MDLTextureAlpha | GoldSrcRender::MDLTextureMasked | GoldSrcRender::MDLTextureDoubleFace;

    return !textureMaterial.glassTint && !(textureMaterial.flags & s_OtherFlags);
}

static void SetDoubleSidedOcclusion(tinygltf::Material& material)
{
    auto& goldsrc = material.extras.Get<tinygltf::Value::Object>().at("goldsrc").Get<tinygltf::Value::Object>();

    goldsrc["doubleSidedOcclusion"] = tinygltf::Value(true);
}

//Marks the materials that occlude light with both faces, scaled copies included: the opaque, single sided ones of closed
//surfaces, once AddMeshes has counted their triangles.
static void MarkDoubleSidedOcclusion(const StudioMaterials& materials, tinygltf::Model& gltf)
{
    const auto IsMarked = [](const StudioTextureMaterial& textureMaterial) {
        return IsOpaqueSingleSided(textureMaterial) && IsClosedSurface(textureMaterial.sheets);
    };

    for (const auto& textureMaterial : materials.textures)
    {
        if (IsMarked(textureMaterial))
            SetDoubleSidedOcclusion(gltf.materials[static_cast<std::size_t>(textureMaterial.material)]);
    }

    for (const auto& [key, material] : materials.scaledMaterials)
    {
        if (IsMarked(materials.textures[key.texture]))
            SetDoubleSidedOcclusion(gltf.materials[static_cast<std::size_t>(material)]);
    }
}

//Writes the KHR_materials_variants mappings of a primitive: a mapping per material its families draw it with, other
//than its own (see CollectFamilyMaterials), none when there is none.
static void SetVariantMappings(const MDLModel& model, const StudioPrimitive& primitive, CGLTFDocumentBuilder& document, StudioMaterials& materials, tinygltf::Primitive& gltfPrimitive)
{
    const auto skinsByMaterial = CollectFamilyMaterials(model, primitive, document, materials);

    if (!skinsByMaterial.empty())
    {
        tinygltf::Value::Array mappings;

        for (const auto& [material, skins] : skinsByMaterial)
        {
            tinygltf::Value::Array variants;

            for (const auto skin : skins)
                variants.push_back(tinygltf::Value(static_cast<int>(skin)));

            tinygltf::Value::Object mapping;
            mapping["material"] = tinygltf::Value(material);
            mapping["variants"] = tinygltf::Value(std::move(variants));

            mappings.push_back(tinygltf::Value(std::move(mapping)));
        }

        tinygltf::Value::Object extension;
        extension["mappings"] = tinygltf::Value(std::move(mappings));

        gltfPrimitive.extensions[s_MaterialsVariantsExtension] = tinygltf::Value(std::move(extension));
    }
}

//The document's KHR_materials_variants: a variant per skin family, in family order, for a model with more than one.
static void AddSkinVariants(const MDLModel& model, tinygltf::Model& gltf)
{
    const auto families = CountSkinFamilies(model);

    if (families >= s_MinVariantFamilies)
    {
        tinygltf::Value::Array variants;

        for (std::uint32_t skin = 0; skin < families; ++skin)
        {
            tinygltf::Value::Object variant;
            variant["name"] = tinygltf::Value(s_VariantNamePrefix + std::to_string(skin));

            variants.push_back(tinygltf::Value(std::move(variant)));
        }

        tinygltf::Value::Object extension;
        extension["variants"] = tinygltf::Value(std::move(variants));

        gltf.extensions[s_MaterialsVariantsExtension] = tinygltf::Value(std::move(extension));
        AddExtensionUsed(gltf, s_MaterialsVariantsExtension);
    }
}

//What building the geometry found: points whose normals have no direction, and whether the vertex frames were built.
struct StudioGeometryCounts
{
    std::uint32_t                 zeroLengthNormals{};
    GoldSrcRender::MDLFrameStatus status{GoldSrcRender::MDLFrameStatus::Success};
};

static const char* GetStudioGeometryErrorMessage(GoldSrcRender::MDLFrameStatus status)
{
    using GoldSrcRender::MDLFrameStatus;
    switch (status)
    {
        case MDLFrameStatus::InvalidData:
            return "invalid geometry in the bind pose";
        case MDLFrameStatus::PositionOutOfRange:
            return "a source or inverse-bound position is too large to group for smoothing";
        case MDLFrameStatus::TooManyVertices:
            return "splitting tangent seams exceeds the vertex count";
        case MDLFrameStatus::Success:
            break;
    }
    return "";
}

//The indices of count corners of frames from first on, for a glTF primitive. GoldSrc draws studio models culling
//counterclockwise triangles, so the front faces of its triangle commands are clockwise; glTF's are counterclockwise,
//and every triangle has its last two points swapped.
static std::vector<std::uint32_t> MakeGLTFPrimitiveIndices(
    const GoldSrcRender::MDLSubmodelFrames& frames,
    std::size_t                             first,
    std::size_t                             count)
{
    const auto                 begin = frames.indices.begin() + first;
    std::vector<std::uint32_t> indices(begin, begin + count);
    for (std::size_t i = 0; i < count; i += s_TriangleVertices)
        std::swap(indices[i + 1], indices[i + 2]);

    return indices;
}

//The accessors every primitive of a submodel shares.
struct StudioAttributeAccessors
{
    int position{};
    int normal{};
    int smoothNormal{};
    int tangent{};
    int texcoord{};
    int joints{};
    int weights{};
    int bones{};
    int texelTexcoord{};
};

//Writes the vertices of a submodel. JOINTS_0 holds the skin joint of the position's bone, which is its bone index:
//the skin's joints are the bones in file order (see AddSkeleton). GoldSrcRigid skinning gives it the whole weight.
static StudioAttributeAccessors AddVertexAccessors(const std::vector<GoldSrcRender::MDLFrameVertex>& vertices, CGLTFDocumentBuilder& document)
{
    std::vector<Vector3>                                positions;
    std::vector<Vector3>                                normals;
    std::vector<Vector3>                                smoothNormals;
    std::vector<std::array<float, s_TangentComponents>> tangents;
    std::vector<Vector2>                                texcoords;
    std::vector<Vector2>                                texelTexcoords;

    std::vector<std::array<std::uint8_t, s_InfluenceComponents>> joints;
    std::vector<std::array<float, s_InfluenceComponents>>        weights;
    std::vector<std::array<std::uint8_t, s_InfluenceComponents>> bones;

    for (const auto& vertex : vertices)
    {
        positions.push_back(vertex.position);
        normals.push_back(vertex.normal);
        smoothNormals.push_back(vertex.smoothNormal);
        tangents.push_back({vertex.tangent.x, vertex.tangent.y, vertex.tangent.z, vertex.handedness});
        texcoords.push_back(vertex.texcoord);
        texelTexcoords.push_back(vertex.texelTexcoord);
        joints.push_back({vertex.positionBone, 0, 0, 0});
        weights.push_back(s_RigidWeights);
        bones.push_back({vertex.positionBone, vertex.normalBone, 0, 0});
    }

    StudioAttributeAccessors accessors;
    accessors.position      = document.AddVec3Accessor(positions, true);
    accessors.normal        = document.AddVec3Accessor(normals, false);
    accessors.smoothNormal  = document.AddVec3Accessor(smoothNormals, false);
    accessors.tangent       = document.AddAccessor(tangents.data(), tangents.size(), sizeof(tangents[0]), TINYGLTF_COMPONENT_TYPE_FLOAT, TINYGLTF_TYPE_VEC4, TINYGLTF_TARGET_ARRAY_BUFFER);
    accessors.texcoord      = document.AddVec2Accessor(texcoords);
    accessors.joints        = document.AddAccessor(joints.data(), joints.size(), sizeof(joints[0]), TINYGLTF_COMPONENT_TYPE_UNSIGNED_BYTE, TINYGLTF_TYPE_VEC4, TINYGLTF_TARGET_ARRAY_BUFFER);
    accessors.weights       = document.AddAccessor(weights.data(), weights.size(), sizeof(weights[0]), TINYGLTF_COMPONENT_TYPE_FLOAT, TINYGLTF_TYPE_VEC4, TINYGLTF_TARGET_ARRAY_BUFFER);
    accessors.bones         = document.AddAccessor(bones.data(), bones.size(), sizeof(bones[0]), TINYGLTF_COMPONENT_TYPE_UNSIGNED_BYTE, TINYGLTF_TYPE_VEC4, TINYGLTF_TARGET_ARRAY_BUFFER);
    accessors.texelTexcoord = document.AddVec2Accessor(texelTexcoords);

    return accessors;
}

//What the document holds of the model's bodyparts: every submodel's mesh and node, -1 for a submodel without triangles,
//and the extras.goldsrc records of the bodyparts, whose indices of nothing are -1 too.
struct StudioSubmodelMeshes
{
    std::vector<int> meshes;
    std::vector<int> nodes;
    nlohmann::json   bodyParts = nlohmann::json::array();
};

//A mesh per submodel with triangles, a primitive per mesh of it with triangles (in file order, none merged, so that
//every primitive keeps its mesh's skin reference), over vertices the primitives share.
static StudioSubmodelMeshes AddMeshes(const MDLModel& model, const MDLSkeleton& skeleton, StudioMaterials& materials, CGLTFDocumentBuilder& document, CConversionDiagnostics& diagnostics, MDLConversionStatistics& statistics, StudioGeometryCounts& counts)
{
    auto& gltf = document.GetModel();

    StudioSubmodelMeshes result;

    GoldSrcRender::MDLBindPose pose;
    counts.status = BuildMDLBindPose(model, skeleton, pose);
    if (counts.status != GoldSrcRender::MDLFrameStatus::Success)
        return result;
    counts.zeroLengthNormals = pose.zeroLengthNormals;

    for (std::uint32_t part = 0; part < model.bodyParts.size(); ++part)
    {
        const auto& bodyPart = model.bodyParts[part];

        nlohmann::json bodyPartRecord;
        SetRecordName(bodyPartRecord, bodyPart.name, "bodypart " + std::to_string(part), diagnostics);
        bodyPartRecord["base"]      = bodyPart.base;
        bodyPartRecord["submodels"] = nlohmann::json::array();

        for (std::uint32_t j = 0; j < bodyPart.submodelCount; ++j)
        {
            const auto  submodelIndex = bodyPart.firstSubmodel + j;
            const auto& submodel      = model.submodels[submodelIndex];

            std::vector<StudioPrimitive> primitives;
            std::vector<Vector2>         textureSizes;

            for (std::uint32_t k = 0; k < submodel.meshCount; ++k)
            {
                const auto& mesh    = model.meshes[submodel.firstMesh + k];
                const auto  texture = GoldSrcRender::FindMDLDrawnTexture(model, mesh.skinref);

                StudioPrimitive primitive;
                primitive.sourceMesh      = k;
                primitive.skinRef         = mesh.skinref;
                primitive.texcoordTexture = texture;

                const auto defaultTexture = GoldSrcRender::ResolveMDLTexture(model, 0, mesh.skinref);

                if (defaultTexture >= 0)
                    primitive.material = materials.textures[static_cast<std::size_t>(defaultTexture)].material;

                if (texture < 0 && mesh.indexCount)
                {
                    ++statistics.undrawnMeshCount;
                    diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::UndrawnMesh, "bodypart " + std::to_string(part) + " submodel " + std::to_string(j) + " mesh " + std::to_string(k) + ": skin reference " + std::to_string(mesh.skinref) + " names no texture");
                }

                textureSizes.push_back(texture >= 0 ? materials.textures[static_cast<std::size_t>(texture)].baseColor.size : GoldSrcRender::MDLUnscaledTextureSize);
                primitives.push_back(std::move(primitive));
            }

            GoldSrcRender::MDLSubmodelFrames frames;
            counts.status = BuildMDLSubmodelFrames(model, submodel, pose, textureSizes, statistics.vertexCount, frames);
            if (counts.status != GoldSrcRender::MDLFrameStatus::Success)
                return result;

            statistics.meshCount += submodel.meshCount;

            nlohmann::json submodelRecord;
            SetRecordName(submodelRecord, submodel.name, "bodypart " + std::to_string(part) + " submodel " + std::to_string(j), diagnostics);

            nlohmann::json primitiveRecords = nlohmann::json::array();

            tinygltf::Mesh gltfMesh;
            gltfMesh.name = submodelRecord["name"].get<std::string>();

            const bool bTriangles = !frames.indices.empty();
            const auto accessors  = bTriangles ? AddVertexAccessors(frames.vertices, document) : StudioAttributeAccessors();
            const auto vertices   = static_cast<std::uint32_t>(frames.vertices.size());

            std::size_t first = 0;
            for (auto& primitive : primitives)
            {
                const auto& mesh  = model.meshes[submodel.firstMesh + primitive.sourceMesh];
                const auto  count = mesh.indexCount;
                primitive.indices = MakeGLTFPrimitiveIndices(frames, first, count);
                first += count;

                nlohmann::json record;
                record["sourceMesh"] = primitive.sourceMesh;
                record["skinRef"]    = primitive.skinRef;
                record["primitive"]  = -1;

                if (mesh.bOutlineShell)
                    record["outlineShell"] = true;

                if (!primitive.indices.empty())
                {
                    tinygltf::Primitive gltfPrimitive;
                    gltfPrimitive.mode                                 = TINYGLTF_MODE_TRIANGLES;
                    gltfPrimitive.material                             = primitive.material;
                    gltfPrimitive.indices                              = document.AddIndexAccessor(primitive.indices, vertices);
                    gltfPrimitive.attributes["POSITION"]               = accessors.position;
                    gltfPrimitive.attributes["NORMAL"]                 = accessors.normal;
                    gltfPrimitive.attributes["TANGENT"]                = accessors.tangent;
                    gltfPrimitive.attributes[s_SmoothNormalAttribute]  = accessors.smoothNormal;
                    gltfPrimitive.attributes["TEXCOORD_0"]             = accessors.texcoord;
                    gltfPrimitive.attributes["JOINTS_0"]               = accessors.joints;
                    gltfPrimitive.attributes["WEIGHTS_0"]              = accessors.weights;
                    gltfPrimitive.attributes[s_BonesAttribute]         = accessors.bones;
                    gltfPrimitive.attributes[s_TexelTexcoordAttribute] = accessors.texelTexcoord;

                    SetVariantMappings(model, primitive, document, materials, gltfPrimitive);

                    record["primitive"] = gltfMesh.primitives.size();
                    statistics.triangleCount += static_cast<std::uint32_t>(primitive.indices.size() / s_TriangleVertices);

                    gltfMesh.primitives.push_back(std::move(gltfPrimitive));
                }

                primitiveRecords.push_back(std::move(record));
            }

            if (materials.bPlayerBody)
                AddSheetCounts(model, primitives, frames, materials);

            int meshIndex{-1};

            if (bTriangles)
            {
                statistics.vertexCount += vertices;
                statistics.primitiveCount += static_cast<std::uint32_t>(gltfMesh.primitives.size());

                gltf.meshes.push_back(std::move(gltfMesh));
                meshIndex = static_cast<int>(gltf.meshes.size()) - 1;
            }
            else
                ++statistics.emptySubmodelCount;

            submodelRecord["mesh"]       = meshIndex;
            submodelRecord["node"]       = -1;
            submodelRecord["primitives"] = std::move(primitiveRecords);

            bodyPartRecord["submodels"].push_back(std::move(submodelRecord));
            result.meshes.push_back(meshIndex);
        }

        result.bodyParts.push_back(std::move(bodyPartRecord));
    }

    if (counts.zeroLengthNormals)
        diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::ZeroLengthNormal, std::to_string(counts.zeroLengthNormals) + " points have normals without direction, written as the model's up axis");

    return result;
}

static int AddNode(tinygltf::Model& gltf, tinygltf::Node&& node)
{
    gltf.nodes.push_back(std::move(node));

    return static_cast<int>(gltf.nodes.size()) - 1;
}

static void SetNodeRotation(tinygltf::Node& node, const Quaternion& rotation)
{
    if (!IsIdentityRotation(rotation))
        node.rotation = {rotation.x, rotation.y, rotation.z, rotation.w};
}

//The skeleton's nodes and records: Studio_Root, which turns GoldSrc coordinates into glTF's and scales them, holds the
//root bones; every bone's node is a child of its parent's, with the bone's default position and rotation. Returns the
//node of every bone, in bone order.
static std::vector<int> AddSkeletonNodes(const MDLSkeleton& skeleton, float scaleFactor, tinygltf::Model& gltf, int& rootNode)
{
    tinygltf::Node root;
    root.name = s_RootNodeName;
    SetNodeRotation(root, MakeGoldSrcToGLTFRotation());

    if (scaleFactor != s_UnitScale)
        root.scale = {scaleFactor, scaleFactor, scaleFactor};

    rootNode = AddNode(gltf, std::move(root));

    std::vector<int> boneNodes;

    for (const auto& bone : skeleton.bones)
    {
        bool bLatin1{};

        tinygltf::Node node;
        node.name = MakeJSONString(bone.name, bLatin1);
        SetNodeRotation(node, MakeStudioBoneRotation(bone.rotation));

        if (bone.position.x != 0 || bone.position.y != 0 || bone.position.z != 0)
            node.translation = {bone.position.x, bone.position.y, bone.position.z};

        boneNodes.push_back(AddNode(gltf, std::move(node)));

        //Parents come before their children (see GoldSrcRender::BuildMDLSkeleton).
        const auto parent = bone.parent < 0 ? rootNode : boneNodes[static_cast<std::size_t>(bone.parent)];

        gltf.nodes[static_cast<std::size_t>(parent)].children.push_back(boneNodes.back());
    }

    return boneNodes;
}

//The skin of every submodel node: the bones' nodes as joints, in bone order, and their inverse bind matrices.
static int AddSkin(const MDLSkeleton& skeleton, const std::vector<int>& boneNodes, int rootNode, CGLTFDocumentBuilder& document)
{
    std::vector<std::array<float, s_MatrixElements>> inverseBindMatrices;

    for (const auto& bone : skeleton.bones)
    {
        std::array<float, s_MatrixElements> matrix{};

        for (std::size_t row = 0; row < s_MatrixDimension; ++row)
        {
            for (std::size_t column = 0; column < s_MatrixDimension; ++column)
                matrix[column * s_MatrixDimension + row] = bone.inverseBindMatrix.values[row * s_MatrixDimension + column];
        }

        inverseBindMatrices.push_back(matrix);
    }

    tinygltf::Skin skin;
    skin.name                = s_SkinName;
    skin.skeleton            = rootNode;
    skin.joints              = boneNodes;
    skin.inverseBindMatrices = document.AddAccessor(inverseBindMatrices.data(), inverseBindMatrices.size(), sizeof(inverseBindMatrices[0]), TINYGLTF_COMPONENT_TYPE_FLOAT, TINYGLTF_TYPE_MAT4, 0);

    auto& gltf = document.GetModel();
    gltf.skins.push_back(std::move(skin));

    return static_cast<int>(gltf.skins.size()) - 1;
}

//extras.goldsrc records of the bones: name, parent and flags as the file stores them, node and skin joint.
static nlohmann::json MakeBoneRecords(const MDLSkeleton& skeleton, const std::vector<int>& boneNodes, CConversionDiagnostics& diagnostics)
{
    auto bones = nlohmann::json::array();

    for (std::size_t i = 0; i < skeleton.bones.size(); ++i)
    {
        const auto& bone = skeleton.bones[i];

        nlohmann::json record;
        SetRecordName(record, bone.name, "bone " + std::to_string(i), diagnostics);
        record["parent"] = bone.parent;
        record["flags"]  = bone.flags;
        record["node"]   = boneNodes[i];
        record["joint"]  = i;

        bones.push_back(std::move(record));
    }

    return bones;
}

//A node per submodel mesh, a scene root as glTF requires of skinned mesh nodes, and the scenes: Default with each
//bodypart's first submodel, which body 0 selects, and AllVariants with every submodel; both hold Studio_Root.
static void AddSubmodelNodes(const MDLModel& model, int skin, int rootNode, StudioSubmodelMeshes& meshes, tinygltf::Model& gltf)
{
    tinygltf::Scene defaultScene;
    defaultScene.name  = s_DefaultSceneName;
    defaultScene.nodes = {rootNode};

    tinygltf::Scene allVariants;
    allVariants.name  = s_AllVariantsSceneName;
    allVariants.nodes = {rootNode};

    std::size_t submodel{};

    for (std::size_t part = 0; part < model.bodyParts.size(); ++part)
    {
        for (std::uint32_t j = 0; j < model.bodyParts[part].submodelCount; ++j, ++submodel)
        {
            const auto mesh = meshes.meshes[submodel];
            auto       node = -1;

            if (mesh >= 0)
            {
                tinygltf::Node meshNode;
                meshNode.name = gltf.meshes[static_cast<std::size_t>(mesh)].name;
                meshNode.mesh = mesh;
                meshNode.skin = skin;

                node = AddNode(gltf, std::move(meshNode));

                allVariants.nodes.push_back(node);

                if (j == 0)
                    defaultScene.nodes.push_back(node);
            }

            meshes.nodes.push_back(node);
            meshes.bodyParts[part]["submodels"][j]["node"] = node;
        }
    }

    gltf.scenes       = {std::move(defaultScene), std::move(allVariants)};
    gltf.defaultScene = s_DefaultScene;
}

//The skin families as the texture header stores them: lists of skinRefCount texture indices (see CountSkinFamilies).
static nlohmann::json MakeSkinFamilies(const MDLModel& model)
{
    auto families = nlohmann::json::array();

    for (std::uint32_t family = 0; family < CountSkinFamilies(model); ++family)
    {
        const auto first = model.skinRefs.begin() + std::size_t(family) * model.skinRefCount;

        families.push_back(std::vector<std::int16_t>(first, first + model.skinRefCount));
    }

    return families;
}

//The SHA-256 digests that identify a package's sources and render asset (empty for a texture model or material file the
//request has not), and its cache key.
struct StudioDigests
{
    std::string source;
    std::string textureModel;
    std::string materialFile;
    std::string skeletonSignature;
    std::string renderAsset;
    std::string cacheKey;
};

//The files the material file's images were looked up in, in the order asked for: path, decoded as Latin-1 and marked
//when it is not UTF-8, and SHA-256, null for a file the reader did not have.
static nlohmann::json MakeDependencyRecords(const std::vector<StudioMaterialDependency>& dependencies)
{
    auto records = nlohmann::json::array();

    for (const auto& dependency : dependencies)
    {
        nlohmann::json record;
        bool           bLatin1{};
        record["path"]   = MakeJSONString(dependency.path, bLatin1);
        record["sha256"] = dependency.sha256.empty() ? nlohmann::json(nullptr) : nlohmann::json(dependency.sha256);

        if (bLatin1)
            record["pathLatin1"] = true;

        records.push_back(std::move(record));
    }

    return records;
}

//What the cache key appends to the digest of an image file that does not decode.
constexpr char s_UndecodableMark[] = "!";

//The digest of the files the material file's images were looked up in, for the cache key: for each, the length of its
//path, its path and its SHA-256, empty for a missing file and marked for one that does not decode, separated so that no
//two lists give the same bytes.
static std::string HashDependencies(const std::vector<StudioMaterialDependency>& dependencies)
{
    std::string bytes;

    for (const auto& dependency : dependencies)
        bytes += std::to_string(dependency.path.size()) + ":" + dependency.path + ":" + dependency.sha256 + (dependency.bUndecodable ? s_UndecodableMark : "") + ";";

    return HashBytes(bytes.data(), bytes.size());
}

//What the cache key holds for the digest of an optional file the request does not have.
constexpr char s_NoFileDigest[] = "none";

static std::string GetDigestOrNone(const std::string& digest)
{
    return digest.empty() ? std::string(s_NoFileDigest) : digest;
}

//The cache key of a package (docs/GoldSrcStudioExtrasSchema.md, "Manifest"): the digests of its source files, the
//versions of the converter and schema, the scale, the source model path, the files the material file's images were
//looked up in and the glass the options export: the glass texture list's key (MakeGlassTexturesKey), or NoGlassKey
//without.
static std::string MakeStudioCacheKey(const StudioDigests& digests, const MDLConversionOptions& options, const StudioPackagePaths& paths, const std::vector<StudioMaterialDependency>& dependencies, const std::set<std::string>& glassTextures)
{
    const auto glassKey = MakeGlassKey(options.bExportGlass, glassTextures);

    return "mdl:" + digests.source + ":" + GetDigestOrNone(digests.textureModel) + ":converter" + std::to_string(StudioConverterVersion) + ":schema" + std::to_string(StudioExtrasSchemaVersion) +
        ":scale=" + MakeFloatBitsKey(options.scaleFactor) + ":source=" + HashBytes(paths.sourceModel.data(), paths.sourceModel.size()) + ":material=" + GetDigestOrNone(digests.materialFile) +
        ":images=" + HashDependencies(dependencies) + ":glass=" + glassKey;
}

//Whether shading sets parameter param (see GoldSrcRender::StudioShadingOverrides::mask).
static bool SetsShadingParam(const GoldSrcRender::StudioShadingOverrides& shading, GoldSrcRender::StudioShadingParam param)
{
    return shading.mask & (1u << static_cast<std::uint32_t>(param));
}

//What the material file sets on the model besides its textures (docs/GoldSrcStudioExtrasSchema.md, "materialFile"):
//its digest, whether it applied, and then the model flags it adds, the flags of every bone and the shading parameters
//it sets, by their keys.
static nlohmann::json MakeMaterialFileRecord(const StudioMaterialFileData& materialFile)
{
    nlohmann::json record;
    record["hash"]    = materialFile.hash;
    record["applied"] = materialFile.bApplied;

    if (materialFile.bApplied)
    {
        nlohmann::json shading = nlohmann::json::object();

        for (const auto& key : GoldSrcRender::StudioShadingKeys)
        {
            if (!SetsShadingParam(materialFile.shading, key.param))
                continue;

            std::array<float, GoldSrcRender::StudioMaterialMaxValues> values{};
            GoldSrcRender::GetStudioShadingParam(materialFile.shading.values, key.param, values.data());

            shading[key.szKey] = std::vector<float>(values.begin(), values.begin() + key.valueCount);
        }

        record["extraModelFlags"] = materialFile.extraModelFlags;
        record["boneFlags"]       = materialFile.boneFlags;
        record["shading"]         = std::move(shading);
    }

    return record;
}

//The manifest's record of each external image: its path, relative to the manifest's directory as renderAsset, and its
//digest.
static nlohmann::json MakeExternalImageRecords(const StudioPackagePaths& paths, const std::vector<OutputFile>& externalImages)
{
    auto records = nlohmann::json::array();

    for (const auto& image : externalImages)
    {
        nlohmann::json record;
        record["path"]   = GetDirectoryPrefix(paths.renderAsset) + image.relativePath;
        record["sha256"] = HashBytes(image.bytes.data(), image.bytes.size());

        records.push_back(std::move(record));
    }

    return records;
}

//The package manifest (docs/GoldSrcStudioExtrasSchema.md, "Manifest"): the package's identity, sources, render asset
//and the digests that tie them together, the external images of the render asset among them.
static nlohmann::json MakeStudioManifest(const StudioPackagePaths& paths, const MDLConversionOptions& options, const StudioDigests& digests, const std::vector<StudioMaterialDependency>& dependencies, const std::vector<OutputFile>& externalImages)
{
    nlohmann::json manifest;
    manifest["schemaVersion"]             = StudioManifestSchemaVersion;
    manifest["assetType"]                 = s_AssetType;
    manifest["sourceModel"]               = paths.sourceModel;
    manifest["renderAsset"]               = paths.renderAsset;
    manifest["animationSource"]           = s_AnimationSource;
    manifest["coordinateSystem"]          = s_CoordinateSystem;
    manifest["unitScale"]                 = options.scaleFactor;
    manifest["skeletonSignature"]         = digests.skeletonSignature;
    manifest["sourceMDLSHA256"]           = digests.source;
    manifest["sourceTextureMDLSHA256"]    = digests.textureModel.empty() ? nlohmann::json(nullptr) : nlohmann::json(digests.textureModel);
    manifest["materialFileSHA256"]        = digests.materialFile.empty() ? nlohmann::json(nullptr) : nlohmann::json(digests.materialFile);
    manifest["materialDependencies"]      = MakeDependencyRecords(dependencies);
    manifest["converterVersion"]          = StudioConverterVersion;
    manifest["studioExtrasSchemaVersion"] = StudioExtrasSchemaVersion;
    manifest["renderAssetSHA256"]         = digests.renderAsset;
    manifest["externalImages"]            = MakeExternalImageRecords(paths, externalImages);
    manifest["cacheKey"]                  = digests.cacheKey;

    return manifest;
}

//What a studio model conversion reads before it builds the package: the package's paths, the model with its texture
//model, its skeleton, what its material file sets, the glass texture names of the request's list (ParseGlassTextureList)
//and the digests that make the cache key. asset names paths' source model, so a StudioSources is filled in place and
//not moved.
struct StudioSources
{
    StudioPackagePaths          paths;
    GoldSrcRender::MDLAssetView asset;
    MDLModel                    model;
    MDLSkeleton                 skeleton;
    StudioMaterialFileData      materialFile;
    //The glass texture names (see IsStudioGlassTexture), none when the options export no glass.
    std::set<std::string> glassTextures;
    StudioDigests         digests;
};

//Checks request and reads its files into sources, up to the cache key, failing result as ConvertMDL fails on the same
//request. The output sink, which only the conversion uses, is not checked.
template <typename Summary>
static void PrepareStudioSources(const MDLConversionRequestView& request, CConversionDiagnostics& diagnostics, Summary& result, StudioSources& sources)
{
    std::string error;

    if (!ValidateOptions(request.options, error))
        return Fail(result, ConversionError::InvalidRequest, error);

    if (!request.pModelFile || !request.modelFileBytes)
        return Fail(result, ConversionError::InvalidRequest, "the request has no studio model");

    if (!request.pTextureModelFile != !request.textureModelFileBytes)
        return Fail(result, ConversionError::InvalidRequest, "the texture model has no bytes or no data");

    if (!request.pMaterialFile != !request.materialFileBytes)
        return Fail(result, ConversionError::InvalidRequest, "the material file has no bytes or no data");

    if (!request.szSourceModelPath || !ValidRequestString(request.szSourceModelPath))
        return Fail(result, ConversionError::InvalidRequest, "the request needs a source model path of at most " + std::to_string(MaxConversionStringLength) + " bytes");

    if (!ValidRequestString(request.szGlassTextures, MaxGlassTextureListLength))
        return Fail(result, ConversionError::InvalidRequest, "the glass texture list is longer than " + std::to_string(MaxGlassTextureListLength) + " bytes");

    //An invalid list is rejected even when no glass is exported. Without glass, no texture is on the list.
    if (!ParseGlassTextureList(request.szGlassTextures ? request.szGlassTextures : GetBuiltInGlassTextures(), sources.glassTextures, error))
        return Fail(result, ConversionError::InvalidRequest, error);

    if (!request.options.bExportGlass)
        sources.glassTextures.clear();

    auto& paths = sources.paths;

    if (!MakeStudioPackagePaths(request.szSourceModelPath, paths))
        return Fail(result, ConversionError::InvalidRequest, std::string("the source model path \"") + request.szSourceModelPath + "\" is not a relative path of a .mdl file in the game directory");

    auto& asset        = sources.asset;
    asset.szIdentifier = paths.sourceModel.c_str();
    asset.pFile        = request.pModelFile;
    asset.fileBytes    = request.modelFileBytes;

    //The whole file is checked before anything is read from it (see GoldSrcRender::ValidateMDLFile).
    auto& model = sources.model;

    if (!GoldSrcRender::Succeeded(GoldSrcRender::BuildMDLModel(asset, model)))
        return Fail(result, ConversionError::InvalidMDL, "the studio model failed validation (not an IDST version 10 file, truncated, or an index or offset out of range)");

    //Texture models and sequence groups ("<model>T.mdl", "<model>01.mdl") are not models of their own.
    if (model.bodyParts.empty())
        return Fail(result, ConversionError::InvalidRequest, "the studio model has no bodyparts: a texture model is converted with its main model");

    if (request.pTextureModelFile)
    {
        if (!model.textures.empty())
            return Fail(result, ConversionError::InvalidRequest, "the studio model has textures of its own, so its texture model is not used");

        asset.pTextureFile     = request.pTextureModelFile;
        asset.textureFileBytes = request.textureModelFileBytes;

        if (!GoldSrcRender::Succeeded(GoldSrcRender::BuildMDLModel(asset, model)))
            return Fail(result, ConversionError::InvalidMDL, "the texture model failed validation");
    }
    else if (model.textures.empty() && !model.meshes.empty())
        diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::MissingTextureModel, paths.sourceModel + ": the model has no textures of its own and no texture model was given");

    //GoldSrc's loader accepts a texture without texels, which has no image and no size to normalize coordinates by.
    const auto IsEmptyTexture = [](const GoldSrcRender::MDLTexture& texture) {
        return !texture.width || !texture.height;
    };

    if (std::any_of(model.textures.begin(), model.textures.end(), IsEmptyTexture))
        return Fail(result, ConversionError::InvalidMDL, "a texture has no texels: its width or height is 0");

    auto& skeleton = sources.skeleton;

    if (!GoldSrcRender::Succeeded(GoldSrcRender::BuildMDLSkeleton(asset, skeleton)))
        return Fail(result, ConversionError::InvalidMDL, "the bones cannot be chained: a parent after its child, or default values or bind matrices that are not finite");

    auto& materialFile = sources.materialFile;
    LoadStudioMaterialFile(request, asset, model, paths.materialFile, diagnostics, materialFile);

    const auto signatureBytes = GoldSrcRender::SerializeMDLSkeletonSignature(skeleton);
    auto&      digests        = sources.digests;
    digests.skeletonSignature = HashBytes(signatureBytes.data(), signatureBytes.size());
    digests.source            = HashBytes(request.pModelFile, request.modelFileBytes);
    digests.textureModel      = request.pTextureModelFile ? HashBytes(request.pTextureModelFile, request.textureModelFileBytes) : std::string();
    digests.materialFile      = materialFile.hash;
    digests.cacheKey          = MakeStudioCacheKey(digests, request.options, paths, materialFile.dependencies, sources.glassTextures);

    if (digests.cacheKey.size() >= CacheKeyCapacity)
        return Fail(result, ConversionError::InternalError, "the cache key does not fit the summary");
}

//Copies the digests of the sources and the cache key, which MDLConversionSummary and MDLCacheKeySummary share, into
//result.
template <typename Summary>
static void CopySourceDigests(const StudioDigests& digests, Summary& result)
{
    CopyTruncatedString(result.szSourceHash, digests.source);
    CopyTruncatedString(result.szTextureModelHash, digests.textureModel);
    CopyTruncatedString(result.szMaterialFileHash, digests.materialFile);
    CopyTruncatedString(result.szCacheKey, digests.cacheKey);
}

static void ComputeMDLCacheKeyInternal(const MDLConversionRequestView& request, CConversionDiagnostics& diagnostics, MDLCacheKeySummary& result)
{
    StudioSources sources;
    PrepareStudioSources(request, diagnostics, result, sources);

    if (result.error == ConversionError::None)
        CopySourceDigests(sources.digests, result);
}

static void ConvertMDLInternal(const MDLConversionRequestView& request, CConversionDiagnostics& diagnostics, MDLConversionSummary& result)
{
    if (!request.pOutputSink)
        return Fail(result, ConversionError::InvalidRequest, "the request has no output sink");

    StudioSources sources;
    PrepareStudioSources(request, diagnostics, result, sources);

    if (result.error != ConversionError::None)
        return;

    const auto& paths        = sources.paths;
    const auto& asset        = sources.asset;
    const auto& model        = sources.model;
    const auto& skeleton     = sources.skeleton;
    const auto& materialFile = sources.materialFile;
    auto&       digests      = sources.digests;

    auto& statistics           = result.statistics;
    statistics.boneCount       = static_cast<std::uint32_t>(skeleton.bones.size());
    statistics.bodyPartCount   = static_cast<std::uint32_t>(model.bodyParts.size());
    statistics.submodelCount   = static_cast<std::uint32_t>(model.submodels.size());
    statistics.textureCount    = static_cast<std::uint32_t>(model.textures.size());
    statistics.skinFamilyCount = CountSkinFamilies(model);

    const auto IsLoaded = [](const std::optional<StudioMaterialImageFile>& image) {
        return image.has_value();
    };

    for (const auto& texture : materialFile.textures)
    {
        if (texture.bNamed)
            ++statistics.materialTextureCount;

        statistics.materialImageCount += static_cast<std::uint32_t>(std::count_if(texture.images.begin(), texture.images.end(), IsLoaded));
    }

    //GoldSrcRender::BuildMDLModel gives every point of the triangle commands a vertex of its own.
    statistics.sourceVertexCount = static_cast<std::uint32_t>(model.vertices.size());

    CGLTFDocumentBuilder document(true, s_ExternalImageDirectory);
    auto&                gltf = document.GetModel();

    //Without glass, no texture is on the list.

    StudioMaterials materials;
    materials.bPlayerBody = IsPlayerBodyModel(paths.sourceModel);
    AddMaterials(asset, model, materialFile, request.options.bExportGlass, sources.glassTextures, document, diagnostics, materials);

    StudioGeometryCounts counts;
    auto                 meshes = AddMeshes(model, skeleton, materials, document, diagnostics, statistics, counts);

    if (counts.status != GoldSrcRender::MDLFrameStatus::Success)
        return Fail(result, ConversionError::InvalidMDL, GetStudioGeometryErrorMessage(counts.status));

    if (materials.bPlayerBody)
        MarkDoubleSidedOcclusion(materials, gltf);

    int  rootNode{};
    auto boneNodes = AddSkeletonNodes(skeleton, request.options.scaleFactor, gltf, rootNode);

    //Every vertex has a bone, so a model with meshes has bones; a skin needs at least one joint.
    const auto skin = skeleton.bones.empty() ? -1 : AddSkin(skeleton, boneNodes, rootNode, document);

    AddSubmodelNodes(model, skin, rootNode, meshes, gltf);
    AddSkinVariants(model, gltf);

    nlohmann::json skeletonRecord;
    skeletonRecord["signature"]        = digests.skeletonSignature;
    skeletonRecord["signatureVersion"] = GoldSrcRender::MDLSkeletonSignatureVersion;
    skeletonRecord["rootNode"]         = rootNode;
    skeletonRecord["skin"]             = skin;
    skeletonRecord["bones"]            = MakeBoneRecords(skeleton, boneNodes, diagnostics);

    nlohmann::json attributes;
    attributes["bones"]         = s_BonesAttribute;
    attributes["texelTexcoord"] = s_TexelTexcoordAttribute;
    attributes["smoothNormal"]  = s_SmoothNormalAttribute;

    nlohmann::json scenes;
    scenes["default"]     = s_DefaultScene;
    scenes["allVariants"] = s_AllVariantsScene;

    nlohmann::json goldsrc;
    goldsrc["schemaVersion"]    = StudioExtrasSchemaVersion;
    goldsrc["converterVersion"] = StudioConverterVersion;
    goldsrc["assetType"]        = s_AssetType;
    goldsrc["sourceFormat"]     = s_SourceFormat;
    goldsrc["sourceModel"]      = paths.sourceModel;
    goldsrc["coordinateSystem"] = s_CoordinateSystem;
    goldsrc["unitScale"]        = request.options.scaleFactor;
    goldsrc["skinningProfile"]  = s_SkinningProfile;
    goldsrc["sourceHash"]       = digests.source;
    goldsrc["cacheKey"]         = digests.cacheKey;

    //glTF extras have no null: values that may be absent are left out, and indices of nothing are -1.
    if (!digests.textureModel.empty())
        goldsrc["textureModelHash"] = digests.textureModel;

    if (!digests.materialFile.empty())
        goldsrc["materialFile"] = MakeMaterialFileRecord(materialFile);

    goldsrc["modelFlags"]   = model.flags;
    goldsrc["scenes"]       = std::move(scenes);
    goldsrc["attributes"]   = std::move(attributes);
    goldsrc["skeleton"]     = std::move(skeletonRecord);
    goldsrc["bodyParts"]    = std::move(meshes.bodyParts);
    goldsrc["textures"]     = std::move(materials.records);
    goldsrc["skinFamilies"] = MakeSkinFamilies(model);

    nlohmann::json assetExtras;
    assetExtras["goldsrc"] = std::move(goldsrc);

    gltf.asset.version   = "2.0";
    gltf.asset.generator = std::string(GeneratorName) + " studio " + std::to_string(StudioConverterVersion);
    gltf.asset.extras    = ToGLTFValue(assetExtras);

    std::vector<std::uint8_t> file;
    std::string               error;

    if (!document.Write(OutputFormat::GLB, file, error))
        return Fail(result, ConversionError::InternalError, error);

    digests.renderAsset = HashBytes(file.data(), file.size());

    CopySourceDigests(digests, result);
    CopyTruncatedString(result.szSkeletonSignature, digests.skeletonSignature);
    CopyTruncatedString(result.szRenderAssetHash, digests.renderAsset);

    //The manifest goes last: it is only written once the render asset it names has been accepted.
    const auto& externalImages = document.GetExternalFiles();
    const auto  manifestText   = MakeStudioManifest(paths, request.options, digests, materialFile.dependencies, externalImages).dump(s_ManifestIndent);

    if (!request.pOutputSink->WriteFile(paths.renderAssetPath.c_str(), file.data(), file.size()))
        return Fail(result, ConversionError::OutputFailed, "the output sink rejected " + paths.renderAssetPath);

    for (const auto& image : externalImages)
    {
        const auto path = GetDirectoryPrefix(paths.renderAssetPath) + image.relativePath;

        if (!request.pOutputSink->WriteFile(path.c_str(), image.bytes.data(), image.bytes.size()))
            return Fail(result, ConversionError::OutputFailed, "the output sink rejected " + path);
    }

    if (!request.pOutputSink->WriteFile(paths.manifestPath.c_str(), reinterpret_cast<const std::uint8_t*>(manifestText.data()), manifestText.size()))
        return Fail(result, ConversionError::OutputFailed, "the output sink rejected " + paths.manifestPath);

    result.error = ConversionError::None;
}

//Runs one studio model request through process, which fails summary on error: the studio versions, an exception
//turned into its error and the count of the diagnostics given to the request's sink.
template <typename Summary, typename Process>
static Summary RunStudioRequest(const MDLConversionRequestView& request, Process process) noexcept
{
    Summary                summary;
    CConversionDiagnostics diagnostics(request.pDiagnosticSink);

    summary.converterVersion    = StudioConverterVersion;
    summary.extrasSchemaVersion = StudioExtrasSchemaVersion;

    try
    {
        process(request, diagnostics, summary);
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

MDLConversionSummary ConvertMDL(const MDLConversionRequestView& request) noexcept
{
    return RunStudioRequest<MDLConversionSummary>(request, ConvertMDLInternal);
}

MDLCacheKeySummary ComputeMDLCacheKey(const MDLConversionRequestView& request) noexcept
{
    return RunStudioRequest<MDLCacheKeySummary>(request, ComputeMDLCacheKeyInternal);
}
} // namespace GoldSrcAssetConverter
