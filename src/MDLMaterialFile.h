#if !defined(MDL_MATERIAL_FILE_H)
#    define MDL_MATERIAL_FILE_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "ConversionCommon.h"
#    include "ImageDecoder.h"

#    include "GoldSrcRenderMDL.h"
#    include "GoldSrcRenderStudioMaterialFile.h"

#    include <array>
#    include <cstdint>
#    include <iterator>
#    include <optional>
#    include <string>
#    include <vector>

//Reading of a studio model's material file "<model>_external.txt" for its conversion, with GoldSrcRenderCore's reader,
//and loading of the images it names through the request's file reader. See docs/MDLConversion.md, "Material file".
namespace GoldSrcAssetConverter
{
//The keys of a studio_texture entity naming its images, in StudioMaterialImage order.
constexpr const char* StudioMaterialImageKeys[] = {"replacetexture", "normaltexture", "parallaxtexture", "speculartexture"};
static_assert(std::size(StudioMaterialImageKeys) == GoldSrcRender::StudioMaterialImageCount, "a key per image");

//An image a material file names, as it loaded: the path it was read from, whether the texture naming it is mipmapped
//(see GoldSrcRender::StudioMaterialFileImage) and its texels. ddsFile is the file itself when it is a DDS file, empty
//otherwise.
struct StudioMaterialImageFile
{
    std::string               path;
    bool                      bMipmap{};
    DecodedImage              image;
    std::vector<std::uint8_t> ddsFile;
};

//What the material file sets for one texture of the texture header (see GoldSrcRender::StudioMaterialFileTexture):
//nothing unless bNamed, the texture's flags then being its own. Each image is the one of the last request that loaded.
struct StudioTextureMaterialFile
{
    bool                                                                                        bNamed{};
    std::uint32_t                                                                               flags{};
    std::array<std::optional<StudioMaterialImageFile>, GoldSrcRender::StudioMaterialImageCount> images;
    GoldSrcRender::Vector2                                                                      replaceScale;
    bool                                                                                        bBaseSpecular{};
    GoldSrcRender::Vector2                                                                      baseSpecular;
};

//A file the conversion asked the file reader for, in the order asked: its path and SHA-256, empty when the reader had
//no such file, and whether it has the extension of an image the converter decodes but gave none. The cache key covers
//the last: an image that fails to decode for want of memory must not pass for the package of the same files.
struct StudioMaterialDependency
{
    std::string path;
    std::string sha256;
    bool        bUndecodable{};
};

//What a request's material file sets on its model. hash is the file's SHA-256, empty without a file; bApplied tells
//that the file was read and resolved against the model, otherwise it sets nothing, as GoldSrc ignores a file with a
//syntax error. textures holds every texture of the texture header, in texture order; boneFlags the flags of every bone
//of the main file, the file's own when the material file sets nothing.
struct StudioMaterialFileData
{
    std::string                            hash;
    bool                                   bApplied{};
    std::vector<StudioTextureMaterialFile> textures;
    std::uint32_t                          extraModelFlags{};
    GoldSrcRender::StudioShadingOverrides  shading;
    std::vector<std::uint32_t>             boneFlags;
    std::vector<StudioMaterialDependency>  dependencies;
};

//Reads the material file of request, named materialFilePath in diagnostics, against the files of asset, whose textures
//and bones model holds; every problem is reported. Images load as GoldSrc loads them (see
//GoldSrcRender::ListStudioMaterialImagePaths), the last request of each that loads being kept.
void LoadStudioMaterialFile(const MDLConversionRequestView& request, const GoldSrcRender::MDLAssetView& asset, const GoldSrcRender::MDLModel& model, const std::string& materialFilePath, CConversionDiagnostics& diagnostics, StudioMaterialFileData& data);
} // namespace GoldSrcAssetConverter

#endif
