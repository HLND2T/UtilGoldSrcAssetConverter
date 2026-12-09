#include "ImageDecoder.h"

#include "GoldSrcRenderAssetUtil.h"

#include <limits>
#include <memory>

//stb_image (DiligentTools/ThirdParty/stb) with internal linkage, so that it cannot clash with another copy linked into
//the same module, reading only the formats the converter decodes: TGA, PNG, BMP and JPEG.
#define STB_IMAGE_STATIC
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_TGA
#define STBI_ONLY_PNG
#define STBI_ONLY_BMP
#define STBI_ONLY_JPEG
#define STBI_NO_STDIO
#include "stb_image.h"

namespace GoldSrcAssetConverter
{
bool DecodeImage(const std::uint8_t* pFile, std::size_t bytes, DecodedImage& image)
{
    if (!pFile || !bytes || bytes > static_cast<std::size_t>(std::numeric_limits<int>::max()))
        return false;

    const auto length = static_cast<int>(bytes);

    int width{};
    int height{};
    int channels{};

    //The size is checked before the texels are allocated.
    if (!stbi_info_from_memory(pFile, length, &width, &height, &channels) || width <= 0 || height <= 0)
        return false;

    if (static_cast<std::uint32_t>(width) > GoldSrcRender::MaxTextureDimension || static_cast<std::uint32_t>(height) > GoldSrcRender::MaxTextureDimension)
        return false;

    const auto pTexels = std::unique_ptr<stbi_uc, decltype(&stbi_image_free)>(stbi_load_from_memory(pFile, length, &width, &height, &channels, GoldSrcRender::RGBABytes), &stbi_image_free);

    if (!pTexels)
        return false;

    image.width  = static_cast<std::uint32_t>(width);
    image.height = static_cast<std::uint32_t>(height);
    image.texels.assign(pTexels.get(), pTexels.get() + static_cast<std::size_t>(image.width) * image.height * GoldSrcRender::RGBABytes);

    return true;
}
} // namespace GoldSrcAssetConverter
