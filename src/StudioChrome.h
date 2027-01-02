#pragma once

//The color of the metal a studio model's chrome texture shows (see "Chrome" in docs/MDLConversion.md).

#include "ImageDecoder.h"

#include <cstddef>
#include <optional>
#include <string_view>

namespace GoldSrcAssetConverter
{
//The index of the texel of image, an RGBA8 image in sRGB, that has the color of the metal it shows: a bright one that the
//painted highlights do not wash out. None for an image without an opaque texel. The same image always gives the same texel.
std::optional<std::size_t> FindChromeColorTexel(const DecodedImage& image);

//Whether textureName is that of a glove, whose chrome shows the sheen of rubber or cloth rather than metal: it contains "glove",
//in any case, as the rubbergloveCHROME.bmp of Half-Life's first person weapons.
bool IsNamedAfterGlove(std::string_view textureName);
} // namespace GoldSrcAssetConverter
