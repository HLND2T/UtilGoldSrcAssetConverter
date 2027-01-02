#pragma once

//The color of the metal a studio model's chrome texture shows (see "Chrome" in docs/MDLConversion.md).

#include "GoldSrcRenderMDL.h"

#include <array>
#include <cstddef>
#include <optional>
#include <string_view>

namespace GoldSrcAssetConverter
{
//Which entries of a texture's palette are chosen, by their index.
using PaletteSelection = std::array<bool, GoldSrcRender::MDLPaletteColors>;

//The index of the texel of image that has the color of the metal it shows, among those of the palette entries in selection: a
//bright one that the painted highlights do not wash out. None when image uses none of them. The same image always gives the same
//texel.
std::optional<std::size_t> FindChromeColorTexel(const GoldSrcRender::MDLTextureImage& image, const PaletteSelection& selection);

//Whether textureName is that of a glove, whose chrome shows the sheen of rubber or cloth rather than metal: it contains "glove",
//in any case, as the rubbergloveCHROME.bmp of Half-Life's first person weapons.
bool IsNamedAfterGlove(std::string_view textureName);
} // namespace GoldSrcAssetConverter
