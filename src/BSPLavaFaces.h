#if !defined(BSP_LAVA_FACES_H)
#    define BSP_LAVA_FACES_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include <array>
#    include <cstdint>
#    include <set>
#    include <utility>

//Lava that its texture's name does not tell. Maps give lava contents to slime, blood and plain water too, for the damage,
//so the contents alone do not make a liquid glow: its texture must have the color of lava as well.
namespace GoldSrcAssetConverter
{
struct BSPConversionSource;
class CBSPTextureConverter;

//Whether color, the average sRGB color of a texture, 0 to 1, is that of lava or molten metal: a bright and saturated
//orange, from red orange to orange yellow. Blood is a purer red, and murky water is darker.
bool IsLavaColor(const std::array<double, 3>& color);

//Faces of models: the model's index, and the face's among the BSP's faces.
using BSPModelFaces = std::set<std::pair<std::uint32_t, std::uint32_t>>;

//The water faces of the map on lava contents whose textures have the color of lava (IsLavaColor): those of the brush
//models whose water entities all have a lava skin, and those of the world with lava on either side. A texture whose name
//tells its liquid, or whose image cannot be resolved, gives none.
BSPModelFaces FindBSPLavaFaces(const BSPConversionSource& source, CBSPTextureConverter& textures);
} // namespace GoldSrcAssetConverter

#endif
