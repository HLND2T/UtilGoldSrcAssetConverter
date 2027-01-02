#if !defined(BSP_CONTENTS_LIQUIDS_H)
#    define BSP_CONTENTS_LIQUIDS_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include <array>
#    include <cstdint>
#    include <map>
#    include <utility>

//Lava and slime that their textures' names do not tell. Slime contents make a liquid murky by themselves, as they do a
//water volume. Maps give lava contents to slime, blood and plain water too, for the damage, so those alone do not make a
//liquid glow: its texture must have the color of lava as well.
namespace GoldSrcAssetConverter
{
struct BSPConversionSource;
class CBSPTextureConverter;

//Whether color, the average sRGB color of a texture, 0 to 1, is that of lava or molten metal: a bright and saturated
//orange, from red orange to orange yellow. Blood is a purer red, and murky water is darker.
bool IsLavaColor(const std::array<double, 3>& color);

//The liquid of a water face by its contents; None when the name of its texture decides (GetLiquidType).
enum class BSPContentsLiquid : std::uint32_t
{
    None,
    Slime,
    Lava,
};

//Liquids by face: the index of the face's model, and the face's among the BSP's faces.
using BSPContentsLiquids = std::map<std::pair<std::uint32_t, std::uint32_t>, BSPContentsLiquid>;

//The water faces of the map whose contents make them lava, where their textures have the color of lava (IsLavaColor), or
//slime: those of the brush models whose water entities all have the liquid's skin, and those of the world with the liquid
//on either side. A texture whose name tells its liquid gives none, and one whose image cannot be resolved no lava.
BSPContentsLiquids FindBSPContentsLiquids(const BSPConversionSource& source, CBSPTextureConverter& textures);
} // namespace GoldSrcAssetConverter

#endif
