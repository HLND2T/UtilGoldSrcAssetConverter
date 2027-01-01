#if !defined(TEXTURE_LIGHTS_H)
#    define TEXTURE_LIGHTS_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "ConversionCommon.h"

#    include <array>
#    include <cstddef>
#    include <map>
#    include <string>
#    include <string_view>

//Texture lights: textures whose faces the light compiler (qrad) lets emit light, by the lights.rad files maps were
//compiled with (docs/BSPConversion.md, "Texture lights").
namespace GoldSrcAssetConverter
{
//The texture light list built into the converter, the JSON text of data/TextureLights.json.
const char* GetBuiltInTextureLights();

//Bytes of a texture light name: those of a miptex name, without its terminator.
constexpr std::size_t TextureLightNameLength = 15;

//The light of a texture as a lights.rad line gives it: a color, 255 for full channels, and an intensity.
struct TextureLight
{
    std::array<double, RGBChannels> color{};
    double                          intensity{};
};

//The texture lights of a map.
struct TextureLightList
{
    std::map<std::string, TextureLight> lights;        //by lowercased stored miptex name
    bool                                bMapEntries{}; //the list has entries for this map
};

//Reads the texture lights of the map mapName (without directory or extension, in any case) from the texture light list
//text, an object whose "lights" maps names to [red, green, blue, intensity] and whose optional "maps" maps map names to
//objects of the same form. A map's entries replace those of "lights", and null takes a light away. Other keys are
//ignored. Fails with a message when the text is not such a list, whichever map the bad entry is for.
bool ParseTextureLightList(std::string_view text, std::string_view mapName, TextureLightList& list, std::string& error);

//The light of the texture with the stored miptex name rawName, whatever the case of its ASCII letters, or null.
const TextureLight* FindTextureLight(const TextureLightList& list, std::string_view rawName);

//The largest factor MakeTextureLightEmission raises a channel by to make up for the texture's color.
constexpr double MaxTextureLightColorGain = 16;

//Whether the emissions of all lights of the list at scale (MakeTextureLightEmission) fit in a float.
bool TextureLightsFitFloat(const TextureLightList& list, double scale);

//The linear emission that multiplies the texels of the light's texture, whose average linear color is *pAverage
//(AverageLinearColor), null when unknown. qrad gives the whole face the light's color whatever its texture shows, so the
//emission makes up for the texture's hue: on average the face emits the light's color. Its luminance stays that of the
//texture multiplied by color / 255 * intensity / 255 * scale.
std::array<double, RGBChannels> MakeTextureLightEmission(const TextureLight& light, const std::array<double, RGBChannels>* pAverage, double scale);
} // namespace GoldSrcAssetConverter

#endif
