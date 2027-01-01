#include "TextureLights.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace GoldSrcAssetConverter
{
//Keys of the texture light list.
constexpr char s_LightsKey[] = "lights";
constexpr char s_MapsKey[]   = "maps";

//Numbers of a light: its color, then its intensity.
constexpr std::size_t s_LightValueCount = RGBChannels + 1;

//The color channels and the intensity of lights.rad are relative to this value.
constexpr double s_RADNormalization = 255;

//Contribution of the linear RGB channels to luminance (Rec. 709).
constexpr std::array<double, RGBChannels> s_LuminanceWeights{0.2126, 0.7152, 0.0722};

const char* GetBuiltInTextureLights()
{
    return
#include "BuiltInTextureLights.inc"
        ;
}

static bool IsLightValue(const nlohmann::json& value)
{
    return value.is_number() && std::isfinite(value.get<double>()) && value.get<double>() >= 0;
}

static bool ParseTextureLight(const nlohmann::json& values, TextureLight& light)
{
    const bool bValues = values.is_array() && values.size() == s_LightValueCount && std::all_of(values.begin(), values.end(), IsLightValue);

    if (bValues)
    {
        for (std::size_t channel = 0; channel < RGBChannels; ++channel)
            light.color[channel] = values[channel].get<double>();

        light.intensity = values[RGBChannels].get<double>();
    }

    return bValues && std::all_of(light.color.begin(), light.color.end(), [](double channel) { return channel <= s_RADNormalization; });
}

//Writes the lights of entries over those of lights. null, which takes a light away, is valid where bRemovals is set.
static bool ReadTextureLights(const nlohmann::json& entries, bool bRemovals, std::map<std::string, TextureLight>& lights, std::string& error)
{
    if (!entries.is_object())
    {
        error = "a list of texture lights is not a JSON object";
        return false;
    }

    for (const auto& [name, values] : entries.items())
    {
        if (name.empty() || name.size() > TextureLightNameLength)
        {
            error = "a texture light name is not 1 to " + std::to_string(TextureLightNameLength) + " bytes long";
            return false;
        }

        if (bRemovals && values.is_null())
        {
            lights.erase(ToLowerASCII(name));
            continue;
        }

        TextureLight light;

        if (!ParseTextureLight(values, light))
        {
            error = "the texture light \"" + name + "\" is not [red, green, blue, intensity] with a color of 0 to 255 and an intensity of at least 0";
            return false;
        }

        lights[ToLowerASCII(name)] = light;
    }

    return true;
}

bool ParseTextureLightList(std::string_view text, std::string_view mapName, TextureLightList& list, std::string& error)
{
    list = {};

    const auto json = nlohmann::json::parse(text, nullptr, false);

    if (json.is_discarded() || !json.is_object() || !json.contains(s_LightsKey))
    {
        error = "the texture light list is not a JSON object with \"lights\"";
        return false;
    }

    if (!ReadTextureLights(json[s_LightsKey], false, list.lights, error))
        return false;

    const auto maps = json.value(s_MapsKey, nlohmann::json::object());

    if (!maps.is_object())
    {
        error = "\"maps\" of the texture light list is not a JSON object";
        return false;
    }

    const auto lowerMapName = ToLowerASCII(mapName);

    for (const auto& [name, entries] : maps.items())
    {
        auto lights = list.lights;

        if (!ReadTextureLights(entries, true, lights, error))
            return false;

        if (ToLowerASCII(name) == lowerMapName)
        {
            list.lights      = std::move(lights);
            list.bMapEntries = true;
        }
    }

    return true;
}

const TextureLight* FindTextureLight(const TextureLightList& list, std::string_view rawName)
{
    const auto found = list.lights.find(ToLowerASCII(rawName));
    return found == list.lights.end() ? nullptr : &found->second;
}

bool TextureLightsFitFloat(const TextureLightList& list, double scale)
{
    return std::all_of(list.lights.begin(), list.lights.end(), [&](const auto& entry) {
        return entry.second.intensity / s_RADNormalization * scale * MaxTextureLightColorGain <= std::numeric_limits<float>::max();
    });
}

static double GetLuminance(const std::array<double, RGBChannels>& color)
{
    double luminance = 0;

    for (std::size_t channel = 0; channel < color.size(); ++channel)
        luminance += s_LuminanceWeights[channel] * color[channel];

    return luminance;
}

std::array<double, RGBChannels> MakeTextureLightEmission(const TextureLight& light, const std::array<double, RGBChannels>* pAverage, double scale)
{
    std::array<double, RGBChannels> emission{};

    for (std::size_t channel = 0; channel < emission.size(); ++channel)
        emission[channel] = light.color[channel] / s_RADNormalization * (light.intensity / s_RADNormalization * scale);

    const double luminance = GetLuminance(emission);
    const double peak      = pAverage ? *std::max_element(pAverage->begin(), pAverage->end()) : 0;

    if (luminance > 0 && peak > 0)
    {
        //A channel the texture hardly has cannot be made up for.
        auto average = *pAverage;

        for (auto& channel : average)
            channel = std::max(channel, peak / MaxTextureLightColorGain);

        std::array<double, RGBChannels> textured{};

        for (std::size_t channel = 0; channel < emission.size(); ++channel)
            textured[channel] = emission[channel] * average[channel];

        const double brightness = GetLuminance(textured) / luminance;

        for (std::size_t channel = 0; channel < emission.size(); ++channel)
            emission[channel] *= brightness / average[channel];
    }

    return emission;
}
} // namespace GoldSrcAssetConverter
