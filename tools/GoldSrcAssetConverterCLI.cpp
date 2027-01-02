//Command line tool of UtilGoldSrcAssetConverter: converts a BSP map to .glb or .gltf, or a studio model to .glb, through
//UtilGoldSrcAssetConverter.dll, which is loaded from beside the executable.
//
//  GoldSrcAssetConverterCLI <map> [-basedir <directory> [-game <mod>] [-addons] [-nohdmodels]] [-o <directory>]
//                           [--wad <file.wad>]... [--wad-dir <directory>] [--gltf] [--blueshift | --svengine]
//                           [--external-textures]
//                           [--visibility] [--collision] [--scale <factor>] [--emissive-scale <factor>]
//                           [--point-light-intensity-scale <factor>] [--environment-light-intensity-scale <factor>]
//                           [--environment-light-angular-size <degrees>]
//                           [--no-sky-environment-map] [--sky-box-geometry] [--sky-radiance-scale <factor>]
//                           [--no-shadow-proxy] [--shadow-proxy-thickness <units>] [--shadow-proxy-chunk-size <units>]
//                           [--water-transmission <0..1>] [--water-ior <ior>] [--water-roughness <0..1>]
//                           [--water-attenuation-color <r,g,b>] [--water-attenuation-distance <units>] [--no-water-volumes]
//                           [--no-water-ripples | --water-normal-map <image>] [--water-ripple-strength <scale>]
//                           [--baseline-exposure-ev <EV>] [--auto-exposure-key <key>]
//                           [--auto-exposure-min-ev <EV> --auto-exposure-max-ev <EV>]
//                           [--auto-exposure-brighten-time <seconds>] [--auto-exposure-darken-time <seconds>]
//                           [--glass-textures <file.json> | --no-glass] [--no-glass-volumes]
//                           [--surface-materials <file.json>]
//  GoldSrcAssetConverterCLI <model.mdl> [-basedir <directory> [-game <mod>] [-addons] [-nohdmodels]] [-o <directory>]
//                           [--source-model <models/...mdl>] [--scale <factor>] [--glass-textures <file.json> | --no-glass]
//  GoldSrcAssetConverterCLI --shadow-proxy rebuild <manifest> [--shadow-proxy-thickness <units>]
//                           [--shadow-proxy-chunk-size <units>]
//  GoldSrcAssetConverterCLI --shadow-proxy adopt <manifest>
//
//Without -basedir, <map> and the WAD files are paths of the local file system. With -basedir, the tool loads
//filesystem_stdio.dll from beside the executable and mounts the game's search paths as the engine does (see
//MountGameSearchPaths): <map> is a path relative to them, or a map name looked up as maps/<name>.bsp, and the WAD files
//the worldspawn's "wad" key lists are found through them, as are the sky box images gfx/env/<skyname><suffix>.
//Textures come from the BSP's embedded miptexes, then from the worldspawn's WAD files, then from the WAD files given
//(every *.wad of --wad-dir, in name order), searched in order. Outputs are written into a directory named after the map
//in the output directory (the current one by default), with the render manifest beside it: maps/c1a0.bsp gives
//c1a0/c1a0.glb, c1a0/textures/ with --external-textures, the shadow proxy c1a0/c1a0.shadow.glb with its report
//c1a0/c1a0.shadow.report.json, and c1a0.manifest.json.
//
//An input with the .mdl extension is a studio model. Its game path names its outputs: models/scientist.mdl gives
//models/scientist/scientist.glb, models/scientist/textures/ for the DDS images its material file names, and
//models/scientist.manifest.json in the output directory. With -basedir the input is
//that game path; otherwise it is a local file whose game path starts at its last "models" directory, or is given with
//--source-model. A model without textures takes them from <model>T.mdl beside it, as the engine does, and its material
//file <model>_external.txt beside it is converted with the images it names, read through the game's search paths, or
//for a local file from the game directory that holds its models directory. Only -o, --scale and the file system
//options apply to models.
//
//--shadow-proxy rebuilds the shadow proxy of a converted map from its world model as it is now, or adopts the proxy
//<resource>/<resource>.shadow.edited.glb corrected by hand (docs/ShadowProxy.md, "Rebuild and adopt"); rebuild keeps
//the thickness and chunk size the manifest's entry records unless they are given. Converting a map again applies the
//rebuild rules to the proxy the package had, so that a proxy edited by hand is kept: the conversion's proxy, report and
//manifest are held back until the converter has compared them with the package.
//
//Every file is written beside its final path, then renamed over it, so a reader never sees a partly written file; the
//manifest, written last, is replaced only once the asset it names is in place.
#include "IUtilGoldSrcAssetConverter.h"
#include "ImageDecoder.h"
#include "filesystem.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

using namespace GoldSrcAssetConverter;

#if defined(_WIN32)
static const char s_ConverterModuleName[]  = "UtilGoldSrcAssetConverter.dll";
static const char s_FileSystemModuleName[] = "filesystem_stdio.dll";
#elif defined(__APPLE__)
static const char s_ConverterModuleName[]  = "UtilGoldSrcAssetConverter.dylib";
static const char s_FileSystemModuleName[] = "filesystem_stdio.dylib";
#else
static const char s_ConverterModuleName[]  = "UtilGoldSrcAssetConverter.so";
static const char s_FileSystemModuleName[] = "filesystem_stdio.so";
#endif

//The game the engine always mounts after the one it runs (its default game directory).
static const char s_DefaultGame[] = "valve";

//BSP30 header: the version, then a table of lumps, each an offset and a length. Blue Shift swaps the entity lump with the
//plane lump.
constexpr std::size_t   s_BSPLumpTableOffset    = 4;
constexpr std::size_t   s_BSPLumpEntryBytes     = 8;
constexpr std::uint32_t s_BSPEntityLump         = 0;
constexpr std::uint32_t s_BlueShiftEntityLump   = 1;
constexpr std::size_t   s_BSPEntityLumpEndBytes = s_BSPLumpTableOffset + (s_BlueShiftEntityLump + 1) * s_BSPLumpEntryBytes;

constexpr std::size_t s_ReadChunkBytes = 64 * 1024;

//studiohdr_t::numtextures, which is zero in a model whose textures are in its T.mdl.
constexpr std::size_t s_MDLTextureCountOffset = 180;

static const char     s_ModelExtension[]         = ".mdl";
constexpr std::size_t s_ModelExtensionLength     = sizeof(s_ModelExtension) - 1;
static const char     s_TextureModelSuffix[]     = "T";
static const char     s_MaterialFileSuffix[]     = "_external.txt";
static const char     s_ModelDirectory[]         = "models";
static const char     s_TemporaryFileExtension[] = ".tmp";
static const char     s_ManifestFileExtension[]  = ".json";
static const char     s_WADExtension[]           = ".wad";

//The files of a conversion the shadow proxy rules decide on (docs/ShadowProxy.md, "Files"): the proxy and its report in
//the asset directory, the manifest beside it. Keep in sync with ShadowProxy.h and the converter's manifest name.
static const char s_ShadowProxyExtension[]       = ".shadow.glb";
static const char s_ShadowProxyReportExtension[] = ".shadow.report.json";
static const char s_ManifestExtension[]          = ".manifest.json";
static const char s_PackagePathSeparator[]       = "/";

//The commands of --shadow-proxy.
static const char s_RebuildCommand[] = "rebuild";
static const char s_AdoptCommand[]   = "adopt";

//Options of map conversions, which a model conversion refuses.
static const char* const s_MapOptions[] = {"--wad", "--wad-dir", "--gltf", "--blueshift", "--svengine", "--external-textures", "--visibility", "--collision", "--no-area-lights", "--no-sky-environment-map",
                                           "--sky-box-geometry", "--area-lights-per-group", "--emissive-scale", "--point-light-intensity-scale", "--environment-light-intensity-scale",
                                           "--sky-radiance-scale", "--environment-light-angular-size", "--no-shadow-proxy", "--shadow-proxy-thickness",
                                           "--shadow-proxy-chunk-size", "--water-transmission", "--water-ior", "--water-roughness", "--water-attenuation-color",
                                           "--water-attenuation-distance", "--no-water-volumes", "--no-water-ripples", "--water-normal-map", "--water-ripple-strength", "--baseline-exposure-ev",
                                           "--auto-exposure-key", "--auto-exposure-min-ev", "--auto-exposure-max-ev", "--auto-exposure-brighten-time",
                                           "--auto-exposure-darken-time", "--no-glass-volumes", "--surface-materials"};

struct FileCloser
{
    void operator()(FILE* pFile) const
    {
        std::fclose(pFile);
    }
};

using FilePtr = std::unique_ptr<FILE, FileCloser>;

static FilePtr OpenFile(const std::filesystem::path& path, const char* szMode)
{
#if defined(_WIN32)
    const std::wstring mode(szMode, szMode + std::strlen(szMode));

    return FilePtr(_wfopen(path.c_str(), mode.c_str()));
#else
    return FilePtr(std::fopen(path.c_str(), szMode));
#endif
}

static bool ReadLocalFile(const std::filesystem::path& path, std::vector<std::uint8_t>& bytes)
{
    auto pFile = OpenFile(path, "rb");

    if (!pFile)
        return false;

    std::vector<std::uint8_t> chunk(s_ReadChunkBytes);
    std::size_t               read{};

    bytes.clear();

    while ((read = std::fread(chunk.data(), 1, chunk.size(), pFile.get())) > 0)
        bytes.insert(bytes.end(), chunk.begin(), chunk.begin() + read);

    return !std::ferror(pFile.get());
}

static bool WriteLocalFile(const std::filesystem::path& path, const std::uint8_t* pData, std::uint64_t bytes)
{
    if (bytes > std::numeric_limits<std::size_t>::max())
        return false;

    auto pFile = OpenFile(path, "wb");

    if (!pFile)
        return false;

    const auto size     = static_cast<std::size_t>(bytes);
    const bool bWritten = std::fwrite(pData, 1, size, pFile.get()) == size;

    return std::fclose(pFile.release()) == 0 && bWritten;
}

static bool EqualIgnoringCase(std::string_view a, std::string_view b)
{
    return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(), [](char x, char y) { return std::tolower(static_cast<unsigned char>(x)) == std::tolower(static_cast<unsigned char>(y)); });
}

static bool IsModelPath(std::string_view path)
{
    return path.size() > s_ModelExtensionLength && EqualIgnoringCase(path.substr(path.size() - s_ModelExtensionLength), s_ModelExtension);
}

//<model>T.mdl, the file of a model's textures, as the engine names it: the suffix goes before the extension.
static std::string GetTextureModelPath(const std::string& modelPath)
{
    const auto stemLength = modelPath.size() - s_ModelExtensionLength;

    return modelPath.substr(0, stemLength) + s_TextureModelSuffix + modelPath.substr(stemLength);
}

//<model>_external.txt, the material file of a model, as the engine names it.
static std::string GetMaterialFilePath(const std::string& modelPath)
{
    return modelPath.substr(0, modelPath.size() - s_ModelExtensionLength) + s_MaterialFileSuffix;
}

//The game path of a local model file: from its last "models" directory on, whatever its case. Empty when no directory
//is named so.
static std::string FindSourceModelPath(const std::filesystem::path& path)
{
    std::vector<std::string> components;

    for (const auto& component : path)
        components.push_back(component.u8string());

    for (auto i = components.size(); i-- > 1;)
    {
        if (!EqualIgnoringCase(components[i - 1], s_ModelDirectory))
            continue;

        std::string sourcePath = components[i - 1];

        for (auto j = i; j < components.size(); ++j)
            sourcePath += '/' + components[j];

        return sourcePath;
    }

    return {};
}

//The file of a directory whose name equals path's whatever its case, as the game's file system finds files: path
//itself when it exists, empty when no file matches.
static std::filesystem::path FindLocalFileIgnoringCase(const std::filesystem::path& path)
{
    std::error_code error;

    if (std::filesystem::is_regular_file(path, error))
        return path;

    const auto directory = path.has_parent_path() ? path.parent_path() : std::filesystem::path(".");
    const auto name      = path.filename().u8string();

    for (std::filesystem::directory_iterator entry(directory, error), end; !error && entry != end; entry.increment(error))
    {
        if (entry->is_regular_file(error) && EqualIgnoringCase(entry->path().filename().u8string(), name))
            return entry->path();
    }

    return {};
}

//The components of a game path, which may use '/' or '\\' as separators on any system.
static std::vector<std::string> SplitGamePath(std::string path)
{
    std::replace(path.begin(), path.end(), '\\', '/');

    std::vector<std::string> components;

    for (const auto& component : std::filesystem::u8path(path))
        components.push_back(component.u8string());

    return components;
}

//The game directory of a local model file whose game path is sourceModelPath: the directory its path names before the
//components of sourceModelPath, compared whatever their case, "." when it names none. None when the path does not end
//with them.
static std::optional<std::filesystem::path> FindLocalGameDirectory(const std::filesystem::path& path, const std::string& sourceModelPath)
{
    std::vector<std::string> components;

    for (const auto& component : path)
        components.push_back(component.u8string());

    const auto sourceComponents = SplitGamePath(sourceModelPath);

    if (sourceComponents.size() > components.size())
        return std::nullopt;

    const auto first = components.size() - sourceComponents.size();

    for (std::size_t i = 0; i < sourceComponents.size(); ++i)
    {
        if (!EqualIgnoringCase(components[first + i], sourceComponents[i]))
            return std::nullopt;
    }

    std::filesystem::path directory(".");

    for (std::size_t i = 0; i < first; ++i)
        directory /= std::filesystem::u8path(components[i]);

    return directory;
}

//The file of a local game directory at game path gamePath, every component of which is found whatever its case, as
//the game's file system finds files; empty when none matches, or when the path could leave the directory: an absolute
//path, or one with an empty, "." or ".." component.
static std::filesystem::path FindGameFileIgnoringCase(const std::filesystem::path& gameDirectory, const std::string& gamePath)
{
    auto       path       = gameDirectory;
    const auto components = SplitGamePath(gamePath);

    if (components.empty())
        return {};

    for (std::size_t i = 0; i < components.size(); ++i)
    {
        const auto& component = components[i];

        if (component.empty() || component == "." || component == ".." || std::filesystem::u8path(component).has_root_path())
            return {};

        auto       next   = path / std::filesystem::u8path(component);
        const bool bLast  = i + 1 == components.size();
        const auto Exists = [bLast](const std::filesystem::path& candidate) {
            std::error_code error;

            return bLast ? std::filesystem::is_regular_file(candidate, error) : std::filesystem::is_directory(candidate, error);
        };

        if (!Exists(next))
        {
            next.clear();

            std::error_code error;

            for (std::filesystem::directory_iterator entry(path, error), end; !error && entry != end; entry.increment(error))
            {
                if (EqualIgnoringCase(entry->path().filename().u8string(), component) && Exists(entry->path()))
                {
                    next = entry->path();
                    break;
                }
            }

            if (next.empty())
                return {};
        }

        path = std::move(next);
    }

    return path;
}

//A model whose header lists no textures, whose textures the engine reads from its T.mdl.
static bool HasNoTextures(const std::vector<std::uint8_t>& model)
{
    std::int32_t textureCount{};

    if (model.size() < s_MDLTextureCountOffset + sizeof(textureCount))
        return false;

    std::memcpy(&textureCount, model.data() + s_MDLTextureCountOffset, sizeof(textureCount));

    return textureCount == 0;
}

//Requests give file sizes as 32-bit counts: a larger file would be cut to its first bytes.
static bool FitsRequest(const std::vector<std::uint8_t>& bytes)
{
    return bytes.size() <= std::numeric_limits<std::uint32_t>::max();
}

static void PrintUsage(std::ostream& stream)
{
    stream << "usage: GoldSrcAssetConverterCLI --help | -h\n"
              "       GoldSrcAssetConverterCLI <map> [-basedir <directory> [-game <mod>] [-addons] [-nohdmodels]] [-o <directory>]\n"
              "                                [--wad <file.wad>]... [--wad-dir <directory>] [--gltf] [--blueshift | --svengine]\n"
              "                                [--external-textures]\n"
              "                                [--visibility] [--collision] [--scale <factor>] [--emissive-scale <factor>]\n"
              "                                [--point-light-intensity-scale <factor>] [--environment-light-intensity-scale <factor>]\n"
              "                                [--environment-light-angular-size <degrees>]\n"
              "                                [--no-sky-environment-map] [--sky-box-geometry] [--sky-radiance-scale <factor>]\n"
              "                                [--no-shadow-proxy] [--shadow-proxy-thickness <units>] [--shadow-proxy-chunk-size <units>]\n"
              "                                [--water-transmission <0..1>] [--water-ior <ior>] [--water-roughness <0..1>]\n"
              "                                [--water-attenuation-color <r,g,b>] [--water-attenuation-distance <units>] [--no-water-volumes]\n"
              "                                [--no-water-ripples | --water-normal-map <image>] [--water-ripple-strength <scale>]\n"
              "                                [--baseline-exposure-ev <EV>] [--auto-exposure-key <key>]\n"
              "                                [--auto-exposure-min-ev <EV> --auto-exposure-max-ev <EV>]\n"
              "                                [--auto-exposure-brighten-time <seconds>] [--auto-exposure-darken-time <seconds>]\n"
              "                                [--glass-textures <file.json> | --no-glass] [--no-glass-volumes]\n"
              "                                [--surface-materials <file.json>]\n"
              "       GoldSrcAssetConverterCLI <model.mdl> [-basedir <directory> [-game <mod>] [-addons] [-nohdmodels]] [-o <directory>]\n"
              "                                [--source-model <models/...mdl>] [--scale <factor>] [--glass-textures <file.json> | --no-glass]\n"
              "       GoldSrcAssetConverterCLI --shadow-proxy rebuild <manifest> [--shadow-proxy-thickness <units>] [--shadow-proxy-chunk-size <units>]\n"
              "       GoldSrcAssetConverterCLI --shadow-proxy adopt <manifest>\n"
              "  --blueshift, --svengine: the map is a Blue Shift map (entity and plane lumps swapped) or a Sven Co-op map (SvEngine's\n"
              "      wider face extents and water bounds); GoldSrc otherwise\n"
              "  --source-model: the game path of a local model outside a models directory, which names its outputs\n"
              "  --emissive-scale: texture emission multiplier relative to --point-light-intensity-scale, so that texture lights\n"
              "      follow the point lights' units; a point light scale of 0 counts as 1 (default 8; 0 disables emission)\n"
              "  --point-light-intensity-scale: multiplier of point lights calibrated against the sun (default 1; 0 keeps entities without lights)\n"
              "  --environment-light-intensity-scale: light_environment sun multiplier in lux (default 0.2; 0 keeps entities without lights)\n"
              "  --environment-light-angular-size: sun angular diameter in degrees, in [0, 180] (default 2; 0 requests hard shadows)\n"
              "  --no-sky-environment-map: export neither the sky's cube map nor its environment light (sky images come from -basedir's gfx/env)\n"
              "  --sky-box-geometry: also export the Sky_Box cube around the map, for glTF viewers\n"
              "  --sky-radiance-scale: radiance of a white sky texel in the manifest's environment light (default 2)\n"
              "  --no-area-lights: write an empty area light sidecar\n"
              "  --area-lights-per-group <1-64>: rectangle budget per emitter (default 16)\n"
              "  --no-shadow-proxy: write neither the shadow proxy nor its report, and no shadowProxy manifest entry\n"
              "  --shadow-proxy-thickness <units>: depth of the proxy's solids behind one-sided casters, above 0 (default 8 for a\n"
              "      conversion)\n"
              "  --shadow-proxy-chunk-size <units>: edge of the static set's chunk cells, at least 1 (default 1024 for a conversion)\n"
              "  --water-transmission <0..1>: transmission of water surfaces; slime takes a built-in value, lava is opaque, and 0\n"
              "      keeps every liquid opaque and textured (default 1)\n"
              "  --water-ior <ior>: index of refraction of water, at least 1 (default 1.333)\n"
              "  --water-roughness <0..1>: roughness of water surfaces (default 0.02; slime uses 0.02)\n"
              "  --water-attenuation-color <r,g,b>: attenuation color of the water volume, each component in (0, 1], 1,1,1 for no\n"
              "      absorption (default 0.65,0.85,0.90); slime absorbs by its texture's color\n"
              "  --water-attenuation-distance <units>: distance in GoldSrc units over which water absorbs light, above 0 (default\n"
              "      64)\n"
              "  --baseline-exposure-ev <EV>: display exposure the renderer adds to every view of the map, in [-16, 16] (default 0,\n"
              "      which writes nothing into the manifest); it also sets how strongly lava emits\n"
              "  --auto-exposure-key <key>: the map's auto exposure key, above 0, in place of the player's while auto exposure is on\n"
              "      (written into the manifest's autoExposure, as the options below; none of them writes no entry)\n"
              "  --auto-exposure-min-ev <EV>, --auto-exposure-max-ev <EV>: the map's auto exposure limits, both or neither, the lower\n"
              "      not above the upper, within [-32, 32] once the baseline exposure moves them\n"
              "  --auto-exposure-brighten-time <seconds>, --auto-exposure-darken-time <seconds>: the map's auto exposure time\n"
              "      constants, at least 0\n"
              "  --no-water-volumes: neither find nor export closed water volumes: all water stays thin water faces, with no\n"
              "      water volume counts or diagnostics\n"
              "  --no-water-ripples: give transmissive liquids neither the built-in water normal map nor its scroll velocities\n"
              "  --water-normal-map <image>: the water normal map, a tangent space normal map as a PNG, TGA, BMP or JPEG file, in\n"
              "      place of the map built into the converter\n"
              "  --water-ripple-strength <scale>: scale of the water normal map, above 0 (default 1)\n"
              "  --glass-textures <file.json>: the glass texture list, in the format of the converter's data/GlassTextures.json,\n"
              "      in place of the list built into the converter\n"
              "  --no-glass: export no glass: the faces of translucent brush entities, and the textures of a model, keep the\n"
              "      materials of their textures\n"
              "  --no-glass-volumes: export the closed glass of brush entities as thin glass too, which bends no light\n"
              "  --surface-materials <file.json>: the faces of the map that are mirrors or water, by their BSP model and texture:\n"
              "      {\"surfaces\": [{\"model\": 317, \"texture\": \"generic027\", \"material\": \"mirror\"}]}\n"
              "  --shadow-proxy rebuild <manifest>: generate a converted map's shadow proxy again from its world model, keeping a proxy\n"
              "      edited by hand (the thickness and chunk size default to those the manifest records)\n"
              "  --shadow-proxy adopt <manifest>: check <resource>/<resource>.shadow.edited.glb and name it as the map's shadow proxy\n";
}

//Adds every *.wad of directory, in name order, to wadPaths. False with a message on stderr when the directory cannot
//be read.
static bool AddDirectoryWADs(const std::filesystem::path& directory, std::vector<std::filesystem::path>& wadPaths)
{
    std::vector<std::filesystem::path> directoryWads;
    std::error_code                    error;

    for (std::filesystem::directory_iterator entry(directory, error), end; !error && entry != end; entry.increment(error))
    {
        if (EqualIgnoringCase(entry->path().extension().u8string(), s_WADExtension))
            directoryWads.push_back(entry->path());
    }

    if (error)
    {
        std::cerr << "cannot read the directory " << directory.string() << '\n';
        return false;
    }

    std::sort(directoryWads.begin(), directoryWads.end());
    wadPaths.insert(wadPaths.end(), directoryWads.begin(), directoryWads.end());

    return true;
}

//Reads the text of a list for a request, whose content the converter checks, with a terminator after it. False with a
//message on stderr when the file cannot be read, is longer than maxBytes, or holds a terminator, which would end the
//list early without the converter being able to tell.
static bool ReadListFile(const std::filesystem::path& path, std::uint32_t maxBytes, std::vector<std::uint8_t>& text)
{
    if (!ReadLocalFile(path, text))
    {
        std::cerr << "cannot read " << path.u8string() << '\n';
        return false;
    }

    const bool bHasNul = std::find(text.begin(), text.end(), 0) != text.end();

    if (bHasNul || text.size() > maxBytes)
    {
        std::cerr << path.u8string() << " holds a NUL byte or is longer than " << maxBytes << " bytes\n";
        return false;
    }

    text.push_back(0);
    return true;
}

//Reports a malformed command line.
static int Usage()
{
    PrintUsage(std::cerr);

    return EXIT_FAILURE;
}

//Parses szValue as a whole finite float.
static bool ParseFiniteFloat(const char* szValue, float& value)
{
    char* pEnd{};
    errno = 0;
    value = std::strtof(szValue, &pEnd);
    return pEnd != szValue && !*pEnd && errno != ERANGE && std::isfinite(value);
}

//Parses szValue as a whole finite nonnegative float.
static bool ParseNonnegativeFloat(const char* szValue, float& value)
{
    return ParseFiniteFloat(szValue, value) && value >= 0;
}

//The r, g and b of --water-attenuation-color (BSPConversionOptions::waterAttenuationColor).
constexpr std::size_t s_ColorComponents = 3;

//Parses three comma-separated finite floats, as --water-attenuation-color takes them.
static bool ParseColor(const char* szValue, float components[s_ColorComponents])
{
    const char* pCurrent = szValue;

    for (std::size_t component = 0; component < s_ColorComponents; ++component)
    {
        char* pEnd{};
        errno             = 0;
        const float value = std::strtof(pCurrent, &pEnd);

        if (pEnd == pCurrent || errno == ERANGE || !std::isfinite(value))
            return false;

        components[component] = value;

        if (component == s_ColorComponents - 1)
            return *pEnd == '\0';

        if (*pEnd != ',')
            return false;

        pCurrent = pEnd + 1;
    }

    return false;
}

//Whether every component is in (0, 1], as BSPConversionOptions::waterAttenuationColor requires.
static bool IsAttenuationColor(const float components[s_ColorComponents])
{
    for (std::size_t component = 0; component < s_ColorComponents; ++component)
    {
        if (!(components[component] > 0) || components[component] > 1)
            return false;
    }

    return true;
}

static const char* GetSeverityName(DiagnosticSeverity severity)
{
    switch (severity)
    {
        case DiagnosticSeverity::Info:
            return "info";
        case DiagnosticSeverity::Error:
            return "error";
        case DiagnosticSeverity::Warning:
            break;
    }

    return "warning";
}

//Loads the converter module for the rest of the process. Null with a message on stderr when it cannot.
static IUtilGoldSrcAssetConverter* LoadConverter()
{
    auto* hModule = Sys_LoadModule(s_ConverterModuleName);

    if (!hModule)
    {
        std::cerr << "cannot load " << s_ConverterModuleName << '\n';
        return nullptr;
    }

    const auto factory    = Sys_GetFactory(hModule);
    auto*      pConverter = factory ? static_cast<IUtilGoldSrcAssetConverter*>(factory(UTIL_GOLDSRC_ASSET_CONVERTER_INTERFACE_VERSION, nullptr)) : nullptr;

    if (!pConverter)
        std::cerr << "cannot get interface \"" UTIL_GOLDSRC_ASSET_CONVERTER_INTERFACE_VERSION "\" from " << s_ConverterModuleName << '\n';

    return pConverter;
}

//Loads the file system module for the rest of the process and mounts it. Null with a message on stderr when it cannot.
static IFileSystem* LoadFileSystem()
{
    auto* hModule = Sys_LoadModule(s_FileSystemModuleName);

    if (!hModule)
    {
        std::cerr << "cannot load " << s_FileSystemModuleName << '\n';
        return nullptr;
    }

    const auto factory     = Sys_GetFactory(hModule);
    auto*      pFileSystem = factory ? static_cast<IFileSystem*>(factory(FILESYSTEM_INTERFACE_VERSION, nullptr)) : nullptr;

    if (!pFileSystem)
    {
        std::cerr << "cannot get interface \"" FILESYSTEM_INTERFACE_VERSION "\" from " << s_FileSystemModuleName << '\n';
        return nullptr;
    }

    pFileSystem->Mount();

    return pFileSystem;
}

//The fallback_dir of a game's liblist.gam, empty without one.
static std::string ReadFallbackGame(const std::filesystem::path& baseDirectory, const std::string& game)
{
    static const char s_FallbackKey[] = "fallback_dir";

    std::vector<std::uint8_t> file;

    if (!ReadLocalFile(baseDirectory / game / "liblist.gam", file))
        return {};

    const std::string text(file.begin(), file.end());
    std::size_t       lineStart = 0;

    while (lineStart < text.size())
    {
        auto lineEnd = text.find('\n', lineStart);

        if (lineEnd == std::string::npos)
            lineEnd = text.size();

        const auto line = text.substr(lineStart, lineEnd - lineStart);
        lineStart       = lineEnd + 1;

        if (line.size() < sizeof(s_FallbackKey) - 1 || !std::equal(s_FallbackKey, s_FallbackKey + sizeof(s_FallbackKey) - 1, line.begin(), [](char a, char b) {
                return std::tolower(static_cast<unsigned char>(a)) == std::tolower(static_cast<unsigned char>(b));
            }))
            continue;

        const auto start = line.find('"');
        const auto end   = start == std::string::npos ? std::string::npos : line.find('"', start + 1);

        return end == std::string::npos ? std::string() : line.substr(start + 1, end - start - 1);
    }

    return {};
}

//The search paths FileSystem_SetGameDirectory mounts for game, for an English, non-low-violence installation: the
//game's _addon (with -addons), _hd (unless -nohdmodels), the game itself and its _downloads, the fallback_dir chain of
//liblist.gam, then the default game's _hd, the base directory and the default game.
static void MountGameSearchPaths(IFileSystem* pFileSystem, const std::filesystem::path& baseDirectory, const std::string& game, bool bAddons, bool bHDModels)
{
    auto addPath = [pFileSystem, &baseDirectory](const std::string& directory, const char* szPathID) {
        pFileSystem->AddSearchPath((directory.empty() ? baseDirectory : baseDirectory / directory).string().c_str(), szPathID);
    };

    if (bAddons)
        addPath(game + "_addon", "GAME");

    if (bHDModels)
        addPath(game + "_hd", "GAME");

    addPath(game, "GAME");
    addPath(game + "_downloads", "GAMEDOWNLOAD");

    //The engine follows fallback directories until valve.
    std::set<std::string> visited{game};

    for (auto fallback = ReadFallbackGame(baseDirectory, game); !fallback.empty() && visited.insert(fallback).second; fallback = ReadFallbackGame(baseDirectory, fallback))
    {
        addPath(fallback, "GAME_FALLBACK");

        if (fallback == s_DefaultGame)
            break;
    }

    if (bHDModels)
        addPath(std::string(s_DefaultGame) + "_hd", "DEFAULTGAME");

    addPath({}, "BASE");
    addPath(s_DefaultGame, "DEFAULTGAME");
}

//Closes a file of the game's file system.
struct GameFileCloser
{
    IFileSystem* pFileSystem{};

    void operator()(void* hFile) const
    {
        pFileSystem->Close(hFile);
    }
};

static bool ReadGameFile(IFileSystem* pFileSystem, const std::string& relativePath, std::vector<std::uint8_t>& bytes)
{
    const auto hFile = std::unique_ptr<void, GameFileCloser>(pFileSystem->Open(relativePath.c_str(), "rb"), GameFileCloser{pFileSystem});

    if (!hFile)
        return false;

    bytes.resize(pFileSystem->Size(hFile.get()));

    return bytes.empty() || pFileSystem->Read(bytes.data(), bytes.size(), hFile.get()) == static_cast<int>(bytes.size());
}

//The next token of the entity lump as the engine's COM_Parse reads it: quoted strings, the single characters {}()':, or
//words. Empty at the end.
static std::string ParseEntityToken(const char*& pText, const char* pEnd)
{
    static const char s_SingleCharacters[] = "{}()':";

    while (pText < pEnd)
    {
        while (pText < pEnd && static_cast<unsigned char>(*pText) <= ' ')
            ++pText;

        if (pEnd - pText >= 2 && pText[0] == '/' && pText[1] == '/')
        {
            while (pText < pEnd && *pText != '\n')
                ++pText;

            continue;
        }

        break;
    }

    if (pText >= pEnd)
        return {};

    std::string token;

    if (*pText == '"')
    {
        ++pText;

        while (pText < pEnd && *pText != '"')
            token.push_back(*pText++);

        if (pText < pEnd)
            ++pText;

        return token;
    }

    if (std::strchr(s_SingleCharacters, *pText))
        return std::string(1, *pText++);

    while (pText < pEnd && static_cast<unsigned char>(*pText) > ' ' && !std::strchr(s_SingleCharacters, *pText))
        token.push_back(*pText++);

    return token;
}

//The "wad" value of the BSP's first entity, as the engine's Mod_LoadEntities finds it; empty without one.
static std::string FindWorldspawnWADList(const std::vector<std::uint8_t>& bsp, GoldSrcRender::BSPLayout layout)
{
    if (bsp.size() < s_BSPEntityLumpEndBytes)
        return {};

    const auto    lump = layout == GoldSrcRender::BSPLayout::BlueShift ? s_BlueShiftEntityLump : s_BSPEntityLump;
    std::uint32_t entry[2]{};
    std::memcpy(entry, bsp.data() + s_BSPLumpTableOffset + lump * s_BSPLumpEntryBytes, sizeof(entry));

    const std::uint64_t offset = entry[0];
    const std::uint64_t length = entry[1];

    if (offset > bsp.size() || length > bsp.size() - offset)
        return {};

    const auto* pText = reinterpret_cast<const char*>(bsp.data() + offset);
    const auto* pEnd  = pText + length;

    for (auto token = ParseEntityToken(pText, pEnd); !token.empty() && token != "}"; token = ParseEntityToken(pText, pEnd))
    {
        if (token == "wad")
            return ParseEntityToken(pText, pEnd);
    }

    return {};
}

//The WAD files of a "wad" value as the engine's TEX_InitFromWad opens them: entries separated by ';', each reduced to its
//file name with the .wad extension; the decal WADs are skipped.
static std::vector<std::string> GetWADFileNames(const std::string& wadList)
{
    std::vector<std::string> names;
    std::size_t              start = 0;

    while (start <= wadList.size())
    {
        auto end = wadList.find(';', start);

        if (end == std::string::npos)
            end = wadList.size();

        auto entry = wadList.substr(start, end - start);
        std::replace(entry.begin(), entry.end(), '\\', '/');

        const auto separator = entry.find_last_of('/');

        if (separator != std::string::npos)
            entry = entry.substr(separator + 1);

        const auto extension = entry.find_last_of('.');

        if (extension != std::string::npos)
            entry = entry.substr(0, extension);

        if (!entry.empty() && entry.find("pldecal") == std::string::npos && entry.find("tempdecal") == std::string::npos)
            names.push_back(entry + ".wad");

        start = end + 1;
    }

    return names;
}

//A map name without directory or extension is looked up as maps/<name>.bsp, as the engine's map command does.
static std::string GetGameMapPath(const std::string& map)
{
    if (map.find_first_of("/\\") != std::string::npos || std::filesystem::path(map).has_extension())
        return map;

    return "maps/" + map + ".bsp";
}

//Extensions of a sky image the tool decodes, in the order the engine tries them (R_LoadSkys); the engine tries a DDS
//image first, which the tool does not decode.
static const char* const s_SkyImageExtensions[] = {"tga", "bmp"};

//Miptex requests are looked up in the WAD files in order. With the game's file system, skybox faces are the images
//gfx/env/<name>.tga or .bmp, decoded to RGBA8; detail images are not resolved.
class CWADTextureResolver final : public ITextureResolver
{
public:
    CWADTextureResolver(IUtilGoldSrcAssetConverter* pConverter, const std::vector<std::vector<std::uint8_t>>& wads, IFileSystem* pFileSystem) :
        m_pConverter(pConverter), m_Wads(wads), m_pFileSystem(pFileSystem)
    {
    }

    bool ResolveTexture(const TextureRequest& request, ResolvedTexture* pTexture) noexcept override
    {
        if (request.kind == TextureKind::SkyboxFace)
            return ResolveSkyboxFace(request.szName, *pTexture);

        if (request.kind != TextureKind::Miptex)
            return false;

        for (const auto& wad : m_Wads)
        {
            if (m_pConverter->FindWAD3Texture(wad.data(), wad.size(), request.szName, pTexture))
                return true;
        }

        return false;
    }

private:
    bool ResolveSkyboxFace(const char* szName, ResolvedTexture& texture) noexcept
    {
        if (!m_pFileSystem)
            return false;

        try
        {
            for (const auto* szExtension : s_SkyImageExtensions)
            {
                std::vector<std::uint8_t> file;

                if (!ReadGameFile(m_pFileSystem, std::string("gfx/env/") + szName + "." + szExtension, file) || file.empty())
                    continue;

                if (!DecodeImage(file.data(), file.size(), m_Image))
                    continue;

                texture.format    = ResolvedTextureFormat::RGBA8;
                texture.width     = m_Image.width;
                texture.height    = m_Image.height;
                texture.pData     = m_Image.texels.data();
                texture.dataBytes = m_Image.texels.size();

                return true;
            }
        }
        catch (const std::bad_alloc&)
        {
        }

        return false;
    }

    IUtilGoldSrcAssetConverter*                   m_pConverter{};
    const std::vector<std::vector<std::uint8_t>>& m_Wads;
    IFileSystem*                                  m_pFileSystem{};
    DecodedImage                                  m_Image;
};

//Check each directory before creating anything below it. Do not publish two spellings of the same game path,
//even on a case-sensitive volume.
static bool PrepareStudioPath(const std::filesystem::path& directory, const std::filesystem::path& relative)
{
    if (relative.empty() || relative.has_root_path())
        return false;

    std::filesystem::create_directories(directory);
    auto parent = std::filesystem::canonical(directory);
    for (auto it = relative.begin(); it != relative.end(); ++it)
    {
        if (it->empty() || *it == "." || *it == "..")
            return false;

        const auto name = it->u8string();
        for (const auto& entry : std::filesystem::directory_iterator(parent))
        {
            const auto existing = entry.path().filename().u8string();
            if (existing != name && EqualIgnoringCase(existing, name))
                return false;
        }

        const auto path   = parent / *it;
        const auto status = std::filesystem::symlink_status(path);
        if (std::next(it) == relative.end())
        {
            auto temporary = path;
            temporary += s_TemporaryFileExtension;
            return (!std::filesystem::exists(status) || std::filesystem::is_regular_file(status)) &&
                !std::filesystem::exists(std::filesystem::symlink_status(temporary));
        }

        if (!std::filesystem::exists(status))
            std::filesystem::create_directory(path);
        else if (!std::filesystem::is_directory(status) || std::filesystem::canonical(path) != path)
            return false;

        parent = path;
    }
    return false;
}

//Keep the previous files of a package, the GLB and its external images, until the manifest has been replaced. On a
//failed restore leave the backup in place.
class CStudioPublication
{
public:
    //Called before the file at path is written. The manifest, which is replaced last and at once, needs no backup.
    bool PrepareFile(const std::filesystem::path& path)
    {
        if (IsManifest(path))
            return true;

        auto& file  = m_Files.emplace_back();
        file.path   = path;
        file.backup = path;
        file.backup += ".bak";
        if (std::filesystem::exists(std::filesystem::symlink_status(file.backup)))
            return false;

        //A backup that cannot be completed is removed with the others.
        file.bBackup = std::filesystem::exists(path);
        return !file.bBackup || std::filesystem::copy_file(path, file.backup);
    }

    void FilePublished(const std::filesystem::path& path)
    {
        if (IsManifest(path))
            m_bManifestWritten = true;
        else
            m_Files.back().bWritten = true;
    }

    ~CStudioPublication()
    {
        for (const auto& file : m_Files)
        {
            if (file.bWritten && !m_bManifestWritten)
                Restore(file);
            else if (file.bBackup)
                RemoveBackup(file);
        }
    }

private:
    struct PublishedFile
    {
        std::filesystem::path path;
        std::filesystem::path backup;
        bool                  bBackup{};
        bool                  bWritten{};
    };

    static bool IsManifest(const std::filesystem::path& path)
    {
        return path.extension() == s_ManifestFileExtension;
    }

    static void Restore(const PublishedFile& file)
    {
        std::error_code error;
        if (file.bBackup)
            std::filesystem::rename(file.backup, file.path, error);
        else
            std::filesystem::remove(file.path, error);
        if (error)
            std::cerr << "could not restore the previous studio package, error " << error.value() << '\n';
    }

    static void RemoveBackup(const PublishedFile& file)
    {
        std::error_code error;
        std::filesystem::remove(file.backup, error);
        if (error)
            std::cerr << "could not remove studio backup, error " << error.value() << '\n';
    }

    std::vector<PublishedFile> m_Files;
    bool                       m_bManifestWritten{};
};

//Writes every file under the output directory, beside its path and then renamed over it, and remembers the asset's path, the first file written, and the
//manifest's, the last.
class CDirectoryOutputSink final : public IConversionOutputSink
{
public:
    explicit CDirectoryOutputSink(const std::filesystem::path& directory, CStudioPublication* pStudio = nullptr) :
        m_Directory(directory), m_pStudio(pStudio)
    {
    }

    bool WriteFile(const char* szRelativePath, const std::uint8_t* pData, std::uint64_t bytes) noexcept override
    {
        try
        {
            const auto relative = std::filesystem::u8path(szRelativePath);
            const auto path     = m_Directory / relative;

            std::error_code error;
            if (m_pStudio)
            {
                if (!PrepareStudioPath(m_Directory, relative))
                    return false;
                if (!m_pStudio->PrepareFile(path))
                    return false;
            }
            else
            {
                std::filesystem::create_directories(path.parent_path(), error);
            }

            if (m_AssetPath.empty())
                m_AssetPath = path;
            m_LastPath = path;

            auto temporaryPath = path;
            temporaryPath += s_TemporaryFileExtension;

            if (!WriteLocalFile(temporaryPath, pData, bytes))
            {
                std::filesystem::remove(temporaryPath, error);
                return false;
            }

            std::filesystem::rename(temporaryPath, path, error);

            if (error)
            {
                std::filesystem::remove(temporaryPath, error);
                return false;
            }

            if (m_pStudio)
                m_pStudio->FilePublished(path);

            return true;
        }
        catch (const std::exception&)
        {
            return false;
        }
    }

    const std::filesystem::path& GetAssetPath() const
    {
        return m_AssetPath;
    }

    const std::filesystem::path& GetLastPath() const
    {
        return m_LastPath;
    }

private:
    std::filesystem::path m_Directory;
    std::filesystem::path m_AssetPath;
    std::filesystem::path m_LastPath;
    CStudioPublication*   m_pStudio{};
};

class CConsoleDiagnosticSink final : public IDiagnosticSink
{
public:
    void OnDiagnostic(const DiagnosticView& diagnostic) noexcept override
    {
        std::cerr << GetSeverityName(diagnostic.severity) << ": " << diagnostic.szMessage << '\n';
    }
};

//Whether path, resolved through the links of the directories that exist, lies inside directory: the files of a package
//may not reach outside it through a linked directory.
static bool IsInsideDirectory(const std::filesystem::path& directory, const std::filesystem::path& path)
{
    std::error_code error;
    const auto      root = std::filesystem::weakly_canonical(directory, error);

    if (error)
        return false;

    const auto resolved = std::filesystem::weakly_canonical(path, error);

    if (error)
        return false;

    const auto relative = resolved.lexically_relative(root);

    return !relative.empty() && *relative.begin() != "." && *relative.begin() != "..";
}

//Reads the files of a package by their paths relative to its manifest's directory, as UpdateShadowProxy asks for them;
//a file outside the directory is not read.
class CPackageFileReader final : public IConversionFileReader
{
public:
    explicit CPackageFileReader(std::filesystem::path directory) :
        m_Directory(std::move(directory))
    {
    }

    bool ReadFile(const char* szPath, const std::uint8_t** ppData, std::uint64_t* pBytes) noexcept override
    {
        try
        {
            const auto path  = m_Directory / std::filesystem::u8path(szPath);
            const bool bRead = IsInsideDirectory(m_Directory, path) && ReadLocalFile(path, m_Bytes);

            *ppData = m_Bytes.data();
            *pBytes = m_Bytes.size();

            return bRead;
        }
        catch (...)
        {
            return false;
        }
    }

private:
    std::filesystem::path     m_Directory;
    std::vector<std::uint8_t> m_Bytes;
};

//A file of a conversion or of a package update held back: its path and, once written, its bytes.
struct HeldFile
{
    bool                      bHeld{};
    std::string               path;
    std::vector<std::uint8_t> bytes;
};

//Holds back the files of a map conversion the shadow proxy rules decide on, the proxy, its report and the manifest, at
//the paths the converter gives them for the resource, and passes every other file on: the package keeps its manifest
//and proxy until UpdateShadowProxy has read them.
class CShadowProxyHoldingSink final : public IConversionOutputSink
{
public:
    CShadowProxyHoldingSink(IConversionOutputSink& output, const std::string& resourceName) :
        m_Output(output)
    {
        const auto assetPath = resourceName + s_PackagePathSeparator + resourceName;

        m_Proxy.path    = assetPath + s_ShadowProxyExtension;
        m_Report.path   = assetPath + s_ShadowProxyReportExtension;
        m_Manifest.path = resourceName + s_ManifestExtension;
    }

    bool WriteFile(const char* szRelativePath, const std::uint8_t* pData, std::uint64_t bytes) noexcept override
    {
        try
        {
            auto* pHeld = FindHeldFile(szRelativePath);

            if (!pHeld)
                return m_Output.WriteFile(szRelativePath, pData, bytes);

            pHeld->bHeld = true;
            pHeld->bytes.assign(pData, pData + bytes);

            return true;
        }
        catch (...)
        {
            return false;
        }
    }

    const HeldFile& GetProxy() const
    {
        return m_Proxy;
    }

    const HeldFile& GetReport() const
    {
        return m_Report;
    }

    const HeldFile& GetManifest() const
    {
        return m_Manifest;
    }

private:
    HeldFile* FindHeldFile(std::string_view path)
    {
        for (auto* pHeld : {&m_Proxy, &m_Report, &m_Manifest})
        {
            if (path == pHeld->path)
                return pHeld;
        }

        return nullptr;
    }

    IConversionOutputSink& m_Output;
    HeldFile               m_Proxy;
    HeldFile               m_Report;
    HeldFile               m_Manifest;
};

//Keeps the files UpdateShadowProxy writes until it has succeeded, then publishes them in their order: a failed request
//leaves the package as it was.
class CPackageUpdateSink final : public IConversionOutputSink
{
public:
    explicit CPackageUpdateSink(std::filesystem::path directory) :
        m_Directory(std::move(directory))
    {
    }

    bool WriteFile(const char* szRelativePath, const std::uint8_t* pData, std::uint64_t bytes) noexcept override
    {
        try
        {
            HeldFile file;
            file.bHeld = true;
            file.path  = szRelativePath;
            file.bytes.assign(pData, pData + bytes);
            m_Files.push_back(std::move(file));

            return true;
        }
        catch (...)
        {
            return false;
        }
    }

    //Writes the files kept to output, each inside the package's directory. False with a message on stderr at the first
    //that cannot be written.
    bool Publish(IConversionOutputSink& output) const
    {
        for (const auto& file : m_Files)
        {
            if (!IsInsideDirectory(m_Directory, m_Directory / std::filesystem::u8path(file.path)))
            {
                std::cerr << file.path << " is outside the package's directory\n";
                return false;
            }

            if (!output.WriteFile(file.path.c_str(), file.bytes.data(), file.bytes.size()))
            {
                std::cerr << "cannot write " << file.path << '\n';
                return false;
            }
        }

        return true;
    }

private:
    std::filesystem::path m_Directory;
    std::vector<HeldFile> m_Files;
};

//What the console prints for the outcome of a shadow proxy update.
static const char* GetShadowProxyOutcomeName(ShadowProxyOutcome outcome)
{
    switch (outcome)
    {
        case ShadowProxyOutcome::Generated:
            return "generated";
        case ShadowProxyOutcome::Restamped:
            return "edited proxy kept, stamped with the world model";
        case ShadowProxyOutcome::Diverged:
            return "edited proxy kept but stale, new proxy written beside it";
        case ShadowProxyOutcome::Adopted:
            return "edited proxy adopted";
        case ShadowProxyOutcome::None:
            break;
    }

    return "none";
}

//The previous manifest of a package, which a conversion replaces: none when there is no file, false with a message on
//stderr when there is one that cannot be read.
static bool ReadPreviousManifest(const std::filesystem::path& path, bool& bPrevious, std::vector<std::uint8_t>& bytes)
{
    //A path that does not exist, or whose directory does not, gives an error code and a status of no file.
    std::error_code error;
    bPrevious = std::filesystem::exists(std::filesystem::symlink_status(path, error));

    if (bPrevious && !ReadLocalFile(path, bytes))
    {
        std::cerr << "cannot read the previous manifest " << path.string() << '\n';
        return false;
    }

    return true;
}

//Writes the files a map conversion held back into the output directory as the rebuild rules decide, against the
//package as it still is. False with a message on stderr when they cannot be written.
static bool ReconcileShadowProxy(IUtilGoldSrcAssetConverter* pConverter, const std::filesystem::path& outputDirectory, const CShadowProxyHoldingSink& held, IConversionOutputSink& outputSink, IDiagnosticSink& diagnosticSink, ShadowProxySummary& summary)
{
    const auto& manifest = held.GetManifest();
    const auto& proxy    = held.GetProxy();
    const auto& report   = held.GetReport();

    if (!manifest.bHeld)
    {
        std::cerr << "the conversion wrote no manifest " << manifest.path << '\n';
        return false;
    }

    std::vector<std::uint8_t> previous;
    bool                      bPrevious{};

    if (!ReadPreviousManifest(outputDirectory / std::filesystem::u8path(manifest.path), bPrevious, previous))
        return false;

    CPackageFileReader reader(outputDirectory);
    CPackageUpdateSink updateSink(outputDirectory);

    ShadowProxyRequestView request;
    request.command                = ShadowProxyCommand::Reconcile;
    request.szManifestPath         = manifest.path.c_str();
    request.pFileReader            = &reader;
    request.pPreviousManifest      = bPrevious ? previous.data() : nullptr;
    request.previousManifestBytes  = bPrevious ? previous.size() : 0;
    request.pConvertedManifest     = manifest.bytes.data();
    request.convertedManifestBytes = manifest.bytes.size();
    request.pGeneratedProxy        = proxy.bHeld ? proxy.bytes.data() : nullptr;
    request.generatedProxyBytes    = proxy.bytes.size();
    request.pGeneratedReport       = report.bHeld ? report.bytes.data() : nullptr;
    request.generatedReportBytes   = report.bytes.size();
    request.pOutputSink            = &updateSink;
    request.pDiagnosticSink        = &diagnosticSink;

    summary = pConverter->UpdateShadowProxy(request);

    if (summary.error != ConversionError::None)
    {
        std::cerr << "the shadow proxy rules could not be applied: " << summary.szErrorMessage << '\n';
        return false;
    }

    return updateSink.Publish(outputSink);
}

//Rebuilds or adopts the shadow proxy of the package whose manifest is manifestPath, in place.
static int UpdatePackageShadowProxy(IUtilGoldSrcAssetConverter* pConverter, ShadowProxyCommand command, const std::filesystem::path& manifestPath, float thickness, float chunkSize)
{
    const auto directory    = manifestPath.has_parent_path() ? manifestPath.parent_path() : std::filesystem::path(".");
    const auto manifestName = manifestPath.filename().u8string();

    CPackageFileReader     reader(directory);
    CPackageUpdateSink     updateSink(directory);
    CDirectoryOutputSink   outputSink(directory);
    CConsoleDiagnosticSink diagnosticSink;

    ShadowProxyRequestView request;
    request.command         = command;
    request.szManifestPath  = manifestName.c_str();
    request.pFileReader     = &reader;
    request.thickness       = thickness;
    request.chunkSize       = chunkSize;
    request.pOutputSink     = &updateSink;
    request.pDiagnosticSink = &diagnosticSink;

    const auto summary = pConverter->UpdateShadowProxy(request);

    if (summary.error != ConversionError::None)
    {
        std::cerr << "shadow proxy " << (command == ShadowProxyCommand::Adopt ? s_AdoptCommand : s_RebuildCommand) << " failed: " << summary.szErrorMessage << '\n';
        return EXIT_FAILURE;
    }

    if (!updateSink.Publish(outputSink))
        return EXIT_FAILURE;

    std::cout << manifestPath.string() << '\n'
              << "  shadow proxy " << GetShadowProxyOutcomeName(summary.outcome) << ", caster digest " << summary.szCasterDigest << '\n'
              << "  warnings " << summary.warningCount << '\n';

    return EXIT_SUCCESS;
}

//Reads the images a model's material file names: through the game's file system, or from a local game directory, whose
//file names are found whatever their case. Without either, it has no files.
class CGameFileReader final : public IConversionFileReader
{
public:
    CGameFileReader(IFileSystem* pFileSystem, std::optional<std::filesystem::path> gameDirectory) :
        m_pFileSystem(pFileSystem), m_GameDirectory(std::move(gameDirectory))
    {
    }

    bool ReadFile(const char* szPath, const std::uint8_t** ppData, std::uint64_t* pBytes) noexcept override
    {
        try
        {
            bool bRead{};

            if (m_pFileSystem)
            {
                bRead = ReadGameFile(m_pFileSystem, szPath, m_Bytes);
            }
            else if (m_GameDirectory)
            {
                const auto path = FindGameFileIgnoringCase(*m_GameDirectory, szPath);
                bRead           = !path.empty() && ReadLocalFile(path, m_Bytes);
            }

            *ppData = m_Bytes.data();
            *pBytes = m_Bytes.size();

            return bRead;
        }
        catch (...)
        {
            return false;
        }
    }

private:
    IFileSystem*                         m_pFileSystem{};
    std::optional<std::filesystem::path> m_GameDirectory;
    std::vector<std::uint8_t>            m_Bytes;
};

//Where a file beside a model is: whether it exists, a game path found by the file system, or a local path found
//whatever its case, as the game's file system finds files, which localPath then holds.
struct ModelFileLocation
{
    bool                  bFound{};
    std::filesystem::path localPath;
};

static ModelFileLocation FindModelFile(IFileSystem* pFileSystem, const std::string& path)
{
    ModelFileLocation location;

    if (pFileSystem)
    {
        location.bFound = pFileSystem->FileExists(path.c_str());
    }
    else
    {
        location.localPath = FindLocalFileIgnoringCase(std::filesystem::u8path(path));
        location.bFound    = !location.localPath.empty();
    }

    return location;
}

//Reads the file at path, which FindModelFile found at location, into bytes.
static bool ReadModelFile(IFileSystem* pFileSystem, const std::string& path, const ModelFileLocation& location, std::vector<std::uint8_t>& bytes)
{
    return pFileSystem ? ReadGameFile(pFileSystem, path, bytes) : ReadLocalFile(location.localPath, bytes);
}

//Converts the model at modelPath, a game path with the file system and a local path without, into the output directory.
//options and szGlassTextures are the request's (see MDLConversionRequestView).
static int ConvertModel(
    IUtilGoldSrcAssetConverter*  pConverter,
    IFileSystem*                 pFileSystem,
    const std::string&           modelPath,
    std::string                  sourceModelPath,
    const MDLConversionOptions&  options,
    const char*                  szGlassTextures,
    const std::filesystem::path& outputDirectory)
{
    std::vector<std::uint8_t> model;

    if (pFileSystem ? !ReadGameFile(pFileSystem, modelPath, model) : !ReadLocalFile(std::filesystem::u8path(modelPath), model))
    {
        std::cerr << "cannot read " << modelPath << '\n';
        return EXIT_FAILURE;
    }

    if (!FitsRequest(model))
    {
        std::cerr << modelPath << " is too large\n";
        return EXIT_FAILURE;
    }

    if (sourceModelPath.empty())
        sourceModelPath = pFileSystem ? std::filesystem::u8path(modelPath).generic_u8string() : FindSourceModelPath(std::filesystem::u8path(modelPath));

    if (sourceModelPath.empty())
    {
        std::cerr << modelPath << " is not in a models directory: give its game path with --source-model\n";
        return EXIT_FAILURE;
    }

    std::vector<std::uint8_t> textureModel;

    if (HasNoTextures(model))
    {
        const auto textureModelPath = GetTextureModelPath(modelPath);

        const auto location = FindModelFile(pFileSystem, textureModelPath);

        //A missing T.mdl leaves the model untextured, which the converter reports; one that exists must be read.
        if (!location.bFound)
            std::cerr << "cannot find " << textureModelPath << ", the model's textures\n";
        else if (!ReadModelFile(pFileSystem, textureModelPath, location, textureModel) || textureModel.empty() || !FitsRequest(textureModel))
        {
            std::cerr << "cannot read " << textureModelPath << ", the model's textures\n";
            return EXIT_FAILURE;
        }
    }

    //A missing material file leaves the model as its files are; an empty one sets nothing.
    std::vector<std::uint8_t> materialFile;
    const auto                materialFilePath = GetMaterialFilePath(modelPath);

    const auto materialLocation = FindModelFile(pFileSystem, materialFilePath);

    if (materialLocation.bFound && (!ReadModelFile(pFileSystem, materialFilePath, materialLocation, materialFile) || !FitsRequest(materialFile)))
    {
        std::cerr << "cannot read " << materialFilePath << ", the model's material file\n";
        return EXIT_FAILURE;
    }

    const auto gameDirectory = pFileSystem ? std::nullopt : FindLocalGameDirectory(std::filesystem::u8path(modelPath), sourceModelPath);

    if (!materialFile.empty() && !pFileSystem && !gameDirectory)
        std::cerr << modelPath << " is not at its game path " << sourceModelPath << ": the images its material file names are not read\n";

    CStudioPublication     publication;
    CDirectoryOutputSink   outputSink(outputDirectory, &publication);
    CConsoleDiagnosticSink diagnosticSink;
    CGameFileReader        fileReader(pFileSystem, gameDirectory);

    MDLConversionRequestView request;
    request.pModelFile            = model.data();
    request.modelFileBytes        = static_cast<std::uint32_t>(model.size());
    request.pTextureModelFile     = textureModel.empty() ? nullptr : textureModel.data();
    request.textureModelFileBytes = static_cast<std::uint32_t>(textureModel.size());
    request.pMaterialFile         = materialFile.empty() ? nullptr : materialFile.data();
    request.materialFileBytes     = static_cast<std::uint32_t>(materialFile.size());
    request.pFileReader           = &fileReader;
    request.options               = options;
    request.szSourceModelPath     = sourceModelPath.c_str();
    request.pOutputSink           = &outputSink;
    request.pDiagnosticSink       = &diagnosticSink;
    request.szGlassTextures       = szGlassTextures;

    const auto summary = pConverter->ConvertMDL(request);

    if (summary.error != ConversionError::None)
    {
        std::cerr << "conversion failed: " << summary.szErrorMessage << '\n';
        return EXIT_FAILURE;
    }

    const auto& statistics = summary.statistics;

    std::cout << outputSink.GetAssetPath().string() << '\n'
              << "  manifest " << outputSink.GetLastPath().string() << '\n'
              << "  bones " << statistics.boneCount << ", bodyparts " << statistics.bodyPartCount << ", submodels " << statistics.submodelCount << " (" << statistics.emptySubmodelCount << " empty)\n"
              << "  meshes " << statistics.meshCount << " (" << statistics.undrawnMeshCount << " undrawn), primitives " << statistics.primitiveCount << ", triangles " << statistics.triangleCount
              << ", vertices " << statistics.vertexCount << " of " << statistics.sourceVertexCount << '\n'
              << "  textures " << statistics.textureCount << ", skin families " << statistics.skinFamilyCount << ", material file textures " << statistics.materialTextureCount << ", images "
              << statistics.materialImageCount << '\n'
              << "  warnings " << summary.warningCount << ", cache key " << summary.szCacheKey << '\n';

    return EXIT_SUCCESS;
}

int main(int argc, char** argv)
{
    std::string                        input;
    std::filesystem::path              outputDirectory = ".";
    std::filesystem::path              baseDirectory;
    std::string                        game = s_DefaultGame;
    bool                               bAddons{};
    bool                               bHDModels{true};
    std::vector<std::filesystem::path> wadPaths;
    std::vector<std::filesystem::path> wadDirectories;
    std::string                        sourceModelPath;
    bool                               bMapOptions{};
    BSPConversionRequestView           request;
    std::string                        shadowProxyCommand;
    bool                               bConversionOptions{};
    bool                               bShadowProxyParameters{};
    float                              shadowProxyThickness{};
    float                              shadowProxyChunkSize{};
    bool                               bAutoExposureMinEV{}, bAutoExposureMaxEV{};
    std::filesystem::path              glassTexturesPath;
    std::filesystem::path              surfaceMaterialsPath;
    std::filesystem::path              waterNormalMapPath;

    for (int i = 1; i < argc; ++i)
    {
        const std::string argument = argv[i];
        const bool        bValue   = i + 1 < argc;

        if (argument == "--help" || argument == "-h")
        {
            PrintUsage(std::cout);
            return EXIT_SUCCESS;
        }

        if (std::find(std::begin(s_MapOptions), std::end(s_MapOptions), argument) != std::end(s_MapOptions))
            bMapOptions = true;

        //--shadow-proxy takes the shadow proxy parameters only.
        const bool bShadowProxyParameter = argument == "--shadow-proxy-thickness" || argument == "--shadow-proxy-chunk-size";

        if (bShadowProxyParameter)
            bShadowProxyParameters = true;
        else if (argument[0] == '-' && argument != "--shadow-proxy")
            bConversionOptions = true;

        if (argument == "--shadow-proxy" && bValue && shadowProxyCommand.empty())
            shadowProxyCommand = argv[++i];
        else if (argument == "-o" && bValue)
            outputDirectory = argv[++i];
        else if (argument == "-basedir" && bValue)
            baseDirectory = argv[++i];
        else if (argument == "-game" && bValue)
            game = argv[++i];
        else if (argument == "-addons")
            bAddons = true;
        else if (argument == "-nohdmodels")
            bHDModels = false;
        else if (argument == "--source-model" && bValue)
            sourceModelPath = argv[++i];
        else if (argument == "--wad" && bValue)
            wadPaths.emplace_back(argv[++i]);
        else if (argument == "--wad-dir" && bValue)
            wadDirectories.emplace_back(argv[++i]);
        else if (argument == "--gltf")
            request.options.format = OutputFormat::GLTF;
        else if (argument == "--blueshift" || argument == "--svengine")
        {
            //A map has one layout.
            if (request.asset.layout != GoldSrcRender::BSPLayout::GoldSrc)
                return Usage();

            request.asset.layout = argument == "--blueshift" ? GoldSrcRender::BSPLayout::BlueShift : GoldSrcRender::BSPLayout::SvEngine;
        }
        else if (argument == "--external-textures")
            request.options.bEmbedTextures = false;
        else if (argument == "--visibility")
            request.options.bEmbedBSPVisibilityData = true;
        else if (argument == "--collision")
            request.options.bEmbedBSPCollisionData = true;
        else if (argument == "--no-area-lights")
            request.options.bExportAreaLights = false;
        else if (argument == "--no-sky-environment-map")
            request.options.bExportSkyEnvironmentMap = false;
        else if (argument == "--sky-box-geometry")
            request.options.bExportSkyBoxGeometry = true;
        else if (argument == "--no-shadow-proxy")
            request.options.bExportShadowProxy = false;
        else if (argument == "--shadow-proxy-thickness" && bValue)
        {
            float      thickness{};
            const bool bParsed = ParseNonnegativeFloat(argv[++i], thickness);

            if (!bParsed || !(thickness > 0))
            {
                std::cerr << argument << " must be a finite float above 0\n";
                return EXIT_FAILURE;
            }

            request.options.shadowProxyThickness = thickness;
            shadowProxyThickness                 = thickness;
        }
        else if (argument == "--shadow-proxy-chunk-size" && bValue)
        {
            float      chunkSize{};
            const bool bParsed = ParseNonnegativeFloat(argv[++i], chunkSize);

            if (!bParsed || chunkSize < MinShadowProxyChunkSize)
            {
                std::cerr << argument << " must be a finite float of at least " << MinShadowProxyChunkSize << "\n";
                return EXIT_FAILURE;
            }

            request.options.shadowProxyChunkSize = chunkSize;
            shadowProxyChunkSize                 = chunkSize;
        }
        else if (argument == "--area-lights-per-group" && bValue)
        {
            const auto* szValue = argv[++i];
            char*       pEnd{};
            errno            = 0;
            const auto count = std::strtoul(szValue, &pEnd, 10);
            if (pEnd == szValue || *pEnd || errno == ERANGE || count < 1 || count > 64)
                return Usage();
            request.options.maxAreaLightsPerGroup = static_cast<std::uint32_t>(count);
        }
        else if (argument == "--scale" && bValue)
            request.options.scaleFactor = std::strtof(argv[++i], nullptr);
        else if ((argument == "--emissive-scale" || argument == "--point-light-intensity-scale" || argument == "--environment-light-intensity-scale" || argument == "--sky-radiance-scale") && bValue)
        {
            float      scale{};
            const bool bParsed = ParseNonnegativeFloat(argv[++i], scale);

            if (!bParsed)
            {
                std::cerr << argument << " must be a finite nonnegative float\n";
                return EXIT_FAILURE;
            }

            if (argument == "--emissive-scale")
                request.options.emissiveScale = scale;
            else if (argument == "--point-light-intensity-scale")
                request.options.pointLightIntensityScale = scale;
            else if (argument == "--environment-light-intensity-scale")
                request.options.environmentLightIntensityScale = scale;
            else
                request.options.skyRadianceScale = scale;
        }
        else if (argument == "--environment-light-angular-size" && bValue)
        {
            float      degrees{};
            const bool bParsed = ParseNonnegativeFloat(argv[++i], degrees);

            if (!bParsed || degrees > MaxEnvironmentLightAngularSizeDegrees)
            {
                std::cerr << argument << " must be a finite float in [0, " << MaxEnvironmentLightAngularSizeDegrees << "] degrees\n";
                return EXIT_FAILURE;
            }

            request.options.environmentLightAngularSizeDegrees = degrees;
        }
        else if (argument == "--baseline-exposure-ev" && bValue)
        {
            float      ev{};
            const bool bParsed = ParseFiniteFloat(argv[++i], ev);

            if (!bParsed || ev < MinBaselineExposureEV || ev > MaxBaselineExposureEV)
            {
                std::cerr << argument << " must be a finite float in [" << MinBaselineExposureEV << ", " << MaxBaselineExposureEV << "] EV\n";
                return EXIT_FAILURE;
            }

            request.options.baselineExposureEV = ev;
        }
        else if (argument == "--auto-exposure-key" && bValue)
        {
            float      key{};
            const bool bParsed = ParseFiniteFloat(argv[++i], key);

            if (!bParsed || !(key > 0))
            {
                std::cerr << argument << " must be a finite float above 0\n";
                return EXIT_FAILURE;
            }

            request.options.autoExposure.bKey = true;
            request.options.autoExposure.key  = key;
        }
        else if ((argument == "--auto-exposure-min-ev" || argument == "--auto-exposure-max-ev") && bValue)
        {
            float      ev{};
            const bool bParsed = ParseFiniteFloat(argv[++i], ev);

            if (!bParsed)
            {
                std::cerr << argument << " must be a finite float\n";
                return EXIT_FAILURE;
            }

            if (argument == "--auto-exposure-min-ev")
            {
                bAutoExposureMinEV                 = true;
                request.options.autoExposure.minEV = ev;
            }
            else
            {
                bAutoExposureMaxEV                 = true;
                request.options.autoExposure.maxEV = ev;
            }
        }
        else if ((argument == "--auto-exposure-brighten-time" || argument == "--auto-exposure-darken-time") && bValue)
        {
            float      seconds{};
            const bool bParsed = ParseNonnegativeFloat(argv[++i], seconds);

            if (!bParsed)
            {
                std::cerr << argument << " must be a finite nonnegative float\n";
                return EXIT_FAILURE;
            }

            if (argument == "--auto-exposure-brighten-time")
            {
                request.options.autoExposure.bBrightenTime       = true;
                request.options.autoExposure.brightenTimeSeconds = seconds;
            }
            else
            {
                request.options.autoExposure.bDarkenTime       = true;
                request.options.autoExposure.darkenTimeSeconds = seconds;
            }
        }
        else if ((argument == "--water-transmission" || argument == "--water-roughness") && bValue)
        {
            float      value{};
            const bool bParsed = ParseNonnegativeFloat(argv[++i], value);

            if (!bParsed || value > 1)
            {
                std::cerr << argument << " must be a finite float in [0, 1]\n";
                return EXIT_FAILURE;
            }

            if (argument == "--water-transmission")
                request.options.waterTransmissionFactor = value;
            else
                request.options.waterRoughness = value;
        }
        else if (argument == "--water-ior" && bValue)
        {
            float      ior{};
            const bool bParsed = ParseNonnegativeFloat(argv[++i], ior);

            if (!bParsed || ior < 1)
            {
                std::cerr << argument << " must be a finite float of at least 1\n";
                return EXIT_FAILURE;
            }

            request.options.waterIOR = ior;
        }
        else if (argument == "--water-attenuation-color" && bValue)
        {
            float      components[s_ColorComponents]{};
            const bool bParsed = ParseColor(argv[++i], components);

            if (!bParsed || !IsAttenuationColor(components))
            {
                std::cerr << argument << " must be three floats in (0, 1] separated by commas, as r,g,b\n";
                return EXIT_FAILURE;
            }

            std::copy(std::begin(components), std::end(components), std::begin(request.options.waterAttenuationColor));
        }
        else if (argument == "--water-attenuation-distance" && bValue)
        {
            float      distance{};
            const bool bParsed = ParseNonnegativeFloat(argv[++i], distance);

            if (!bParsed || !(distance > 0))
            {
                std::cerr << argument << " must be a finite float above 0\n";
                return EXIT_FAILURE;
            }

            request.options.waterAttenuationDistance = distance;
        }
        else if (argument == "--no-water-volumes")
            request.options.bExportWaterVolumes = false;
        else if (argument == "--no-water-ripples")
            request.options.bExportWaterRipples = false;
        else if (argument == "--water-normal-map" && bValue)
            waterNormalMapPath = std::filesystem::u8path(argv[++i]);
        else if (argument == "--water-ripple-strength" && bValue)
        {
            float      strength{};
            const bool bParsed = ParseNonnegativeFloat(argv[++i], strength);

            if (!bParsed || !(strength > 0))
            {
                std::cerr << argument << " must be a finite float above 0\n";
                return EXIT_FAILURE;
            }

            request.options.waterRippleStrength = strength;
        }
        else if (argument == "--glass-textures" && bValue)
            glassTexturesPath = std::filesystem::u8path(argv[++i]);
        else if (argument == "--no-glass")
            request.options.bExportGlass = false;
        else if (argument == "--no-glass-volumes")
            request.options.bExportGlassVolumes = false;
        else if (argument == "--surface-materials" && bValue)
            surfaceMaterialsPath = std::filesystem::u8path(argv[++i]);
        else if (input.empty() && argument[0] != '-')
            input = argument;
        else
            return Usage();
    }

    if (input.empty())
        return Usage();

    if (!shadowProxyCommand.empty())
    {
        const bool bRebuild = shadowProxyCommand == s_RebuildCommand;
        const bool bAdopt   = shadowProxyCommand == s_AdoptCommand;

        if ((!bRebuild && !bAdopt) || bConversionOptions || (bAdopt && bShadowProxyParameters))
            return Usage();

        auto* pConverter = LoadConverter();

        if (!pConverter)
            return EXIT_FAILURE;

        const auto command = bAdopt ? ShadowProxyCommand::Adopt : ShadowProxyCommand::Rebuild;

        return UpdatePackageShadowProxy(pConverter, command, std::filesystem::u8path(input), shadowProxyThickness, shadowProxyChunkSize);
    }

    const bool bModel = IsModelPath(input);

    if (bModel && bMapOptions)
    {
        std::cerr << "only -o, --scale, --source-model, --glass-textures, --no-glass and the file system options apply to models\n";
        return EXIT_FAILURE;
    }

    if (!bModel && !sourceModelPath.empty())
        return Usage();

    if (bAutoExposureMinEV != bAutoExposureMaxEV)
    {
        std::cerr << "--auto-exposure-min-ev and --auto-exposure-max-ev go together\n";
        return EXIT_FAILURE;
    }

    if (!request.options.bExportGlass && !glassTexturesPath.empty())
    {
        std::cerr << "--glass-textures and --no-glass exclude each other\n";
        return EXIT_FAILURE;
    }

    std::vector<std::uint8_t> glassTextures;
    std::vector<std::uint8_t> surfaceMaterials;

    if (!glassTexturesPath.empty())
    {
        if (!ReadListFile(glassTexturesPath, MaxGlassTextureListLength, glassTextures))
            return EXIT_FAILURE;

        request.szGlassTextures = reinterpret_cast<const char*>(glassTextures.data());
    }

    if (!surfaceMaterialsPath.empty())
    {
        if (!ReadListFile(surfaceMaterialsPath, MaxSurfaceMaterialListLength, surfaceMaterials))
            return EXIT_FAILURE;

        request.szSurfaceMaterials = reinterpret_cast<const char*>(surfaceMaterials.data());
    }

    if (!request.options.bExportWaterRipples && !waterNormalMapPath.empty())
    {
        std::cerr << "--water-normal-map and --no-water-ripples exclude each other\n";
        return EXIT_FAILURE;
    }

    //The converter decodes the image and refuses one that does not.
    std::vector<std::uint8_t> waterNormalMap;

    if (!waterNormalMapPath.empty())
    {
        if (!ReadLocalFile(waterNormalMapPath, waterNormalMap))
        {
            std::cerr << "cannot read " << waterNormalMapPath.u8string() << '\n';
            return EXIT_FAILURE;
        }

        if (waterNormalMap.empty() || waterNormalMap.size() > MaxWaterNormalMapBytes)
        {
            std::cerr << waterNormalMapPath.u8string() << " is empty or longer than " << MaxWaterNormalMapBytes << " bytes\n";
            return EXIT_FAILURE;
        }

        request.pWaterNormalMap     = waterNormalMap.data();
        request.waterNormalMapBytes = static_cast<std::uint32_t>(waterNormalMap.size());
    }

    request.options.autoExposure.bLimits = bAutoExposureMinEV;

    auto* pConverter = LoadConverter();

    if (!pConverter)
        return EXIT_FAILURE;

    IFileSystem* pFileSystem{};

    if (!baseDirectory.empty())
    {
        pFileSystem = LoadFileSystem();

        if (!pFileSystem)
            return EXIT_FAILURE;

        MountGameSearchPaths(pFileSystem, std::filesystem::absolute(baseDirectory), game, bAddons, bHDModels);
    }

    if (bModel)
    {
        MDLConversionOptions modelOptions;
        modelOptions.scaleFactor  = request.options.scaleFactor;
        modelOptions.bExportGlass = request.options.bExportGlass;

        return ConvertModel(pConverter, pFileSystem, input, sourceModelPath, modelOptions, request.szGlassTextures, outputDirectory);
    }

    const auto mapPath = pFileSystem ? GetGameMapPath(input) : input;

    std::vector<std::uint8_t> file;

    if (pFileSystem ? !ReadGameFile(pFileSystem, mapPath, file) : !ReadLocalFile(std::filesystem::u8path(mapPath), file))
    {
        std::cerr << "cannot read " << mapPath << '\n';
        return EXIT_FAILURE;
    }

    if (!FitsRequest(file))
    {
        std::cerr << mapPath << " is too large\n";
        return EXIT_FAILURE;
    }

    for (const auto& directory : wadDirectories)
    {
        if (!AddDirectoryWADs(directory, wadPaths))
            return EXIT_FAILURE;
    }

    std::vector<std::vector<std::uint8_t>> wads;

    if (pFileSystem)
    {
        for (const auto& wadName : GetWADFileNames(FindWorldspawnWADList(file, request.asset.layout)))
        {
            wads.emplace_back();

            if (!ReadGameFile(pFileSystem, wadName, wads.back()))
            {
                std::cerr << "cannot read " << wadName << " from the game's search paths\n";
                wads.pop_back();
            }
        }
    }

    for (const auto& wadPath : wadPaths)
    {
        wads.emplace_back();

        if (!ReadLocalFile(wadPath, wads.back()))
        {
            std::cerr << "cannot read " << wadPath.string() << '\n';
            wads.pop_back();
        }
    }

    const auto identifier   = std::filesystem::u8path(mapPath).filename().u8string();
    const auto resourceName = std::filesystem::u8path(mapPath).stem().u8string();
    const auto sourcePath   = std::filesystem::u8path(mapPath).generic_u8string();

    //The converter puts the asset into a directory named after the resource, and the manifest beside it.
    CWADTextureResolver     resolver(pConverter, wads, pFileSystem);
    CDirectoryOutputSink    outputSink(outputDirectory);
    CShadowProxyHoldingSink holdingSink(outputSink, resourceName);
    CConsoleDiagnosticSink  diagnosticSink;

    request.asset.szIdentifier = identifier.c_str();
    request.asset.pFile        = file.data();
    request.asset.fileBytes    = static_cast<std::uint32_t>(file.size());
    request.pTextureResolver   = &resolver;
    request.szResourceName     = resourceName.c_str();
    request.szSourcePath       = sourcePath.c_str();
    request.pOutputSink        = &holdingSink;
    request.pDiagnosticSink    = &diagnosticSink;

    const auto summary = pConverter->ConvertBSP(request);

    if (summary.error != ConversionError::None)
    {
        std::cerr << "conversion failed: " << summary.szErrorMessage << '\n';
        return EXIT_FAILURE;
    }

    ShadowProxySummary shadowProxy;

    if (!ReconcileShadowProxy(pConverter, outputDirectory, holdingSink, outputSink, diagnosticSink, shadowProxy))
        return EXIT_FAILURE;

    const auto& statistics = summary.statistics;

    std::cout << outputSink.GetAssetPath().string() << '\n'
              << "  manifest " << outputSink.GetLastPath().string() << '\n'
              << "  models " << statistics.modelCount << ", world faces " << statistics.worldFaceCount << ", sky faces " << statistics.skyFaceCount << ", water faces " << statistics.waterFaceCount
              << ", degenerate faces " << statistics.degenerateFaceCount << '\n'
              << "  entities " << statistics.entityCount << ", brush entity nodes " << statistics.brushEntityNodeCount << ", point entity nodes " << statistics.pointEntityNodeCount
              << ", unreferenced submodels " << statistics.unreferencedSubmodelCount << '\n'
              << "  meshes " << statistics.meshCount << ", materials " << statistics.materialCount << ", textures " << statistics.textureCount << " (" << statistics.missingTextureCount
              << " missing), lightmap pages " << statistics.lightmapPageCount << ", lightmap layers " << statistics.lightmapCount << '\n'
              << "  water bodies " << statistics.waterBodyCount << ", water volumes " << statistics.waterVolumeCount << " (" << statistics.waterVolumeBodyCount << " bodies), degraded water groups " << statistics.degradedWaterGroupCount << '\n'
              << "  visibility bytes " << statistics.visibilityDataBytes << ", collision bytes " << statistics.collisionDataBytes << '\n'
              << "  shadow proxy " << GetShadowProxyOutcomeName(shadowProxy.outcome) << '\n'
              << "  warnings " << summary.warningCount + shadowProxy.warningCount << ", cache key " << summary.szCacheKey << '\n';

    return EXIT_SUCCESS;
}
