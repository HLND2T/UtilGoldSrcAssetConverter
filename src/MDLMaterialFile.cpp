#include "MDLMaterialFile.h"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <map>
#include <utility>

namespace GoldSrcAssetConverter
{
using GoldSrcRender::StudioMaterialDiagnostic;
using GoldSrcRender::StudioMaterialImage;
using GoldSrcRender::StudioMaterialIssue;

//Paths are given to the file reader with '/' separators (see IConversionFileReader).
constexpr char s_PathSeparator        = '/';
constexpr char s_WindowsPathSeparator = '\\';

//Extensions of the images the converter decodes (see DecodeImage). GoldSrc's texture loader reads more formats, such as
//DDS, KTX and those FreeImage reads.
constexpr const char* s_DecodedImageExtensions[] = {".tga", ".png", ".bmp", ".jpg", ".jpeg"};

//The keys of a studio_texture entity naming its images, in StudioMaterialImage order, for diagnostics.
constexpr const char* s_ImageKeys[] = {"replacetexture", "normaltexture", "parallaxtexture", "speculartexture"};
static_assert(std::size(s_ImageKeys) == GoldSrcRender::StudioMaterialImageCount, "a key per image");

static const char* GetIssueText(StudioMaterialIssue issue)
{
    switch (issue)
    {
        case StudioMaterialIssue::UnexpectedToken: return "syntax error, the file sets nothing: unexpected token";
        case StudioMaterialIssue::MissingClosingBrace: return "syntax error, the file sets nothing: the file ends inside an entity";
        case StudioMaterialIssue::MissingValue: return "syntax error, the file sets nothing: a key without value";
        case StudioMaterialIssue::MissingClassname: return "an entity without classname is skipped";
        case StudioMaterialIssue::MissingBaseTexture: return "a studio_texture entity without basetexture is skipped";
        case StudioMaterialIssue::InvalidValue: return "a value that does not parse is skipped";
        case StudioMaterialIssue::NoTextures: return "a studio_texture entity of a model without textures is skipped";
        case StudioMaterialIssue::UnknownName: return "an entity naming no record of the model is skipped";
        case StudioMaterialIssue::UnknownIndex: return "an entity numbering no record of the model is skipped";
        default: return "unknown issue";
    }
}

static void AppendQuoted(std::string& message, const char* szLabel, const std::string& value)
{
    if (!value.empty())
        message += std::string(" ") + szLabel + " \"" + value + "\"";
}

static void ReportMaterialDiagnostics(const std::vector<StudioMaterialDiagnostic>& found, const std::string& materialFilePath, CConversionDiagnostics& diagnostics)
{
    for (const auto& diagnostic : found)
    {
        auto message = materialFilePath + ": " + GetIssueText(diagnostic.issue);
        AppendQuoted(message, "classname", diagnostic.classname);
        AppendQuoted(message, "key", diagnostic.key);
        AppendQuoted(message, "value", diagnostic.value);

        diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::InvalidMaterialFile, message);
    }
}

static bool HasExtension(const std::string& path, const char* szExtension)
{
    const auto length = std::strlen(szExtension);

    const auto IsSameLetter = [](char a, char b) {
        return std::tolower(static_cast<unsigned char>(a)) == std::tolower(static_cast<unsigned char>(b));
    };

    return path.size() > length && std::equal(szExtension, szExtension + length, path.end() - static_cast<std::ptrdiff_t>(length), IsSameLetter);
}

static bool IsUnsupportedImage(const std::string& path)
{
    return std::none_of(std::begin(s_DecodedImageExtensions), std::end(s_DecodedImageExtensions), [&path](const char* szExtension) { return HasExtension(path, szExtension); });
}

//Loads the images of a material file through the request's file reader, reading each path once and recording every
//path asked for as a dependency.
class CMaterialImageLoader
{
public:
    CMaterialImageLoader(IConversionFileReader* pReader, CConversionDiagnostics& diagnostics, std::vector<StudioMaterialDependency>& dependencies) :
        m_pReader(pReader), m_Diagnostics(diagnostics), m_Dependencies(dependencies)
    {
    }

    //The image of request of key for texture textureName: the first of its paths that the reader has, if it decodes.
    //A file of a decoded format that does not decode is passed over, as GoldSrc then tries the next path; one of
    //another format ends the request, as GoldSrc may load it. False, reported, when no image loads.
    bool Load(const GoldSrcRender::StudioMaterialFileImage& request, const char* szKey, const std::string& textureName, StudioMaterialImageFile& loaded)
    {
        const auto source = std::string(szKey) + " \"" + request.value + "\" of texture \"" + textureName + "\"";

        for (auto path : GoldSrcRender::ListStudioMaterialImagePaths(request.value))
        {
            std::replace(path.begin(), path.end(), s_WindowsPathSeparator, s_PathSeparator);

            const auto& file = Read(path);

            if (!file.bFound)
                continue;

            if (file.bUnsupported)
            {
                m_Diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::UnsupportedMaterialImage, source + ": " + path + " is in a format the converter does not decode");
                return false;
            }

            if (file.bDecoded)
            {
                loaded.path    = path;
                loaded.bMipmap = request.bMipmap;
                loaded.image   = file.image;

                return true;
            }
        }

        m_Diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::MissingMaterialImage, source + ": no path of it gives an image that decodes");

        return false;
    }

private:
    struct ImageFile
    {
        bool         bFound{};
        bool         bUnsupported{};
        bool         bDecoded{};
        DecodedImage image;
    };

    const ImageFile& Read(const std::string& path)
    {
        const auto [found, bAdded] = m_Files.emplace(path, ImageFile());
        auto& file                 = found->second;

        if (!bAdded)
            return file;

        const std::uint8_t* pData{};
        std::uint64_t       bytes{};

        file.bFound = m_pReader && m_pReader->ReadFile(path.c_str(), &pData, &bytes) && (pData || !bytes);

        StudioMaterialDependency dependency;
        dependency.path = path;

        if (file.bFound)
        {
            dependency.sha256 = HashBytes(pData, static_cast<std::size_t>(bytes));
            file.bUnsupported = IsUnsupportedImage(path);
            file.bDecoded     = !file.bUnsupported && DecodeImage(pData, static_cast<std::size_t>(bytes), file.image);
        }

        m_Dependencies.push_back(std::move(dependency));

        return file;
    }

    IConversionFileReader*                 m_pReader{};
    CConversionDiagnostics&                m_Diagnostics;
    std::vector<StudioMaterialDependency>& m_Dependencies;
    std::map<std::string, ImageFile>       m_Files;
};

void LoadStudioMaterialFile(const MDLConversionRequestView& request, const GoldSrcRender::MDLAssetView& asset, const GoldSrcRender::MDLModel& model, const std::string& materialFilePath, CConversionDiagnostics& diagnostics, StudioMaterialFileData& data)
{
    data           = {};
    data.boneFlags = model.boneFlags;

    for (const auto& texture : model.textures)
    {
        StudioTextureMaterialFile material;
        material.flags = texture.flags;

        data.textures.push_back(std::move(material));
    }

    if (!request.pMaterialFile)
        return;

    data.hash = HashBytes(request.pMaterialFile, request.materialFileBytes);

    //The engine reads the file as text, which ends at its first null byte.
    const auto* pText = reinterpret_cast<const char*>(request.pMaterialFile);
    const auto  text  = std::string(pText, std::find(pText, pText + request.materialFileBytes, '\0'));

    GoldSrcRender::StudioMaterialFile file;
    const bool                        bParsed = GoldSrcRender::Succeeded(GoldSrcRender::ParseStudioMaterialFile(text.c_str(), file));

    ReportMaterialDiagnostics(file.diagnostics, materialFilePath, diagnostics);

    if (!bParsed)
        return;

    GoldSrcRender::StudioMaterialFileModel applied;
    const bool                             bApplied = GoldSrcRender::Succeeded(GoldSrcRender::ApplyStudioMaterialFile(file, asset, applied));

    ReportMaterialDiagnostics(applied.diagnostics, materialFilePath, diagnostics);

    if (!bApplied)
    {
        diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::InvalidMaterialFile, materialFilePath + ": values that are not finite, the file sets nothing");
        return;
    }

    data.bApplied        = true;
    data.extraModelFlags = applied.extraModelFlags;
    data.shading         = applied.shading;
    data.boneFlags       = std::move(applied.boneFlags);

    CMaterialImageLoader loader(request.pFileReader, diagnostics, data.dependencies);

    for (const auto& texture : applied.textures)
    {
        auto& material         = data.textures[texture.textureIndex];
        material.bNamed        = true;
        material.flags         = texture.flags;
        material.replaceScale  = texture.replaceScale;
        material.bBaseSpecular = texture.bBaseSpecular;
        material.baseSpecular  = texture.baseSpecular;

        const auto& name = model.textures[texture.textureIndex].name;

        for (std::uint32_t kind = 0; kind < GoldSrcRender::StudioMaterialImageCount; ++kind)
        {
            const auto& requests = texture.images[kind];

            //The last request that loads is used: GoldSrc keeps the earlier image when a later one fails to load.
            for (auto itor = requests.rbegin(); itor != requests.rend(); ++itor)
            {
                StudioMaterialImageFile loaded;

                if (loader.Load(*itor, s_ImageKeys[kind], name, loaded))
                {
                    material.images[kind] = std::move(loaded);
                    break;
                }
            }
        }
    }
}
} // namespace GoldSrcAssetConverter
