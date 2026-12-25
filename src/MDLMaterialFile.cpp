#include "MDLMaterialFile.h"

#include "CompressedDDS.h"

#include <algorithm>
#include <iterator>
#include <limits>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace GoldSrcAssetConverter
{
using GoldSrcRender::StudioMaterialDiagnostic;
using GoldSrcRender::StudioMaterialImage;
using GoldSrcRender::StudioMaterialIssue;

//Extensions of the images the converter decodes (see DecodeImage). GoldSrc's texture loader reads more formats, such as
//KTX, WebP and the others FreeImage reads.
constexpr const char* s_DecodedImageExtensions[] = {".tga", ".png", ".bmp", ".jpg", ".jpeg", ".dds"};
constexpr char        s_DDSExtension[]           = ".dds";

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

static bool IsDecodedImage(const std::string& path)
{
    const auto HasDecodedExtension = [&path](const char* szExtension) {
        return HasExtensionIgnoringCase(path, szExtension);
    };

    return std::any_of(std::begin(s_DecodedImageExtensions), std::end(s_DecodedImageExtensions), HasDecodedExtension);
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
            std::replace(path.begin(), path.end(), WindowsPathSeparator, PathSeparator);

            const auto& file = FindOrReadFile(path);

            switch (file.state)
            {
                case ImageFileState::Missing:
                case ImageFileState::Undecodable: continue;
                case ImageFileState::Unsupported:
                    m_Diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::UnsupportedMaterialImage, source + ": " + path + " is in a format the converter does not decode");
                    return false;
                case ImageFileState::Decoded:
                    loaded.path    = path;
                    loaded.bMipmap = request.bMipmap;
                    loaded.image   = file.image;
                    loaded.ddsFile = file.ddsFile;
                    return true;
            }
        }

        m_Diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::MissingMaterialImage, source + ": no path of it gives an image that decodes");

        return false;
    }

private:
    //What a path gives: no file, a file of a format the converter does not decode, one that does not decode, or an
    //image.
    enum class ImageFileState
    {
        Missing,
        Unsupported,
        Undecodable,
        Decoded
    };

    struct ImageFile
    {
        ImageFileState            state{ImageFileState::Missing};
        DecodedImage              image;
        std::vector<std::uint8_t> ddsFile;
    };

    //The file at path, read and decoded the first time it is asked for, when it is also recorded as a dependency. A
    //file larger than the address space, which no reader can hand over, counts as missing.
    const ImageFile& FindOrReadFile(const std::string& path)
    {
        const auto [found, bAdded] = m_Files.emplace(path, ImageFile());
        auto& file                 = found->second;

        if (!bAdded)
            return file;

        const std::uint8_t* pData{};
        std::uint64_t       bytes{};

        const bool bFound = m_pReader && m_pReader->ReadFile(path.c_str(), &pData, &bytes) && (pData || !bytes) && bytes <= std::numeric_limits<std::size_t>::max();

        StudioMaterialDependency dependency;
        dependency.path = path;

        if (bFound)
        {
            const auto size = static_cast<std::size_t>(bytes);

            dependency.sha256 = HashBytes(pData, size);

            const bool bDDS = HasExtensionIgnoringCase(path, s_DDSExtension);

            if (!IsDecodedImage(path))
                file.state = ImageFileState::Unsupported;
            else if (bDDS && !IsSingleImageDDS(pData, size))
                file.state = ImageFileState::Undecodable;
            else
                file.state = DecodeImage(pData, size, file.image) ? ImageFileState::Decoded : ImageFileState::Undecodable;

            if (bDDS && file.state == ImageFileState::Decoded)
                file.ddsFile.assign(pData, pData + size);

            dependency.bUndecodable = file.state == ImageFileState::Undecodable;
        }

        m_Dependencies.push_back(std::move(dependency));

        return file;
    }

    IConversionFileReader*                 m_pReader{};
    CConversionDiagnostics&                m_Diagnostics;
    std::vector<StudioMaterialDependency>& m_Dependencies;
    std::map<std::string, ImageFile>       m_Files;
};

//What a model sets without a material file: every texture's flags and every bone's flags as its files give them.
static void SetModelDefaults(const GoldSrcRender::MDLModel& model, StudioMaterialFileData& data)
{
    data           = {};
    data.boneFlags = model.boneFlags;

    for (const auto& texture : model.textures)
    {
        StudioTextureMaterialFile material;
        material.flags = texture.flags;

        data.textures.push_back(std::move(material));
    }
}

//Reads the material file of request and resolves it against the files of asset into applied, reporting every problem.
//False when GoldSrc ignores the file: a syntax error, or values that are not finite.
static bool ReadMaterialFile(const MDLConversionRequestView& request, const GoldSrcRender::MDLAssetView& asset, const std::string& materialFilePath, CConversionDiagnostics& diagnostics, GoldSrcRender::StudioMaterialFileModel& applied)
{
    //The engine reads the file as text, which ends at its first null byte.
    const auto* pText = reinterpret_cast<const char*>(request.pMaterialFile);
    const auto  text  = std::string(pText, std::find(pText, pText + request.materialFileBytes, '\0'));

    GoldSrcRender::StudioMaterialFile file;
    const bool                        bParsed = GoldSrcRender::Succeeded(GoldSrcRender::ParseStudioMaterialFile(text.c_str(), file));

    ReportMaterialDiagnostics(file.diagnostics, materialFilePath, diagnostics);

    if (!bParsed)
        return false;

    const bool bApplied = GoldSrcRender::Succeeded(GoldSrcRender::ApplyStudioMaterialFile(file, asset, applied));

    ReportMaterialDiagnostics(applied.diagnostics, materialFilePath, diagnostics);

    if (!bApplied)
        diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::InvalidMaterialFile, materialFilePath + ": values that are not finite, the file sets nothing");

    return bApplied;
}

//Loads the images a texture's entities request into material, by kind: the last request that loads is used, as
//GoldSrc keeps the earlier image when a later one fails to load.
static void LoadTextureImages(const GoldSrcRender::StudioMaterialFileTexture& texture, const std::string& textureName, CMaterialImageLoader& loader, StudioTextureMaterialFile& material)
{
    for (std::uint32_t kind = 0; kind < GoldSrcRender::StudioMaterialImageCount; ++kind)
    {
        const auto& requests = texture.images[kind];

        for (auto itor = requests.rbegin(); itor != requests.rend(); ++itor)
        {
            StudioMaterialImageFile loaded;

            if (loader.Load(*itor, StudioMaterialImageKeys[kind], textureName, loaded))
            {
                material.images[kind] = std::move(loaded);
                break;
            }
        }
    }
}

void LoadStudioMaterialFile(const MDLConversionRequestView& request, const GoldSrcRender::MDLAssetView& asset, const GoldSrcRender::MDLModel& model, const std::string& materialFilePath, CConversionDiagnostics& diagnostics, StudioMaterialFileData& data)
{
    SetModelDefaults(model, data);

    if (!request.pMaterialFile)
        return;

    data.hash = HashBytes(request.pMaterialFile, request.materialFileBytes);

    GoldSrcRender::StudioMaterialFileModel applied;

    if (!ReadMaterialFile(request, asset, materialFilePath, diagnostics, applied))
        return;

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

        LoadTextureImages(texture, model.textures[texture.textureIndex].name, loader, material);
    }
}
} // namespace GoldSrcAssetConverter
