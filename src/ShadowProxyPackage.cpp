#include "ShadowProxy.h"

#include "ConversionCommon.h"
#include "GoldSrcAssetConverterCore.h"
#include "ShadowProxyGLTF.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <string_view>

namespace GoldSrcAssetConverter
{
//The render manifest's keys the tools read (docs/BSPConversion.md, "Render manifest"), and the indentation the
//conversion writes it with.
constexpr char s_ManifestWorldRole[] = "world";
constexpr char s_ShadowProxyKey[]    = "shadowProxy";
constexpr int  s_ManifestIndent      = 2;

//A GLB begins with its header, the magic "glTF", its version and its length, then its JSON chunk: the chunk's length,
//its type "JSON" and the text.
constexpr std::uint32_t s_GLBMagic            = 0x46546C67;
constexpr std::uint32_t s_GLBJSONChunkType    = 0x4E4F534A;
constexpr std::size_t   s_GLBHeaderBytes      = 12;
constexpr std::size_t   s_GLBChunkHeaderBytes = 8;

constexpr char s_DataURIPrefix[] = "data:";

//The most problems an adopt failure names in its message; the rest are counted.
constexpr std::size_t s_MaxListedProblems = 8;

//The files of a world model kept outside it, by path from the reader's root, which tinygltf reads through the callbacks
//below: nothing else is found.
using ExternalFiles = std::map<std::string, std::vector<std::uint8_t>>;

static bool ExternalFileExists(const std::string& path, void* pUserData)
{
    return static_cast<const ExternalFiles*>(pUserData)->count(path) != 0;
}

static std::string ExpandExternalFilePath(const std::string& path, void*)
{
    return path;
}

static bool ReadExternalFile(std::vector<unsigned char>* pBytes, std::string* pError, const std::string& path, void* pUserData)
{
    const auto* pFiles = static_cast<const ExternalFiles*>(pUserData);
    const auto  file   = pFiles->find(path);

    if (file == pFiles->end())
    {
        *pError = "not in the package";
        return false;
    }

    pBytes->assign(file->second.begin(), file->second.end());

    return true;
}

static std::uint32_t ReadUInt32(const std::uint8_t* pBytes)
{
    std::uint32_t value{};
    std::memcpy(&value, pBytes, sizeof(value));

    return value;
}

//Whether the file is a GLB rather than a .gltf, by its magic.
static bool IsGLB(const std::vector<std::uint8_t>& file)
{
    return file.size() >= s_GLBHeaderBytes && ReadUInt32(file.data()) == s_GLBMagic;
}

//The JSON text of a glTF document: a .gltf's whole file, a GLB's first chunk. Empty when a GLB has none.
static std::string_view GetGLTFJSON(const std::vector<std::uint8_t>& file)
{
    const auto* pText = reinterpret_cast<const char*>(file.data());

    if (!IsGLB(file))
        return {pText, file.size()};

    constexpr auto s_JSONOffset = s_GLBHeaderBytes + s_GLBChunkHeaderBytes;

    if (file.size() < s_JSONOffset || ReadUInt32(file.data() + s_GLBHeaderBytes + sizeof(std::uint32_t)) != s_GLBJSONChunkType)
        return {};

    const auto length = ReadUInt32(file.data() + s_GLBHeaderBytes);

    return length <= file.size() - s_JSONOffset ? std::string_view(pText + s_JSONOffset, length) : std::string_view{};
}

//Whether path is a path of the package relative to its manifest: components separated by '/', none empty, "." or "..",
//without '\\' or ':', so that it names no drive and leaves no directory.
static bool IsPackagePath(std::string_view path)
{
    if (path.empty() || path.find_first_of("\\:") != std::string_view::npos)
        return false;

    for (std::size_t start = 0;;)
    {
        const auto end       = path.find(PathSeparator, start);
        const auto component = path.substr(start, end == std::string_view::npos ? std::string_view::npos : end - start);

        if (component.empty() || component == "." || component == "..")
            return false;

        if (end == std::string_view::npos)
            return true;

        start = end + 1;
    }
}

//The directory of path with its separator, empty for a file name alone.
static std::string GetDirectory(const std::string& path)
{
    const auto separator = path.rfind(PathSeparator);

    return separator == std::string::npos ? std::string() : path.substr(0, separator + 1);
}

//The path of a world model without the extension of its file name: the asset directory and the resource name, which
//name the proxy's files.
static std::string GetResourcePath(const std::string& worldModelPath)
{
    const auto directory = GetDirectory(worldModelPath);
    const auto extension = worldModelPath.rfind('.');

    return extension == std::string::npos || extension < directory.size() ? worldModelPath : worldModelPath.substr(0, extension);
}

static bool EndsWith(std::string_view text, std::string_view suffix)
{
    return text.size() >= suffix.size() && text.substr(text.size() - suffix.size()) == suffix;
}

static bool EqualsIgnoringASCIICase(std::string_view a, std::string_view b)
{
    return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(), [](char x, char y) {
               return std::tolower(static_cast<unsigned char>(x)) == std::tolower(static_cast<unsigned char>(y));
           });
}

//The string member szKey of a JSON object, empty when there is none.
static std::string GetJSONString(const nlohmann::json& object, const char* szKey)
{
    if (!object.is_object())
        return {};

    const auto value = object.find(szKey);

    return value != object.end() && value->is_string() ? value->get<std::string>() : std::string();
}

//The finite number member szKey of a JSON object; false when there is none.
static bool GetJSONNumber(const nlohmann::json& object, const char* szKey, double& number)
{
    if (!object.is_object())
        return false;

    const auto value   = object.find(szKey);
    const bool bNumber = value != object.end() && value->is_number() && std::isfinite(value->get<double>());

    if (bNumber)
        number = value->get<double>();

    return bNumber;
}

//The entry's casterDigest, version and digest, empty for an entry without a valid one.
static std::string GetCasterDigest(const nlohmann::json& entry)
{
    const auto digest = entry.is_object() ? entry.find("casterDigest") : entry.end();
    double     version{};

    if (digest == entry.end() || !GetJSONNumber(*digest, "version", version) || version != ShadowProxyCasterDigestVersion)
        return {};

    return GetJSONString(*digest, "sha256");
}

//The member szKey of a JSON object, null when there is none.
static nlohmann::json GetJSONMember(const nlohmann::json& object, const char* szKey)
{
    if (!object.is_object())
        return nullptr;

    const auto value = object.find(szKey);

    return value != object.end() ? *value : nlohmann::json();
}

//The path of the world model, the model of the manifest's world node; empty when the manifest names none that is a
//path of the package.
static std::string FindWorldModelPath(const nlohmann::json& manifest)
{
    const auto graph  = GetJSONMember(manifest, "graph");
    const auto models = GetJSONMember(manifest, "models");

    if (!graph.is_array() || !models.is_array())
        return {};

    for (const auto& node : graph)
    {
        if (GetJSONString(node, "role") != s_ManifestWorldRole)
            continue;

        const auto model  = GetJSONMember(node, "model");
        const bool bModel = model.is_number_unsigned() && model.get<std::uint64_t>() < models.size() && models[model.get<std::size_t>()].is_string();

        if (!bModel)
            return {};

        const auto path = models[model.get<std::size_t>()].get<std::string>();

        return IsPackagePath(path) ? path : std::string();
    }

    return {};
}

//The world model of a package as tinygltf reads it, with the digests of its files.
struct PackageWorldModel
{
    std::string                  path;
    tinygltf::Model              model;
    ShadowProxyWorldModelDigests digests;
};

//What the previous entry of the manifest names: nothing (or what cannot be used), a generated proxy as it was written,
//or a proxy edited by hand, which the rebuild rules keep.
enum class PreviousShadowProxy : std::uint32_t
{
    None,
    Generated,
    Edited
};

//A proxy generated for the package and not written yet: its manifest entry, null without a proxy, its file and its
//report, and their paths in the package.
struct PendingShadowProxy
{
    nlohmann::json      entry;
    const std::uint8_t* pProxy{};
    std::size_t         proxyBytes{};
    const std::uint8_t* pReport{};
    std::size_t         reportBytes{};
    std::string         proxyPath;
    std::string         reportPath;
};

/*
====================
CShadowProxyPackageUpdate

Carries out a request of UpdateShadowProxy on a package: the files are read through the request's reader and written
to its sink, at the paths of the package joined to the manifest's directory. Every step reports its failure in the
summary and returns false.
====================
*/
class CShadowProxyPackageUpdate
{
public:
    CShadowProxyPackageUpdate(const ShadowProxyRequestView& request, CConversionDiagnostics& diagnostics, ShadowProxySummary& summary) :
        m_Request(request), m_Diagnostics(diagnostics), m_Summary(summary)
    {
    }

    void Run();

private:
    bool ValidateRequest();
    void Rebuild();
    void Adopt();
    void Reconcile();

    bool                  Failed(ConversionError error, const std::string& message);
    bool                  ReadRootFile(const std::string& rootPath, std::vector<std::uint8_t>& bytes) const;
    bool                  ReadPackageFile(const std::string& path, std::vector<std::uint8_t>& bytes) const;
    bool                  WritePackageFile(const std::string& path, const std::uint8_t* pData, std::size_t bytes);
    bool                  WriteManifest(const nlohmann::json& manifest);
    bool                  ParseManifest(const std::uint8_t* pData, std::size_t bytes, const std::string& name, nlohmann::json& manifest);
    bool                  ReadManifest(nlohmann::json& manifest);
    bool                  LoadWorldModel(const nlohmann::json& manifest, PackageWorldModel& world);
    PreviousShadowProxy   ClassifyPreviousEntry(const nlohmann::json& previous);
    bool                  ApplyRebuildRules(const nlohmann::json& previous, const PendingShadowProxy& pending, nlohmann::json& manifest);
    ShadowProxyParameters SelectParameters(const nlohmann::json& previous) const;

    const ShadowProxyRequestView& m_Request;
    CConversionDiagnostics&       m_Diagnostics;
    ShadowProxySummary&           m_Summary;
    std::string                   m_ManifestPath;
    std::string                   m_ManifestDirectory;
};

bool CShadowProxyPackageUpdate::Failed(ConversionError error, const std::string& message)
{
    Fail(m_Summary, error, message);

    return false;
}

bool CShadowProxyPackageUpdate::ReadRootFile(const std::string& rootPath, std::vector<std::uint8_t>& bytes) const
{
    const std::uint8_t* pData{};
    std::uint64_t       size{};
    const bool          bRead = m_Request.pFileReader->ReadFile(rootPath.c_str(), &pData, &size) && (pData || !size) && size <= std::numeric_limits<std::size_t>::max();

    if (bRead)
        bytes.assign(pData, pData + static_cast<std::size_t>(size));

    return bRead;
}

bool CShadowProxyPackageUpdate::ReadPackageFile(const std::string& path, std::vector<std::uint8_t>& bytes) const
{
    return ReadRootFile(m_ManifestDirectory + path, bytes);
}

bool CShadowProxyPackageUpdate::WritePackageFile(const std::string& path, const std::uint8_t* pData, std::size_t bytes)
{
    const auto rootPath = m_ManifestDirectory + path;

    if (!m_Request.pOutputSink->WriteFile(rootPath.c_str(), pData, bytes))
        return Failed(ConversionError::OutputFailed, "the output sink rejected " + rootPath);

    return true;
}

bool CShadowProxyPackageUpdate::WriteManifest(const nlohmann::json& manifest)
{
    const auto text = manifest.dump(s_ManifestIndent);

    if (!m_Request.pOutputSink->WriteFile(m_ManifestPath.c_str(), reinterpret_cast<const std::uint8_t*>(text.data()), text.size()))
        return Failed(ConversionError::OutputFailed, "the output sink rejected " + m_ManifestPath);

    return true;
}

bool CShadowProxyPackageUpdate::ParseManifest(const std::uint8_t* pData, std::size_t bytes, const std::string& name, nlohmann::json& manifest)
{
    manifest = nlohmann::json::parse(pData, pData + bytes, nullptr, false);

    if (!manifest.is_object())
        return Failed(ConversionError::InvalidPackage, name + " is not a render manifest");

    return true;
}

bool CShadowProxyPackageUpdate::ReadManifest(nlohmann::json& manifest)
{
    std::vector<std::uint8_t> bytes;

    if (!ReadRootFile(m_ManifestPath, bytes))
        return Failed(ConversionError::InvalidPackage, "cannot read the manifest " + m_ManifestPath);

    return ParseManifest(bytes.data(), bytes.size(), m_ManifestPath, manifest);
}

//Reads the world model the manifest names, and the buffers it keeps in other files, which it digests; its images are
//not read.
bool CShadowProxyPackageUpdate::LoadWorldModel(const nlohmann::json& manifest, PackageWorldModel& world)
{
    world.path = FindWorldModelPath(manifest);

    if (world.path.empty())
        return Failed(ConversionError::InvalidPackage, "the manifest names no world model in the package");

    std::vector<std::uint8_t> file;

    if (!ReadPackageFile(world.path, file))
        return Failed(ConversionError::InvalidPackage, "cannot read the world model " + world.path);

    world.digests.sha256 = HashBytes(file.data(), file.size());

    const auto json     = GetGLTFJSON(file);
    const auto document = nlohmann::json::parse(json.begin(), json.end(), nullptr, false);

    if (!document.is_object() || file.size() > std::numeric_limits<unsigned int>::max())
        return Failed(ConversionError::InvalidPackage, "the world model " + world.path + " is not a glTF document tinygltf reads");

    const auto    directory = GetDirectory(world.path);
    const auto    buffers   = GetJSONMember(document, "buffers");
    ExternalFiles externalFiles;

    for (const auto& buffer : buffers.is_array() ? buffers : nlohmann::json::array())
    {
        const auto uri = GetJSONString(buffer, "uri");

        if (uri.empty() || uri.compare(0, sizeof(s_DataURIPrefix) - 1, s_DataURIPrefix) == 0)
            continue;

        std::string decoded;
        tinygltf::URIDecode(uri, &decoded, nullptr);

        const auto                path = directory + decoded;
        std::vector<std::uint8_t> bytes;

        if (!IsPackagePath(path))
            return Failed(ConversionError::InvalidPackage, "the world model's buffer " + uri + " is not in the package");

        if (!ReadPackageFile(path, bytes))
            return Failed(ConversionError::InvalidPackage, "cannot read the world model's buffer " + uri);

        world.digests.buffers.push_back({uri, HashBytes(bytes.data(), bytes.size())});
        externalFiles[m_ManifestDirectory + path] = std::move(bytes);
    }

    tinygltf::TinyGLTF    loader;
    tinygltf::FsCallbacks callbacks{};
    callbacks.FileExists     = ExternalFileExists;
    callbacks.ExpandFilePath = ExpandExternalFilePath;
    callbacks.ReadWholeFile  = ReadExternalFile;
    callbacks.user_data      = &externalFiles;
    loader.SetFsCallbacks(callbacks);
    loader.SetImageLoader(SkipImage, nullptr);

    std::string error;
    std::string warning;
    const auto  baseDirectory = m_ManifestDirectory + directory;
    const auto  bytes         = static_cast<unsigned int>(file.size());
    const bool  bLoaded       = IsGLB(file) ? loader.LoadBinaryFromMemory(&world.model, &error, &warning, file.data(), bytes, baseDirectory) : loader.LoadASCIIFromString(&world.model, &error, &warning, reinterpret_cast<const char*>(file.data()), bytes, baseDirectory);

    if (!bLoaded)
        return Failed(ConversionError::InvalidPackage, "tinygltf cannot read the world model " + world.path + ": " + error);

    return true;
}

//What the manifest's previous entry names, read through the package: an entry that is not valid, or whose proxy cannot
//be read, is reported and counts as none.
PreviousShadowProxy CShadowProxyPackageUpdate::ClassifyPreviousEntry(const nlohmann::json& previous)
{
    if (previous.is_null())
        return PreviousShadowProxy::None;

    const auto model  = GetJSONString(previous, "model");
    const auto origin = GetJSONString(previous, "origin");
    double     schema{};
    const bool bOrigin = origin == ShadowProxyGeneratedOrigin || origin == ShadowProxyEditedOrigin;
    const bool bEntry  = GetJSONNumber(previous, "schemaVersion", schema) && schema == ShadowProxySchemaVersion && IsPackagePath(model) && bOrigin;

    if (!bEntry)
    {
        m_Diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::UnusableShadowProxyEntry, "the manifest's shadowProxy entry is not valid: it is replaced");
        return PreviousShadowProxy::None;
    }

    std::vector<std::uint8_t> proxy;

    if (!ReadPackageFile(model, proxy))
    {
        m_Diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::UnusableShadowProxyEntry, "the shadow proxy " + model + " the manifest names cannot be read: it is replaced");
        return PreviousShadowProxy::None;
    }

    const bool bUnchanged = EqualsIgnoringASCIICase(GetJSONString(previous, "proxySha256"), HashBytes(proxy.data(), proxy.size()));

    return origin == ShadowProxyGeneratedOrigin && bUnchanged ? PreviousShadowProxy::Generated : PreviousShadowProxy::Edited;
}

//The rebuild rules (docs/ShadowProxy.md, "Rebuild and adopt"): a generated proxy, or none, is replaced by the pending
//one; an edited proxy is kept, stamped with the world model's digests when its casters did not move, or left stale
//with the pending proxy beside it when they did. The manifest, holding the entry that applies, is written last.
bool CShadowProxyPackageUpdate::ApplyRebuildRules(const nlohmann::json& previous, const PendingShadowProxy& pending, nlohmann::json& manifest)
{
    const auto previousProxy = ClassifyPreviousEntry(previous);
    const auto previousPath  = GetJSONString(previous, "model");

    if (pending.entry.is_null())
    {
        if (previousProxy == PreviousShadowProxy::Edited)
            m_Diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::StaleShadowProxy, "the package has no shadow proxy any more: adopt the edited proxy " + previousPath + " to name it again");

        m_Summary.outcome = ShadowProxyOutcome::None;

        return WriteManifest(manifest);
    }

    if (previousProxy != PreviousShadowProxy::Edited)
    {
        manifest[s_ShadowProxyKey] = pending.entry;
        m_Summary.outcome          = ShadowProxyOutcome::Generated;

        return WritePackageFile(pending.proxyPath, pending.pProxy, pending.proxyBytes) && WritePackageFile(pending.reportPath, pending.pReport, pending.reportBytes) && WriteManifest(manifest);
    }

    const auto previousDigest = GetCasterDigest(previous);
    const bool bSameCasters   = !previousDigest.empty() && EqualsIgnoringASCIICase(previousDigest, GetCasterDigest(pending.entry));

    if (bSameCasters)
    {
        auto kept          = previous;
        kept["worldModel"] = pending.entry["worldModel"];

        manifest[s_ShadowProxyKey] = std::move(kept);
        m_Summary.outcome          = ShadowProxyOutcome::Restamped;

        return WriteManifest(manifest);
    }

    const auto generatedPath = pending.proxyPath.substr(0, pending.proxyPath.size() - (sizeof(ShadowProxyExtension) - 1)) + ShadowProxyGeneratedExtension;

    if (generatedPath == previousPath)
        return Failed(ConversionError::InvalidPackage, "the edited proxy " + previousPath + " is where the new proxy goes: rename it and adopt it");

    m_Diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::StaleShadowProxy,
                         "the casters of the edited proxy " + previousPath + " moved: it is kept and stale, and the new proxy is " + generatedPath + "; merge the two and adopt the result");

    manifest[s_ShadowProxyKey] = previous;
    m_Summary.outcome          = ShadowProxyOutcome::Diverged;

    return WritePackageFile(generatedPath, pending.pProxy, pending.proxyBytes) && WritePackageFile(pending.reportPath, pending.pReport, pending.reportBytes) && WriteManifest(manifest);
}

//The parameters of a rebuild: the request's, else those of the previous entry, else the conversion's defaults.
ShadowProxyParameters CShadowProxyPackageUpdate::SelectParameters(const nlohmann::json& previous) const
{
    const BSPConversionOptions defaults;
    ShadowProxyParameters      parameters{defaults.shadowProxyThickness, defaults.shadowProxyChunkSize};
    const auto                 stored = GetJSONMember(previous, "parameters");
    double                     value{};

    if (GetJSONNumber(stored, "thickness", value) && value > 0)
        parameters.thickness = value;

    if (GetJSONNumber(stored, "chunkSize", value) && value >= MinShadowProxyChunkSize)
        parameters.chunkSize = value;

    if (m_Request.thickness != 0)
        parameters.thickness = m_Request.thickness;

    if (m_Request.chunkSize != 0)
        parameters.chunkSize = m_Request.chunkSize;

    return parameters;
}

void CShadowProxyPackageUpdate::Rebuild()
{
    nlohmann::json    manifest;
    PackageWorldModel world;

    if (!ReadManifest(manifest) || !LoadWorldModel(manifest, world))
        return;

    const auto previous   = GetJSONMember(manifest, s_ShadowProxyKey);
    const auto parameters = SelectParameters(previous);

    ShadowProxyBuild build;
    std::string      error;

    if (!BuildShadowProxy(world.model, parameters, build, error))
    {
        Failed(ConversionError::InvalidPackage, "the shadow proxy of " + world.path + " could not be generated: " + error);
        return;
    }

    CopyTruncatedString(m_Summary.szCasterDigest, build.casterDigest);

    const auto         resourcePath = GetResourcePath(world.path);
    PendingShadowProxy pending;
    pending.proxyPath   = resourcePath + ShadowProxyExtension;
    pending.reportPath  = resourcePath + ShadowProxyReportExtension;
    pending.entry       = MakeShadowProxyManifestEntry(pending.proxyPath, world.digests, build, parameters);
    pending.pProxy      = build.proxy.data();
    pending.proxyBytes  = build.proxy.size();
    pending.pReport     = reinterpret_cast<const std::uint8_t*>(build.report.data());
    pending.reportBytes = build.report.size();

    ApplyRebuildRules(previous, pending, manifest);
}

void CShadowProxyPackageUpdate::Adopt()
{
    nlohmann::json    manifest;
    PackageWorldModel world;

    if (!ReadManifest(manifest) || !LoadWorldModel(manifest, world))
        return;

    ShadowCasterSet casters;
    std::string     error;
    double          unitScale{};

    if (!ReadShadowCasters(world.model, casters, error))
    {
        Failed(ConversionError::InvalidPackage, "the casters of " + world.path + " cannot be read: " + error);
        return;
    }

    if (!GetJSONNumber(manifest, "unitScale", unitScale) || !(unitScale > 0))
    {
        Failed(ConversionError::InvalidPackage, "the manifest has no unitScale above 0");
        return;
    }

    CopyTruncatedString(m_Summary.szCasterDigest, casters.casterDigest);

    const auto                editedPath = GetResourcePath(world.path) + ShadowProxyEditedExtension;
    std::vector<std::uint8_t> file;

    if (!ReadPackageFile(editedPath, file))
    {
        Failed(ConversionError::InvalidShadowProxy, "cannot read the edited proxy " + editedPath);
        return;
    }

    //The proxy references no other file: the callbacks find none.
    ExternalFiles         noFiles;
    tinygltf::TinyGLTF    loader;
    tinygltf::FsCallbacks callbacks{};
    callbacks.FileExists     = ExternalFileExists;
    callbacks.ExpandFilePath = ExpandExternalFilePath;
    callbacks.ReadWholeFile  = ReadExternalFile;
    callbacks.user_data      = &noFiles;
    loader.SetFsCallbacks(callbacks);
    loader.SetImageLoader(SkipImage, nullptr);

    tinygltf::Model proxy;
    std::string     warning;
    const bool      bGLB    = IsGLB(file) && file.size() <= std::numeric_limits<unsigned int>::max();
    const bool      bLoaded = bGLB && loader.LoadBinaryFromMemory(&proxy, &error, &warning, file.data(), static_cast<unsigned int>(file.size()), "");

    if (!bLoaded)
    {
        Failed(ConversionError::InvalidShadowProxy, "the edited proxy " + editedPath + " is not a GLB tinygltf reads: " + error);
        return;
    }

    ShadowProxyCheck check;
    CheckShadowProxyDocument(proxy, world.model, casters, unitScale, check);

    if (!check.problems.empty())
    {
        auto message = "the edited proxy " + editedPath + " is not valid: ";

        for (std::size_t i = 0; i < check.problems.size() && i < s_MaxListedProblems; ++i)
            message += (i ? "; " : "") + check.problems[i];

        if (check.problems.size() > s_MaxListedProblems)
            message += "; and " + std::to_string(check.problems.size() - s_MaxListedProblems) + " more";

        Failed(ConversionError::InvalidShadowProxy, message);
        return;
    }

    for (const auto& open : check.openEdges)
    {
        const auto& first = open.first;
        m_Diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::OpenShadowProxyEdges,
                             open.group + " has " + std::to_string(open.count) + " open edges, which no triangle bounds the other way, the first at (" + std::to_string(first.x) + ", " + std::to_string(first.y) + ", " +
                                 std::to_string(first.z) + ")");
    }

    //generator and parameters, for people, stay those of the proxy the edit started from.
    const auto     previous = GetJSONMember(manifest, s_ShadowProxyKey);
    nlohmann::json entry;
    entry["schemaVersion"] = ShadowProxySchemaVersion;
    entry["model"]         = editedPath;
    entry["origin"]        = ShadowProxyEditedOrigin;
    entry["worldModel"]    = MakeShadowProxyWorldModelJSON(world.digests);
    entry["proxySha256"]   = HashBytes(file.data(), file.size());
    entry["casterDigest"]  = {{"version", ShadowProxyCasterDigestVersion}, {"sha256", casters.casterDigest}};

    for (const char* szKey : {"generator", "parameters"})
    {
        const auto value = GetJSONMember(previous, szKey);

        if (!value.is_null())
            entry[szKey] = value;
    }

    manifest[s_ShadowProxyKey] = std::move(entry);
    m_Summary.outcome          = ShadowProxyOutcome::Adopted;

    WriteManifest(manifest);
}

void CShadowProxyPackageUpdate::Reconcile()
{
    nlohmann::json converted;
    const auto     convertedBytes = static_cast<std::size_t>(m_Request.convertedManifestBytes);

    if (!ParseManifest(m_Request.pConvertedManifest, convertedBytes, "the converted manifest", converted))
        return;

    //The previous manifest only gives the entry to keep: one that cannot be read gives none.
    nlohmann::json previous;

    if (m_Request.pPreviousManifest)
    {
        const auto* pBegin = m_Request.pPreviousManifest;
        const auto  old    = nlohmann::json::parse(pBegin, pBegin + static_cast<std::size_t>(m_Request.previousManifestBytes), nullptr, false);

        if (!old.is_object())
            m_Diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::UnusableShadowProxyEntry, "the previous manifest " + m_ManifestPath + " is not a render manifest: its shadow proxy is not kept");

        previous = GetJSONMember(old, s_ShadowProxyKey);
    }

    PendingShadowProxy pending;
    pending.entry = GetJSONMember(converted, s_ShadowProxyKey);

    if (!pending.entry.is_null())
    {
        pending.proxyPath     = GetJSONString(pending.entry, "model");
        const bool bProxyPath = IsPackagePath(pending.proxyPath) && EndsWith(pending.proxyPath, ShadowProxyExtension);

        if (!bProxyPath || !m_Request.pGeneratedProxy || !m_Request.pGeneratedReport)
        {
            Failed(ConversionError::InvalidRequest, "the converted manifest names a shadow proxy the request does not give");
            return;
        }

        pending.reportPath  = pending.proxyPath.substr(0, pending.proxyPath.size() - (sizeof(ShadowProxyExtension) - 1)) + ShadowProxyReportExtension;
        pending.pProxy      = m_Request.pGeneratedProxy;
        pending.proxyBytes  = static_cast<std::size_t>(m_Request.generatedProxyBytes);
        pending.pReport     = m_Request.pGeneratedReport;
        pending.reportBytes = static_cast<std::size_t>(m_Request.generatedReportBytes);

        CopyTruncatedString(m_Summary.szCasterDigest, GetCasterDigest(pending.entry));
    }

    ApplyRebuildRules(previous, pending, converted);
}

bool CShadowProxyPackageUpdate::ValidateRequest()
{
    if (!m_Request.pFileReader || !m_Request.pOutputSink)
        return Failed(ConversionError::InvalidRequest, "the request has no file reader or no output sink");

    if (!m_Request.szManifestPath || !ValidRequestString(m_Request.szManifestPath) || !IsPackagePath(m_Request.szManifestPath))
        return Failed(ConversionError::InvalidRequest, "the manifest path is not a relative path of at most " + std::to_string(MaxConversionStringLength) + " bytes");

    const auto IsBorrowed = [](const std::uint8_t* pData, std::uint64_t bytes) {
        return (pData || !bytes) && bytes <= std::numeric_limits<std::size_t>::max();
    };

    const bool bViews = IsBorrowed(m_Request.pPreviousManifest, m_Request.previousManifestBytes) && IsBorrowed(m_Request.pConvertedManifest, m_Request.convertedManifestBytes) &&
        IsBorrowed(m_Request.pGeneratedProxy, m_Request.generatedProxyBytes) && IsBorrowed(m_Request.pGeneratedReport, m_Request.generatedReportBytes);

    if (!bViews)
        return Failed(ConversionError::InvalidRequest, "a file of the request has bytes but no data");

    const bool bThickness = m_Request.thickness == 0 || (std::isfinite(m_Request.thickness) && m_Request.thickness > 0);
    const bool bChunkSize = m_Request.chunkSize == 0 || (std::isfinite(m_Request.chunkSize) && m_Request.chunkSize >= MinShadowProxyChunkSize);

    if (!bThickness || !bChunkSize)
        return Failed(ConversionError::InvalidRequest, "the thickness must be 0 or finite and above 0, the chunk size 0 or finite and at least " + std::to_string(static_cast<int>(MinShadowProxyChunkSize)));

    if (m_Request.command == ShadowProxyCommand::Reconcile && !m_Request.pConvertedManifest)
        return Failed(ConversionError::InvalidRequest, "a reconcile request has no converted manifest");

    m_ManifestPath      = m_Request.szManifestPath;
    m_ManifestDirectory = GetDirectory(m_ManifestPath);

    return true;
}

void CShadowProxyPackageUpdate::Run()
{
    if (!ValidateRequest())
        return;

    switch (m_Request.command)
    {
        case ShadowProxyCommand::Rebuild:
            Rebuild();
            break;
        case ShadowProxyCommand::Adopt:
            Adopt();
            break;
        case ShadowProxyCommand::Reconcile:
            Reconcile();
            break;
        default:
            Failed(ConversionError::InvalidRequest, "unknown shadow proxy command");
            break;
    }
}

ShadowProxySummary UpdateShadowProxy(const ShadowProxyRequestView& request) noexcept
{
    ShadowProxySummary     summary;
    CConversionDiagnostics diagnostics(request.pDiagnosticSink);

    try
    {
        CShadowProxyPackageUpdate update(request, diagnostics, summary);
        update.Run();
    }
    catch (const std::bad_alloc&)
    {
        Fail(summary, ConversionError::OutOfMemory, "out of memory");
    }
    catch (const std::exception& exception)
    {
        Fail(summary, ConversionError::InternalError, exception.what());
    }
    catch (...)
    {
        Fail(summary, ConversionError::InternalError, "unknown exception");
    }

    if (summary.error != ConversionError::None)
        summary.outcome = ShadowProxyOutcome::None;

    summary.warningCount = diagnostics.GetCount();

    return summary;
}
} // namespace GoldSrcAssetConverter
