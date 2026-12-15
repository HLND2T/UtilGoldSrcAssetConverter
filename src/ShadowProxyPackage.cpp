#include "ShadowProxy.h"

#include "ConversionCommon.h"
#include "GoldSrcAssetConverterCore.h"
#include "ShadowProxyGLTF.h"

#include <cmath>
#include <limits>
#include <string_view>

namespace GoldSrcAssetConverter
{
//The render manifest's keys the tools read (docs/BSPConversion.md, "Render manifest"), and the indentation the
//conversion writes it with.
constexpr char s_ManifestWorldRole[] = "world";
constexpr char s_ShadowProxyKey[]    = "shadowProxy";
constexpr int  s_ManifestIndent      = 2;

//What a path of the package may not hold: a Windows separator, a drive's colon, or a null character, which would end
//the path the reader and the sink are given before the one checked here.
constexpr std::string_view s_ForbiddenPathCharacters("\\:\0", 3);

//The path components that name a directory by its relation to another, which a path of the package may not have.
constexpr std::string_view s_CurrentDirectory(".");
constexpr std::string_view s_ParentDirectory("..");

//The most problems an adopt failure names in its message; the rest are counted.
constexpr std::size_t s_MaxListedProblems = 8;

//Whether path is a path of the package relative to its manifest: components separated by '/', none empty, "." or "..",
//without '\\', ':' or a null character, so that it names no drive and leaves no directory.
static bool IsPackagePath(std::string_view path)
{
    if (path.empty() || path.find_first_of(s_ForbiddenPathCharacters) != std::string_view::npos)
        return false;

    for (std::size_t start = 0;;)
    {
        const auto end       = path.find(PathSeparator, start);
        const auto component = path.substr(start, end == std::string_view::npos ? std::string_view::npos : end - start);

        if (component.empty() || component == s_CurrentDirectory || component == s_ParentDirectory)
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

//Whether text ends with suffix, letter for letter.
static bool EndsWith(std::string_view text, std::string_view suffix)
{
    return text.size() >= suffix.size() && text.substr(text.size() - suffix.size()) == suffix;
}

//The path of another file of the proxy's: proxyPath, which ends with ShadowProxyExtension, with extension instead.
static std::string ReplaceProxyExtension(const std::string& proxyPath, const char* szExtension)
{
    return proxyPath.substr(0, proxyPath.size() - (sizeof(ShadowProxyExtension) - 1)) + szExtension;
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

//The member szKey of a JSON object, null when there is none.
static nlohmann::json GetJSONMember(const nlohmann::json& object, const char* szKey)
{
    if (!object.is_object())
        return nullptr;

    const auto value = object.find(szKey);

    return value != object.end() ? *value : nlohmann::json();
}

//The entry's casterDigest.sha256, empty when the entry has no casterDigest of the current version.
static std::string ReadCasterDigest(const nlohmann::json& entry)
{
    const auto digest = GetJSONMember(entry, "casterDigest");
    double     version{};

    if (!GetJSONNumber(digest, "version", version) || version != ShadowProxyCasterDigestVersion)
        return {};

    return GetJSONString(digest, "sha256");
}

//Adds the graph nodes of nodes and of their children, at most MaxSceneDepth deep, whose role is the world's to
//worldNodes. False for a graph deeper than that.
static bool CollectWorldNodes(const nlohmann::json& nodes, std::size_t depth, std::vector<nlohmann::json>& worldNodes)
{
    if (!nodes.is_array())
        return true;

    if (depth >= MaxSceneDepth)
        return false;

    for (const auto& node : nodes)
    {
        if (GetJSONString(node, "role") == s_ManifestWorldRole)
            worldNodes.push_back(node);

        if (!CollectWorldNodes(GetJSONMember(node, "children"), depth + 1, worldNodes))
            return false;
    }

    return true;
}

//The path of the world model, the model of the manifest's single world node, which may be nested; empty when the
//manifest names none, or more than one, or one that is not a path of the package.
static std::string FindWorldModelPath(const nlohmann::json& manifest)
{
    const auto                  models = GetJSONMember(manifest, "models");
    std::vector<nlohmann::json> worldNodes;

    if (!models.is_array() || !CollectWorldNodes(GetJSONMember(manifest, "graph"), 0, worldNodes) || worldNodes.size() != 1)
        return {};

    const auto model  = GetJSONMember(worldNodes.front(), "model");
    const bool bModel = model.is_number_unsigned() && model.get<std::uint64_t>() < models.size() && models[model.get<std::size_t>()].is_string();

    if (!bModel)
        return {};

    const auto path = models[model.get<std::size_t>()].get<std::string>();

    return IsPackagePath(path) ? path : std::string();
}

//The message of an adopt that found problems: the first few of them, and how many more there are.
static std::string DescribeProblems(const std::string& editedPath, const std::vector<std::string>& problems)
{
    auto message = "the edited proxy " + editedPath + " is not valid: ";

    for (std::size_t i = 0; i < problems.size() && i < s_MaxListedProblems; ++i)
        message += (i ? "; " : "") + problems[i];

    if (problems.size() > s_MaxListedProblems)
        message += "; and " + std::to_string(problems.size() - s_MaxListedProblems) + " more";

    return message;
}

//The world model of a package as tinygltf reads it, with the digests of its files.
struct PackageWorldModel
{
    std::string                  path;
    tinygltf::Model              model;
    ShadowProxyWorldModelDigests digests;
};

//What the previous entry of the manifest names: no entry, one that cannot be used, a generated proxy as it was
//written, or a proxy edited by hand, which the rebuild rules keep.
enum class PreviousShadowProxy : std::uint32_t
{
    None,
    Unusable,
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
to its sink, at the paths of the package joined to the manifest's directory. Every step that fails records why in the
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
    bool                  RecordFailure(ConversionError error, const std::string& message);
    bool                  ReadRootFile(const std::string& rootPath, std::vector<std::uint8_t>& bytes) const;
    bool                  ReadPackageFile(const std::string& path, std::vector<std::uint8_t>& bytes) const;
    bool                  WritePackageFile(const std::string& path, const std::uint8_t* pData, std::size_t bytes);
    bool                  WriteManifest(const nlohmann::json& manifest);
    bool                  ParseManifest(const std::uint8_t* pData, std::size_t bytes, const std::string& name, nlohmann::json& manifest);
    bool                  ReadManifest(nlohmann::json& manifest);
    bool                  CollectExternalBuffers(const std::vector<std::uint8_t>& file, PackageWorldModel& world, ExternalFiles& externalFiles);
    bool                  LoadWorldModel(const nlohmann::json& manifest, PackageWorldModel& world);
    PreviousShadowProxy   ClassifyPreviousEntry(const nlohmann::json& previous);
    bool                  WritePendingProxy(const std::string& proxyPath, const PendingShadowProxy& pending, const nlohmann::json& manifest);
    bool                  ReplaceProxy(PreviousShadowProxy previousProxy, const nlohmann::json& previous, const PendingShadowProxy& pending, nlohmann::json& manifest);
    bool                  KeepEditedProxy(const nlohmann::json& previous, const PendingShadowProxy& pending, nlohmann::json& manifest);
    bool                  WriteByRebuildRules(PreviousShadowProxy previousProxy, const nlohmann::json& previous, const PendingShadowProxy& pending, nlohmann::json& manifest);
    ShadowProxyParameters SelectParameters(const nlohmann::json& previous) const;
    void                  Rebuild();
    bool                  LoadEditedProxy(const std::string& editedPath, std::vector<std::uint8_t>& file, tinygltf::Model& proxy);
    void                  ReportOpenEdges(const ShadowProxyCheck& check);
    void                  Adopt();
    void                  ReadPreviousEntry(nlohmann::json& previous, PreviousShadowProxy& previousProxy);
    bool                  ReadConvertedProxy(const nlohmann::json& converted, PendingShadowProxy& pending);
    void                  Reconcile();
    bool                  ValidateRequest();

    const ShadowProxyRequestView& m_Request;
    CConversionDiagnostics&       m_Diagnostics;
    ShadowProxySummary&           m_Summary;
    std::string                   m_ManifestPath;
    std::string                   m_ManifestDirectory;
};

//Records the failure in the summary; false, for the step to return.
bool CShadowProxyPackageUpdate::RecordFailure(ConversionError error, const std::string& message)
{
    Fail(m_Summary, error, message);

    return false;
}

//A file at a path from the reader's root. False when the reader has none.
bool CShadowProxyPackageUpdate::ReadRootFile(const std::string& rootPath, std::vector<std::uint8_t>& bytes) const
{
    const std::uint8_t* pData{};
    std::uint64_t       size{};
    const bool          bRead = m_Request.pFileReader->ReadFile(rootPath.c_str(), &pData, &size) && (pData || !size) && size <= std::numeric_limits<std::size_t>::max();

    if (bRead)
        bytes.assign(pData, pData + static_cast<std::size_t>(size));

    return bRead;
}

//A file at a path of the package. False when the reader has none.
bool CShadowProxyPackageUpdate::ReadPackageFile(const std::string& path, std::vector<std::uint8_t>& bytes) const
{
    return ReadRootFile(m_ManifestDirectory + path, bytes);
}

//Writes a file at a path of the package; false with OutputFailed when the sink rejects it.
bool CShadowProxyPackageUpdate::WritePackageFile(const std::string& path, const std::uint8_t* pData, std::size_t bytes)
{
    const auto rootPath = m_ManifestDirectory + path;

    if (!m_Request.pOutputSink->WriteFile(rootPath.c_str(), pData, bytes))
        return RecordFailure(ConversionError::OutputFailed, "the output sink rejected " + rootPath);

    return true;
}

//Writes the manifest at the request's path, indented as a conversion writes it.
bool CShadowProxyPackageUpdate::WriteManifest(const nlohmann::json& manifest)
{
    const auto text = manifest.dump(s_ManifestIndent);

    if (!m_Request.pOutputSink->WriteFile(m_ManifestPath.c_str(), reinterpret_cast<const std::uint8_t*>(text.data()), text.size()))
        return RecordFailure(ConversionError::OutputFailed, "the output sink rejected " + m_ManifestPath);

    return true;
}

//Parses a render manifest, which is a JSON object; InvalidPackage otherwise.
bool CShadowProxyPackageUpdate::ParseManifest(const std::uint8_t* pData, std::size_t bytes, const std::string& name, nlohmann::json& manifest)
{
    manifest = nlohmann::json::parse(pData, pData + bytes, nullptr, false);

    if (!manifest.is_object())
        return RecordFailure(ConversionError::InvalidPackage, name + " is not a render manifest");

    return true;
}

//Reads and parses the manifest at the request's path.
bool CShadowProxyPackageUpdate::ReadManifest(nlohmann::json& manifest)
{
    std::vector<std::uint8_t> bytes;

    if (!ReadRootFile(m_ManifestPath, bytes))
        return RecordFailure(ConversionError::InvalidPackage, "cannot read the manifest " + m_ManifestPath);

    return ParseManifest(bytes.data(), bytes.size(), m_ManifestPath, manifest);
}

//Reads the buffers the world model's file keeps in other files of the package into externalFiles, by the path tinygltf
//asks for, and digests them by their URI.
bool CShadowProxyPackageUpdate::CollectExternalBuffers(const std::vector<std::uint8_t>& file, PackageWorldModel& world, ExternalFiles& externalFiles)
{
    const auto json     = GetGLTFJSON(file);
    const auto document = nlohmann::json::parse(json.begin(), json.end(), nullptr, false);

    if (!document.is_object())
        return RecordFailure(ConversionError::InvalidPackage, "the world model " + world.path + " is not a glTF document");

    const auto directory = GetDirectory(world.path);
    const auto buffers   = GetJSONMember(document, "buffers");

    for (const auto& buffer : buffers.is_array() ? buffers : nlohmann::json::array())
    {
        const auto uri = GetJSONString(buffer, "uri");

        if (uri.empty() || IsDataURI(uri))
            continue;

        std::string decoded;

        if (!DecodeURIPath(uri, decoded) || !IsPackagePath(directory + decoded))
            return RecordFailure(ConversionError::InvalidPackage, "the world model's buffer " + uri + " is not in the package");

        const auto                path = directory + decoded;
        std::vector<std::uint8_t> bytes;

        if (!ReadPackageFile(path, bytes))
            return RecordFailure(ConversionError::InvalidPackage, "cannot read the world model's buffer " + uri);

        world.digests.buffers.push_back({uri, HashBytes(bytes.data(), bytes.size())});
        externalFiles[m_ManifestDirectory + path] = std::move(bytes);
    }

    return true;
}

//Reads the world model the manifest names, and the buffers it keeps in other files, which it digests; its images are
//not read.
bool CShadowProxyPackageUpdate::LoadWorldModel(const nlohmann::json& manifest, PackageWorldModel& world)
{
    world.path = FindWorldModelPath(manifest);

    if (world.path.empty())
        return RecordFailure(ConversionError::InvalidPackage, "the manifest names no single world model in the package");

    std::vector<std::uint8_t> file;
    ExternalFiles             externalFiles;
    std::string               error;

    if (!ReadPackageFile(world.path, file))
        return RecordFailure(ConversionError::InvalidPackage, "cannot read the world model " + world.path);

    world.digests.sha256 = HashBytes(file.data(), file.size());

    if (!CollectExternalBuffers(file, world, externalFiles))
        return false;

    if (!LoadGLTFDocument(file, m_ManifestDirectory + GetDirectory(world.path), externalFiles, world.model, error))
        return RecordFailure(ConversionError::InvalidPackage, "tinygltf cannot read the world model " + world.path + ": " + error);

    return true;
}

//What the manifest's previous entry names, read through the package: an entry that is not valid, or whose proxy cannot
//be read, is reported and cannot be used.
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
        m_Diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::UnusableShadowProxyEntry, "the manifest's shadowProxy entry is not valid: it is not kept");
        return PreviousShadowProxy::Unusable;
    }

    std::vector<std::uint8_t> proxy;

    if (!ReadPackageFile(model, proxy))
    {
        m_Diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::UnusableShadowProxyEntry, "the shadow proxy " + model + " the manifest names cannot be read: its entry is not kept");
        return PreviousShadowProxy::Unusable;
    }

    const bool bUnchanged = EqualsIgnoringASCIICase(GetJSONString(previous, "proxySha256"), HashBytes(proxy.data(), proxy.size()));

    return origin == ShadowProxyGeneratedOrigin && bUnchanged ? PreviousShadowProxy::Generated : PreviousShadowProxy::Edited;
}

//Writes the pending proxy at proxyPath, its report, then the manifest, which names them.
bool CShadowProxyPackageUpdate::WritePendingProxy(const std::string& proxyPath, const PendingShadowProxy& pending, const nlohmann::json& manifest)
{
    return WritePackageFile(proxyPath, pending.pProxy, pending.proxyBytes) && WritePackageFile(pending.reportPath, pending.pReport, pending.reportBytes) && WriteManifest(manifest);
}

//Writes the pending proxy where the previous entry names no edited proxy. A file at its path that the entry does not
//name as an unchanged generated proxy may be an edit: it is never replaced, and the package is refused.
bool CShadowProxyPackageUpdate::ReplaceProxy(PreviousShadowProxy previousProxy, const nlohmann::json& previous, const PendingShadowProxy& pending, nlohmann::json& manifest)
{
    const bool bNamed = previousProxy == PreviousShadowProxy::Generated && EqualsIgnoringASCIICase(GetJSONString(previous, "model"), pending.proxyPath);

    std::vector<std::uint8_t> existing;

    if (!bNamed && ReadPackageFile(pending.proxyPath, existing))
    {
        const auto editedPath = ReplaceProxyExtension(pending.proxyPath, ShadowProxyEditedExtension);

        return RecordFailure(ConversionError::InvalidPackage, pending.proxyPath + " exists, and the manifest does not name it as a generated proxy: delete it to generate the proxy again, or rename it to " + editedPath + " and adopt it");
    }

    manifest[s_ShadowProxyKey] = pending.entry;
    m_Summary.outcome          = ShadowProxyOutcome::Generated;

    return WritePendingProxy(pending.proxyPath, pending, manifest);
}

//Keeps the edited proxy of the previous entry: stamped with the world model's digests when its casters did not move,
//else left stale with the pending proxy beside it. An entry without a casterDigest to compare is refused.
bool CShadowProxyPackageUpdate::KeepEditedProxy(const nlohmann::json& previous, const PendingShadowProxy& pending, nlohmann::json& manifest)
{
    const auto previousPath   = GetJSONString(previous, "model");
    const auto previousDigest = ReadCasterDigest(previous);

    if (previousDigest.empty())
        return RecordFailure(ConversionError::InvalidPackage, "the entry of the edited proxy " + previousPath + " has no casterDigest of version " + std::to_string(ShadowProxyCasterDigestVersion) + ": adopt it again");

    if (EqualsIgnoringASCIICase(previousDigest, ReadCasterDigest(pending.entry)))
    {
        auto kept          = previous;
        kept["worldModel"] = pending.entry["worldModel"];

        manifest[s_ShadowProxyKey] = std::move(kept);
        m_Summary.outcome          = ShadowProxyOutcome::Restamped;

        return WriteManifest(manifest);
    }

    const auto generatedPath = ReplaceProxyExtension(pending.proxyPath, ShadowProxyGeneratedExtension);

    if (EqualsIgnoringASCIICase(previousPath, generatedPath) || EqualsIgnoringASCIICase(previousPath, pending.reportPath))
        return RecordFailure(ConversionError::InvalidPackage, "the edited proxy " + previousPath + " is where the new proxy or its report goes: rename it and adopt it");

    m_Diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::StaleShadowProxy,
                         "the casters of the edited proxy " + previousPath + " moved: it is kept and stale, and the new proxy is " + generatedPath + "; merge the two and adopt the result");

    manifest[s_ShadowProxyKey] = previous;
    m_Summary.outcome          = ShadowProxyOutcome::Diverged;

    return WritePendingProxy(generatedPath, pending, manifest);
}

//The rebuild rules (docs/ShadowProxy.md, "Rebuild and adopt"): writes the pending proxy, or keeps an edited one, and
//the manifest with the entry that applies, last.
bool CShadowProxyPackageUpdate::WriteByRebuildRules(PreviousShadowProxy previousProxy, const nlohmann::json& previous, const PendingShadowProxy& pending, nlohmann::json& manifest)
{
    if (pending.entry.is_null())
    {
        if (previousProxy == PreviousShadowProxy::Edited)
            m_Diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::StaleShadowProxy, "the package has no shadow proxy any more: adopt the edited proxy " + GetJSONString(previous, "model") + " to name it again");

        m_Summary.outcome = ShadowProxyOutcome::None;

        return WriteManifest(manifest);
    }

    if (previousProxy == PreviousShadowProxy::Edited)
        return KeepEditedProxy(previous, pending, manifest);

    return ReplaceProxy(previousProxy, previous, pending, manifest);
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

//Generates the proxy of the package's world model again and writes it by the rebuild rules.
void CShadowProxyPackageUpdate::Rebuild()
{
    nlohmann::json    manifest;
    PackageWorldModel world;

    if (!ReadManifest(manifest) || !LoadWorldModel(manifest, world))
        return;

    const auto previous      = GetJSONMember(manifest, s_ShadowProxyKey);
    const auto previousProxy = ClassifyPreviousEntry(previous);
    const auto parameters    = SelectParameters(previous);

    ShadowProxyBuild build;
    std::string      error;

    //A rebuild has no BSP, only the world model's own spatial data.
    if (!BuildShadowProxy(world.model, parameters, nullptr, build, error))
    {
        RecordFailure(ConversionError::InvalidPackage, "the shadow proxy of " + world.path + " could not be generated: " + error);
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

    WriteByRebuildRules(previousProxy, previous, pending, manifest);
}

//Reads the edited proxy, a GLB that references no other file.
bool CShadowProxyPackageUpdate::LoadEditedProxy(const std::string& editedPath, std::vector<std::uint8_t>& file, tinygltf::Model& proxy)
{
    if (!ReadPackageFile(editedPath, file))
        return RecordFailure(ConversionError::InvalidShadowProxy, "cannot read the edited proxy " + editedPath);

    const ExternalFiles noFiles;
    std::string         error;

    if (!IsGLB(file))
        return RecordFailure(ConversionError::InvalidShadowProxy, "the edited proxy " + editedPath + " is not a GLB");

    if (!LoadGLTFDocument(file, {}, noFiles, proxy, error))
        return RecordFailure(ConversionError::InvalidShadowProxy, "the edited proxy " + editedPath + " is not a GLB tinygltf reads: " + error);

    return true;
}

//Reports each group whose opaque casters have open edges, for a person to check.
void CShadowProxyPackageUpdate::ReportOpenEdges(const ShadowProxyCheck& check)
{
    for (const auto& open : check.openEdges)
    {
        const auto& first    = open.first;
        const auto  position = "(" + std::to_string(first.x) + ", " + std::to_string(first.y) + ", " + std::to_string(first.z) + ")";

        m_Diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::OpenShadowProxyEdges, open.group + " has " + std::to_string(open.count) + " open edges, which no triangle bounds the other way, the first at " + position);
    }
}

//Checks <resource>.shadow.edited.glb against the proxy document and names it in the manifest as the package's proxy.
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
        RecordFailure(ConversionError::InvalidPackage, "the casters of " + world.path + " cannot be read: " + error);
        return;
    }

    if (!GetJSONNumber(manifest, "unitScale", unitScale) || !(unitScale > 0))
    {
        RecordFailure(ConversionError::InvalidPackage, "the manifest has no unitScale above 0");
        return;
    }

    CopyTruncatedString(m_Summary.szCasterDigest, casters.casterDigest);

    const auto                editedPath = GetResourcePath(world.path) + ShadowProxyEditedExtension;
    std::vector<std::uint8_t> file;
    tinygltf::Model           proxy;
    ShadowProxyCheck          check;

    if (!LoadEditedProxy(editedPath, file, proxy))
        return;

    CheckShadowProxyDocument(proxy, world.model, casters, unitScale, check);

    if (!check.problems.empty())
    {
        RecordFailure(ConversionError::InvalidShadowProxy, DescribeProblems(editedPath, check.problems));
        return;
    }

    ReportOpenEdges(check);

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

//The entry of the manifest a conversion replaces, and what it names. A previous manifest that cannot be parsed has an
//entry that cannot be used.
void CShadowProxyPackageUpdate::ReadPreviousEntry(nlohmann::json& previous, PreviousShadowProxy& previousProxy)
{
    previous      = nullptr;
    previousProxy = PreviousShadowProxy::None;

    if (!m_Request.pPreviousManifest)
        return;

    const auto* pBegin = m_Request.pPreviousManifest;
    const auto  old    = nlohmann::json::parse(pBegin, pBegin + static_cast<std::size_t>(m_Request.previousManifestBytes), nullptr, false);

    if (!old.is_object())
    {
        m_Diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::UnusableShadowProxyEntry, "the previous manifest " + m_ManifestPath + " is not a render manifest: its shadow proxy entry is not kept");
        previousProxy = PreviousShadowProxy::Unusable;
        return;
    }

    previous      = GetJSONMember(old, s_ShadowProxyKey);
    previousProxy = ClassifyPreviousEntry(previous);
}

//The proxy a conversion generated, as its manifest names it and the request gives it: an entry whose proxy is not the
//request's, or a request without the proxy or its report, is refused.
bool CShadowProxyPackageUpdate::ReadConvertedProxy(const nlohmann::json& converted, PendingShadowProxy& pending)
{
    pending.entry = GetJSONMember(converted, s_ShadowProxyKey);

    if (pending.entry.is_null())
        return true;

    pending.proxyPath     = GetJSONString(pending.entry, "model");
    pending.pProxy        = m_Request.pGeneratedProxy;
    pending.proxyBytes    = static_cast<std::size_t>(m_Request.generatedProxyBytes);
    pending.pReport       = m_Request.pGeneratedReport;
    pending.reportBytes   = static_cast<std::size_t>(m_Request.generatedReportBytes);
    const bool bProxyPath = IsPackagePath(pending.proxyPath) && EndsWith(pending.proxyPath, ShadowProxyExtension);
    const bool bFiles     = pending.pProxy && pending.proxyBytes && pending.pReport && pending.reportBytes;

    if (!bProxyPath || !bFiles)
        return RecordFailure(ConversionError::InvalidRequest, "the converted manifest names a shadow proxy the request does not give");

    if (!EqualsIgnoringASCIICase(GetJSONString(pending.entry, "proxySha256"), HashBytes(pending.pProxy, pending.proxyBytes)))
        return RecordFailure(ConversionError::InvalidRequest, "the generated proxy of the request is not the one the converted manifest names");

    pending.reportPath = ReplaceProxyExtension(pending.proxyPath, ShadowProxyReportExtension);

    CopyTruncatedString(m_Summary.szCasterDigest, ReadCasterDigest(pending.entry));

    return true;
}

//Writes the files a conversion held back by the rebuild rules, against the package as the conversion found it.
void CShadowProxyPackageUpdate::Reconcile()
{
    nlohmann::json      converted;
    nlohmann::json      previous;
    PreviousShadowProxy previousProxy{};
    PendingShadowProxy  pending;
    const auto          convertedBytes = static_cast<std::size_t>(m_Request.convertedManifestBytes);

    if (!ParseManifest(m_Request.pConvertedManifest, convertedBytes, "the converted manifest", converted))
        return;

    if (FindWorldModelPath(converted).empty())
    {
        RecordFailure(ConversionError::InvalidRequest, "the converted manifest names no single world model");
        return;
    }

    if (!ReadConvertedProxy(converted, pending))
        return;

    ReadPreviousEntry(previous, previousProxy);
    WriteByRebuildRules(previousProxy, previous, pending, converted);
}

//Checks the request: its reader and sink, the manifest's path, the borrowed files, the parameters, and the files a
//command needs.
bool CShadowProxyPackageUpdate::ValidateRequest()
{
    if (!m_Request.pFileReader || !m_Request.pOutputSink)
        return RecordFailure(ConversionError::InvalidRequest, "the request has no file reader or no output sink");

    if (!m_Request.szManifestPath || !ValidRequestString(m_Request.szManifestPath) || !IsPackagePath(m_Request.szManifestPath))
        return RecordFailure(ConversionError::InvalidRequest, "the manifest path is not a relative path of at most " + std::to_string(MaxConversionStringLength) + " bytes");

    const auto IsBorrowed = [](const std::uint8_t* pData, std::uint64_t bytes) {
        return (pData || !bytes) && bytes <= std::numeric_limits<std::size_t>::max();
    };

    const bool bViews = IsBorrowed(m_Request.pPreviousManifest, m_Request.previousManifestBytes) && IsBorrowed(m_Request.pConvertedManifest, m_Request.convertedManifestBytes) &&
        IsBorrowed(m_Request.pGeneratedProxy, m_Request.generatedProxyBytes) && IsBorrowed(m_Request.pGeneratedReport, m_Request.generatedReportBytes);

    if (!bViews)
        return RecordFailure(ConversionError::InvalidRequest, "a file of the request has bytes but no data");

    const bool bThickness = m_Request.thickness == 0 || (std::isfinite(m_Request.thickness) && m_Request.thickness > 0);
    const bool bChunkSize = m_Request.chunkSize == 0 || (std::isfinite(m_Request.chunkSize) && m_Request.chunkSize >= MinShadowProxyChunkSize);

    if (!bThickness || !bChunkSize)
        return RecordFailure(ConversionError::InvalidRequest, "the thickness must be 0 or finite and above 0, the chunk size 0 or finite and at least " + nlohmann::json(MinShadowProxyChunkSize).dump());

    if (m_Request.command == ShadowProxyCommand::Reconcile && (!m_Request.pConvertedManifest || !m_Request.convertedManifestBytes))
        return RecordFailure(ConversionError::InvalidRequest, "a reconcile request has no converted manifest");

    m_ManifestPath      = m_Request.szManifestPath;
    m_ManifestDirectory = GetDirectory(m_ManifestPath);

    return true;
}

//Carries out the request's command once the request is valid.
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
            RecordFailure(ConversionError::InvalidRequest, "unknown shadow proxy command");
            break;
    }
}

//UtilGoldSrcAssetConverterAPI_013::UpdateShadowProxy: carries out the request, turning exceptions into errors; a
//failed request has no outcome.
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
