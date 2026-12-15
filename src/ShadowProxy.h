#if !defined(SHADOW_PROXY_H)
#    define SHADOW_PROXY_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "IUtilGoldSrcAssetConverter.h"
#    include "ShadowProxyGLTF.h"
#    include "ShadowProxyTriangleTree.h"
#    include "TinyGLTF.h"

#    include <nlohmann/json.hpp>

#    include <cstdint>
#    include <map>
#    include <set>
#    include <string>
#    include <tuple>
#    include <utility>
#    include <vector>

//The shadow proxy of a converted map (docs/ShadowProxy.md): geometry that only casts shadows, generated from the
//casters of the world model. ReadShadowCasters selects them from the world model's glTF and digests them;
//BuildShadowProxy thickens the opaque ones into closed solids, copies the masked ones and writes the proxy and its
//report. Both read the glTF as a file gives it, so that a proxy generated during a conversion and one generated later
//from the written file are the same.
namespace GoldSrcAssetConverter
{
//The schema of the manifest's shadowProxy entry and of the proxy document.
constexpr std::uint32_t ShadowProxySchemaVersion = 1;

//The rules of casterDigest (docs/ShadowProxy.md, "Staleness").
constexpr std::uint32_t ShadowProxyCasterDigestVersion = 1;

//The glTF alpha mode of masked casters, in the world model and in the proxy.
constexpr char MaskAlphaMode[] = "MASK";

//Changes whenever the same world model and parameters give another proxy or report; the manifest entry's generator.
constexpr std::uint32_t ShadowProxyGeneratorVersion = 2;

//The schema of the report <resource>.shadow.report.json.
constexpr std::uint32_t ShadowProxyReportSchemaVersion = 2;

//The files of a proxy, after the resource name, in the asset directory: the generated proxy and its report, a proxy
//edited by hand that adopt names, and the proxy rebuild writes beside an edited one whose casters moved.
constexpr char ShadowProxyExtension[]          = ".shadow.glb";
constexpr char ShadowProxyReportExtension[]    = ".shadow.report.json";
constexpr char ShadowProxyEditedExtension[]    = ".shadow.edited.glb";
constexpr char ShadowProxyGeneratedExtension[] = ".shadow.generated.glb";

//The manifest entry's origin of a proxy (docs/ShadowProxy.md, "Manifest entry").
constexpr char ShadowProxyGeneratedOrigin[] = "generated";
constexpr char ShadowProxyEditedOrigin[]    = "edited";

//The names of the proxy document (docs/ShadowProxy.md, "The proxy document").
constexpr char ShadowProxyRootNodeName[]     = "BSP_Root";
constexpr char ShadowProxyStaticGroupName[]  = "ShadowProxy_Static";
constexpr char ShadowProxyBrushGroupPrefix[] = "ShadowProxy_Model_";

//The group of the static set; a runtime brush model's group is its model index, from 1.
constexpr std::uint32_t ShadowProxyStaticGroup = 0;

//The thickness of the opaque solids and the size of the static set's chunks, in GoldSrc units (see
//BSPConversionOptions::shadowProxyThickness and shadowProxyChunkSize).
struct ShadowProxyParameters
{
    double thickness{};
    double chunkSize{};
};

//What a primitive of the world model is to its group: a caster, opaque or masked, or a face that casts nothing here
//but bounds the solid behind the casters, such as sky and water.
enum class ShadowPrimitiveRole : std::uint32_t
{
    Opaque,
    Masked,
    Stopper
};

//A BSP face among a primitive's triangles: a face record of extras.goldsrc.faces.
struct ShadowFaceRange
{
    std::uint32_t face{};
    std::uint32_t firstIndex{};
    std::uint32_t indexCount{};
};

//The model of a primitive that comes from no BSP model, or whose model's coordinates cannot be found.
constexpr std::int64_t ShadowProxyNoModel = -1;

//A primitive of the world model in its group's coordinates: GoldSrc coordinates of the map for the static set, those
//of the brush model for its group. texcoords is TEXCOORD_0 of a masked caster; faces are the face records of an opaque
//caster, empty when the primitive has none that hold.
//model is the BSP model whose hull 0 should hold the primitive's solid, and groupToModel takes the group's coordinates
//into that model's. For a package-owned entity of the static set it is the inverse of the entity node's transform;
//the primitive's own nodes below it are not undone, as they move the geometry away from where the BSP has it.
struct ShadowGroupPrimitive
{
    ShadowPrimitiveRole                 role{ShadowPrimitiveRole::Opaque};
    int                                 material{-1};
    std::vector<Vector3d>               positions;
    std::vector<GoldSrcRender::Vector2> texcoords;
    std::vector<std::uint32_t>          indices;
    std::vector<ShadowFaceRange>        faces;
    std::int64_t                        model{ShadowProxyNoModel};
    Matrix4d                            groupToModel{IdentityMatrix4d};
};

struct ShadowCasterGroup
{
    std::uint32_t                     group{ShadowProxyStaticGroup};
    std::vector<ShadowGroupPrimitive> primitives;
};

//The casters of a world model (docs/ShadowProxy.md, "What casts shadows"). groups holds the static set first, then
//every runtime brush model with a caster, by model index. runtimeModels lists the runtime brush models, with a caster
//or not, in increasing order: the models a proxy may have a group for. rootNode is the scene's root node, BSP_Root,
//whose transform the proxy's root copies; casterDigest is casterDigest version 1, in lowercase hexadecimal.
struct ShadowCasterSet
{
    int                            rootNode{-1};
    std::vector<ShadowCasterGroup> groups;
    std::vector<std::uint32_t>     runtimeModels;
    std::string                    casterDigest;
};

//A generated proxy: the GLB, the report's JSON text and the digest of the casters it was generated from.
struct ShadowProxyBuild
{
    std::vector<std::uint8_t> proxy;
    std::string               report;
    std::string               casterDigest;
};

//Reads a world model from its file without its images: a GLB, or a .gltf whose buffers are data URIs (as the converter
//writes it). False with a reason when tinygltf cannot read it.
bool LoadShadowProxyWorldModel(const std::vector<std::uint8_t>& file, tinygltf::Model& model, std::string& error);

//Selects and digests the casters of a converted map's world model. False with a reason when the model is not one: no
//extras.goldsrc models table, a scene without a single root, or a caster that cannot be read.
bool ReadShadowCasters(const tinygltf::Model& world, ShadowCasterSet& casters, std::string& error);

struct ShadowProxyHull;

//Generates the shadow proxy of a world model (docs/ShadowProxy.md, "The proxy document") and its report. False with a
//reason when its casters cannot be read (see ReadShadowCasters) or a masked caster's material name names more than one
//material. pBSPHull is the hull of the BSP being converted, which the report checks the solids against when the world
//model embeds no spatial data that can be used; null for a rebuild, which has the world model only.
bool BuildShadowProxy(const tinygltf::Model& world, const ShadowProxyParameters& parameters, const ShadowProxyHull* pBSPHull, ShadowProxyBuild& build, std::string& error);

//A buffer of the world model in another file: its uri as the glTF writes it and the digest of the file it names.
struct ShadowProxyBufferDigest
{
    std::string uri;
    std::string sha256;
};

//The digests of the world model's files, the manifest entry's worldModel: its own file, and every buffer it keeps in
//another file, in buffer order.
struct ShadowProxyWorldModelDigests
{
    std::string                          sha256;
    std::vector<ShadowProxyBufferDigest> buffers;
};

nlohmann::json MakeShadowProxyWorldModelJSON(const ShadowProxyWorldModelDigests& digests);

//The manifest's shadowProxy entry for a proxy generated at proxyPath from the world model of digests worldModel.
nlohmann::json MakeShadowProxyManifestEntry(const std::string& proxyPath, const ShadowProxyWorldModelDigests& worldModel, const ShadowProxyBuild& build, const ShadowProxyParameters& parameters);

//Finds the open edges of triangles: a directed edge between two positions, each position once by its coordinates,
//that some triangle bounds and none bounds the other way. How often each direction occurs does not matter, so faces
//that coincide, as where the generator's solids of a thin brush overlap, close the same edges whether they are kept
//or merged into one, as Blender does on import.
class CShadowProxyEdgeCounter
{
public:
    void AddTriangle(const Vector3d& a, const Vector3d& b, const Vector3d& c);

    //The number of open edges, and the first of them in vertex order.
    std::size_t CountOpenEdges(Vector3d& first) const;

private:
    std::uint32_t GetVertex(const Vector3d& position);

    std::map<std::tuple<double, double, double>, std::uint32_t> m_Vertices;
    std::vector<Vector3d>                                       m_Positions;
    std::set<std::pair<std::uint32_t, std::uint32_t>>           m_Edges;
};

//The open edges of a group's opaque casters: how many, and where the first is in the group's coordinates.
struct ShadowProxyOpenEdges
{
    std::string group;
    std::size_t count{};
    Vector3d    first;
};

//What adopt finds in a proxy edited by hand (docs/ShadowProxy.md, "The proxy document"): problems make it invalid;
//openEdges, by group, are for a person to check, as the faces the generator keeps one-sided have them too.
struct ShadowProxyCheck
{
    std::vector<std::string>          problems;
    std::vector<ShadowProxyOpenEdges> openEdges;
};

//Checks the proxy document proxy against world, the world model whose casters are casters, for a manifest whose
//unitScale is unitScale.
void CheckShadowProxyDocument(const tinygltf::Model& proxy, const tinygltf::Model& world, const ShadowCasterSet& casters, double unitScale, ShadowProxyCheck& check);
} // namespace GoldSrcAssetConverter

#endif
