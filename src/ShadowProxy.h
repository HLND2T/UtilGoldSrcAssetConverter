#if !defined(SHADOW_PROXY_H)
#    define SHADOW_PROXY_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "IUtilGoldSrcAssetConverter.h"
#    include "ShadowProxyTriangleTree.h"
#    include "TinyGLTF.h"

#    include <nlohmann/json.hpp>

#    include <cstdint>
#    include <string>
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

//Changes whenever the same world model and parameters give another proxy or report; the manifest entry's generator.
constexpr std::uint32_t ShadowProxyGeneratorVersion = 1;

//The schema of the report <resource>.shadow.report.json.
constexpr std::uint32_t ShadowProxyReportSchemaVersion = 1;

//The files of a proxy, after the resource name, in the asset directory.
constexpr char ShadowProxyExtension[]       = ".shadow.glb";
constexpr char ShadowProxyReportExtension[] = ".shadow.report.json";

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

//A primitive of the world model in its group's coordinates: GoldSrc coordinates of the map for the static set, those
//of the brush model for its group. texcoords is TEXCOORD_0 of a masked caster; faces are the face records of an opaque
//caster, empty when the primitive has none that hold.
struct ShadowGroupPrimitive
{
    ShadowPrimitiveRole                 role{ShadowPrimitiveRole::Opaque};
    int                                 material{-1};
    std::vector<Vector3d>               positions;
    std::vector<GoldSrcRender::Vector2> texcoords;
    std::vector<std::uint32_t>          indices;
    std::vector<ShadowFaceRange>        faces;
};

struct ShadowCasterGroup
{
    std::uint32_t                     group{ShadowProxyStaticGroup};
    std::vector<ShadowGroupPrimitive> primitives;
};

//The casters of a world model (docs/ShadowProxy.md, "What casts shadows"). groups holds the static set first, then
//every runtime brush model with a caster, by model index. rootNode is the scene's root node, BSP_Root, whose transform
//the proxy's root copies; casterDigest is casterDigest version 1, in lowercase hexadecimal.
struct ShadowCasterSet
{
    int                            rootNode{-1};
    std::vector<ShadowCasterGroup> groups;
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
bool LoadShadowProxyWorldModel(const std::vector<std::uint8_t>& file, OutputFormat format, tinygltf::Model& model, std::string& error);

//Selects and digests the casters of a converted map's world model. False with a reason when the model is not one: no
//extras.goldsrc models table, a scene without a single root, or a caster that cannot be read.
bool ReadShadowCasters(const tinygltf::Model& world, ShadowCasterSet& casters, std::string& error);

//Generates the shadow proxy of a world model (docs/ShadowProxy.md, "The proxy document") and its report. False with a
//reason when its casters cannot be read (see ReadShadowCasters) or a masked caster's material name names more than one
//material.
bool BuildShadowProxy(const tinygltf::Model& world, const ShadowProxyParameters& parameters, ShadowProxyBuild& build, std::string& error);

//The manifest's shadowProxy entry for a proxy generated at proxyPath from the world model whose file has the digest
//worldModelDigest and keeps its buffer in itself.
nlohmann::json MakeShadowProxyManifestEntry(const std::string& proxyPath, const std::string& worldModelDigest, const ShadowProxyBuild& build, const ShadowProxyParameters& parameters);
} // namespace GoldSrcAssetConverter

#endif
