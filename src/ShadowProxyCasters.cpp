#include "ShadowProxy.h"

#include "BSPConverterInternal.h"
#include "ConversionCommon.h"
#include "SHA256.h"
#include "ShadowProxyGLTF.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <set>
#include <string_view>

namespace GoldSrcAssetConverter
{
//The material extras that select casters (docs/GoldSrcBSPExtrasSchema.md, "Material extras").
constexpr char s_SkySurfaceType[]     = "sky";
constexpr char s_SkyBoxSurfaceType[]  = "skybox";
constexpr char s_WaterSurfaceType[]   = "water";
constexpr char s_TriggerTextureName[] = "aaatrigger";
constexpr char s_BlendAlphaMode[]     = "BLEND";

//Face record columns a primitive's triangles are grouped by, and their values in FaceRecordColumns.
constexpr char        s_FaceColumn[]       = "face";
constexpr char        s_FirstIndexColumn[] = "firstIndex";
constexpr char        s_IndexCountColumn[] = "indexCount";
constexpr std::size_t s_FaceValue          = 0;
constexpr std::size_t s_FirstIndexValue    = 1;
constexpr std::size_t s_IndexCountValue    = 2;
constexpr std::size_t s_FaceRecordValues   = 3;

using FaceRecordColumns = std::array<std::size_t, s_FaceRecordValues>;

//The corners of a triangle a mirroring transform swaps to turn it back.
constexpr std::size_t s_SecondCorner = 1;
constexpr std::size_t s_ThirdCorner  = 2;

//The digest's kinds of caster.
constexpr std::uint32_t s_OpaqueDigestKind = 0;
constexpr std::uint32_t s_MaskedDigestKind = 1;

//The meshes of a BSP model by kind, extras.goldsrc.models[].meshes, -1 for none.
struct BSPModelMeshes
{
    BSPGeometryKindMeshes meshes{BSPNoGeometryKindMeshes};

    int Get(BSPGeometryKind kind) const
    {
        return meshes[static_cast<std::size_t>(kind)];
    }
};

//Who shows a BSP model among the entity nodes, as the backend decides it (docs/ShadowProxy.md, "What casts shadows").
enum class BSPModelOwnership : std::uint32_t
{
    Unreferenced,
    Package,
    Runtime
};

//Where a node of the scene is: under no entity node, under the world's, under a package-owned entity's or under
//another entity's.
enum class ShadowNodeScope : std::uint32_t
{
    Outside,
    World,
    Package,
    Runtime
};

//A caster's record of casterDigest version 1 and the keys it is sorted by.
struct CasterDigestRecord
{
    std::uint32_t             group{};
    std::vector<std::string>  pathNames;
    std::string               meshName;
    std::uint32_t             primitive{};
    std::uint32_t             order{};
    std::vector<std::uint8_t> bytes;
};

//What the traversal of the scene carries down to a node.
struct ShadowNodeVisit
{
    std::vector<int> path;
    Matrix4d         transform{IdentityMatrix4d};
    ShadowNodeScope  scope{ShadowNodeScope::Outside};
    std::int64_t     model{ShadowProxyNoModel};
    Matrix4d         groupToModel{IdentityMatrix4d};
};

//Writes the little-endian values of a digest record.
class CDigestRecordWriter
{
public:
    explicit CDigestRecordWriter(std::vector<std::uint8_t>& bytes) :
        m_Bytes(bytes)
    {
    }

    void WriteUInt32(std::uint32_t value)
    {
        for (std::size_t i = 0; i < sizeof(value); ++i)
            m_Bytes.push_back(static_cast<std::uint8_t>(value >> (i * CHAR_BIT)));
    }

    void WriteFloat32(float value)
    {
        std::uint32_t bits{};
        std::memcpy(&bits, &value, sizeof(bits));
        WriteUInt32(bits);
    }

    void WriteFloat64(double value)
    {
        std::uint64_t bits{};
        std::memcpy(&bits, &value, sizeof(bits));

        for (std::size_t i = 0; i < sizeof(bits); ++i)
            m_Bytes.push_back(static_cast<std::uint8_t>(bits >> (i * CHAR_BIT)));
    }

    void WriteString(const std::string& text)
    {
        WriteUInt32(static_cast<std::uint32_t>(text.size()));
        m_Bytes.insert(m_Bytes.end(), text.begin(), text.end());
    }

private:
    std::vector<std::uint8_t>& m_Bytes;
};

//A non-negative integer of an extras value: an integer, or a real number without fraction as tinygltf reads large ones.
static bool ReadExtrasInteger(const tinygltf::Value& value, std::int64_t& integer)
{
    if (value.IsInt())
    {
        integer = value.Get<int>();
        return true;
    }

    if (value.IsReal())
    {
        const auto real = value.Get<double>();
        const bool bInteger =
            std::isfinite(real) && std::floor(real) == real && std::abs(real) <= static_cast<double>(std::numeric_limits<std::int32_t>::max());

        if (bInteger)
            integer = static_cast<std::int64_t>(real);

        return bInteger;
    }

    return false;
}

static const tinygltf::Value& GetGoldSrcExtras(const tinygltf::Value& extras)
{
    return GetExtrasMember(extras, "goldsrc");
}

static std::string GetExtrasString(const tinygltf::Value& object, const char* szKey)
{
    const auto& value = GetExtrasMember(object, szKey);

    return value.IsString() ? value.Get<std::string>() : std::string{};
}

//Whether the primitive is a water volume's shell (extras.goldsrc.waterVolumeShell).
static bool IsWaterVolumeShell(const tinygltf::Primitive& primitive)
{
    const auto& shell = GetExtrasMember(GetGoldSrcExtras(primitive.extras), "waterVolumeShell");

    return shell.IsBool() && shell.Get<bool>();
}

//Whether the material has the aaatrigger tool texture: its originalTextureName, or without one its name, as the
//backend reads it.
static bool IsTriggerMaterial(const tinygltf::Material& material)
{
    const std::string_view triggerName(s_TriggerTextureName);
    const auto&            textureName = GetExtrasMember(GetGoldSrcExtras(material.extras), "originalTextureName");

    if (textureName.IsString())
        return EqualsIgnoringASCIICase(textureName.Get<std::string>(), triggerName);

    const bool bPrefixed = material.name.size() >= triggerName.size();

    return bPrefixed && EqualsIgnoringASCIICase(std::string_view(material.name).substr(0, triggerName.size()), triggerName);
}

//Whether the material shadows no light (extras.goldsrc.occludesLights false): a brush that holds a point light.
static bool IsNonOccludingMaterial(const tinygltf::Material& material)
{
    const auto& occludesLights = GetExtrasMember(GetGoldSrcExtras(material.extras), "occludesLights");

    return occludesLights.IsBool() && !occludesLights.Get<bool>();
}

//What a primitive is to the shadow proxy by its mode, indices and material; false for one that is left out: not
//indexed triangles, a water volume's shell, which lies behind the solid it closes the water against, a trigger, a
//BLEND material or one that shadows no light.
static bool ClassifyPrimitive(const tinygltf::Model& world, const tinygltf::Primitive& primitive, ShadowPrimitiveRole& role)
{
    if (primitive.mode != TINYGLTF_MODE_TRIANGLES || primitive.indices < 0)
        return false;

    if (IsWaterVolumeShell(primitive))
        return false;

    role = ShadowPrimitiveRole::Opaque;

    const bool bMaterial = primitive.material >= 0 && static_cast<std::size_t>(primitive.material) < world.materials.size();

    if (bMaterial)
    {
        const auto& material    = world.materials[primitive.material];
        const auto  surfaceType = GetExtrasString(GetGoldSrcExtras(material.extras), "surfaceType");
        const bool  bStopper    = surfaceType == s_SkySurfaceType || surfaceType == s_SkyBoxSurfaceType || surfaceType == s_WaterSurfaceType;

        if (bStopper)
            role = ShadowPrimitiveRole::Stopper;
        else if (IsTriggerMaterial(material) || material.alphaMode == s_BlendAlphaMode || IsNonOccludingMaterial(material))
            return false;
        else if (material.alphaMode == MaskAlphaMode)
            role = ShadowPrimitiveRole::Masked;
    }

    return true;
}

//The column named szName of the face records, among the asset's faceRecordFields; false when there is none.
static bool FindFaceRecordColumn(const tinygltf::Value& fields, const char* szName, std::size_t& column)
{
    for (std::size_t i = 0; i < fields.ArrayLen(); ++i)
    {
        const auto& field = GetExtrasElement(fields, i);

        if (field.IsString() && field.Get<std::string>() == szName)
        {
            column = i;
            return true;
        }
    }

    return false;
}

//The columns of the face records that place a face's triangles; false when one is missing.
static bool FindFaceRecordColumns(const tinygltf::Value& goldsrc, FaceRecordColumns& columns)
{
    const auto& fields = GetExtrasMember(goldsrc, "faceRecordFields");

    return fields.IsArray() && FindFaceRecordColumn(fields, s_FaceColumn, columns[s_FaceValue]) && FindFaceRecordColumn(fields, s_FirstIndexColumn, columns[s_FirstIndexValue]) &&
        FindFaceRecordColumn(fields, s_IndexCountColumn, columns[s_IndexCountValue]);
}

//The face records of an opaque caster whose triangles they place: each range whole triangles within the indices, no
//triangle in two ranges. Empty when the primitive has none or one does not hold, so that its triangles are taken one
//by one.
static std::vector<ShadowFaceRange> ReadFaceRanges(const tinygltf::Primitive& primitive, const FaceRecordColumns& columns, std::size_t indexCount)
{
    std::vector<ShadowFaceRange> ranges;
    std::vector<bool>            placed(indexCount / TriangleCornerCount);

    const auto& records = GetExtrasMember(GetGoldSrcExtras(primitive.extras), "faces");

    if (!records.IsArray())
        return ranges;

    constexpr auto s_Corners = static_cast<std::int64_t>(TriangleCornerCount);

    for (std::size_t i = 0; i < records.ArrayLen(); ++i)
    {
        const auto&  record = GetExtrasElement(records, i);
        std::int64_t values[s_FaceRecordValues]{};
        bool         bValid = record.IsArray();

        for (std::size_t value = 0; value < s_FaceRecordValues && bValid; ++value)
            bValid = columns[value] < record.ArrayLen() && ReadExtrasInteger(GetExtrasElement(record, columns[value]), values[value]) && values[value] >= 0;

        const auto first           = values[s_FirstIndexValue];
        const auto count           = values[s_IndexCountValue];
        const bool bWholeTriangles = bValid && first % s_Corners == 0 && count % s_Corners == 0;

        if (!bWholeTriangles || static_cast<std::uint64_t>(first + count) > indexCount)
            return {};

        const auto begin = placed.begin() + first / s_Corners;
        const auto end   = begin + count / s_Corners;

        if (std::find(begin, end, true) != end)
            return {};

        std::fill(begin, end, true);
        ranges.push_back({static_cast<std::uint32_t>(values[s_FaceValue]), static_cast<std::uint32_t>(first), static_cast<std::uint32_t>(count)});
    }

    return ranges;
}

//The meshes of every BSP model, from the asset's models table, where packages before extras schema 17 have no glass; false
//when it is missing or names a mesh the document does not have.
static bool ReadModelMeshes(const tinygltf::Model& world, const tinygltf::Value& goldsrc, std::vector<BSPModelMeshes>& models, std::string& error)
{
    const auto& table = GetExtrasMember(goldsrc, "models");

    if (!table.IsArray() || !table.ArrayLen())
    {
        error = "the world model has no extras.goldsrc models table";
        return false;
    }

    models.resize(table.ArrayLen());

    for (std::size_t model = 0; model < models.size(); ++model)
    {
        const auto& meshes = GetExtrasMember(GetExtrasElement(table, model), "meshes");

        for (std::uint32_t kind = 0; kind < BSPGeometryKindCount; ++kind)
        {
            const auto&  value = GetExtrasMember(meshes, GetGeometryKindName(static_cast<BSPGeometryKind>(kind)));
            std::int64_t mesh  = -1;
            const bool   bMesh = ReadExtrasInteger(value, mesh) || value.Type() == tinygltf::NULL_TYPE;

            if (!bMesh || mesh < -1 || mesh >= static_cast<std::int64_t>(world.meshes.size()))
            {
                error = "the models table names no mesh of the document for model " + std::to_string(model);
                return false;
            }

            models[model].meshes[kind] = static_cast<int>(mesh);
        }
    }

    return true;
}

//The ownership of every BSP model from the entity nodes of the document: package-owned when every entity node showing
//it has STATIC_PROP and a name no other node has.
static std::vector<BSPModelOwnership> ReadModelOwnership(const tinygltf::Model& world, std::size_t modelCount, std::vector<std::int64_t>& entityModels)
{
    std::map<std::string, std::uint32_t> nameCounts;

    for (const auto& node : world.nodes)
        ++nameCounts[node.name];

    std::vector<BSPModelOwnership> ownership(modelCount, BSPModelOwnership::Unreferenced);
    entityModels.assign(world.nodes.size(), -1);

    for (std::size_t i = 0; i < world.nodes.size(); ++i)
    {
        const auto&  node   = world.nodes[i];
        const auto&  extras = GetGoldSrcExtras(node.extras);
        std::int64_t model{};

        if (!ReadExtrasInteger(GetExtrasMember(extras, "bspModelIndex"), model))
            continue;

        //Not a model of the table, such as -1 for a point entity: an entity node all the same.
        entityModels[i] = model < 0 || static_cast<std::size_t>(model) >= modelCount ? static_cast<std::int64_t>(modelCount) : model;

        const bool bSubmodel = model > 0 && static_cast<std::size_t>(model) < modelCount;

        if (!bSubmodel)
            continue;

        std::int64_t flags{};
        const bool   bFlags        = ReadExtrasInteger(GetExtrasMember(extras, "renderFlags"), flags) && flags >= 0;
        const bool   bStaticProp   = bFlags && (static_cast<std::uint64_t>(flags) & BSPRenderFlagStaticProp) != 0;
        const bool   bPackageOwned = bStaticProp && !node.name.empty() && nameCounts[node.name] == 1;
        auto&        owner         = ownership[static_cast<std::size_t>(model)];

        owner = bPackageOwned && owner != BSPModelOwnership::Runtime ? BSPModelOwnership::Package : BSPModelOwnership::Runtime;
    }

    return ownership;
}

/*
====================
CShadowCasterReader

Walks the world model: the static set through the scene, from its root node, and the runtime brush models through the
models table. Every primitive it keeps becomes a primitive of its group, and every caster a record of the digest.
====================
*/
class CShadowCasterReader
{
public:
    CShadowCasterReader(const tinygltf::Model& world, ShadowCasterSet& casters) :
        m_World(world), m_Casters(casters)
    {
    }

    bool Read(std::string& error);

private:
    bool VisitNode(int node, ShadowNodeVisit visit, std::string& error);
    void PlaceModel(std::int64_t entityModel, ShadowNodeVisit& visit) const;
    bool AddMesh(std::uint32_t group, int mesh, const ShadowNodeVisit* pVisit, bool bCasterMesh, ShadowCasterGroup& casterGroup, std::string& error);
    bool AddPrimitive(std::uint32_t group, int mesh, std::uint32_t index, ShadowPrimitiveRole role, const ShadowNodeVisit* pVisit, ShadowCasterGroup& casterGroup, std::string& error);
    void AddDigestRecord(std::uint32_t group, int mesh, std::uint32_t index, ShadowPrimitiveRole role, const ShadowNodeVisit* pVisit, const std::vector<float>& positions, const std::vector<float>& texcoords, const std::vector<std::uint32_t>& indices);
    void FinishDigest();

    const tinygltf::Model&          m_World;
    ShadowCasterSet&                m_Casters;
    std::vector<BSPModelMeshes>     m_Models;
    std::vector<BSPModelOwnership>  m_Ownership;
    std::vector<std::int64_t>       m_EntityModels;
    FaceRecordColumns               m_FaceColumns{};
    bool                            m_bFaceRecords{};
    std::vector<bool>               m_Visited;
    std::vector<CasterDigestRecord> m_Records;
};

bool CShadowCasterReader::Read(std::string& error)
{
    const auto& goldsrc = GetGoldSrcExtras(m_World.asset.extras);

    if (!ReadModelMeshes(m_World, goldsrc, m_Models, error))
        return false;

    m_bFaceRecords = FindFaceRecordColumns(goldsrc, m_FaceColumns);
    m_Ownership    = ReadModelOwnership(m_World, m_Models.size(), m_EntityModels);

    const auto scene       = m_World.defaultScene >= 0 ? static_cast<std::size_t>(m_World.defaultScene) : 0;
    const bool bSingleRoot = scene < m_World.scenes.size() && m_World.scenes[scene].nodes.size() == 1;

    if (!bSingleRoot)
    {
        error = "the world model's scene does not have a single root node";
        return false;
    }

    m_Casters.rootNode = m_World.scenes[scene].nodes.front();
    m_Casters.groups.emplace_back();
    m_Visited.assign(m_World.nodes.size(), false);

    ShadowNodeVisit root;

    if (!VisitNode(m_Casters.rootNode, root, error))
        return false;

    for (std::uint32_t model = 1; model < m_Models.size(); ++model)
    {
        if (m_Ownership[model] == BSPModelOwnership::Package)
            continue;

        m_Casters.runtimeModels.push_back(model);

        ShadowCasterGroup group;
        group.group = model;

        //Glass shadows no light, whichever mesh it is in (ClassifyPrimitive).
        for (std::uint32_t kind = 0; kind < BSPGeometryKindCount; ++kind)
        {
            const auto geometryKind = static_cast<BSPGeometryKind>(kind);

            if (!AddMesh(model, m_Models[model].Get(geometryKind), nullptr, geometryKind == BSPGeometryKind::Surface, group, error))
                return false;
        }

        const bool bCaster = std::any_of(group.primitives.begin(), group.primitives.end(), [](const ShadowGroupPrimitive& primitive) {
            return primitive.role != ShadowPrimitiveRole::Stopper;
        });

        if (bCaster)
            m_Casters.groups.push_back(std::move(group));
    }

    FinishDigest();

    return true;
}

//Places the model of a brush entity's node, whose transform visit has reached: the world's coordinates are the static
//set's; another model's are the entity's, which the inverse of its transform takes the static set's back into.
void CShadowCasterReader::PlaceModel(std::int64_t entityModel, ShadowNodeVisit& visit) const
{
    visit.model        = static_cast<std::size_t>(entityModel) < m_Models.size() ? entityModel : ShadowProxyNoModel;
    visit.groupToModel = IdentityMatrix4d;

    if (visit.model > 0 && !InvertAffineMatrix(visit.transform, visit.groupToModel))
        visit.model = ShadowProxyNoModel;
}

bool CShadowCasterReader::VisitNode(int node, ShadowNodeVisit visit, std::string& error)
{
    if (node < 0 || static_cast<std::size_t>(node) >= m_World.nodes.size() || m_Visited[node])
    {
        error = "the world model's scene has a node that is not a tree node: " + std::to_string(node);
        return false;
    }

    if (visit.path.size() >= MaxSceneDepth)
    {
        error = "the world model's scene is deeper than " + std::to_string(MaxSceneDepth) + " nodes";
        return false;
    }

    m_Visited[node] = true;

    const auto& gltfNode = m_World.nodes[node];

    if (gltfNode.mesh >= static_cast<int>(m_World.meshes.size()))
    {
        error = "node " + std::to_string(node) + " names a mesh the world model does not have";
        return false;
    }

    //The root's transform turns GoldSrc coordinates into the scene's; the static set is in GoldSrc coordinates.
    if (node != m_Casters.rootNode)
        visit.transform = MultiplyMatrices(visit.transform, GetLocalMatrix(gltfNode));

    visit.path.push_back(node);

    const auto entityModel = m_EntityModels[node];

    if (entityModel == 0)
        visit.scope = ShadowNodeScope::World;
    else if (entityModel > 0)
        visit.scope = static_cast<std::size_t>(entityModel) < m_Models.size() && m_Ownership[entityModel] == BSPModelOwnership::Package ? ShadowNodeScope::Package : ShadowNodeScope::Runtime;

    //The model a brush entity's node shows, whose coordinates it places in the group's, and the nodes below with it.
    if (entityModel >= 0)
        PlaceModel(entityModel, visit);

    if (gltfNode.mesh >= 0)
    {
        const auto& world        = m_Models.front();
        const bool  bWorldMesh   = gltfNode.mesh == world.Get(BSPGeometryKind::Surface);
        const bool  bWorldBounds = gltfNode.mesh == world.Get(BSPGeometryKind::Sky) || gltfNode.mesh == world.Get(BSPGeometryKind::Water);
        const bool  bCasterMesh  = bWorldMesh || visit.scope == ShadowNodeScope::Package;

        //The world's surface is the world model's geometry wherever its node hangs.
        auto meshVisit = visit;

        if (bWorldMesh)
        {
            meshVisit.model        = 0;
            meshVisit.groupToModel = IdentityMatrix4d;
        }

        if ((bCasterMesh || bWorldBounds) && !AddMesh(ShadowProxyStaticGroup, gltfNode.mesh, &meshVisit, bCasterMesh, m_Casters.groups.front(), error))
            return false;
    }

    for (const auto child : gltfNode.children)
    {
        if (!VisitNode(child, visit, error))
            return false;
    }

    return true;
}

//Adds the primitives of mesh to casterGroup: casters when bCasterMesh, otherwise only faces that bound the solid.
bool CShadowCasterReader::AddMesh(std::uint32_t group, int mesh, const ShadowNodeVisit* pVisit, bool bCasterMesh, ShadowCasterGroup& casterGroup, std::string& error)
{
    if (mesh < 0)
        return true;

    const auto& primitives = m_World.meshes[mesh].primitives;

    for (std::uint32_t i = 0; i < primitives.size(); ++i)
    {
        if (primitives[i].material >= static_cast<int>(m_World.materials.size()))
        {
            error = "mesh " + m_World.meshes[mesh].name + " primitive " + std::to_string(i) + " names a material the world model does not have";
            return false;
        }

        ShadowPrimitiveRole role{};

        if (!ClassifyPrimitive(m_World, primitives[i], role))
            continue;

        if (!bCasterMesh)
            role = ShadowPrimitiveRole::Stopper;

        if (!AddPrimitive(group, mesh, i, role, pVisit, casterGroup, error))
            return false;
    }

    return true;
}

bool CShadowCasterReader::AddPrimitive(std::uint32_t group, int mesh, std::uint32_t index, ShadowPrimitiveRole role, const ShadowNodeVisit* pVisit, ShadowCasterGroup& casterGroup, std::string& error)
{
    const auto& primitive   = m_World.meshes[mesh].primitives[index];
    const auto  description = "mesh " + m_World.meshes[mesh].name + " primitive " + std::to_string(index);
    const auto  positionsAt = primitive.attributes.find("POSITION");

    std::vector<float>         positions;
    std::vector<float>         texcoords;
    std::vector<std::uint32_t> indices;

    const bool bPositions = positionsAt != primitive.attributes.end() && ReadFloatAccessor(m_World, positionsAt->second, TINYGLTF_TYPE_VEC3, Vector3Components, positions);
    const bool bIndices   = ReadIndexAccessor(m_World, primitive.indices, indices);

    if (!bPositions || !bIndices)
    {
        error = description + " has no float positions or indices that can be read";
        return false;
    }

    const bool bFinite = std::all_of(positions.begin(), positions.end(), [](float component) {
        return std::isfinite(component);
    });

    if (!bFinite)
    {
        error = description + " has a position that is not finite";
        return false;
    }

    const auto vertexCount = positions.size() / Vector3Components;
    const bool bTriangles  = indices.size() % TriangleCornerCount == 0 && std::all_of(indices.begin(), indices.end(), [vertexCount](std::uint32_t vertex) {
                                return vertex < vertexCount;
                             });

    if (!bTriangles)
    {
        error = description + " has indices that are not whole triangles of its vertices";
        return false;
    }

    if (role == ShadowPrimitiveRole::Masked)
    {
        const auto texcoordsAt = primitive.attributes.find("TEXCOORD_0");
        const bool bTexcoords  = texcoordsAt != primitive.attributes.end() && ReadFloatAccessor(m_World, texcoordsAt->second, TINYGLTF_TYPE_VEC2, Vector2Components, texcoords) &&
            texcoords.size() / Vector2Components == vertexCount;

        if (!bTexcoords)
        {
            error = description + " is masked without float TEXCOORD_0 for every vertex";
            return false;
        }

        const bool bFiniteTexcoords = std::all_of(texcoords.begin(), texcoords.end(), [](float component) {
            return std::isfinite(component);
        });

        if (!bFiniteTexcoords)
        {
            error = description + " has a texture coordinate that is not finite";
            return false;
        }
    }

    const auto& transform = pVisit ? pVisit->transform : IdentityMatrix4d;

    ShadowGroupPrimitive output;
    output.role     = role;
    output.material = primitive.material;
    output.indices  = indices;
    output.positions.reserve(vertexCount);

    //A brush model's group is in its model's coordinates.
    output.model        = pVisit ? pVisit->model : static_cast<std::int64_t>(group);
    output.groupToModel = pVisit ? pVisit->groupToModel : IdentityMatrix4d;

    for (std::size_t vertex = 0; vertex < vertexCount; ++vertex)
    {
        const auto* pPosition = &positions[vertex * Vector3Components];
        const auto  position  = TransformPoint(transform, pPosition[AxisX], pPosition[AxisY], pPosition[AxisZ]);

        if (!IsFloatCoordinate(position.x) || !IsFloatCoordinate(position.y) || !IsFloatCoordinate(position.z))
        {
            error = description + " has a position its node's transform takes outside the float range";
            return false;
        }

        output.positions.push_back(position);
    }

    //A mirroring transform turns the triangles' fronts around: their corners are reordered to keep them facing out.
    if (IsMirroring(transform))
    {
        for (std::size_t corner = 0; corner < output.indices.size(); corner += TriangleCornerCount)
            std::swap(output.indices[corner + s_SecondCorner], output.indices[corner + s_ThirdCorner]);
    }

    for (std::size_t vertex = 0; vertex < texcoords.size() / Vector2Components; ++vertex)
        output.texcoords.push_back({texcoords[vertex * Vector2Components], texcoords[vertex * Vector2Components + 1]});

    if (role == ShadowPrimitiveRole::Opaque && m_bFaceRecords)
        output.faces = ReadFaceRanges(primitive, m_FaceColumns, indices.size());

    if (role != ShadowPrimitiveRole::Stopper)
        AddDigestRecord(group, mesh, index, role, pVisit, positions, texcoords, indices);

    casterGroup.primitives.push_back(std::move(output));

    return true;
}

void CShadowCasterReader::AddDigestRecord(std::uint32_t group, int mesh, std::uint32_t index, ShadowPrimitiveRole role, const ShadowNodeVisit* pVisit, const std::vector<float>& positions, const std::vector<float>& texcoords, const std::vector<std::uint32_t>& indices)
{
    CasterDigestRecord record;
    record.group     = group;
    record.meshName  = m_World.meshes[mesh].name;
    record.primitive = index;
    record.order     = static_cast<std::uint32_t>(m_Records.size());

    CDigestRecordWriter writer(record.bytes);
    writer.WriteUInt32(group);

    //A brush model's group has no path: the entities showing the model place it at run time.
    const auto pathLength = pVisit ? pVisit->path.size() : 0;
    writer.WriteUInt32(static_cast<std::uint32_t>(pathLength));

    for (std::size_t i = 0; i < pathLength; ++i)
    {
        const auto& node = m_World.nodes[pVisit->path[i]];

        record.pathNames.push_back(node.name);
        writer.WriteString(node.name);

        for (const auto element : GetLocalMatrix(node))
            writer.WriteFloat64(element);
    }

    writer.WriteString(record.meshName);
    writer.WriteUInt32(index);

    if (role == ShadowPrimitiveRole::Masked)
    {
        const auto& material = m_World.materials[m_World.meshes[mesh].primitives[index].material];

        writer.WriteUInt32(s_MaskedDigestKind);
        writer.WriteString(material.name);
        writer.WriteFloat64(material.alphaCutoff);
        writer.WriteUInt32(material.doubleSided ? 1 : 0);
    }
    else
        writer.WriteUInt32(s_OpaqueDigestKind);

    writer.WriteUInt32(static_cast<std::uint32_t>(positions.size() / Vector3Components));

    for (const auto component : positions)
        writer.WriteFloat32(component);

    if (role == ShadowPrimitiveRole::Masked)
    {
        writer.WriteUInt32(static_cast<std::uint32_t>(texcoords.size() / Vector2Components));

        for (const auto component : texcoords)
            writer.WriteFloat32(component);
    }

    writer.WriteUInt32(static_cast<std::uint32_t>(indices.size()));

    for (const auto vertex : indices)
        writer.WriteUInt32(vertex);

    m_Records.push_back(std::move(record));
}

//Sorts the records by group, path names, mesh name and primitive index, document order breaking ties, and hashes them.
void CShadowCasterReader::FinishDigest()
{
    std::sort(m_Records.begin(), m_Records.end(), [](const CasterDigestRecord& a, const CasterDigestRecord& b) {
        return std::tie(a.group, a.pathNames, a.meshName, a.primitive, a.order) < std::tie(b.group, b.pathNames, b.meshName, b.primitive, b.order);
    });

    CSHA256 hash;

    for (const auto& record : m_Records)
        hash.Update(record.bytes.data(), record.bytes.size());

    m_Casters.casterDigest = hash.FinishHex();
}

bool LoadShadowProxyWorldModel(const std::vector<std::uint8_t>& file, tinygltf::Model& model, std::string& error)
{
    //A conversion's document holds its buffers: it references no file.
    const ExternalFiles noFiles;

    return LoadGLTFDocument(file, {}, noFiles, model, error);
}

bool ReadShadowCasters(const tinygltf::Model& world, ShadowCasterSet& casters, std::string& error)
{
    casters = {};

    CShadowCasterReader reader(world, casters);

    return reader.Read(error);
}
} // namespace GoldSrcAssetConverter
