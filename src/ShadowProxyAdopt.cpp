#include "ShadowProxy.h"

#include "ShadowProxyGLTF.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <set>
#include <string_view>
#include <tuple>

namespace GoldSrcAssetConverter
{
constexpr char s_OpaqueAlphaMode[]     = "OPAQUE";
constexpr char s_MaskAlphaMode[]       = "MASK";
constexpr char s_PositionAttribute[]   = "POSITION";
constexpr char s_TexcoordAttribute[]   = "TEXCOORD_0";
constexpr char s_DataURIPrefix[]       = "data:";
constexpr char s_GroupNamePrefix[]     = "ShadowProxy_";
constexpr char s_DuplicateSeparator    = '.';
constexpr int  s_DuplicateSuffixDigits = 3;

//How far an element of BSP_Root's matrix may be from the world model's root transform, times unitScale
//(docs/ShadowProxy.md, "The proxy document").
constexpr double s_RootTransformTolerance = 1e-5;

//The most decimal digits of a brush model number of a group name: those of the largest 32-bit number.
constexpr std::size_t s_MaxModelDigits = std::numeric_limits<std::uint32_t>::digits10 + 1;

constexpr std::uint64_t s_DecimalBase = 10;

constexpr std::size_t s_Vector3Components = 3;
constexpr std::size_t s_Vector2Components = 2;
constexpr std::size_t s_TriangleCorners   = 3;
constexpr std::size_t s_MatrixColumn      = 4;

//The components of a position.
constexpr std::size_t s_AxisX = 0;
constexpr std::size_t s_AxisY = 1;
constexpr std::size_t s_AxisZ = 2;

//The corners of a triangle; a mirroring transform swaps the last two to turn it back.
constexpr std::size_t s_FirstCorner  = 0;
constexpr std::size_t s_SecondCorner = 1;
constexpr std::size_t s_ThirdCorner  = 2;

//The world model's root transform for unitScale, (x, y, z) -> (x, z, -y) * unitScale, column-major.
static Matrix4d MakeRootMatrix(double unitScale)
{
    constexpr std::size_t s_ColumnX = 0;
    constexpr std::size_t s_ColumnY = s_MatrixColumn;
    constexpr std::size_t s_ColumnZ = 2 * s_MatrixColumn;
    constexpr std::size_t s_RowX    = 0;
    constexpr std::size_t s_RowY    = 1;
    constexpr std::size_t s_RowZ    = 2;
    constexpr std::size_t s_Last    = MatrixElements - 1;

    Matrix4d matrix{};
    matrix[s_ColumnX + s_RowX] = unitScale;
    matrix[s_ColumnY + s_RowZ] = -unitScale;
    matrix[s_ColumnZ + s_RowY] = unitScale;
    matrix[s_Last]             = 1;

    return matrix;
}

//Whether name ends with the ".001" Blender gives a copy of a node or material whose name is taken.
static bool HasDuplicateSuffix(std::string_view name)
{
    constexpr auto s_SuffixLength = static_cast<std::size_t>(s_DuplicateSuffixDigits) + 1;

    if (name.size() <= s_SuffixLength || name[name.size() - s_SuffixLength] != s_DuplicateSeparator)
        return false;

    const auto digits = name.substr(name.size() - s_DuplicateSuffixDigits);

    return std::all_of(digits.begin(), digits.end(), [](char c) { return std::isdigit(static_cast<unsigned char>(c)) != 0; });
}

//A hint for a name that should be another: Blender's ".001" when it has one.
static std::string DescribeName(const std::string& name)
{
    return "\"" + name + "\"" + (HasDuplicateSuffix(name) ? " (remove Blender's duplicate suffix)" : "");
}

//The brush model of a group name ShadowProxy_Model_<N>: N decimal without leading zeros, at least 1, within 32 bits.
static bool ParseBrushGroupName(const std::string& name, std::uint32_t& model)
{
    const std::string_view prefix(ShadowProxyBrushGroupPrefix);

    if (name.size() <= prefix.size() || name.compare(0, prefix.size(), prefix) != 0)
        return false;

    const auto digits  = std::string_view(name).substr(prefix.size());
    const bool bDigits = std::all_of(digits.begin(), digits.end(), [](char c) { return std::isdigit(static_cast<unsigned char>(c)) != 0; });

    if (!bDigits || digits.size() > s_MaxModelDigits || digits.front() == '0')
        return false;

    std::uint64_t value{};

    for (const auto digit : digits)
        value = value * s_DecimalBase + static_cast<std::uint64_t>(digit - '0');

    if (value > std::numeric_limits<std::uint32_t>::max())
        return false;

    model = static_cast<std::uint32_t>(value);

    return true;
}

std::uint32_t CShadowProxyEdgeCounter::GetVertex(const Vector3d& position)
{
    const auto key    = std::make_tuple(position.x, position.y, position.z);
    const auto vertex = m_Vertices.emplace(key, static_cast<std::uint32_t>(m_Positions.size()));

    if (vertex.second)
        m_Positions.push_back(position);

    return vertex.first->second;
}

void CShadowProxyEdgeCounter::AddTriangle(const Vector3d& a, const Vector3d& b, const Vector3d& c)
{
    const auto first  = GetVertex(a);
    const auto second = GetVertex(b);
    const auto third  = GetVertex(c);

    if (first == second || second == third || third == first)
        return;

    m_Edges.insert({first, second});
    m_Edges.insert({second, third});
    m_Edges.insert({third, first});
}

std::size_t CShadowProxyEdgeCounter::CountOpenEdges(Vector3d& first) const
{
    std::size_t count{};

    for (const auto& edge : m_Edges)
    {
        if (m_Edges.count({edge.second, edge.first}))
            continue;

        if (!count)
            first = m_Positions[edge.first];

        ++count;
    }

    return count;
}

/*
====================
CShadowProxyChecker

Checks a proxy edited by hand against "The proxy document" of docs/ShadowProxy.md, for the world model it replaces
the casters of: what it references, its root and its transform, its groups and where its meshes are, and every
primitive. Each problem is a sentence of the check; the open edges of each group's opaque casters are counted too.
====================
*/
class CShadowProxyChecker
{
public:
    CShadowProxyChecker(const tinygltf::Model& proxy, const tinygltf::Model& world, const ShadowCasterSet& casters, double unitScale, ShadowProxyCheck& check) :
        m_Proxy(proxy), m_World(world), m_Casters(casters), m_UnitScale(unitScale), m_Check(check)
    {
    }

    void Check();

private:
    void CheckReferences();
    void CheckRoot(int root);
    bool CheckGroupName(const std::string& name);
    void VisitNode(int node, const std::string* pGroup, const Matrix4d& transform, std::size_t depth, CShadowProxyEdgeCounter* pEdges);
    void CheckMesh(int mesh, const std::string& group, const Matrix4d& transform, CShadowProxyEdgeCounter& edges);
    void CheckPrimitive(const tinygltf::Primitive& primitive, const std::string& where, const Matrix4d& transform, CShadowProxyEdgeCounter& edges);
    bool CheckMaterial(const tinygltf::Primitive& primitive, const std::string& where, bool& bMasked);

    void AddProblem(const std::string& problem)
    {
        m_Check.problems.push_back(problem);
    }

    const tinygltf::Model& m_Proxy;
    const tinygltf::Model& m_World;
    const ShadowCasterSet& m_Casters;
    double                 m_UnitScale{};
    ShadowProxyCheck&      m_Check;
    std::vector<bool>      m_Visited;
    std::set<std::string>  m_Groups;
};

//The proxy is a GLB that references no other file: its buffers are its binary chunk or data URIs, and so are its
//images, which renderers ignore.
void CShadowProxyChecker::CheckReferences()
{
    const auto IsExternal = [](const std::string& uri) {
        return !uri.empty() && uri.compare(0, sizeof(s_DataURIPrefix) - 1, s_DataURIPrefix) != 0;
    };

    for (const auto& image : m_Proxy.images)
    {
        if (IsExternal(image.uri))
            AddProblem("the image \"" + image.name + "\" references the file " + image.uri);
    }
}

void CShadowProxyChecker::CheckRoot(int root)
{
    const auto& node = m_Proxy.nodes[root];

    if (node.name != ShadowProxyRootNodeName)
        AddProblem("the root node is " + DescribeName(node.name) + ", not " + ShadowProxyRootNodeName);

    if (node.mesh >= 0)
        AddProblem(std::string(ShadowProxyRootNodeName) + " has a mesh: meshes go under the groups");

    const auto actual    = GetLocalMatrix(node);
    const auto expected  = MakeRootMatrix(m_UnitScale);
    const auto tolerance = s_RootTransformTolerance * m_UnitScale;

    for (std::size_t i = 0; i < MatrixElements; ++i)
    {
        if (!(std::abs(actual[i] - expected[i]) <= tolerance))
        {
            AddProblem(std::string(ShadowProxyRootNodeName) + " does not have the world model's root transform for unitScale " + std::to_string(m_UnitScale) + ": do not apply it in the editor");
            return;
        }
    }
}

//Whether name is a group name of the proxy, whose model, for a brush model's group, is a runtime brush model of the
//world model; a name like one that is not, or a group named twice, is a problem.
bool CShadowProxyChecker::CheckGroupName(const std::string& name)
{
    std::uint32_t model{};
    const bool    bStatic = name == ShadowProxyStaticGroupName;
    const bool    bBrush  = !bStatic && ParseBrushGroupName(name, model);

    if (!bStatic && !bBrush)
    {
        if (name.compare(0, sizeof(s_GroupNamePrefix) - 1, s_GroupNamePrefix) == 0)
            AddProblem(DescribeName(name) + " is not a group name");

        return false;
    }

    if (!m_Groups.insert(name).second)
        AddProblem("the group " + name + " appears twice");

    const bool bRuntime = !bBrush || std::binary_search(m_Casters.runtimeModels.begin(), m_Casters.runtimeModels.end(), model);

    if (!bRuntime)
        AddProblem("the group " + name + " names no runtime brush model of the world model");

    return true;
}

//Walks the scene below the root: the children of BSP_Root that are groups hold meshes, in their own coordinates, and
//every other node must not.
void CShadowProxyChecker::VisitNode(int node, const std::string* pGroup, const Matrix4d& transform, std::size_t depth, CShadowProxyEdgeCounter* pEdges)
{
    const bool bNode = node >= 0 && static_cast<std::size_t>(node) < m_Proxy.nodes.size();

    if (!bNode || m_Visited[node] || depth > MaxSceneDepth)
    {
        AddProblem("the scene is not a tree of at most " + std::to_string(MaxSceneDepth) + " levels");
        return;
    }

    m_Visited[node] = true;

    const auto& gltfNode      = m_Proxy.nodes[node];
    const auto  nodeTransform = MultiplyMatrices(transform, GetLocalMatrix(gltfNode));

    if (gltfNode.mesh >= 0)
    {
        if (pGroup && pEdges)
            CheckMesh(gltfNode.mesh, *pGroup, nodeTransform, *pEdges);
        else
            AddProblem("the node " + DescribeName(gltfNode.name) + " outside the groups has a mesh");
    }

    for (const auto child : gltfNode.children)
        VisitNode(child, pGroup, nodeTransform, depth + 1, pEdges);
}

void CShadowProxyChecker::CheckMesh(int mesh, const std::string& group, const Matrix4d& transform, CShadowProxyEdgeCounter& edges)
{
    if (static_cast<std::size_t>(mesh) >= m_Proxy.meshes.size())
    {
        AddProblem("a node of " + group + " names a mesh the document does not have");
        return;
    }

    const auto& gltfMesh = m_Proxy.meshes[mesh];

    for (std::size_t i = 0; i < gltfMesh.primitives.size(); ++i)
        CheckPrimitive(gltfMesh.primitives[i], "primitive " + std::to_string(i) + " of the mesh \"" + gltfMesh.name + "\" in " + group, transform, edges);
}

//A primitive's material: none or OPAQUE for an opaque caster; MASK, with the name of exactly one world material, for a
//masked one. False with a problem for any other.
bool CShadowProxyChecker::CheckMaterial(const tinygltf::Primitive& primitive, const std::string& where, bool& bMasked)
{
    bMasked = false;

    if (primitive.material < 0)
        return true;

    if (static_cast<std::size_t>(primitive.material) >= m_Proxy.materials.size())
    {
        AddProblem(where + " names a material the document does not have");
        return false;
    }

    const auto& material = m_Proxy.materials[primitive.material];

    if (material.alphaMode == s_OpaqueAlphaMode)
        return true;

    if (material.alphaMode != s_MaskAlphaMode)
    {
        AddProblem(where + " has the material " + DescribeName(material.name) + " of alphaMode " + material.alphaMode + ": casters are OPAQUE or MASK");
        return false;
    }

    const auto worldMaterials = std::count_if(m_World.materials.begin(), m_World.materials.end(), [&material](const tinygltf::Material& worldMaterial) {
        return worldMaterial.name == material.name;
    });

    if (worldMaterials != 1)
    {
        AddProblem(where + " has the masked material " + DescribeName(material.name) + ", which names " + (worldMaterials ? "more than one material" : "no material") + " of the world model");
        return false;
    }

    bMasked = true;

    return true;
}

void CShadowProxyChecker::CheckPrimitive(const tinygltf::Primitive& primitive, const std::string& where, const Matrix4d& transform, CShadowProxyEdgeCounter& edges)
{
    if (primitive.mode != TINYGLTF_MODE_TRIANGLES)
    {
        AddProblem(where + " is not TRIANGLES");
        return;
    }

    bool bMasked{};

    if (!CheckMaterial(primitive, where, bMasked))
        return;

    const auto         positionsAt = primitive.attributes.find(s_PositionAttribute);
    std::vector<float> positions;
    const bool         bPositions = positionsAt != primitive.attributes.end() && ReadFloatAccessor(m_Proxy, positionsAt->second, TINYGLTF_TYPE_VEC3, s_Vector3Components, positions);

    if (!bPositions)
    {
        AddProblem(where + " has no float VEC3 POSITION accessor that can be read");
        return;
    }

    const auto& accessor = m_Proxy.accessors[positionsAt->second];

    if (accessor.minValues.size() != s_Vector3Components || accessor.maxValues.size() != s_Vector3Components)
        AddProblem(where + " has a POSITION accessor without min and max");

    if (!std::all_of(positions.begin(), positions.end(), [](float value) { return std::isfinite(value); }))
        AddProblem(where + " has a position that is not finite");

    if (bMasked)
    {
        const auto         texcoordsAt = primitive.attributes.find(s_TexcoordAttribute);
        std::vector<float> texcoords;
        const bool         bTexcoords = texcoordsAt != primitive.attributes.end() && ReadFloatAccessor(m_Proxy, texcoordsAt->second, TINYGLTF_TYPE_VEC2, s_Vector2Components, texcoords);

        if (!bTexcoords)
            AddProblem(where + " is masked but has no float VEC2 TEXCOORD_0 accessor that can be read");
    }

    std::vector<std::uint32_t> indices;
    const auto                 vertexCount = positions.size() / s_Vector3Components;

    if (primitive.indices < 0 || !ReadIndexAccessor(m_Proxy, primitive.indices, indices))
    {
        AddProblem(where + " has no index accessor that can be read");
        return;
    }

    const bool bIndices = indices.size() % s_TriangleCorners == 0 && std::all_of(indices.begin(), indices.end(), [vertexCount](std::uint32_t index) { return index < vertexCount; });

    if (!bIndices)
    {
        AddProblem(where + " has indices that are not whole triangles of its positions");
        return;
    }

    if (bMasked)
        return;

    const bool bMirroring = IsMirroring(transform);

    for (std::size_t i = 0; i < indices.size(); i += s_TriangleCorners)
    {
        Vector3d corners[s_TriangleCorners];

        for (std::size_t corner = 0; corner < s_TriangleCorners; ++corner)
        {
            const auto* pPosition = &positions[indices[i + corner] * s_Vector3Components];
            corners[corner]       = TransformPoint(transform, pPosition[s_AxisX], pPosition[s_AxisY], pPosition[s_AxisZ]);
        }

        if (bMirroring)
            std::swap(corners[s_SecondCorner], corners[s_ThirdCorner]);

        edges.AddTriangle(corners[s_FirstCorner], corners[s_SecondCorner], corners[s_ThirdCorner]);
    }
}

void CShadowProxyChecker::Check()
{
    CheckReferences();

    const auto scene       = m_Proxy.defaultScene >= 0 ? static_cast<std::size_t>(m_Proxy.defaultScene) : 0;
    const bool bSingleRoot = scene < m_Proxy.scenes.size() && m_Proxy.scenes[scene].nodes.size() == 1;
    const auto root        = bSingleRoot ? m_Proxy.scenes[scene].nodes.front() : -1;

    if (root < 0 || static_cast<std::size_t>(root) >= m_Proxy.nodes.size())
    {
        AddProblem(std::string("the default scene does not have the single root node ") + ShadowProxyRootNodeName);
        return;
    }

    CheckRoot(root);

    m_Visited.assign(m_Proxy.nodes.size(), false);
    m_Visited[root] = true;

    for (const auto child : m_Proxy.nodes[root].children)
    {
        const bool bChild = child >= 0 && static_cast<std::size_t>(child) < m_Proxy.nodes.size();
        const auto name   = bChild ? m_Proxy.nodes[child].name : std::string();

        if (bChild && CheckGroupName(name))
        {
            CShadowProxyEdgeCounter edges;
            VisitNode(child, &name, IdentityMatrix4d, 1, &edges);

            ShadowProxyOpenEdges open;
            open.group = name;
            open.count = edges.CountOpenEdges(open.first);

            if (open.count)
                m_Check.openEdges.push_back(std::move(open));
        }
        else
        {
            VisitNode(child, nullptr, IdentityMatrix4d, 1, nullptr);
        }
    }
}

void CheckShadowProxyDocument(const tinygltf::Model& proxy, const tinygltf::Model& world, const ShadowCasterSet& casters, double unitScale, ShadowProxyCheck& check)
{
    check = {};

    CShadowProxyChecker checker(proxy, world, casters, unitScale, check);
    checker.Check();
}
} // namespace GoldSrcAssetConverter
