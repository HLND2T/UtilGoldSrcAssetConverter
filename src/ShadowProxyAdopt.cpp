#include "ShadowProxy.h"

#include "ShadowProxyGLTF.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <string_view>
#include <tuple>

namespace GoldSrcAssetConverter
{
constexpr char s_OpaqueAlphaMode[]     = "OPAQUE";
constexpr char s_PositionAttribute[]   = "POSITION";
constexpr char s_TexcoordAttribute[]   = "TEXCOORD_0";
constexpr char s_GroupNamePrefix[]     = "ShadowProxy_";
constexpr char s_DuplicateSeparator    = '.';
constexpr int  s_DuplicateSuffixDigits = 3;

//How far an element of BSP_Root's matrix may be from the world model's root transform, times unitScale
//(docs/ShadowProxy.md, "The proxy document").
constexpr double s_RootTransformTolerance = 1e-5;

//The most decimal digits of a brush model number of a group name: those of the largest 32-bit number.
constexpr std::size_t s_MaxModelDigits = std::numeric_limits<std::uint32_t>::digits10 + 1;

constexpr std::uint64_t s_DecimalBase = 10;

//The corners of a triangle; a mirroring transform swaps the last two to turn it back.
constexpr std::size_t s_FirstCorner  = 0;
constexpr std::size_t s_SecondCorner = 1;
constexpr std::size_t s_ThirdCorner  = 2;

//The depth of a group node: a child of BSP_Root, at depth 0.
constexpr std::size_t s_GroupDepth = 1;

//What a child of BSP_Root is: no group, the static set's group, or a brush model's.
enum class ProxyGroup : std::uint32_t
{
    None,
    Static,
    BrushModel
};

//The world model's root transform for unitScale, (x, y, z) -> (x, z, -y) * unitScale, column-major.
static Matrix4d MakeRootMatrix(double unitScale)
{
    const auto Element = [](std::size_t column, std::size_t row) {
        return column * MatrixColumn + row;
    };

    Matrix4d matrix{};
    matrix[Element(AxisX, AxisX)]                       = unitScale;
    matrix[Element(AxisY, AxisZ)]                       = -unitScale;
    matrix[Element(AxisZ, AxisY)]                       = unitScale;
    matrix[Element(MatrixColumn - 1, MatrixColumn - 1)] = 1;

    return matrix;
}

//Whether name ends with the ".001" Blender gives a copy of a node or material whose name is taken.
static bool HasDuplicateSuffix(std::string_view name)
{
    constexpr auto suffixLength = static_cast<std::size_t>(s_DuplicateSuffixDigits) + 1;

    if (name.size() <= suffixLength || name[name.size() - suffixLength] != s_DuplicateSeparator)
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

//Which group a child of BSP_Root named name is, with the brush model of a brush model's group.
static ProxyGroup ParseGroupName(const std::string& name, std::uint32_t& model)
{
    if (name == ShadowProxyStaticGroupName)
        return ProxyGroup::Static;

    return ParseBrushGroupName(name, model) ? ProxyGroup::BrushModel : ProxyGroup::None;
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
    void RecordGroup(const std::string& name, ProxyGroup group, std::uint32_t model);
    void VisitNode(int node, const std::string* pGroup, const Matrix4d& transform, std::size_t depth, CShadowProxyEdgeCounter* pEdges);
    void CheckMesh(int mesh, const std::string& group, const Matrix4d& transform, CShadowProxyEdgeCounter& edges);
    void CheckPrimitive(const tinygltf::Primitive& primitive, const std::string& where, const Matrix4d& transform, CShadowProxyEdgeCounter& edges);
    bool CheckMaterial(const tinygltf::Primitive& primitive, const std::string& where, bool& bMasked);
    bool ReadPositions(const tinygltf::Primitive& primitive, const std::string& where, std::vector<float>& positions);
    bool CheckTexcoords(const tinygltf::Primitive& primitive, const std::string& where, std::size_t vertexCount);
    bool ReadTriangles(const tinygltf::Primitive& primitive, const std::string& where, std::size_t vertexCount, std::vector<std::uint32_t>& indices);
    bool TransformPositions(const std::vector<float>& positions, const Matrix4d& transform, const std::string& where, std::vector<Vector3d>& points);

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
    for (const auto& image : m_Proxy.images)
    {
        if (!image.uri.empty() && !IsDataURI(image.uri))
            AddProblem("the image \"" + image.name + "\" references the file " + image.uri);
    }
}

//BSP_Root is named so, has no mesh, and has the world model's root transform for the manifest's unitScale.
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

//Records a group of the proxy: a group named twice, or a brush model's group whose model is not a runtime brush model
//of the world model, is a problem.
void CShadowProxyChecker::RecordGroup(const std::string& name, ProxyGroup group, std::uint32_t model)
{
    if (!m_Groups.insert(name).second)
        AddProblem("the group " + name + " appears twice");

    if (group == ProxyGroup::BrushModel && !std::binary_search(m_Casters.runtimeModels.begin(), m_Casters.runtimeModels.end(), model))
        AddProblem("the group " + name + " names no runtime brush model of the world model");
}

//Walks the scene below the root: the children of BSP_Root that are groups hold meshes, in their own coordinates, and
//every other node must not. The scene is at most MaxSceneDepth nodes deep, BSP_Root included, as the world model's.
void CShadowProxyChecker::VisitNode(int node, const std::string* pGroup, const Matrix4d& transform, std::size_t depth, CShadowProxyEdgeCounter* pEdges)
{
    const bool bNode = node >= 0 && static_cast<std::size_t>(node) < m_Proxy.nodes.size();

    if (!bNode || m_Visited[node] || depth >= MaxSceneDepth)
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

//Checks every primitive of a mesh of the group, which has at least one.
void CShadowProxyChecker::CheckMesh(int mesh, const std::string& group, const Matrix4d& transform, CShadowProxyEdgeCounter& edges)
{
    if (static_cast<std::size_t>(mesh) >= m_Proxy.meshes.size())
    {
        AddProblem("a node of " + group + " names a mesh the document does not have");
        return;
    }

    const auto& gltfMesh = m_Proxy.meshes[mesh];

    if (gltfMesh.primitives.empty())
        AddProblem("the mesh \"" + gltfMesh.name + "\" in " + group + " has no primitive");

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

    if (material.alphaMode != MaskAlphaMode)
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

//The primitive's positions: a float VEC3 POSITION accessor of at least one element, all finite and within the
//accessor's min and max, which a renderer takes as the primitive's bounds. False with a problem otherwise.
bool CShadowProxyChecker::ReadPositions(const tinygltf::Primitive& primitive, const std::string& where, std::vector<float>& positions)
{
    const auto positionsAt = primitive.attributes.find(s_PositionAttribute);
    const bool bPositions  = positionsAt != primitive.attributes.end() && ReadFloatAccessor(m_Proxy, positionsAt->second, TINYGLTF_TYPE_VEC3, Vector3Components, positions);

    if (!bPositions || positions.empty())
    {
        AddProblem(where + " has no float VEC3 POSITION accessor with elements that can be read");
        return false;
    }

    if (!std::all_of(positions.begin(), positions.end(), [](float value) { return std::isfinite(value); }))
    {
        AddProblem(where + " has a position that is not finite");
        return false;
    }

    const auto& accessor = m_Proxy.accessors[positionsAt->second];

    if (accessor.minValues.size() != Vector3Components || accessor.maxValues.size() != Vector3Components)
    {
        AddProblem(where + " has a POSITION accessor without min and max");
        return false;
    }

    //min and max hold float values written as decimals: a value rounding to the float next to one stays within.
    constexpr auto s_Lowest  = -std::numeric_limits<float>::infinity();
    constexpr auto s_Highest = std::numeric_limits<float>::infinity();

    for (std::size_t axis = 0; axis < Vector3Components; ++axis)
    {
        const auto low  = std::nextafter(static_cast<float>(accessor.minValues[axis]), s_Lowest);
        const auto high = std::nextafter(static_cast<float>(accessor.maxValues[axis]), s_Highest);

        for (std::size_t i = axis; i < positions.size(); i += Vector3Components)
        {
            if (!(positions[i] >= low && positions[i] <= high))
            {
                AddProblem(where + " has positions outside the min and max of its POSITION accessor: update them");
                return false;
            }
        }
    }

    return true;
}

//A masked primitive's TEXCOORD_0: float VEC2, finite, one for each position. False with a problem otherwise.
bool CShadowProxyChecker::CheckTexcoords(const tinygltf::Primitive& primitive, const std::string& where, std::size_t vertexCount)
{
    const auto         texcoordsAt = primitive.attributes.find(s_TexcoordAttribute);
    std::vector<float> texcoords;
    const bool         bTexcoords = texcoordsAt != primitive.attributes.end() && ReadFloatAccessor(m_Proxy, texcoordsAt->second, TINYGLTF_TYPE_VEC2, Vector2Components, texcoords);

    if (!bTexcoords || texcoords.size() != vertexCount * Vector2Components)
    {
        AddProblem(where + " is masked but has no float VEC2 TEXCOORD_0 accessor with one element for each position");
        return false;
    }

    if (!std::all_of(texcoords.begin(), texcoords.end(), [](float value) { return std::isfinite(value); }))
    {
        AddProblem(where + " has a texture coordinate that is not finite");
        return false;
    }

    return true;
}

//The primitive's indices: at least one whole triangle, every index one of its vertexCount positions. False with a
//problem otherwise.
bool CShadowProxyChecker::ReadTriangles(const tinygltf::Primitive& primitive, const std::string& where, std::size_t vertexCount, std::vector<std::uint32_t>& indices)
{
    if (primitive.indices < 0 || !ReadIndexAccessor(m_Proxy, primitive.indices, indices))
    {
        AddProblem(where + " has no index accessor that can be read");
        return false;
    }

    const bool bTriangles = !indices.empty() && indices.size() % TriangleCornerCount == 0;
    const bool bIndices   = std::all_of(indices.begin(), indices.end(), [vertexCount](std::uint32_t index) { return index < vertexCount; });

    if (!bTriangles || !bIndices)
    {
        AddProblem(where + " has indices that are not whole triangles of its positions");
        return false;
    }

    return true;
}

//The positions in the group's coordinates, each of which a float can hold. False with a problem otherwise.
bool CShadowProxyChecker::TransformPositions(const std::vector<float>& positions, const Matrix4d& transform, const std::string& where, std::vector<Vector3d>& points)
{
    points.clear();

    for (std::size_t i = 0; i < positions.size(); i += Vector3Components)
    {
        const auto point = TransformPoint(transform, positions[i + AxisX], positions[i + AxisY], positions[i + AxisZ]);

        if (!IsFloatCoordinate(point.x) || !IsFloatCoordinate(point.y) || !IsFloatCoordinate(point.z))
        {
            AddProblem(where + " has a position that its node's transform takes beyond what a float holds");
            return false;
        }

        points.push_back(point);
    }

    return true;
}

//Adds the triangles of indices, between points, to the edges of their group, turned back when the transform mirrors.
static void AddTriangleEdges(const std::vector<std::uint32_t>& indices, const std::vector<Vector3d>& points, bool bMirroring, CShadowProxyEdgeCounter& edges)
{
    for (std::size_t i = 0; i < indices.size(); i += TriangleCornerCount)
    {
        const auto& first  = points[indices[i + s_FirstCorner]];
        const auto& second = points[indices[i + s_SecondCorner]];
        const auto& third  = points[indices[i + s_ThirdCorner]];

        if (bMirroring)
            edges.AddTriangle(first, third, second);
        else
            edges.AddTriangle(first, second, third);
    }
}

//Checks a primitive as "The proxy document" asks, and counts the edges of an opaque one.
void CShadowProxyChecker::CheckPrimitive(const tinygltf::Primitive& primitive, const std::string& where, const Matrix4d& transform, CShadowProxyEdgeCounter& edges)
{
    if (primitive.mode != TINYGLTF_MODE_TRIANGLES)
    {
        AddProblem(where + " is not TRIANGLES");
        return;
    }

    bool                       bMasked{};
    std::vector<float>         positions;
    std::vector<std::uint32_t> indices;
    std::vector<Vector3d>      points;

    if (!CheckMaterial(primitive, where, bMasked) || !ReadPositions(primitive, where, positions))
        return;

    const auto vertexCount = positions.size() / Vector3Components;

    if (bMasked && !CheckTexcoords(primitive, where, vertexCount))
        return;

    if (!ReadTriangles(primitive, where, vertexCount, indices) || !TransformPositions(positions, transform, where, points))
        return;

    if (!bMasked)
        AddTriangleEdges(indices, points, IsMirroring(transform), edges);
}

//Checks the whole document: its references, its single root, the root's children, the groups among them with their
//open edges, and the static group, which a proxy must have.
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
        const bool    bChild = child >= 0 && static_cast<std::size_t>(child) < m_Proxy.nodes.size();
        const auto    name   = bChild ? m_Proxy.nodes[child].name : std::string();
        std::uint32_t model{};
        const auto    group = ParseGroupName(name, model);

        if (group == ProxyGroup::None)
        {
            if (name.compare(0, sizeof(s_GroupNamePrefix) - 1, s_GroupNamePrefix) == 0)
                AddProblem(DescribeName(name) + " is not a group name");

            VisitNode(child, nullptr, IdentityMatrix4d, s_GroupDepth, nullptr);
            continue;
        }

        RecordGroup(name, group, model);

        CShadowProxyEdgeCounter edges;
        VisitNode(child, &name, IdentityMatrix4d, s_GroupDepth, &edges);

        ShadowProxyOpenEdges open;
        open.group = name;
        open.count = edges.CountOpenEdges(open.first);

        if (open.count)
            m_Check.openEdges.push_back(std::move(open));
    }

    if (!m_Groups.count(ShadowProxyStaticGroupName))
        AddProblem(std::string("the proxy has no ") + ShadowProxyStaticGroupName + " group under " + ShadowProxyRootNodeName + ": the static set would cast no shadow");
}

void CheckShadowProxyDocument(const tinygltf::Model& proxy, const tinygltf::Model& world, const ShadowCasterSet& casters, double unitScale, ShadowProxyCheck& check)
{
    check = {};

    CShadowProxyChecker checker(proxy, world, casters, unitScale, check);
    checker.Check();
}
} // namespace GoldSrcAssetConverter
