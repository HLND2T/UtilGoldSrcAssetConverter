#include "ShadowProxy.h"
#include "ShadowProxyHull.h"

#include "BSPConverterInternal.h"
#include "ConversionCommon.h"
#include "GLTFDocumentBuilder.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <tuple>

namespace GoldSrcAssetConverter
{
//Names of the proxy document (docs/ShadowProxy.md, "The proxy document").
constexpr char s_ChunkSeparator  = '_';
constexpr char s_GeneratorTool[] = "shadowproxy";
constexpr char s_NameSeparator   = ' ';

//The rays that measure the solid behind a face start on it and pass what they meet closer than this, in GoldSrc units:
//they would otherwise stop at the face's neighbours, which touch it.
constexpr double s_RayStartDistance = 1.0 / 64;

//A face with less solid than this behind it, in GoldSrc units, is not thickened: a solid this thin keeps no light out
//that the face itself does not.
constexpr double s_MinThickness = 1.0 / 8;

//Neighbouring faces whose unit normals differ by less than this lie in one plane; their solids join when their
//thicknesses differ by less than s_ThicknessTolerance GoldSrc units, and have no wall between them.
constexpr double s_CoplanarTolerance  = 1e-6;
constexpr double s_ThicknessTolerance = 1.0 / 64;

//Entries of each list of the report, at most; its statistics count them all.
constexpr std::size_t s_MaxReportEntries = 1000;

//Where the hull check samples a solid below each triangle's center, as fractions of its thickness: its middle, and
//close to its back, where a solid that passes through a thin wall comes out on the other side. Neither lies on the
//face, whose plane the hull's tree may put on either side.
constexpr double s_HullSampleDepths[] = {0.5, 0.875};


//The cells of the static set's chunks are kept to 32 bits, which no real map reaches with a chunk of a unit.
constexpr double s_MinChunkCell = std::numeric_limits<std::int32_t>::min();
constexpr double s_MaxChunkCell = std::numeric_limits<std::int32_t>::max();

//The proxy's root node and the static set's group node, the first two nodes of the document.
constexpr int s_RootNode        = 0;
constexpr int s_StaticGroupNode = 1;

//Indentation of the report's JSON.
constexpr int s_ReportIndent = 2;

constexpr std::size_t   s_TriangleCorners = 3;
constexpr std::uint32_t s_NoPolygon       = std::numeric_limits<std::uint32_t>::max();
constexpr int           s_EdgeBits        = 32;

//A position by the bits of its coordinates, +0 for either zero, so that equal positions are one vertex.
using VertexKey = std::array<std::uint64_t, s_TriangleCorners>;

//Corners of a triangle by vertex.
using TriangleVertices = std::array<std::uint32_t, s_TriangleCorners>;

//The chunk of the static set a polygon belongs to, by its cell on a grid of chunkSize.
using ChunkCell = std::array<std::int64_t, s_TriangleCorners>;

//What the generator did with a polygon of an opaque caster.
enum class PolygonResult : std::uint32_t
{
    //Thickened into a closed solid.
    Thickened,
    //Kept as it is: it shares an edge with a masked caster, whose holes a solid would fill.
    MaskAdjacent,
    //Kept as it is: less than s_MinThickness of solid behind it.
    Thin
};

//A planar polygon of an opaque caster: the triangles of a BSP face, or a triangle of a primitive without face records.
struct CasterPolygon
{
    std::uint32_t                 primitive{};
    std::int64_t                  face{-1};
    std::vector<TriangleVertices> triangles;
    Vector3d                      normal;
    Vector3d                      centroid;
    PolygonResult                 result{PolygonResult::Thickened};
    double                        measured{};
    double                        thickness{};
    bool                          bFlipped{};
    std::uint32_t                 patch{};
};

struct MaskedTriangle
{
    TriangleVertices                                      corners{};
    std::array<GoldSrcRender::Vector2, s_TriangleCorners> texcoords{};
    int                                                   material{-1};
};

//The triangles of a mesh of the proxy, three corners each: the opaque solids, and the masked casters by world material.
struct ProxyMeshTriangles
{
    std::vector<Vector3d> opaque;

    struct Masked
    {
        std::vector<Vector3d>               positions;
        std::vector<GoldSrcRender::Vector2> texcoords;
    };

    std::map<int, Masked> masked;
};

//The vertices of a group's casters, each position once.
class CGroupVertices
{
public:
    std::uint32_t Add(const Vector3d& position)
    {
        const auto key = MakeKey(position);
        const auto it  = m_Indices.find(key);

        if (it != m_Indices.end())
            return it->second;

        const auto index = static_cast<std::uint32_t>(m_Positions.size());
        m_Indices.emplace(key, index);
        m_Positions.push_back(position);

        return index;
    }

    const Vector3d& Get(std::uint32_t index) const
    {
        return m_Positions[index];
    }

private:
    static std::uint64_t GetBits(double value)
    {
        const double  zeroed = value == 0 ? 0.0 : value;
        std::uint64_t bits{};
        std::memcpy(&bits, &zeroed, sizeof(bits));

        return bits;
    }

    static VertexKey MakeKey(const Vector3d& position)
    {
        return {GetBits(position.x), GetBits(position.y), GetBits(position.z)};
    }

    std::map<VertexKey, std::uint32_t> m_Indices;
    std::vector<Vector3d>              m_Positions;
};

//The geometry of a group: its casters' vertices, the polygons of its opaque casters, its masked triangles, and every
//triangle the rays may meet with the polygon it belongs to and whether it has a front and a back.
struct GroupGeometry
{
    std::uint32_t                group{};
    CGroupVertices               vertices;
    std::vector<CasterPolygon>   polygons;
    std::vector<MaskedTriangle>  masked;
    std::vector<TriangleCorners> rayTriangles;
    std::vector<std::uint32_t>   rayPolygons;
    std::vector<bool>            rayOriented;
};

//What the report lists and counts.
struct ShadowProxyReport
{
    nlohmann::json flippedNormals    = nlohmann::json::array();
    nlohmann::json maskAdjacentFaces = nlohmann::json::array();
    nlohmann::json thinFaces         = nlohmann::json::array();

    std::uint64_t opaquePrimitives{};
    std::uint64_t maskedPrimitives{};
    std::uint64_t polygons{};
    std::uint64_t thickenedPolygons{};
    std::uint64_t maskAdjacentPolygons{};
    std::uint64_t thinPolygons{};
    std::uint64_t flippedPolygons{};
    std::uint64_t opaqueTriangles{};
    std::uint64_t maskedTriangles{};
    std::uint64_t staticChunks{};
    std::uint64_t brushModelGroups{};

    //The hull check: the thickened polygons sampled, those it could not sample (no model or no tree for it), and those
    //with a sample outside solid space, listed.
    std::uint64_t  hullCheckedPolygons{};
    std::uint64_t  hullUncheckedPolygons{};
    std::uint64_t  hullNonSolidPolygons{};
    nlohmann::json nonSolidFaces = nlohmann::json::array();
};

static Vector3d Normalize(const Vector3d& vector)
{
    const auto length = Length(vector);

    return length > 0 ? vector * (1 / length) : Vector3d{};
}

static Vector3d GetTriangleNormal(const Vector3d& a, const Vector3d& b, const Vector3d& c)
{
    return Cross(b - a, c - a);
}

static bool IsZeroAreaTriangle(const Vector3d& a, const Vector3d& b, const Vector3d& c)
{
    const auto normal = GetTriangleNormal(a, b, c);

    return Dot(normal, normal) <= BSPZeroAreaEpsilon;
}

static Vector3d GetTriangleCenter(const Vector3d& a, const Vector3d& b, const Vector3d& c)
{
    return (a + b + c) * (1.0 / s_TriangleCorners);
}

//The undirected edge between two vertices, the lower index first.
static std::uint64_t MakeEdgeKey(std::uint32_t a, std::uint32_t b)
{
    const auto low  = std::min(a, b);
    const auto high = std::max(a, b);

    return static_cast<std::uint64_t>(low) << s_EdgeBits | high;
}

static nlohmann::json MakeVectorJSON(const Vector3d& vector)
{
    return nlohmann::json::array({vector.x, vector.y, vector.z});
}

//The generator named by the manifest entry and the proxy document.
//Adds an entry to a list of the report, which holds s_MaxReportEntries at most.
static void AddReportEntry(nlohmann::json& list, const nlohmann::json& entry)
{
    if (list.size() < s_MaxReportEntries)
        list.push_back(entry);
}

static std::string MakeGeneratorName()
{
    return std::string(GeneratorName) + s_NameSeparator + s_GeneratorTool + s_NameSeparator + std::to_string(ShadowProxyGeneratorVersion);
}

static nlohmann::json MakeParametersJSON(const ShadowProxyParameters& parameters)
{
    return {{"thickness", parameters.thickness}, {"chunkSize", parameters.chunkSize}};
}

/*
====================
CShadowProxyBuilder

Generates the proxy of a caster set group by group: each opaque caster is cut into planar polygons, which a ray from
each of their triangles measures the solid behind, then thickened into closed solids, neighbouring coplanar polygons of
one thickness sharing a solid without walls between them. The masked casters are copied. The static set is split into
chunks by the cells of the polygons' and triangles' centers.
====================
*/
//What sampling a thickened polygon's solid against the hull found: nothing, as the hull has no tree for its model; solid
//space at every sample; a sample outside it.
enum class HullSampleResult
{
    Unchecked,
    Solid,
    NonSolid
};

//A sample outside solid space: where it is, in the group's coordinates, and the contents the hull gives it.
struct HullSample
{
    Vector3d     position;
    std::int32_t contents{};
};

class CShadowProxyBuilder
{
public:
    CShadowProxyBuilder(const tinygltf::Model& world, const ShadowProxyParameters& parameters, const ShadowProxyHull* pHull, std::string hullProblem) :
        m_World(world), m_Parameters(parameters), m_pHull(pHull), m_HullProblem(std::move(hullProblem))
    {
    }

    bool Build(const ShadowCasterSet& casters, ShadowProxyBuild& build, std::string& error);

private:
    void             ReadGroup(const ShadowCasterGroup& group, GroupGeometry& geometry);
    void             AddPolygonTriangle(const ShadowGroupPrimitive& primitive, std::size_t triangle, std::uint32_t polygon, GroupGeometry& geometry);
    void             MeasurePolygons(GroupGeometry& geometry);
    void             JoinPolygons(GroupGeometry& geometry);
    void             EmitGroup(const GroupGeometry& geometry, std::map<ChunkCell, ProxyMeshTriangles>& chunks) const;
    void             CheckHull(const ShadowCasterGroup& group, const GroupGeometry& geometry);
    HullSampleResult SampleHull(const ShadowGroupPrimitive& primitive, const GroupGeometry& geometry, const CasterPolygon& polygon, HullSample& sample) const;
    void             ReportPolygon(const ShadowCasterGroup& group, const CasterPolygon& polygon);
    nlohmann::json   MakePolygonEntry(const ShadowCasterGroup& group, const CasterPolygon& polygon) const;
    nlohmann::json   MakeHullCheck() const;
    bool             IsValidMaterial(int material) const;
    bool             IsDoubleSided(int material) const;
    bool             IsOrientedBoundary(int material) const;
    bool             AddMaterials(const ShadowCasterSet& casters, tinygltf::Model& proxy, std::string& error);
    int              AddMeshNode(const std::string& name, const ProxyMeshTriangles& triangles, CGLTFDocumentBuilder& document);

    nlohmann::json MakeReport(const ShadowCasterSet& casters) const;

    const tinygltf::Model&       m_World;
    const ShadowProxyParameters& m_Parameters;
    const ShadowProxyHull*       m_pHull{};
    std::string                  m_HullProblem;
    ShadowProxyReport            m_Report;

    //Proxy material by world material of the masked casters.
    std::map<int, int> m_Materials;
};

//Whether the material bounds a volume: it has KHR_materials_volume with a thicknessFactor over 0. At 0, the extension's
//default, the material is thin-walled.
static bool IsVolumeBoundary(const tinygltf::Material& material)
{
    const auto found = material.extensions.find(VolumeExtension);

    if (found == material.extensions.end())
        return false;

    const auto& thickness = found->second.Get("thicknessFactor");

    return thickness.IsNumber() && thickness.GetNumberAsDouble() > 0;
}

bool CShadowProxyBuilder::IsValidMaterial(int material) const
{
    return material >= 0 && static_cast<std::size_t>(material) < m_World.materials.size();
}

bool CShadowProxyBuilder::IsDoubleSided(int material) const
{
    return IsValidMaterial(material) && m_World.materials[material].doubleSided;
}

//Whether a bounding face of the material has space only in front of it: it is not double-sided, and it is no water
//volume's boundary (IsVolumeBoundary), which faces out of its medium with space, the water, behind it too.
bool CShadowProxyBuilder::IsOrientedBoundary(int material) const
{
    const bool bVolume = IsValidMaterial(material) && IsVolumeBoundary(m_World.materials[material]);

    return !IsDoubleSided(material) && !bVolume;
}

void CShadowProxyBuilder::AddPolygonTriangle(const ShadowGroupPrimitive& primitive, std::size_t triangle, std::uint32_t polygon, GroupGeometry& geometry)
{
    const auto& a = primitive.positions[primitive.indices[triangle * s_TriangleCorners]];
    const auto& b = primitive.positions[primitive.indices[triangle * s_TriangleCorners + 1]];
    const auto& c = primitive.positions[primitive.indices[triangle * s_TriangleCorners + 2]];

    if (IsZeroAreaTriangle(a, b, c))
        return;

    geometry.polygons[polygon].triangles.push_back({geometry.vertices.Add(a), geometry.vertices.Add(b), geometry.vertices.Add(c)});
    geometry.rayTriangles.push_back({a, b, c});
    geometry.rayPolygons.push_back(polygon);
    geometry.rayOriented.push_back(true);
}

//Cuts the opaque casters into polygons, collects the masked triangles and every triangle the rays may meet.
void CShadowProxyBuilder::ReadGroup(const ShadowCasterGroup& group, GroupGeometry& geometry)
{
    geometry.group = group.group;

    for (std::uint32_t p = 0; p < group.primitives.size(); ++p)
    {
        const auto& primitive     = group.primitives[p];
        const auto  triangleCount = primitive.indices.size() / s_TriangleCorners;

        if (primitive.role == ShadowPrimitiveRole::Opaque)
        {
            ++m_Report.opaquePrimitives;

            //A face record's triangles are one polygon; the triangles no record places are polygons of their own.
            std::vector<bool> placed(triangleCount);

            const auto AddPolygon = [&](std::int64_t face, std::size_t first, std::size_t count) {
                const auto polygon = static_cast<std::uint32_t>(geometry.polygons.size());

                CasterPolygon added;
                added.primitive = p;
                added.face      = face;
                geometry.polygons.push_back(std::move(added));

                for (auto triangle = first; triangle < first + count; ++triangle)
                {
                    placed[triangle] = true;
                    AddPolygonTriangle(primitive, triangle, polygon, geometry);
                }

                if (geometry.polygons.back().triangles.empty())
                    geometry.polygons.pop_back();
            };

            for (const auto& range : primitive.faces)
                AddPolygon(range.face, range.firstIndex / s_TriangleCorners, range.indexCount / s_TriangleCorners);

            for (std::size_t triangle = 0; triangle < triangleCount; ++triangle)
            {
                if (!placed[triangle])
                    AddPolygon(-1, triangle, 1);
            }

            continue;
        }

        if (primitive.role == ShadowPrimitiveRole::Masked)
            ++m_Report.maskedPrimitives;

        const bool bOriented = primitive.role == ShadowPrimitiveRole::Stopper && IsOrientedBoundary(primitive.material);

        for (std::size_t triangle = 0; triangle < triangleCount; ++triangle)
        {
            const auto* pIndices = &primitive.indices[triangle * s_TriangleCorners];
            const auto& a        = primitive.positions[pIndices[0]];
            const auto& b        = primitive.positions[pIndices[1]];
            const auto& c        = primitive.positions[pIndices[2]];

            if (IsZeroAreaTriangle(a, b, c))
                continue;

            geometry.rayTriangles.push_back({a, b, c});
            geometry.rayPolygons.push_back(s_NoPolygon);
            geometry.rayOriented.push_back(bOriented);

            if (primitive.role == ShadowPrimitiveRole::Masked)
            {
                MaskedTriangle masked;
                masked.corners   = {geometry.vertices.Add(a), geometry.vertices.Add(b), geometry.vertices.Add(c)};
                masked.texcoords = {primitive.texcoords[pIndices[0]], primitive.texcoords[pIndices[1]], primitive.texcoords[pIndices[2]]};
                masked.material  = primitive.material;
                geometry.masked.push_back(masked);
            }
        }
    }

    for (auto& polygon : geometry.polygons)
    {
        Vector3d normal;
        Vector3d weightedCenter;
        double   area{};

        for (const auto& triangle : polygon.triangles)
        {
            const auto& a              = geometry.vertices.Get(triangle[0]);
            const auto& b              = geometry.vertices.Get(triangle[1]);
            const auto& c              = geometry.vertices.Get(triangle[2]);
            const auto  triangleNormal = GetTriangleNormal(a, b, c);
            const auto  triangleArea   = Length(triangleNormal);

            normal         = normal + triangleNormal;
            weightedCenter = weightedCenter + GetTriangleCenter(a, b, c) * triangleArea;
            area += triangleArea;
        }

        polygon.normal   = Normalize(normal);
        polygon.centroid = weightedCenter * (1 / area);
    }
}

//Measures the solid behind every polygon and decides whether it is thickened; looks for polygons that face solid.
void CShadowProxyBuilder::MeasurePolygons(GroupGeometry& geometry)
{
    std::set<std::uint64_t> maskedEdges;

    for (const auto& masked : geometry.masked)
    {
        for (std::size_t corner = 0; corner < s_TriangleCorners; ++corner)
            maskedEdges.insert(MakeEdgeKey(masked.corners[corner], masked.corners[(corner + 1) % s_TriangleCorners]));
    }

    const auto& rayPolygons = geometry.rayPolygons;
    const auto& rayOriented = geometry.rayOriented;

    CShadowProxyTriangleTree tree;
    tree.Build(std::move(geometry.rayTriangles));

    for (std::uint32_t i = 0; i < geometry.polygons.size(); ++i)
    {
        auto& polygon = geometry.polygons[i];

        const auto IsOtherPolygon = [&rayPolygons, i](std::uint32_t triangle) {
            return rayPolygons[triangle] != i;
        };
        const auto IsOrientedOtherPolygon = [&rayPolygons, &rayOriented, i](std::uint32_t triangle) {
            return rayPolygons[triangle] != i && rayOriented[triangle];
        };
        const auto IsMaskedEdge = [&maskedEdges](std::uint32_t a, std::uint32_t b) {
            return maskedEdges.count(MakeEdgeKey(a, b)) != 0;
        };

        bool bMaskAdjacent{};

        for (const auto& triangle : polygon.triangles)
        {
            for (std::size_t corner = 0; corner < s_TriangleCorners && !bMaskAdjacent; ++corner)
                bMaskAdjacent = IsMaskedEdge(triangle[corner], triangle[(corner + 1) % s_TriangleCorners]);
        }

        polygon.measured = m_Parameters.thickness;

        for (const auto& triangle : polygon.triangles)
        {
            const auto center = GetTriangleCenter(geometry.vertices.Get(triangle[0]), geometry.vertices.Get(triangle[1]), geometry.vertices.Get(triangle[2]));

            CShadowProxyTriangleTree::Hit hit;
            const bool                    bHit = tree.Intersect(center, polygon.normal * -1, s_RayStartDistance, polygon.measured, IsOtherPolygon, hit);

            if (bHit)
                polygon.measured = hit.distance;
        }

        if (bMaskAdjacent)
            polygon.result = PolygonResult::MaskAdjacent;
        else if (polygon.measured < s_MinThickness)
            polygon.result = PolygonResult::Thin;
        else
            polygon.result = PolygonResult::Thickened;

        polygon.thickness = polygon.result == PolygonResult::Thickened ? polygon.measured : 0;

        //The face in front of a polygon faces it: a back met first means the polygon faces into solid. A polygon covered
        //by a brush in front of it (an entity's, as brush entities are not cut against the world) meets that brush's back
        //too, but has solid behind it, where a flipped polygon has the room it should face: a front met first behind.
        CShadowProxyTriangleTree::Hit front;
        CShadowProxyTriangleTree::Hit behind;

        const auto infinity    = std::numeric_limits<double>::infinity();
        const bool bFacesSolid = tree.Intersect(polygon.centroid, polygon.normal, s_RayStartDistance, infinity, IsOrientedOtherPolygon, front) && front.bBackFace;

        polygon.bFlipped = bFacesSolid && tree.Intersect(polygon.centroid, polygon.normal * -1, s_RayStartDistance, infinity, IsOrientedOtherPolygon, behind) && !behind.bBackFace;
    }
}

//Joins the thickened polygons that share an edge, lie in one plane and have one thickness into patches: a patch is one
//solid, of its first polygon's normal and its thinnest polygon's thickness.
void CShadowProxyBuilder::JoinPolygons(GroupGeometry& geometry)
{
    auto&                      polygons = geometry.polygons;
    std::vector<std::uint32_t> parents(polygons.size());
    std::iota(parents.begin(), parents.end(), 0);

    const auto Find = [&parents](std::uint32_t polygon) {
        auto root = polygon;

        while (parents[root] != root)
            root = parents[root];

        while (parents[polygon] != root)
            polygon = std::exchange(parents[polygon], root);

        return root;
    };

    const auto CanJoin = [&polygons](std::uint32_t a, std::uint32_t b) {
        const bool bCoplanar = Dot(polygons[a].normal, polygons[b].normal) >= 1 - s_CoplanarTolerance;

        return bCoplanar && std::abs(polygons[a].thickness - polygons[b].thickness) <= s_ThicknessTolerance;
    };

    std::map<std::uint64_t, std::vector<std::uint32_t>> edgePolygons;

    for (std::uint32_t i = 0; i < polygons.size(); ++i)
    {
        if (polygons[i].result != PolygonResult::Thickened)
            continue;

        for (const auto& triangle : polygons[i].triangles)
        {
            for (std::size_t corner = 0; corner < s_TriangleCorners; ++corner)
            {
                auto& sharing = edgePolygons[MakeEdgeKey(triangle[corner], triangle[(corner + 1) % s_TriangleCorners])];

                if (sharing.empty() || sharing.back() != i)
                    sharing.push_back(i);
            }
        }
    }

    //Every pair of polygons on an edge may join, as more than two faces in one plane may share it.
    for (const auto& [edge, sharing] : edgePolygons)
    {
        for (std::size_t first = 0; first < sharing.size(); ++first)
        {
            for (auto second = first + 1; second < sharing.size(); ++second)
            {
                if (!CanJoin(sharing[first], sharing[second]))
                    continue;

                const auto rootA = Find(sharing[first]);
                const auto rootB = Find(sharing[second]);

                parents[std::max(rootA, rootB)] = std::min(rootA, rootB);
            }
        }
    }

    for (std::uint32_t i = 0; i < polygons.size(); ++i)
        polygons[i].patch = Find(i);

    for (const auto& polygon : polygons)
    {
        auto& patch     = polygons[polygon.patch];
        patch.thickness = std::min(patch.thickness, polygon.thickness);
    }
}

//The triangles of the group's solids and masked casters, by chunk of the static set; a brush model's group is one chunk.
void CShadowProxyBuilder::EmitGroup(const GroupGeometry& geometry, std::map<ChunkCell, ProxyMeshTriangles>& chunks) const
{
    const bool bStatic = geometry.group == ShadowProxyStaticGroup;
    const auto GetCell = [this, bStatic](const Vector3d& center) {
        ChunkCell cell{};

        if (!bStatic)
            return cell;

        const double components[] = {center.x, center.y, center.z};

        for (std::size_t axis = 0; axis < s_TriangleCorners; ++axis)
            cell[axis] = static_cast<std::int64_t>(std::clamp(std::floor(components[axis] / m_Parameters.chunkSize), s_MinChunkCell, s_MaxChunkCell));

        return cell;
    };

    const auto& polygons = geometry.polygons;

    //How many walls every directed edge of a patch gets: its occurrences beyond those of its reverse, which close it. An
    //edge two faces of the patch share gets none; one on the patch's boundary gets one each time it occurs there.
    using PatchEdge = std::tuple<std::uint32_t, std::uint32_t, std::uint32_t>;

    std::map<PatchEdge, std::uint32_t> edgeCounts;

    for (const auto& polygon : polygons)
    {
        if (polygon.result != PolygonResult::Thickened)
            continue;

        for (const auto& triangle : polygon.triangles)
        {
            for (std::size_t corner = 0; corner < s_TriangleCorners; ++corner)
                ++edgeCounts[{polygon.patch, triangle[corner], triangle[(corner + 1) % s_TriangleCorners]}];
        }
    }

    std::map<PatchEdge, std::uint32_t> walls;

    for (const auto& [edge, count] : edgeCounts)
    {
        const auto& [patch, a, b] = edge;
        const auto reverse        = edgeCounts.find({patch, b, a});
        const auto closed         = reverse == edgeCounts.end() ? 0 : std::min(count, reverse->second);

        if (count > closed)
            walls[edge] = count - closed;
    }

    for (const auto& polygon : polygons)
    {
        auto&       opaque   = chunks[GetCell(polygon.centroid)].opaque;
        const auto& vertices = geometry.vertices;

        for (const auto& triangle : polygon.triangles)
        {
            for (const auto corner : triangle)
                opaque.push_back(vertices.Get(corner));
        }

        if (polygon.result != PolygonResult::Thickened)
            continue;

        const auto& patch  = polygons[polygon.patch];
        const auto  offset = patch.normal * -patch.thickness;

        for (const auto& triangle : polygon.triangles)
        {
            //The back faces away from the front: the same corners in reverse order.
            opaque.push_back(vertices.Get(triangle[0]) + offset);
            opaque.push_back(vertices.Get(triangle[2]) + offset);
            opaque.push_back(vertices.Get(triangle[1]) + offset);

            for (std::size_t corner = 0; corner < s_TriangleCorners; ++corner)
            {
                const auto a = triangle[corner];
                const auto b = triangle[(corner + 1) % s_TriangleCorners];

                const auto wall = walls.find({polygon.patch, a, b});

                if (wall == walls.end() || !wall->second)
                    continue;

                --wall->second;

                //The wall of the edge a -> b, counterclockwise about the face's normal, faces away from the face.
                const auto& front0 = vertices.Get(a);
                const auto& front1 = vertices.Get(b);
                const auto  back0  = front0 + offset;
                const auto  back1  = front1 + offset;

                opaque.insert(opaque.end(), {front0, back1, front1, front0, back0, back1});
            }
        }
    }

    for (const auto& masked : geometry.masked)
    {
        const auto& a      = geometry.vertices.Get(masked.corners[0]);
        const auto& b      = geometry.vertices.Get(masked.corners[1]);
        const auto& c      = geometry.vertices.Get(masked.corners[2]);
        auto&       output = chunks[GetCell(GetTriangleCenter(a, b, c))].masked[masked.material];

        output.positions.insert(output.positions.end(), {a, b, c});
        output.texcoords.insert(output.texcoords.end(), masked.texcoords.begin(), masked.texcoords.end());
    }
}

//The entry of a polygon in the report's lists: its group, BSP face, world material, centroid and normal.
nlohmann::json CShadowProxyBuilder::MakePolygonEntry(const ShadowCasterGroup& group, const CasterPolygon& polygon) const
{
    const auto material  = group.primitives[polygon.primitive].material;
    const bool bMaterial = material >= 0 && static_cast<std::size_t>(material) < m_World.materials.size();

    nlohmann::json entry;
    entry["group"] = group.group;

    if (polygon.face >= 0)
        entry["face"] = polygon.face;

    if (bMaterial)
        entry["material"] = m_World.materials[material].name;

    entry["position"] = MakeVectorJSON(polygon.centroid);
    entry["normal"]   = MakeVectorJSON(polygon.normal);

    return entry;
}

//Samples a thickened polygon's solid against the hull below the center of each of its triangles, in turn, at each of
//s_HullSampleDepths, in its model's coordinates; sample is the first outside solid space.
HullSampleResult CShadowProxyBuilder::SampleHull(const ShadowGroupPrimitive& primitive, const GroupGeometry& geometry, const CasterPolygon& polygon, HullSample& sample) const
{
    if (!m_pHull || primitive.model < 0)
        return HullSampleResult::Unchecked;

    const auto& patch = geometry.polygons[polygon.patch];
    const auto  model = static_cast<std::uint32_t>(primitive.model);

    for (const auto& triangle : polygon.triangles)
    {
        const auto center = GetTriangleCenter(geometry.vertices.Get(triangle[0]), geometry.vertices.Get(triangle[1]), geometry.vertices.Get(triangle[2]));

        for (const auto depth : s_HullSampleDepths)
        {
            sample.position = center + patch.normal * (-patch.thickness * depth);

            if (!GetPointHullContents(*m_pHull, model, TransformPoint(primitive.groupToModel, sample.position), sample.contents))
                return HullSampleResult::Unchecked;

            if (sample.contents != BSPContentsSolid)
                return HullSampleResult::NonSolid;
        }
    }

    return HullSampleResult::Solid;
}

//Samples the solid of every thickened polygon of the group against the hull, and lists those that reach outside solid
//space: a solid there casts a shadow where no wall is. Without a hull every one is unchecked.
void CShadowProxyBuilder::CheckHull(const ShadowCasterGroup& group, const GroupGeometry& geometry)
{
    for (const auto& polygon : geometry.polygons)
    {
        if (polygon.result != PolygonResult::Thickened)
            continue;

        HullSample sample;
        const auto result = SampleHull(group.primitives[polygon.primitive], geometry, polygon, sample);

        if (result == HullSampleResult::Unchecked)
        {
            ++m_Report.hullUncheckedPolygons;
            continue;
        }

        ++m_Report.hullCheckedPolygons;

        if (result == HullSampleResult::Solid)
            continue;

        auto entry         = MakePolygonEntry(group, polygon);
        entry["thickness"] = geometry.polygons[polygon.patch].thickness;
        entry["sample"]    = MakeVectorJSON(sample.position);
        entry["contents"]  = sample.contents;

        ++m_Report.hullNonSolidPolygons;
        AddReportEntry(m_Report.nonSolidFaces, entry);
    }
}

//Counts the polygon by its decision, and lists it where a person should look at it.
void CShadowProxyBuilder::ReportPolygon(const ShadowCasterGroup& group, const CasterPolygon& polygon)
{
    ++m_Report.polygons;

    const auto entry = MakePolygonEntry(group, polygon);

    if (polygon.bFlipped)
    {
        ++m_Report.flippedPolygons;
        AddReportEntry(m_Report.flippedNormals, entry);
    }

    switch (polygon.result)
    {
        case PolygonResult::Thickened:
            ++m_Report.thickenedPolygons;
            break;
        case PolygonResult::MaskAdjacent:
            ++m_Report.maskAdjacentPolygons;
            AddReportEntry(m_Report.maskAdjacentFaces, entry);
            break;
        case PolygonResult::Thin:
        {
            auto thin         = entry;
            thin["thickness"] = polygon.measured;

            ++m_Report.thinPolygons;
            AddReportEntry(m_Report.thinFaces, thin);
            break;
        }
    }
}

//The proxy's materials: one for each world material of a masked caster, named as it, which must name no other.
bool CShadowProxyBuilder::AddMaterials(const ShadowCasterSet& casters, tinygltf::Model& proxy, std::string& error)
{
    std::map<std::string, std::uint32_t> nameCounts;

    for (const auto& material : m_World.materials)
        ++nameCounts[material.name];

    std::set<int> masked;

    for (const auto& group : casters.groups)
    {
        for (const auto& primitive : group.primitives)
        {
            if (primitive.role == ShadowPrimitiveRole::Masked)
                masked.insert(primitive.material);
        }
    }

    for (const auto material : masked)
    {
        const auto& source = m_World.materials[material];

        if (source.name.empty() || nameCounts[source.name] != 1)
        {
            error = "the masked material \"" + source.name + "\" does not name exactly one material of the world model";
            return false;
        }

        tinygltf::Material copy;
        copy.name        = source.name;
        copy.alphaMode   = MaskAlphaMode;
        copy.alphaCutoff = source.alphaCutoff;
        copy.doubleSided = true;

        m_Materials[material] = static_cast<int>(proxy.materials.size());
        proxy.materials.push_back(std::move(copy));
    }

    return true;
}

//Indexes triangle corners, each distinct position (and texture coordinates, when given) once, in float.
static void IndexCorners(const std::vector<Vector3d>& corners, const std::vector<GoldSrcRender::Vector2>* pTexcoords, std::vector<GoldSrcRender::Vector3>& positions, std::vector<GoldSrcRender::Vector2>& texcoords, std::vector<std::uint32_t>& indices)
{
    constexpr std::size_t s_KeyComponents = 5;

    const auto GetBits = [](float value) {
        const float   zeroed = value == 0 ? 0.0f : value;
        std::uint32_t bits{};
        std::memcpy(&bits, &zeroed, sizeof(bits));

        return bits;
    };

    std::map<std::array<std::uint32_t, s_KeyComponents>, std::uint32_t> vertices;

    for (std::size_t i = 0; i < corners.size(); ++i)
    {
        const auto position = ToVector3(corners[i]);
        const auto texcoord = pTexcoords ? (*pTexcoords)[i] : GoldSrcRender::Vector2{};

        const std::array<std::uint32_t, s_KeyComponents> key{GetBits(position.x), GetBits(position.y), GetBits(position.z), GetBits(texcoord.x), GetBits(texcoord.y)};

        const auto [it, bAdded] = vertices.emplace(key, static_cast<std::uint32_t>(positions.size()));

        if (bAdded)
        {
            positions.push_back(position);

            if (pTexcoords)
                texcoords.push_back(texcoord);
        }

        indices.push_back(it->second);
    }
}

//Adds a node named name with a mesh of the same name holding triangles; -1 without triangles.
int CShadowProxyBuilder::AddMeshNode(const std::string& name, const ProxyMeshTriangles& triangles, CGLTFDocumentBuilder& document)
{
    auto& proxy = document.GetModel();

    tinygltf::Mesh mesh;
    mesh.name = name;

    const auto AddPrimitive = [&](const std::vector<Vector3d>& corners, const std::vector<GoldSrcRender::Vector2>* pTexcoords, int material) {
        std::vector<GoldSrcRender::Vector3> positions;
        std::vector<GoldSrcRender::Vector2> texcoords;
        std::vector<std::uint32_t>          indices;
        IndexCorners(corners, pTexcoords, positions, texcoords, indices);

        tinygltf::Primitive primitive;
        primitive.mode                   = TINYGLTF_MODE_TRIANGLES;
        primitive.material               = material;
        primitive.attributes["POSITION"] = document.AddVec3Accessor(positions, true);

        if (pTexcoords)
            primitive.attributes["TEXCOORD_0"] = document.AddVec2Accessor(texcoords);

        primitive.indices = document.AddAccessor(indices.data(), indices.size(), sizeof(std::uint32_t), TINYGLTF_COMPONENT_TYPE_UNSIGNED_INT, TINYGLTF_TYPE_SCALAR, TINYGLTF_TARGET_ELEMENT_ARRAY_BUFFER);

        mesh.primitives.push_back(std::move(primitive));

        return static_cast<std::uint64_t>(indices.size() / s_TriangleCorners);
    };

    if (!triangles.opaque.empty())
        m_Report.opaqueTriangles += AddPrimitive(triangles.opaque, nullptr, -1);

    for (const auto& [material, masked] : triangles.masked)
        m_Report.maskedTriangles += AddPrimitive(masked.positions, &masked.texcoords, m_Materials.at(material));

    if (mesh.primitives.empty())
        return -1;

    tinygltf::Node node;
    node.name = name;
    node.mesh = static_cast<int>(proxy.meshes.size());

    proxy.meshes.push_back(std::move(mesh));
    proxy.nodes.push_back(std::move(node));

    return static_cast<int>(proxy.nodes.size()) - 1;
}

nlohmann::json CShadowProxyBuilder::MakeReport(const ShadowCasterSet& casters) const
{
    nlohmann::json statistics;
    statistics["opaquePrimitives"]     = m_Report.opaquePrimitives;
    statistics["maskedPrimitives"]     = m_Report.maskedPrimitives;
    statistics["polygons"]             = m_Report.polygons;
    statistics["thickenedPolygons"]    = m_Report.thickenedPolygons;
    statistics["maskAdjacentPolygons"] = m_Report.maskAdjacentPolygons;
    statistics["thinPolygons"]         = m_Report.thinPolygons;
    statistics["flippedPolygons"]      = m_Report.flippedPolygons;
    statistics["opaqueTriangles"]      = m_Report.opaqueTriangles;
    statistics["maskedTriangles"]      = m_Report.maskedTriangles;
    statistics["staticChunks"]         = m_Report.staticChunks;
    statistics["brushModelGroups"]     = m_Report.brushModelGroups;

    nlohmann::json report;
    report["schemaVersion"]     = ShadowProxyReportSchemaVersion;
    report["generator"]         = MakeGeneratorName();
    report["parameters"]        = MakeParametersJSON(m_Parameters);
    report["casterDigest"]      = {{"version", ShadowProxyCasterDigestVersion}, {"sha256", casters.casterDigest}};
    report["statistics"]        = std::move(statistics);
    report["flippedNormals"]    = m_Report.flippedNormals;
    report["maskAdjacentFaces"] = m_Report.maskAdjacentFaces;
    report["thinFaces"]         = m_Report.thinFaces;
    report["hullCheck"]         = MakeHullCheck();

    return report;
}

//The report's hull check: where the hull came from, why spatial data the world model has could not be used, the
//polygons counted and those outside solid space.
nlohmann::json CShadowProxyBuilder::MakeHullCheck() const
{
    nlohmann::json check;
    check["source"] = GetShadowProxyHullSourceName(m_pHull ? m_pHull->source : ShadowProxyHullSource::None);

    if (!m_HullProblem.empty())
        check["problem"] = m_HullProblem;

    check["checkedPolygons"]   = m_Report.hullCheckedPolygons;
    check["uncheckedPolygons"] = m_Report.hullUncheckedPolygons;
    check["nonSolidPolygons"]  = m_Report.hullNonSolidPolygons;
    check["nonSolidFaces"]     = m_Report.nonSolidFaces;

    return check;
}

bool CShadowProxyBuilder::Build(const ShadowCasterSet& casters, ShadowProxyBuild& build, std::string& error)
{
    CGLTFDocumentBuilder document(true, std::string());
    auto&                proxy = document.GetModel();

    if (!AddMaterials(casters, proxy, error))
        return false;

    //The root has the world model's root transform, so that the two line up.
    const auto&    worldRoot = m_World.nodes[casters.rootNode];
    tinygltf::Node root;
    root.name        = ShadowProxyRootNodeName;
    root.matrix      = worldRoot.matrix;
    root.translation = worldRoot.translation;
    root.rotation    = worldRoot.rotation;
    root.scale       = worldRoot.scale;
    proxy.nodes.push_back(std::move(root));

    tinygltf::Node staticGroup;
    staticGroup.name = ShadowProxyStaticGroupName;
    proxy.nodes.push_back(std::move(staticGroup));

    proxy.nodes[s_RootNode].children.push_back(s_StaticGroupNode);

    for (const auto& group : casters.groups)
    {
        GroupGeometry geometry;
        ReadGroup(group, geometry);
        MeasurePolygons(geometry);
        JoinPolygons(geometry);
        CheckHull(group, geometry);

        std::map<ChunkCell, ProxyMeshTriangles> chunks;
        EmitGroup(geometry, chunks);

        for (const auto& polygon : geometry.polygons)
            ReportPolygon(group, polygon);

        if (group.group != ShadowProxyStaticGroup)
        {
            const auto node = chunks.empty() ? -1 : AddMeshNode(ShadowProxyBrushGroupPrefix + std::to_string(group.group), chunks.begin()->second, document);

            if (node >= 0)
            {
                proxy.nodes[s_RootNode].children.push_back(node);
                ++m_Report.brushModelGroups;
            }

            continue;
        }

        for (const auto& [cell, triangles] : chunks)
        {
            auto name = std::string(ShadowProxyStaticGroupName);

            for (const auto component : cell)
                name += s_ChunkSeparator + std::to_string(component);

            const auto node = AddMeshNode(name, triangles, document);

            if (node >= 0)
            {
                proxy.nodes[s_StaticGroupNode].children.push_back(node);
                ++m_Report.staticChunks;
            }
        }
    }

    tinygltf::Scene scene;
    scene.name  = ShadowProxyStaticGroupName;
    scene.nodes = {s_RootNode};
    proxy.scenes.push_back(std::move(scene));
    proxy.defaultScene    = 0;
    proxy.asset.version   = "2.0";
    proxy.asset.generator = MakeGeneratorName();

    if (!document.Write(OutputFormat::GLB, build.proxy, error))
        return false;

    build.casterDigest = casters.casterDigest;
    build.report       = MakeReport(casters).dump(s_ReportIndent, ' ', false, nlohmann::json::error_handler_t::replace);

    return true;
}

bool BuildShadowProxy(const tinygltf::Model& world, const ShadowProxyParameters& parameters, const ShadowProxyHull* pBSPHull, ShadowProxyBuild& build, std::string& error)
{
    build = {};

    ShadowCasterSet casters;

    if (!ReadShadowCasters(world, casters, error))
        return false;

    //The world model's own spatial data first, so that a rebuild checks what the conversion did; else the BSP's.
    ShadowProxyHull worldHull;
    std::string     hullProblem;
    ReadShadowProxyHullFromWorldModel(world, worldHull, hullProblem);

    const ShadowProxyHull* pHull = nullptr;

    if (worldHull.source != ShadowProxyHullSource::None)
        pHull = &worldHull;
    else if (pBSPHull && pBSPHull->source != ShadowProxyHullSource::None)
        pHull = pBSPHull;

    CShadowProxyBuilder builder(world, parameters, pHull, hullProblem);

    return builder.Build(casters, build, error);
}

nlohmann::json MakeShadowProxyWorldModelJSON(const ShadowProxyWorldModelDigests& digests)
{
    auto buffers = nlohmann::json::array();

    for (const auto& buffer : digests.buffers)
        buffers.push_back({{"uri", buffer.uri}, {"sha256", buffer.sha256}});

    nlohmann::json worldModel;
    worldModel["sha256"]  = digests.sha256;
    worldModel["buffers"] = std::move(buffers);

    return worldModel;
}

nlohmann::json MakeShadowProxyManifestEntry(const std::string& proxyPath, const ShadowProxyWorldModelDigests& worldModel, const ShadowProxyBuild& build, const ShadowProxyParameters& parameters)
{
    nlohmann::json entry;
    entry["schemaVersion"] = ShadowProxySchemaVersion;
    entry["model"]         = proxyPath;
    entry["origin"]        = ShadowProxyGeneratedOrigin;
    entry["worldModel"]    = MakeShadowProxyWorldModelJSON(worldModel);
    entry["proxySha256"]   = HashBytes(build.proxy.data(), build.proxy.size());
    entry["casterDigest"]  = {{"version", ShadowProxyCasterDigestVersion}, {"sha256", build.casterDigest}};
    entry["generator"]     = MakeGeneratorName();
    entry["parameters"]    = MakeParametersJSON(parameters);

    return entry;
}
} // namespace GoldSrcAssetConverter
