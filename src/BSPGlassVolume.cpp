#include "BSPGlassVolume.h"
#include "Vector3d.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <string>
#include <utility>

namespace GoldSrcAssetConverter
{
constexpr std::size_t s_TriangleCorners = 3;

//A triangle by the indices of its vertices, and an edge from one position to another (see WeldPositions).
using GlassTriangle = std::array<std::uint32_t, s_TriangleCorners>;
using GlassEdge     = std::pair<std::uint32_t, std::uint32_t>;

//The number of each vertex's position: vertices at the same position have the same number, that of the first of them.
//The faces of a brush share the corners of the BSP, whose coordinates are then equal.
static std::vector<std::uint32_t> WeldPositions(const std::vector<Vector3>& positions)
{
    std::map<std::array<float, BSPAxes>, std::uint32_t> firstVertices;
    std::vector<std::uint32_t>                          welded;
    welded.reserve(positions.size());

    for (const auto& position : positions)
    {
        const std::array<float, BSPAxes> key{position.x, position.y, position.z};
        welded.push_back(firstVertices.emplace(key, static_cast<std::uint32_t>(welded.size())).first->second);
    }

    return welded;
}

//How many triangles run along each edge, in its direction.
static std::map<GlassEdge, std::uint32_t> CountEdges(const std::vector<std::vector<GlassTriangle>>& faces, const std::vector<std::uint32_t>& welded)
{
    std::map<GlassEdge, std::uint32_t> edges;

    for (const auto& triangles : faces)
    {
        for (const auto& triangle : triangles)
        {
            for (std::size_t corner = 0; corner < s_TriangleCorners; ++corner)
                ++edges[{welded[triangle[corner]], welded[triangle[(corner + 1) % s_TriangleCorners]]}];
        }
    }

    return edges;
}

//Whether exactly one triangle runs along the edge, and exactly one the other way.
static bool IsEdgePaired(const std::map<GlassEdge, std::uint32_t>& edges, const GlassEdge& edge)
{
    const auto forward  = edges.find(edge);
    const auto backward = edges.find({edge.second, edge.first});

    return forward != edges.end() && backward != edges.end() && forward->second == 1 && backward->second == 1;
}

//The positions at the ends of the edges that are not paired, ascending.
static std::vector<std::uint32_t> FindOpenPositions(const std::map<GlassEdge, std::uint32_t>& edges)
{
    std::vector<std::uint32_t> open;

    for (const auto& entry : edges)
    {
        if (!IsEdgePaired(edges, entry.first))
        {
            open.push_back(entry.first.first);
            open.push_back(entry.first.second);
        }
    }

    std::sort(open.begin(), open.end());
    open.erase(std::unique(open.begin(), open.end()), open.end());

    return open;
}

//Whether several triangles run along one edge in the same direction. No split at its positions changes that.
static bool HasRepeatedEdge(const std::map<GlassEdge, std::uint32_t>& edges)
{
    return std::any_of(edges.begin(), edges.end(), [](const auto& entry) { return entry.second > 1; });
}

//A position on an edge and how far along it lies, from 0 at its start to 1 at its end.
struct GlassEdgePoint
{
    double        fraction{};
    std::uint32_t position{};
};

//Those of candidates that lie on the edge between its ends (GlassEdgeTolerance), from its start on.
static std::vector<GlassEdgePoint> FindPointsOnEdge(const std::vector<Vector3>& positions, const std::vector<std::uint32_t>& candidates, const GlassEdge& edge)
{
    const auto   start     = ToVector3d(positions[edge.first]);
    const auto   direction = ToVector3d(positions[edge.second]) - start;
    const double length    = Length(direction);

    std::vector<GlassEdgePoint> points;

    if (length <= GlassEdgeTolerance)
        return points;

    for (const auto candidate : candidates)
    {
        const auto   offset   = ToVector3d(positions[candidate]) - start;
        const double along    = Dot(offset, direction) / length;
        const double distance = Length(Cross(offset, direction)) / length;
        const bool   bBetween = along > GlassEdgeTolerance && along < length - GlassEdgeTolerance;

        if (bBetween && distance <= GlassEdgeTolerance)
        {
            GlassEdgePoint point;
            point.fraction = along / length;
            point.position = candidate;

            points.push_back(point);
        }
    }

    std::sort(points.begin(), points.end(), [](const GlassEdgePoint& a, const GlassEdgePoint& b) { return a.fraction < b.fraction; });

    return points;
}

static Vector2 Interpolate(const Vector2& a, const Vector2& b, double fraction)
{
    return {static_cast<float>(a.x + (b.x - a.x) * fraction), static_cast<float>(a.y + (b.y - a.y) * fraction)};
}

//Appends a vertex at point, on the edge of a face from vertex start to vertex end, and returns its index.
static std::uint32_t AddEdgeVertex(BSPPrimitive& primitive, std::uint32_t start, std::uint32_t end, const GlassEdgePoint& point)
{
    const auto vertex   = static_cast<std::uint32_t>(primitive.positions.size());
    const auto position = primitive.positions[point.position];
    const auto normal   = primitive.normals[start];
    const auto texcoord = Interpolate(primitive.texcoords[start], primitive.texcoords[end], point.fraction);

    primitive.positions.push_back(position);
    primitive.normals.push_back(normal);
    primitive.texcoords.push_back(texcoord);

    if (!primitive.lightmapTexcoords.empty())
    {
        const auto lightmapTexcoord = Interpolate(primitive.lightmapTexcoords[start], primitive.lightmapTexcoords[end], point.fraction);
        primitive.lightmapTexcoords.push_back(lightmapTexcoord);
    }

    return vertex;
}

//Where a triangle is split: the corner its split edge starts at, and the points on that edge, none for a whole triangle.
struct GlassTriangleSplit
{
    std::size_t                 corner{};
    std::vector<GlassEdgePoint> points;
};

//The split of triangle at the open positions (FindOpenPositions) on the first of its unpaired edges that has any.
static GlassTriangleSplit FindTriangleSplit(const std::map<GlassEdge, std::uint32_t>& edges, const std::vector<std::uint32_t>& open, const std::vector<Vector3>& positions, const std::vector<std::uint32_t>& welded, const GlassTriangle& triangle)
{
    GlassTriangleSplit split;

    for (; split.corner < s_TriangleCorners; ++split.corner)
    {
        const GlassEdge edge{welded[triangle[split.corner]], welded[triangle[(split.corner + 1) % s_TriangleCorners]]};

        if (!IsEdgePaired(edges, edge))
            split.points = FindPointsOnEdge(positions, open, edge);

        if (!split.points.empty())
            break;
    }

    return split;
}

//Splits triangle at the points of split into a fan around the opposite corner, and appends its parts to triangles.
static void AppendSplitTriangle(const GlassTriangle& triangle, const GlassTriangleSplit& split, BSPPrimitive& primitive, std::vector<std::uint32_t>& welded, std::vector<GlassTriangle>& triangles)
{
    const auto start    = triangle[split.corner];
    const auto end      = triangle[(split.corner + 1) % s_TriangleCorners];
    const auto opposite = triangle[(split.corner + 2) % s_TriangleCorners];
    auto       previous = start;

    for (const auto& point : split.points)
    {
        const auto vertex = AddEdgeVertex(primitive, start, end, point);
        welded.push_back(point.position);

        const GlassTriangle part{previous, vertex, opposite};
        triangles.push_back(part);
        previous = vertex;
    }

    const GlassTriangle last{previous, end, opposite};
    triangles.push_back(last);
}

//Splits every triangle once, at the points on one of its edges; returns whether any was split.
static bool SplitTriangles(const std::map<GlassEdge, std::uint32_t>& edges, BSPPrimitive& primitive, std::vector<std::uint32_t>& welded, std::vector<std::vector<GlassTriangle>>& faces)
{
    const auto open   = FindOpenPositions(edges);
    bool       bSplit = false;

    for (auto& triangles : faces)
    {
        std::vector<GlassTriangle> parts;

        for (const auto& triangle : triangles)
        {
            const auto split = FindTriangleSplit(edges, open, primitive.positions, welded, triangle);

            if (split.points.empty())
            {
                parts.push_back(triangle);
                continue;
            }

            AppendSplitTriangle(triangle, split, primitive, welded, parts);
            bSplit = true;
        }

        triangles = std::move(parts);
    }

    return bSplit;
}

static GlassTriangle ReadTriangle(const std::vector<std::uint32_t>& indices, std::size_t first)
{
    return {indices[first], indices[first + 1], indices[first + 2]};
}

//The normal of a triangle by the order of its corners, as long as twice its area.
static Vector3d GetTriangleCross(const BSPPrimitive& primitive, const GlassTriangle& triangle)
{
    const auto a = ToVector3d(primitive.positions[triangle[0]]);
    const auto b = ToVector3d(primitive.positions[triangle[1]]);
    const auto c = ToVector3d(primitive.positions[triangle[2]]);

    return Cross(b - a, c - a);
}

//Whether every triangle has an area and faces where its face does. A point within GlassEdgeTolerance of an edge may lie
//on or across another edge of a thin triangle, whose parts are then flat or turned over.
static bool AreTrianglesAligned(const BSPPrimitive& primitive)
{
    for (std::size_t i = 0; i < primitive.indices.size(); i += s_TriangleCorners)
    {
        const auto triangle = ReadTriangle(primitive.indices, i);

        if (!(Dot(GetTriangleCross(primitive, triangle), ToVector3d(primitive.normals[triangle.front()])) > 0))
            return false;
    }

    return true;
}

//The triangles of each face of the primitive, in the order of its records.
static std::vector<std::vector<GlassTriangle>> ReadFaceTriangles(const BSPPrimitive& primitive)
{
    std::vector<std::vector<GlassTriangle>> faces;
    faces.reserve(primitive.faces.size());

    for (const auto& record : primitive.faces)
    {
        std::vector<GlassTriangle> triangles;

        for (auto i = record.firstIndex; i < record.firstIndex + record.indexCount; i += s_TriangleCorners)
        {
            const auto triangle = ReadTriangle(primitive.indices, i);
            triangles.push_back(triangle);
        }

        faces.push_back(std::move(triangles));
    }

    return faces;
}

static void WriteFaceTriangles(const std::vector<std::vector<GlassTriangle>>& faces, BSPPrimitive& primitive)
{
    primitive.indices.clear();

    for (std::size_t face = 0; face < faces.size(); ++face)
    {
        auto& record      = primitive.faces[face];
        record.firstIndex = static_cast<std::uint32_t>(primitive.indices.size());

        for (const auto& triangle : faces[face])
            primitive.indices.insert(primitive.indices.end(), triangle.begin(), triangle.end());

        record.indexCount = static_cast<std::uint32_t>(primitive.indices.size()) - record.firstIndex;
    }
}

bool CloseGlassPrimitive(BSPPrimitive& primitive)
{
    //A pass splits each triangle at one of its three edges. The parts seldom need more: this only bounds the work on
    //glass whose splits lay new edges over other vertices.
    constexpr std::uint32_t s_MaxSplitPasses = 8;

    auto closed = primitive;
    AlignPrimitiveWinding(closed);

    auto welded = WeldPositions(closed.positions);
    auto faces  = ReadFaceTriangles(closed);
    auto edges  = CountEdges(faces, welded);

    for (std::uint32_t pass = 0; pass < s_MaxSplitPasses && !HasRepeatedEdge(edges); ++pass)
    {
        if (!SplitTriangles(edges, closed, welded, faces))
            break;

        edges = CountEdges(faces, welded);
    }

    if (edges.empty() || !FindOpenPositions(edges).empty())
        return false;

    WriteFaceTriangles(faces, closed);

    if (!AreTrianglesAligned(closed))
        return false;

    primitive = std::move(closed);

    return true;
}

//The triangle that stands for the piece of glass triangle is in, by the parents of the triangles; shortens the way there.
static std::size_t FindPiece(std::vector<std::size_t>& parents, std::size_t triangle)
{
    while (parents[triangle] != triangle)
    {
        parents[triangle] = parents[parents[triangle]];
        triangle          = parents[triangle];
    }

    return triangle;
}

//The triangles of each piece of a closed primitive: those joined by edges. Pieces that share only a corner are apart.
static std::vector<std::vector<GlassTriangle>> FindGlassPieces(const BSPPrimitive& primitive)
{
    const auto                 welded = WeldPositions(primitive.positions);
    std::vector<GlassTriangle> triangles;

    for (std::size_t i = 0; i < primitive.indices.size(); i += s_TriangleCorners)
        triangles.push_back(ReadTriangle(primitive.indices, i));

    std::vector<std::size_t> parents(triangles.size());
    std::iota(parents.begin(), parents.end(), std::size_t{});

    std::map<GlassEdge, std::size_t> trianglesByEdge;

    for (std::size_t i = 0; i < triangles.size(); ++i)
    {
        for (std::size_t corner = 0; corner < s_TriangleCorners; ++corner)
        {
            const auto start = welded[triangles[i][corner]];
            const auto end   = welded[triangles[i][(corner + 1) % s_TriangleCorners]];
            trianglesByEdge.emplace(GlassEdge{start, end}, i);

            const auto neighbor = trianglesByEdge.find({end, start});

            if (neighbor != trianglesByEdge.end())
                parents[FindPiece(parents, i)] = FindPiece(parents, neighbor->second);
        }
    }

    std::map<std::size_t, std::vector<GlassTriangle>> piecesByTriangle;

    for (std::size_t i = 0; i < triangles.size(); ++i)
        piecesByTriangle[FindPiece(parents, i)].push_back(triangles[i]);

    std::vector<std::vector<GlassTriangle>> pieces;

    for (auto& entry : piecesByTriangle)
        pieces.push_back(std::move(entry.second));

    return pieces;
}

//The volume a closed piece of glass encloses: above 0 when its triangles face out of it.
static double MeasurePieceVolume(const BSPPrimitive& primitive, const std::vector<GlassTriangle>& piece)
{
    //A triangle and the reference span a sixth of the box of the edges between them.
    constexpr double s_TetrahedraPerBox = 6.0;

    const auto reference = ToVector3d(primitive.positions[piece.front().front()]);
    double     volume    = 0;

    for (const auto& triangle : piece)
    {
        const auto offset = ToVector3d(primitive.positions[triangle.front()]) - reference;
        volume += Dot(GetTriangleCross(primitive, triangle), offset) / s_TetrahedraPerBox;
    }

    return volume;
}

//The least width of a piece of glass along the normals of its faces, whatever their length.
static double MeasurePieceWidth(const BSPPrimitive& primitive, const std::vector<GlassTriangle>& piece)
{
    std::set<std::array<float, BSPAxes>> normals;

    for (const auto& triangle : piece)
    {
        const auto& normal = primitive.normals[triangle.front()];
        normals.insert({normal.x, normal.y, normal.z});
    }

    double width = std::numeric_limits<double>::max();

    for (const auto& [x, y, z] : normals)
    {
        const Vector3d normal{x, y, z};
        double         lowest  = std::numeric_limits<double>::max();
        double         highest = std::numeric_limits<double>::lowest();

        for (const auto& triangle : piece)
        {
            for (const auto vertex : triangle)
            {
                const double along = Dot(ToVector3d(primitive.positions[vertex]), normal);
                lowest             = std::min(lowest, along);
                highest            = std::max(highest, along);
            }
        }

        width = std::min(width, (highest - lowest) / Length(normal));
    }

    return width;
}

float MeasureGlassThickness(const BSPPrimitive& primitive)
{
    if (primitive.indices.empty())
        return 0;

    double thickness = std::numeric_limits<double>::max();

    for (const auto& piece : FindGlassPieces(primitive))
    {
        if (!(MeasurePieceVolume(primitive, piece) > 0))
            return 0;

        thickness = std::min(thickness, MeasurePieceWidth(primitive, piece));
    }

    return static_cast<float>(std::round(thickness / GlassThicknessStep) * GlassThicknessStep);
}

//A box around glass; without any, its mins are above its maxs.
struct GlassBounds
{
    Vector3d mins{std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
    Vector3d maxs{std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest()};

    void Add(const Vector3& position)
    {
        mins = {std::min<double>(mins.x, position.x), std::min<double>(mins.y, position.y), std::min<double>(mins.z, position.z)};
        maxs = {std::max<double>(maxs.x, position.x), std::max<double>(maxs.y, position.y), std::max<double>(maxs.z, position.z)};
    }
};

//Whether the boxes are less than GlassVolumeSeparation apart.
static bool AreBoundsMeeting(const GlassBounds& a, const GlassBounds& b)
{
    const auto IsApart = [](double minA, double maxA, double minB, double maxB) {
        return minA - maxB >= GlassVolumeSeparation || minB - maxA >= GlassVolumeSeparation;
    };

    const bool bApartX = IsApart(a.mins.x, a.maxs.x, b.mins.x, b.maxs.x);
    const bool bApartY = IsApart(a.mins.y, a.maxs.y, b.mins.y, b.maxs.y);
    const bool bApartZ = IsApart(a.mins.z, a.maxs.z, b.mins.z, b.maxs.z);

    return !bApartX && !bApartY && !bApartZ;
}

bool AreGlassPiecesMeeting(const BSPPrimitive& primitive)
{
    std::vector<GlassBounds> pieces;

    for (const auto& piece : FindGlassPieces(primitive))
    {
        GlassBounds bounds;

        for (const auto& triangle : piece)
        {
            for (const auto vertex : triangle)
                bounds.Add(primitive.positions[vertex]);
        }

        const auto IsMeeting = [&bounds](const GlassBounds& other) {
            return AreBoundsMeeting(bounds, other);
        };

        if (std::any_of(pieces.begin(), pieces.end(), IsMeeting))
            return true;

        pieces.push_back(bounds);
    }

    return false;
}

//The box the glass of a model takes where an entity shows it, in the world's coordinates.
struct GlassPlacement
{
    std::uint32_t model{};
    GlassBounds   bounds;
};

//Whether the primitive, one of a model's BSPGeometryKind::Surface, is glass.
static bool IsGlassPrimitive(const CBSPMaterialRegistry& materials, const BSPPrimitive& primitive)
{
    return materials.GetKeys()[primitive.material].glassAmount != 0;
}

//Reads the box of the glass of a model, in its coordinates, into bounds; false when it has none.
static bool ReadGlassBounds(const CBSPMaterialRegistry& materials, const BSPModelGeometry& geometry, GlassBounds& bounds)
{
    bool bGlass = false;

    for (const auto& primitive : geometry.primitives[static_cast<std::uint32_t>(BSPGeometryKind::Surface)])
    {
        if (!IsGlassPrimitive(materials, primitive))
            continue;

        bGlass = true;

        for (const auto& position : primitive.positions)
            bounds.Add(position);
    }

    return bGlass;
}

//The boxes of the glass of every entity. That of a rotated entity is the cube around its origin that holds its glass
//however it turns.
static std::vector<GlassPlacement> FindGlassPlacements(const BSPConversionSource& source, const CBSPMaterialRegistry& materials, const std::vector<BSPModelGeometry>& models)
{
    std::vector<GlassPlacement> placements;

    for (const auto& info : source.entityInfos)
    {
        const bool bInline = info.modelKind == BSPEntityModelKind::Inline && info.modelIndex < models.size();

        if (!bInline)
            continue;

        GlassPlacement placement;
        placement.model = info.modelIndex;

        auto& [mins, maxs] = placement.bounds;

        if (!ReadGlassBounds(materials, models[info.modelIndex], placement.bounds))
            continue;

        if (IsEntityDrawnRotated(info))
        {
            const Vector3d farthest{std::max(std::abs(mins.x), std::abs(maxs.x)),
                                    std::max(std::abs(mins.y), std::abs(maxs.y)),
                                    std::max(std::abs(mins.z), std::abs(maxs.z))};
            const double   radius = Length(farthest);

            mins = {-radius, -radius, -radius};
            maxs = {radius, radius, radius};
        }

        const auto origin = ToVector3d(info.origin);
        mins              = mins + origin;
        maxs              = maxs + origin;

        placements.push_back(placement);
    }

    return placements;
}

//Whether the glass of model meets, somewhere, the glass another entity shows.
static bool IsMeetingOtherGlass(const std::vector<GlassPlacement>& placements, std::uint32_t model)
{
    for (std::size_t i = 0; i < placements.size(); ++i)
    {
        if (placements[i].model != model)
            continue;

        for (std::size_t j = 0; j < placements.size(); ++j)
        {
            if (i != j && AreBoundsMeeting(placements[i].bounds, placements[j].bounds))
                return true;
        }
    }

    return false;
}

//Makes a volume of a glass primitive when it is a closed piece of glass, or several apart (see AddBSPGlassVolumes).
//Returns null, or why it stays thin; it is then left as it was.
static const char* TryMakeGlassVolume(CBSPMaterialRegistry& materials, BSPPrimitive& primitive)
{
    auto volume = primitive;

    if (!CloseGlassPrimitive(volume))
        return "its faces of one texture do not close it";

    if (AreGlassPiecesMeeting(volume))
        return "its pieces meet each other";

    const auto thickness = MeasureGlassThickness(volume);

    if (!(thickness > 0))
        return "it has no thickness, or its faces do not face out of it";

    auto key           = materials.GetKeys()[volume.material];
    key.glassThickness = thickness;
    volume.material    = materials.Register(key);
    primitive          = std::move(volume);

    return nullptr;
}

void AddBSPGlassVolumes(const BSPConversionSource& source, const std::vector<BSPGlassModel>& glass, CBSPMaterialRegistry& materials, std::vector<BSPModelGeometry>& models, CConversionDiagnostics& diagnostics)
{
    if (!source.pRequest->options.bExportGlassVolumes)
        return;

    const auto placements = FindGlassPlacements(source, materials, models);

    for (std::uint32_t model = 0; model < models.size(); ++model)
    {
        if (!glass[model].amount)
            continue;

        const bool bMeeting = IsMeetingOtherGlass(placements, model);

        for (auto& primitive : models[model].primitives[static_cast<std::uint32_t>(BSPGeometryKind::Surface)])
        {
            if (!IsGlassPrimitive(materials, primitive))
                continue;

            const auto* szReason = bMeeting ? "it meets the glass of another entity" : TryMakeGlassVolume(materials, primitive);

            if (szReason)
            {
                const auto message = "model " + std::to_string(model) + ": its glass stays thin: " + szReason;
                diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::GlassVolumeDegraded, message);
            }
        }
    }
}

void SeparateMixedGlass(const CBSPMaterialRegistry& materials, std::vector<BSPModelGeometry>& models)
{
    const auto IsOtherSurface = [&materials](const BSPPrimitive& primitive) {
        return !IsGlassPrimitive(materials, primitive);
    };

    for (auto& geometry : models)
    {
        auto& surfaces = geometry.primitives[static_cast<std::uint32_t>(BSPGeometryKind::Surface)];
        auto& glass    = geometry.primitives[static_cast<std::uint32_t>(BSPGeometryKind::Glass)];

        const auto firstGlass = std::stable_partition(surfaces.begin(), surfaces.end(), IsOtherSurface);
        const bool bMixed     = firstGlass != surfaces.begin() && firstGlass != surfaces.end();

        if (!bMixed)
            continue;

        glass.assign(std::make_move_iterator(firstGlass), std::make_move_iterator(surfaces.end()));
        surfaces.erase(firstGlass, surfaces.end());
    }
}
} // namespace GoldSrcAssetConverter
