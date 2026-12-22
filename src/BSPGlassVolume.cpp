#include "BSPGlassVolume.h"
#include "Vector3d.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <string>
#include <utility>

namespace GoldSrcAssetConverter
{
constexpr std::size_t s_TriangleCorners = 3;

//A triangle by the indices of its vertices, and an edge from one position to another (see WeldPositions).
using GlassTriangle = std::array<std::uint32_t, s_TriangleCorners>;
using GlassEdge     = std::pair<std::uint32_t, std::uint32_t>;

static Vector3d ToVector3d(const Vector3& vector)
{
    return {vector.x, vector.y, vector.z};
}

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

//Appends triangle to triangles, split at the open positions on the first of its unpaired edges that has any into a fan
//around the opposite corner. Returns whether it was split.
static bool SplitTriangle(const std::map<GlassEdge, std::uint32_t>& edges, const std::vector<std::uint32_t>& open, const GlassTriangle& triangle, BSPPrimitive& primitive, std::vector<std::uint32_t>& welded, std::vector<GlassTriangle>& triangles)
{
    for (std::size_t corner = 0; corner < s_TriangleCorners; ++corner)
    {
        const auto      start    = triangle[corner];
        const auto      end      = triangle[(corner + 1) % s_TriangleCorners];
        const auto      opposite = triangle[(corner + 2) % s_TriangleCorners];
        const GlassEdge edge{welded[start], welded[end]};

        if (IsEdgePaired(edges, edge))
            continue;

        const auto points = FindPointsOnEdge(primitive.positions, open, edge);

        if (points.empty())
            continue;

        auto previous = start;

        for (const auto& point : points)
        {
            const auto vertex = AddEdgeVertex(primitive, start, end, point);
            welded.push_back(point.position);

            const GlassTriangle part{previous, vertex, opposite};
            triangles.push_back(part);
            previous = vertex;
        }

        const GlassTriangle last{previous, end, opposite};
        triangles.push_back(last);

        return true;
    }

    triangles.push_back(triangle);

    return false;
}

//Splits every triangle once (SplitTriangle); returns whether any was split.
static bool SplitTriangles(BSPPrimitive& primitive, std::vector<std::uint32_t>& welded, std::vector<std::vector<GlassTriangle>>& faces)
{
    const auto edges  = CountEdges(faces, welded);
    const auto open   = FindOpenPositions(edges);
    bool       bSplit = false;

    for (auto& triangles : faces)
    {
        std::vector<GlassTriangle> split;

        for (const auto& triangle : triangles)
        {
            const bool bTriangleSplit = SplitTriangle(edges, open, triangle, primitive, welded, split);
            bSplit                    = bSplit || bTriangleSplit;
        }

        triangles = std::move(split);
    }

    return bSplit;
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
            const GlassTriangle triangle{primitive.indices[i], primitive.indices[i + 1], primitive.indices[i + 2]};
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
    auto closed = primitive;
    auto welded = WeldPositions(closed.positions);
    auto faces  = ReadFaceTriangles(closed);

    //Every split puts positions the primitive already has strictly between the ends of an edge, so the splitting ends.
    while (SplitTriangles(closed, welded, faces))
    {
    }

    const auto edges   = CountEdges(faces, welded);
    const bool bClosed = !edges.empty() && FindOpenPositions(edges).empty();

    if (bClosed)
    {
        WriteFaceTriangles(faces, closed);
        primitive = std::move(closed);
    }

    return bClosed;
}

//The position that stands for the piece of glass position is in, by the parents of the positions; shortens the way there.
static std::uint32_t FindPiece(std::vector<std::uint32_t>& parents, std::uint32_t position)
{
    while (parents[position] != position)
    {
        parents[position] = parents[parents[position]];
        position          = parents[position];
    }

    return position;
}

//The triangles of each connected piece of the primitive.
static std::vector<std::vector<GlassTriangle>> FindGlassPieces(const BSPPrimitive& primitive)
{
    const auto                 welded = WeldPositions(primitive.positions);
    std::vector<std::uint32_t> parents(primitive.positions.size());
    std::iota(parents.begin(), parents.end(), 0u);

    for (std::size_t i = 0; i < primitive.indices.size(); i += s_TriangleCorners)
    {
        const auto first = FindPiece(parents, welded[primitive.indices[i]]);

        for (std::size_t corner = 1; corner < s_TriangleCorners; ++corner)
            parents[FindPiece(parents, welded[primitive.indices[i + corner]])] = first;
    }

    std::map<std::uint32_t, std::vector<GlassTriangle>> piecesByPosition;

    for (std::size_t i = 0; i < primitive.indices.size(); i += s_TriangleCorners)
    {
        const GlassTriangle triangle{primitive.indices[i], primitive.indices[i + 1], primitive.indices[i + 2]};
        piecesByPosition[FindPiece(parents, welded[triangle.front()])].push_back(triangle);
    }

    std::vector<std::vector<GlassTriangle>> pieces;

    for (auto& entry : piecesByPosition)
        pieces.push_back(std::move(entry.second));

    return pieces;
}

//The volume a closed piece of glass encloses, by the normals of its faces: above 0 when they face out of it.
static double MeasurePieceVolume(const BSPPrimitive& primitive, const std::vector<GlassTriangle>& piece)
{
    constexpr double s_ParallelogramTriangles = 2.0;
    constexpr double s_PyramidDivisor         = 3.0;

    const auto reference = ToVector3d(primitive.positions[piece.front().front()]);
    double     volume    = 0;

    for (const auto& triangle : piece)
    {
        const auto   a    = ToVector3d(primitive.positions[triangle[0]]) - reference;
        const auto   b    = ToVector3d(primitive.positions[triangle[1]]) - reference;
        const auto   c    = ToVector3d(primitive.positions[triangle[2]]) - reference;
        const double area = Length(Cross(b - a, c - a)) / s_ParallelogramTriangles;

        volume += Dot(ToVector3d(primitive.normals[triangle[0]]), a) * area / s_PyramidDivisor;
    }

    return volume;
}

//The least width of a piece of glass along the normals of its faces.
static double MeasurePieceWidth(const BSPPrimitive& primitive, const std::vector<GlassTriangle>& piece)
{
    double width = std::numeric_limits<double>::max();

    for (const auto& face : piece)
    {
        const auto normal  = ToVector3d(primitive.normals[face.front()]);
        double     lowest  = std::numeric_limits<double>::max();
        double     highest = std::numeric_limits<double>::lowest();

        for (const auto& triangle : piece)
        {
            for (const auto vertex : triangle)
            {
                const double along = Dot(ToVector3d(primitive.positions[vertex]), normal);
                lowest             = std::min(lowest, along);
                highest            = std::max(highest, along);
            }
        }

        width = std::min(width, highest - lowest);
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

//The box the glass of a model takes where an entity shows it, in the world's coordinates.
struct GlassPlacement
{
    std::uint32_t model{};
    Vector3d      mins{};
    Vector3d      maxs{};
};

//Whether the primitive, one of a model's BSPGeometryKind::Surface, is glass.
static bool IsGlassPrimitive(const CBSPMaterialRegistry& materials, const BSPPrimitive& primitive)
{
    return materials.GetKeys()[primitive.material].glassAmount != 0;
}

//Reads the box of the glass of a model, in its coordinates, into placement; false when it has none.
static bool ReadGlassBounds(const CBSPMaterialRegistry& materials, const BSPModelGeometry& geometry, GlassPlacement& placement)
{
    constexpr double s_Farthest = std::numeric_limits<double>::max();

    bool     bGlass = false;
    Vector3d mins{s_Farthest, s_Farthest, s_Farthest};
    Vector3d maxs{-s_Farthest, -s_Farthest, -s_Farthest};

    for (const auto& primitive : geometry.primitives[static_cast<std::uint32_t>(BSPGeometryKind::Surface)])
    {
        if (!IsGlassPrimitive(materials, primitive))
            continue;

        bGlass = true;

        for (const auto& position : primitive.positions)
        {
            mins = {std::min<double>(mins.x, position.x), std::min<double>(mins.y, position.y), std::min<double>(mins.z, position.z)};
            maxs = {std::max<double>(maxs.x, position.x), std::max<double>(maxs.y, position.y), std::max<double>(maxs.z, position.z)};
        }
    }

    placement.mins = mins;
    placement.maxs = maxs;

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

        if (!ReadGlassBounds(materials, models[info.modelIndex], placement))
            continue;

        if (IsEntityDrawnRotated(info))
        {
            const Vector3d farthest{std::max(std::abs(placement.mins.x), std::abs(placement.maxs.x)),
                                    std::max(std::abs(placement.mins.y), std::abs(placement.maxs.y)),
                                    std::max(std::abs(placement.mins.z), std::abs(placement.maxs.z))};
            const double   radius = Length(farthest);

            placement.mins = {-radius, -radius, -radius};
            placement.maxs = {radius, radius, radius};
        }

        const auto origin = ToVector3d(info.origin);
        placement.mins    = placement.mins + origin;
        placement.maxs    = placement.maxs + origin;

        placements.push_back(placement);
    }

    return placements;
}

//Whether the boxes are less than GlassVolumeSeparation apart.
static bool ArePlacementsMeeting(const GlassPlacement& a, const GlassPlacement& b)
{
    const auto IsApart = [](double minA, double maxA, double minB, double maxB) {
        return minA - maxB >= GlassVolumeSeparation || minB - maxA >= GlassVolumeSeparation;
    };

    const bool bApartX = IsApart(a.mins.x, a.maxs.x, b.mins.x, b.maxs.x);
    const bool bApartY = IsApart(a.mins.y, a.maxs.y, b.mins.y, b.maxs.y);
    const bool bApartZ = IsApart(a.mins.z, a.maxs.z, b.mins.z, b.maxs.z);

    return !bApartX && !bApartY && !bApartZ;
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
            if (i != j && ArePlacementsMeeting(placements[i], placements[j]))
                return true;
        }
    }

    return false;
}

//Makes a volume of a glass primitive when it is a closed piece of glass (see AddBSPGlassVolumes). Returns null, or why it
//stays thin.
static const char* MakeGlassVolume(CBSPMaterialRegistry& materials, BSPPrimitive& primitive)
{
    if (!CloseGlassPrimitive(primitive))
        return "its faces of one texture do not close it";

    const auto thickness = MeasureGlassThickness(primitive);

    if (!(thickness > 0))
        return "it has no thickness, or its faces do not face out of it";

    auto key           = materials.GetKeys()[primitive.material];
    key.glassThickness = thickness;
    primitive.material = materials.Register(key);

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

            const auto* szReason = bMeeting ? "it meets the glass of another entity" : MakeGlassVolume(materials, primitive);

            if (szReason)
            {
                const auto message = "model " + std::to_string(model) + ": its glass stays thin: " + szReason;
                diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::GlassVolumeDegraded, message);
            }
        }
    }
}
} // namespace GoldSrcAssetConverter
