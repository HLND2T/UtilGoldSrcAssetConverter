#include "StudioDoubleSidedOcclusion.h"

#include "ConversionCommon.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <numeric>
#include <string>
#include <tuple>
#include <utility>

namespace GoldSrcAssetConverter
{
constexpr std::string_view s_PlayerModel          = "models/player.mdl";
constexpr std::string_view s_PlayerModelDirectory = "models/player/";
constexpr std::string_view s_CarriedWeaponPrefix  = "p_";

constexpr std::size_t s_TriangleCorners = 3;

//Corners this close, in GoldSrc units, are one: bones place the vertices of a seam between them, rounded each its own way.
constexpr double s_WeldDistance = 1e-3;

//A piece is a sheet from this share of open edges among the edges of its triangles on. The seams that a neck or a sleeve
//leaves open stay far below it, while one triangle has 1 and a strip above 1/3.
constexpr double s_MinSheetOpenEdgeShare = 0.25;

//The largest share of triangles in sheets of a closed surface.
constexpr double s_MaxClosedSheetShare = 0.1;

using WeldCell       = std::tuple<long long, long long, long long>;
using CornerTriangle = std::array<std::size_t, s_TriangleCorners>;

static bool StartsWith(std::string_view text, std::string_view prefix)
{
    return text.substr(0, prefix.size()) == prefix;
}

bool IsPlayerBodyModel(std::string_view sourceModel)
{
    const auto path      = ToLowerASCII(sourceModel);
    const auto separator = path.find_last_of('/');
    const auto fileName  = std::string_view(path).substr(separator == std::string::npos ? 0 : separator + 1);

    return path == s_PlayerModel || StartsWith(path, s_PlayerModelDirectory) || StartsWith(fileName, s_CarriedWeaponPrefix);
}

bool IsClosedSurface(const StudioSheetCount& count)
{
    return count.triangles != 0 && static_cast<double>(count.sheetTriangles) <= s_MaxClosedSheetShare * static_cast<double>(count.triangles);
}

static WeldCell GetWeldCell(const GoldSrcRender::Vector3& position)
{
    return {std::llround(position.x / s_WeldDistance), std::llround(position.y / s_WeldDistance), std::llround(position.z / s_WeldDistance)};
}

//The triangles by the numbers of their welded corners, in the order of triangles.
static std::vector<CornerTriangle> WeldTriangles(const std::vector<StudioOcclusionTriangle>& triangles, std::size_t& cornerCount)
{
    std::map<WeldCell, std::size_t> corners;
    std::vector<CornerTriangle>     welded;
    welded.reserve(triangles.size());

    for (const auto& triangle : triangles)
    {
        CornerTriangle numbers{};

        for (std::size_t i = 0; i < s_TriangleCorners; ++i)
            numbers[i] = corners.emplace(GetWeldCell(triangle.positions[i]), corners.size()).first->second;

        welded.push_back(numbers);
    }

    cornerCount = corners.size();

    return welded;
}

static bool IsDegenerate(const CornerTriangle& triangle)
{
    return triangle[0] == triangle[1] || triangle[1] == triangle[2] || triangle[2] == triangle[0];
}

//The corner that stands for the piece of corner, following and shortening the links of parents.
static std::size_t FindPiece(std::vector<std::size_t>& parents, std::size_t corner)
{
    while (parents[corner] != corner)
    {
        parents[corner] = parents[parents[corner]];
        corner          = parents[corner];
    }

    return corner;
}

std::vector<StudioSheetCount> CountSheetTriangles(const std::vector<StudioOcclusionTriangle>& triangles, std::size_t drawCount)
{
    std::size_t cornerCount{};
    const auto  welded = WeldTriangles(triangles, cornerCount);

    std::vector<std::size_t> parents(cornerCount);
    std::iota(parents.begin(), parents.end(), std::size_t{});

    std::map<std::pair<std::size_t, std::size_t>, std::size_t> edgeUses;

    for (const auto& triangle : welded)
    {
        if (IsDegenerate(triangle))
            continue;

        for (std::size_t i = 0; i < s_TriangleCorners; ++i)
        {
            const auto from = triangle[i];
            const auto to   = triangle[(i + 1) % s_TriangleCorners];

            ++edgeUses[std::minmax(from, to)];
            parents[FindPiece(parents, to)] = FindPiece(parents, from);
        }
    }

    std::vector<std::size_t> openEdges(cornerCount);
    std::vector<std::size_t> pieceTriangles(cornerCount);

    for (const auto& [edge, uses] : edgeUses)
    {
        if (uses == 1)
            ++openEdges[FindPiece(parents, edge.first)];
    }

    for (const auto& triangle : welded)
    {
        if (!IsDegenerate(triangle))
            ++pieceTriangles[FindPiece(parents, triangle[0])];
    }

    std::vector<StudioSheetCount> counts(drawCount);

    for (std::size_t i = 0; i < welded.size(); ++i)
    {
        if (IsDegenerate(welded[i]))
            continue;

        const auto piece  = FindPiece(parents, welded[i][0]);
        const auto edges  = static_cast<double>(pieceTriangles[piece] * s_TriangleCorners);
        const bool bSheet = static_cast<double>(openEdges[piece]) >= s_MinSheetOpenEdgeShare * edges;
        auto&      count  = counts[triangles[i].draw];

        ++count.triangles;

        if (bSheet)
            ++count.sheetTriangles;
    }

    return counts;
}
} // namespace GoldSrcAssetConverter
