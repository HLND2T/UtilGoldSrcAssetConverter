#include "StudioDoubleSidedOcclusion.h"

#include "ConversionCommon.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <numeric>
#include <set>
#include <string>
#include <utility>

namespace GoldSrcAssetConverter
{
constexpr std::string_view s_PlayerModel          = "models/player.mdl";
constexpr std::string_view s_PlayerModelDirectory = "models/player/";
constexpr std::string_view s_CarriedWeaponPrefix  = "p_";

constexpr std::size_t s_TriangleCorners = 3;

//Corners this close, in GoldSrc units, are one: bones place the vertices of a seam between them, rounded each its own way.
constexpr double s_WeldDistance = 1e-3;

//The edge of the cells that hold the corners by place: much longer than s_WeldDistance, so that few corners lie so close
//to a border that the next cell has to be searched too.
constexpr double s_WeldCellSize = 16 * s_WeldDistance;

//The square of the sine of the angle at a corner below which a triangle has no area. Its corners lie on a line.
constexpr double s_MinSquaredSine = 1e-10;

//A piece is a sheet from this share of open edges among the edges of its triangles on. The seams that a neck or a sleeve
//leaves open stay far below it, while one triangle has 1 and a strip above 1/3.
constexpr double s_MinSheetOpenEdgeShare = 0.25;

//The largest share of triangles in sheets of a closed surface.
constexpr double s_MaxClosedSheetShare = 0.1;

using WeldPoint      = std::array<double, 3>;
using CornerTriangle = std::array<std::size_t, s_TriangleCorners>;

//The triangles by the numbers of their welded corners, in the order of the source triangles, and the places of the corners.
struct WeldedTriangles
{
    std::vector<CornerTriangle> triangles;
    std::vector<WeldPoint>      corners;
};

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

static WeldPoint Subtract(const WeldPoint& a, const WeldPoint& b)
{
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

static double Dot(const WeldPoint& a, const WeldPoint& b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

//Numbers places, those within s_WeldDistance of an earlier one as that one.
class CCornerWelder
{
public:
    std::size_t Weld(const GoldSrcRender::Vector3& position)
    {
        const WeldPoint point  = {position.x, position.y, position.z};
        const auto      corner = Find(point);

        if (corner != m_Corners.size())
            return corner;

        m_Cells[GetCell(point, 0)].push_back(corner);
        m_Corners.push_back(point);

        return corner;
    }

    std::vector<WeldPoint> TakeCorners()
    {
        return std::move(m_Corners);
    }

private:
    //Cell numbers are whole, but no integer type holds those of every finite position.
    static WeldPoint GetCell(const WeldPoint& point, double offset)
    {
        const auto GetNumber = [offset](double coordinate) {
            return std::floor((coordinate + offset) / s_WeldCellSize);
        };

        return {GetNumber(point[0]), GetNumber(point[1]), GetNumber(point[2])};
    }

    //The number of the corner within s_WeldDistance of point, or that of the next new corner.
    std::size_t Find(const WeldPoint& point) const
    {
        const auto low  = GetCell(point, -s_WeldDistance);
        const auto high = GetCell(point, s_WeldDistance);

        std::set<WeldPoint> cells;

        for (const auto x : {low[0], high[0]})
            for (const auto y : {low[1], high[1]})
                for (const auto z : {low[2], high[2]})
                    cells.insert({x, y, z});

        for (const auto& cell : cells)
        {
            const auto found = m_Cells.find(cell);

            if (found == m_Cells.end())
                continue;

            for (const auto corner : found->second)
            {
                const auto offset = Subtract(m_Corners[corner], point);

                if (Dot(offset, offset) <= s_WeldDistance * s_WeldDistance)
                    return corner;
            }
        }

        return m_Corners.size();
    }

    std::map<WeldPoint, std::vector<std::size_t>> m_Cells;
    std::vector<WeldPoint>                        m_Corners;
};

static WeldedTriangles WeldTriangles(const std::vector<StudioOcclusionTriangle>& triangles)
{
    CCornerWelder   welder;
    WeldedTriangles welded;
    welded.triangles.reserve(triangles.size());

    for (const auto& triangle : triangles)
    {
        CornerTriangle numbers{};

        for (std::size_t i = 0; i < s_TriangleCorners; ++i)
            numbers[i] = welder.Weld(triangle.positions[i]);

        welded.triangles.push_back(numbers);
    }

    welded.corners = welder.TakeCorners();

    return welded;
}

//Whether corners of triangle are one, so that it is an edge or a point.
static bool IsCollapsed(const CornerTriangle& triangle)
{
    return triangle[0] == triangle[1] || triangle[1] == triangle[2] || triangle[2] == triangle[0];
}

//Whether triangle shows from any side: its corners are three and not on a line.
static bool HasArea(const CornerTriangle& triangle, const std::vector<WeldPoint>& corners)
{
    if (IsCollapsed(triangle))
        return false;

    const auto a       = Subtract(corners[triangle[1]], corners[triangle[0]]);
    const auto b       = Subtract(corners[triangle[2]], corners[triangle[0]]);
    const auto dot     = Dot(a, b);
    const auto squares = Dot(a, a) * Dot(b, b);

    return squares - dot * dot > s_MinSquaredSine * squares;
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
    const auto welded      = WeldTriangles(triangles);
    const auto cornerCount = welded.corners.size();

    std::vector<std::size_t> parents(cornerCount);
    std::iota(parents.begin(), parents.end(), std::size_t{});

    std::map<std::pair<std::size_t, std::size_t>, std::size_t> edgeUses;

    //A triangle without area still joins the edges beside it, as one that fills a T-junction does.
    for (const auto& triangle : welded.triangles)
    {
        if (IsCollapsed(triangle))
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

    for (const auto& triangle : welded.triangles)
    {
        if (!IsCollapsed(triangle))
            ++pieceTriangles[FindPiece(parents, triangle[0])];
    }

    std::vector<StudioSheetCount> counts(drawCount);

    for (std::size_t i = 0; i < welded.triangles.size(); ++i)
    {
        const auto& triangle = welded.triangles[i];

        if (!HasArea(triangle, welded.corners))
            continue;

        const auto piece  = FindPiece(parents, triangle[0]);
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
