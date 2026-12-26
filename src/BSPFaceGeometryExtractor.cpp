#include "BSPConverterInternal.h"

namespace GoldSrcAssetConverter
{
//The texture mapping of a face, as ExtractBSPFace maps its corners: its texinfo and its miptex's size.
BSPFaceTextureMapping ReadFaceTextureMapping(const CBSPFileReader& reader, const BSPRawFace& face)
{
    return ReadTextureMapping(reader, face.texInfo);
}

BSPFaceTextureMapping ReadTextureMapping(const CBSPFileReader& reader, std::uint32_t texInfo)
{
    BSPFaceTextureMapping mapping;
    mapping.texInfo = reader.ReadTexInfo(texInfo);

    const auto& miptex = reader.GetMiptexes()[static_cast<std::uint32_t>(mapping.texInfo.miptex)];
    mapping.sizes      = {static_cast<double>(miptex.width), static_cast<double>(miptex.height)};

    return mapping;
}

//The texture coordinates of a point: its texinfo coordinates over the miptex's size.
Vector2 MapFaceTexcoord(const BSPFaceTextureMapping& mapping, const Vector3& position)
{
    return {static_cast<float>(ComputeTextureCoordinate(mapping.texInfo, 0, position) / mapping.sizes[0]),
            static_cast<float>(ComputeTextureCoordinate(mapping.texInfo, 1, position) / mapping.sizes[1])};
}

//Rebuilds a convex BSP face as a fan of triangles from the face, edge, surfedge, vertex, plane and texinfo lumps,
//with the texture coordinates of its texinfo. Sky faces and water surfaces are exported this way: BuildBSPWorld skips
//the former and subdivides the latter into 64-unit pieces, neither of which the asset wants. Each caller checks the
//face's surface and water surface so nothing is exported twice.
void ExtractBSPFace(const CBSPFileReader& reader, std::uint32_t face, BSPPrimitive& primitive)
{
    const auto data    = reader.ReadFace(face);
    const auto mapping = ReadFaceTextureMapping(reader, data);
    const auto normal  = reader.ReadFaceNormal(data);

    std::vector<Vector3> polygon;
    reader.ReadFacePolygon(data, polygon);

    const auto firstVertex = static_cast<std::uint32_t>(primitive.positions.size());

    for (const auto& position : polygon)
    {
        primitive.positions.push_back(position);
        primitive.normals.push_back(normal);
        primitive.texcoords.push_back(MapFaceTexcoord(mapping, position));
    }

    //BSP faces are convex; a fan keeps their winding, as AppendFaceVertices builds the drawn surfaces.
    for (std::uint32_t i = 1; i + 1 < data.edgeCount; ++i)
    {
        if (IsZeroAreaTriangle(polygon[0], polygon[i], polygon[i + 1]))
            continue;

        primitive.indices.push_back(firstVertex);
        primitive.indices.push_back(firstVertex + i);
        primitive.indices.push_back(firstVertex + i + 1);
    }
}
} // namespace GoldSrcAssetConverter
