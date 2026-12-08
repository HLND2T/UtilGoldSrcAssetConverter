#pragma once

//An independent reader of the converted GLB files of the tests: the container and its JSON parsed with nlohmann::json,
//accessors decoded by hand and node transforms composed as glTF defines them, so that the tests see the documents as a
//custom runtime reader would.
#include <nlohmann/json.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace GoldSrcConverterTest
{
using json = nlohmann::json;

inline void Require(bool bCondition, const char* pMessage)
{
    if (!bCondition)
    {
        std::cerr << "FAILED: " << pMessage << '\n';
        std::exit(EXIT_FAILURE);
    }
}

//GLB container constants (glTF 2.0, section 4.4).
constexpr std::uint32_t GLBHeaderBytes = 12;
constexpr std::uint32_t GLBChunkHeader = 8;
constexpr std::uint32_t GLBChunkJSON   = 0x4E4F534A;
constexpr std::uint32_t GLBChunkBIN    = 0x004E4942;
constexpr std::uint32_t GLBMagic       = 0x46546C67;

//glTF component types the reader decodes.
constexpr int GLTFComponentUnsignedByte  = 5121;
constexpr int GLTFComponentUnsignedShort = 5123;
constexpr int GLTFComponentUnsignedInt   = 5125;
constexpr int GLTFComponentFloat         = 5126;

//The directory every converted test file is also written to, for the glTF-Validator and DiligentTools loader tests;
//empty to write nothing.
inline std::filesystem::path& TestOutputDirectory()
{
    static std::filesystem::path directory;

    return directory;
}

inline void WriteOutput(const std::string& name, const std::vector<std::uint8_t>& bytes)
{
    if (TestOutputDirectory().empty())
        return;

    const auto path = TestOutputDirectory() / name;
    std::filesystem::create_directories(path.parent_path());

    std::ofstream stream(path, std::ios::binary);
    stream.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    Require(stream.good(), "write a test output");
}

inline std::uint32_t ReadUInt32(const std::vector<std::uint8_t>& bytes, std::size_t offset)
{
    std::uint32_t value{};
    std::memcpy(&value, bytes.data() + offset, sizeof(value));

    return value;
}

//A converted document as a custom reader sees it.
struct Document
{
    json                      gltf;
    std::vector<std::uint8_t> bin;

    const json& Goldsrc() const
    {
        return gltf["asset"]["extras"]["goldsrc"];
    }
};

inline Document ParseGLB(const std::vector<std::uint8_t>& file)
{
    Require(file.size() >= GLBHeaderBytes + GLBChunkHeader, "the GLB holds a header and a chunk");
    Require(ReadUInt32(file, 0) == GLBMagic && ReadUInt32(file, sizeof(std::uint32_t)) == 2, "GLB magic and version 2");
    Require(ReadUInt32(file, 2 * sizeof(std::uint32_t)) == file.size(), "GLB length is the file size");

    const auto jsonLength = ReadUInt32(file, GLBHeaderBytes);
    Require(ReadUInt32(file, GLBHeaderBytes + sizeof(std::uint32_t)) == GLBChunkJSON && jsonLength % 4 == 0, "the first chunk is the aligned JSON chunk");

    Document    document;
    const auto* pJSON = reinterpret_cast<const char*>(file.data() + GLBHeaderBytes + GLBChunkHeader);
    document.gltf     = json::parse(pJSON, pJSON + jsonLength);

    const auto binOffset = GLBHeaderBytes + GLBChunkHeader + jsonLength;

    if (binOffset < file.size())
    {
        const auto binLength = ReadUInt32(file, binOffset);
        Require(ReadUInt32(file, binOffset + sizeof(std::uint32_t)) == GLBChunkBIN && binLength % 4 == 0, "the second chunk is the aligned BIN chunk");
        Require(binOffset + GLBChunkHeader + binLength == file.size(), "the BIN chunk ends the file");

        document.bin.assign(file.begin() + binOffset + GLBChunkHeader, file.end());
        Require(document.gltf["buffers"].size() == 1 && document.gltf["buffers"][0]["byteLength"].get<std::size_t>() <= document.bin.size(), "buffer 0 is the BIN chunk");
    }

    return document;
}

//The bytes of a buffer view, checked against the buffer.
inline const std::uint8_t* ViewBytes(const Document& document, int view, std::size_t& bytes)
{
    const auto& bufferView = document.gltf["bufferViews"][view];
    const auto  offset     = bufferView.value("byteOffset", std::size_t{0});
    bytes                  = bufferView["byteLength"].get<std::size_t>();

    Require(bufferView["buffer"] == 0 && offset % 4 == 0 && bytes > 0 && offset + bytes <= document.bin.size(), "buffer views are aligned, non-empty and inside the buffer");

    return document.bin.data() + offset;
}

inline std::vector<float> ReadFloats(const Document& document, int accessorIndex, std::size_t components)
{
    const auto& accessor = document.gltf["accessors"][accessorIndex];
    Require(accessor["componentType"] == GLTFComponentFloat, "float accessor");

    std::size_t bytes{};
    const auto* pData = ViewBytes(document, accessor["bufferView"].get<int>(), bytes);
    const auto  count = accessor["count"].get<std::size_t>();

    Require(count * components * sizeof(float) <= bytes, "the accessor fits its buffer view");

    std::vector<float> values(count * components);
    std::memcpy(values.data(), pData, values.size() * sizeof(float));

    for (const auto value : values)
        Require(std::isfinite(value), "accessor values are finite");

    return values;
}

inline std::vector<std::uint32_t> ReadIndices(const Document& document, int accessorIndex)
{
    const auto& accessor = document.gltf["accessors"][accessorIndex];
    const auto  type     = accessor["componentType"].get<int>();
    const auto  count    = accessor["count"].get<std::size_t>();

    std::size_t bytes{};
    const auto* pData = ViewBytes(document, accessor["bufferView"].get<int>(), bytes);

    std::vector<std::uint32_t> indices(count);

    if (type == GLTFComponentUnsignedShort)
    {
        Require(count * sizeof(std::uint16_t) <= bytes, "short indices fit their view");

        for (std::size_t i = 0; i < count; ++i)
        {
            std::uint16_t index;
            std::memcpy(&index, pData + i * sizeof(index), sizeof(index));
            indices[i] = index;
        }
    }
    else
    {
        Require(type == GLTFComponentUnsignedInt && count * sizeof(std::uint32_t) <= bytes, "int indices fit their view");
        std::memcpy(indices.data(), pData, count * sizeof(std::uint32_t));
    }

    return indices;
}

struct Vec3
{
    double x{};
    double y{};
    double z{};
};

//Column-major 4x4 matrix as glTF stores node matrices.
using Matrix = std::array<double, 16>;

inline Matrix Identity()
{
    return {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
}

inline Matrix Multiply(const Matrix& a, const Matrix& b)
{
    Matrix result{};

    for (int column = 0; column < 4; ++column)
    {
        for (int row = 0; row < 4; ++row)
        {
            for (int k = 0; k < 4; ++k)
                result[column * 4 + row] += a[k * 4 + row] * b[column * 4 + k];
        }
    }

    return result;
}

inline Matrix NodeMatrix(const json& node)
{
    std::array<double, 3> t{0, 0, 0};
    std::array<double, 4> r{0, 0, 0, 1};
    std::array<double, 3> s{1, 1, 1};

    if (node.contains("translation"))
        t = node["translation"].get<std::array<double, 3>>();

    if (node.contains("rotation"))
        r = node["rotation"].get<std::array<double, 4>>();

    if (node.contains("scale"))
        s = node["scale"].get<std::array<double, 3>>();

    const auto [x, y, z, w] = r;

    Matrix m = {
        (1 - 2 * (y * y + z * z)) * s[0], (2 * (x * y + z * w)) * s[0], (2 * (x * z - y * w)) * s[0], 0,
        (2 * (x * y - z * w)) * s[1], (1 - 2 * (x * x + z * z)) * s[1], (2 * (y * z + x * w)) * s[1], 0,
        (2 * (x * z + y * w)) * s[2], (2 * (y * z - x * w)) * s[2], (1 - 2 * (x * x + y * y)) * s[2], 0,
        t[0], t[1], t[2], 1};

    return m;
}

inline Vec3 Transform(const Matrix& m, const Vec3& v)
{
    return {m[0] * v.x + m[4] * v.y + m[8] * v.z + m[12], m[1] * v.x + m[5] * v.y + m[9] * v.z + m[13], m[2] * v.x + m[6] * v.y + m[10] * v.z + m[14]};
}

//Parent of every node, -1 for roots.
inline std::vector<int> NodeParents(const Document& document)
{
    const auto& nodes = document.gltf["nodes"];

    std::vector<int> parents(nodes.size(), -1);

    for (std::size_t i = 0; i < nodes.size(); ++i)
    {
        for (const auto& child : nodes[i].value("children", json::array()))
        {
            Require(parents[child.get<int>()] == -1, "a node has one parent");
            parents[child.get<int>()] = static_cast<int>(i);
        }
    }

    return parents;
}

inline Matrix GlobalMatrix(const Document& document, int node)
{
    const auto parents = NodeParents(document);

    Matrix matrix = Identity();

    for (; node >= 0; node = parents[node])
        matrix = Multiply(NodeMatrix(document.gltf["nodes"][node]), matrix);

    return matrix;
}

inline int FindNode(const Document& document, const std::string& name)
{
    const auto& nodes = document.gltf["nodes"];

    for (std::size_t i = 0; i < nodes.size(); ++i)
    {
        if (nodes[i].value("name", std::string()) == name)
            return static_cast<int>(i);
    }

    return -1;
}
} // namespace GoldSrcConverterTest
