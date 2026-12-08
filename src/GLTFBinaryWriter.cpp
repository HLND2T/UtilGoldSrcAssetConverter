#include "GLTFDocumentBuilder.h"

#include <climits>
#include <cstring>
#include <sstream>

namespace GoldSrcAssetConverter
{
//GLB container layout (glTF 2.0 specification, section 4.4).
constexpr std::uint32_t s_GLBMagic        = 0x46546C67;
constexpr std::uint32_t s_GLBVersion      = 2;
constexpr std::uint32_t s_GLBHeaderBytes  = 12;
constexpr std::uint32_t s_GLBChunkHeader  = 8;
constexpr std::uint32_t s_GLBChunkJSON    = 0x4E4F534A;
constexpr std::uint32_t s_GLBChunkBIN     = 0x004E4942;
constexpr std::uint32_t s_GLBAlignment    = 4;
constexpr std::size_t   s_GLBLengthOffset = 8;
constexpr char          s_GLBJSONPadding  = ' ';

//tinygltf's indentation of .gltf files, and none for the JSON chunk of .glb files.
constexpr int s_GLTFIndent = 2;
constexpr int s_GLBIndent  = -1;

static std::uint32_t ReadLittleEndian32(const std::vector<std::uint8_t>& bytes, std::size_t offset)
{
    std::uint32_t value{};

    for (std::size_t i = 0; i < sizeof(value); ++i)
        value |= static_cast<std::uint32_t>(bytes[offset + i]) << (i * CHAR_BIT);

    return value;
}

static void WriteLittleEndian32(std::vector<std::uint8_t>& bytes, std::uint32_t value)
{
    for (std::size_t i = 0; i < sizeof(value); ++i)
        bytes.push_back(static_cast<std::uint8_t>(value >> (i * CHAR_BIT)));
}

//tinygltf writes an empty array or object of an extras value as null: its nlohmann serializer never gives them a type.
//The converter writes no null into extras, so a null where the value holds an array or an object is an empty one, and
//becomes that again. Elements line up, as tinygltf only drops null elements.
static void RestoreEmptyContainers(const tinygltf::Value& value, nlohmann::json& json)
{
    if (value.IsArray())
    {
        if (json.is_null())
        {
            json = nlohmann::json::array();
            return;
        }

        for (std::size_t i = 0; i < value.ArrayLen() && i < json.size(); ++i)
            RestoreEmptyContainers(value.Get(static_cast<int>(i)), json[i]);
    }
    else if (value.IsObject())
    {
        if (json.is_null())
        {
            json = nlohmann::json::object();
            return;
        }

        for (const auto& key : value.Keys())
        {
            if (json.contains(key))
                RestoreEmptyContainers(value.Get(key), json[key]);
        }
    }
}

static void RestoreExtras(const tinygltf::Value& extras, nlohmann::json& object)
{
    if (object.is_object() && object.contains("extras"))
        RestoreEmptyContainers(extras, object["extras"]);
}

template <typename T>
static void RestoreCollectionExtras(const std::vector<T>& objects, nlohmann::json& document, const char* szName)
{
    if (!document.contains(szName))
        return;

    auto& array = document[szName];

    for (std::size_t i = 0; i < objects.size() && i < array.size(); ++i)
        RestoreExtras(objects[i].extras, array[i]);
}

//Restores the empty arrays and objects of the extras of every object the converter annotates: the asset, nodes,
//scenes, materials, meshes and their primitives, and skins.
static void RestoreDocumentExtras(const tinygltf::Model& model, nlohmann::json& document)
{
    if (document.contains("asset"))
        RestoreExtras(model.asset.extras, document["asset"]);

    RestoreCollectionExtras(model.nodes, document, "nodes");
    RestoreCollectionExtras(model.scenes, document, "scenes");
    RestoreCollectionExtras(model.materials, document, "materials");
    RestoreCollectionExtras(model.meshes, document, "meshes");
    RestoreCollectionExtras(model.skins, document, "skins");

    if (!document.contains("meshes"))
        return;

    auto& meshes = document["meshes"];

    for (std::size_t i = 0; i < model.meshes.size() && i < meshes.size(); ++i)
    {
        if (meshes[i].contains("primitives"))
            RestoreCollectionExtras(model.meshes[i].primitives, meshes[i], "primitives");
    }
}

//The JSON of a .gltf file, or of the JSON chunk of a .glb file, with the empty arrays and objects of its extras
//restored, written as tinygltf writes it.
static std::string RestoreEmptyExtras(const tinygltf::Model& model, const std::string& text, int indent)
{
    auto document = nlohmann::json::parse(text);
    RestoreDocumentExtras(model, document);

    return document.dump(indent);
}

//Rebuilds a .glb file around new JSON: the header, the JSON chunk padded with spaces, then the rest of the file.
static void ReplaceGLBJSON(std::vector<std::uint8_t>& file, const std::string& json)
{
    const auto oldJSONBytes = ReadLittleEndian32(file, s_GLBHeaderBytes);
    const auto rest         = s_GLBHeaderBytes + s_GLBChunkHeader + oldJSONBytes;

    auto chunk = json;
    chunk.append((s_GLBAlignment - chunk.size() % s_GLBAlignment) % s_GLBAlignment, s_GLBJSONPadding);

    std::vector<std::uint8_t> rebuilt;
    rebuilt.reserve(s_GLBHeaderBytes + s_GLBChunkHeader + chunk.size() + (file.size() - rest));

    WriteLittleEndian32(rebuilt, s_GLBMagic);
    WriteLittleEndian32(rebuilt, s_GLBVersion);
    WriteLittleEndian32(rebuilt, static_cast<std::uint32_t>(s_GLBHeaderBytes + s_GLBChunkHeader + chunk.size() + (file.size() - rest)));
    WriteLittleEndian32(rebuilt, static_cast<std::uint32_t>(chunk.size()));
    WriteLittleEndian32(rebuilt, s_GLBChunkJSON);
    rebuilt.insert(rebuilt.end(), chunk.begin(), chunk.end());
    rebuilt.insert(rebuilt.end(), file.begin() + rest, file.end());

    file = std::move(rebuilt);
}

bool CGLTFDocumentBuilder::Write(OutputFormat format, std::vector<std::uint8_t>& file, std::string& error)
{
    file.clear();

    //A buffer must have at least one byte.
    if (!m_Buffer.empty())
    {
        tinygltf::Buffer buffer;
        buffer.data = std::move(m_Buffer);

        m_Model.buffers.push_back(std::move(buffer));
    }

    m_Buffer = {};

    tinygltf::TinyGLTF writer;
    std::ostringstream stream(std::ios::binary);

    const bool bBinary = format == OutputFormat::GLB;

    if (!writer.WriteGltfSceneToStream(&m_Model, stream, !bBinary, bBinary))
    {
        error = "tinygltf failed to serialize the document";
        return false;
    }

    const auto text = stream.str();
    file.assign(text.begin(), text.end());

    if (!bBinary)
    {
        const auto restored = RestoreEmptyExtras(m_Model, text, s_GLTFIndent);
        file.assign(restored.begin(), restored.end());

        return true;
    }

    if (!ValidateGLBContainer(file, error))
        return false;

    const auto jsonBytes = ReadLittleEndian32(file, s_GLBHeaderBytes);
    const auto pJSON     = reinterpret_cast<const char*>(file.data() + s_GLBHeaderBytes + s_GLBChunkHeader);

    ReplaceGLBJSON(file, RestoreEmptyExtras(m_Model, std::string(pJSON, jsonBytes), s_GLBIndent));

    return ValidateGLBContainer(file, error);
}

bool ValidateGLBContainer(const std::vector<std::uint8_t>& file, std::string& error)
{
    if (file.size() < s_GLBHeaderBytes + s_GLBChunkHeader)
    {
        error = "GLB file is shorter than its header";
        return false;
    }

    if (ReadLittleEndian32(file, 0) != s_GLBMagic || ReadLittleEndian32(file, sizeof(std::uint32_t)) != s_GLBVersion)
    {
        error = "GLB header has the wrong magic or version";
        return false;
    }

    if (ReadLittleEndian32(file, s_GLBLengthOffset) != file.size())
    {
        error = "GLB header length differs from the file size";
        return false;
    }

    std::size_t offset     = s_GLBHeaderBytes;
    std::size_t chunkIndex = 0;

    while (offset < file.size())
    {
        if (file.size() - offset < s_GLBChunkHeader)
        {
            error = "GLB chunk header runs past the file";
            return false;
        }

        const auto length = ReadLittleEndian32(file, offset);
        const auto type   = ReadLittleEndian32(file, offset + sizeof(std::uint32_t));

        if (length % s_GLBAlignment || file.size() - offset - s_GLBChunkHeader < length)
        {
            error = "GLB chunk " + std::to_string(chunkIndex) + " is misaligned or runs past the file";
            return false;
        }

        const auto expectedType = chunkIndex == 0 ? s_GLBChunkJSON : s_GLBChunkBIN;

        if (chunkIndex > 1 || type != expectedType)
        {
            error = "GLB chunk " + std::to_string(chunkIndex) + " has an unexpected type";
            return false;
        }

        offset += s_GLBChunkHeader + length;
        ++chunkIndex;
    }

    return true;
}
} // namespace GoldSrcAssetConverter
