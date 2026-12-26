#include "GLTFDocumentBuilder.h"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <limits>

namespace GoldSrcAssetConverter
{
//Buffer views start on this boundary, the size of the largest component type.
constexpr std::size_t s_BufferViewAlignment = 4;
constexpr std::size_t s_Vec2Components      = 2;
constexpr std::size_t s_Vec3Components      = 3;

CGLTFDocumentBuilder::CGLTFDocumentBuilder(bool bEmbedImages, const std::string& externalImageDirectory) :
    m_bEmbedImages(bEmbedImages), m_ExternalImageDirectory(externalImageDirectory)
{
}

int CGLTFDocumentBuilder::AddBufferView(const void* pData, std::size_t bytes, int target)
{
    while (m_Buffer.size() % s_BufferViewAlignment)
        m_Buffer.push_back(0);

    tinygltf::BufferView view;
    view.buffer     = 0;
    view.byteOffset = m_Buffer.size();
    view.byteLength = bytes;
    view.target     = target;

    const auto* pBytes = static_cast<const std::uint8_t*>(pData);
    m_Buffer.insert(m_Buffer.end(), pBytes, pBytes + bytes);

    m_Model.bufferViews.push_back(view);

    return static_cast<int>(m_Model.bufferViews.size()) - 1;
}

int CGLTFDocumentBuilder::AddAccessor(const void* pData, std::size_t count, std::size_t elementBytes, int componentType, int type, int target)
{
    tinygltf::Accessor accessor;
    accessor.bufferView    = AddBufferView(pData, count * elementBytes, target);
    accessor.componentType = componentType;
    accessor.count         = count;
    accessor.type          = type;

    m_Model.accessors.push_back(accessor);

    return static_cast<int>(m_Model.accessors.size()) - 1;
}

int CGLTFDocumentBuilder::AddVec3Accessor(const std::vector<GoldSrcRender::Vector3>& values, bool bBounds)
{
    static_assert(sizeof(GoldSrcRender::Vector3) == s_Vec3Components * sizeof(float), "Vector3 is three packed floats");

    const auto index    = AddAccessor(values.data(), values.size(), sizeof(GoldSrcRender::Vector3), TINYGLTF_COMPONENT_TYPE_FLOAT, TINYGLTF_TYPE_VEC3, TINYGLTF_TARGET_ARRAY_BUFFER);
    auto&      accessor = m_Model.accessors[index];

    if (bBounds && !values.empty())
    {
        auto mins = values.front();
        auto maxs = values.front();

        for (const auto& value : values)
        {
            mins = {std::min(mins.x, value.x), std::min(mins.y, value.y), std::min(mins.z, value.z)};
            maxs = {std::max(maxs.x, value.x), std::max(maxs.y, value.y), std::max(maxs.z, value.z)};
        }

        accessor.minValues = {mins.x, mins.y, mins.z};
        accessor.maxValues = {maxs.x, maxs.y, maxs.z};
    }

    return index;
}

int CGLTFDocumentBuilder::AddVec2Accessor(const std::vector<GoldSrcRender::Vector2>& values)
{
    static_assert(sizeof(GoldSrcRender::Vector2) == s_Vec2Components * sizeof(float), "Vector2 is two packed floats");

    return AddAccessor(values.data(), values.size(), sizeof(GoldSrcRender::Vector2), TINYGLTF_COMPONENT_TYPE_FLOAT, TINYGLTF_TYPE_VEC2, TINYGLTF_TARGET_ARRAY_BUFFER);
}

int CGLTFDocumentBuilder::AddIndexAccessor(const std::vector<std::uint32_t>& indices, std::uint32_t vertexCount)
{
    tinygltf::Accessor accessor;
    accessor.count = indices.size();
    accessor.type  = TINYGLTF_TYPE_SCALAR;

    if (vertexCount <= std::numeric_limits<std::uint16_t>::max())
    {
        std::vector<std::uint16_t> shortIndices(indices.begin(), indices.end());

        accessor.bufferView    = AddBufferView(shortIndices.data(), shortIndices.size() * sizeof(std::uint16_t), TINYGLTF_TARGET_ELEMENT_ARRAY_BUFFER);
        accessor.componentType = TINYGLTF_COMPONENT_TYPE_UNSIGNED_SHORT;
    }
    else
    {
        accessor.bufferView    = AddBufferView(indices.data(), indices.size() * sizeof(std::uint32_t), TINYGLTF_TARGET_ELEMENT_ARRAY_BUFFER);
        accessor.componentType = TINYGLTF_COMPONENT_TYPE_UNSIGNED_INT;
    }

    m_Model.accessors.push_back(accessor);

    return static_cast<int>(m_Model.accessors.size()) - 1;
}

//The extension that gives a texture a DDS image, with the PNG or JPEG image of its source for loaders without it.
constexpr char s_TextureDDSExtension[] = "MSFT_texture_dds";

//File name characters of external images: letters, digits, '-' and '_'; others become '_', so the name is also a
//valid relative URI.
static std::string MakeFileName(const std::string& name)
{
    std::string fileName;

    for (const auto c : name)
        fileName.push_back(std::isalnum(static_cast<unsigned char>(c)) || c == '-' ? c : '_');

    return fileName;
}

int CGLTFDocumentBuilder::AddExternalImage(tinygltf::Image&& image, const std::string& fileName, std::vector<std::uint8_t>&& bytes)
{
    OutputFile file;
    file.relativePath = m_ExternalImageDirectory + std::to_string(m_Model.images.size()) + fileName;
    file.bytes        = std::move(bytes);

    image.uri = file.relativePath;
    m_ExternalFiles.push_back(std::move(file));
    m_Model.images.push_back(std::move(image));

    return static_cast<int>(m_Model.images.size()) - 1;
}

int CGLTFDocumentBuilder::AddPNGImage(const std::string& name, std::vector<std::uint8_t>&& png)
{
    tinygltf::Image image;
    image.name = name;

    if (!m_bEmbedImages)
        return AddExternalImage(std::move(image), "_" + MakeFileName(name) + ".png", std::move(png));

    image.bufferView = AddBufferView(png.data(), png.size(), 0);
    image.mimeType   = "image/png";
    m_Model.images.push_back(std::move(image));

    return static_cast<int>(m_Model.images.size()) - 1;
}

int CGLTFDocumentBuilder::AddDDSImage(const std::string& name, std::vector<std::uint8_t>&& dds)
{
    tinygltf::Image image;
    image.name = name;

    return AddExternalImage(std::move(image), ".dds", std::move(dds));
}

int CGLTFDocumentBuilder::AddSampler(int magFilter, int minFilter, int wrapS, int wrapT)
{
    tinygltf::Sampler sampler;
    sampler.magFilter = magFilter;
    sampler.minFilter = minFilter;
    sampler.wrapS     = wrapS;
    sampler.wrapT     = wrapT;

    m_Model.samplers.push_back(sampler);

    return static_cast<int>(m_Model.samplers.size()) - 1;
}

int CGLTFDocumentBuilder::AddTexture(int image, int sampler, const std::string& name)
{
    tinygltf::Texture texture;
    texture.name    = name;
    texture.source  = image;
    texture.sampler = sampler;

    m_Model.textures.push_back(texture);

    return static_cast<int>(m_Model.textures.size()) - 1;
}

void CGLTFDocumentBuilder::SetTextureDDS(int texture, int ddsImage)
{
    tinygltf::Value::Object extension;
    extension["source"] = tinygltf::Value(ddsImage);

    m_Model.textures[static_cast<std::size_t>(texture)].extensions[s_TextureDDSExtension] = tinygltf::Value(std::move(extension));
    AddExtensionUsed(m_Model, s_TextureDDSExtension);
}

tinygltf::Value ToGLTFValue(const nlohmann::json& json)
{
    switch (json.type())
    {
        case nlohmann::json::value_t::boolean:
            return tinygltf::Value(json.get<bool>());

        case nlohmann::json::value_t::number_integer:
        case nlohmann::json::value_t::number_unsigned:
        {
            const auto value = json.get<double>();

            if (value >= std::numeric_limits<int>::min() && value <= std::numeric_limits<int>::max())
                return tinygltf::Value(static_cast<int>(value));

            return tinygltf::Value(value);
        }

        case nlohmann::json::value_t::number_float:
            return tinygltf::Value(json.get<double>());

        case nlohmann::json::value_t::string:
            return tinygltf::Value(json.get<std::string>());

        case nlohmann::json::value_t::array:
        {
            tinygltf::Value::Array array;
            array.reserve(json.size());

            for (const auto& element : json)
                array.push_back(ToGLTFValue(element));

            return tinygltf::Value(std::move(array));
        }

        case nlohmann::json::value_t::object:
        {
            tinygltf::Value::Object object;

            for (auto it = json.begin(); it != json.end(); ++it)
                object.emplace(it.key(), ToGLTFValue(it.value()));

            return tinygltf::Value(std::move(object));
        }

        default:
            return tinygltf::Value();
    }
}

void SetEmissiveStrength(tinygltf::Material& material, double strength)
{
    tinygltf::Value::Object extension;
    extension["emissiveStrength"]                  = tinygltf::Value(strength);
    material.extensions[EmissiveStrengthExtension] = tinygltf::Value(std::move(extension));
}

void DisableSpecularReflection(tinygltf::Material& material)
{
    tinygltf::Value::Object extension;
    extension["specularFactor"]            = tinygltf::Value(0.0);
    material.extensions[SpecularExtension] = tinygltf::Value(std::move(extension));
}

void AddExtensionUsed(tinygltf::Model& model, const std::string& extension)
{
    if (std::find(model.extensionsUsed.begin(), model.extensionsUsed.end(), extension) == model.extensionsUsed.end())
        model.extensionsUsed.push_back(extension);
}
} // namespace GoldSrcAssetConverter
