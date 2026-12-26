#if !defined(GLTF_DOCUMENT_BUILDER_H)
#    define GLTF_DOCUMENT_BUILDER_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "IUtilGoldSrcAssetConverter.h"
#    include "TinyGLTF.h"

#    include <nlohmann/json.hpp>

#    include <cstdint>
#    include <string>
#    include <vector>

//Builds a glTF 2.0 document with a single binary buffer and writes it as .glb or .gltf through tinygltf. Every buffer
//view starts on a 4-byte boundary, which every accessor component type of the document needs.
namespace GoldSrcAssetConverter
{
//A file written next to the asset, such as an external image.
struct OutputFile
{
    std::string               relativePath;
    std::vector<std::uint8_t> bytes;
};

class CGLTFDocumentBuilder
{
public:
    //PNG images are stored in the buffer when bEmbedImages, otherwise as external files. The paths of external files
    //start with externalImageDirectory.
    CGLTFDocumentBuilder(bool bEmbedImages, const std::string& externalImageDirectory);

    tinygltf::Model& GetModel()
    {
        return m_Model;
    }

    //Appends bytes to the buffer as a new buffer view; target is TINYGLTF_TARGET_* or 0.
    int AddBufferView(const void* pData, std::size_t bytes, int target);

    //An accessor of count elements of type (TINYGLTF_TYPE_*), each elementBytes bytes of componentType
    //(TINYGLTF_COMPONENT_TYPE_*), packed at pData, over a new buffer view; target is TINYGLTF_TARGET_* or 0.
    int AddAccessor(const void* pData, std::size_t count, std::size_t elementBytes, int componentType, int type, int target);

    //Accessors over new buffer views. Positions get the min and max the specification requires.
    int AddVec3Accessor(const std::vector<GoldSrcRender::Vector3>& values, bool bBounds);
    int AddVec2Accessor(const std::vector<GoldSrcRender::Vector2>& values);

    //Indices as unsigned short when every index fits, otherwise unsigned int.
    int AddIndexAccessor(const std::vector<std::uint32_t>& indices, std::uint32_t vertexCount);

    //A PNG image, embedded or external.
    int AddPNGImage(const std::string& name, std::vector<std::uint8_t>&& png);

    //A DDS image, always external: GLB viewers without the extension that names it (see SetTextureDDS) need not read it.
    //Its file is named after its index alone: packages are cached in deep directories, where the names of studio
    //textures could pass the length Windows allows a path.
    int AddDDSImage(const std::string& name, std::vector<std::uint8_t>&& dds);

    int AddSampler(int magFilter, int minFilter, int wrapS, int wrapT);
    int AddTexture(int image, int sampler, const std::string& name);

    //Gives texture the DDS image ddsImage (MSFT_texture_dds), which loaders with the extension use instead of its own.
    void SetTextureDDS(int texture, int ddsImage);

    std::uint64_t GetBufferBytes() const
    {
        return m_Buffer.size();
    }

    std::vector<OutputFile>& GetExternalFiles()
    {
        return m_ExternalFiles;
    }

    //Moves the buffer into the document and serializes it. The builder cannot be used afterwards.
    bool Write(OutputFormat format, std::vector<std::uint8_t>& file, std::string& error);

private:
    //Adds image as an external file of bytes, named after its index followed by fileName.
    int AddExternalImage(tinygltf::Image&& image, const std::string& fileName, std::vector<std::uint8_t>&& bytes);

    tinygltf::Model           m_Model;
    std::vector<std::uint8_t> m_Buffer;
    std::vector<OutputFile>   m_ExternalFiles;
    bool                      m_bEmbedImages{};
    std::string               m_ExternalImageDirectory;
};

//The same JSON value as tinygltf::Value, for extras. Numbers that fit an int stay integers.
tinygltf::Value ToGLTFValue(const nlohmann::json& json);

constexpr char EmissiveStrengthExtension[] = "KHR_materials_emissive_strength";

//The extension that gives a material's closed mesh a medium (a BSP water volume's material).
constexpr char VolumeExtension[] = "KHR_materials_volume";

//Stores the multiplier separately so the core emissive factor stays in [0, 1].
void SetEmissiveStrength(tinygltf::Material& material, double strength);

//The extension that scales the specular reflection of a material's nonmetal part.
constexpr char SpecularExtension[] = "KHR_materials_specular";

//Leaves material the diffuse reflection alone, as GoldSrc lights surfaces: roughness 1 only spreads the 4% of light that
//a glTF nonmetal reflects specularly, which veils dark textures in gray.
void DisableSpecularReflection(tinygltf::Material& material);

//Lists extension in the document's extensionsUsed, unless it is there.
void AddExtensionUsed(tinygltf::Model& model, const std::string& extension);

//Checks the container of a .glb file: header, chunk types, lengths and alignment. False with a reason otherwise.
bool ValidateGLBContainer(const std::vector<std::uint8_t>& file, std::string& error);
} // namespace GoldSrcAssetConverter

#endif
