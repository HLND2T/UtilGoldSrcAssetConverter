#if !defined(SHADOW_PROXY_GLTF_H)
#    define SHADOW_PROXY_GLTF_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "ShadowProxyTriangleTree.h"
#    include "TinyGLTF.h"

#    include <array>
#    include <cstddef>
#    include <cstdint>
#    include <string>
#    include <vector>

//Reading of the glTF documents the shadow proxy tools take as files give them: the world model, whose casters they
//select, and a proxy edited by hand, which adopt checks. Nothing here trusts the document: lookups of extras that are
//not objects or arrays give a null value, and accessors that reach outside their buffers are refused.
namespace GoldSrcAssetConverter
{
//A node transform, column-major as glTF's matrix.
constexpr std::size_t MatrixElements = 16;

using Matrix4d = std::array<double, MatrixElements>;

constexpr Matrix4d IdentityMatrix4d = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

//The deepest scene a world model or a proxy may have, so that its traversal stays well within the stack; a converted
//map's is a few nodes deep.
constexpr std::size_t MaxSceneDepth = 256;

//The member szKey of an extras object, or element index of an extras array; a null value when there is none.
//tinygltf's Value::Get asserts that the value is an object or an array, which extras need not be (a node without
//extras has a null value).
const tinygltf::Value& GetExtrasMember(const tinygltf::Value& object, const char* szKey);
const tinygltf::Value& GetExtrasElement(const tinygltf::Value& array, std::size_t index);

//The float elements of the accessor index of type (TINYGLTF_TYPE_VEC2 or VEC3) and components components each,
//components after components. False when it is not one, is sparse or reaches outside its buffer view or buffer.
bool ReadFloatAccessor(const tinygltf::Model& model, int index, int type, std::size_t components, std::vector<float>& values);

//The indices of the accessor index: scalar unsigned bytes, shorts or ints, as ReadFloatAccessor reads them.
bool ReadIndexAccessor(const tinygltf::Model& model, int index, std::vector<std::uint32_t>& indices);

//The node's transform relative to its parent: its matrix, or translation * rotation * scale.
Matrix4d GetLocalMatrix(const tinygltf::Node& node);

Matrix4d MultiplyMatrices(const Matrix4d& a, const Matrix4d& b);

//The element of the matrix at column and row.
double GetMatrixElement(const Matrix4d& matrix, std::size_t column, std::size_t row);

Vector3d TransformPoint(const Matrix4d& matrix, float x, float y, float z);

//Whether the transform mirrors, turning counterclockwise triangles clockwise: its 3x3 part has a negative determinant.
bool IsMirroring(const Matrix4d& matrix);

//Whether a coordinate can be written to float accessors.
bool IsFloatCoordinate(double value);

//An image loader for tinygltf that loads nothing: the tools read geometry and material names only.
bool SkipImage(tinygltf::Image* pImage, const int imageIndex, std::string* pError, std::string* pWarning, int requestedWidth, int requestedHeight, const unsigned char* pBytes, int bytes, void* pUserData);
} // namespace GoldSrcAssetConverter

#endif
