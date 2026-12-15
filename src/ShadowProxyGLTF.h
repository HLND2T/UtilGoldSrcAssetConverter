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
#    include <map>
#    include <string>
#    include <string_view>
#    include <vector>

//Reads the glTF documents the shadow proxy tools take from files: the world model, whose casters they select, and a
//proxy edited by hand, which adopt checks. Nothing here trusts the document: lookups of extras that are not objects or
//arrays give a null value, accessors that reach outside their buffers are refused, and a document is read from the
//files it is given only.
namespace GoldSrcAssetConverter
{
//The components of glTF's VEC2 and VEC3 elements, and the corners of a triangle.
constexpr std::size_t Vector2Components   = 2;
constexpr std::size_t Vector3Components   = 3;
constexpr std::size_t TriangleCornerCount = 3;

//The axes x, y and z: the components of a vector, and the columns and rows of a node matrix.
constexpr std::size_t AxisX = 0;
constexpr std::size_t AxisY = 1;
constexpr std::size_t AxisZ = 2;

//A node transform, column-major as glTF's matrix: MatrixColumn elements by column.
constexpr std::size_t MatrixColumn   = 4;
constexpr std::size_t MatrixElements = MatrixColumn * MatrixColumn;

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

//The bytes of the buffer view index of model. False when it has no such view or the view reaches outside its buffer.
bool LocateBufferView(const tinygltf::Model& model, int index, const std::uint8_t*& pData, std::size_t& byteLength);

//The float elements of the accessor index, components per element, one element after the other; type is the accessor
//type it must have (TINYGLTF_TYPE_VEC2 or VEC3). False when it is not one, is sparse or reaches outside its buffer
//view or buffer.
bool ReadFloatAccessor(const tinygltf::Model& model, int index, int type, std::size_t components, std::vector<float>& values);

//The indices of the accessor index: scalar unsigned bytes, shorts or ints, as ReadFloatAccessor reads them.
bool ReadIndexAccessor(const tinygltf::Model& model, int index, std::vector<std::uint32_t>& indices);

//The node's transform relative to its parent: its matrix, or translation * rotation * scale.
Matrix4d GetLocalMatrix(const tinygltf::Node& node);

//The transform a * b: b applied first.
Matrix4d MultiplyMatrices(const Matrix4d& a, const Matrix4d& b);

//The element of the matrix at column and row.
double GetMatrixElement(const Matrix4d& matrix, std::size_t column, std::size_t row);

//The point (x, y, z) transformed by the matrix, in double precision.
Vector3d TransformPoint(const Matrix4d& matrix, float x, float y, float z);

//The point transformed by the matrix.
Vector3d TransformPoint(const Matrix4d& matrix, const Vector3d& point);

//The inverse of an affine transform, whose last row is (0, 0, 0, 1). False when its 3x3 part cannot be inverted.
bool InvertAffineMatrix(const Matrix4d& matrix, Matrix4d& inverse);

//Whether the transform mirrors, turning counterclockwise triangles clockwise: its 3x3 part has a negative determinant.
bool IsMirroring(const Matrix4d& matrix);

//Whether a coordinate can be written to float accessors.
bool IsFloatCoordinate(double value);

//An image loader for tinygltf that loads nothing: the tools read geometry and material names only.
bool SkipImage(tinygltf::Image* pImage, const int imageIndex, std::string* pError, std::string* pWarning, int requestedWidth, int requestedHeight, const unsigned char* pBytes, int bytes, void* pUserData);

//Whether a glTF URI holds its data rather than naming a file.
bool IsDataURI(std::string_view uri);

//The relative path a glTF URI names: its percent escapes decoded, nothing else changed ('+' stays '+'). False for an
//escape that is not two hexadecimal digits, or one that gives a null character.
bool DecodeURIPath(std::string_view uri, std::string& path);

//Whether the file is a GLB rather than a .gltf, by its magic.
bool IsGLB(const std::vector<std::uint8_t>& file);

//The JSON text of a glTF document: a .gltf's whole file, a GLB's first chunk. Empty when a GLB has none.
std::string_view GetGLTFJSON(const std::vector<std::uint8_t>& file);

//The files a document may reference, by the path tinygltf asks for: the document's directory joined to the decoded
//URI. Nothing else is read.
using ExternalFiles = std::map<std::string, std::vector<std::uint8_t>>;

//Loads a GLB or a .gltf, by its magic, without its images, reading the files it references from externalFiles under
//baseDirectory. False with the reason when tinygltf cannot read it, or drops one of its primitives as it does with
//one it cannot parse.
bool LoadGLTFDocument(const std::vector<std::uint8_t>& file, const std::string& baseDirectory, const ExternalFiles& externalFiles, tinygltf::Model& model, std::string& error);
} // namespace GoldSrcAssetConverter

#endif
