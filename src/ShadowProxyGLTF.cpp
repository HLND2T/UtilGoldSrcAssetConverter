#include "ShadowProxyGLTF.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstring>
#include <limits>

namespace GoldSrcAssetConverter
{
constexpr std::size_t s_MatrixColumn      = 4;
constexpr std::size_t s_TranslationColumn = 12;
constexpr std::size_t s_Vector3Components = 3;
constexpr std::size_t s_QuaternionSize    = 4;

//The components of a glTF rotation quaternion, x, y, z, w.
constexpr std::size_t s_QuaternionX = 0;
constexpr std::size_t s_QuaternionY = 1;
constexpr std::size_t s_QuaternionZ = 2;
constexpr std::size_t s_QuaternionW = 3;

//The axes x, y and z: the components of a vector, and the rows of a column of a node matrix.
constexpr std::size_t s_AxisX = 0;
constexpr std::size_t s_AxisY = 1;
constexpr std::size_t s_AxisZ = 2;

//What a lookup in extras gives when the object or the array has no such member.
static const tinygltf::Value s_NullValue;

const tinygltf::Value& GetExtrasMember(const tinygltf::Value& object, const char* szKey)
{
    return object.IsObject() ? object.Get(szKey) : s_NullValue;
}

const tinygltf::Value& GetExtrasElement(const tinygltf::Value& array, std::size_t index)
{
    return array.IsArray() ? array.Get(index) : s_NullValue;
}

//The bytes of an accessor's elements, each elementBytes long, in the buffer of model: the first element's offset and
//the stride between elements. False when the accessor is sparse or reaches outside its buffer view or buffer.
static bool LocateAccessor(const tinygltf::Model& model, const tinygltf::Accessor& accessor, std::size_t elementBytes, const std::uint8_t*& pFirst, std::size_t& stride)
{
    const bool bView = accessor.bufferView >= 0 && static_cast<std::size_t>(accessor.bufferView) < model.bufferViews.size();

    if (accessor.sparse.isSparse || !bView)
        return false;

    const auto& view    = model.bufferViews[accessor.bufferView];
    const bool  bBuffer = view.buffer >= 0 && static_cast<std::size_t>(view.buffer) < model.buffers.size();

    if (!bBuffer)
        return false;

    const auto& buffer = model.buffers[view.buffer].data;
    stride             = view.byteStride ? view.byteStride : elementBytes;

    const bool bViewInBuffer = view.byteLength <= buffer.size() && view.byteOffset <= buffer.size() - view.byteLength;

    if (!bViewInBuffer || stride < elementBytes || accessor.byteOffset > view.byteLength)
        return false;

    const auto available = view.byteLength - accessor.byteOffset;

    if (accessor.count && (available < elementBytes || (accessor.count - 1) > (available - elementBytes) / stride))
        return false;

    pFirst = buffer.data() + view.byteOffset + accessor.byteOffset;

    return true;
}

//The float elements of the accessor index of type (TINYGLTF_TYPE_VEC2 or VEC3), components after components.
bool ReadFloatAccessor(const tinygltf::Model& model, int index, int type, std::size_t components, std::vector<float>& values)
{
    if (index < 0 || static_cast<std::size_t>(index) >= model.accessors.size())
        return false;

    const auto& accessor = model.accessors[index];

    if (accessor.type != type || accessor.componentType != TINYGLTF_COMPONENT_TYPE_FLOAT)
        return false;

    const auto          elementBytes = components * sizeof(float);
    const std::uint8_t* pFirst{};
    std::size_t         stride{};

    if (!LocateAccessor(model, accessor, elementBytes, pFirst, stride))
        return false;

    values.resize(accessor.count * components);

    for (std::size_t i = 0; i < accessor.count; ++i)
        std::memcpy(&values[i * components], pFirst + i * stride, elementBytes);

    return true;
}

//The indices of the accessor index: unsigned bytes, shorts or ints.
bool ReadIndexAccessor(const tinygltf::Model& model, int index, std::vector<std::uint32_t>& indices)
{
    if (index < 0 || static_cast<std::size_t>(index) >= model.accessors.size())
        return false;

    const auto& accessor = model.accessors[index];
    std::size_t elementBytes{};

    switch (accessor.componentType)
    {
        case TINYGLTF_COMPONENT_TYPE_UNSIGNED_BYTE:
            elementBytes = sizeof(std::uint8_t);
            break;
        case TINYGLTF_COMPONENT_TYPE_UNSIGNED_SHORT:
            elementBytes = sizeof(std::uint16_t);
            break;
        case TINYGLTF_COMPONENT_TYPE_UNSIGNED_INT:
            elementBytes = sizeof(std::uint32_t);
            break;
        default:
            return false;
    }

    const std::uint8_t* pFirst{};
    std::size_t         stride{};

    if (accessor.type != TINYGLTF_TYPE_SCALAR || !LocateAccessor(model, accessor, elementBytes, pFirst, stride))
        return false;

    indices.resize(accessor.count);

    for (std::size_t i = 0; i < accessor.count; ++i)
    {
        std::uint32_t value{};

        for (std::size_t byte = 0; byte < elementBytes; ++byte)
            value |= static_cast<std::uint32_t>(pFirst[i * stride + byte]) << (byte * CHAR_BIT);

        indices[i] = value;
    }

    return true;
}

//The node's transform relative to its parent: its matrix, or translation * rotation * scale.
Matrix4d GetLocalMatrix(const tinygltf::Node& node)
{
    Matrix4d matrix = IdentityMatrix4d;

    if (node.matrix.size() == MatrixElements)
    {
        std::copy(node.matrix.begin(), node.matrix.end(), matrix.begin());
        return matrix;
    }

    double x{};
    double y{};
    double z{};
    double w{1};

    if (node.rotation.size() == s_QuaternionSize)
    {
        x = node.rotation[s_QuaternionX];
        y = node.rotation[s_QuaternionY];
        z = node.rotation[s_QuaternionZ];
        w = node.rotation[s_QuaternionW];
    }

    double scale[s_Vector3Components] = {1, 1, 1};

    if (node.scale.size() == s_Vector3Components)
        std::copy(node.scale.begin(), node.scale.end(), scale);

    //The rotation matrix of the unit quaternion, by columns.
    const double rotation[s_Vector3Components][s_Vector3Components] = {
        {1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)},
        {2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)},
        {2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)},
    };

    for (std::size_t column = 0; column < s_Vector3Components; ++column)
    {
        for (std::size_t row = 0; row < s_Vector3Components; ++row)
            matrix[column * s_MatrixColumn + row] = rotation[column][row] * scale[column];
    }

    if (node.translation.size() == s_Vector3Components)
    {
        for (std::size_t row = 0; row < s_Vector3Components; ++row)
            matrix[s_TranslationColumn + row] = node.translation[row];
    }

    return matrix;
}

Matrix4d MultiplyMatrices(const Matrix4d& a, const Matrix4d& b)
{
    Matrix4d product{};

    for (std::size_t column = 0; column < s_MatrixColumn; ++column)
    {
        for (std::size_t row = 0; row < s_MatrixColumn; ++row)
        {
            double sum{};

            for (std::size_t k = 0; k < s_MatrixColumn; ++k)
                sum += a[k * s_MatrixColumn + row] * b[column * s_MatrixColumn + k];

            product[column * s_MatrixColumn + row] = sum;
        }
    }

    return product;
}

//The element of the matrix at column and row.
double GetMatrixElement(const Matrix4d& matrix, std::size_t column, std::size_t row)
{
    return matrix[column * s_MatrixColumn + row];
}

Vector3d TransformPoint(const Matrix4d& matrix, float x, float y, float z)
{
    const auto Row = [&](std::size_t row) {
        return GetMatrixElement(matrix, s_AxisX, row) * x + GetMatrixElement(matrix, s_AxisY, row) * y + GetMatrixElement(matrix, s_AxisZ, row) * z + matrix[s_TranslationColumn + row];
    };

    return {Row(s_AxisX), Row(s_AxisY), Row(s_AxisZ)};
}

//Whether the transform mirrors, turning counterclockwise triangles clockwise: its 3x3 part has a negative determinant.
bool IsMirroring(const Matrix4d& matrix)
{
    const Vector3d x{GetMatrixElement(matrix, s_AxisX, s_AxisX), GetMatrixElement(matrix, s_AxisX, s_AxisY), GetMatrixElement(matrix, s_AxisX, s_AxisZ)};
    const Vector3d y{GetMatrixElement(matrix, s_AxisY, s_AxisX), GetMatrixElement(matrix, s_AxisY, s_AxisY), GetMatrixElement(matrix, s_AxisY, s_AxisZ)};
    const Vector3d z{GetMatrixElement(matrix, s_AxisZ, s_AxisX), GetMatrixElement(matrix, s_AxisZ, s_AxisY), GetMatrixElement(matrix, s_AxisZ, s_AxisZ)};

    return Dot(Cross(x, y), z) < 0;
}

//Whether a coordinate can be written to the proxy's float accessors.
bool IsFloatCoordinate(double value)
{
    return std::isfinite(value) && std::abs(value) <= std::numeric_limits<float>::max();
}

bool SkipImage(tinygltf::Image*, const int, std::string*, std::string*, int, int, const unsigned char*, int, void*)
{
    return true;
}
} // namespace GoldSrcAssetConverter
