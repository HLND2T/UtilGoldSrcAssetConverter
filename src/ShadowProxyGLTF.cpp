#include "ShadowProxyGLTF.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <climits>
#include <cmath>
#include <cstring>
#include <limits>

namespace GoldSrcAssetConverter
{
//The first element of a node matrix's translation column.
constexpr std::size_t s_TranslationColumn = (MatrixColumn - 1) * MatrixColumn;
constexpr std::size_t s_QuaternionSize    = 4;

//The components of a glTF rotation quaternion, x, y, z, w.
constexpr std::size_t s_QuaternionX = 0;
constexpr std::size_t s_QuaternionY = 1;
constexpr std::size_t s_QuaternionZ = 2;
constexpr std::size_t s_QuaternionW = 3;

//A GLB begins with its header, the magic "glTF", its version and its length, then its JSON chunk: the chunk's length,
//its type "JSON" and the text.
constexpr std::uint32_t s_GLBMagic             = 0x46546C67;
constexpr std::uint32_t s_GLBJSONChunkType     = 0x4E4F534A;
constexpr std::size_t   s_GLBHeaderBytes       = 12;
constexpr std::size_t   s_GLBChunkLengthOffset = s_GLBHeaderBytes;
constexpr std::size_t   s_GLBChunkTypeOffset   = s_GLBChunkLengthOffset + sizeof(std::uint32_t);
constexpr std::size_t   s_GLBJSONOffset        = s_GLBChunkTypeOffset + sizeof(std::uint32_t);

constexpr char s_DataURIPrefix[] = "data:";

//A URI's percent escape: '%' and two hexadecimal digits, the high one first.
constexpr char        s_PercentEscape          = '%';
constexpr std::size_t s_PercentEscapeDigits    = 2;
constexpr int         s_HexadecimalBase        = 16;
constexpr int         s_FirstHexadecimalLetter = 10;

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

bool LocateBufferView(const tinygltf::Model& model, int index, const std::uint8_t*& pData, std::size_t& byteLength)
{
    if (index < 0 || static_cast<std::size_t>(index) >= model.bufferViews.size())
        return false;

    const auto& view    = model.bufferViews[index];
    const bool  bBuffer = view.buffer >= 0 && static_cast<std::size_t>(view.buffer) < model.buffers.size();

    if (!bBuffer)
        return false;

    const auto& buffer = model.buffers[view.buffer].data;

    if (view.byteLength > buffer.size() || view.byteOffset > buffer.size() - view.byteLength)
        return false;

    pData      = buffer.data() + view.byteOffset;
    byteLength = view.byteLength;

    return true;
}

//The bytes of an accessor's elements, each elementBytes long, in the buffer of model: the first element's offset and
//the stride between elements. False when the accessor is sparse or reaches outside its buffer view or buffer.
static bool LocateAccessor(const tinygltf::Model& model, const tinygltf::Accessor& accessor, std::size_t elementBytes, const std::uint8_t*& pFirst, std::size_t& stride)
{
    const std::uint8_t* pView{};
    std::size_t         viewBytes{};

    if (accessor.sparse.isSparse || !LocateBufferView(model, accessor.bufferView, pView, viewBytes))
        return false;

    const auto& view = model.bufferViews[accessor.bufferView];
    stride           = view.byteStride ? view.byteStride : elementBytes;

    if (stride < elementBytes || accessor.byteOffset > viewBytes)
        return false;

    const auto available = viewBytes - accessor.byteOffset;

    if (accessor.count && (available < elementBytes || (accessor.count - 1) > (available - elementBytes) / stride))
        return false;

    pFirst = pView + accessor.byteOffset;

    return true;
}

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

    double scale[Vector3Components] = {1, 1, 1};

    if (node.scale.size() == Vector3Components)
        std::copy(node.scale.begin(), node.scale.end(), scale);

    //The rotation matrix of the unit quaternion, by columns.
    const double rotation[Vector3Components][Vector3Components] = {
        {1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)},
        {2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)},
        {2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)},
    };

    for (std::size_t column = 0; column < Vector3Components; ++column)
    {
        for (std::size_t row = 0; row < Vector3Components; ++row)
            matrix[column * MatrixColumn + row] = rotation[column][row] * scale[column];
    }

    if (node.translation.size() == Vector3Components)
    {
        for (std::size_t row = 0; row < Vector3Components; ++row)
            matrix[s_TranslationColumn + row] = node.translation[row];
    }

    return matrix;
}

Matrix4d MultiplyMatrices(const Matrix4d& a, const Matrix4d& b)
{
    Matrix4d product{};

    for (std::size_t column = 0; column < MatrixColumn; ++column)
    {
        for (std::size_t row = 0; row < MatrixColumn; ++row)
        {
            double sum{};

            for (std::size_t k = 0; k < MatrixColumn; ++k)
                sum += a[k * MatrixColumn + row] * b[column * MatrixColumn + k];

            product[column * MatrixColumn + row] = sum;
        }
    }

    return product;
}

double GetMatrixElement(const Matrix4d& matrix, std::size_t column, std::size_t row)
{
    return matrix[column * MatrixColumn + row];
}

Vector3d TransformPoint(const Matrix4d& matrix, float x, float y, float z)
{
    return TransformPoint(matrix, Vector3d{x, y, z});
}

Vector3d TransformPoint(const Matrix4d& matrix, const Vector3d& point)
{
    const auto Row = [&](std::size_t row) {
        return GetMatrixElement(matrix, AxisX, row) * point.x + GetMatrixElement(matrix, AxisY, row) * point.y + GetMatrixElement(matrix, AxisZ, row) * point.z + matrix[s_TranslationColumn + row];
    };

    return {Row(AxisX), Row(AxisY), Row(AxisZ)};
}

bool InvertAffineMatrix(const Matrix4d& matrix, Matrix4d& inverse)
{
    const auto At = [&matrix](std::size_t row, std::size_t column) {
        return GetMatrixElement(matrix, column, row);
    };

    //The cofactors of the 3x3 part, transposed: the adjugate, whose rows divided by the determinant are the inverse's.
    const double adjugate[Vector3Components][Vector3Components] = {
        {At(1, 1) * At(2, 2) - At(1, 2) * At(2, 1), At(0, 2) * At(2, 1) - At(0, 1) * At(2, 2), At(0, 1) * At(1, 2) - At(0, 2) * At(1, 1)},
        {At(1, 2) * At(2, 0) - At(1, 0) * At(2, 2), At(0, 0) * At(2, 2) - At(0, 2) * At(2, 0), At(0, 2) * At(1, 0) - At(0, 0) * At(1, 2)},
        {At(1, 0) * At(2, 1) - At(1, 1) * At(2, 0), At(0, 1) * At(2, 0) - At(0, 0) * At(2, 1), At(0, 0) * At(1, 1) - At(0, 1) * At(1, 0)},
    };

    const auto determinant = At(0, 0) * adjugate[0][0] + At(0, 1) * adjugate[1][0] + At(0, 2) * adjugate[2][0];

    if (!std::isfinite(determinant) || determinant == 0)
        return false;

    inverse = IdentityMatrix4d;

    //Written column-major, as GetMatrixElement reads it.
    for (std::size_t row = 0; row < Vector3Components; ++row)
    {
        for (std::size_t column = 0; column < Vector3Components; ++column)
            inverse[column * MatrixColumn + row] = adjugate[row][column] / determinant;
    }

    //The inverse undoes the translation after the rotation and scale: -inverse3x3 * translation.
    const auto translation = TransformPoint(inverse, Vector3d{matrix[s_TranslationColumn + AxisX], matrix[s_TranslationColumn + AxisY], matrix[s_TranslationColumn + AxisZ]});

    inverse[s_TranslationColumn + AxisX] = -translation.x;
    inverse[s_TranslationColumn + AxisY] = -translation.y;
    inverse[s_TranslationColumn + AxisZ] = -translation.z;

    return true;
}

bool IsMirroring(const Matrix4d& matrix)
{
    const Vector3d x{GetMatrixElement(matrix, AxisX, AxisX), GetMatrixElement(matrix, AxisX, AxisY), GetMatrixElement(matrix, AxisX, AxisZ)};
    const Vector3d y{GetMatrixElement(matrix, AxisY, AxisX), GetMatrixElement(matrix, AxisY, AxisY), GetMatrixElement(matrix, AxisY, AxisZ)};
    const Vector3d z{GetMatrixElement(matrix, AxisZ, AxisX), GetMatrixElement(matrix, AxisZ, AxisY), GetMatrixElement(matrix, AxisZ, AxisZ)};

    return Dot(Cross(x, y), z) < 0;
}

bool IsFloatCoordinate(double value)
{
    return std::isfinite(value) && std::abs(value) <= std::numeric_limits<float>::max();
}

bool SkipImage(tinygltf::Image*, const int, std::string*, std::string*, int, int, const unsigned char*, int, void*)
{
    return true;
}

bool IsDataURI(std::string_view uri)
{
    return uri.compare(0, sizeof(s_DataURIPrefix) - 1, s_DataURIPrefix) == 0;
}

//The value of a hexadecimal digit, -1 for a character that is not one.
static int GetHexadecimalDigit(char digit)
{
    if (digit >= '0' && digit <= '9')
        return digit - '0';

    const auto letter = static_cast<char>(std::tolower(static_cast<unsigned char>(digit)));

    return letter >= 'a' && letter <= 'f' ? letter - 'a' + s_FirstHexadecimalLetter : -1;
}

bool DecodeURIPath(std::string_view uri, std::string& path)
{
    path.clear();

    for (std::size_t i = 0; i < uri.size(); ++i)
    {
        if (uri[i] != s_PercentEscape)
        {
            path += uri[i];
            continue;
        }

        if (uri.size() - i <= s_PercentEscapeDigits)
            return false;

        const auto high = GetHexadecimalDigit(uri[i + 1]);
        const auto low  = GetHexadecimalDigit(uri[i + s_PercentEscapeDigits]);

        if (high < 0 || low < 0 || (!high && !low))
            return false;

        path += static_cast<char>(high * s_HexadecimalBase + low);
        i += s_PercentEscapeDigits;
    }

    return true;
}

//DecodeURIPath as tinygltf's URI decoder.
static bool DecodeGLTFURI(const std::string& uri, std::string* pPath, void*)
{
    return DecodeURIPath(uri, *pPath);
}

static std::uint32_t ReadUInt32(const std::uint8_t* pBytes)
{
    std::uint32_t value{};
    std::memcpy(&value, pBytes, sizeof(value));

    return value;
}

bool IsGLB(const std::vector<std::uint8_t>& file)
{
    return file.size() >= s_GLBHeaderBytes && ReadUInt32(file.data()) == s_GLBMagic;
}

std::string_view GetGLTFJSON(const std::vector<std::uint8_t>& file)
{
    const auto* pText = reinterpret_cast<const char*>(file.data());

    if (!IsGLB(file))
        return {pText, file.size()};

    if (file.size() < s_GLBJSONOffset || ReadUInt32(file.data() + s_GLBChunkTypeOffset) != s_GLBJSONChunkType)
        return {};

    const auto length = ReadUInt32(file.data() + s_GLBChunkLengthOffset);

    return length <= file.size() - s_GLBJSONOffset ? std::string_view(pText + s_GLBJSONOffset, length) : std::string_view{};
}

//tinygltf's file callbacks over ExternalFiles: the paths it asks for are found there, and nowhere else.
static bool ExternalFileExists(const std::string& path, void* pUserData)
{
    return static_cast<const ExternalFiles*>(pUserData)->count(path) != 0;
}

static std::string ExpandExternalFilePath(const std::string& path, void*)
{
    return path;
}

static bool ReadExternalFile(std::vector<unsigned char>* pBytes, std::string* pError, const std::string& path, void* pUserData)
{
    const auto* pFiles = static_cast<const ExternalFiles*>(pUserData);
    const auto  file   = pFiles->find(path);

    if (file == pFiles->end())
    {
        *pError = "not in the package";
        return false;
    }

    pBytes->assign(file->second.begin(), file->second.end());

    return true;
}

//Nothing is written while a document is read, but tinygltf refuses all callbacks, and reads from the disk instead, when one
//of them is missing.
static bool RefuseExternalFileWrite(std::string* pError, const std::string&, const std::vector<unsigned char>&, void*)
{
    *pError = "the package is only read";
    return false;
}

//Whether tinygltf kept every primitive of the document's meshes: it leaves out one it cannot parse and still loads.
static bool HasEveryPrimitive(const std::vector<std::uint8_t>& file, const tinygltf::Model& model)
{
    const auto json     = GetGLTFJSON(file);
    const auto document = nlohmann::json::parse(json.begin(), json.end(), nullptr, false);

    if (!document.is_object())
        return false;

    const auto meshes = document.find("meshes");

    if (meshes == document.end())
        return model.meshes.empty();

    if (!meshes->is_array() || meshes->size() != model.meshes.size())
        return false;

    for (std::size_t i = 0; i < model.meshes.size(); ++i)
    {
        const auto& mesh       = (*meshes)[i];
        const auto  primitives = mesh.is_object() ? mesh.find("primitives") : mesh.end();

        if (!mesh.is_object() || primitives == mesh.end() || !primitives->is_array() || primitives->size() != model.meshes[i].primitives.size())
            return false;
    }

    return true;
}

bool LoadGLTFDocument(const std::vector<std::uint8_t>& file, const std::string& baseDirectory, const ExternalFiles& externalFiles, tinygltf::Model& model, std::string& error)
{
    if (file.size() > std::numeric_limits<unsigned int>::max())
    {
        error = "it is too large for tinygltf";
        return false;
    }

    tinygltf::TinyGLTF    loader;
    tinygltf::FsCallbacks files{};
    files.FileExists     = ExternalFileExists;
    files.ExpandFilePath = ExpandExternalFilePath;
    files.ReadWholeFile  = ReadExternalFile;
    files.WriteWholeFile = RefuseExternalFileWrite;
    files.user_data      = const_cast<ExternalFiles*>(&externalFiles);
    loader.SetFsCallbacks(files);
    loader.SetURICallbacks({nullptr, DecodeGLTFURI, nullptr});
    loader.SetImageLoader(SkipImage, nullptr);

    std::string warning;
    const auto  bytes   = static_cast<unsigned int>(file.size());
    const bool  bLoaded = IsGLB(file) ? loader.LoadBinaryFromMemory(&model, &error, &warning, file.data(), bytes, baseDirectory) : loader.LoadASCIIFromString(&model, &error, &warning, reinterpret_cast<const char*>(file.data()), bytes, baseDirectory);

    if (!bLoaded)
    {
        if (error.empty())
            error = "tinygltf cannot read it";

        return false;
    }

    if (!HasEveryPrimitive(file, model))
    {
        error = "tinygltf cannot parse one of its primitives";
        return false;
    }

    return true;
}
} // namespace GoldSrcAssetConverter
