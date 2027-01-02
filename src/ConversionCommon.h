#if !defined(CONVERSION_COMMON_H)
#    define CONVERSION_COMMON_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "IUtilGoldSrcAssetConverter.h"

#    include <algorithm>
#    include <array>
#    include <cmath>
#    include <cstddef>
#    include <cstdint>
#    include <cstring>
#    include <string>
#    include <string_view>
#    include <vector>

//What the BSP and studio model conversions share: diagnostics, request strings, summaries and the keys of options.
namespace GoldSrcAssetConverter
{
//The generator named by every converted asset.
constexpr char GeneratorName[] = "UtilGoldSrcAssetConverter";
//Separators of game paths: the converter writes and asks for '/', and reads a backslash as it, as Windows paths use it.
//Separators of game paths: the converter writes and asks for '/', and reads '\\' as it too, as Windows paths use it.
constexpr char PathSeparator        = '/';
constexpr char WindowsPathSeparator = '\\';

//Bytes after the first of a UTF-8 character are 10xxxxxx.
constexpr unsigned char UTF8ContinuationMask = 0xC0;
constexpr unsigned char UTF8ContinuationBits = 0x80;

//The sRGB transfer functions for one normalized color channel, decoding to linear and encoding back. Alpha is always
//linear.
inline double SRGBToLinear(double value)
{
    return value <= 0.04045 ? value / 12.92 : std::pow((value + 0.055) / 1.055, 2.4);
}

inline double LinearToSRGB(double value)
{
    return value <= 0.0031308 ? value * 12.92 : 1.055 * std::pow(value, 1.0 / 2.4) - 0.055;
}

//text with its ASCII letters in lower case, as texture names compare.
std::string ToLowerASCII(std::string_view text);

//Channels of an RGB color.
constexpr std::size_t RGBChannels = 3;

//The average linear RGB of RGBA8 texels (GoldSrcRender::RGBABytes each) in sRGB, alpha left out; black for no texels.
std::array<double, RGBChannels> AverageLinearColor(const std::vector<std::uint8_t>& texels);

//The average RGB of RGBA8 texels (GoldSrcRender::RGBABytes each) as they are stored, each component in [0, 1], alpha left
//out; black for no texels.
std::array<double, RGBChannels> AverageColor(const std::vector<std::uint8_t>& texels);

//Counts the diagnostics of a conversion and forwards each to the request's sink, which may be null.
class CConversionDiagnostics
{
public:
    explicit CConversionDiagnostics(IDiagnosticSink* pSink) :
        m_pSink(pSink)
    {
    }

    void Report(DiagnosticSeverity severity, DiagnosticCode code, const std::string& message);

    std::uint32_t GetCount() const
    {
        return m_Count;
    }

private:
    IDiagnosticSink* m_pSink{};
    std::uint32_t    m_Count{};
};

//Copies as much of source as szDestination holds with its terminator, without cutting a UTF-8 character.
template <std::size_t Capacity>
void CopyTruncatedString(char (&szDestination)[Capacity], std::string_view source)
{
    static_assert(Capacity > 0);

    auto length = std::min(source.size(), Capacity - 1);

    while (length && length < source.size() && (static_cast<unsigned char>(source[length]) & UTF8ContinuationMask) == UTF8ContinuationBits)
        --length;

    std::memcpy(szDestination, source.data(), length);
    szDestination[length] = '\0';
}

//Sets the error of a conversion summary. Does not allocate, so that the exception handlers of the conversions can
//report with it.
template <typename Summary>
void Fail(Summary& summary, ConversionError error, std::string_view message)
{
    summary.error = error;
    CopyTruncatedString(summary.szErrorMessage, message);
}

//A request string may be null; otherwise it must end within maxLength bytes. No byte past the limit is read.
bool ValidRequestString(const char* szString, std::uint32_t maxLength = MaxConversionStringLength);

//The SHA-256 of bytes bytes at pData, as lowercase hexadecimal digits.
std::string HashBytes(const void* pData, std::size_t bytes);

//The bits of value as eight hexadecimal digits, so that an options key tells apart every float value.
std::string MakeFloatBitsKey(float value);

//The double of the shortest decimal that reads back as value, for a JSON value that shows as written by hand: 0.18 for
//0.18f instead of 0.18000000715255737, which a reader of a float still takes for 0.18f.
double ToShortestDecimal(float value);

//Whether path is longer than extension and ends with it, whatever the case of their ASCII letters.
bool HasExtensionIgnoringCase(std::string_view path, std::string_view extension);

//Whether a and b are the same text but for the case of ASCII letters.
bool EqualsIgnoringASCIICase(std::string_view a, std::string_view b);

//UTF-8 text for JSON: the bytes themselves when they are UTF-8, otherwise each byte decoded as Latin-1 (U+0000 to
//U+00FF, reversible) with bLatin1 set.
std::string MakeJSONString(const std::string& bytes, bool& bLatin1);
} // namespace GoldSrcAssetConverter

#endif
