#include "ConversionCommon.h"
#include "SHA256.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cstdio>
#include <cstdlib>
#include <system_error>

namespace GoldSrcAssetConverter
{
//UTF-8 lead bytes and the continuation bytes that follow them (RFC 3629).
constexpr unsigned char s_ASCIILimit          = 0x80;
constexpr unsigned char s_ContinuationMask    = 0xC0;
constexpr unsigned char s_ContinuationPattern = 0x80;
constexpr unsigned char s_TwoBytePattern      = 0xC0;
constexpr unsigned char s_TwoByteMask         = 0xE0;
constexpr unsigned char s_TwoByteMin          = 0xC2;
constexpr unsigned char s_ThreeBytePattern    = 0xE0;
constexpr unsigned char s_ThreeByteMask       = 0xF0;
constexpr unsigned char s_FourBytePattern     = 0xF0;
constexpr unsigned char s_FourByteMask        = 0xF8;
constexpr unsigned char s_FourByteMax         = 0xF4;
constexpr unsigned char s_Latin1LeadBase      = 0xC0;
constexpr unsigned char s_Latin1PayloadBits   = 6;
constexpr unsigned char s_Latin1PayloadMask   = 0x3F;

//Overlong three-byte sequences (E0 followed by less than A0) and surrogates (ED followed by A0 or more) are invalid,
//as are four-byte sequences beyond U+10FFFF (F4 followed by 90 or more) or overlong (F0 followed by less than 90).
constexpr unsigned char s_ThreeByteOverlongLead = 0xE0;
constexpr unsigned char s_SurrogateLead         = 0xED;
constexpr unsigned char s_SecondByteBoundary    = 0xA0;
constexpr unsigned char s_FourByteOverlongLead  = 0xF0;
constexpr unsigned char s_FourByteBoundary      = 0x90;

static bool IsUTF8(const std::string& bytes)
{
    for (std::size_t i = 0; i < bytes.size();)
    {
        const auto lead = static_cast<unsigned char>(bytes[i]);

        std::size_t length{};

        if (lead < s_ASCIILimit)
            length = 1;
        else if ((lead & s_TwoByteMask) == s_TwoBytePattern && lead >= s_TwoByteMin)
            length = 2;
        else if ((lead & s_ThreeByteMask) == s_ThreeBytePattern)
            length = 3;
        else if ((lead & s_FourByteMask) == s_FourBytePattern && lead <= s_FourByteMax)
            length = 4;
        else
            return false;

        if (bytes.size() - i < length)
            return false;

        for (std::size_t j = 1; j < length; ++j)
        {
            if ((static_cast<unsigned char>(bytes[i + j]) & s_ContinuationMask) != s_ContinuationPattern)
                return false;
        }

        if (length > 1)
        {
            const auto second = static_cast<unsigned char>(bytes[i + 1]);

            if ((lead == s_ThreeByteOverlongLead && second < s_SecondByteBoundary) || (lead == s_SurrogateLead && second >= s_SecondByteBoundary) ||
                (lead == s_FourByteOverlongLead && second < s_FourByteBoundary) || (lead == s_FourByteMax && second >= s_FourByteBoundary))
                return false;
        }

        i += length;
    }

    return true;
}

std::string MakeJSONString(const std::string& bytes, bool& bLatin1)
{
    bLatin1 = !IsUTF8(bytes);

    if (!bLatin1)
        return bytes;

    std::string text;

    for (const auto c : bytes)
    {
        const auto value = static_cast<unsigned char>(c);

        if (value < s_ASCIILimit)
            text.push_back(c);
        else
        {
            text.push_back(static_cast<char>(s_Latin1LeadBase | (value >> s_Latin1PayloadBits)));
            text.push_back(static_cast<char>(s_ContinuationPattern | (value & s_Latin1PayloadMask)));
        }
    }

    return text;
}

void CConversionDiagnostics::Report(DiagnosticSeverity severity, DiagnosticCode code, const std::string& message)
{
    ++m_Count;

    if (!m_pSink)
        return;

    DiagnosticView diagnostic;
    diagnostic.severity  = severity;
    diagnostic.code      = code;
    diagnostic.szMessage = message.c_str();

    m_pSink->OnDiagnostic(diagnostic);
}

std::array<double, RGBChannels> AverageLinearColor(const std::vector<std::uint8_t>& texels)
{
    constexpr double s_ChannelMax = 255.0;

    std::array<double, RGBChannels> sum{};
    const auto                      count = texels.size() / GoldSrcRender::RGBABytes;

    for (std::size_t i = 0; i < count; ++i)
    {
        for (std::size_t channel = 0; channel < RGBChannels; ++channel)
            sum[channel] += SRGBToLinear(texels[i * GoldSrcRender::RGBABytes + channel] / s_ChannelMax);
    }

    for (auto& channel : sum)
        channel = count ? channel / static_cast<double>(count) : 0.0;

    return sum;
}

std::array<double, RGBChannels> AverageColor(const std::vector<std::uint8_t>& texels)
{
    constexpr double s_ChannelMax = 255.0;

    std::array<double, RGBChannels> sum{};
    const auto                      count = texels.size() / GoldSrcRender::RGBABytes;

    for (std::size_t i = 0; i < count; ++i)
    {
        for (std::size_t channel = 0; channel < RGBChannels; ++channel)
            sum[channel] += texels[i * GoldSrcRender::RGBABytes + channel];
    }

    for (auto& channel : sum)
        channel = count ? channel / (s_ChannelMax * static_cast<double>(count)) : 0.0;

    return sum;
}

bool ValidRequestString(const char* szString, std::uint32_t maxLength)
{
    if (!szString)
        return true;

    for (std::uint32_t i = 0; i <= maxLength; ++i)
    {
        if (!szString[i])
            return true;
    }

    return false;
}

std::string HashBytes(const void* pData, std::size_t bytes)
{
    CSHA256 hash;
    hash.Update(pData, bytes);

    return hash.FinishHex();
}

std::string MakeFloatBitsKey(float value)
{
    std::uint32_t bits{};
    std::memcpy(&bits, &value, sizeof(bits));
    char szBits[sizeof(bits) * 2 + 1]{};
    std::snprintf(szBits, sizeof(szBits), "%08x", bits);
    return szBits;
}
double ToShortestDecimal(float value)
{
    //Enough for the shortest representation of any float, sign and exponent included.
    constexpr std::size_t s_MaxFloatChars = 32;

    char       szDecimal[s_MaxFloatChars + 1]{};
    const auto result = std::to_chars(szDecimal, szDecimal + s_MaxFloatChars, value);
    if (result.ec != std::errc{})
        return value;

    return std::strtod(szDecimal, nullptr);
}

bool HasExtensionIgnoringCase(std::string_view path, std::string_view extension)
{
    return path.size() > extension.size() && EqualsIgnoringASCIICase(path.substr(path.size() - extension.size()), extension);
}

std::string ToLowerASCII(std::string_view text)
{
    std::string lower(text);

    for (auto& character : lower)
        character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));

    return lower;
}

bool EqualsIgnoringASCIICase(std::string_view a, std::string_view b)
{
    const auto IsSameLetter = [](char x, char y) {
        return std::tolower(static_cast<unsigned char>(x)) == std::tolower(static_cast<unsigned char>(y));
    };

    return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(), IsSameLetter);
}
} // namespace GoldSrcAssetConverter
