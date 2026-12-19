#include "BSPGlass.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <utility>

namespace GoldSrcAssetConverter
{
//The render modes (kRenderTransTexture and kRenderTransAdd of the SDK's const.h) of the translucent entities whose glass
//faces the converter exports as glass.
constexpr int s_RenderTransTexture = 2;
constexpr int s_RenderTransAdd     = 5;

//The glass texture list key holding the names.
constexpr char s_GlassTexturesKey[] = "textures";

//Faces of a closed glass brush that a ray crosses: it enters through one and leaves through another.
constexpr double s_GlassFacesCrossed = 2;

//Characters of the glass textures key: 16 of the 64 hexadecimal digits of a SHA-256 digest, which tell lists apart
//well enough.
constexpr std::size_t s_GlassTexturesKeyLength = 16;

//What separates the length of a name from the name in the text the glass textures key digests.
constexpr char s_GlassTexturesKeySeparator = ':';

const char* GetBuiltInGlassTextures()
{
    return
#include "BuiltInGlassTextures.inc"
        ;
}

static std::string ToLowerASCII(std::string_view text)
{
    std::string lower(text);

    for (auto& character : lower)
        character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));

    return lower;
}

bool ParseGlassTextureList(std::string_view text, std::set<std::string>& names, std::string& error)
{
    names.clear();

    const auto list = nlohmann::json::parse(text, nullptr, false);

    if (list.is_discarded() || !list.is_object())
    {
        error = "the glass texture list is not a JSON object";
        return false;
    }

    const auto found = list.find(s_GlassTexturesKey);

    if (found == list.end() || !found->is_array())
    {
        error = "the glass texture list has no \"textures\" array";
        return false;
    }

    for (const auto& name : *found)
    {
        const bool bName = name.is_string() && !name.get_ref<const std::string&>().empty() && name.get_ref<const std::string&>().size() <= GlassTextureNameLength;

        if (!bName)
        {
            error = "a glass texture name is not a string of 1 to " + std::to_string(GlassTextureNameLength) + " bytes";
            return false;
        }

        names.insert(ToLowerASCII(name.get_ref<const std::string&>()));
    }

    return true;
}

bool IsGlassTextureName(const std::set<std::string>& names, const std::string& miptexName)
{
    return names.count(ToLowerASCII(miptexName)) != 0;
}

std::string MakeGlassTexturesKey(const std::set<std::string>& names)
{
    //Each name follows its length, so that no other list of names, whatever bytes they hold, joins the same.
    std::string joined;

    for (const auto& name : names)
        joined += std::to_string(name.size()) + s_GlassTexturesKeySeparator + name;

    return HashBytes(joined.data(), joined.size()).substr(0, s_GlassTexturesKeyLength);
}

//The glass amount of an entity: its renderamt, up to MaxRenderAmount, when it draws its model translucent; 0 otherwise.
static std::uint32_t GetEntityGlassAmount(const BSPEntity& entity)
{
    const auto* pMode   = entity.FindEntvarsValue("rendermode");
    const auto* pAmount = entity.FindEntvarsValue("renderamt");

    const int  mode         = pMode ? std::atoi(pMode->c_str()) : 0;
    const bool bTranslucent = mode == s_RenderTransTexture || mode == s_RenderTransAdd;
    const auto amount       = pAmount ? std::atof(pAmount->c_str()) : 0.0;

    if (!bTranslucent || !(amount > 0))
        return 0;

    //A fraction of a unit still draws the entity, which the engine rounds when it converts the amount for blending.
    return static_cast<std::uint32_t>(std::clamp(std::ceil(amount), 1.0, static_cast<double>(MaxRenderAmount)));
}

bool IsBSPGlassMiptex(const BSPConversionSource& source, std::uint32_t miptex)
{
    const auto& miptexes = source.reader.GetMiptexes();
    const bool  bMiptex  = miptex < miptexes.size() && miptexes[miptex].bPresent;

    //A masked texture's holes are cut out by alpha testing, which glass, drawn blended, would lose.
    return bMiptex && miptexes[miptex].name[0] != BSPMaskedTexturePrefix && IsGlassTextureName(source.glassTextures, miptexes[miptex].name);
}

static Vector3d ToVector3d(const Vector3& vector)
{
    return {vector.x, vector.y, vector.z};
}

bool IsGlassFaceBuried(const BSPPointHull& hull, const std::vector<Vector3>& polygon, const Vector3& normal, const std::vector<Vector3d>& origins)
{
    if (polygon.empty() || origins.empty())
        return false;

    Vector3d centroid;

    for (const auto& corner : polygon)
        centroid = centroid + ToVector3d(corner);

    centroid = centroid * (1.0 / static_cast<double>(polygon.size()));

    std::vector<Vector3d> samples{centroid};

    for (const auto& corner : polygon)
    {
        const auto   toCentroid = centroid - ToVector3d(corner);
        const double distance   = Length(toCentroid);
        const double inset      = distance > 0 ? std::min(GlassProbeInset, distance) / distance : 0.0;

        samples.push_back(ToVector3d(corner) + toCentroid * inset);
    }

    const auto outward = ToVector3d(normal) * GlassProbeDistance;

    for (const auto& origin : origins)
    {
        for (const auto& sample : samples)
        {
            std::int32_t contents{};

            if (!GetPointHullContents(hull, BSPWorldModel, origin + sample + outward, contents) || contents != BSPContentsSolid)
                return false;
        }
    }

    return true;
}

//The glass amount of every model of the source (see FindBSPGlassModels).
static std::vector<std::uint32_t> FindBSPGlassAmounts(const BSPConversionSource& source)
{
    std::vector<std::uint32_t> amounts(source.world.submodels.size());
    std::vector<bool>          opaqueModels(amounts.size());

    for (std::size_t i = 0; i < source.entities.size(); ++i)
    {
        const auto& info    = source.entityInfos[i];
        const bool  bInline = info.modelKind == BSPEntityModelKind::Inline && info.modelIndex > 0 && info.modelIndex < amounts.size();

        if (!bInline)
            continue;

        const auto amount = GetEntityGlassAmount(source.entities[i]);

        if (amount)
            amounts[info.modelIndex] = std::max(amounts[info.modelIndex], amount);
        else
            opaqueModels[info.modelIndex] = true;
    }

    for (std::size_t model = 0; model < amounts.size(); ++model)
    {
        if (opaqueModels[model])
            amounts[model] = 0;
    }

    return amounts;
}

//Whether position lies on the plane of the buried glass face and within its edges, GlassTouchTolerance included.
static bool IsTouchingGlassFace(const BSPBuriedGlassFace& buried, const Vector3d& position)
{
    if (buried.polygon.empty())
        return false;

    const auto normal = ToVector3d(buried.normal);

    if (std::abs(Dot(position - ToVector3d(buried.polygon.front()), normal)) > GlassTouchTolerance)
        return false;

    //A convex polygon holds the point when it lies on the inner side of every edge, whichever way the corners wind.
    bool bInsideForward  = true;
    bool bInsideBackward = true;

    for (std::size_t i = 0; i < buried.polygon.size(); ++i)
    {
        const auto   corner = ToVector3d(buried.polygon[i]);
        const auto   edge   = ToVector3d(buried.polygon[(i + 1) % buried.polygon.size()]) - corner;
        const double length = Length(edge);

        if (length <= 0)
            continue;

        const double side = Dot(Cross(edge, position - corner), normal) / length;

        bInsideForward  = bInsideForward && side >= -GlassTouchTolerance;
        bInsideBackward = bInsideBackward && side <= GlassTouchTolerance;
    }

    return bInsideForward || bInsideBackward;
}

Vector3d GetGlassSolidShift(const std::vector<BSPBuriedGlassFace>& buriedFaces, const Vector3& position)
{
    const auto point = ToVector3d(position);

    std::vector<Vector3d> normals;

    for (const auto& buried : buriedFaces)
    {
        const auto normal   = ToVector3d(buried.normal);
        const bool bCounted = std::any_of(normals.begin(), normals.end(), [&normal](const Vector3d& other) { return Dot(normal, other) >= GlassSameNormalCosine; });

        if (!bCounted && IsTouchingGlassFace(buried, point))
            normals.push_back(normal);
    }

    Vector3d shift;

    for (const auto& normal : normals)
        shift = shift - normal * GlassSolidGap;

    return shift;
}

//The origins of the entities showing model, or none when one of them is drawn rotated, which the probes do not follow.
static std::vector<Vector3d> FindUnrotatedGlassOrigins(const BSPConversionSource& source, const std::vector<std::uint32_t>& renderFlags, std::uint32_t model)
{
    std::vector<Vector3d> origins;

    for (std::size_t i = 0; i < source.entityInfos.size(); ++i)
    {
        const auto& info = source.entityInfos[i];

        if (info.modelKind != BSPEntityModelKind::Inline || info.modelIndex != model)
            continue;

        if (IsEntityDrawnRotated(info, renderFlags[i]))
            return {};

        origins.push_back(ToVector3d(info.origin));
    }

    return origins;
}

//Finds the buried glass faces of model (see FindBSPGlassModels).
static void FindBuriedGlassFaces(const BSPConversionSource& source, const BSPPointHull& hull, const std::vector<Vector3d>& origins, std::uint32_t model, BSPGlassModel& glass)
{
    const auto& world     = source.world;
    const auto& submodel  = world.submodels[model];
    const bool  bTextures = !source.reader.GetMiptexes().empty();

    std::vector<Vector3> polygon;

    for (std::uint32_t i = 0; i < submodel.faceCount; ++i)
    {
        const auto face = submodel.firstFace + i;
        const auto data = source.reader.ReadFace(face);

        const bool bDrawn = world.faces[submodel.firstFaceEntry + i].surface != BSPNoSurface;
        const bool bGlass = bDrawn && bTextures && IsBSPGlassMiptex(source, static_cast<std::uint32_t>(source.reader.ReadTexInfo(data.texInfo).miptex));

        if (!bGlass)
            continue;

        source.reader.ReadFacePolygon(data, polygon);

        if (IsGlassFaceBuried(hull, polygon, source.reader.ReadFaceNormal(data), origins))
        {
            BSPBuriedGlassFace buried;
            buried.face    = face;
            buried.normal  = source.reader.ReadFaceNormal(data);
            buried.polygon = polygon;

            glass.buriedFaces.push_back(std::move(buried));
        }
    }
}

std::vector<BSPGlassModel> FindBSPGlassModels(const BSPConversionSource& source, const std::vector<std::uint32_t>& renderFlags, CConversionDiagnostics& diagnostics)
{
    const auto amounts = FindBSPGlassAmounts(source);

    std::vector<BSPGlassModel> glass(amounts.size());

    if (std::none_of(amounts.begin(), amounts.end(), [](std::uint32_t amount) { return amount != 0; }))
        return glass;

    BSPPointHull hull;
    const bool   bHullRead = ReadPointHullFromBSP(source.reader, hull);

    if (!bHullRead)
        diagnostics.Report(DiagnosticSeverity::Warning, DiagnosticCode::GlassMovedOffSolid, "the map's hull 0 cannot be read: no glass face is moved off the solid world it lies against");

    for (std::uint32_t model = 0; model < glass.size(); ++model)
    {
        glass[model].amount = amounts[model];

        if (!amounts[model])
            continue;

        if (!bHullRead)
            continue;

        FindBuriedGlassFaces(source, hull, FindUnrotatedGlassOrigins(source, renderFlags, model), model, glass[model]);

        if (!glass[model].buriedFaces.empty())
        {
            const auto message = "model " + std::to_string(model) + ": " + std::to_string(glass[model].buriedFaces.size()) + " glass faces lie against solid world and are moved off it";
            diagnostics.Report(DiagnosticSeverity::Info, DiagnosticCode::GlassMovedOffSolid, message);
        }
    }

    return glass;
}

std::array<double, 3> MakeGlassTint(const std::array<double, 3>* pAverage, std::uint32_t amount)
{
    std::array<double, 3> tint{1.0, 1.0, 1.0};

    if (pAverage)
    {
        const double blend = static_cast<double>(std::min(amount, MaxRenderAmount)) / MaxRenderAmount;

        for (std::size_t channel = 0; channel < tint.size(); ++channel)
            tint[channel] = std::pow(1.0 - blend + blend * (*pAverage)[channel], 1.0 / s_GlassFacesCrossed);
    }

    return tint;
}
} // namespace GoldSrcAssetConverter
