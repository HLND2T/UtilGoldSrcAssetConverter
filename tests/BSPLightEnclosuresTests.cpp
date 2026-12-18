//Tests of the point light enclosures (#2495): which brush entities hold the origin of a point light in the solid of
//their hull 0 tree, the model placed by the entity's origin and rotation as its node places it.
#include "BSPLightEnclosures.h"
#include "BSPWaterVolume.h"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

using namespace GoldSrcAssetConverter;

static void Require(bool bCondition, const char* pMessage)
{
    if (!bCondition)
    {
        std::cerr << "FAILED: " << pMessage << '\n';
        std::exit(EXIT_FAILURE);
    }
}

//The models of the fixture hull: models 0 and 1 share one tree, solid below z = 0 and empty above it (the front side,
//where a point on the plane also goes); model 2 has no tree; model 3 is water below z = 0.
constexpr std::int32_t  s_PlaneZ          = 2;
constexpr std::int32_t  s_SharedTree      = 0; //node 0: the plane, the empty leaf in front and the solid leaf behind
constexpr std::int32_t  s_WaterTree       = 1; //node 1: the plane, the empty leaf in front and the water leaf behind
constexpr std::int32_t  s_EmptyLeaf       = 0;
constexpr std::int32_t  s_SolidLeaf       = 1;
constexpr std::int32_t  s_WaterLeaf       = 2;
constexpr std::uint32_t s_PlaneIndex      = 0;
constexpr std::uint32_t s_SolidModel      = 1;
constexpr std::uint32_t s_TreelessModel   = 2;
constexpr std::uint32_t s_WaterModel      = 3;
constexpr std::uint32_t s_CandidateEntity = 3;
constexpr std::uint32_t s_OtherCandidate  = 4;
constexpr std::uint32_t s_FirstLight      = 10;
constexpr std::uint32_t s_SecondLight     = 11;
constexpr std::uint32_t s_ThirdLight      = 12;
constexpr double        s_LightDepth      = 8.0;
constexpr double        s_CandidateHeight = 50.0;
constexpr float         s_HalfTurn        = 180.0f;
constexpr float         s_QuarterTurn     = 90.0f;
constexpr double        s_Tolerance       = 1e-12;

static BSPPointHull MakeHalfSpaceHull()
{
    const BSPPointHull hull = {
        {{{0, 0, 1}, 0.0f, s_PlaneZ}},
        {{s_PlaneIndex, {GetBSPLeafChild(s_EmptyLeaf), GetBSPLeafChild(s_SolidLeaf)}}, {s_PlaneIndex, {GetBSPLeafChild(s_EmptyLeaf), GetBSPLeafChild(s_WaterLeaf)}}},
        {BSPContentsEmpty, BSPContentsSolid, BSPContentsWater},
        {s_SharedTree, s_SharedTree, BSPUnknownHeadNode, s_WaterTree},
    };

    return hull;
}

static BSPLightEnclosureCandidate MakeCandidate(std::uint32_t entity, std::uint32_t model, const Vector3d& origin = {}, const Quaternion& rotation = {})
{
    BSPLightEnclosureCandidate candidate;
    candidate.entity   = entity;
    candidate.model    = model;
    candidate.origin   = origin;
    candidate.rotation = rotation;

    return candidate;
}

//The lights the one candidate holds, empty when it holds none.
static std::vector<std::uint32_t> FindHeldLights(const BSPLightEnclosureCandidate& candidate, const std::vector<BSPLightOrigin>& lights)
{
    const auto enclosures = FindLightEnclosures(MakeHalfSpaceHull(), {candidate}, lights);
    Require(enclosures.size() <= 1, "one candidate gives one enclosure at most");

    if (enclosures.empty())
        return {};

    Require(enclosures.front().entity == candidate.entity && enclosures.front().model == candidate.model, "the enclosure names its candidate");

    return enclosures.front().lights;
}

//A light below the plane is in solid; one above it or on it is not.
static void TestLightInSolid()
{
    const std::vector<BSPLightOrigin> lights = {{s_FirstLight, {0, 0, -s_LightDepth}}, {s_SecondLight, {0, 0, s_LightDepth}}, {s_ThirdLight, {0, 0, 0}}};

    Require(FindHeldLights(MakeCandidate(s_CandidateEntity, s_SolidModel), lights) == std::vector<std::uint32_t>{s_FirstLight}, "only the light in solid is held; a point on the plane is in front of it");
    Require(FindHeldLights(MakeCandidate(s_CandidateEntity, s_WaterModel), lights).empty(), "a light in other contents than solid is not held");
}

//The candidate's origin moves its solid: the light is taken into the model's coordinates.
static void TestCandidateOrigin()
{
    const std::vector<BSPLightOrigin> lights    = {{s_FirstLight, {0, 0, -s_LightDepth}}, {s_SecondLight, {0, 0, -s_CandidateHeight - s_LightDepth}}};
    const auto                        candidate = MakeCandidate(s_CandidateEntity, s_SolidModel, {0, 0, -s_CandidateHeight});

    Require(FindHeldLights(candidate, lights) == std::vector<std::uint32_t>{s_SecondLight}, "a candidate moved down holds the light below its moved solid only");
}

//The model is turned by the rotation, then moved to the origin: turned by a roll of half a turn and raised, its solid
//lies above the origin. Taking the light back the other way round, turning before moving, would hold the light below.
static void TestRolledCandidate()
{
    const auto                        roll      = MakeGoldSrcAnglesRotation({0, 0, s_HalfTurn});
    const auto                        candidate = MakeCandidate(s_CandidateEntity, s_SolidModel, {0, 0, s_CandidateHeight}, roll);
    const std::vector<BSPLightOrigin> lights    = {{s_FirstLight, {0, 0, s_CandidateHeight + s_LightDepth}}, {s_SecondLight, {0, 0, s_CandidateHeight - s_LightDepth}}};

    Require(FindHeldLights(candidate, lights) == std::vector<std::uint32_t>{s_FirstLight}, "a turned candidate holds the light its turned solid covers");
}

//A pitch of a quarter turn is not its own inverse: the points below and above the plane, turned and moved as the node
//turns and moves the model, are in solid and out of it.
static void TestPitchedCandidate()
{
    const auto pitch   = MakeGoldSrcAnglesRotation({s_QuarterTurn, 0, 0});
    const auto pitched = MakeCandidate(s_CandidateEntity, s_SolidModel, {s_CandidateHeight, 0, 0}, pitch);
    const auto below   = RotateVector(pitch, {0, 0, -s_LightDepth}) + pitched.origin;
    const auto above   = RotateVector(pitch, {0, 0, s_LightDepth}) + pitched.origin;

    Require(FindHeldLights(pitched, {{s_FirstLight, above}, {s_SecondLight, below}}) == std::vector<std::uint32_t>{s_SecondLight}, "a pitched candidate takes the light back by the inverse of its rotation");
}

//A model whose tree the hull does not have holds nothing; candidates that hold nothing are left out, and the others
//keep their order and the order of their lights.
static void TestCandidateOrder()
{
    const std::vector<BSPLightOrigin> lights = {{s_SecondLight, {0, 0, -s_LightDepth}}, {s_FirstLight, {0, 0, -s_CandidateHeight}}};
    const auto                        enclosures =
        FindLightEnclosures(MakeHalfSpaceHull(), {MakeCandidate(s_OtherCandidate, s_TreelessModel), MakeCandidate(s_CandidateEntity, s_SolidModel), MakeCandidate(s_OtherCandidate, s_SolidModel, {0, 0, -s_LightDepth})}, lights);

    Require(enclosures.size() == 2 && enclosures[0].entity == s_CandidateEntity && enclosures[1].entity == s_OtherCandidate, "a treeless model holds nothing and the others keep their order");
    Require(enclosures[0].lights == std::vector<std::uint32_t>{s_SecondLight, s_FirstLight} && enclosures[1].lights == std::vector<std::uint32_t>{s_FirstLight}, "the lights keep their order");
}

//RotateVector turns as the node of the rotation turns its children: a yaw of a quarter turn takes x to y.
static void TestRotateVector()
{
    const auto turned = RotateVector(MakeGoldSrcAnglesRotation({0, s_QuarterTurn, 0}), {1, 0, 0});

    Require(std::abs(turned.x) < s_Tolerance && std::abs(turned.y - 1) < s_Tolerance && std::abs(turned.z) < s_Tolerance, "a quarter yaw turns x to y");
}

int main()
{
    TestLightInSolid();
    TestCandidateOrigin();
    TestRolledCandidate();
    TestPitchedCandidate();
    TestCandidateOrder();
    TestRotateVector();

    std::cout << "UtilGoldSrcAssetConverter light enclosure tests passed\n";

    return EXIT_SUCCESS;
}
