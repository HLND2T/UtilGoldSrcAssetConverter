//Tests of the brush entity water identification: entities whose skin is liquid contents and whose model is an inline
//submodel become water, as PM_LinkContents returns a SOLID_NOT entity's skin.
#include "BSPWaterBodies.h"

#include <cstdlib>
#include <iostream>
#include <string>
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

//The file's model count: inline submodels "*1" through "*7" are valid, "*9" is not.
constexpr std::uint32_t s_ModelCount = 8;

//An entity with the given classname, model and skin keys (null leaves a key out).
static BSPEntity MakeEntity(std::uint32_t index, const char* szClassname, const char* szModel, const char* szSkin)
{
    BSPEntity entity;
    entity.index = index;

    entity.keyValues.push_back({"classname", szClassname});

    if (szModel)
        entity.keyValues.push_back({"model", szModel});

    if (szSkin)
        entity.keyValues.push_back({"skin", szSkin});

    return entity;
}

//InterpretBSPEntity of every entity, as the converter builds them.
static std::vector<BSPEntityInfo> InterpretEntities(const std::vector<BSPEntity>& entities)
{
    std::vector<BSPEntityInfo> infos;
    infos.reserve(entities.size());

    for (const auto& entity : entities)
    {
        std::vector<std::string> invalidValues;
        infos.push_back(InterpretBSPEntity(entity, s_ModelCount, invalidValues));
    }

    return infos;
}

static void TestFindBrushWaterEntities()
{
    std::vector<BSPEntity> entities;
    entities.push_back(MakeEntity(0, "func_water", "*1", "-3"));
    entities.push_back(MakeEntity(1, "func_water", "*2", "-4"));
    entities.push_back(MakeEntity(2, "func_water", "*3", "-5"));
    entities.push_back(MakeEntity(3, "func_water", "*4", "0"));
    entities.push_back(MakeEntity(4, "func_water", "*5", nullptr));
    entities.push_back(MakeEntity(5, "func_water", "models/water.mdl", "-3"));
    entities.push_back(MakeEntity(6, "func_water", nullptr, "-3"));
    entities.push_back(MakeEntity(7, "func_water", "*9", "-3"));
    entities.push_back(MakeEntity(8, "func_water", "*6", "-9"));
    entities.push_back(MakeEntity(9, "func_water", "*7", "abc"));

    const auto infos = InterpretEntities(entities);
    const auto water = FindBrushWaterEntities(entities, infos);

    Require(water.size() == 4, "the four liquid-skin inline models are found");

    Require(water[0].entity == 0 && water[0].model == 1 && water[0].contents == BSPContentsWater, "a water skin names water");
    Require(water[1].entity == 1 && water[1].model == 2 && water[1].contents == BSPContentsSlime, "a slime skin names slime");
    Require(water[2].entity == 2 && water[2].model == 3 && water[2].contents == BSPContentsLava, "a lava skin names lava");
    Require(water[3].entity == 8 && water[3].model == 6 && water[3].contents == BSPContentsCurrent0, "a current skin names water");
}

int main()
{
    TestFindBrushWaterEntities();

    std::cout << "UtilGoldSrcAssetConverter water body tests passed\n";

    return EXIT_SUCCESS;
}
