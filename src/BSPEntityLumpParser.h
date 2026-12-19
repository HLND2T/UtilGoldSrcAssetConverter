#if !defined(BSP_ENTITY_LUMP_PARSER_H)
#    define BSP_ENTITY_LUMP_PARSER_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "GoldSrcRenderBaseTypes.h"

#    include <cstdint>
#    include <string>
#    include <vector>

//Reads the entities of a BSP's entity lump with every key value pair as stored: in file order, duplicates and unknown
//keys included. Interpretation (classname, model reference, origin and angles) follows the engine: GoldSrc's
//ED_ParseEntity passes the pairs in order to the game DLL, whose KeyValue lets a later pair overwrite an earlier one.
namespace GoldSrcAssetConverter
{
struct BSPEntityKeyValue
{
    std::string key;
    std::string value;
};

//index is the entity's position in the lump, the stable identity of its glTF node.
struct BSPEntity
{
    std::uint32_t                  index{};
    std::vector<BSPEntityKeyValue> keyValues;

    //Value of the last pair whose key is szKey, or null. Keys compare as the engine passes them: with case, trailing
    //spaces removed (ED_ParseEntity's "hack to fix keynames with trailing spaces").
    const std::string* FindValue(const char* szKey) const;

    //Value of the last pair whose key is the entvars field's name, as EntvarsKeyvalue matches it: ignoring case
    //(stricmp), trailing spaces removed (ED_ParseEntity); null when there is none.
    const std::string* FindEntvarsValue(const char* szField) const;
};

//Parses the text as GoldSrc's ED_LoadFromFile tokenizes it with COM_Parse: "//" comments, quoted strings, and '{' and
//'}' as tokens of their own. Fails with a message on text that ED_ParseEntity rejects: a missing '{', a key without
//value or an unterminated entity.
bool ParseBSPEntityLump(const std::string& text, std::vector<BSPEntity>& entities, std::string& error);

//How an entity uses the model key: None without one, Inline for a BSP submodel "*n" whose n is a model of the file,
//External for a .mdl/.spr or other path, Invalid for a "*" reference that names no model of the file.
enum class BSPEntityModelKind : std::uint32_t
{
    None,
    Inline,
    External,
    Invalid
};

//What the game DLL does with an entity's angles. Rotation: its model is drawn rotated by them, as the engine's
//R_GetEntityTransform does. MoveDirection: the entity's spawn function turns them into a movement direction and clears
//them (SetMovedir, InitTrigger and CFuncPlat::Setup of the HLSDK, valve/dlls), so the entity is drawn unrotated.
//Cleared: the spawn function clears them unused (CFuncWall::Spawn and CFuncIllusionary::Spawn), whatever the entity's
//other keys, so the entity is drawn unrotated too. YawCleared: the spawn function keeps the yaw for itself and clears it
//(CBreakable::Spawn: func_breakable, and func_pushable with SF_PUSH_BREAKABLE), so the entity is drawn turned by its
//pitch and roll only.
enum class BSPEntityAngleUsage : std::uint32_t
{
    Rotation,
    MoveDirection,
    Cleared,
    YawCleared
};

struct BSPEntityInfo
{
    std::string            classname;
    std::string            model;
    BSPEntityModelKind     modelKind{BSPEntityModelKind::None};
    std::uint32_t          modelIndex{};
    bool                   bWorldspawn{};
    bool                   bHasOrigin{};
    bool                   bHasAngles{};
    GoldSrcRender::Vector3 origin;
    GoldSrcRender::Vector3 angles;
    //The angles HLSDK's CLight classes (light, light_spot, light_environment) end with: angles, with the "pitch" key
    //setting the pitch as CLight::KeyValue does, in key order. The engine draws the entity by angles; the game aims
    //its light by these. Equal to angles for other classes.
    GoldSrcRender::Vector3 lightAngles;
    BSPEntityAngleUsage    angleUsage{BSPEntityAngleUsage::Rotation};
};

//Whether the class is a trigger_* class, whose HLSDK spawn calls CBaseTrigger::InitTrigger: it clears the entity's
//angles into a movement direction and, without showtriggers, keeps the entity from being drawn.
bool IsBSPTriggerClass(const std::string& classname);

//The integer an entity's entvars field holds, as EntvarsKeyvalue reads a FIELD_INTEGER key with atoi in the 32-bit
//engine: the value's leading integer prefix, saturated to the int range; 0 when the entity has no such key or the value
//has no digits.
std::int32_t ReadBSPEntityIntegerField(const BSPEntity& entity, const char* szField);

//Interprets an entity of a file of modelCount models. origin and angles are parsed as the engine parses vectors
//(three numbers, missing ones 0), and the "angle" key turned into angles as ED_ParseEntity does; the "pitch" key of
//light classes only changes lightAngles. Values that are not
//numbers are appended to invalidValues as "key" names.
BSPEntityInfo InterpretBSPEntity(const BSPEntity& entity, std::uint32_t modelCount, std::vector<std::string>& invalidValues);

//Up to three numbers, as sscanf("%f %f %f") reads a vector: those missing are 0, and so are those that are not finite
//as floats. False when the text holds anything that is not a number, or a number that is not finite.
bool ParseBSPEntityVector(const std::string& text, GoldSrcRender::Vector3& vector);
} // namespace GoldSrcAssetConverter

#endif
