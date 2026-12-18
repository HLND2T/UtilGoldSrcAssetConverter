#if !defined(COORDINATE_CONVERTER_H)
#    define COORDINATE_CONVERTER_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "GoldSrcRenderBaseTypes.h"
#    include "Vector3d.h"

//GoldSrc coordinates are right-handed with z up and x forward; glTF's are right-handed with y up. Vertices and entity
//transforms keep GoldSrc coordinates and units; the root node turns them into glTF's with a rotation of -90 degrees
//about x, (x, y, z) -> (x, z, -y), which keeps handedness and face winding, and the conversion's scale factor.
namespace GoldSrcAssetConverter
{
//Unit quaternion in glTF component order x, y, z, w.
struct Quaternion
{
    double x{};
    double y{};
    double z{};
    double w{1};
};

Quaternion MultiplyQuaternions(const Quaternion& a, const Quaternion& b);

//The inverse of a unit quaternion, its conjugate.
Quaternion InvertRotation(const Quaternion& rotation);

//The rotation divided by its length. Products of rotations drift from unit length by rounding: two that cancel can
//leave w = 1.0000000000000002, out of glTF's [-1, 1]; scaled to unit length, no component exceeds 1, and such a product
//is the identity exactly.
Quaternion NormalizeRotation(const Quaternion& rotation);

//Rotation by angle degrees counterclockwise about a unit axis, as glRotatef.
Quaternion MakeAxisRotation(double angle, double axisX, double axisY, double axisZ);

//The rotation the engine's R_GetEntityTransform applies for angles (pitch, yaw, roll): yaw about z, then pitch about
//y, then roll about x, each as glRotatef, in that order of matrix products.
Quaternion MakeGoldSrcAnglesRotation(const GoldSrcRender::Vector3& angles);

//The rotation of a studio model bone with default rotation angles in radians about x, y and z, as GoldSrc's
//AngleQuaternion builds it: Rz(z) * Ry(y) * Rx(x).
Quaternion MakeStudioBoneRotation(const GoldSrcRender::Vector3& angles);

//The root node's rotation from GoldSrc to glTF coordinates.
Quaternion MakeGoldSrcToGLTFRotation();

bool IsIdentityRotation(const Quaternion& rotation);

//Whether the rotation turns by no more than rounding: its x, y and z, its axis times the sine of half its angle, are 0
//within 1e-12, so w is 1 or -1, both the identity. Angles of whole turns and rotations that
//cancel leave such remainders, like (0, 0, 1.2e-16, -1) for a yaw of 360 degrees.
bool IsNegligibleRotation(const Quaternion& rotation);

//The vector turned by a unit quaternion, as the node of that rotation turns its children.
Vector3d RotateVector(const Quaternion& rotation, const Vector3d& vector);
} // namespace GoldSrcAssetConverter

#endif
