#ifndef ROT_MOPERATE_H
#define ROT_MOPERATE_H

#include "math.h"
#include "iostream"

#ifndef RAD_TO_DEGREES
#define RAD_TO_DEGREES 57.295779513082323
#endif

typedef struct RobotPosition3d
{
    RobotPosition3d() : x(0), y(0), z(0) { }
    RobotPosition3d(double *trans) {
        x = trans[0]; y = trans[1]; z = trans[2]; }
    RobotPosition3d(double xi, double yi, double zi) {
        x = xi; y = yi; z = zi; }
    double   x;
    double   y;
    double   z;
} rob_v3;

typedef struct RobotQuaternion4d
{
    RobotQuaternion4d() : qw(1), qx(0), qy(0), qz(0) { }
    RobotQuaternion4d(double *quat) {
        qw = quat[0]; qx = quat[1]; qy = quat[2]; qz = quat[3]; }
    RobotQuaternion4d(double qwi, double qxi, double qyi, double qzi) {
        qw = qwi; qx = qxi; qy = qyi; qz = qzi; }
    double   qw;
    double   qx;
    double   qy;
    double   qz;
} rob_v4;

typedef struct RobotTransform7d
{
    RobotTransform7d() {}
    RobotTransform7d(rob_v3 posi, rob_v4 roti) {
        pos = posi; rot = roti; }
    RobotTransform7d(double *trans, double *quat) {
        pos.x = trans[0]; pos.y = trans[1]; pos.z = trans[2];
        rot.qw = quat[0]; rot.qx = quat[1]; rot.qy = quat[2]; rot.qz = quat[3]; }
    RobotTransform7d(double xi, double yi, double zi, double qwi, double qxi, double qyi, double qzi) {
        pos.x = xi; pos.y = yi; pos.z = zi; rot.qw = qwi; rot.qx = qxi; rot.qy = qyi; rot.qz = qzi; }
    rob_v3 pos;
    rob_v4 rot;
} rob_v7;

typedef double rob_m33[3][3];
typedef double rob_m44[4][4];

void PrintElements(rob_v3 *pos);
void PrintElements(rob_v4 *quat);
void PrintElements(rob_v7 *seven);
void PrintElements(rob_m33 mat);
void PrintElements(rob_m44 mat);

void CvnQuatToRotMat(rob_v4 *quat, rob_m33 mat);
void CvnRotMatToQuat(rob_m33 mat, rob_v4 *quat);
void CvnQuatToInvQuat(rob_v4 *quat, rob_v4 *invQuat);
void CvnQuatMultQuat(rob_v4 *quat12, rob_v4 *quat23, rob_v4 *quat13);
void CvnQuatMultPos(rob_v4 *quat, rob_v3 *cur, rob_v3 *tar);
void CvnRotMatReduction(rob_m44 mat44, rob_m33 mat33);
void CvnRotMatExtension(rob_m33 mat33, rob_m44 mat44);
void CvnRotMatToSeven(rob_m44 mat, rob_v7 *seven);
void CvnSevenToRotMat(rob_v7 *seven, rob_m44 mat);
void CvnSevenToInvSeven(rob_v7 *seven, rob_v7 *invSeven);
void CvnSevenMultSeven(rob_v7 *seven12, rob_v7 *seven23, rob_v7 *seven13);
void CvnSevenMultPos(rob_v7 *seven, rob_v3 *cur, rob_v3 *tar);
void CvnRotMatToInvMat(rob_m33 mat, rob_m33 invMat);
void CvnRotMatToInvMat(rob_m44 mat, rob_m44 invMat);
void CvnRotMatMultMat(rob_m33 mat12, rob_m33 mat23, rob_m33 mat13);
void CvnRotMatMultMat(rob_m44 mat12, rob_m44 mat23, rob_m44 mat13);
void CvnRotMatMultPos(rob_m33 mat, rob_v3 *cur, rob_v3 *tar);
void CvnRotMatMultPos(rob_m44 mat, rob_v3 *cur, rob_v3 *tar);
void CvnRotMatCpyMat(rob_m33 dst, rob_m33 src);
void CvnRotMatCpyMat(rob_m44 dst, rob_m44 src);
void CvnRotMatTransMat(rob_m33 dst, rob_m33 src);
void CvnRotMatTransMat(rob_m44 dst, rob_m44 src);
void CvnRotMatToUnit(rob_m33 mat);
void CvnRotMatToUnit(rob_m44 mat);
void CvnCreateXRotMat(rob_m33 mat, double val, bool deg = 0);
void CvnCreateYRotMat(rob_m33 mat, double val, bool deg = 0);
void CvnCreateZRotMat(rob_m33 mat, double val, bool deg = 0);
void CvnCreateTRotMat(rob_m44 mat, rob_v3 pos);
void CvnCreateXRotMat(rob_m44 mat, double val, bool deg = 0);
void CvnCreateYRotMat(rob_m44 mat, double val, bool deg = 0);
void CvnCreateZRotMat(rob_m44 mat, double val, bool deg = 0);
void CvnTwoPointsToZAxis(rob_v3 *pos1, rob_v3 *pos2, rob_v7 *seven);
void CvnVectorMultVector(rob_v3 *vec1, rob_v3 *vec2, double *res);
void CvnVectorMultVector(rob_v3 *vec1, rob_v3 *vec2, rob_m33 res);

bool CvnZYXEulerToQuat(rob_v3 *eul, rob_v4 *quat, bool deg = 0); //Z-Y-X order
bool CvnQuatToZYXEuler(rob_v4 *quat, rob_v3 *eul, bool deg = 0); //Z-Y-X order
bool CvnXYZEulerToQuat(rob_v3 *eul, rob_v4 *quat, bool deg = 0); //X-Y-Z order
bool CvnQuatToXYZEuler(rob_v4 *quat, rob_v3 *eul, bool deg = 0); //X-Y-Z order
double CvnQuatToNorm(rob_v4 *quat);
double CvnVectorToLength(rob_v3 *vec);

#endif
