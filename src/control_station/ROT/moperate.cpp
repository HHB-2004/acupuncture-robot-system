#include "moperate.h"
#include<cmath>

void PrintElements(rob_v3 *pos)
{
    std::cout.precision(9);
    std::cout.setf(std::ios::fixed);
    std::cout << "type (rob_v3):" << std::endl;
    std::cout << "     " << pos->x << " " << pos->y << " " << pos->z << std::endl;
    std::cout.unsetf(std::ios::fixed);
    std::cout.precision(6);
}

void PrintElements(rob_v4 *quat)
{
    std::cout.precision(9);
    std::cout.setf(std::ios::fixed);
    std::cout << "type (rob_v4):" << std::endl;
    std::cout << "     " << quat->qw << " " << quat->qx << " " << quat->qy << " " << quat->qz << std::endl;
    std::cout.unsetf(std::ios::fixed);
    std::cout.precision(6);
}

void PrintElements(rob_v7 *seven)
{
    std::cout.precision(9);
    std::cout.setf(std::ios::fixed);
    std::cout << "type (rob_v7):" << std::endl;
    std::cout << "     " << seven->pos.x << " " << seven->pos.y << " " << seven->pos.z << std::endl;
    std::cout << "     " << seven->rot.qw << " " << seven->rot.qx << " " << seven->rot.qy << " " << seven->rot.qz << std::endl;
    std::cout.unsetf(std::ios::fixed);
    std::cout.precision(6);
}

void PrintElements(rob_m33 mat)
{
    std::cout.precision(9);
    std::cout.setf(std::ios::fixed);
    std::cout << "type (rob_m33):" << std::endl;
    std::cout << "     " << mat[0][0] << " " << mat[0][1] << " " << mat[0][2] << std::endl;
    std::cout << "     " << mat[1][0] << " " << mat[1][1] << " " << mat[1][2] << std::endl;
    std::cout << "     " << mat[2][0] << " " << mat[2][1] << " " << mat[2][2] << std::endl;
    std::cout.unsetf(std::ios::fixed);
    std::cout.precision(6);
}

void PrintElements(rob_m44 mat)
{
    std::cout.precision(9);
    std::cout.setf(std::ios::fixed);
    std::cout << "type (rob_m44):" << std::endl;
    std::cout << "     " << mat[0][0] << " " << mat[0][1] << " " << mat[0][2] << " " << mat[0][3] << std::endl;
    std::cout << "     " << mat[1][0] << " " << mat[1][1] << " " << mat[1][2] << " " << mat[1][3] << std::endl;
    std::cout << "     " << mat[2][0] << " " << mat[2][1] << " " << mat[2][2] << " " << mat[2][3] << std::endl;
    std::cout << "     " << mat[3][0] << " " << mat[3][1] << " " << mat[3][2] << " " << mat[3][3] << std::endl;
    std::cout.unsetf(std::ios::fixed);
    std::cout.precision(6);
}

void CvnQuatToRotMat(rob_v4 *quat, rob_m33 mat)
{
    double qw2, qx2, qy2, qz2, qwx,
            qwy, qwz, qxy, qxz, qyz;
    qw2 = quat->qw * quat->qw; qx2 = quat->qx * quat->qx;
    qy2 = quat->qy * quat->qy; qz2 = quat->qz * quat->qz;
    qwx = quat->qw * quat->qx; qwy = quat->qw * quat->qy;
    qwz = quat->qw * quat->qz; qxy = quat->qx * quat->qy;
    qxz = quat->qx * quat->qz; qyz = quat->qy * quat->qz;

    mat[0][0] = qw2 + qx2 - qy2 - qz2;
    mat[0][1] = 2.0 * (-qwz + qxy);
    mat[0][2] = 2.0 * (qwy + qxz);
    mat[1][0] = 2.0 * (qwz + qxy);
    mat[1][1] = qw2 - qx2 + qy2 - qz2;
    mat[1][2] = 2.0 * (-qwx + qyz);
    mat[2][0] = 2.0 * (-qwy + qxz);
    mat[2][1] = 2.0 * (qwx + qyz);
    mat[2][2] = qw2 - qx2 - qy2 + qz2;
}

void CvnRotMatToQuat(rob_m33 mat, rob_v4 *quat)
{
    double temp;
    double trace = mat[0][0] + mat[1][1] + mat[2][2];
    if(trace > 0)
    {
        temp = 2.0 * sqrt(trace + 1.0);
        quat->qw = 0.25 * temp;
        quat->qx = (mat[2][1] - mat[1][2]) / temp;
        quat->qy = (mat[0][2] - mat[2][0]) / temp;
        quat->qz = (mat[1][0] - mat[0][1]) / temp;
    }
    else if (mat[0][0] > mat[1][1] && mat[0][0] > mat[2][2])
    {
        temp = 2.0 * sqrt(1.0 + mat[0][0] - mat[1][1] - mat[2][2]);
        quat->qw = (mat[2][1] - mat[1][2]) / temp;
        quat->qx = 0.25 * temp;
        quat->qy = (mat[0][1] + mat[1][0]) / temp;
        quat->qz = (mat[0][2] + mat[2][0]) / temp;
    }
    else if (mat[1][1] > mat[2][2])
    {
        temp = 2.0 * sqrt(1.0 + mat[1][1] - mat[0][0] - mat[2][2]);
        quat->qw = (mat[0][2] - mat[2][0]) / temp;
        quat->qx = (mat[0][1] + mat[1][0]) / temp;
        quat->qy = 0.25 * temp;
        quat->qz = (mat[1][2] + mat[2][1]) / temp;
    }
    else
    {
        temp = 2.0 * sqrt(1.0 + mat[2][2] - mat[0][0] - mat[1][1]);
        quat->qw = (mat[1][0] - mat[0][1]) / temp;
        quat->qx = (mat[0][2] + mat[2][0]) / temp;
        quat->qy = (mat[1][2] + mat[2][1]) / temp;
        quat->qz = 0.25 * temp;
    }
}

void CvnQuatToInvQuat(rob_v4 *quat, rob_v4 *invQuat)
{
    invQuat->qw =  quat->qw;
    invQuat->qx = -quat->qx;
    invQuat->qy = -quat->qy;
    invQuat->qz = -quat->qz;
}

void CvnQuatMultQuat(rob_v4 *quat12, rob_v4 *quat23, rob_v4 *quat13)
{
    rob_v4 quat13_t;
    quat13_t.qw = quat12->qw * quat23->qw - quat12->qx * quat23->qx
            - quat12->qy * quat23->qy - quat12->qz * quat23->qz;
    quat13_t.qx = quat12->qw * quat23->qx + quat12->qx * quat23->qw
            + quat12->qy * quat23->qz - quat12->qz * quat23->qy;
    quat13_t.qy = quat12->qw * quat23->qy - quat12->qx * quat23->qz
            + quat12->qy * quat23->qw + quat12->qz * quat23->qx;
    quat13_t.qz = quat12->qw * quat23->qz + quat12->qx * quat23->qy
            - quat12->qy * quat23->qx + quat12->qz * quat23->qw;
    *quat13 = quat13_t;
}

void CvnQuatMultPos(rob_v4 *quat, rob_v3 *cur, rob_v3 *tar)
{
    rob_v3 temp;
    rob_v3 cur_t = *cur;
    temp.x = quat->qy * cur->z - quat->qz * cur->y;
    temp.y = quat->qz * cur->x - quat->qx * cur->z;
    temp.z = quat->qx * cur->y - quat->qy * cur->x;
    tar->x = cur_t.x + 2.0 * (quat->qw * temp.x + quat->qy * temp.z - quat->qz * temp.y);
    tar->y = cur_t.y + 2.0 * (quat->qw * temp.y + quat->qz * temp.x - quat->qx * temp.z);
    tar->z = cur_t.z + 2.0 * (quat->qw * temp.z + quat->qx * temp.y - quat->qy * temp.x);
}

void CvnRotMatReduction(rob_m44 mat44, rob_m33 mat33)
{
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            mat33[i][j] = mat44[i][j];
}

void CvnRotMatExtension(rob_m33 mat33, rob_m44 mat44)
{
    mat44[3][3] = 1;
    for (int i = 0; i < 3; ++i)
    {
        mat44[3][i] = 0;
        mat44[i][3] = 0;
        for (int j = 0; j < 3; ++j)
            mat44[i][j] = mat33[i][j];
    }
}

void CvnRotMatToSeven(rob_m44 mat, rob_v7 *seven)
{
    rob_m33 temp;
    seven->pos.x = mat[0][3];
    seven->pos.y = mat[1][3];
    seven->pos.z = mat[2][3];
    CvnRotMatReduction(mat, temp);
    CvnRotMatToQuat(temp, &seven->rot);
}

void CvnSevenToRotMat(rob_v7 *seven, rob_m44 mat)
{
    rob_m33 temp;
    CvnQuatToRotMat(&seven->rot, temp);
    CvnRotMatExtension(temp, mat);
    mat[0][3] = seven->pos.x;
    mat[1][3] = seven->pos.y;
    mat[2][3] = seven->pos.z;
}

void CvnSevenToInvSeven(rob_v7 *seven, rob_v7 *invSeven)
{
    CvnQuatToInvQuat(&seven->rot, &invSeven->rot);
    CvnQuatMultPos(&invSeven->rot, &seven->pos, &invSeven->pos);
    invSeven->pos.x = -invSeven->pos.x;
    invSeven->pos.y = -invSeven->pos.y;
    invSeven->pos.z = -invSeven->pos.z;
}

void CvnSevenMultSeven(rob_v7 *seven12, rob_v7 *seven23, rob_v7 *seven13)
{
    rob_v7 s12(*seven12), s23(*seven23);
    CvnQuatMultQuat(&s12.rot, &s23.rot, &seven13->rot);
    CvnQuatMultPos(&s12.rot, &s23.pos, &seven13->pos);
    seven13->pos.x += s12.pos.x;
    seven13->pos.y += s12.pos.y;
    seven13->pos.z += s12.pos.z;
}

void CvnSevenMultPos(rob_v7 *seven, rob_v3 *cur, rob_v3 *tar)
{
    CvnQuatMultPos(&seven->rot, cur, tar);
    tar->x += seven->pos.x;
    tar->y += seven->pos.y;
    tar->z += seven->pos.z;
}

void CvnRotMatToInvMat(rob_m33 mat, rob_m33 invMat)
{
    rob_v4 quat;
    CvnRotMatToQuat(mat, &quat);
    CvnQuatToInvQuat(&quat, &quat);
    CvnQuatToRotMat(&quat, invMat);
}

void CvnRotMatToInvMat(rob_m44 mat, rob_m44 invMat)
{
    rob_v7 seven;
    CvnRotMatToSeven(mat, &seven);
    CvnSevenToInvSeven(&seven, &seven);
    CvnSevenToRotMat(&seven, invMat);
}

void CvnRotMatMultMat(rob_m33 mat12, rob_m33 mat23, rob_m33 mat13)
{
    rob_v4 t12, t23, t13;
    CvnRotMatToQuat(mat12, &t12);
    CvnRotMatToQuat(mat23, &t23);
    CvnQuatMultQuat(&t12, &t23, &t13);
    CvnQuatToRotMat(&t13, mat13);
}

void CvnRotMatMultMat(rob_m44 mat12, rob_m44 mat23, rob_m44 mat13)
{
    rob_v7 t12, t23, t13;
    CvnRotMatToSeven(mat12, &t12);
    CvnRotMatToSeven(mat23, &t23);
    CvnSevenMultSeven(&t12, &t23, &t13);
    CvnSevenToRotMat(&t13, mat13);
}

void CvnRotMatMultPos(rob_m33 mat, rob_v3 *cur, rob_v3 *tar)
{
    rob_v4 temp;
    CvnRotMatToQuat(mat, &temp);
    CvnQuatMultPos(&temp, cur, tar);
}

void CvnRotMatMultPos(rob_m44 mat, rob_v3 *cur, rob_v3 *tar)
{
    rob_v7 temp;
    CvnRotMatToSeven(mat, &temp);
    CvnSevenMultPos(&temp, cur, tar);
}

void CvnRotMatCpyMat(rob_m33 dst, rob_m33 src)
{
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            dst[i][j] = src[i][j];
}

void CvnRotMatCpyMat(rob_m44 dst, rob_m44 src)
{
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            dst[i][j] = src[i][j];
}

void CvnRotMatTransMat(rob_m33 dst, rob_m33 src)
{
    rob_m33 temp;
    CvnRotMatCpyMat(temp, src);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            dst[i][j] = temp[j][i];
}

void CvnRotMatTransMat(rob_m44 dst, rob_m44 src)
{
    rob_m44 temp;
    CvnRotMatCpyMat(temp, src);
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            dst[i][j] = temp[j][i];
}

void CvnRotMatToUnit(rob_m33 mat)
{
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            mat[i][j] = (i == j) ? 1 : 0;
}

void CvnRotMatToUnit(rob_m44 mat)
{
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            mat[i][j] = (i == j) ? 1 : 0;
}

void CvnCreateXRotMat(rob_m33 mat, double val, bool deg)
{
    CvnRotMatToUnit(mat);
    double scale = deg ? RAD_TO_DEGREES : 1;
    mat[1][1] = std::cos(val / scale);
    mat[1][2] = -std::sin(val / scale);
    mat[2][1] = std::sin(val / scale);
    mat[2][2] = std::cos(val / scale);
}

void CvnCreateYRotMat(rob_m33 mat, double val, bool deg)
{
    CvnRotMatToUnit(mat);
    double scale = deg ? RAD_TO_DEGREES : 1;
    mat[0][0] = std::cos(val / scale);
    mat[0][2] = std::sin(val / scale);
    mat[2][0] = -std::sin(val / scale);
    mat[2][2] = std::cos(val / scale);
}

void CvnCreateZRotMat(rob_m33 mat, double val, bool deg)
{
    CvnRotMatToUnit(mat);
    double scale = deg ? RAD_TO_DEGREES : 1;
    mat[0][0] = std::cos(val / scale);
    mat[0][1] = -std::sin(val / scale);
    mat[1][0] = std::sin(val / scale);
    mat[1][1] = std::cos(val / scale);
}

void CvnCreateTRotMat(rob_m44 mat, rob_v3 *pos)
{
    CvnRotMatToUnit(mat);
    mat[0][3] = pos->x;
    mat[1][3] = pos->y;
    mat[2][3] = pos->z;
}

void CvnCreateXRotMat(rob_m44 mat, double val, bool deg)
{
    rob_m33 m;
    CvnCreateXRotMat(m, val, deg);
    CvnRotMatExtension(m, mat);
}

void CvnCreateYRotMat(rob_m44 mat, double val, bool deg)
{
    rob_m33 m;
    CvnCreateYRotMat(m, val, deg);
    CvnRotMatExtension(m, mat);
}

void CvnCreateZRotMat(rob_m44 mat, double val, bool deg)
{
    rob_m33 m;
    CvnCreateZRotMat(m, val, deg);
    CvnRotMatExtension(m, mat);
}

void CvnTwoPointsToZAxis(rob_v3 *pos1, rob_v3 *pos2, rob_v7 *seven)
{
    rob_m33 r;
    rob_v3 vec, tmp;
    rob_v4 trz, trx;
    *seven = rob_v7(0, 0, 0, 1, 0, 0, 0);
    if (pos1->x == pos2->x ||
            pos1->y == pos2->y) return;
    vec.x = pos1->x - pos2->x;
    vec.y = pos1->y - pos2->y;
    vec.z = pos1->z - pos2->z;
    double gamma = std::atan2(vec.x, vec.y);
    CvnCreateZRotMat(r, gamma, 0);
    CvnRotMatToQuat(r, &trz);
    CvnQuatMultPos(&trz, &vec, &tmp);
    double alpha = std::atan2(tmp.y, tmp.z);
    CvnCreateXRotMat(r, alpha, 0);
    CvnRotMatToQuat(r, &trx);
    CvnQuatMultQuat(&trx, &trz, &seven->rot);
    CvnQuatMultPos(&seven->rot, pos2, &tmp);
    gamma = std::atan2(tmp.x, tmp.y);
    CvnCreateZRotMat(r, gamma, 0);
    CvnRotMatToQuat(r, &trz);
    CvnQuatMultQuat(&trz, &seven->rot, &seven->rot);
    CvnQuatMultPos(&trz, &tmp, &tmp);
    seven->pos.x = -tmp.x;
    seven->pos.y = -tmp.y;
    seven->pos.z = -tmp.z;
}

void CvnVectorMultVector(rob_v3 *vec1, rob_v3 *vec2, double *res)
{
    *res = vec1->x * vec2->x + vec1->y * vec2->y + vec1->z * vec2->z;
}

void CvnVectorMultVector(rob_v3 *vec1, rob_v3 *vec2, rob_m33 res)
{
    res[0][0] = vec1->x * vec2->x;
    res[0][1] = vec1->x * vec2->y;
    res[0][2] = vec1->x * vec2->z;
    res[1][0] = vec1->y * vec2->x;
    res[1][1] = vec1->y * vec2->y;
    res[1][2] = vec1->y * vec2->z;
    res[2][0] = vec1->z * vec2->x;
    res[2][1] = vec1->z * vec2->y;
    res[2][2] = vec1->z * vec2->z;
}

bool CvnZYXEulerToQuat(rob_v3 *eul, rob_v4 *quat, bool deg)
{
    double scale = deg ? RAD_TO_DEGREES : 1;
    double edge = eul->y / scale;
    if (edge > 1.5707963 || edge < -1.5707963)
    {
        *quat = rob_v4(1, 0, 0, 0);
        return false;
    }

    rob_m33 mx, my, mz;
    CvnCreateXRotMat(mx, eul->x, deg);
    CvnCreateYRotMat(my, eul->y, deg);
    CvnCreateZRotMat(mz, eul->z, deg);
    CvnRotMatMultMat(mz, my, my);
    CvnRotMatMultMat(my, mx, mx);
    CvnRotMatToQuat(mx, quat);
    return true;
}

bool CvnQuatToZYXEuler(rob_v4 *quat, rob_v3 *eul, bool deg)
{
    double scale = deg ? RAD_TO_DEGREES : 1;
    double edge = quat->qw * quat->qy - quat->qx * quat->qz;
    if ((float)edge > 0.5 || (float)edge < -0.5)
    {
        *eul = rob_v3(0, 0, 0);
        return false;
    }

    double qw2 = std::pow(quat->qw, 2);
    double qx2 = std::pow(quat->qx, 2);
    double qy2 = std::pow(quat->qy, 2);
    double qz2 = std::pow(quat->qz, 2);
    eul->x = std::atan2(2.0 * (quat->qw * quat->qx + quat->qy * quat->qz),
                        qw2 - qx2 - qy2 + qz2);
    eul->y = std::asin(2.0 * (quat->qw * quat->qy - quat->qx * quat->qz));
    eul->z = std::atan2(2.0 * (quat->qw * quat->qz + quat->qx * quat->qy),
                        qw2 + qx2 - qy2 - qz2);
    if (_isnan(eul->y))
    {
        *eul = rob_v3(0, 0, 0);
        return false;
    }
    eul->x = eul->x * scale;
    eul->y = eul->y * scale;
    eul->z = eul->z * scale;
    return true;
}

bool CvnXYZEulerToQuat(rob_v3 *eul, rob_v4 *quat, bool deg)
{
    double scale = deg ? RAD_TO_DEGREES : 1;
    double edge = eul->y / scale;
    if (edge > 1.5707963 || edge < -1.5707963)
    {
        *quat = rob_v4(1, 0, 0, 0);
        return false;
    }

    rob_m33 mx, my, mz;
    CvnCreateXRotMat(mx, eul->x, deg);
    CvnCreateYRotMat(my, eul->y, deg);
    CvnCreateZRotMat(mz, eul->z, deg);
    CvnRotMatMultMat(mx, my, my);
    CvnRotMatMultMat(my, mz, mz);
    CvnRotMatToQuat(mz, quat);
    return true;
}

bool CvnQuatToXYZEuler(rob_v4 *quat, rob_v3 *eul, bool deg)
{
    double scale = deg ? RAD_TO_DEGREES : 1;
    double edge = quat->qw * quat->qy + quat->qx * quat->qz;
    if ((float)edge > 0.5 || (float)edge < -0.5)
    {
        *eul = rob_v3(0, 0, 0);
        return false;
    }

    double qw2 = std::pow(quat->qw, 2);
    double qx2 = std::pow(quat->qx, 2);
    double qy2 = std::pow(quat->qy, 2);
    double qz2 = std::pow(quat->qz, 2);
    eul->x = std::atan2(2.0 * (quat->qw * quat->qx - quat->qy * quat->qz),
                        qw2 - qx2 - qy2 + qz2);
    eul->y = std::asin(2.0 * (quat->qw * quat->qy + quat->qx * quat->qz));
    eul->z = std::atan2(2.0 * (quat->qw * quat->qz - quat->qx * quat->qy),
                        qw2 + qx2 - qy2 - qz2);
    if (_isnan(eul->y))
    {
        *eul = rob_v3(0, 0, 0);
        return false;
    }
    eul->x = eul->x * scale;
    eul->y = eul->y * scale;
    eul->z = eul->z * scale;
    return true;
}

double CvnQuatToNorm(rob_v4 *quat)
{
    double qw2 = std::pow(quat->qw, 2);
    double qx2 = std::pow(quat->qx, 2);
    double qy2 = std::pow(quat->qy, 2);
    double qz2 = std::pow(quat->qz, 2);
    double base = std::sqrt(qw2 + qx2 + qy2 + qz2);
    quat->qw = quat->qw / base;
    quat->qx = quat->qx / base;
    quat->qy = quat->qy / base;
    quat->qz = quat->qz / base;
    return base;
}

double CvnVectorToLength(rob_v3 *vec)
{
    double x2 = std::pow(vec->x, 2);
    double y2 = std::pow(vec->y, 2);
    double z2 = std::pow(vec->z, 2);
    return std::sqrt(x2 + y2 + z2);
}
