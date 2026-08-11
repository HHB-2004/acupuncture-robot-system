#include "robStewart.h"

RobStewart::RobStewart(QObject *parent) : QObject(parent)
{
    bInitialled = false;
    bTransRatio = false;
    bCalculate = false;
    memset(mMotions, 0, 6*sizeof(double));
    memset(mGuideVector, 0, 3*sizeof(double));
    memset(mTranslation, 0, 3*sizeof(double));
    memset(mRotation, 0, 3*sizeof(double));
    memset(mGesture, 0, 6*sizeof(double));
    memset(mLastGes, 0, 6*sizeof(double));
}

//The parameter 'staTrans' is the offset of marker coordinate relative to the dynamic
//platform coordinate, and 'dynEular' is the rotation (order: RX, RY, RZ) for marker
//coordinate rotating around itself to get new pose as the same as dynamic platform.
void RobStewart::initMarkerOffset(double ix, double iy, double iz,
                                  double idegx, double idegy, double idegz)
{
    rob_v4 quat;
    rob_v3 eul(idegx, idegy, idegz); //X-Y-Z static = Z-Y-X dynamic
    CvnXYZEulerToQuat(&eul, &quat, 1); //fix coordinate, rotate points, new points in old coordinate
    mMarkerOffset.pos = rob_v3(ix, iy, iz); //fix points, translate coordinate, old points in new coordinate
    CvnQuatToInvQuat(&quat, &mMarkerOffset.rot); //fix points, rotate coordinate, old points in new coordinate
}

void RobStewart::initTransRatio(double line, double times, double reduc, double conv)
{
    bTransRatio = true;
    memset(mMotions, 0, 6*sizeof(double));
    if (line && times && reduc && conv)
        mTransPulse = line * times * reduc / conv;
    else bTransRatio = false;
}

void RobStewart::initGeometricPara(double r0, double r1, double deg0, double deg1,
                                   double lmin, double lmax, double lpos)
{
    mUpRadius = r0 < 0 ? 0 : r0;
    mDownRadius = r1 < 0 ? 0 : r1;
    mConvergence = deg0 / 2.;
    mDivergence = deg1 / 2.;
    mLinkLengthMin = lmin < 0 ? 0 : lmin;
    mLinkLengthMax = lmax < lmin ? lmin : lmax;
    memset(mGuideVector, 0, 3*sizeof(double));
    memset(mTranslation, 0, 3*sizeof(double));
    memset(mRotation, 0, 3*sizeof(double));
    memset(mGesture, 0, 6*sizeof(double));
    memset(mLastGes, 0, 6*sizeof(double));
    if (lpos < mLinkLengthMin || lpos > mLinkLengthMax)
        mLinkPosition = (lmin + lmax) / 2.;
    else mLinkPosition = lpos;

    mUpPoint[0].x = mUpRadius * std::cos(mConvergence/RAD_TO_DEGREES);
    mUpPoint[0].y = mUpRadius * std::sin(mConvergence/RAD_TO_DEGREES);
    mDownPoint[0].x = mDownRadius * std::cos(mDivergence/RAD_TO_DEGREES);
    mDownPoint[0].y = mDownRadius * std::sin(mDivergence/RAD_TO_DEGREES);
    mPlatPosition = std::sqrt(std::pow(mLinkPosition, 2)-std::pow(mUpPoint[0].x-mDownPoint[0].x, 2)
            -std::pow(mUpPoint[0].y-mDownPoint[0].y, 2)); //the z coordinate of basic platform

    mUpPoint[0].z = 0;
    mUpPoint[1] = rob_v3(mUpRadius * std::cos((120-mConvergence)/RAD_TO_DEGREES), mUpRadius * std::sin((120-mConvergence)/RAD_TO_DEGREES), 0);
    mUpPoint[2] = rob_v3(mUpRadius * std::cos((120+mConvergence)/RAD_TO_DEGREES), mUpRadius * std::sin((120+mConvergence)/RAD_TO_DEGREES), 0);
    mUpPoint[3] = rob_v3(mUpRadius * std::cos((-120-mConvergence)/RAD_TO_DEGREES), mUpRadius * std::sin((-120-mConvergence)/RAD_TO_DEGREES), 0);
    mUpPoint[4] = rob_v3(mUpRadius * std::cos((-120+mConvergence)/RAD_TO_DEGREES), mUpRadius * std::sin((-120+mConvergence)/RAD_TO_DEGREES), 0);
    mUpPoint[5] = rob_v3(mUpRadius * std::cos(-mConvergence/RAD_TO_DEGREES), mUpRadius * std::sin(-mConvergence/RAD_TO_DEGREES), 0);

    mDownPoint[0].z = -mPlatPosition;
    mDownPoint[1] = rob_v3(mDownRadius * std::cos((120-mDivergence)/RAD_TO_DEGREES), mDownRadius * std::sin((120-mDivergence)/RAD_TO_DEGREES), -mPlatPosition);
    mDownPoint[2] = rob_v3(mDownRadius * std::cos((120+mDivergence)/RAD_TO_DEGREES), mDownRadius * std::sin((120+mDivergence)/RAD_TO_DEGREES), -mPlatPosition);
    mDownPoint[3] = rob_v3(mDownRadius * std::cos((-120-mDivergence)/RAD_TO_DEGREES), mDownRadius * std::sin((-120-mDivergence)/RAD_TO_DEGREES), -mPlatPosition);
    mDownPoint[4] = rob_v3(mDownRadius * std::cos((-120+mDivergence)/RAD_TO_DEGREES), mDownRadius * std::sin((-120+mDivergence)/RAD_TO_DEGREES), -mPlatPosition);
    mDownPoint[5] = rob_v3(mDownRadius * std::cos(-mDivergence/RAD_TO_DEGREES), mDownRadius * std::sin(-mDivergence/RAD_TO_DEGREES), -mPlatPosition);

    if (r0 && r1 && mLinkLengthMax > mLinkLengthMin)
        bInitialled = true;
    else bInitialled = false;
}

void RobStewart::setCalculateLocked(bool enable)
{
    bCalculate = !enable;
}

bool RobStewart::getCalculateLockedState()
{
    return bCalculate;
}

bool RobStewart::configBodyGesture(double *ops, double *ope)
{
    if (ops == NULL || ope == NULL)
        return false;
    memset(mGuideVector, 0, 3*sizeof(double));
    rob_v3 ps(ops), pe(ope), vini; //in marker coordinate
    CvnSevenMultPos(&mMarkerOffset, &ps, &ps); //in robot coordinate
    CvnSevenMultPos(&mMarkerOffset, &pe, &pe);
    mInitStart = ps.z < pe.z ? pe : ps;
    mInitEnd = ps.z < pe.z ? ps : pe;
    vini.x = mInitStart.x - mInitEnd.x; //body vector
    vini.y = mInitStart.y - mInitEnd.y;
    vini.z = mInitStart.z - mInitEnd.z;
    double dini = CvnVectorToLength(&vini); //length of vector
    if (!dini) return false;

    mGuideVector[0] = std::atan2(vini.z, vini.y) * RAD_TO_DEGREES;
    mGuideVector[1] = std::atan2(vini.x, vini.z) * RAD_TO_DEGREES;
    mGuideVector[2] = std::atan2(vini.y, vini.x) * RAD_TO_DEGREES;
    for (int i = 0; i < 3; ++i)
    {
        int sign = mGuideVector[i] < 0 ? -1 : 1;
        mGuideVector[i] = int(100*mGuideVector[i]+0.5*sign)/100.0; //calculate degrees
    }
    CvnTwoPointsToZAxis(&mInitStart, &mInitEnd, &mInitGesture); //rotate vector to z axis
    return true;
}

void RobStewart::recordLastGestureAfterCalculate()
{
    memcpy(&mLastGes[0], mTranslation, 3*sizeof(double));
    memcpy(&mLastGes[3], mRotation, 3*sizeof(double));
}

void RobStewart::clearLastGestureAfterCalculate()
{
    memset(mLastGes, 0, 6*sizeof(double));
}

bool RobStewart::calculatePlatGesture(double *cps, double *cpe, bool adapt)
{
    if (cps == NULL || cpe == NULL/* || !bCalculate*/)
        return false;

//test--------------------------------------------------
//    double testp[] = {-30.8088, 8.99581, 0};
//    double testq[] = {0, 0.180126, 0.016143};
//    memcpy(&mLastGes[0], testp, 3*sizeof(double));
//    memcpy(&mLastGes[3], testq, 3*sizeof(double));

////    double cpst[] = {-74.237868012, 6.630781014, -239.054746593};
////    double cpet[] = {-58.751330540, 5.863063212, -281.262145158};
//    double cpst[] = {-80.255484580, 2.732690915, -227.852187100};
//    double cpet[] = {-72.844241956, 2.826821937, -272.201125634};
//    memcpy(cps, cpst, 3*sizeof(double));
//    memcpy(cpe, cpet, 3*sizeof(double));
//-------------------------------------------------------

    double v[3];
    rob_v7 seven;
    rob_v4 laquat;
    rob_v3 ps(cps), pe(cpe), vcur; //in marker coordinate
    rob_v3 pts, pte, eul, lapos(&mLastGes[0]), laeul(&mLastGes[3]);

    CvnSevenMultPos(&mMarkerOffset, &ps, &ps); //in robot coordinate
    CvnSevenMultPos(&mMarkerOffset, &pe, &pe);

    //add offset
//    rob_m44 matt = {{0.999995, 8.85757e-007, 0.00314379, -30.8088},
//                    {0, 1, -0.000281748, 8.99581},
//                    {-0.00314379, 0.000281747, 0.999995, 0},
//                    {0, 0, 0, 1}};
//    CvnZYXEulerToQuat(&laeul, &laquat, 0);

//    rob_v7 laseven(lapos, laquat);
//CvnRotMatToSeven(matt, &laseven);
//    CvnSevenToRotMat(&laseven, matt);
//    PrintElements(matt);

//    CvnSevenToInvSeven(&laseven, &laseven);
//    CvnSevenMultPos(&laseven, &ps, &ps); //in robot coordinate
//    CvnSevenMultPos(&laseven, &pe, &pe);

//    PrintElements(&ps);
//    PrintElements(&pe);

    pts = ps.z < pe.z ? pe : ps;
    pte = ps.z < pe.z ? ps : pe;
    v[0] = vcur.x = pts.x - pte.x; //body vector
    v[1] = vcur.y = pts.y - pte.y;
    v[2] = vcur.z = pts.z - pte.z;
    double dcur = CvnVectorToLength(&vcur); //length of vector
    if (!dcur) return false;

    CvnTwoPointsToZAxis(&pts, &pte, &seven); //rotate vector to z axis
    CvnSevenToInvSeven(&seven, &seven);
    CvnSevenMultSeven(&seven, &mInitGesture, &mTransGesture); //rotate original guide to target
    CvnQuatToZYXEuler(&mTransGesture.rot, &eul, 1); //get euler angles in degree
    mRotation[0] = eul.x;
    mRotation[1] = eul.y;
    mRotation[2] = eul.z;
    for (int i = 0; i < 3; ++i)
        mRotation[i] = std::abs(mRotation[i]) < 1e-5 ? 0 : mRotation[i];

    double scale = (mInitEnd.z - pte.z) / vcur.z;
    mTransGesture.pos.x += scale * vcur.x;
    mTransGesture.pos.y += scale * vcur.y;
    mTransGesture.pos.z += scale * vcur.z;

    bool right(true);
    if (adapt)
        right = selfAdaptPosition(v, 300, 3);
    mTranslation[0] = mTransGesture.pos.x;
    mTranslation[1] = mTransGesture.pos.y;
    mTranslation[2] = mTransGesture.pos.z;
    for (int i = 0; i < 3; ++i)
        mTranslation[i] = std::abs(mTranslation[i]) < 1e-5 ? 0 : mTranslation[i];
    if (!right) return false;
    return true;
}

bool RobStewart::kinematics(double d0, double d1, double d2, double d3, double d4, double d5)
{
    if (!bInitialled) return false;
    double goal[] = {
        d0 + mLinkPosition, d1 + mLinkPosition,
        d2 + mLinkPosition, d3 + mLinkPosition,
        d4 + mLinkPosition, d5 + mLinkPosition};
    memset(mGesture, 0, 6*sizeof(double));
    for (int i = 0; i < STEWART_NODES; ++i)
        if (goal[i] > mLinkLengthMax || goal[i] < mLinkLengthMin)
            return false;

    int count(5000);
    double nextPos[6], calGoal(0);
    memset(nextPos, 0, 6*sizeof(double));
    memcpy(gLength, goal, 6*sizeof(double));
    calGoal = getGoalFunctionValue(nextPos);
    while (calGoal > 1e-5)
    {
        count = count - 1;
        if (count < 0) return false;
        getNextPose(nextPos);
        calGoal = getGoalFunctionValue(nextPos);
    }
    memcpy(mGesture, nextPos, 6*sizeof(double));
    for (int i = 0; i < 3; ++i)
        mGesture[i+3] *= RAD_TO_DEGREES;
    for (int i = 0; i < STEWART_NODES; ++i)
        mGesture[i] = std::abs(mGesture[i]) < 1e-5 ? 0 : mGesture[i];
    return true;
}

//The parameter 'trans' is the increments for the initial dynamic platform coordinate,
//and 'quat' is the rotation relative to basic coordinate.
bool RobStewart::invKinematics(double x, double y, double z, double rx, double ry, double rz)
{
    if (!bInitialled) return false;

    rob_v4 quat;
    rob_v3 tup(rx, ry, rz), np;
    CvnZYXEulerToQuat(&tup, &quat, 1);
    for (int i = 0; i < STEWART_NODES; ++i)
    {
        CvnQuatMultPos(&quat, &mUpPoint[i], &np);
        tup.x = np.x - mDownPoint[i].x + x;
        tup.y = np.y - mDownPoint[i].y + y;
        tup.z = np.z - mDownPoint[i].z + z;
        double len = CvnVectorToLength(&tup);
        if (len > mLinkLengthMax || len < mLinkLengthMin)
            return false;
        else mMotions[i] = len - mLinkPosition;
//        std::cout << len << std::endl;
    }
    return true;
}

double* RobStewart::getGuidePrDegree()
{
    return mGuideVector;
}

double* RobStewart::getInvKineTrans()
{
    return mTranslation;
}

double* RobStewart::getInvKineRota()
{
    return mRotation;
}

double* RobStewart::getKineGesture()
{
    return mGesture;
}

double* RobStewart::getLastGesture()
{
    return mLastGes;
}

long RobStewart::getZeroPulse(bool reverse)
{
    if (!bInitialled || !bTransRatio)
        return 0;
    if (reverse)
        return long((mLinkLengthMin - mLinkPosition) * mTransPulse + 0.5);
    else return long((mLinkPosition - mLinkLengthMin) * mTransPulse + 0.5);
}

long RobStewart::getMotionPulse(int nID, bool reverse)
{
    if (!bInitialled || !bTransRatio)
        return 0;
    if (nID < 1 || nID > 6)
        return 0;
    int sign(1);
    if (mMotions[nID-1] < 0)
        sign = -1;
    if (reverse)
        return long(-(0.5 * sign + mMotions[nID-1] * mTransPulse));
    else return long(0.5 * sign + mMotions[nID-1] * mTransPulse);
}

bool RobStewart::checkPulseInRange(long pulse)
{
    if (!bInitialled || !bTransRatio)
        return false;
    double tar = pulseToDistance(pulse) + mLinkPosition;
    if (tar < mLinkLengthMin || tar > mLinkLengthMax)
        return false;
    else return true;
}

long RobStewart::distanceToPulse(double distance)
{
    if (!bTransRatio) return 0;
    double dis = distance < 0 ? -0.5 : 0.5;
    return long((distance * mTransPulse) + dis);
}

double RobStewart::pulseToDistance(long pulse)
{
    if (!bTransRatio || !mTransPulse)
        return 0;
    return double(pulse / mTransPulse);
}

bool RobStewart::selfAdaptPosition(double *dir, double edge, double step)
{
    edge = std::abs(edge);
    step = std::abs(step);
    if (!step) return false;

    bool right, detect(false);
    rob_v3 orien(dir), delta, npos, rec;
    double len, cmax(0), bmax, search(edge);
    len = CvnVectorToLength(&orien);
    if (!len) return false;
    bmax = mLinkLengthMax - mLinkLengthMin;

    while (search > -edge)
    {
        delta.x = mTransGesture.pos.x + search * orien.x / len;
        delta.y = mTransGesture.pos.y + search * orien.y / len;
        delta.z = mTransGesture.pos.z + search * orien.z / len;
        cmax = 0; //record the new maximum offset
        right = true;
        search -= step;
        for (int i = 0; i < STEWART_NODES; ++i)
        {
            CvnQuatMultPos(&mTransGesture.rot, &mUpPoint[i], &npos);
            npos.x += delta.x - mDownPoint[i].x;
            npos.y += delta.y - mDownPoint[i].y;
            npos.z += delta.z - mDownPoint[i].z;
            len = CvnVectorToLength(&npos);
            cmax = std::max(cmax, std::abs(len - mLinkPosition));
            if (len > mLinkLengthMax || len < mLinkLengthMin)
                right = false;
        }
//        std::cout << right << " " << cmax << std::endl;
        if (right && bmax > cmax) //translation effective
        {
            detect = true;
            rec = delta;
            bmax = cmax;
        }
        if (detect && !right) break; //the rest parts must be unuseful
    }
    mTransGesture.pos = rec;
    if (bmax < mLinkLengthMax - mLinkLengthMin)
        return true;
    return false;
}

double RobStewart::getGoalFunctionValue(double *pos)
{
    double temp[6];
    memcpy(temp, pos, 6*sizeof(double));
    getRotateTransform(&temp[3]); //euler angles
    getRodLength(pos, temp);
    for(int i = 0; i < STEWART_NODES; ++i)
        temp[i] = gLength[i] - temp[i];
    return std::sqrt(temp[0] * temp[0] + temp[1] * temp[1] + temp[2] * temp[2]
            + temp[3] * temp[3] + temp[4] * temp[4] + temp[5] * temp[5]);
}

void RobStewart::getRotateTransform(double *euler)
{
    rob_v3 eul(euler);
    CvnZYXEulerToQuat(&eul, &mKineTemp, 0);
}

void RobStewart::getRodLength(double *iter, double *len)
{
    rob_v3 temp;
    for (int i = 0; i < STEWART_NODES; ++i)
    {
        CvnQuatMultPos(&mKineTemp, &mUpPoint[i], &temp);
        temp.x += iter[0] - mDownPoint[i].x;
        temp.y += iter[1] - mDownPoint[i].y;
        temp.z += iter[2] - mDownPoint[i].z;
        len[i] = CvnVectorToLength(&temp);
    }
}

void RobStewart::getNextPose(double *next)
{
    double dx[6], dy[6], dz[6];
    double drx[6], dry[6], drz[6];
    getJacobiXYZ(next, dx, dy, dz); //use radian
    getJacobiAlpha(next, drx);
    getJacobiBeta(next, dry);
    getJacobiGamma(next, drz);
    cusmat Jacobi(STEWART_NODES, 6);
    for (int i = 0; i < STEWART_NODES; ++i)
    {
        Jacobi.insert(i, 0, dx[i]);
        Jacobi.insert(i, 1, dy[i]);
        Jacobi.insert(i, 2, dz[i]);
        Jacobi.insert(i, 3, drx[i]);
        Jacobi.insert(i, 4, dry[i]);
        Jacobi.insert(i, 5, drz[i]);
    }
    double tpLength[6];
    cusmat len(6, 1), func(6, 1);
    getRotateTransform(&next[3]);
    getRodLength(next, tpLength);
    for(int i = 0; i < STEWART_NODES; ++i)
        len.insert(i, 0, gLength[i] - tpLength[i]);
    cusopr::InvertMatrix(&Jacobi, &Jacobi);
    cusopr::MultiplyMatrix(&Jacobi, &len, &func);
    memcpy(tpLength, next, 6*sizeof(double));
    for(int i = 0; i < STEWART_NODES; ++i)
        next[i] = tpLength[i] - func.extract(i, 0);
}

void RobStewart::getJacobiXYZ(double *gest, double *x, double *y, double *z)
{
    double vector[3];
    double sx(std::sin(gest[3])), cx(std::cos(gest[3]));
    double sy(std::sin(gest[4])), cy(std::cos(gest[4]));
    double sz(std::sin(gest[5])), cz(std::cos(gest[5]));
    rob_v3 x_mat(cx*cy, cx*sy*sz-sx*cz, cx*sy*cz+sx*sz);
    rob_v3 y_mat(sx*cy, sx*sy*sz+cx*cz, sx*sy*cz-cx*sz);
    rob_v3 z_mat(-sy, cy*sz, cy*cz);
    for (int i = 0; i < STEWART_NODES; ++i)
    {
        CvnVectorMultVector(&x_mat, &mUpPoint[i], &vector[0]);
        CvnVectorMultVector(&y_mat, &mUpPoint[i], &vector[1]);
        CvnVectorMultVector(&z_mat, &mUpPoint[i], &vector[2]);
        x[i] = gest[0] - mDownPoint[i].x + vector[0];
        y[i] = gest[1] - mDownPoint[i].y + vector[1];
        z[i] = gest[2] - mDownPoint[i].z + vector[2];
        x[i] *= -2;
        y[i] *= -2;
        z[i] *= -2;
    }
}

void RobStewart::getJacobiAlpha(double *gest, double *alpha)
{
    double vector[3], extra[3];
    double sx(std::sin(gest[3])), cx(std::cos(gest[3]));
    double sy(std::sin(gest[4])), cy(std::cos(gest[4]));
    double sz(std::sin(gest[5])), cz(std::cos(gest[5]));
    rob_v3 x_mat(cx*cy, cx*sy*sz-sx*cz, cx*sy*cz+sx*sz);
    rob_v3 y_mat(sx*cy, sx*sy*sz+cx*cz, sx*sy*cz-cx*sz);
    rob_v3 z_mat(-sy, cy*sz, cy*cz);
    rob_v3 x_ext(0, sx*sz+cx*cz*sy, cz*sx-cx*sy*sz);
    rob_v3 y_ext(0, cx*sz-cz*sx*sy, cx*cz+sx*sy*sz);
    rob_v3 z_ext(0, cy*cz, -cy*sz);
    for (int i = 0; i < STEWART_NODES; ++i)
    {
        CvnVectorMultVector(&x_mat, &mUpPoint[i], &vector[0]);
        CvnVectorMultVector(&y_mat, &mUpPoint[i], &vector[1]);
        CvnVectorMultVector(&z_mat, &mUpPoint[i], &vector[2]);
        CvnVectorMultVector(&x_ext, &mUpPoint[i], &extra[0]);
        CvnVectorMultVector(&y_ext, &mUpPoint[i], &extra[1]);
        CvnVectorMultVector(&z_ext, &mUpPoint[i], &extra[2]);
        alpha[i] = extra[0] * (gest[0] - mDownPoint[i].x + vector[0])
                - extra[1] * (gest[1] - mDownPoint[i].y + vector[1])
                + extra[2] * (gest[2] - mDownPoint[i].z + vector[2]);
        alpha[i] *= -2;
    }
}

void RobStewart::getJacobiBeta(double *gest, double *beta)
{
    double vector[3], extra[3];
    double sx(std::sin(gest[3])), cx(std::cos(gest[3]));
    double sy(std::sin(gest[4])), cy(std::cos(gest[4]));
    double sz(std::sin(gest[5])), cz(std::cos(gest[5]));
    rob_v3 x_mat(cx*cy, cx*sy*sz-sx*cz, cx*sy*cz+sx*sz);
    rob_v3 y_mat(sx*cy, sx*sy*sz+cx*cz, sx*sy*cz-cx*sz);
    rob_v3 z_mat(-sy, cy*sz, cy*cz);
    rob_v3 x_ext(-cx*sy, cx*cy*sz, cx*cy*cz);
    rob_v3 y_ext(-sx*sy, sx*cy*sz, sx*cy*cz);
    rob_v3 z_ext(cy, sy*sz, sy*cz);
    for (int i = 0; i < STEWART_NODES; ++i)
    {
        CvnVectorMultVector(&x_mat, &mUpPoint[i], &vector[0]);
        CvnVectorMultVector(&y_mat, &mUpPoint[i], &vector[1]);
        CvnVectorMultVector(&z_mat, &mUpPoint[i], &vector[2]);
        CvnVectorMultVector(&x_ext, &mUpPoint[i], &extra[0]);
        CvnVectorMultVector(&y_ext, &mUpPoint[i], &extra[1]);
        CvnVectorMultVector(&z_ext, &mUpPoint[i], &extra[2]);
        beta[i] = extra[0] * (gest[0] - mDownPoint[i].x + vector[0])
                + extra[1] * (gest[1] - mDownPoint[i].y + vector[1])
                - extra[2] * (gest[2] - mDownPoint[i].z + vector[2]);
        beta[i] *= -2;
    }
}

void RobStewart::getJacobiGamma(double *gest, double *gamma)
{
    double vector[3];
    double sx(std::sin(gest[3])), cx(std::cos(gest[3]));
    double sy(std::sin(gest[4])), cy(std::cos(gest[4]));
    double sz(std::sin(gest[5])), cz(std::cos(gest[5]));
    rob_v3 x_mat(cx*cy, cx*sy*sz-sx*cz, cx*sy*cz+sx*sz);
    rob_v3 y_mat(sx*cy, sx*sy*sz+cx*cz, sx*sy*cz-cx*sz);
    for (int i = 0; i < STEWART_NODES; ++i)
    {
        CvnVectorMultVector(&x_mat, &mUpPoint[i], &vector[0]);
        CvnVectorMultVector(&y_mat, &mUpPoint[i], &vector[1]);
        gamma[i] = vector[0] * (gest[1] - mDownPoint[i].y + vector[1])
                - vector[1] * (gest[0] - mDownPoint[i].x + vector[0]);
        gamma[i] *= -2;
    }
}
