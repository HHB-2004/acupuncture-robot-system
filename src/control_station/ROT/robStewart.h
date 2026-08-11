#ifndef ROBSTEWART_H
#define ROBSTEWART_H

#include <QObject>
#include <cusopr.h>
#include <moperate.h>

#define STEWART_NODES 6

class RobStewart : public QObject
{
public:
    explicit RobStewart(QObject *parent = 0);
    ~RobStewart() { }

public:
    void initMarkerOffset(double ix, double iy, double iz,
                          double idegx, double idegy, double idegz);
    void initTransRatio(double line, double times, double reduc, double conv);
    void initGeometricPara(double r0, double r1, double deg0, double deg1,
                           double lmin, double lmax, double lpos = -1);
    void recordLastGestureAfterCalculate();
    void clearLastGestureAfterCalculate();
    void setCalculateLocked(bool enable);
    bool getCalculateLockedState();
    bool configBodyGesture(double *ops, double *ope);
    bool calculatePlatGesture(double *cps, double *cpe, bool adapt = 1);
    bool kinematics(double d0, double d1, double d2, double d3, double d4, double d5);
    bool invKinematics(double x, double y, double z, double rx, double ry, double rz); //relative to basic coordinate

    double* getGuidePrDegree();
    double* getInvKineTrans();
    double* getInvKineRota();
    double* getKineGesture();
    double* getLastGesture();
    long getZeroPulse(bool reverse);
    long getMotionPulse(int nID, bool reverse);

    bool checkPulseInRange(long pulse);
    long distanceToPulse(double distance);
    double pulseToDistance(long pulse);

private:
    bool selfAdaptPosition(double *dir, double edge, double step);
    double getGoalFunctionValue(double *pos);
    void getRotateTransform(double *euler);
    void getRodLength(double *iter, double *len);
    void getNextPose(double *next);
    void getJacobiXYZ(double *gest, double *x, double *y, double *z);
    void getJacobiAlpha(double *gest, double *alpha);
    void getJacobiBeta(double *gest, double *beta);
    void getJacobiGamma(double *gest, double *gamma);

private:
    double mGuideVector[3];
    double mTranslation[3];
    double mRotation[3];
    double mGesture[6];
    double mLastGes[6];
    rob_v3 mInitStart;
    rob_v3 mInitEnd;
    rob_v7 mInitGesture;
    rob_v7 mTransGesture;

private:
    bool bInitialled;
    bool bTransRatio;
    bool bCalculate;

private:
    rob_v4 mKineTemp;
    double gLength[6];


private:
    double mTransPulse;
    double mMotions[6];
    rob_v3 mUpPoint[6];
    rob_v3 mDownPoint[6];
    rob_v7 mMarkerOffset;

private:
    double mUpRadius;
    double mDownRadius;
    double mConvergence;
    double mDivergence;
    double mLinkLengthMin;
    double mLinkLengthMax;
    double mLinkPosition;
    double mPlatPosition;

};

#endif // ROBSTEWART_H
