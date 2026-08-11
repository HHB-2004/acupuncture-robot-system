#ifndef MISSIONPLAN_H
#define MISSIONPLAN_H

#include <QObject>
#include <QTimer>
#include <QtNetwork>
#include "crealtimecommunication.h"

class MissionPlan : public QObject
{
    Q_OBJECT
public:
    explicit MissionPlan(QObject *parent = 0);
	~MissionPlan();

public:
    bool UR_BuildConnection(const char *address); // UR realtime port: 30003
    bool UR_CloseConnection();
    bool UR_GetConnectionState();
    void UR_ReadJointCurrent(double *curr);
    void UR_ReadToolPosition(double *pos); //6 spaces
    void UR_ReadToolrad(double *pos); //6 spaces
    void UR_ReadToolVelocity(double *vel);
    void UR_ReadToolAccelerate(double *acc);
    void UR_ReadEndForce(double *force);
    void UR_ReadJointSpeed(double *speed);
    void UR_ReadJointDegree(double *degree);
    void UR_ReadTemperature(double *temper);
    double UR_ReadLinearMomentum();
    double UR_CalculateEndOffset(vec6UR &points, double *offset);
    void UR_WriteCommandQueue(const char *command);
    std::string UR_GetSocketError();
    bool UR_WriteTextDataIntoMemory(const char *file, const char *tag, int group, bool filter); //group only 0 and 1
    bool UR_WriteTextDataIntoMemory6(const char *file, const char *tag, int group, bool filter); //group only 0 and 1
    int UR_GetDataSizeInMemory(int group = 0);
    int UR_GetDataSizeInMemory6(int group=0);
    bool UR_GetDataFromMemory(double *data, int memory, int group = 0);
    bool UR_GetDataFromMemory6(double *data, int memory, int group = 0);
    bool UR_GetDataVectorFromMemory(vec3UR &vector, int group = 0);
    bool UR_GetNormalDirectionL2U(vec3UR &normal, bool reverse = 0);
    bool UR_CalculateTruncatedSurface(vec3UR &surface, const vec3UR &normal, const vec3UR &cutter);
    bool UR_SurfaceMoveAlongNormalDirection(vec3UR &point, const vec3UR &normal, double distance);
    int UR_PathInterpolation(const vec3UR &upper, const vec3UR &lower, vec3UR &result, double maxstep = 0.5);
    bool UR_CalculateDepth(const vec3UR &upper, const vec3UR &lower, vec1UR &result, int layer = 2);
    double UR_VirtualForceController(double depth, double vforce, double cm = 0.5, double r = 2);

    void UR_MoveToPosition(sixUR target, double v = 10, double r = 2);
    void UR_StopMoving();
    void UR_PowerDown();

    bool UR_ConvertMatrixToPosture(matUR matrix, double *posture);
    bool UR_ConvertPostureToQuaternion(double *posture, quatUR quaternion);
    bool UR_ConvertQuaternionToMatrix(quatUR quaternion, matUR matrix, bool invert = 0);

public:
    void printElement(const char *name, const vec3UR &data)
    {
        std::cout << QString(name).toStdString() << std::endl;
        for (int i = 0; i < data.size(); ++i)
            std::cout << data.at(i)[0] << ", " << data.at(i)[1] << ", " << data.at(i)[2] << std::endl;
        std::cout << std::endl;
    }

public:
    QTimer* GetStateCycleTimer() { return cycle; }
    CRealtimeCommunication* GetCommand() { return ur; }

private:
    double __calculateDistance(const Coordinate &a, const Coordinate &b);
    double __calculatePivot(vec3UR &points);//calculate matrix of tool registration with error
    void __initialPivot(vec3UR &points, double *pivot);//initial the original data
    void __toolRelative(vec6UR &points, double *offset);//calculate the offset of dimensions
    double __leastSquare(vec3UR &points, double *pivot);//calculate pivot values
    double __analyzeError(vec3UR &points, double dDist);//calculate register error

private slots:
    void controlStateDetect();
    void readBufferMessage();
    void communicationError(QAbstractSocket::SocketError);

private:
	double m_readDiscreteData[50][3];
	double m_optimizationPath[99][3];
    bool m_isTCPConnected;
	int m_totalDataCount;
    int m_controlType;
    std::string m_error;
    vec3UR m_path[2]; //0:upper  1:lower  std::vector<Coordinate> = vec3UR
    vec3UR m_pathPP[1];
    vec3UR m_pathRR[1];
    //vec6UR m_path6[1];
    Coordinate m_center;

private:
    CRealtimeCommunication *ur;
    QTimer *cycle;
    QTcpSocket *socket;

};

#endif // MISSIONPLAN_H
