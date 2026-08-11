#ifndef CREALTIMECOMMUNICATION_H
#define CREALTIMECOMMUNICATION_H

#include "chandleservethread.h"
#include "iostream"
#include "vector"
#include <QString>

class vec6UR;
class Coordinate;
typedef double matUR[3][3];
typedef double thrUR[3];
typedef double sixUR[6];
typedef double quatUR[4];
typedef std::vector<Coordinate> vec3UR; //should clear() and resize(0) after using
typedef std::vector<double> vec1UR;

class CRealtimeCommunication
{
public:
    CRealtimeCommunication();

public:
    void initialCommandQueue();   //initial command queue in function form
    void addCommandtoQueue(std::string addInstruct);   //build command queue while add instruction
    std::string getCommandQueue();   //get current command queue

    void stopJ();
    void stopL();
    void halt();
    void freeDrive();   //teaching model
    void powerDown();   //power down robot
    bool IsStop();    //detect motion
    bool convertMatUR(matUR Mat, double *Rad);   //axis angle, RadX = norm axis * radian
    bool convertRadUR(double *Rad, quatUR Quat);
    bool convertQuatUR(quatUR Quat, matUR Mat, bool inv = 0);
    bool IsPosAchieve(double PosX, double PosY, double PosZ);   //detect position
    bool IsRadAchieve(double RadX, double RadY, double RadZ);   //detect radius
    double* GetCurrentPos();   //get the position
    double* GetCurrentRad();

    CRobotStateRT* GetRobotState()   //include robot state
    { return m_threadHandleData.GetState(); }
    CHandleServeThread* GetThreadHandle()
    { return &m_threadHandleData; }

    void moveJ(sixUR target, double v = 2, double r = 2);
    void moveL(sixUR target, double v = 2, double r = 2, bool keep = 0);
    void servoC(sixUR target, double v = 2, double r = 2, double keep = 0);   //r is blend radius
    void servoJ(sixUR target, double t = 3, int gain = 300);
    void speedJ(sixUR speed);   //joint speed
    void speedL(sixUR speed);   //tool speed
    void speedL(sixUR speed, double a, double t);
    void toolRegister(sixUR pose);
    void clearRegister();

    bool moveCircle(sixUR center, double R, double v = 2, double r = 5);   //R is motion radius
    bool moveDiscrete(const vec3UR &pos, double v = 2, double *comp = 0);
    bool moveDiscrete(const vec3UR &pos, const vec1UR &v, double *comp = 0);
    void moveP(sixUR target, double v, double r);
private:
    double __VelMax(sixUR vel);

private:
    QString m_CommandQueue;
    double m_currentPos[3];
    double m_currentRad[3];
    CHandleServeThread m_threadHandleData;

};

class Coordinate //类似于智能数组,用类做数组,这个数组存点的坐标
{
public:
    Coordinate()
    {
        memset(m_coordinate, 0, 3*sizeof(double));
    }
    Coordinate(double x, double y, double z)
    {
        m_coordinate[0] = x;
        m_coordinate[1] = y;
        m_coordinate[2] = z;
    }
    double& operator[](int i)
    {
        if (i < 0 || i > 2)
            return m_temp; //因为i超出了范围
        return m_coordinate[i];
    }
    const double& operator[](int i) const
    {
        if (i < 0 || i > 2)
            return m_temp; //因为i超出了范围
        return m_coordinate[i];
    }
    operator double*()
    {
        return m_coordinate;
    }
private:
    double m_coordinate[3];
    double m_temp;
};

class Coordinate6 //类似于智能数组,用类做数组,这个数组存点的坐标
{
public:
    Coordinate6()
    {
        memset(m_coordinate6, 0, 6*sizeof(double));
    }
    Coordinate6(double x, double y, double z, double rx, double ry, double rz)
    {
        m_coordinate6[0] = x;
        m_coordinate6[1] = y;
        m_coordinate6[2] = z;
        m_coordinate6[3] = rx;
        m_coordinate6[4] = ry;
        m_coordinate6[5] = rz;
    }
    double& operator[](int i)
    {
        if (i < 0 || i > 5)
            return m_temp; //因为i超出了范围
        return m_coordinate6[i];
    }
    const double& operator[](int i) const
    {
        if (i < 0 || i > 5)
            return m_temp; //因为i超出了范围
        return m_coordinate6[i];
    }
    operator double*()
    {
        return m_coordinate6;
    }
private:
    double m_coordinate6[6];
    double m_temp;
};

class vec6UR
{
public:
    vec6UR() { }
    void clear() {
        m_pos.clear(); m_rad.clear(); }
    void resize(int size) {
        m_pos.resize(size); m_rad.resize(size); }
    void push_back(Coordinate pos, Coordinate rad) {
        m_pos.push_back(pos);
        m_rad.push_back(rad);
    }
    void push_back(double *pose) //6 dimension
    {
        Coordinate pos, rad;
        memcpy(pos, &pose[0], 3*sizeof(double));
        memcpy(rad, &pose[3], 3*sizeof(double));
        push_back(pos, rad);
    }
    int size() { return (int)m_pos.size(); }
    vec3UR pos() { return m_pos; }
    vec3UR rad() { return m_rad; }

private:
    vec3UR m_pos, m_rad;
};

#endif // CREALTIMECOMMUNICATION_H
