#ifndef ROBOTICLINK_H
#define ROBOTICLINK_H

#include <QObject>
#include <Definitions.h>
#include <shareMem.hpp>
#include <robStewart.h>
#include <QTimer>
#include <thread>
#include <windows.h>
#include "psapi.h"


#define POSPROFILEMODE   1
#define VELPROFILEMODE   3
#define HOMINGMODE       6

class RoboticLink : public QObject
{
    Q_OBJECT
public:
    explicit RoboticLink(QObject *parent = 0);
    ~RoboticLink();

signals:
    void memoryCommandEvent(int);
    void connectEposState(bool);

public:
    QTimer* getCurTimerIns();
    RobStewart* StewartRobot();

public:
    std::string readINIFilesStr(const char *tag, const char *key, int previous = 0);
    double readINIFiles(const char *tag, const char *key, bool *ok = 0, int previous = 0);
    bool writeINIFiles(const char *tag, const char *key, double value, int previous = 0);
    double* readINIFiles3D(const char *tag, const char *key, bool *ok = 0, int previous = 0);
    bool writeINIFiles3D(const char *tag, const char *key, double *value, int previous = 0);
    double* readINIFiles4D(const char *tag, const char *key, bool *ok = 0, int previous = 0);
    bool writeINIFiles4D(const char *tag, const char *key, double *value, int previous = 0);
    void callExternalExecute(const char *name);
    int isExternalExecuteExist(const char *name);
    bool makeDirectoryInCurrentPath(const char *name);
    bool saveDataIntoTextFile(const char *name, const char *data);
    bool deleteSpecifiedTextFile(const char *name);

public:
    bool EPOS_OpenDevice(long Baud = 1e6);
    bool EPOS_OpenDeviceDlg();
    bool EPOS_CloseDevice();
    bool EPOS_HomeInitialled();
    bool EPOS_DevInitialled();
    bool EPOS_QuickStop(int NodeID);
    bool EPOS_ForceStop(int NodeID);
    bool EPOS_Enable(int NodeId);
    bool EPOS_Disable(int NodeId);
    bool EPOS_ClearFault(int NodeId);
    bool EPOS_SetMaxProfileVelocity(int NodeId, long Veloctiy);
    bool EPOS_GetMaxProfileVeloctiy(int NodeId, long &Velocity);
    bool EPOS_WaitForTagetReached(int NodeId, long TimeOut);
    bool EPOS_GetActualPosition(int NodeId, long *PosValue);
    bool EPOS_GetActualVelocity(int NodeId, long *VelValue);
    bool EPOS_GetActualCurrent(int NodeId, short *CurValue);
    bool EPOS_DetectMotorMoving(int NodeId);
    bool EPOS_DetectMotorZero(int NodeId);
    bool EPOS_ActiveHomingMode(int NodeId);
    bool EPOS_SetHomingMode(int NodeId, long Acc, long Vel, long Offset,
                            long HomePosition, int CurrentThreshold);
    bool EPOS_FindHome(int NodeId, int HomingMethod, bool WithIndex);
    bool EPOS_DefinePosition(int NodeId, long HomePosition);
    bool EPOS_SetMaxSpeed(int NodeId, const int &Speed);
    bool EPOS_GetMaxSpeed(int NodeId, int &Speed);
    bool EPOS_HomingStop(int NodeId);
    bool EPOS_WaitForHoming(int NodeId, long TimeOut);
    bool EPOS_GetOperationMode(int NodeId, int &Mode);
    bool EPOS_ActivePositionMode(int NodeId);
    bool EPOS_SetPosProfile(int NodeId, long Vel, long Acc, long Dec);
    bool EPOS_PositionMove(int NodeId, long TagetPostion, bool Absolute);
    bool EPOS_PositionStop(int NodeId);
    bool EPOS_ActiveVelocityMode(int NodeId);
    bool EPOS_SetVelProfile(int NodeId, long Acc, long Dec);
    bool EPOS_VelocityMove(int NodeId, long TagetVelocity);
    bool EPOS_VelocityStop(int NodeId);
    bool EPOS_ActiveCurrentMode(int NodeId);
    bool EPOS_SetCurrentValue(int NodeId, short CurrentMust);
    bool EPOS_SetDcMotorParameter(int NodeId, int &NomalCurr, int &MaxCurr);
    bool EPOS_SetEcMotorParameter(int NodeId, char PolePairs, int &NomalCurr, int &MaxCurr);
    bool EPOS_ShowErrorInformation(std::string &ErrorInfo);
    bool EPOS_QuickHomeMove(int NodeID, long Vel, long Offset, int CurrThrd);
    bool EPOS_QuickVelocityMove(int NodeID, long Vel);
    bool EPOS_QuickPositionMove(int NodeID, long Vel, long Pos, bool Abs);

public:
    void connectEposInThread(long Baud = 1e6);
    void waitingThreadCommandOn();
    void waitingThreadCommandOff();
    void setThreadSleepValue(double sleep); //ms
    bool beginWhileTimer();
    float stopWhileTimer();

public: //用于构建与进程processes的通信
    //此函数用于停止映射
    inline void releaseShareMemory()
    {
        m_bWaiting = false;
        Sleep(100);
        passData->releaseShareMemory();
    }
    //此函数用于创建或开始映射
    inline bool enterShareMemory(std::string name, int size)
    {
        if (!passData->enterShareMemory(name, size))
            return false;
        writeDataIntoMemory(0, SEC_PROBE_STATE); //initial second NDI state
        writeDataIntoMemory(0, SEC_PLAT_STATE);
        writeDataIntoMemory(0, THI_PROBE_STATE); //initial third NDI state
        writeDataIntoMemory(0, THI_PLAT_STATE);
        writeDataIntoMemory(0, STRAY_WORK_STATE);
        writeDataIntoMemory(0, WAITING_MEM_STATE);
        writeDataIntoMemory(0, UR_QUERY_STATE);
        return true;
    }
    //这个函数用于将数据写入共享内存
    inline void writeDataIntoMemory(double *input, int ID, int length)
    { passData->writeDataIntoMemory(input, ID, length); }
    //This function is used to write data into the shared memory
    inline void writeDataIntoMemory(double input, int ID)
    { passData->writeDataIntoMemory(input, ID); }
    //This function is used to read data from the shared memory.
    inline void readDataFromMemory(double *output, int ID, int length)
    { passData->readDataFromMemory(output, ID, length); }
    //This function is used to read data from the shared memory. One overload function
    //is 'T readDataFromMemory(int ID)' which has the same function.
    inline void readDataFromMemory(double *output, int ID)
    { passData->readDataFromMemory(output, ID); }
    //This function is used to read data from the shared memory. One overload function
    //is 'void readDataFromMemory(T *output, int ID)' which has the same function.
    inline double readDataFromMemory(int ID)
    { return passData->readDataFromMemory(ID); }
    inline bool isMemorySpaceCreated()
    { return passData->isMemorySpaceCreated(); }

protected:
    void analyzeCommand();
    void detectConnection();

private:
    RLMemory<double> *passData; //if FLOAT is excepted, please using RLMemory<double>
    RobStewart *m_stewart;
    QTimer *m_current;

private:
    clock_t m_beginTimer;
    clock_t m_endTimer;
    int m_Sleep;
    bool m_bWaiting;
    bool m_bInitDev;
    bool m_bIniting;
    bool m_bFindHome;
    DWORD m_ulErrorCode;
    HANDLE m_KeyHandle;
    DWORD m_Baudrate;
    DWORD m_Timeout;

};

#endif // ROBOTICLINK_H
