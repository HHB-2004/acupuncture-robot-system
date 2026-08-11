#include "RoboticLink.h"
#include <QTextStream>
#include <QProcess>
#include <QDir>
#include <QDebug>

RoboticLink::RoboticLink(QObject *parent) : QObject(parent)
{
    passData = new RLMemory<double>;
    m_stewart = new RobStewart(this);
    m_Baudrate = 1000000;
    m_Timeout = 3000;
    m_KeyHandle = 0;
    m_bFindHome = false;
    m_bInitDev = false;
    m_bIniting = false;
    m_bWaiting = false;
    m_Sleep = 300;
    m_current = new QTimer(this);
}

RoboticLink::~RoboticLink()
{
    passData->releaseShareMemory();
    delete passData;
}

QTimer* RoboticLink::getCurTimerIns()
{
    return m_current;
}

RobStewart* RoboticLink::StewartRobot()
{
    return m_stewart;
}

std::string RoboticLink::readINIFilesStr(const char *tag, const char *key, int previous)
{
    int endp, curp;
    QString path = QDir::currentPath();
    for (int i = 0; i < previous; ++i)
    {
        endp = path.size();
        curp = path.lastIndexOf("/");
        path.remove(curp, endp - curp);
    }
    path.append("/config.ini");//open default contents
    char *data = new char[1024];
    GetPrivateProfileStringA(tag, key, 0, data, 1024, path.toStdString().c_str());
    std::string result = QString(data).toStdString();
    delete [] data;
    return result;
}

double RoboticLink::readINIFiles(const char *tag, const char *key, bool *ok, int previous)
{
    int endp, curp;
    QString path = QDir::currentPath();
    for (int i = 0; i < previous; ++i)
    {
        endp = path.size();
        curp = path.lastIndexOf("/");
        path.remove(curp, endp - curp);
    }
    path.append("/config.ini");//open default contents
    char *data = new char[1024];
    GetPrivateProfileStringA(tag, key, 0, data, 1024, path.toStdString().c_str());
    double result = QString(data).toDouble(ok);
    delete [] data;
    return result;
}

bool RoboticLink::writeINIFiles(const char *tag, const char *key, double value, int previous)
{
    int endp, curp;
    QString path = QDir::currentPath();
    for (int i = 0; i < previous; ++i)
    {
        endp = path.size();
        curp = path.lastIndexOf("/");
        path.remove(curp, endp - curp);
    }
    path.append("/config.ini");//open default contents
    char *data = new char[1024];
    DWORD bit = GetPrivateProfileStringA(tag, key, 0, data, 1024, path.toStdString().c_str());
    delete [] data;
    if (bit == 0) return false;
    QString tar = QString::number(value,'f',9);
    return WritePrivateProfileStringA(tag, key, tar.toStdString().c_str(), path.toStdString().c_str());
}

double* RoboticLink::readINIFiles3D(const char *tag, const char *key, bool *ok, int previous)
{
    static double position[3];
    memset(position, 0, 3*sizeof(double));
    int endp, curp;
    QString path = QDir::currentPath();
    for (int i = 0; i < previous; ++i)
    {
        endp = path.size();
        curp = path.lastIndexOf("/");
        path.remove(curp, endp - curp); //将路径名中最后一个"/"之后的内容连同"/"一起删掉
    }
    path.append("/config.ini");//open default contents
    char *data = new char[1024];
    GetPrivateProfileStringA(tag, key, 0, data, 1024, path.toStdString().c_str());
    QStringList list = QString(data).split(',', QString::SkipEmptyParts);
    if (ok != NULL) *ok = true;
    for (int i = 0; i < 3; ++i)
        if ((ok != NULL && *ok) || ok == NULL)
            position[i] = QString(list.value(i)).toDouble(ok);
    delete [] data;
    return position;
}

bool RoboticLink::writeINIFiles3D(const char *tag, const char *key, double *value, int previous)
{
    int endp, curp;
    QString path = QDir::currentPath();
    for (int i = 0; i < previous; ++i)
    {
        endp = path.size();
        curp = path.lastIndexOf("/");
        path.remove(curp, endp - curp);
    }
    path.append("/config.ini");//open default contents
    char *data = new char[1024];
    DWORD bit = GetPrivateProfileStringA(tag, key, 0, data, 1024, path.toStdString().c_str());
    delete [] data;
    if (bit == 0) return false;
    QString pos = QString::number(value[0],'f',9);
    pos += ","+QString::number(value[1],'f',9);
    pos += ","+QString::number(value[2],'f',9);
    return WritePrivateProfileStringA(tag, key, pos.toStdString().c_str(), path.toStdString().c_str());
}

double* RoboticLink::readINIFiles4D(const char *tag, const char *key, bool *ok, int previous)
{
    static double position[4];
    memset(position, 0, 4*sizeof(double));
    int endp, curp;
    QString path = QDir::currentPath();
    for (int i = 0; i < previous; ++i)
    {
        endp = path.size();
        curp = path.lastIndexOf("/");
        path.remove(curp, endp - curp);
    }
    path.append("/config.ini");//open default contents
    char *data = new char[1024];
    GetPrivateProfileStringA(tag, key, 0, data, 1024, path.toStdString().c_str());
    QStringList list = QString(data).split(',', QString::SkipEmptyParts);
    if (ok != NULL) *ok = true;
    for (int i = 0; i < 4; ++i)
        if ((ok != NULL && *ok) || ok == NULL)
            position[i] = QString(list.value(i)).toDouble(ok);
    delete [] data;
    return position;
}

bool RoboticLink::writeINIFiles4D(const char *tag, const char *key, double *value, int previous)
{
    int endp, curp;
    QString path = QDir::currentPath();
    for (int i = 0; i < previous; ++i)
    {
        endp = path.size();
        curp = path.lastIndexOf("/");
        path.remove(curp, endp - curp);
    }
    path.append("/config.ini");//open default contents
    char *data = new char[1024];
    DWORD bit = GetPrivateProfileStringA(tag, key, 0, data, 1024, path.toStdString().c_str());
    delete [] data;
    if (bit == 0) return false;
    QString pos = QString::number(value[0],'f',9);
    pos += ","+QString::number(value[1],'f',9);
    pos += ","+QString::number(value[2],'f',9);
    pos += ","+QString::number(value[3],'f',9);
    return WritePrivateProfileStringA(tag, key, pos.toStdString().c_str(), path.toStdString().c_str());
}

int RoboticLink::isExternalExecuteExist(const char *name)
{
    HMODULE hMod = NULL;
    HANDLE hProcess = NULL;
    DWORD aProcesses[1024], cbNeeded;
    char szProcessName[260] = "UnknownProcess";
    if (!EnumProcesses(aProcesses, sizeof(aProcesses), &cbNeeded))
        return 0;

    int count(0);
    int processes = int(cbNeeded / sizeof(DWORD));

    for (int i = 0; i < processes; ++i)
    {
        hProcess = OpenProcess( PROCESS_QUERY_INFORMATION | PROCESS_VM_READ, FALSE, aProcesses[i]);
        if (hProcess)
        {
            if ( EnumProcessModules(hProcess, &hMod, sizeof(hMod), &cbNeeded))
            {
                GetModuleBaseNameA(hProcess, hMod, szProcessName, sizeof(szProcessName));
                if(!stricmp(szProcessName, name)) count++;
            }
        }
    }
    CloseHandle(hProcess);
    return count;
}

void RoboticLink::callExternalExecute(const char *name)
{
    QString path = QDir::currentPath().append("/"+QString(name));//open default contents
    qDebug()<<path;
    if (path.right(4) != ".exe") path.append(".exe");
    QProcess::startDetached(path, QStringList());
}

bool RoboticLink::makeDirectoryInCurrentPath(const char *name)
{
    QString path = QDir::currentPath().append("/"+QString(name));
    QDir dir(path);
    if (!dir.exists())
        return dir.mkdir(path);
    return true;
}

bool RoboticLink::saveDataIntoTextFile(const char *name, const char *data)
{
    QString path = QDir::currentPath().append("/"+QString(name));//open default contents
    if (path.right(4) != ".txt") path.append(".txt");
    QFile file(path);
    if (!file.open(QIODevice::Append | QIODevice::Text))
    {
        file.close();
        return false;
    }
    QTextStream out(&file);
    out << QString(data) << endl;
    file.close();
    return true;
}

bool RoboticLink::deleteSpecifiedTextFile(const char *name)
{
    QString path = QDir::currentPath().append("/"+QString(name));//open default contents
    if (path.right(4) != ".txt") path.append(".txt");
    QFile file(path);
    return file.remove();
}

bool RoboticLink::EPOS_OpenDeviceDlg()
{
    m_bInitDev = 0;
    m_bFindHome = 0;
    m_KeyHandle = 0;
    m_KeyHandle = VCS_OpenDeviceDlg(&m_ulErrorCode);
    m_bInitDev = 1;
    if (!m_KeyHandle)
        return false;
    return true;
}

bool RoboticLink::EPOS_HomeInitialled()
{
    return m_bFindHome;
}

bool RoboticLink::EPOS_DevInitialled() //Dev = Device
{
    return m_bInitDev;
}

bool RoboticLink::EPOS_OpenDevice(long Baud)
{
    char name[] = "EPOS2";
    char protocol[] = "CANopen";
    char PortName[] = "CAN0";
    m_Baudrate = Baud;
    m_bInitDev = 0;
    m_bFindHome = 0;
    m_KeyHandle = 0;

    const WORD maxStrSize = 100;
    char sel[maxStrSize];
    DWORD m_ulErrorCode;
    BOOL endOfSel;
    if (VCS_GetInterfaceNameSelection(name, protocol, true, sel, maxStrSize, &endOfSel, &m_ulErrorCode))
        while (!endOfSel) //get next protocol stack name as long as endOfSel false
            VCS_GetInterfaceNameSelection(name, protocol, true, sel, maxStrSize, &endOfSel, &m_ulErrorCode);
    m_KeyHandle = VCS_OpenDevice(name, protocol, sel, PortName, &m_ulErrorCode);
    if (!m_KeyHandle)
        return false;
    BOOL ok = VCS_SetProtocolStackSettings(m_KeyHandle, m_Baudrate, m_Timeout, &m_ulErrorCode);
    if (!ok) return false;
    m_bInitDev = 1;
    return true;
}

bool RoboticLink::EPOS_CloseDevice()
{
    m_bIniting = 0;
    Sleep(100);
    m_bInitDev = 0;
    DWORD m_ulErrorCode;
    BOOL ok = VCS_CloseAllDevices(&m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_QuickStop(int NodeID)
{
    BOOL enable(0);
    VCS_GetEnableState(m_KeyHandle, NodeID, &enable, &m_ulErrorCode);
    if (!enable) return true;
    int operate(0);
    EPOS_GetOperationMode(NodeID, operate);
    if (operate == POSPROFILEMODE)
        EPOS_PositionStop(NodeID);
    else if (operate == VELPROFILEMODE)
        EPOS_VelocityStop(NodeID);
    else if (operate == HOMINGMODE)
        EPOS_HomingStop(NodeID);
    else return false;
    return true;
}

bool RoboticLink::EPOS_ForceStop(int NodeID)
{
    BOOL enable(0);
    VCS_GetEnableState(m_KeyHandle, NodeID, &enable, &m_ulErrorCode);
    if (!enable) return true;
    if (!EPOS_Disable(NodeID))
        return false;
    if (!EPOS_Enable(NodeID))
        return false;
    return true;
}

bool RoboticLink::EPOS_Enable(int NodeId)
{
    BOOL ok = VCS_SetEnableState(m_KeyHandle, (WORD)NodeId, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_Disable(int NodeId)
{
    BOOL ok = VCS_SetDisableState(m_KeyHandle, (WORD)NodeId, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_ClearFault(int NodeId)
{
    BOOL ok = VCS_ClearFault(m_KeyHandle, (WORD)NodeId, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_SetMaxProfileVelocity(int NodeId, long Veloctiy)
{
    BOOL ok = VCS_SetMaxProfileVelocity(m_KeyHandle, (WORD)NodeId, (DWORD)Veloctiy, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_GetMaxProfileVeloctiy(int NodeId, long &Velocity)
{
   DWORD vel;
   BOOL ok = VCS_GetMaxProfileVelocity(m_KeyHandle, (WORD)NodeId, &vel, &m_ulErrorCode);
   if (!ok) return false;
   Velocity = (long)vel;
   return true;
}

bool RoboticLink::EPOS_WaitForTagetReached(int NodeId, long TimeOut)
{
    BOOL ok = VCS_WaitForTargetReached(m_KeyHandle, (WORD)NodeId, (DWORD)TimeOut, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_GetActualPosition(int NodeId, long *PosValue)
{
    BOOL ok = VCS_GetPositionIs(m_KeyHandle, (WORD)NodeId, PosValue, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_GetActualVelocity(int NodeId, long *VelValue)
{
    BOOL ok = VCS_GetVelocityIsAveraged(m_KeyHandle, (WORD)NodeId, VelValue, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_GetActualCurrent(int NodeId, short *CurValue)
{
    BOOL ok = VCS_GetCurrentIs(m_KeyHandle, (WORD)NodeId, CurValue, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_DetectMotorMoving(int NodeId)
{
    long val1(0), val2(0);
    VCS_GetPositionIs(m_KeyHandle, (WORD)NodeId, &val1, &m_ulErrorCode);
    Sleep(30);
    VCS_GetPositionIs(m_KeyHandle, (WORD)NodeId, &val2, &m_ulErrorCode);
    if (!(val1-val2)) return false;
    return true;
}

bool RoboticLink::EPOS_DetectMotorZero(int NodeId)
{
    long value(0);
    VCS_GetPositionIs(m_KeyHandle, (WORD)NodeId, &value, &m_ulErrorCode);
    if (value) return false;
    return true;
}

bool RoboticLink::EPOS_ActiveHomingMode(int NodeId)
{
    BOOL ok = VCS_ActivateHomingMode(m_KeyHandle, (WORD)NodeId, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_SetHomingMode(int NodeId, long Acc, long Vel, long Offset, long HomePosition, int CurrentThreshold)
{
    BOOL ok = VCS_SetHomingParameter(m_KeyHandle, (WORD)NodeId, (DWORD)Acc, (DWORD)Vel, (DWORD)Vel,
                                     Offset, (WORD)CurrentThreshold, HomePosition, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_FindHome(int NodeId, int HomingMethod, bool WithIndex)
{
    char method = HM_ACTUAL_POSITION;
    if (!WithIndex && HomingMethod == 1) method = HM_POSITIVE_LIMIT_SWITCH;
    else if (!WithIndex && HomingMethod == 2) method = HM_NEGATIVE_LIMIT_SWITCH;
    else if (!WithIndex && HomingMethod == 3) method = HM_HOME_SWITCH_POSITIVE_SPEED;
    else if (!WithIndex && HomingMethod == 4) method = HM_HOME_SWITCH_NEGATIVE_SPEED;
    else if (!WithIndex && HomingMethod == 5) method = HM_CURRENT_THRESHOLD_POSITIVE_SPEED;
    else if (!WithIndex && HomingMethod == 6) method = HM_CURRENT_THRESHOLD_NEGATIVE_SPEED;
    else if (WithIndex && HomingMethod == 1) method = HM_POSITIVE_LIMIT_SWITCH_AND_INDEX;
    else if (WithIndex && HomingMethod == 2) method = HM_NEGATIVE_LIMIT_SWITCH_AND_INDEX;
    else if (WithIndex && HomingMethod == 3) method = HM_HOME_SWITCH_POSITIVE_SPEED_AND_INDEX;
    else if (WithIndex && HomingMethod == 4) method = HM_HOME_SWITCH_NEGATIVE_SPEED_AND_INDEX;
    else if (WithIndex && HomingMethod == 5) method = HM_CURRENT_THRESHOLD_POSITIVE_SPEED_AND_INDEX;
    else if (WithIndex && HomingMethod == 6) method = HM_CURRENT_THRESHOLD_NEGATIVE_SPEED_AND_INDEX;
    BOOL ok = VCS_FindHome(m_KeyHandle, (WORD)NodeId, method, &m_ulErrorCode);
    if (!ok) return false;
    m_bFindHome = true;
    return true;
}

bool RoboticLink::EPOS_HomingStop(int NodeId)
{
    BOOL ok = VCS_StopHoming(m_KeyHandle, (WORD)NodeId, &m_ulErrorCode);
    if (!ok) return false;
    m_bFindHome = false;
    return true;
}

bool RoboticLink::EPOS_WaitForHoming(int NodeId, long TimeOut)
{
    BOOL ok = VCS_WaitForHomingAttained(m_KeyHandle, (WORD)NodeId, (DWORD)TimeOut, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_GetOperationMode(int NodeId, int &Mode)
{
    char cModeInfo;
    BOOL ok = VCS_GetOperationMode(m_KeyHandle, (WORD)NodeId, &cModeInfo, &m_ulErrorCode);
    Mode = ok ? cModeInfo : 0;
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_ActivePositionMode(int NodeId)
{
    BOOL ok = VCS_ActivateProfilePositionMode(m_KeyHandle, (WORD)NodeId, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_SetPosProfile(int NodeId, long Vel, long Acc, long Dec)
{
    BOOL ok = VCS_SetPositionProfile(m_KeyHandle, (WORD)NodeId, (DWORD)Vel,
                                     (DWORD)Acc, (DWORD)Dec, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_PositionMove(int NodeId, long TagetPostion, bool Absolute)
{
    BOOL ok = VCS_MoveToPosition(m_KeyHandle, (WORD)NodeId, TagetPostion,
                                 (BOOL)Absolute, (BOOL)true, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool  RoboticLink::EPOS_PositionStop(int NodeId)
{
    BOOL ok = VCS_HaltPositionMovement(m_KeyHandle, (WORD)NodeId, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_ActiveVelocityMode(int NodeId)
{
    BOOL ok = VCS_ActivateProfileVelocityMode(m_KeyHandle, (WORD)NodeId, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_SetVelProfile(int NodeId, long Acc, long Dec)
{
    BOOL ok = VCS_SetVelocityProfile(m_KeyHandle, (WORD)NodeId, (DWORD)Acc, (DWORD)Dec, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_VelocityMove(int NodeId, long TagetVelocity)
{
    BOOL ok = VCS_MoveWithVelocity(m_KeyHandle, (WORD)NodeId, TagetVelocity, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_VelocityStop(int NodeId)
{
    BOOL ok = VCS_HaltVelocityMovement(m_KeyHandle, (WORD)NodeId, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_ActiveCurrentMode(int NodeId)
{
    BOOL ok = VCS_ActivateCurrentMode(m_KeyHandle, (WORD)NodeId, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool  RoboticLink::EPOS_SetCurrentValue(int NodeId, short CurrentMust)
{
    BOOL ok = VCS_SetCurrentMust(m_KeyHandle, (WORD)NodeId, CurrentMust, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_ShowErrorInformation(std::string &ErrorInfo)
{
    char* pStrErrorInfo = (char*)malloc(2048);
    if (VCS_GetErrorInfo(m_ulErrorCode, pStrErrorInfo, 2048))
    {
        ErrorInfo = pStrErrorInfo;
        free(pStrErrorInfo);
        return true;
    }
    free(pStrErrorInfo);
    ErrorInfo = "0";
    return false;
}

bool RoboticLink::EPOS_QuickHomeMove(int NodeID, long Vel, long Offset, int CurrThrd)
{
    if (!Vel) return false;
    long Acc(10*Vel);
    if (!EPOS_ActiveHomingMode(NodeID))
        return false;
    if (!EPOS_SetHomingMode(NodeID, Acc, Vel, Offset, 0, CurrThrd))
        return false;
    if (!EPOS_FindHome(NodeID, 5, 0))
    {
        EPOS_HomingStop(NodeID);
        return false;
    }
    return true;
}

bool RoboticLink::EPOS_QuickVelocityMove(int NodeID, long Vel)
{
    if (!Vel) return false;
    long Acc(10*Vel), Dec(10*Vel);
    if (!EPOS_ActiveVelocityMode(NodeID))
        return false;
    if (!EPOS_SetVelProfile(NodeID, Acc, Dec))
        return false;
    if (!EPOS_VelocityMove(NodeID, Vel))
    {
        EPOS_VelocityStop(NodeID);
        return false;
    }
    return true;
}

bool RoboticLink::EPOS_QuickPositionMove(int NodeID, long Vel, long Pos, bool Abs)
{
    if (!Vel) return false;
    long Acc(10*Vel), Dec(10*Vel);
    if (!EPOS_ActivePositionMode(NodeID))
        return false;
    if (!EPOS_SetPosProfile(NodeID, Vel, Acc, Dec))
        return false;
    if (!EPOS_PositionMove(NodeID, Pos, Abs))
    {
        EPOS_PositionStop(NodeID);
        return false;
    }
    return true;
}

bool RoboticLink::EPOS_DefinePosition(int NodeId, long HomePosition)
{
    BOOL ok = VCS_DefinePosition(m_KeyHandle, (WORD)NodeId, HomePosition, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_SetMaxSpeed(int NodeId, const int &Speed)
{
    DWORD lenth;
    BOOL ok = VCS_SetObject(m_KeyHandle, (WORD)NodeId, 0x6410, 0x04, (void*)&Speed,
                            sizeof(int), &lenth, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_GetMaxSpeed(int NodeId, int &Speed)
{
    DWORD lenth;
    BOOL ok = VCS_GetObject(m_KeyHandle, (WORD)NodeId, 0x6410, 0x04, (void*)&Speed,
                            sizeof(int), &lenth, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_SetDcMotorParameter(int NodeId, int &NomalCurr, int &MaxCurr)
{
    BOOL ok = VCS_SetDcMotorParameter(m_KeyHandle, (WORD)NodeId, (WORD)NomalCurr,
                                      (WORD)MaxCurr, 0, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

bool RoboticLink::EPOS_SetEcMotorParameter(int NodeId, char PolePairs, int &NomalCurr, int &MaxCurr)
{
    BOOL ok = VCS_SetEcMotorParameter(m_KeyHandle, (WORD)NodeId, (WORD)NomalCurr, (WORD)MaxCurr,
                                      0, (BYTE)PolePairs, &m_ulErrorCode);
    if (!ok) return false;
    return true;
}

void RoboticLink::connectEposInThread(long Baud)
{
    if (m_bInitDev || m_bIniting) return;
    std::thread thd(&RoboticLink::EPOS_OpenDevice, this, Baud);
    thd.detach();
    m_bIniting = true;
    std::thread thd2(&RoboticLink::detectConnection, this);
    thd2.detach();
}

void RoboticLink::waitingThreadCommandOn()
{
    if (m_bWaiting) return;
    if (isMemorySpaceCreated())
    {
        m_bWaiting = true;
        std::thread thd(&RoboticLink::analyzeCommand, this);
        thd.detach();
    }
}

void RoboticLink::waitingThreadCommandOff()
{
    m_bWaiting = false;
}

void RoboticLink::setThreadSleepValue(double sleep)
{
    if (sleep > 0)
        m_Sleep = sleep;
    else m_Sleep = 0;
}

bool RoboticLink::beginWhileTimer()
{
    m_beginTimer = clock();
    if (m_beginTimer == -1)
        return false;
    return true;
}

float RoboticLink::stopWhileTimer()
{
    m_endTimer = clock();
    return (float)(m_endTimer - m_beginTimer) / CLOCKS_PER_SEC;
}

void RoboticLink::analyzeCommand()
{
    double command(0);
    while (m_bWaiting && !command)
    {
        command = readDataFromMemory(WAITING_MEM_STATE);
        if (command)
        {
            writeDataIntoMemory(0, WAITING_MEM_STATE);
            emit memoryCommandEvent(command);
            command = 0;
        }
        Sleep(m_Sleep);
    }
}

void RoboticLink::detectConnection()
{
    int nTimeout(5);
    while (!m_bInitDev && nTimeout && m_bIniting)
    {
        nTimeout = nTimeout - 1;
        if (nTimeout < 0)
            break;
        Sleep(1000);
    }
    if (m_bInitDev)
        emit connectEposState(true);
    else emit connectEposState(false);
    m_bIniting = false;
}
