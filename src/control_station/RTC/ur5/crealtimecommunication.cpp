#include "crealtimecommunication.h"
#include<math.h>
#include<QDebug>
CRealtimeCommunication::CRealtimeCommunication()
{
    initialCommandQueue();
}

//initial command queue in function form
void CRealtimeCommunication::initialCommandQueue()
{
    m_CommandQueue = "def f():\n\t";  //def f(): line feed
}

//build command queue while add instruction
void CRealtimeCommunication::addCommandtoQueue(std::string addInstruct)
{
    QString add = QString::fromStdString(addInstruct);
    if(add.right(1).toLatin1() != "\n")   //the suffix name should be "\n"
        add.append('\n');
    m_CommandQueue += (add + "end\n");
}

//get current command queue
std::string CRealtimeCommunication::getCommandQueue()
{
    return m_CommandQueue.toStdString();
}

//stop robot motion in joint space
void CRealtimeCommunication::stopJ()
{
    initialCommandQueue();
    std::string szInstruct = "stopj(1)\n";
    addCommandtoQueue(szInstruct);
}

//stop robot motion in tool space
void CRealtimeCommunication::stopL()
{
    initialCommandQueue();
    std::string szInstruct = "stopl(1)\n";
    addCommandtoQueue(szInstruct);
}

//halt motion
void CRealtimeCommunication::halt()
{
    initialCommandQueue();
    std::string szInstruct = "halt\n";
    addCommandtoQueue(szInstruct);
}

//teaching model
void CRealtimeCommunication::freeDrive()
{
    initialCommandQueue();
    std::string szInstruct = "while (True):\n\t";
    szInstruct += "freedrive_mode()\n";
    szInstruct += "sleep(10)\n\t";   //tab or space should be added after sleep
    szInstruct += " end\n";
    addCommandtoQueue(szInstruct);
}

//power down the robot system
void CRealtimeCommunication::powerDown()
{
    initialCommandQueue();
    std::string szInstruct = "powerdown()\n";
    addCommandtoQueue(szInstruct);
}

//judge if the robot stop
bool CRealtimeCommunication::IsStop()
{
    double t(0);
    for (int i = 0; i < 6; ++i)
    {
        t = GetRobotState()->ur_qd_actual[i];
        if (std::fabs(t) > 1e-5)
            return false;
    }
    return true;
}

bool CRealtimeCommunication::IsPosAchieve(double PosX, double PosY, double PosZ)
{
    double t(0);
    double pos[] = {PosX, PosY, PosZ};
    for (int i = 0; i < 3; ++i)
    {
        t = GetRobotState()->ur_tool_vector_actual[i];
        if (std::fabs(t - pos[i]) > 1e-4)
            return false;
    }
    return true;
}

//judge if the robot reach the position
bool CRealtimeCommunication::IsRadAchieve(double RadX, double RadY, double RadZ)
{
    double t(0);
    double rad[] = {RadX, RadY, RadZ};
    for (int i = 0; i < 3; ++i)
    {
        t = GetRobotState()->ur_tool_vector_actual[i+3];
        if (std::fabs(t - rad[i]) > 1e-3)
            return false;
    }
    return true;
}

//get current position, return the first address of position(3*double)
double* CRealtimeCommunication::GetCurrentPos()
{
    for (int i = 0; i < 3; ++i)
        m_currentPos[i] = GetRobotState()->ur_tool_vector_actual[i];
    return m_currentPos;
}

double* CRealtimeCommunication::GetCurrentRad()
{
    for (int i = 0; i < 3; ++i)
        m_currentRad[i] = GetRobotState()->ur_tool_vector_actual[i+3];
    return m_currentRad;   //rad = 2.1684, 2.2275, 0.0388;
}

bool CRealtimeCommunication::convertMatUR(matUR Mat, double *Rad)
{
    memset(Rad, 0, 3*sizeof(double));
    double tempData = (Mat[0][0] + Mat[1][1] + Mat[2][2] - 1) / 2.0;
    if (tempData <= -1 || tempData >= 1) return false;

    double Ang, Dir[3];
    Ang = std::acos(tempData);
    Dir[0] = (Mat[2][1] - Mat[1][2]) / 2.0 / std::sin(Ang);
    Dir[1] = (Mat[0][2] - Mat[2][0]) / 2.0 / std::sin(Ang);
    Dir[2] = (Mat[1][0] - Mat[0][1]) / 2.0 / std::sin(Ang);
    double norm = std::pow(Dir[0], 2) + std::pow(Dir[1], 2) + std::pow(Dir[2], 2);
    for (int i = 0; i < 3; ++i)
        Rad[i] = Ang * Dir[i] / std::sqrt(norm);
    return true;
}

bool CRealtimeCommunication::convertRadUR(double *Rad, quatUR Quat)
{
    double norm = std::pow(Rad[0], 2) + std::pow(Rad[1], 2) + std::pow(Rad[2], 2);
    double Ang(std::sqrt(norm)), s(std::sin(Ang / 2));
    if (!s) return false;

    Quat[0] = std::cos(Ang / 2);
    Quat[1] = Rad[0] / Ang * s;
    Quat[2] = Rad[1] / Ang * s;
    Quat[3] = Rad[2] / Ang * s;
    return true;
}

bool CRealtimeCommunication::convertQuatUR(quatUR Quat, matUR Mat, bool inv)
{
    double norm = std::pow(Quat[0], 2) + std::pow(Quat[1], 2)
            + std::pow(Quat[2], 2) + std::pow(Quat[3], 2);
    if (!norm) return false;

    quatUR TQuat;
    TQuat[0] = Quat[0];
    for(int i = 1; i <= 3; ++i)
        TQuat[i] = inv ? -Quat[i] : Quat[i];
    for(int i = 0; i < 4; ++i)
        TQuat[i] /= std::sqrt(norm);
    double ww, xx, yy, zz, wx, wy, wz, xy, xz, yz;
    ww = TQuat[0] * TQuat[0]; xx = TQuat[1] * TQuat[1];
    yy = TQuat[2] * TQuat[2]; zz = TQuat[3] * TQuat[3];
    wx = TQuat[0] * TQuat[1]; wy = TQuat[0] * TQuat[2];
    wz = TQuat[0] * TQuat[3]; xy = TQuat[1] * TQuat[2];
    xz = TQuat[1] * TQuat[3]; yz = TQuat[2] * TQuat[3];
    Mat[0][0] = ww + xx - yy - zz;
    Mat[0][1] = 2.0 * (-wz + xy);
    Mat[0][2] = 2.0 * (wy + xz);
    Mat[1][0] = 2.0 * (wz + xy);
    Mat[1][1] = ww - xx + yy - zz;
    Mat[1][2] = 2.0 * (-wx + yz);
    Mat[2][0] = 2.0 * (-wy + xz);
    Mat[2][1] = 2.0 * (wx + yz);
    Mat[2][2] = ww - xx - yy + zz;
    return true;
}

//linear motion in joint space
void CRealtimeCommunication::moveJ(sixUR target, double v, double r)
{
    initialCommandQueue();
    QString szInstruct = QString("wp = [%1, %2, %3, %4, %5, %6]\n\t").arg(target[0])
            .arg(target[1]).arg(target[2]).arg(target[3]).arg(target[4]).arg(target[5]);
    szInstruct += QString("movej(wp, a=%1, v=%2, r=%3)\n\t").arg(v/100).arg(v/1000).arg(r/1000); //convert mm to m
    addCommandtoQueue(szInstruct.toStdString());
}

//linear motion in tool space
void CRealtimeCommunication::moveL(sixUR target, double v, double r, bool keep)
{
    initialCommandQueue();
    QString szInstruct = QString("wp = get_actual_tcp_pose()\n\t");
    if (keep) szInstruct += QString("wpk = p[%1, %2, %3, %4, %5, %6]\n\t").arg(target[0]/1000)
            .arg(target[1]/1000).arg(target[2]/1000).arg("wp[3]").arg("wp[4]").arg("wp[5]");
    else szInstruct += QString("wpk = p[%1, %2, %3, %4, %5, %6]\n\t").arg(target[0]/1000)
            .arg(target[1]/1000).arg(target[2]/1000).arg(target[3]).arg(target[4]).arg(target[5]);   //p[%1, %2, %3, %4, %5, %6]
    szInstruct += QString("movel(wpk, a=%1, v=%2, r=%3)\n\t").arg(50).arg(v/1000).arg(r/1000);
    addCommandtoQueue(szInstruct.toStdString());
}

void CRealtimeCommunication::moveP(sixUR target, double v, double r)
{
    initialCommandQueue();
    QString szInstruct = QString("wpk = p[%1, %2, %3, %4, %5, %6]\n\t").arg(target[0]/1000)
            .arg(target[1]/1000).arg(target[2]/1000).arg(target[3]).arg(target[4]).arg(target[5]);   //p[%1, %2, %3, %4, %5, %6]
    szInstruct += QString("movep(wpk, a=%1, v=%2, r=%3)\n\t").arg(50).arg(v/1000).arg(r/1000);
    addCommandtoQueue(szInstruct.toStdString());
}

//center + radius to draw the circle orbit
bool CRealtimeCommunication::moveCircle(sixUR center, double R, double v, double r)
{
    if (R <= 0)
        return false;
    initialCommandQueue();
    QString szInstruct = QString("wp_center = p[%1, %2, %3, %4, %5, %6]\n\t").arg(center[0]/1000)
            .arg(center[1]/1000).arg(center[2]/1000).arg(center[3]).arg(center[4]).arg(center[5]);
    szInstruct += QString("wp1 = pose_trans(wp_center,p[-%1,0,0,0,0,0])\n\t").arg(R/1000);
    szInstruct += QString("wp2 = pose_trans(wp_center,p[0,%1,0,0,0,0])\n\t").arg(R/1000);
    szInstruct += QString("wp3 = pose_trans(wp_center,p[%1,0,0,0,0,0])\n\t").arg(R/1000);
    szInstruct += QString("wp4 = pose_trans(wp_center,p[0,-%1,0,0,0,0])\n\t").arg(R/1000);
    szInstruct += QString("wpk = get_inverse_kin(wp1)\n\t");
    szInstruct += QString("movej(wpk, a=%1, v=%2, r=%3)\n\t").arg(v/100).arg(v/1000).arg(r/1000);
    szInstruct += QString("movec(wp2, wp3, a=%1, v=%2, r=%3)\n\t").arg(v/100).arg(v/1000).arg(r/1000);
    szInstruct += QString("movec(wp4, wp1, a=%1, v=%2, r=%3)\n\t").arg(v/100).arg(v/1000).arg(r/1000);
    addCommandtoQueue(szInstruct.toStdString());
    return true;
}

bool CRealtimeCommunication::moveDiscrete(const vec3UR &pos, double v, double *comp)
{
    if (!pos.size())
        return false;
    std::cout<<pos.size()<<std::endl;
    std::cout<<"pos1维数"<<std::endl;
    double sinBreath[192];
    for(int s = 0;s < 192; ++s)
    {
        sinBreath[s] = 10*sin(s);
        std::cout<<sinBreath[s]<<std::endl;
//        std::cout<<s<<std::endl;
    }
    std::cout<<"正弦函数输出"<<std::endl;

    double mm[] = {0, 0, 0};
    if (comp != 0)
        memcpy(mm, comp, 3*sizeof(double));

    initialCommandQueue();
    QString szInstruct = QString("wp = get_actual_tcp_pose()\n\t");
    for (int i = 0; i < pos.size(); ++i)
    {
        szInstruct += QString("wp%1 = p[%2, %3, %4, %5, %6, %7]\n\t").arg(i).arg((pos.at(i)[0]+mm[0])/1000)
                .arg((pos.at(i)[1]+mm[1])/1000).arg((pos.at(i)[2]+mm[2]+sinBreath[i])/1000).arg("wp[3]").arg("wp[4]").arg("wp[5]");
        szInstruct += QString("wpk = get_inverse_kin(wp%1)\n\t").arg(i);
        szInstruct += QString("movej(wpk, a=%1, v=%2, r=%3)\n\t").arg(v/100).arg(v/1000).arg(0.001);
    }
    addCommandtoQueue(szInstruct.toStdString());
    return true;
}

bool CRealtimeCommunication::moveDiscrete(const vec3UR &pos, const vec1UR &v, double *comp)
{
    if (pos.size() != v.size() || !pos.size())
        return false;
    std::cout<<pos.size()<<std::endl;
    std::cout<<"pos2维数"<<std::endl;

    std::cout<<sin(1)<<std::endl;
    std::cout<<"正弦函数输出"<<std::endl;
    double mm[] = {0, 0, 0};
    if (comp != 0)
        memcpy(mm, comp, 3*sizeof(double));

    initialCommandQueue();
    QString szInstruct = QString("wp = get_actual_tcp_pose()\n\t");

    for (int i = 0; i < pos.size(); ++i)
    {
        szInstruct += QString("wp%1 = p[%2, %3, %4, %5, %6, %7]\n\t").arg(i).arg((pos.at(i)[0]+mm[0])/1000)
                .arg((pos.at(i)[1]+mm[1])/1000).arg((pos.at(i)[2]+mm[2])/1000).arg("wp[3]").arg("wp[4]").arg("wp[5]");
        szInstruct += QString("wpk = get_inverse_kin(wp%1)\n\t").arg(i);
        szInstruct += QString("movej(wpk, a=%1, v=%2, r=%3)\n\t").arg(v[i]/100).arg(v[i]/1000).arg(0.001);
    }
    addCommandtoQueue(szInstruct.toStdString());
    return true;
}

//servo to position (smooth in tool space) in base coordinate
void CRealtimeCommunication::servoC(sixUR target, double v, double r, double keep)
{
//    double a = 10 * v;
    double a = 1.2;
    initialCommandQueue();
    QString szInstruct = QString("wp = get_actual_tcp_pose()\n\t");
    if (keep) szInstruct += QString("wpk = p[%1, %2, %3, %4, %5, %6]\n\t").arg(target[0]/1000)
            .arg(target[1]/1000).arg(target[2]/1000).arg("wp[3]").arg("wp[4]").arg("wp[5]");
    else szInstruct += QString("wpk = p[%1, %2, %3, %4, %5, %6]\n\t").arg(target[0]/1000)
            .arg(target[1]/1000).arg(target[2]/1000).arg(target[3]).arg(target[4]).arg(target[5]);
    szInstruct += QString("servoc(wpk, a=%1, v=%2, r=%3)\n\t").arg(a).arg(v).arg(r);
    addCommandtoQueue(szInstruct.toStdString());
}

//servo to position (linear in joint space) in base coordinate
void CRealtimeCommunication::servoJ(sixUR target, double t, int gain)
{
    initialCommandQueue();
    QString szInstruct = QString("wp1 = p[%1, %2, %3, %4, %5, %6]\n\t").arg(target[0]/1000)
            .arg(target[1]/1000).arg(target[2]/1000).arg(target[3]).arg(target[4]).arg(target[5]);
    szInstruct += QString("wp = get_inverse_kin(wp1)\n\t");
    szInstruct += QString("servoj(wp, t=%1, gain=%2)\n").arg(t).arg(gain);
    addCommandtoQueue(szInstruct.toStdString());
}

//speed mode in joint space
void CRealtimeCommunication::speedJ(sixUR speed) //rad/s
{
    double a = 10 * __VelMax(speed);
    initialCommandQueue();
    QString szInstruct = "while (True):\n\t";
    szInstruct += QString("velJ = [%1, %2, %3, %4, %5, %6]\n\t").arg(speed[0])
            .arg(speed[1]).arg(speed[2]).arg(speed[3]).arg(speed[4]).arg(speed[5]);
    szInstruct += QString("speedj(velJ, %1, %2)\n\t").arg(a).arg(1);
    szInstruct += " end\n";
    addCommandtoQueue(szInstruct.toStdString());
}

//speed mode in tool space
void CRealtimeCommunication::speedL(sixUR speed) //mm/s
{
    double a = 10 * __VelMax(speed);
//    double a = 50;
    initialCommandQueue();
    QString szInstruct = "while (True):\n\t";
    szInstruct += QString("velL = [%1, %2, %3, %4, %5, %6]\n\t").arg(speed[0]/1000)
            .arg(speed[1]/1000).arg(speed[2]/1000).arg(speed[3]).arg(speed[4]).arg(speed[5]);
//    szInstruct += QString("speedl(velL, %1, %2)\n\t").arg(a).arg(1);
    szInstruct += QString("speedl(velL, %1)\n\t").arg(a);
//    qDebug() << "a: "<< a;
    szInstruct += " end\n";
    addCommandtoQueue(szInstruct.toStdString());
}

void CRealtimeCommunication::speedL(sixUR speed, double a, double t)
{
    initialCommandQueue();
    QString szInstruct = "while (True):\n\t";
    szInstruct += QString("velL = [%1, %2, %3, %4, %5, %6]\n\t").arg(speed[0]/1000)
            .arg(speed[1]/1000).arg(speed[2]/1000).arg(speed[3]).arg(speed[4]).arg(speed[5]);
    szInstruct += QString("speedl(velL, %1, %2)\n\t").arg(a/1000).arg(t);
    szInstruct += " end\n";
    addCommandtoQueue(szInstruct.toStdString());
}

void CRealtimeCommunication::toolRegister(sixUR pose)
{
    initialCommandQueue();
    QString szInstruct = QString("wp = p[%1, %2, %3, %4, %5, %6]\n\t").arg(pose[0]/1000)
            .arg(pose[1]/1000).arg(pose[2]/1000).arg(pose[3]).arg(pose[4]).arg(pose[5]);
    szInstruct += QString("set_tcp(wp)\n\t");
    addCommandtoQueue(szInstruct.toStdString());
}

void CRealtimeCommunication::clearRegister()
{
    initialCommandQueue();
    QString szInstruct = QString("wp = p[0, 0, 0, 0, 0, 0]\n\t");
    szInstruct += QString("set_tcp(wp)\n\t");
    addCommandtoQueue(szInstruct.toStdString());
}

double CRealtimeCommunication:: __VelMax(sixUR vel)
{
    double temp = std::abs(vel[5]);
    for (int i = 0; i < 5; ++i)
        temp = temp < std::abs(vel[i]) ? std::abs(vel[i]) : temp;
    return temp / 1000;
}
