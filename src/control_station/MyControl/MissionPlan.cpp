#include "MissionPlan.h"
#include "Windows.h"
#include <QTextStream>
#include <QDir>
#include <QDebug>

MissionPlan::MissionPlan(QObject *parent) : QObject(parent)
{
    m_error = "";
    m_controlType = 0;
    m_isTCPConnected = 0;
    m_totalDataCount = 0;
    m_path[0].resize(0);
    m_path[1].resize(0);
    memset(m_readDiscreteData, 0, 50*3*sizeof(double));
    memset(m_optimizationPath, 0, 99*3*sizeof(double));
    ur = new CRealtimeCommunication;

    cycle = new QTimer(this);
    cycle->setTimerType(Qt::PreciseTimer);

    socket = new QTcpSocket(this);
    connect(socket, SIGNAL(readyRead()), SLOT(readBufferMessage()));
    connect(socket, SIGNAL(error(QAbstractSocket::SocketError)), SLOT(communicationError(QAbstractSocket::SocketError)));
}

MissionPlan::~MissionPlan()
{
    m_path[0].clear(); m_path[0].resize(0); //for recording data
    m_path[1].clear(); m_path[1].resize(0); //for recording data
    cycle->stop();
    delete ur;
}

double MissionPlan::__calculateDistance(const Coordinate &a, const Coordinate &b)
{
    double temp(0);
    for (int i = 0; i < 3; ++i)
        temp += std::pow(a[i] - b[i], 2);
    return std::sqrt(temp);
}

void MissionPlan::controlStateDetect()
{
    //    if (m_controlType == 0)
    //    {}
    //    else if (m_controlType == 1)
    //    {}
    //    else cycle->stop();
}

void MissionPlan::readBufferMessage()
{
    QByteArray datagram;
    datagram.resize(socket->bytesAvailable()); //set the size of byte array to available bytes
    qint64 bytes_read = socket->read(datagram.data(), datagram.size());
//    qDebug() << bytes_read;
//    if (1060 != bytes_read) return; //is not 30003 port, 限制太死,目前新的UR上的读出来的数据不是1006字节,而是1116
    ur->GetThreadHandle()->tramsmitData(&datagram, bytes_read);
    ur->GetThreadHandle()->start();
}

void MissionPlan::communicationError(QAbstractSocket::SocketError)
{
    QString error(socket->errorString());
    m_error = error.toStdString();
}

std::string MissionPlan::UR_GetSocketError()
{
    return m_error;
}

bool MissionPlan::UR_WriteTextDataIntoMemory(const char *file, const char *tag, int group, bool filter)
{
    group = group < 0 ? 0 : group;
    group = group > 1 ? 1 : group;
    m_path[group].clear(); m_path[group].resize(0); //for recording data
    QString path = QDir::currentPath().append("/"+QString(file)); //open default contents
    if (path.right(4) != ".txt") path.append(".txt");
    QFile qfile(path);
    if (!qfile.open(QIODevice::ReadOnly | QIODevice::Text))
    {
        qfile.close();
        return false;
    }

    bool ok(false);
    QTextStream in(&qfile);
    QString line(in.readLine());
    while (!line.isNull()) //detect tag wether exist
    {
        if (line == QString(tag))
        {
            ok = true;
            break;
        }
        line = in.readLine();
    }
    if (!ok) //no this tag
    {
        qfile.close();
        return false;
    }

    QStringList qlist; //for recording x,y,z
    Coordinate coordinate;
    line = in.readLine(); //first line of data
    while (!line.isNull())
    {
        qlist = line.split(',', QString::SkipEmptyParts);
        if (qlist.size() < 3) break;
        line = in.readLine(); //update new line

        for (int i = 0; i < 3; ++i)
            coordinate[i] = QString(qlist.value(i)).toDouble();
        if (filter && !coordinate[0] && !coordinate[1] && !coordinate[2])
            continue; //所有值为零，过滤掉
        m_path[group].push_back(coordinate);
    }
    qfile.close();
    return true;
}

bool MissionPlan::UR_WriteTextDataIntoMemory6(const char *file, const char *tag, int group, bool filter)
{
    group = group < 0 ? 0 : group;
    group = group > 1 ? 1 : group;
    m_pathPP[group].clear(); m_pathPP[group].resize(0); //for recording data
     m_pathRR[group].clear(); m_pathRR[group].resize(0); //for recording data
    QString path = QDir::currentPath().append("/"+QString(file)); //open default contents
    if (path.right(4) != ".txt") path.append(".txt");
    QFile qfile(path);
    if (!qfile.open(QIODevice::ReadOnly | QIODevice::Text))
    {
        qfile.close();
        return false;
    }

    bool ok(false);
    QTextStream in(&qfile);
    QString line(in.readLine());
    while (!line.isNull()) //detect tag wether exist
    {
        if (line == QString(tag))
        {
            ok = true;
            break;
        }
        line = in.readLine();
    }
    if (!ok) //no this tag
    {
        qfile.close();
        return false;
    }

    QStringList qlist; //for recording x,y,z
    Coordinate coordinate1;
    Coordinate coordinate2;
    line = in.readLine(); //first line of data
    while (!line.isNull())
    {
        qlist = line.split(',', QString::SkipEmptyParts);
        if (qlist.size() < 6) break;
        line = in.readLine(); //update new line

        for (int i = 0; i < 3; ++i)
          {  coordinate1[i] = QString(qlist.value(i)).toDouble();
       }
        // if (filter && !coordinate1[0] && !coordinate1[1] && !coordinate1[2])
          //  continue; //所有值为零，过滤掉
        m_pathPP[group].push_back(coordinate1);
        for (int i = 0; i < 3; ++i)
           { coordinate2[i] = QString(qlist.value(i+3)).toDouble();
       }
        // if (filter && !coordinate2[0] && !coordinate2[1] && !coordinate2[2])
           // continue; //所有值为零，过滤掉
        m_pathRR[group].push_back(coordinate2);
    }
    qfile.close();
    return true;
}

bool MissionPlan::UR_GetDataFromMemory(double *data, int memory, int group)
{
    group = group < 0 ? 0 : group;
    group = group > 1 ? 1 : group;
    memset(data, 0, 3*sizeof(double));
    if (memory < 0 || memory >= m_path[group].size())
        return false;
    for (int i = 0; i < 3; ++i)
        data[i] = m_path[group].at(memory)[i];
    return true;
}

bool MissionPlan::UR_GetDataFromMemory6(double *data, int memory, int group)
{
    group = group < 0 ? 0 : group;
    group = group > 1 ? 1 : group;
    memset(data, 0, 6*sizeof(double));
    if (memory < 0 || memory >= m_pathPP[group].size())
        return false;
    for (int i = 0; i < 3; ++i)
        data[i] = m_pathPP[group].at(memory)[i];
    for (int i = 3; i < 6; ++i)
        data[i] = m_pathRR[group].at(memory)[i-3];
    return true;
}


int MissionPlan::UR_GetDataSizeInMemory(int group)
{
    group = group < 0 ? 0 : group; //条件表达式，经过两次条件表达式，group约束在[0,1]之间
    group = group > 1 ? 1 : group;
    return int(m_path[group].size());
}
int MissionPlan::UR_GetDataSizeInMemory6(int group)
{
    group = group < 0 ? 0 : group; //条件表达式，经过两次条件表达式，group约束在[0,1]之间
    group = group > 1 ? 1 : group;
    return int(m_pathPP[group].size());
}

bool MissionPlan::UR_GetDataVectorFromMemory(vec3UR &vector, int group)
{
    group = group < 0 ? 0 : group;
    group = group > 1 ? 1 : group;
    vector.clear();
    vector.resize(m_path[group].size());
    if (!vector.size()) return false;
    std::copy(m_path[group].begin(), m_path[group].end(), vector.begin());
    return true;
}

bool MissionPlan::UR_GetNormalDirectionL2U(vec3UR &normal, bool reverse)
{
    normal.clear();
    normal.resize(0);
    if (m_path[0].size() != m_path[1].size() || !m_path[0].size()
            || !m_path[1].size()) return false;

    double len(0);
    normal.resize(m_path[0].size());
    for (int i = 0; i < normal.size(); ++i)
    {
        len = __calculateDistance(m_path[0].at(i), m_path[1].at(i));
        if (!len) continue;
        for (int j = 0; j < 3; ++j)
        {
            normal.at(i)[j] = (m_path[0].at(i)[j] - m_path[1].at(i)[j]) / len;
            if (reverse) normal.at(i)[j] *= -1;
        }
    }
    return true;
}

bool MissionPlan::UR_CalculateTruncatedSurface(vec3UR &surface, const vec3UR &normal, const vec3UR &cutter)
{
    if (surface.size() != normal.size() || !surface.size()
            || surface.size() != cutter.size()) return false;

    double delta[3];
    for (int i = 0; i < surface.size(); ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            delta[j] = cutter.at(i)[j] - surface.at(i)[j];
            if (delta[j] * normal.at(i)[j] < 0)
            {
                surface.at(i) = cutter.at(i);
                break;
            }
        }
    }
    return true;
}

bool MissionPlan::UR_SurfaceMoveAlongNormalDirection(vec3UR &point, const vec3UR &normal, double distance)
{
    if (point.size() != normal.size() || !point.size()
            || !normal.size()) return false;

    double len(0);
    Coordinate zero(0, 0, 0);
    for (int i = 0; i < point.size(); ++i)
    {
        len = __calculateDistance(normal.at(i), zero);
        if (!len) continue;
        for (int j = 0; j < 3; ++j)
            point.at(i)[j] += normal.at(i)[j] * distance / len;
    }
    return true;
}

int MissionPlan::UR_PathInterpolation(const vec3UR &upper, const vec3UR &lower, vec3UR &result, double maxstep)
{
    if (upper.size() != lower.size() || !upper.size()
            || !lower.size()) return 0;

    int layer, p;
    double length(0), delta, step[3];
    for (int i = 0; i < upper.size(); ++i)
    {
        delta = __calculateDistance(upper.at(i), lower.at(i));
        length = delta > length ? delta : length;
    }
    layer = length / maxstep + 1.5; //the number of layer include the upper surface >= 1

    Coordinate c;
    result.clear();
    result.resize(0);
    for (int i = 0; i < layer; ++i) //the layers
    {
        for (int j = 0; j < upper.size(); ++j) //the points
        {
            p = i % 2 ? (int)upper.size() - j - 1 : j;
            for (int k = 0; k < 3; ++k) //the coordinate
            {
                step[k] = (upper.at(p)[k] - lower.at(p)[k]) / layer;
                c[k] = upper.at(p)[k] - (i + 1) * step[k];
            }
            result.push_back(c);
        }
    }
    return layer;
}

bool MissionPlan::UR_CalculateDepth(const vec3UR &upper, const vec3UR &lower, vec1UR &result, int layer)
{
    if (upper.size() != lower.size() || !upper.size()
            || !lower.size()) return false;
    if (layer <= 0) return false;

    double delta;
    vec1UR depth;
    for (int i = 0; i < upper.size(); ++i)
    {
        delta = __calculateDistance(upper.at(i), lower.at(i));
        depth.push_back(delta / layer);
    }

    int p;
    result.clear();
    result.resize(0);
    for (int i = 0; i < layer; ++i) //the layers
    {
        for (int j = 0; j < depth.size(); ++j) //the points
        {
            p = i % 2 ? (int)depth.size() - j - 1 : j;
            result.push_back(depth.at(p));
        }
    }
    depth.clear();
    depth.resize(0);
    return true;
}

double MissionPlan::UR_VirtualForceController(double depth, double vforce, double cm, double r)
{
    if (depth < 0 || vforce < 0 || vforce > 1)
        return 0;
    if (r <= 0 || cm <= 0 || depth > r)
        return 0;

    double phi = 1 - depth / r;
    double sp = std::pow(phi, 2) - std::pow(phi, 4);
    double rp = cm + std::acos(phi) - std::sqrt(sp);
    return cm * (1 - vforce) / rp;
}

void MissionPlan::UR_MoveToPosition(sixUR target, double v, double r)
{
    if (!socket->isOpen())
        return;
    std::string command;
    GetCommand()->moveL(target, v, r);
    command = GetCommand()->getCommandQueue();
    UR_WriteCommandQueue(command.c_str());
}

void MissionPlan::UR_StopMoving()
{
    if (!socket->isOpen())
        return;
    std::string command;
    GetCommand()->stopJ();
    command = GetCommand()->getCommandQueue();
    UR_WriteCommandQueue(command.c_str());
}

void MissionPlan::UR_PowerDown()
{
    if (!socket->isOpen())
        return;
    std::string command;
    GetCommand()->powerDown();
    command = GetCommand()->getCommandQueue();
    UR_WriteCommandQueue(command.c_str());
}

bool MissionPlan::UR_ConvertMatrixToPosture(matUR matrix, double *posture)
{
    return GetCommand()->convertMatUR(matrix, posture);
}

bool MissionPlan::UR_ConvertPostureToQuaternion(double *posture, quatUR quaternion)
{
    return GetCommand()->convertRadUR(posture, quaternion);
}

bool MissionPlan::UR_ConvertQuaternionToMatrix(quatUR quaternion, matUR matrix, bool invert)
{
    return GetCommand()->convertQuatUR(quaternion, matrix, invert);
}

bool MissionPlan::UR_BuildConnection(const char *address)
{
    socket->abort();
    QString host(address);
    socket->connectToHost(host, 30003); //real control port for UR
    if (socket->isOpen())
    {
        m_isTCPConnected = 1;
        m_error = "";
        return true;
    }
    return false;
}

bool MissionPlan::UR_CloseConnection()
{
    ur->GetThreadHandle()->quit();
    if (socket->isOpen())
    {
        socket->disconnectFromHost();
        socket->close();
        m_isTCPConnected = 0;
        m_error = "";
        return true;
    }
    if (socket->isOpen())
        return false;
    return true;
}

void MissionPlan::UR_ReadJointCurrent(double *curr)
{
    if (curr == NULL) return;
    double *actual = ur->GetRobotState()->ur_i_actual;
    memcpy(&curr, &actual, 6*sizeof(double));
}

void MissionPlan::UR_ReadToolPosition(double *pos)
{
    if (pos == NULL) return;
    double *actual = ur->GetRobotState()->ur_tool_vector_actual;
    for (int i = 0; i < 3; ++i)
        pos[i] = 1000 * actual[i];

    /*memcpy(&pos[3], &actual[3], 3*sizeof(double))*/;
}

void MissionPlan::UR_ReadToolrad(double *rad)    // 读到的是轴角
{
    if (rad == NULL) return;
    double *actual = ur->GetRobotState()->ur_tool_vector_actual;
    for (int i = 0; i < 3; ++i)
        rad[i] = actual[i+3];

    /*memcpy(&rad[3], &actual[3], 3*sizeof(double))*/;
}

void MissionPlan::UR_ReadToolVelocity(double *vel)
{
    if (vel == NULL) return;
    double *actual = ur->GetRobotState()->ur_tcp_speed_actual;
    for (int i = 0; i < 3; ++i)
        vel[i] = 1000 * actual[i];
    memcpy(&vel[3], &actual[3], 3*sizeof(double));
}

void MissionPlan::UR_ReadToolAccelerate(double *acc)
{
    if (acc == NULL) return;
    double *actual = ur->GetRobotState()->ur_tool_accelerometer_values;
    for (int i = 0; i < 3; ++i)
        acc[i] = 1000 * actual[i];
}

void MissionPlan::UR_ReadEndForce(double *force)
{
    if (force == NULL) return;
    memcpy(force, ur->GetRobotState()->ur_tcp_force, 6*sizeof(double));
}

void MissionPlan::UR_ReadJointSpeed(double *speed)
{
    if (speed == NULL) return;
    memcpy(speed, ur->GetRobotState()->ur_qd_actual, 6*sizeof(double));
}

void MissionPlan::UR_ReadJointDegree(double *degree)
{
    if (degree == NULL) return;
    memcpy(degree, ur->GetRobotState()->ur_q_actual, 6*sizeof(double));
}

void MissionPlan::UR_ReadTemperature(double *temper)
{
    if (temper == NULL) return;
    memcpy(temper, ur->GetRobotState()->ur_motor_temperatures, 6*sizeof(double));
}

double MissionPlan::UR_ReadLinearMomentum()
{
    return ur->GetRobotState()->ur_linear_momentum_norm;
}

bool MissionPlan::UR_GetConnectionState()
{
    return m_isTCPConnected;
}

void MissionPlan::UR_WriteCommandQueue(const char *command)
{
    QString comm(command);
    socket->write(comm.toLatin1(), comm.length());//往设备写入comm.length字节的数据
}

double MissionPlan::UR_CalculateEndOffset(vec6UR &points, double *offset)
{
    if (points.size() < 4) return 0;
    double Err = 0;//__calculatePivot(points.pos()); //calculate the sphere center and error
    __toolRelative(points, offset); //calculate offset and calibrate the data
    return Err; //the error of Sphere Center Method
}

double MissionPlan::__calculatePivot(vec3UR &points)
{
    double dDist(0), arrdPivot[3];
    __initialPivot(points, arrdPivot); //initial the pivot data
    for (int i = 0; i < 1e5; ++i)
        dDist = __leastSquare(points, arrdPivot); //iteration for calculate pivot
    memcpy(m_center, arrdPivot, 3*sizeof(double));
    return __analyzeError(points, dDist); //calculate error
}

void MissionPlan::__initialPivot(vec3UR &points, double *pivot)
{
    memset(pivot, 0, 3*sizeof(double));
    for (int i = 0; i < points.size(); ++i)
        for (int j = 0; j < 3; ++j)
            pivot[j] += points.at(i)[j];
    for (int i = 0; i < 3; ++i)
    {
        pivot[i] /= points.size();
        m_center[i] = pivot[i];
    }
}

double MissionPlan::__leastSquare(vec3UR &points, double *pivot)
{
    int number(0);
    double d[3], dT, dd[4];
    memset(dd, 0, 4*sizeof(double));
    for (int i = 0; i < points.size(); ++i)
    {
        for (int j = 0; j < 3; ++j)
            d[j] = pivot[j] - points.at(i)[j];
        dT = sqrt(pow(d[0], 2) + pow(d[1], 2) + pow(d[2], 2));
        if (!dT) continue;
        for (int j = 0; j < 3; ++j)
            dd[j] += d[j] / dT;
        dd[3] += dT;
        number++;
    }
    memset(pivot, 0, 3*sizeof(double));
    if (number < 4) return 0;
    for (int i = 0; i < 4; ++i)
        dd[i] /= number;
    for (int i = 0; i < 3; ++i)
        pivot[i] = m_center[i] + dd[3] * dd[i]; //update the pivot position
    return dd[3];
}

double MissionPlan::__analyzeError(vec3UR &points, double dDist)
{
    double d[3], dT, dErr(0);
    for (int i = 0; i < points.size(); ++i)
    {
        for (int j = 0; j < 3; ++j)
            d[j] = m_center[j] - points.at(i)[j];
        dT = sqrt(pow(d[0], 2) + pow(d[1], 2) + pow(d[2], 2));
        dErr += fabs(dT - dDist);
    }
    dErr /= points.size(); //calculate the average error
    return dErr;
}

void MissionPlan::__toolRelative(vec6UR &points, double *offset)
{
    matUR matrix;
    quatUR quater;
    double total[3]; //record all the points' offsets
    memset(&total, 0, sizeof(total));
    for (int i = 0; i < points.size(); ++i)
    {
        UR_ConvertPostureToQuaternion(points.rad().at(i), quater);
        UR_ConvertQuaternionToMatrix(quater, matrix, 1); //invert matrix
        for (int j = 0; j < 3; ++j)
            offset[j] = m_center[j] - points.pos().at(i)[j]; //each offset
        for (int j = 0; j < 3; ++j)
            total[j] += matrix[j][0] * offset[0] + matrix[j][1] //convert to the same coordinate,
                    * offset[1] + matrix[j][2] * offset[2];
    }
    for (int i = 0; i < 3; ++i)
        offset[i] = total[i] / points.size(); //set the 'offset' to be the average of all offsets
}
