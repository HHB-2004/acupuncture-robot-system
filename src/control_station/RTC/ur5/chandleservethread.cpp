#include "chandleservethread.h"
#include "iostream"
#include <QVector>
#include "qmath.h"

CHandleServeThread::CHandleServeThread()
{
    m_pStatepack = new QByteArray;
}

void CHandleServeThread::run() //only 30003 port can enter this thread
{
    m_mutex.lock();
    QByteArray StatepackHex = (*m_pStatepack).toHex();
    QString szStatepackHex = StatepackHex.data();   //obtain number based on 16()

    //cut off
    bool ok[8];
    int value[8];
    memset(ok, 0, 8*sizeof(bool));
    memset(value, 0, 8*sizeof(int));

    //Time elapsed since the controller was started
    m_robotState.ur_time = 0;
    for (int i = 0; i < 8; ++i)
    {
        value[i] = szStatepackHex.mid(2*(TIME+i),2).toInt(&ok[i],16);
        if (ok[i]) continue;
        m_mutex.unlock();
        return;
    }
    m_robotState.ur_time =  __BytesTransToBinary(value[0], value[1], value[2],
            value[3], value[4], value[5], value[6], value[7]);

    //Target joint positions
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_q_target[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(TIME+8*i+j),2).toInt(&ok[j],16);//#define Q_TARGET2  (4+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_q_target[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    // qd_target Target joint velocities
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_qd_target[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(Q_TARGET6+8*i+j),2).toInt(&ok[j],16);//#define QD_TARGET2  (Q_TARGET6+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_qd_target[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    //Target joint accelerations
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_qdd_target[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(QD_TARGET6+8*i+j),2).toInt(&ok[j],16);//#define QDD_TARGET2  (QD_TARGET6+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_qdd_target[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    //Target joint currents
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_i_target[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(QDD_TARGET6+8*i+j),2).toInt(&ok[j],16);//#define I_TARGET2  (QDD_TARGET6+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_i_target[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    //Target joint moments (torques)
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_m_target[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(I_TARGET6+8*i+j),2).toInt(&ok[j],16);//#define M_TARGET2  (I_TARGET6+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_m_target[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    //Actual joint positions
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_q_actual[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(M_TARGET6+8*i+j),2).toInt(&ok[j],16);//#define Q_ACTUAL2  (M_TARGET6+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_q_actual[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    //Actual joint velocities
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_qd_actual[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(Q_ACTUAL6+8*i+j),2).toInt(&ok[j],16);//#define QD_ACTUAL2  (Q_ACTUAL6+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_qd_actual[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    //Actual joint currents
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_i_actual[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(QD_ACTUAL6+8*i+j),2).toInt(&ok[j],16);//#define I_ACTUAL2  (QD_ACTUAL6+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_i_actual[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    //Joint control currents
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_i_control[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(I_ACTUAL6+8*i+j),2).toInt(&ok[j],16);//#define I_CONTROL2  (I_ACTUAL6+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_i_control[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    //Actual Cartesian coordinates of the tool: (x,y,z,rx,ry,rz),
    //where rx, ry and rz is a rotation vector representation of the tool orientation
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_tool_vector_actual[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(I_CONTROL6+8*i+j),2).toInt(&ok[j],16);//#define TOOLACTUAL_Y  (I_CONTROL6+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_tool_vector_actual[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    //Actual speed of the tool given in Cartesian coordinates
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_tcp_speed_actual[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(TOOLACTUAL_RZ+8*i+j),2).toInt(&ok[j],16);//#define CARTESIAN_Y_V  (TOOLACTUAL_RZ+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_tcp_speed_actual[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    //Generalised forces in the TC
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_tcp_force[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(CARTESIAN_RZ_V+8*i+j),2).toInt(&ok[j],16);//#define TCPFORCE2  (CARTESIAN_RZ_V+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_tcp_force[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    //Target Cartesian coordinates of the tool: (x,y,z,rx,ry,rz),
    //where rx, ry and rz is a rotation vector
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_tool_vector_target[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(TCPFORCE6+8*i+j),2).toInt(&ok[j],16);//#define TOOLTARGET_Y  (TCPFORCE6+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_tool_vector_target[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    // Target speed of the tool given in Cartesian coordinates
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_tcp_speed_target[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(TOOLTARGET_RZ+8*i+j),2).toInt(&ok[j],16);//#define TOOLTARGET_Y_V  (TOOLTARGET_RZ+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_tcp_speed_target[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    //Current state of the digital inputs. NOTE: these are bits encoded as int64_t,
    //e.g. a value of 5 corresponds to bit 0 and bit 2 set high
    m_robotState.ur_digital_input_bits = 0;
    for (int i = 0; i < 8; ++i)
    {
        value[i] = szStatepackHex.mid(2*(DIGITAL_INPUT_BIT+i),2).toInt(&ok[i],16);
        if (ok[i]) continue;
        m_mutex.unlock();
        return;
    }
    m_robotState.ur_digital_input_bits =  __BytesTransToBinary(value[0], value[1], value[2],
            value[3], value[4], value[5], value[6], value[7]);

    //Temperature of each joint in degrees celsius
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_motor_temperatures[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(DIGITAL_INPUT_BIT+8*i+j),2).toInt(&ok[j],16);//#define MOOTORTEMP2  (DIGITAL_INPUT_BIT+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_motor_temperatures[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    // Controller realtime thread execution time
    m_robotState.ur_controller_timer = 0;
    for (int i = 0; i < 8; ++i)
    {
        value[i] = szStatepackHex.mid(2*(CONTROLLER_TIMER+i),2).toInt(&ok[i],16);
        if (ok[i]) continue;
        m_mutex.unlock();
        return;
    }
    m_robotState.ur_controller_timer =  __BytesTransToBinary(value[0], value[1], value[2],
            value[3], value[4], value[5], value[6], value[7]);

    // Robot mode
    m_robotState.ur_robot_mode = 0;
    for (int i = 0; i < 8; ++i)
    {
        value[i] = szStatepackHex.mid(2*(ROBOTMODE+i),2).toInt(&ok[i],16);
        if (ok[i]) continue;
        m_mutex.unlock();
        return;
    }
    m_robotState.ur_robot_mode =  __BytesTransToBinary(value[0], value[1], value[2],
            value[3], value[4], value[5], value[6], value[7]);

    // Joint control modes
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_joint_modes[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(ROBOTMODE+8*i+j),2).toInt(&ok[j],16);//#define JOINTMODE2  (ROBOTMODE+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_joint_modes[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    //Safety mode
    m_robotState.ur_safety_mode = 0;
    for (int i = 0; i < 8; ++i)
    {
        value[i] = szStatepackHex.mid(2*(SAFETYMODE+i),2).toInt(&ok[i],16);
        if (ok[i]) continue;
        m_mutex.unlock();
        return;
    }
    m_robotState.ur_safety_mode =  __BytesTransToBinary(value[0], value[1], value[2],
            value[3], value[4], value[5], value[6], value[7]);

    //Tool x, y and z accelerometer values (software version 1.7)
    for (int i = 1; i <= 3; ++i)
    {
        m_robotState.ur_tool_accelerometer_values[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(SAFETYMODE+8*(i+6)),2).toInt(&ok[j],16);//#define CARTESIAN_Y_A  (SAFETYMODE+(6+2)*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_tool_accelerometer_values[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    //Speed scaling of the trajectory limiter
    m_robotState.ur_speed_scaling = 0;
    for (int i = 0; i < 8; ++i)
    {
        value[i] = szStatepackHex.mid(2*(SPEEDSCAL+i),2).toInt(&ok[i],16);
        if (ok[i]) continue;
        m_mutex.unlock();
        return;
    }
    m_robotState.ur_speed_scaling =  __BytesTransToBinary(value[0], value[1], value[2],
            value[3], value[4], value[5], value[6], value[7]);

    //Norm of Cartesian linear momentum
    m_robotState.ur_linear_momentum_norm = 0;
    for (int i = 0; i < 8; ++i)
    {
        value[i] = szStatepackHex.mid(2*(LINEARMOMENTUM+i),2).toInt(&ok[i],16);
        if (ok[i]) continue;
        m_mutex.unlock();
        return;
    }
    m_robotState.ur_linear_momentum_norm =  __BytesTransToBinary(value[0], value[1], value[2],
            value[3], value[4], value[5], value[6], value[7]);

    //Masterboard: Main voltage
    m_robotState.ur_v_main = 0;
    for (int i = 0; i < 8; ++i)
    {
        value[i] = szStatepackHex.mid(2*(MAINVOLTAGE+i),2).toInt(&ok[i],16);
        if (ok[i]) continue;
        m_mutex.unlock();
        return;
    }
    m_robotState.ur_v_main =  __BytesTransToBinary(value[0], value[1], value[2],
            value[3], value[4], value[5], value[6], value[7]);

    //Matorborad: Robot voltage (48V)
    m_robotState.ur_v_robot = 0;
    for (int i = 0; i < 8; ++i)
    {
        value[i] = szStatepackHex.mid(2*(MAINROBOT+i),2).toInt(&ok[i],16);
        if (ok[i]) continue;
        m_mutex.unlock();
        return;
    }
    m_robotState.ur_v_robot =  __BytesTransToBinary(value[0], value[1], value[2],
            value[3], value[4], value[5], value[6], value[7]);

    //Masterboard: Robot current
    m_robotState.ur_i_robot = 0;
    for (int i = 0; i < 8; ++i)
    {
        value[i] = szStatepackHex.mid(2*(IROBOT+i),2).toInt(&ok[i],16);
        if (ok[i]) continue;
        m_mutex.unlock();
        return;
    }
    m_robotState.ur_i_robot =  __BytesTransToBinary(value[0], value[1], value[2],
            value[3], value[4], value[5], value[6], value[7]);

    //Actual joint voltages
    for (int i = 1; i <= 6; ++i)
    {
        m_robotState.ur_v_actual[i-1] = 0;
        for (int j = 0; j < 8; ++j)
        {
            value[j] = szStatepackHex.mid(2*(IROBOT+8*i+j),2).toInt(&ok[j],16);//#define V_ACTUAL2 (IROBOT+2*8)
            if (ok[j]) continue;
            m_mutex.unlock();
            return;
        }
        m_robotState.ur_v_actual[i-1] = __BytesTransToBinary(value[0], value[1], value[2],
                value[3], value[4], value[5], value[6], value[7]);
    }

    //digital outputs
    m_robotState.ur_digital_outputs = 0;
    for (int i = 0; i < 8; ++i)
    {
        value[i] = szStatepackHex.mid(2*(DIGITALOUTPUTS+i),2).toInt(&ok[i],16);
        if (ok[i]) continue;
        m_mutex.unlock();
        return;
    }
    m_robotState.ur_digital_outputs =  __BytesTransToBinary(value[0], value[1], value[2],
            value[3], value[4], value[5], value[6], value[7]);

    //program state
    m_robotState.ur_program_state = 0;
    for (int i = 0; i < 8; ++i)
    {
        value[i] = szStatepackHex.mid(2*(PROGRAMSTATE+i),2).toInt(&ok[i],16);
        if (ok[i]) continue;
        m_mutex.unlock();
        return;
    }
    m_robotState.ur_program_state =  __BytesTransToBinary(value[0], value[1], value[2],
            value[3], value[4], value[5], value[6], value[7]);
    m_mutex.unlock();
}

CRobotStateRT* CHandleServeThread::GetState()
{
    return &m_robotState;
}

void CHandleServeThread::tramsmitData(QByteArray* pStatePack, qint64 &BytesRead)
{
    *m_pStatepack = *pStatePack;
    m_BytesRead = BytesRead;
}

/////////////////// translate int(base10) to QString encode based 2 /////////////////
void CHandleServeThread::__BinaryRecursion(int n)
{

    QString sztemp;
    int a;
    a = n%2;
    n = n>>1;
    if(n) __BinaryRecursion(n);
    sztemp = QString::number(a);
    m_szBinary += sztemp;   //m_szBinary value should be known each time
}
/////////////////// translate int(base10) to QString encode based 2 //////////////////////////////////// translate int(base10) to QString encode based 2 /////////////////

/////////////////// translate data from 1 bytes to vector /////////////////
QVector<int> CHandleServeThread::__ByteTransToBinaryVec(int nNumber)
{
    QVector<int> vecnSingleByte(8);
    QString szTemp;
    //transform once
    __BinaryRecursion(nNumber);
    szTemp = m_szBinary;
    m_szBinary.clear();
    //transform once
    int nNumChars = szTemp.size();

    for(int i = 0; i < nNumChars; i++)
    {
        vecnSingleByte[i+(8-nNumChars)] = szTemp.mid(i,1).toInt();
    }
    return vecnSingleByte;
}
/////////////////// translate data from 1 bytes to vector /////////////////

/////////////////// translate data from 8 bytes to double precision floating /////////////////
double CHandleServeThread::__BytesTransToBinary(int nNum_1, int nNum_2, int nNum_3, int nNum_4
                                            , int nNum_5, int nNum_6, int nNum_7, int nNum_8)
{
    QVector<int> vecnTemp;
    vecnTemp = __ByteTransToBinaryVec(nNum_1);
    vecnTemp += __ByteTransToBinaryVec(nNum_2);
    vecnTemp += __ByteTransToBinaryVec(nNum_3);
    vecnTemp += __ByteTransToBinaryVec(nNum_4);
    vecnTemp += __ByteTransToBinaryVec(nNum_5);
    vecnTemp += __ByteTransToBinaryVec(nNum_6);
    vecnTemp += __ByteTransToBinaryVec(nNum_7);
    vecnTemp += __ByteTransToBinaryVec(nNum_8);
    int nExponent(0);
    for(int i = 1; i <= 11; i++)   //bit11 means the exponent part
    {
        nExponent +=  vecnTemp[i] * pow(2,11-i);
    }

    double dFraction(1);
    for(int i = 1; i <= 52; i++)
    {
        dFraction += vecnTemp[11+i] * pow(2,-i);
    }
    bool bSign = vecnTemp[0];
    double dReadNum = pow(-1,bSign)*dFraction*pow(2,nExponent-1023);
    return dReadNum;
}
/////////////////// translate data from 8 bytes to double precision floating /////////////////
