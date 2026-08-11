#ifndef CHANDLESERVETHREAD_H
#define CHANDLESERVETHREAD_H
#include <QThread>
#include <QMutex>

/////////////////////////////////////// Macro definition ////////////////////////////////////
#define TIME 4
// q_target  Target joint positions
#define Q_TARGET1  (TIME+8)
#define Q_TARGET2  (TIME+2*8)
#define Q_TARGET3  (TIME+3*8)
#define Q_TARGET4  (TIME+4*8)
#define Q_TARGET5  (TIME+5*8)
#define Q_TARGET6  (TIME+6*8)
// qd_target Target joint velocities
#define QD_TARGET1  (Q_TARGET6+8)
#define QD_TARGET2  (Q_TARGET6+2*8)
#define QD_TARGET3  (Q_TARGET6+3*8)
#define QD_TARGET4  (Q_TARGET6+4*8)
#define QD_TARGET5  (Q_TARGET6+5*8)
#define QD_TARGET6  (Q_TARGET6+6*8)
//  Target joint accelerations
#define QDD_TARGET1  (QD_TARGET6+8)
#define QDD_TARGET2  (QD_TARGET6+2*8)
#define QDD_TARGET3  (QD_TARGET6+3*8)
#define QDD_TARGET4  (QD_TARGET6+4*8)
#define QDD_TARGET5  (QD_TARGET6+5*8)
#define QDD_TARGET6  (QD_TARGET6+6*8)
//  Target joint currents
#define I_TARGET1  (QDD_TARGET6+8)
#define I_TARGET2  (QDD_TARGET6+2*8)
#define I_TARGET3  (QDD_TARGET6+3*8)
#define I_TARGET4  (QDD_TARGET6+4*8)
#define I_TARGET5  (QDD_TARGET6+5*8)
#define I_TARGET6  (QDD_TARGET6+6*8)
//  Target joint moments (torques)
#define M_TARGET1  (I_TARGET6+8)
#define M_TARGET2  (I_TARGET6+2*8)
#define M_TARGET3  (I_TARGET6+3*8)
#define M_TARGET4  (I_TARGET6+4*8)
#define M_TARGET5  (I_TARGET6+5*8)
#define M_TARGET6  (I_TARGET6+6*8)
//  Actual joint positions
#define Q_ACTUAL1  (M_TARGET6+8)
#define Q_ACTUAL2  (M_TARGET6+2*8)
#define Q_ACTUAL3  (M_TARGET6+3*8)
#define Q_ACTUAL4  (M_TARGET6+4*8)
#define Q_ACTUAL5  (M_TARGET6+5*8)
#define Q_ACTUAL6  (M_TARGET6+6*8)
//  Actual joint velocities
#define QD_ACTUAL1  (Q_ACTUAL6+8)
#define QD_ACTUAL2  (Q_ACTUAL6+2*8)
#define QD_ACTUAL3  (Q_ACTUAL6+3*8)
#define QD_ACTUAL4  (Q_ACTUAL6+4*8)
#define QD_ACTUAL5  (Q_ACTUAL6+5*8)
#define QD_ACTUAL6  (Q_ACTUAL6+6*8)
//  Actual joint currents
#define I_ACTUAL1  (QD_ACTUAL6+8)
#define I_ACTUAL2  (QD_ACTUAL6+2*8)
#define I_ACTUAL3  (QD_ACTUAL6+3*8)
#define I_ACTUAL4  (QD_ACTUAL6+4*8)
#define I_ACTUAL5  (QD_ACTUAL6+5*8)
#define I_ACTUAL6  (QD_ACTUAL6+6*8)
//  Joint control currents
#define I_CONTROL1  (I_ACTUAL6+8)
#define I_CONTROL2  (I_ACTUAL6+2*8)
#define I_CONTROL3  (I_ACTUAL6+3*8)
#define I_CONTROL4  (I_ACTUAL6+4*8)
#define I_CONTROL5  (I_ACTUAL6+5*8)
#define I_CONTROL6  (I_ACTUAL6+6*8)
//  Actual Cartesian coordinates of the tool: (x,y,z,rx,ry,rz),
//           where rx, ry and rz is a rotation vector representation of the tool
#define TOOLACTUAL_X  (I_CONTROL6+8)
#define TOOLACTUAL_Y  (I_CONTROL6+2*8)
#define TOOLACTUAL_Z  (I_CONTROL6+3*8)
#define TOOLACTUAL_RX  (I_CONTROL6+4*8)
#define TOOLACTUAL_RY  (I_CONTROL6+5*8)
#define TOOLACTUAL_RZ  (I_CONTROL6+6*8)
// qd_target Actual speed of the tool given in Cartesian coordinates
#define CARTESIAN_X_V  (TOOLACTUAL_RZ+8)
#define CARTESIAN_Y_V  (TOOLACTUAL_RZ+2*8)
#define CARTESIAN_Z_V  (TOOLACTUAL_RZ+3*8)
#define CARTESIAN_RX_V  (TOOLACTUAL_RZ+4*8)
#define CARTESIAN_RY_V  (TOOLACTUAL_RZ+5*8)
#define CARTESIAN_RZ_V  (TOOLACTUAL_RZ+6*8)
// qd_target Generalised forces in the TCP
#define TCPFORCE1  (CARTESIAN_RZ_V+8)
#define TCPFORCE2  (CARTESIAN_RZ_V+2*8)
#define TCPFORCE3  (CARTESIAN_RZ_V+3*8)
#define TCPFORCE4  (CARTESIAN_RZ_V+4*8)
#define TCPFORCE5  (CARTESIAN_RZ_V+5*8)
#define TCPFORCE6  (CARTESIAN_RZ_V+6*8)
// qd_target Target Cartesian coordinates of the tool: (x,y,z,rx,ry,rz), where rx, ry
#define TOOLTARGET_X  (TCPFORCE6+8)
#define TOOLTARGET_Y  (TCPFORCE6+2*8)
#define TOOLTARGET_Z  (TCPFORCE6+3*8)
#define TOOLTARGET_RX  (TCPFORCE6+4*8)
#define TOOLTARGET_RY  (TCPFORCE6+5*8)
#define TOOLTARGET_RZ  (TCPFORCE6+6*8)
// qd_target Target speed of the tool given in Cartesian coordinates
#define TOOLTARGET_X_V  (TOOLTARGET_RZ+8)
#define TOOLTARGET_Y_V  (TOOLTARGET_RZ+2*8)
#define TOOLTARGET_Z_V  (TOOLTARGET_RZ+3*8)
#define TOOLTARGET_RX_V  (TOOLTARGET_RZ+4*8)
#define TOOLTARGET_RY_V  (TOOLTARGET_RZ+5*8)
#define TOOLTARGET_RZ_V  (TOOLTARGET_RZ+6*8)
// qd_target Current state of the digital inputs. NOTE: these are bits encoded a
#define DIGITAL_INPUT_BIT  (TOOLTARGET_RZ_V+8)
// qd_target Temperature of each joint in degrees celsius
#define MOOTORTEMP1  (DIGITAL_INPUT_BIT+8)
#define MOOTORTEMP2  (DIGITAL_INPUT_BIT+2*8)
#define MOOTORTEMP3  (DIGITAL_INPUT_BIT+3*8)
#define MOOTORTEMP4  (DIGITAL_INPUT_BIT+4*8)
#define MOOTORTEMP5  (DIGITAL_INPUT_BIT+5*8)
#define MOOTORTEMP6  (DIGITAL_INPUT_BIT+6*8)
// qd_target Controller realtime thread execution time
#define CONTROLLER_TIMER  (MOOTORTEMP6+8)
// qd_target A value used by Universal Robots software only
#define TESTVAUE  (CONTROLLER_TIMER+8)
// qd_target Robot mode
#define ROBOTMODE  (TESTVAUE+8)
// qd_target Joint control modes
#define JOINTMODE1  (ROBOTMODE+8)
#define JOINTMODE2  (ROBOTMODE+2*8)
#define JOINTMODE3  (ROBOTMODE+3*8)
#define JOINTMODE4  (ROBOTMODE+4*8)
#define JOINTMODE5  (ROBOTMODE+5*8)
#define JOINTMODE6  (ROBOTMODE+6*8)
// qd_target safety mode
#define SAFETYMODE  (JOINTMODE6+8)
// qd_target Tool x,y and z accelerometer values (software version 1.7)
#define CARTESIAN_X_A  (SAFETYMODE+7*8)
#define CARTESIAN_Y_A  (SAFETYMODE+8*8)
#define CARTESIAN_Z_A  (SAFETYMODE+9*8)
// qd_target Speed scaling of the trajectory limiter
#define SPEEDSCAL  (CARTESIAN_Z_A+7*8)
// qd_target Norm of Cartesian linear momentum
#define LINEARMOMENTUM  (SPEEDSCAL+8)
// qd_target Masterboard: Main voltage
#define MAINVOLTAGE  (LINEARMOMENTUM+3*8)
// qd_target Masterboard: Robot voltage (48V)
#define MAINROBOT (MAINVOLTAGE+8)
// qd_target Masterboard: Robot current
#define IROBOT (MAINROBOT+8)
// qd_target Actual joint voltages
#define V_ACTUAL1 (IROBOT+8)
#define V_ACTUAL2 (IROBOT+2*8)
#define V_ACTUAL3 (IROBOT+3*8)
#define V_ACTUAL4 (IROBOT+4*8)
#define V_ACTUAL5 (IROBOT+5*8)
#define V_ACTUAL6 (IROBOT+6*8)
// qd_target Digital outputs
#define DIGITALOUTPUTS (V_ACTUAL6+8)
// qd_target Program state
#define PROGRAMSTATE (DIGITALOUTPUTS+8)

/////////////////////////////////////// Macro definition ////////////////////////////////////

class CRobotStateRT
{
public:
    CRobotStateRT()
    {
        memset(ur_q_target, 0, 6*sizeof(double));
        memset(ur_qd_target, 0, 6*sizeof(double));
        memset(ur_qdd_target, 0, 6*sizeof(double));
        memset(ur_i_target, 0, 6*sizeof(double));
        memset(ur_m_target, 0, 6*sizeof(double));
        memset(ur_q_actual, 0, 6*sizeof(double));
        memset(ur_qd_actual, 0, 6*sizeof(double));
        memset(ur_i_actual, 0, 6*sizeof(double));
        memset(ur_i_control, 0, 6*sizeof(double));
        memset(ur_tool_vector_actual, 0, 6*sizeof(double));
        memset(ur_tcp_speed_actual, 0, 6*sizeof(double));
        memset(ur_tcp_force, 0, 6*sizeof(double));
        memset(ur_tool_vector_target, 0, 6*sizeof(double));
        memset(ur_tcp_speed_target, 0, 6*sizeof(double));
        memset(ur_motor_temperatures, 0, 6*sizeof(double));
        memset(ur_joint_modes, 0, 6*sizeof(double));
        memset(ur_tool_accelerometer_values, 0, 3*sizeof(double));
        memset(ur_v_actual, 0, 6*sizeof(double));
        ur_time = 0;
        ur_digital_input_bits = 0;
        ur_controller_timer = 0;
        ur_robot_mode = 0;
        ur_safety_mode = 0;
        ur_speed_scaling = 0;
        ur_linear_momentum_norm = 0;
        ur_v_main = 0;
        ur_v_robot = 0;
        ur_i_robot = 0;
        ur_digital_outputs = 0;
        ur_program_state = 0;
    }

public:
    /////////////  robot state read from 30003-JZL 1060 bytes //////////////////////
    double ur_time; //Time elapsed since the controller was started
    double ur_q_target[6]; //Target joint positions
    double ur_qd_target[6]; //Target joint velocities
    double ur_qdd_target[6]; //Target joint accelerations
    double ur_i_target[6]; //Target joint currents
    double ur_m_target[6]; //Target joint moments (torques)
    double ur_q_actual[6]; //Actual joint positions
    double ur_qd_actual[6]; //Actual joint velocities
    double ur_i_actual[6]; //Actual joint currents
    double ur_i_control[6]; //Joint control currents
    double ur_tool_vector_actual[6]; //Actual Cartesian coordinates of the tool: (x,y,z,rx,ry,rz), where rx, ry and rz is a rotation vector representation of the tool orientation
    double ur_tcp_speed_actual[6]; //Actual speed of the tool given in Cartesian coordinates
    double ur_tcp_force[6]; //Generalised forces in the TC
    double ur_tool_vector_target[6]; //Target Cartesian coordinates of the tool: (x,y,z,rx,ry,rz), where rx, ry and rz is a rotation vector representation of the tool orientation
    double ur_tcp_speed_target[6]; //Target speed of the tool given in Cartesian coordinates
    double ur_digital_input_bits; //Current state of the digital inputs. NOTE: these are bits encoded as int64_t, e.g. a value of 5 corresponds to bit 0 and bit 2 set high
    double ur_motor_temperatures[6]; //Temperature of each joint in degrees celsius
    double ur_controller_timer; //Controller realtime thread execution time
    double ur_robot_mode; //Robot mode
    double ur_joint_modes[6]; //Joint control modes
    double ur_safety_mode; //Safety mode
    double ur_tool_accelerometer_values[3]; //Tool x,y and z accelerometer values (software version 1.7)
    double ur_speed_scaling; //Speed scaling of the trajectory limiter
    double ur_linear_momentum_norm; //Norm of Cartesian linear momentum
    double ur_v_main; //Masterboard: Main voltage
    double ur_v_robot; //Matorborad: Robot voltage (48V)
    double ur_i_robot; //Masterboard: Robot current
    double ur_v_actual[6]; //Actual joint voltages
    double ur_digital_outputs; //digital outputs
    double ur_program_state; //program state
};

class CHandleServeThread : public QThread
{
public:
    CHandleServeThread();
    void run();
    void tramsmitData(QByteArray* pStatePack, qint64 &BytesRead);
    CRobotStateRT* GetState();

private:
    void __BinaryRecursion(int n);   //translate int(base10) to QString encode based 2
    QVector<int> __ByteTransToBinaryVec(int nNumber);    // translate data from 1 bytes to vector
    double __BytesTransToBinary(int nNum_1, int nNum_2, int nNum_3, int nNum_4,
                                int nNum_5, int nNum_6, int nNum_7, int nNum_8);
    // translate data from 8 bytes to double precision floating
private:
    QByteArray *m_pStatepack;   //pass the ptr instead of memory while data is big
    qint64 m_BytesRead;    //pass the memory while data is small
    QString m_szBinary;
    QMutex m_mutex;
    CRobotStateRT m_robotState;

};

#endif // CHANDLESERVETHREAD_H
