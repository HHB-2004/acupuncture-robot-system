#ifndef ACUPUNCTUREROBOT_H
#define ACUPUNCTUREROBOT_H

#include <QWidget>
#include <MissionPlan.h>
#include <RoboticLink.h>
#include <QLabel>
#include <QTimer>
#include "Eigen\Eigen"
#include "Eigen\Dense"
#include "Eigen\Geometry"
#include "acupoint_recognization.h"
#include "realsenseviewer.h"
#include "atisensor.h"
#include "qcustomplot.h"

/***************全局变量***************/
//导纳控制器的输入力信号
extern double Fx;
extern double Fy;
extern double Fz;

//UR输出的位移信号
extern double Px;
extern double Py;
extern double Pz;
extern double Rx;
extern double Ry;
extern double Rz;

//UR输出的速度信号
extern double Vx;
extern double Vy;
extern double Vz;

extern double Vx_calc;
extern double Vy_calc;
extern double Vz_calc;
extern double D;
extern double Vcurrent;

const double DEG_TO_RAD = M_PI / 180.0;
/***************************************/

QT_BEGIN_NAMESPACE
namespace Ui { class AcupunctureRobot; }
QT_END_NAMESPACE

class AcupunctureRobot : public QWidget
{
    Q_OBJECT

    //-------------力传感器相关代码
private:
    AtiSensor *myAti;

    //配置文件，每个传感器都有对应于自身的.cal文件
    //两种方式加载.cal文件
    //第一种:打开文件夹自己加载所需要的.cal文件
    //第二种:固定的.cal文件路径,不需要每次都手动加载,提高效率

    QString const_calFile;
    QTimer *timer_ati;
//    QElapsedTimer mstimer;
    QTimer *timer_VAcquisition;
    //高频读取ATI数据
    QTimer *timer_ATIDataAcquisition;
    QTimer *timer_ForceDataAcquisition;
    QCPGraph* pGraph1_1;
    double actualForce_X = 0;
    double actualForce_Y = 0;
    double actualForce_Z = 0;
    double actualTorque_X = 0;
    double actualTorque_Y = 0;
    double actualTorque_Z = 0;

private slots:
    void on_BuildATIConnection_clicked();

    void QPlot_init(QCustomPlot* customPlot1, QCustomPlot* customPlot2, QCustomPlot* customPlot3);

    void Show_Plot(QCustomPlot* customPlot, double num);

    void displayAtiState();

private:

    void ati_data_acquisition();


/*************** 其他代码 **********/

public:
    AcupunctureRobot(QWidget *parent = nullptr);
    ~AcupunctureRobot();

private slots:
    void on_BuildConectionButton_clicked();

    void on_CloseConectionButton_clicked();

    void on_ShutDown_clicked();

    void on_MotionHalt_clicked();


    void on_TCPSetButton_clicked();

    void on_TimerReset_clicked();

    void on_UIClose_clicked();

    void on_Movement_XP_pressed();

    void on_Movement_XN_pressed();

    void on_Movement_YP_pressed();

    void on_Movement_YN_pressed();

    void on_Movement_ZP_pressed();

    void on_Movement_ZN_pressed();

    void on_Rotation_XP_pressed();

    void on_Rotation_XN_pressed();

    void on_Rotation_YP_pressed();

    void on_Rotation_YN_pressed();

    void on_Rotation_ZP_pressed();

    void on_Rotation_ZN_pressed();

    void on_MoveL_clicked();

    void on_MotionVelocitySlider_valueChanged(int value);

    void on_MotionVelocityValue_valueChanged(double value);

    void on_AngleVelocitySlider_valueChanged(int value);

    void on_AngleVelocityValue_valueChanged(double value);

    void on_AcupointRecognization_clicked();

    void on_Pause_clicked();

    void on_SuLiaoPushButton_clicked();

    void on_YinTangPushButton_clicked();

    void on_JingMingLPushButton_clicked();

    void on_JingMingRPushButton_clicked();

    void on_ChengJiangPushButton_clicked();

    void on_EndLocation_clicked();

    void on_URPositionReset_clicked();

    // ★ 新增：手动选穴按钮
    void on_ManualSelectAcupointButton_clicked();

    // ★ 新增：接收 RSV 传来的 mm 坐标
    void onManualPointSelected(double x_mm, double y_mm, double z_mm);

    void on_BuildEndMotorConnection_clicked();

    void on_CloseEndMotorConnection_clicked();

    void on_ReturnZeroButton_clicked();

    void on_SetEnableStateButton_clicked();

    void on_SetDisableStateButton_clicked();

    void on_SetZeroPointButton_clicked();

    void on_ClearFaultButton_clicked();

    void on_StopMotorButton_clicked();

    void on_StartFeedPushButton_clicked();

    void on_StopFeedPushButton_clicked();

    void on_PositiveLimitRecoveryButton_1_clicked();

    void on_PositiveLimitRecoveryButton_2_clicked();

    void on_NegativeLimitRecoveryButton_1_clicked();

    void on_NegativeLimitRecoveryButton_2_clicked();

    void UpdateProgress(); //更新末端电机位置

    void on_LiftingandThrustingPushButton_clicked();

    void displayRobotState(); //更新机械臂末端位置


    void on_CloseATIConnection_clicked();

private:
    Ui::AcupunctureRobot *ui;
    MissionPlan *plan;
    RoboticLink *link;
    AcupointRecognizer *acupointRecognizer;  // 新增：穴位识别器实例
    sixUR ACPosition;
    bool isRecognizing;
    bool isPause;
    bool connected;
    QTimer *ACPositionRefreshTimer;
    // ★ 新增：RealSense Viewer 指针
    RealSenseViewer *m_rsv = nullptr;
    QTimer *Motor_Timer;


 /***多轴电机参数***/
    float JointValue[1];    //4个理论关节值
    float targetJointValue[1];  //4个目标关节值
    long spinspeed[1]; //电机转速
    long originMotorPos[1];   //驱动器上电时，4个电机的初始位置,也即电机Home位置；5个666用于测试
    long targetPos[1];        //4个电机 target position (inc)     给电机的输入：脉冲
    long demandPos[1];   //4个电机设定的Position demand value ?
    long actualPos[1];  //4个电机实际位置 position actual value (inc)
    long proVel[1];       //4个电机的profile velocity
    long proACC[1];       //4个电机的profile acceleration
    long proDec[1];      //4个电机的profile deceleration


/*
 * 电机转一圈，512 * 4 = 2048   2048 * 20.95 = 42906 inc
 * 电机转一圈，相当于器械杆旋转360度；丝杠传动1mm
 * 器械杆转1度，电机走 42908 / 360 = 119.188（119）inc
 * 器械杆走1mm，丝杠走1mm，电机42906inc
*/
    float AToJCoe[1];   // 转换关系
    //电机驱动器相关信息
    HANDLE hKeyHandle;   //robot control parameters
    WORD nodeId[1];  //4个关节电机的nodeID，依次是Joint1,Joint2,···,Joint4
    //后续可通过checkbox来完善
    bool isSelected[1];  //用来确定某个关节/轴是否被选中运动
    __int8 Mode = 1;   //默认采用profile position mode
    DWORD pErrorCode;    //执行函数时的错误信息
    int numOfAxis = 1; //默认4个电机
    bool isLiftingandThrustingRunning = false; //电机提插的工作状态
    QTimer *LiftingandThrustingTimer = nullptr; //电机提插定时器
    bool liftToPositive = false;      // 当前下一次要去正端还是负端
    long liftCenterPos = 0;           // 启动时的中心位置（inc）
    long liftAmpInc = 0;              // 幅度（inc）

    //  电机可视化图
    QCPGraph* pGraphPosition;
    QCPGraph* pGraphVelocity;

private:
    void updateAcupointPosition(const QString& name, double x, double y, double z);

    void updateCameraView(const QImage &image);

    void Movement_Stop();

    void checkUIElements();

    void updateACPositionDisplay(); //更新穴位位置

    void executePositionMovement(); // 执行提插位置运动

    void Show_PlotPosition(QCustomPlot* customPlot, double num);

    void Show_PlotVelocity(QCustomPlot* customPlot, double num);

};
#endif // ACUPUNCTUREROBOT_H
