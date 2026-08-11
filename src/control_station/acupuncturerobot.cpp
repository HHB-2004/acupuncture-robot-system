#include "acupuncturerobot.h"
#include "ui_acupuncturerobot.h"

using namespace std;

const double CLOCKS_PER_SECOND = ((clock_t)1000);
//CLOCK_PER_SECOND这个常量表示每一秒（per second）有多少个时钟计时单元
const double CLOCKS_PER_MILLISECOND = ((clock_t)1);
//CLOCK_PER_SECOND这个常量表示每毫秒（per millisecond）有多少个时钟计时单元


#pragma execution_character_set("utf-8")
double Fx = 0; //导纳控制器的输入力信号,以TCP坐标
double Fy = 0;
double Fz = 0;

double Px = 0; //UR输出的位移信号
double Py = 0;
double Pz = 0;
double Rx = 0;
double Ry = 0;
double Rz = 0;

double Vx = 0; //UR输出的速度信号
double Vy = 0;
double Vz = 0;
//double V_Rx = 0;
//double V_Ry = 0;
//double V_Rz = 0;

double Vx_calc = 0;
double Vy_calc = 0;
double Vz_calc = 0;
double Vcurrent=0;
double D = 0;//默认的阻尼参数

AcupunctureRobot::AcupunctureRobot(QWidget *parent)
    : QWidget(parent)
    , ui(new Ui::AcupunctureRobot)
{
    ui->setupUi(this);

    checkUIElements();

    this->setWindowTitle("针灸机器人系统");

    plan = new MissionPlan(this);
    connect(plan->GetStateCycleTimer(), SIGNAL(timeout()), SLOT(displayRobotState()));

    link = new RoboticLink(this);
    int size = 256;
    std::string name = "plugins_communication";
    link->enterShareMemory(name, size);
    double initial[] = { 0, 0, 0, 0, 0, 0 };
    link->writeDataIntoMemory(initial, UR_CURRENT_POSITION, 3);
//    link->writeDataIntoMemory(initial, UR_END_FORCE, 3);
    bool isPause = false;

    // 初始化穴位识别器
    acupointRecognizer = new AcupointRecognizer(this);

    // ★ RealSenseViewer 指针先设为空，真正点击按钮时再创建
    m_rsv = nullptr;

    // 连接穴位坐标信号
    connect(acupointRecognizer, &AcupointRecognizer::acupointDetected,
                this, &AcupunctureRobot::updateAcupointPosition);
    //标签设置
    ui->SuLiaoPosition->setReadOnly(true);
    ui->YinTangPosition->setReadOnly(true);

    connect(ui->Movement_XP, &QPushButton::released, this, &AcupunctureRobot::Movement_Stop);
    connect(ui->Movement_YP, &QPushButton::released, this, &AcupunctureRobot::Movement_Stop);
    connect(ui->Movement_ZP, &QPushButton::released, this, &AcupunctureRobot::Movement_Stop);
    connect(ui->Movement_XN, &QPushButton::released, this, &AcupunctureRobot::Movement_Stop);
    connect(ui->Movement_YN, &QPushButton::released, this, &AcupunctureRobot::Movement_Stop);
    connect(ui->Movement_ZN, &QPushButton::released, this, &AcupunctureRobot::Movement_Stop);
    connect(ui->Rotation_XP, &QPushButton::released, this, &AcupunctureRobot::Movement_Stop);
    connect(ui->Rotation_XN, &QPushButton::released, this, &AcupunctureRobot::Movement_Stop);
    connect(ui->Rotation_YP, &QPushButton::released, this, &AcupunctureRobot::Movement_Stop);
    connect(ui->Rotation_YN, &QPushButton::released, this, &AcupunctureRobot::Movement_Stop);
    connect(ui->Rotation_ZP, &QPushButton::released, this, &AcupunctureRobot::Movement_Stop);
    connect(ui->Rotation_ZN, &QPushButton::released, this, &AcupunctureRobot::Movement_Stop);

    //初始化穴位目标点
    ACPosition[0] = 0.0;
    ACPosition[1] = 0.0;
    ACPosition[2] = 0.0;
    ACPosition[3] = 0.0;
    ACPosition[4] = 0.0;
    ACPosition[5] = 0.0;
    ACPositionRefreshTimer = new QTimer(this);
    ACPositionRefreshTimer->setInterval(100);
    connect(ACPositionRefreshTimer, &QTimer::timeout, this, &AcupunctureRobot::updateACPositionDisplay);
    ACPositionRefreshTimer->start();

    /*****ATI*****/
    myAti = new AtiSensor;
    timer_ati = new QTimer;
    timer_ATIDataAcquisition = new QTimer;
    timer_ForceDataAcquisition = new QTimer;
//    timer_VAcquisition= new QTimer;
//    timer_PosDataAcquisition = new QTimer;


    // 连接图像显示信号
    connect(acupointRecognizer, &AcupointRecognizer::imageReady, this, &AcupunctureRobot::updateCameraView);

    // 连接状态和错误信息显示
    connect(acupointRecognizer, &AcupointRecognizer::statusChanged, ui->StateInformation, &QTextEdit::append);
    connect(acupointRecognizer, &AcupointRecognizer::errorOccurred,
            ui->StateInformation, &QTextEdit::append);

    // 连接控制按钮
    connect(ui->AcupointRecognization, &QPushButton::clicked, this, &AcupunctureRobot::on_AcupointRecognization_clicked);

    //布局设置
    QDoubleSpinBox* spinBox1 = ui->SetFeedValueDoubleSpinBox;
    spinBox1->setSuffix(" mm");
    QLineEdit* spinBoxEdit1 = spinBox1->findChild<QLineEdit*>();
    // 安全判断：避免未找到编辑框导致崩溃
    if (spinBoxEdit1 != nullptr)
    {
        spinBoxEdit1->setAlignment(Qt::AlignCenter); // 设置居中对齐
    }

//    QDoubleSpinBox* spinBox2 = ui->ActualPositionOfFeedMotorLineEdit;
//    spinBox2->setSuffix(" inc");
//    QLineEdit* spinBoxEdit2 = spinBox2->findChild<QLineEdit*>();
//    // 安全判断：避免未找到编辑框导致崩溃
//    if (spinBoxEdit2 != nullptr)
//    {
//        spinBoxEdit2->setAlignment(Qt::AlignCenter); // 设置居中对齐
//    }


    // 获取 QLineEdit 控件指针
    QLineEdit* feedLineEdit = ui->TheoreticalFeedValueLineEdit;

    // 1. 设置文本居中显示（QLineEdit 直接支持 setAlignment）
    feedLineEdit->setAlignment(Qt::AlignCenter);

    // 2. 拼接数值+单位（示例：数值 0，单位 mm/s）
    double feedValue = 0; // 理论进给值（实际从业务逻辑获取）
    QString unit = " inc";  // 固定单位
    QString displayText = QString("%1%2").arg(feedValue, 0, 'f', 0).arg(unit); // 保留0位小数

    // 3. 设置到 LineEdit 中
    feedLineEdit->setText(displayText);

    // 验证连接是否成功
    bool connected = connect(acupointRecognizer, &AcupointRecognizer::acupointDetected,
                this, &AcupunctureRobot::updateAcupointPosition);
    qDebug() << "穴位坐标信号连接状态:" << connected;

    //---------------------末端电机控制--------------------
    for(int i = 0; i < numOfAxis; i++)
    {
        JointValue[i] = 0;              // 理论关节值
        originMotorPos[i] = 0;        // 驱动器上电时，电机的初始位置,也即电机Home位置；1个666用于测试
        targetPos[i] = 0;               // 电机 target position (inc)
        actualPos[i] = 0;             // 电机实际位置 position actual value (inc)
        spinspeed[i] = 0;
    }

    proVel[0] = 8000;  // 电机的profile velocity
    proACC[0] = 12000;    // 电机的profile acceleration
    proDec[0] = 12000;    // 电机的profile deceleration
    AToJCoe[0] = 42906;  // 丝杠到电机的位置转换系数
    nodeId[0] = 1;           // 4个关节电机的nodeID  1：器械进给；2：器械旋转；3：镜进给；4：镜旋转
    ui->ProVelSpinBox->setMaximum(100000); // 设置最大值为 10w
    ui->ProAccSpinBox->setMaximum(100000); // 设置最大值为 10w
    ui->SetFeedValueDoubleSpinBox->setMinimum(-50);
    ui->SetFeedValueDoubleSpinBox->setMaximum(50);
    ui->SetFeedValueDoubleSpinBox->setDecimals(1);
    ui->SetFeedValueDoubleSpinBox->setSingleStep(0.1);
//    ui->ActualPositionOfFeedMotorLineEdit->setRange(-999999, 999999);
    ui->ProVelSpinBox->setAlignment(Qt::AlignCenter);
    ui->ProAccSpinBox->setAlignment(Qt::AlignCenter);
    ui->ActualPositionOfFeedMotorLineEdit->setAlignment(Qt::AlignCenter);


    //这些值代表丝杠初值
    ui->TheoreticalFeedValueLineEdit->setText("0");


    //显示电机实际位置
    ui->ActualPositionOfFeedMotorLineEdit->setText(QString::number(actualPos[0]));


    hKeyHandle = 0;   //robot control parameters init

    //定时刷新界面
    Motor_Timer = new QTimer(this);
    Motor_Timer->setTimerType(Qt::PreciseTimer);
    Motor_Timer->setInterval(15);   // 15ms刷新一次
    qDebug() << "Motor_Timer is start!";
    connect(Motor_Timer, SIGNAL(timeout()), this, SLOT(UpdateProgress()));

    //图表初始化
    pGraph1_1 = nullptr;
    pGraphPosition = nullptr;
    pGraphVelocity = nullptr;
    QPlot_init(ui->ForceWidget, ui->PositionWidget, ui->VelocityWidget);
}

AcupunctureRobot::~AcupunctureRobot()
{
    delete ui;

    link->releaseShareMemory();

    delete acupointRecognizer;  // 新增

    delete myAti;

    delete timer_ati;

    plan->UR_StopMoving();

    plan->GetStateCycleTimer()->stop();

    plan->UR_CloseConnection();

    link->releaseShareMemory();

}

void AcupunctureRobot::Movement_Stop() //私有成员函数，停止移动
{
    if (!plan->UR_GetConnectionState())
        return;
    plan->UR_StopMoving();
}

// 显示识别到的图像到CameraView标签
void AcupunctureRobot::updateCameraView(const QImage &image) {
    if (!image.isNull() && ui->CameraView) {
        QMetaObject::invokeMethod(ui->CameraView, [=]() {
            QImage scaledImage = image.scaled(
                ui->CameraView->size(),
                Qt::KeepAspectRatio,
                Qt::SmoothTransformation
            );
            ui->CameraView->setPixmap(QPixmap::fromImage(scaledImage));
        }, Qt::QueuedConnection);
    }
}

void AcupunctureRobot::displayRobotState()
{
    double pos[3];
    double rad[3];
    plan->UR_ReadToolPosition(pos);
    plan->UR_ReadToolrad(rad);
//    Px = pos[0];
//    Py = pos[1];
//    Pz = pos[2];
//    Rx = rad[0];
//    Ry = rad[1];
//    Rz = rad[2];
    ui->ToolPositionTX->setText(QString::number(pos[0], 'f', 3));
    ui->ToolPositionTY->setText(QString::number(pos[1], 'f', 3));
    ui->ToolPositionTZ->setText(QString::number(pos[2], 'f', 3));
    ui->ToolPositionRX->setText(QString::number(rad[0], 'f', 3));
    ui->ToolPositionRY->setText(QString::number(rad[1], 'f', 3));
    ui->ToolPositionRZ->setText(QString::number(rad[2], 'f', 3));
    link->writeDataIntoMemory(pos, UR_CURRENT_POSITION, 3); //不断实时写入内存
    link->writeDataIntoMemory(rad, UR_CURRENT_POSITION, 3); //不断实时写入内存
//    double state[6];
//    plan->UR_ReadToolVelocity(state);
//    Vx = state[0];
//    Vy = state[1];
//    Vz = state[2];
//    ui->CCT_ToolVelocityTX->setText(QString::number(state[0], 'f', 3));
//    ui->CCT_ToolVelocityTY->setText(QString::number(state[1], 'f', 3));
//    ui->CCT_ToolVelocityTZ->setText(QString::number(state[2], 'f', 3));
//    ui->CCT_ToolVelocityRX->setText(QString::number(state[3], 'f', 3));
//    ui->CCT_ToolVelocityRY->setText(QString::number(state[4], 'f', 3));
//    ui->CCT_ToolVelocityRZ->setText(QString::number(state[5], 'f', 3));
//    link->writeDataIntoMemory(state, UR_CURRENT_SPEED, 3);

}

void AcupunctureRobot::updateAcupointPosition(const QString& name, double x, double y, double z)
{
    qDebug() << "接收到穴位坐标 - 名称:" << name << "坐标:(" << x << "," << y << "," << z << ")";

    // 正确的格式化方法
    QString posText = QString("%1, %2, %3")
                         .arg(x, 0, 'f', 1)
                         .arg(y, 0, 'f', 1)
                         .arg(z, 0, 'f', 1);

    qDebug() << "格式化后的文本:" << posText;

    // 根据穴位名称匹配对应的QLineEdit
    if (name == "素髎") {
        ui->SuLiaoPosition->setText(posText);
        qDebug() << "设置素髎穴位坐标";
    } else if (name == "印堂") {
        ui->YinTangPosition->setText(posText);
        qDebug() << "设置印堂穴位坐标";
    } else if (name == "睛明(左)") {
        ui->JingMingLPosition->setText(posText);
        qDebug() << "设置左睛明穴位坐标";
    } else if (name == "睛明(右)") {
        ui->JingMingRPosition->setText(posText);
        qDebug() << "设置右睛明穴位坐标";
    } else if (name == "承浆") {
        ui->ChengJiangPosition->setText(posText);
        qDebug() << "设置承浆穴位坐标";
    } else {
        qDebug() << "未知穴位名称:" << name;
    }
}

void AcupunctureRobot::updateACPositionDisplay(){
    QString xStr = QString::number(ACPosition[0], 'f', 1); // 保留3位小数
    QString yStr = QString::number(ACPosition[1], 'f', 1);
    QString zStr = QString::number(ACPosition[2], 'f', 1);
    QString rxStr = QString::number(ACPosition[3], 'f', 1);
    QString ryStr = QString::number(ACPosition[4], 'f', 1);
    QString rzStr = QString::number(ACPosition[5], 'f', 1);

    // 设置到对应的QLineEdit
    ui->ACP_X->setText(xStr);
    ui->ACP_Y->setText(yStr);
    ui->ACP_Z->setText(zStr);
    ui->ACP_Rx->setText(rxStr);
    ui->ACP_Ry->setText(ryStr);
    ui->ACP_Rz->setText(rzStr);
}

void AcupunctureRobot::checkUIElements() {
    qDebug() << "SuLiaoPosition exists:" << (ui->SuLiaoPosition != nullptr);
    qDebug() << "YinTangPosition exists:" << (ui->YinTangPosition != nullptr);
    qDebug() << "JingMingLPosition exists:" << (ui->JingMingLPosition != nullptr);
    qDebug() << "JingMingRPosition exists:" << (ui->JingMingRPosition != nullptr);
    qDebug() << "ChengJiangPosition exists:" << (ui->ChengJiangPosition != nullptr);
}

void AcupunctureRobot::onManualPointSelected(double x_mm, double y_mm, double z_mm)
{
    // 写入 sixUR ACPosition 的前三位
    ACPosition[0] = x_mm;
    ACPosition[1] = y_mm;
    ACPosition[2] = z_mm;

    // 立刻刷新一下 UI（也可以只等定时器更新）
    ui->ACP_X->setText(QString::number(ACPosition[0], 'f', 1));
    ui->ACP_Y->setText(QString::number(ACPosition[1], 'f', 1));
    ui->ACP_Z->setText(QString::number(ACPosition[2], 'f', 1));

    ui->StateInformation->append(
        QString("手动选穴坐标(mm)：[%1, %2, %3]")
            .arg(ACPosition[0], 0, 'f', 1)
            .arg(ACPosition[1], 0, 'f', 1)
            .arg(ACPosition[2], 0, 'f', 1)
    );
}

void AcupunctureRobot::on_MotionVelocitySlider_valueChanged(int value)
{
    ui->MotionVelocityValue->blockSignals(true);
    ui->MotionVelocityValue->setValue((double)value); //convert to double
    ui->MotionVelocityValue->blockSignals(false);
}

void AcupunctureRobot::on_MotionVelocityValue_valueChanged(double value)
{
    ui->MotionVelocitySlider->blockSignals(true);
    ui->MotionVelocitySlider->setValue(int(value));
    ui->MotionVelocitySlider->blockSignals(false);
}

void AcupunctureRobot::on_AngleVelocitySlider_valueChanged(int value)
{
    ui->AngleVelocityValue->blockSignals(true);
    ui->AngleVelocityValue->setValue((double)value); //convert to double
    ui->AngleVelocityValue->blockSignals(false);
}

void AcupunctureRobot::on_AngleVelocityValue_valueChanged(double value)
{
    ui->AngleVelocitySlider->blockSignals(true);
    ui->AngleVelocitySlider->setValue(int(value));
    ui->AngleVelocitySlider->blockSignals(false);
}

void AcupunctureRobot::on_BuildConectionButton_clicked()
{
    std::string address;
    if (plan->UR_GetConnectionState()) //已连接，返回的m_isTCPConnected为0
        return;

    address = ui->HostAddresslineEdit->text().toStdString();
    if (plan->UR_BuildConnection(address.c_str()))
    {
        plan->GetStateCycleTimer()->start(100);
//        ui->CCT_FreeDrive->blockSignals(true);
//        ui->CCT_FreeDrive->setChecked(false);
//        ui->CCT_FreeDrive->blockSignals(false);
        ui->StateInformation->append("Build connection successful!");

        double pose[6] = {0,0,161,0,0,0}; //TCP偏移初始化

        ui->TCP_X->setText(QString::number(pose[0]));
        ui->TCP_Y->setText(QString::number(pose[1]));
        ui->TCP_Z->setText(QString::number(pose[2]));
        ui->TCP_Rx->setText(QString::number(pose[3]));
        ui->TCP_Ry->setText(QString::number(pose[4]));
        ui->TCP_Rz->setText(QString::number(pose[5]));

//        memcpy(pose, link->readINIFiles3D("robot-end config", "offset", 0), 3 * sizeof(double));

        std::string command;
        plan->GetCommand()->toolRegister(pose);
        command = plan->GetCommand()->getCommandQueue();
        plan->UR_WriteCommandQueue(command.c_str());
        QString inf = QString("Current TCP:\n[%1, %2, %3, %4, %5, %6]").arg(pose[0], 0, 'f', 1).arg(pose[1], 0, 'f', 1)
                .arg(pose[2], 0, 'f', 1).arg(pose[3], 0, 'f', 1).arg(pose[4], 0, 'f', 1).arg(pose[5], 0, 'f', 1);
        ui->StateInformation->append(inf);
    }
    else ui->StateInformation->append("Build connection failed.");
}

void AcupunctureRobot::on_CloseConectionButton_clicked()
{
    if (!plan->UR_GetConnectionState()) //未连接，返回的m_isTCPConnected为0
        return;

    if (plan->UR_CloseConnection())
    {
        plan->GetStateCycleTimer()->stop();
//        ui->CCT_FreeDrive->blockSignals(true);
//        ui->CCT_FreeDrive->setChecked(false);
//        ui->CCT_FreeDrive->blockSignals(false);
        ui->TCP_X->clear();
        ui->TCP_Y->clear();
        ui->TCP_Z->clear();
        ui->TCP_Rx->clear();
        ui->TCP_Ry->clear();
        ui->TCP_Rz->clear();
        ui->ToolPositionTX->clear();
        ui->ToolPositionTY->clear();
        ui->ToolPositionTZ->clear();
        ui->ToolPositionRX->clear();
        ui->ToolPositionRY->clear();
        ui->ToolPositionRZ->clear();

        ui->StateInformation->append("Close connection successful!");
    }
    else ui->StateInformation->append("Close connection failed.");
}

void AcupunctureRobot::on_ShutDown_clicked()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    plan->UR_PowerDown();
}

void AcupunctureRobot::on_MotionHalt_clicked()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    plan->UR_StopMoving();
}

void AcupunctureRobot::on_TCPSetButton_clicked()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR tcp;
    double offset[6];
    memset(tcp, 0, 6 * sizeof(double));
    tcp[0] = ui->TCP_X->text().toDouble();
    tcp[1] = ui->TCP_Y->text().toDouble();
    tcp[2] = ui->TCP_Z->text().toDouble();
    tcp[3] = ui->TCP_Rx->text().toDouble();
    tcp[4] = ui->TCP_Ry->text().toDouble();
    tcp[5] = ui->TCP_Rz->text().toDouble();
    memcpy(offset, tcp, 6 * sizeof(double));

    std::string command;
    plan->GetCommand()->toolRegister(tcp);
    command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    link->writeINIFiles3D("robot-end config", "offset", offset);
    ui->StateInformation->append(QString("Current TCP:[%1, %2, %3, %4, %5, %6]").arg(tcp[0], 0, 'f', 3)
        .arg(tcp[1], 0, 'f', 3).arg(tcp[2], 0, 'f', 3).arg(tcp[3], 0, 'f', 3).arg(tcp[4], 0, 'f', 3).arg(tcp[5], 0, 'f', 3));
}

void AcupunctureRobot::on_TimerReset_clicked()
{
    if (!plan->UR_GetConnectionState())
        ui->StateInformation->setText("Please build connection first!");
        return;
    plan->GetStateCycleTimer()->stop();
    plan->GetStateCycleTimer()->start(100);
}

void AcupunctureRobot::on_UIClose_clicked()
{
    this->close();
}

void AcupunctureRobot::on_Movement_XP_pressed()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR speedvector; //sixUR是double [6]的数组
    memset(&speedvector, 0, 6 * sizeof(double));
    speedvector[0] = ui->MotionVelocityValue->value();

    std::string command;
    plan->GetCommand()->speedL(speedvector);
    command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    ui->StateInformation->append("Moving along X...");
}

void AcupunctureRobot::on_Movement_XN_pressed()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR speedvector;
    memset(&speedvector, 0, 6 * sizeof(double)); //初始化空间
    speedvector[0] = -1 * ui->MotionVelocityValue->value();

    std::string command;
    plan->GetCommand()->speedL(speedvector); //工具速度
    command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    ui->StateInformation->append("Moving along -X...");
}

void AcupunctureRobot::on_Movement_YP_pressed()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR speedvector;
    memset(&speedvector, 0, 6 * sizeof(double));
    speedvector[1] = ui->MotionVelocityValue->value();

    std::string command;
    plan->GetCommand()->speedL(speedvector);
    command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    ui->StateInformation->append("Moving along Y...");
}

void AcupunctureRobot::on_Movement_YN_pressed()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR speedvector;
    memset(&speedvector, 0, 6 * sizeof(double));
    speedvector[1] = -1 * ui->MotionVelocityValue->value();

    std::string command;
    plan->GetCommand()->speedL(speedvector);
    command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    ui->StateInformation->append("Moving along -Y...");
}

void AcupunctureRobot::on_Movement_ZP_pressed()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR speedvector;
    memset(&speedvector, 0, 6 * sizeof(double));
    speedvector[2] = ui->MotionVelocityValue->value();

    std::string command;
    plan->GetCommand()->speedL(speedvector);
    command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    ui->StateInformation->append("Moving along Z...");
}

void AcupunctureRobot::on_Movement_ZN_pressed()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR speedvector;
    memset(&speedvector, 0, 6 * sizeof(double));
    speedvector[2] = -1 * ui->MotionVelocityValue->value();

    std::string command;
    plan->GetCommand()->speedL(speedvector);
    command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    ui->StateInformation->append("Moving along -Z...");
}

void AcupunctureRobot::on_Rotation_XP_pressed()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR speedvector;
    memset(&speedvector, 0, 6 * sizeof(double));
    speedvector[3] = ui->AngleVelocityValue->value();

    plan->GetCommand()->speedL(speedvector);
    std::string command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    ui->StateInformation->append("Moving along RX...");
}

void AcupunctureRobot::on_Rotation_XN_pressed()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR speedvector;
    memset(&speedvector, 0, 6 * sizeof(double));
    speedvector[3] = -1 * ui->AngleVelocityValue->value();

    plan->GetCommand()->speedL(speedvector);
    std::string command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    ui->StateInformation->append("Moving along -RX...");
}

void AcupunctureRobot::on_Rotation_YP_pressed()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR speedvector;
    memset(&speedvector, 0, 6 * sizeof(double));
    speedvector[4] = ui->AngleVelocityValue->value();

    plan->GetCommand()->speedL(speedvector);
    std::string command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    ui->StateInformation->append("Moving along RY...");
}

void AcupunctureRobot::on_Rotation_YN_pressed()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR speedvector;
    memset(&speedvector, 0, 6 * sizeof(double));
    speedvector[4] = -1 * ui->AngleVelocityValue->value();

    plan->GetCommand()->speedL(speedvector);
    std::string command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    ui->StateInformation->append("Moving along -RY...");
}

void AcupunctureRobot::on_Rotation_ZP_pressed()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR speedvector;
    memset(&speedvector, 0, 6 * sizeof(double));
    speedvector[5] = ui->AngleVelocityValue->value();

    plan->GetCommand()->speedL(speedvector);
    std::string command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    ui->StateInformation->append("Moving along RZ...");
}

void AcupunctureRobot::on_Rotation_ZN_pressed()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR speedvector;
    memset(&speedvector, 0, 6 * sizeof(double));
    speedvector[5] = -1 * ui->AngleVelocityValue->value();

    plan->GetCommand()->speedL(speedvector);
    std::string command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    ui->StateInformation->append("Moving along -RZ...");
}

void AcupunctureRobot::on_MoveL_clicked()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR targetPose;
    memset(&targetPose, 0, 6 * sizeof(double));

    targetPose[0] = ui->Target_X->text().toDouble();
    targetPose[1] = ui->Target_Y->text().toDouble();
    targetPose[2] = ui->Target_Z->text().toDouble();
    targetPose[3] = ui->Target_Rx->text().toDouble();
    targetPose[4] = ui->Target_Ry->text().toDouble();
    targetPose[5] = ui->Target_Rz->text().toDouble();

    std::string command;
    double speed = ui->MotionVelocityValue->value();

    bool keep = ui->PoseFixed->isChecked();
    plan->GetCommand()->moveL(targetPose, speed, 0, keep);
    command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    ui->StateInformation->append("Move to target point with target origentation...");
}




void AcupunctureRobot::on_AcupointRecognization_clicked()
{
    if (!isRecognizing) {
        // 启动识别
        acupointRecognizer->startRecognition();
        ui->AcupointRecognization->setText("停止识别");
        isRecognizing = true;
    } else {
        // 停止识别
        acupointRecognizer->stopRecognition();
        ui->AcupointRecognization->setText("开始识别");
        isRecognizing = false;
        // 清空显示
        ui->CameraView->clear();
    }
}

void AcupunctureRobot::on_Pause_clicked()
{
    {
        // 情况1：未开始识别时点击暂停
        if (!isRecognizing) {
            ui->StateInformation->setText("先开始识别穴位");
            return;
        }

        // 情况2：已开始识别且未暂停（执行暂停）
        if (!isPause) {
            acupointRecognizer->pauseRecognition(); // 执行暂停逻辑
            isPause = true;
            ui->Pause->setText("穴位定位"); // 按钮文本改为“继续”
            ui->StateInformation->setText("已定位"); // 更新状态提示
        }
        // 情况3：已开始识别且已暂停（执行继续）
        else {
            acupointRecognizer->pauseRecognition(); // 执行继续逻辑（函数内部需区分暂停/继续）
            isPause = false;
            ui->Pause->setText("穴位重选"); // 按钮文本改回“穴位重选”
            ui->StateInformation->setText("穴位开始重选"); // 更新状态提示
        }
    }
}

void AcupunctureRobot::on_SuLiaoPushButton_clicked()
{
    // 获取SuLiaoPosition的文本内容
    QString posText = ui->SuLiaoPosition->text();
    if (posText.isEmpty()) {
        ui->StateInformation->append("素髎穴位坐标为空，无法赋值");
        return;
    }

    // 解析坐标值（格式为 "x, y, z"）
    QStringList posParts = posText.split(',');
    if (posParts.size() != 3) {
        ui->StateInformation->append("素髎穴位坐标格式错误");
        return;
    }

    try {
        // 转换为数值并赋值给AcupointPosition的前三个值
        ACPosition[0] = posParts[0].trimmed().toDouble();
        ACPosition[1] = posParts[1].trimmed().toDouble();
        ACPosition[2] = posParts[2].trimmed().toDouble();

        // 输出日志信息
        ui->StateInformation->append(QString("已将素髎穴位坐标赋值给AcupointPosition: [%1, %2, %3]")
            .arg(ACPosition[0], 0, 'f', 1)
            .arg(ACPosition[1], 0, 'f', 1)
            .arg(ACPosition[2], 0, 'f', 1));
    } catch (...) {
        ui->StateInformation->append("素髎穴位坐标转换失败");
    }
}

void AcupunctureRobot::on_YinTangPushButton_clicked()
{
    // 获取SuLiaoPosition的文本内容
    QString posText = ui->YinTangPosition->text();
    if (posText.isEmpty()) {
        ui->StateInformation->append("印堂穴位坐标为空，无法赋值");
        return;
    }

    // 解析坐标值（格式为 "x, y, z"）
    QStringList posParts = posText.split(',');
    if (posParts.size() != 3) {
        ui->StateInformation->append("印堂穴位坐标格式错误");
        return;
    }

    try {
        // 转换为数值并赋值给AcupointPosition的前三个值
        ACPosition[0] = posParts[0].trimmed().toDouble();
        ACPosition[1] = posParts[1].trimmed().toDouble();
        ACPosition[2] = posParts[2].trimmed().toDouble();

        // 输出日志信息
        ui->StateInformation->append(QString("已将印堂穴位坐标赋值给AcupointPosition: [%1, %2, %3]")
            .arg(ACPosition[0], 0, 'f', 1)
            .arg(ACPosition[1], 0, 'f', 1)
            .arg(ACPosition[2], 0, 'f', 1));
    } catch (...) {
        ui->StateInformation->append("印堂穴位坐标转换失败");
    }
}

void AcupunctureRobot::on_JingMingLPushButton_clicked()
{
    // 获取SuLiaoPosition的文本内容
    QString posText = ui->JingMingLPosition->text();
    if (posText.isEmpty()) {
        ui->StateInformation->append("睛明（左）穴位坐标为空，无法赋值");
        return;
    }

    // 解析坐标值（格式为 "x, y, z"）
    QStringList posParts = posText.split(',');
    if (posParts.size() != 3) {
        ui->StateInformation->append("睛明（左）穴位坐标格式错误");
        return;
    }

    try {
        // 转换为数值并赋值给AcupointPosition的前三个值
        ACPosition[0] = posParts[0].trimmed().toDouble();
        ACPosition[1] = posParts[1].trimmed().toDouble();
        ACPosition[2] = posParts[2].trimmed().toDouble();

        // 输出日志信息
        ui->StateInformation->append(QString("已将睛明（左）穴位坐标赋值给AcupointPosition: [%1, %2, %3]")
            .arg(ACPosition[0], 0, 'f', 1)
            .arg(ACPosition[1], 0, 'f', 1)
            .arg(ACPosition[2], 0, 'f', 1));
    } catch (...) {
        ui->StateInformation->append("睛明（左）穴位坐标转换失败");
    }
}

void AcupunctureRobot::on_JingMingRPushButton_clicked()
{
    // 获取SuLiaoPosition的文本内容
    QString posText = ui->JingMingRPosition->text();
    if (posText.isEmpty()) {
        ui->StateInformation->append("睛明（右）穴位坐标为空，无法赋值");
        return;
    }

    // 解析坐标值（格式为 "x, y, z"）
    QStringList posParts = posText.split(',');
    if (posParts.size() != 3) {
        ui->StateInformation->append("睛明（右）穴位坐标格式错误");
        return;
    }

    try {
        // 转换为数值并赋值给AcupointPosition的前三个值
        ACPosition[0] = posParts[0].trimmed().toDouble();
        ACPosition[1] = posParts[1].trimmed().toDouble();
        ACPosition[2] = posParts[2].trimmed().toDouble();

        // 输出日志信息
        ui->StateInformation->append(QString("已将睛明（右）穴位坐标赋值给AcupointPosition: [%1, %2, %3]")
            .arg(ACPosition[0], 0, 'f', 1)
            .arg(ACPosition[1], 0, 'f', 1)
            .arg(ACPosition[2], 0, 'f', 1));
    } catch (...) {
        ui->StateInformation->append("睛明（右）穴位坐标转换失败");
    }
}

void AcupunctureRobot::on_ChengJiangPushButton_clicked()
{
    // 获取SuLiaoPosition的文本内容
    QString posText = ui->ChengJiangPosition->text();
    if (posText.isEmpty()) {
        ui->StateInformation->append("承浆穴位坐标为空，无法赋值");
        return;
    }

    // 解析坐标值（格式为 "x, y, z"）
    QStringList posParts = posText.split(',');
    if (posParts.size() != 3) {
        ui->StateInformation->append("承浆穴位坐标格式错误");
        return;
    }

    try {
        // 转换为数值并赋值给AcupointPosition的前三个值
        ACPosition[0] = posParts[0].trimmed().toDouble();
        ACPosition[1] = posParts[1].trimmed().toDouble();
        ACPosition[2] = posParts[2].trimmed().toDouble();

        // 输出日志信息
        ui->StateInformation->append(QString("已将承浆穴位坐标赋值给AcupointPosition: [%1, %2, %3]")
            .arg(ACPosition[0], 0, 'f', 1)
            .arg(ACPosition[1], 0, 'f', 1)
            .arg(ACPosition[2], 0, 'f', 1));
    } catch (...) {
        ui->StateInformation->append("承浆穴位坐标转换失败");
    }
}

void AcupunctureRobot::on_EndLocation_clicked()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR targetPose;
    memset(&targetPose, 0, 6 * sizeof(double));

    targetPose[0] = ui->ACP_X->text().toDouble();
    targetPose[1] = ui->ACP_Y->text().toDouble();
    targetPose[2] = ui->ACP_Z->text().toDouble();
    targetPose[3] = ui->ACP_Rx->text().toDouble();
    targetPose[4] = ui->ACP_Ry->text().toDouble();
    targetPose[5] = ui->ACP_Rz->text().toDouble();

    std::string command;
    double speed = ui->MotionVelocityValue->value();

    bool keep = ui->PoseFixed_2->isChecked();
    plan->GetCommand()->moveL(targetPose, speed, 0, keep);
    command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    ui->StateInformation->append("Move to target point with target origentation...");
}

void AcupunctureRobot::on_URPositionReset_clicked()
{
    if (!plan->UR_GetConnectionState())
    {
        ui->StateInformation->setText("Please build connection first!");
        return;
    }

    sixUR targetPose;
    memset(&targetPose, 0, 6 * sizeof(double));

    targetPose[0] = 50.0;
    targetPose[1] = 50.0;
    targetPose[2] = 50.0;
    targetPose[3] = 0;
    targetPose[4] = 0;
    targetPose[5] = 0;

    std::string command;
    double speed = ui->MotionVelocityValue->value();

    bool keep = ui->PoseFixed_2->isChecked();
    plan->GetCommand()->moveL(targetPose, speed, 0, keep);
    command = plan->GetCommand()->getCommandQueue();
    plan->UR_WriteCommandQueue(command.c_str());
    ui->StateInformation->append("Move to target point with target origentation...");
}

void AcupunctureRobot::on_ManualSelectAcupointButton_clicked()
{
    // 第一次点击时创建 RealSenseViewer
    if (!m_rsv) {
        m_rsv = new RealSenseViewer();  // 不指定父类，这样它将成为独立窗口

        // 连接 RSV 的点选信号 → 本类槽函数
        connect(m_rsv, &RealSenseViewer::pointSelected,
                this, &AcupunctureRobot::onManualPointSelected);
    }

    // 显示 RealSenseViewer 作为独立窗口
    m_rsv->show();
    m_rsv->raise();  // 提前确保它在前面
    m_rsv->activateWindow();  // 激活该窗口，允许用户交互

    ui->StateInformation->append("手动选穴模式：请在摄像头画面中点击目标点。");
}

/******************************末端电机部分******************************/

void AcupunctureRobot::on_BuildEndMotorConnection_clicked()
{
   //确定电机选择状态
   for(int i = 0; i < numOfAxis; i++)
   {
     // 1. 拼接当前轴的 CheckBox 名称（如 i=0 → "IsSelectedcheckBox_0"）
     QString checkBoxName = QString("IsSelectedcheckBox_%1").arg(i);

     // 2. 动态查找 UI 中的 CheckBox（父控件通常是 centralWidget，需根据你的 UI 结构调整）
     QCheckBox* checkBox = ui->scrollArea->template findChild<QCheckBox*>(checkBoxName);

     // 3. 安全判断：避免控件未找到导致崩溃
     if (checkBox != nullptr)
     {
         // 4. 获取选中状态，存入 isSelected 数组
         isSelected[i] = checkBox->isChecked();
         qDebug() << "轴" << i << "选中状态：" << isSelected[i];
     }
     else
     {
         // 控件未找到（可能是名称拼写错误或 UI 未设计）
         isSelected[i] = false; // 默认未选中
         ui->StateInformation->append(QString("警告：未找到轴%1的复选框（名称：%2）").arg(i).arg(checkBoxName));
     }
    }
    //获取控制器句柄，开始连接末端电机
    qDebug()<<"hKeyHandle is " <<hKeyHandle;
    if(hKeyHandle)              //Close Previous Device
    {
        VCS_CloseDevice(hKeyHandle, &pErrorCode);
        qDebug()<<hKeyHandle;
        //ui->textEditMessage->insertP
    }

    //得到hKeyHandle，非0表示成功
    hKeyHandle = VCS_OpenDeviceDlg(&pErrorCode);
    qDebug()<<hKeyHandle;

    //启动电机位移刷新定时器
    if (hKeyHandle != 0) {
        if (!Motor_Timer->isActive())
            Motor_Timer->start();
    }

    if(hKeyHandle)
    {
        qDebug()<<"VCS_OpenDeviceDlg is successfully!\t";
        ui->StateInformation->append("VCS_OpenDeviceDlg is successfully!");

        // 配置光电开关  VCS_DigitalInputConfiguration(HANDLE KeyHandle, WORD NodeId, WORD DigitalInputNb 输入编号, WORD Configuration,
        //                                           BOOL Mask, BOOL Polarity 1:Low active  0:High active, BOOL ExecutionMask, DWORD* pErrorCode)
        // 正限位（输入编号2是正限位）
        BOOL resultPositiveLimit = VCS_DigitalInputConfiguration(hKeyHandle, nodeId[0], 2, DIC_POSITIVE_LIMIT_SWITCH, 1, 0, 1, &pErrorCode);
        if(!resultPositiveLimit)
        {
            qDebug() << "Error configuring positive limit switch." << endl;
            ui->StateInformation->append("Error configuring positive limit switch.");
        }
        else
        {
            qDebug() << "Successfully configured positive limit switch!" << endl;
            ui->StateInformation->append("Successfully configured positive limit switch!");
        }
        // 负限位
        BOOL resultNegativeLimit = VCS_DigitalInputConfiguration(hKeyHandle, nodeId[0], 1, DIC_NEGATIVE_LIMIT_SWITCH, 1, 0, 1, &pErrorCode);
        if(!resultNegativeLimit)
        {
            qDebug() << "Error configuring negative limit switch." << endl;
            ui->StateInformation->append("Error configuring negative limit switch.");
        }
        else
        {
            qDebug() << "Successfully configured negative limit switch!" << endl;
            ui->StateInformation->append("Successfully configured negative limit switch!");
        }

        for(int i=0; i<numOfAxis; i++)             //clear Fault and set operation mode   一共5个电机
        {
            if(isSelected[i] == false){    // 跳过未选择的电机
                continue;
            }

            //VCS_ClearFault函数   将设备状态从“故障fault”更改为“禁用disable”    返回值：如果成功则不为零；否则为“0”
            if(VCS_ClearFault(hKeyHandle, nodeId[i], &pErrorCode))
            {
                //先使能   VCS_SetEnableState函数，将设备状态更改为“启用enable”。
                VCS_SetEnableState(hKeyHandle, nodeId[i], &pErrorCode);

                // qDebug()<<"VCS_ClearFault"<<nodeId[i]<<"is cleared successfully!\t"<<Qt::endl;
                //设定电机位置为0  VCS_DefinePosition函数，设置新的归位位置。（set a new home position） 返回值：如果成功则不为零；否则为“0”
                VCS_DefinePosition(hKeyHandle,nodeId[i],0,&pErrorCode);

                //电机初始位置置0，得到电机初始位置         VCS_GetPositionIs函数，返回位置实际值。  返回值：如果成功则不为零；否则为“0”
                if(VCS_GetPositionIs(hKeyHandle, nodeId[i], &actualPos[i], &pErrorCode))
                {

                    originMotorPos[i]=actualPos[i];    // 电机的初始位置是目前的实际位置，也就是0
                    qDebug()<<"VCS_GetPositionIs is sucessful,and actualPos"<<i+1<<"is"<<actualPos[i];
                    qDebug()<<" originMotorPos"<<i+1<<"is"<<originMotorPos[i];
                }
                else
                {
                    qDebug()<<"VCS_GetPositionIs()"<<i+1<<"is failed!\t";
                }

            }
        }

        //显示电机实际位置
        ui->ActualPositionOfFeedMotorLineEdit->setText(QString::number(actualPos[0]));


        //调用Configure functions来初始化配置驱动器、电机参数
        //设置电机型号，直流有刷
        for(int i=0; i<numOfAxis; i++)
        {
            if(isSelected[i] == false){    // 跳过未选择的电机
                continue;
            }
//            if(VCS_SetMotorType(hKeyHandle,nodeId[0],MT_DC_MOTOR,&pErrorCode))
//            {
//                ui->StateInformation->append("DC Motor sets successfully");
//            }
//            else
//            {
//                QString errorMsg = QString("DC Motor type sets failed! ErrorCode: 0x%1").arg(pErrorCode, 8, 16, QChar('0')); // 错误码转为 8 位十六进制（EPOS 标准）
//                ui->StateInformation->append(errorMsg);
//            }

            //设置电机参数
            if(VCS_SetDcMotorParameter(hKeyHandle,nodeId[0],308,308,194,&pErrorCode))
            {
                ui->StateInformation->append("DC Motor Parameter sets successfully");
            }
            else
            {
                QString errorMsg = QString("DC Motor Parameter sets failed! ErrorCode: 0x%1").arg(pErrorCode, 8, 16, QChar('0')); // 错误码转为 8 位十六进制（EPOS 标准）
                ui->StateInformation->append(errorMsg);
            }
            //safety
            //设置电机最大跟随误差
            //动态提插的偏差偏差小于0.05mm，故MaxFollowingError（脉冲）= 机械偏差允许值（mm） ÷ 丝杆导程（mm/转） × 齿轮箱减速比 × 编码器脉冲数（IMP/转）= 0.05/1 × 21 × 1024 × 4
            if(VCS_SetMaxFollowingError(hKeyHandle,nodeId[0],4301,&pErrorCode))
            {
                ui->StateInformation->append("DC Motor Max Following Error sets successfully");
            }
            else
            {
                QString errorMsg = QString("DC Motor Parameter sets failed! ErrorCode: 0x%1").arg(pErrorCode, 8, 16, QChar('0')); // 错误码转为 8 位十六进制（EPOS 标准）
                ui->StateInformation->append(errorMsg);
            }
            //设置电机最大轮廓速度
            //假设提插幅度为2.5mm，60次/s，则rmp = 2.5 × 60 × 21 = 8000
            if(VCS_SetMaxProfileVelocity(hKeyHandle,nodeId[0], 6000,&pErrorCode))
            {
                ui->StateInformation->append("DC Motor Max Profile Velocity sets successfully");
            }
            else
            {
                QString errorMsg = QString("DC Motor Parameter sets failed! ErrorCode: 0x%1").arg(pErrorCode, 8, 16, QChar('0')); // 错误码转为 8 位十六进制（EPOS 标准）
                ui->StateInformation->append(errorMsg);
            }
            //设置电机最大加速度，单位为rpm/s，指每秒增加的rpm是多少
            if(VCS_SetMaxAcceleration(hKeyHandle,nodeId[0], 40000,&pErrorCode))
            {
                ui->StateInformation->append("DC Motor Max Profile Acceleration sets successfully");
            }
            else
            {
                QString errorMsg = QString("DC Motor Max Profile Acceleration sets failed! ErrorCode: 0x%1").arg(pErrorCode, 8, 16, QChar('0')); // 错误码转为 8 位十六进制（EPOS 标准）
                ui->StateInformation->append(errorMsg);
            }
            //获得最大跟随误差、最大轮廓速度和最大加速度的反馈
            DWORD pMaxFollowingError;
            if(VCS_GetMaxFollowingError(hKeyHandle,nodeId[0],&pMaxFollowingError, &pErrorCode))
            {
                ui->StateInformation->append(QString("DC Motor Max Following Error sets successfully: %1").arg(pMaxFollowingError));
            }
            else
            {
                QString errorMsg = QString("DC Motor Max Following Error gets failed! ErrorCode: 0x%1").arg(pErrorCode, 8, 16, QChar('0')); // 错误码转为 8 位十六进制（EPOS 标准）
                ui->StateInformation->append(errorMsg);
            }
            DWORD pMaxProfileVelocity;
            if(VCS_GetMaxProfileVelocity(hKeyHandle,nodeId[0],&pMaxProfileVelocity,&pErrorCode))
            {
                ui->StateInformation->append(QString("DC Motor Max Profile Velocity: %1").arg(pMaxProfileVelocity));
            }
            else
            {
                QString errorMsg = QString("DC Motor Max Profile Velocity gets failed! ErrorCode: 0x%1").arg(pErrorCode, 8, 16, QChar('0')); // 错误码转为 8 位十六进制（EPOS 标准）
                ui->StateInformation->append(errorMsg);
            }
            DWORD pMaxAcceleration;
            if(VCS_GetMaxAcceleration(hKeyHandle,nodeId[0],&pMaxAcceleration,&pErrorCode))
            {
                ui->StateInformation->append(QString("DC Motor Max Profile Velocity: %1").arg(pMaxProfileVelocity));
            }
            else
            {
                QString errorMsg = QString("DC Motor Max Profile Velocity gets failed! ErrorCode: 0x%1").arg(pErrorCode, 8, 16, QChar('0')); // 错误码转为 8 位十六进制（EPOS 标准）
                ui->StateInformation->append(errorMsg);
            }
        }
    }
    else
    {
        qDebug()<<"VCS_OpenDeviceDlg is failed!\t";
    }

}

void AcupunctureRobot::on_ReturnZeroButton_clicked()
{
    //确定电机选择状态
    for(int i = 0; i < numOfAxis; i++)
    {
      // 1. 拼接当前轴的 CheckBox 名称（如 i=0 → "IsSelectedcheckBox_0"）
      QString checkBoxName = QString("IsSelectedcheckBox_%1").arg(i);

      // 2. 动态查找 UI 中的 CheckBox（父控件通常是 centralWidget，需根据你的 UI 结构调整）
      QCheckBox* checkBox = ui->scrollArea->template findChild<QCheckBox*>(checkBoxName);

      // 3. 安全判断：避免控件未找到导致崩溃
      if (checkBox != nullptr)
      {
          // 4. 获取选中状态，存入 isSelected 数组
          isSelected[i] = checkBox->isChecked();
          qDebug() << "轴" << i << "选中状态：" << isSelected[i];
      }
      else
      {
          // 控件未找到（可能是名称拼写错误或 UI 未设计）
          isSelected[i] = false; // 默认未选中
          ui->StateInformation->append(QString("警告：未找到轴%1的复选框（名称：%2）").arg(i).arg(checkBoxName));
      }
     }
    //回零方法：记录设备开始时的各电机位置，并设置为各自零点

    //各目标关节值回到0  界面中的设定关节值
    double x = 0;
    ui->SetFeedValueDoubleSpinBox->setValue(x);

    //后续可以了解下actual position回零方法
    // 调用启动所有电机函数。界面EnableAl
    for(int i = 0; i < numOfAxis; i++)
    {
        if(isSelected[i] == false){
            continue;
        }
    VCS_SetEnableState(hKeyHandle, nodeId[i], &pErrorCode);
    }
//    DWORD proVelHome[5] = {1000,50,50,50,50};
//    DWORD proAccHome[5] = {200,20,20,,10};
//    DWORD proDecHome[5] = {200,10,10,10,10};
    BOOL isAbsolute = TRUE;   // 绝对位置模式  ?
    BOOL isImmediately = FALSE;   // 非立即执行模式  ?
    for(int i = 0; i < numOfAxis; i++)
    {
        if(isSelected[i] == false){
            continue;
        }
        // 将操作模式更改为“轮廓位置模式Profile Position Mode (PPM)”   成功则不为0
        VCS_ActivateProfilePositionMode(hKeyHandle,nodeId[i],&pErrorCode);
        // 设置位置配置文件参数   ProfileVelocity,位置曲线速度,以速度单位给出。 ProfileAcceleration,位置轮廓加速度。 ProfileDeceleration,位置曲线减速。
        VCS_SetPositionProfile(hKeyHandle,nodeId[i],proVel[i],proACC[i],proDec[i],&pErrorCode);
        // 开始按照位置曲线移动到目标位置。  Absolute：TRUE，启动绝对运动；FALSE，启动相对运动。   Immediately：TRUE，立即开始；FALSE，等待最后一次定位结束
        VCS_MoveToPosition(hKeyHandle,nodeId[i],originMotorPos[i],isAbsolute,isImmediately,&pErrorCode);
    }
}

void AcupunctureRobot::on_CloseEndMotorConnection_clicked()
{
    on_ReturnZeroButton_clicked();    // 调用回零函数，所有电机回到初始位置。界面的home键。
    //on_DisableAllMotor_2_clicked();  // 电机失能
    if(VCS_CloseAllDevices(&pErrorCode))
    {
        ui->StateInformation->append(QString("VCS_CloseAllDevices() is closed successfully!"));
    }
    else
    {
        ui->StateInformation->append(QString("VCS_CloseAllDevices() is failed!"));
    }
}

void AcupunctureRobot::UpdateProgress()
{
    //确定电机选择状态
    for(int i = 0; i < numOfAxis; i++)
    {
      // 1. 拼接当前轴的 CheckBox 名称（如 i=0 → "IsSelectedcheckBox_0"）
      QString checkBoxName = QString("IsSelectedcheckBox_%1").arg(i);

      // 2. 动态查找 UI 中的 CheckBox（父控件通常是 centralWidget，需根据你的 UI 结构调整）
      QCheckBox* checkBox = ui->scrollArea->template findChild<QCheckBox*>(checkBoxName);

      // 3. 安全判断：避免控件未找到导致崩溃
      if (checkBox != nullptr)
      {
          // 4. 获取选中状态，存入 isSelected 数组
          isSelected[i] = checkBox->isChecked();
          qDebug() << "轴" << i << "选中状态：" << isSelected[i];
      }
    }
    //qDebug()<<"触发定时器中断，开始更新界面"<<Qt::endl;
    //用jointValue变量赋初值代替
   // double originpoint[5] = {0,0,0,0,0};

    //long currentposition[5] = {0,0,0,0,0}; //用actualPos代替
    for(int i=0; i < numOfAxis; i++)
    {
        if(isSelected[i] == false){
            continue;
        }

        //这个函数能得到当前位置 VCS_GetPositionIs returns the position actual value
        if(VCS_GetPositionIs(hKeyHandle, nodeId[i], &actualPos[i], &pErrorCode))
        {
            //qDebug()<<"Motor"<<i+1<<"actual position is"<< actualPos[i]<<Qt::endl;
            //计算各关节值
            //JointValue[i] = float((actualPos[i]+10-originMotorPos[i])/AToJCoe[i]+JointValue[i]);
            // 电机此时的实际位置（inc）对应的关节位置（mm或°）  （+10可能是误差考虑？）
            JointValue[i] = float((actualPos[i] + 10 - originMotorPos[i]) / AToJCoe[i]);
        }
        else
        {
            qDebug()<<"VCS_GetPositionIs()"<<i+1<<"is failed!\t";
            Motor_Timer->stop();                                                         //stop update progress
            return;
        }
        if(VCS_GetVelocityIs(hKeyHandle, nodeId[i], &spinspeed[i], &pErrorCode))
        {
            //qDebug()<<"Motor"<<i+1<<"actual position is"<< actualPos[i]<<Qt::endl;
            //计算各关节值
            //JointValue[i] = float((actualPos[i]+10-originMotorPos[i])/AToJCoe[i]+JointValue[i]);
            // 电机此时的实际位置（inc）对应的关节位置（mm或°）  （+10可能是误差考虑？）
            JointValue[i] = float((actualPos[i] + 10 - originMotorPos[i]) / AToJCoe[i]);
        }
        else
        {
            qDebug()<<"VCS_GetPositionIs()"<<i+1<<"is failed!\t";
            Motor_Timer->stop();                                                         //stop update progress
            return;
        }
    }

    //显示电机实际位置
    ui->ActualPositionOfFeedMotorLineEdit->setText(QString::number(actualPos[0]));



    //the if() code is used to secure the motion range of all motors    用来限位的
//    if( JointValue[0]<-1 || JointValue[0]>12 || JointValue[1]<-181 || JointValue[1]>181 || JointValue[2]<-1
//     || JointValue[2]>16 || JointValue[3]<-46 || JointValue[3]>181 )
//    {
//        qDebug() << "Exceeding the allowable range of joints." << endl;
//        on_StopAllMotor_clicked();                                      //stop all motor moving, important
//        //QMessageBox::information(NULL, "Joints range", "Joints' value is out of range", QMessageBox::Yes);
//        m_timer->stop();
//        return ;
//    }

    //qDebug()<<"开始显示关节角度"<<Qt::endl;

    //QString("%1").arg(value)；  将value转为Qstring,默认保留4为有效数字
    ui->TheoreticalFeedValueLineEdit->setText(QString("%1").arg(JointValue[0], 0, 'f', 2));        //update the joint value
    Show_PlotPosition(ui->PositionWidget, JointValue[0]);
    Show_PlotVelocity(ui->VelocityWidget, spinspeed[0]);
}

void AcupunctureRobot::on_SetEnableStateButton_clicked()
{
    //确定电机选择状态
    for(int i = 0; i < numOfAxis; i++)
    {
      // 1. 拼接当前轴的 CheckBox 名称（如 i=0 → "IsSelectedcheckBox_0"）
      QString checkBoxName = QString("IsSelectedcheckBox_%1").arg(i);

      // 2. 动态查找 UI 中的 CheckBox（父控件通常是 centralWidget，需根据你的 UI 结构调整）
      QCheckBox* checkBox = ui->scrollArea->template findChild<QCheckBox*>(checkBoxName);

      // 3. 安全判断：避免控件未找到导致崩溃
      if (checkBox != nullptr)
      {
          // 4. 获取选中状态，存入 isSelected 数组
          isSelected[i] = checkBox->isChecked();
          qDebug() << "轴" << i << "选中状态：" << isSelected[i];
      }
    }
    for(int i = 0; i<numOfAxis; i++)
    {
        if(isSelected[i] == false){
            continue;
        }

        if(VCS_SetEnableState(hKeyHandle, nodeId[i], &pErrorCode))
        {
            qDebug()<<"VCS_SetEnableState()"<<nodeId[i]<<"is successfully!\t"<<endl;
        }
        else
        {
            qDebug()<<"VCS_SetEnableState()"<<i+1<<"is failed!\t";
        }
    }
    //显示电机实际位置   在界面中的电机实际位置，显示此时电机的实际位置
    ui->ActualPositionOfFeedMotorLineEdit->setText(QString::number(actualPos[0]));
}

void AcupunctureRobot::on_SetDisableStateButton_clicked()
{
    //确定电机选择状态
    for(int i = 0; i < numOfAxis; i++)
    {
      // 1. 拼接当前轴的 CheckBox 名称（如 i=0 → "IsSelectedcheckBox_0"）
      QString checkBoxName = QString("IsSelectedcheckBox_%1").arg(i);

      // 2. 动态查找 UI 中的 CheckBox（父控件通常是 centralWidget，需根据你的 UI 结构调整）
      QCheckBox* checkBox = ui->scrollArea->template findChild<QCheckBox*>(checkBoxName);

      // 3. 安全判断：避免控件未找到导致崩溃
      if (checkBox != nullptr)
      {
          // 4. 获取选中状态，存入 isSelected 数组
          isSelected[i] = checkBox->isChecked();
          qDebug() << "轴" << i << "选中状态：" << isSelected[i];
      }
    }
    for(int i=0; i<numOfAxis; i++)
    {
        if(isSelected[i] == false)
        {
            continue;
        }

        if(VCS_SetDisableState(hKeyHandle, nodeId[i], &pErrorCode))
        {
            qDebug()<<"VCS_SetDisableState()"<<nodeId[i]<<"is successfully!\t"<<endl;
        }
        else
        {
            qDebug()<<"VCS_SetDisableState()"<<i+1<<"is failed!\t";
        }
    }
}

void AcupunctureRobot::on_SetZeroPointButton_clicked()
{
    //确定电机选择状态
    for(int i = 0; i < numOfAxis; i++)
    {
      // 1. 拼接当前轴的 CheckBox 名称（如 i=0 → "IsSelectedcheckBox_0"）
      QString checkBoxName = QString("IsSelectedcheckBox_%1").arg(i);

      // 2. 动态查找 UI 中的 CheckBox（父控件通常是 centralWidget，需根据你的 UI 结构调整）
      QCheckBox* checkBox = ui->scrollArea->template findChild<QCheckBox*>(checkBoxName);

      // 3. 安全判断：避免控件未找到导致崩溃
      if (checkBox != nullptr)
      {
          // 4. 获取选中状态，存入 isSelected 数组
          isSelected[i] = checkBox->isChecked();
          qDebug() << "轴" << i << "选中状态：" << isSelected[i];
      }
    }
    //on_EnableAllMotor_clicked();
    //__int8 HomingMethod = 37;
    long homePostion = 0; //设置回零位置为 0
    for(int i = 0; i<numOfAxis; i++)
    {
        if(isSelected[i] == false){
            continue;
        }

       // VCS_ActivateHomingMode(hKeyHandle,nodeId[i],&pErrorCode);
        //VCS_SetHomingParameter(hKeyHandle,nodeId[i],100,50,20,0,0,0,&pErrorCode);
        //VCS_FindHome(hKeyHandle,nodeId[i],HomingMethod,&pErrorCode);
        //是否下面一个函数就行 是的，使能状态下就能单独调用VCS_DefinePosition()函数来将电机实际位置置0 答：是
        //VCS_SetEnableState(hKeyHandle, nodeId[i], &pErrorCode);
        VCS_DefinePosition(hKeyHandle,nodeId[i],homePostion,&pErrorCode);
        VCS_GetPositionIs(hKeyHandle,nodeId[i],&actualPos[i],&pErrorCode);
        originMotorPos[i] = actualPos[i];
        qDebug()<<"originPos"<<nodeId[i]<<"is"<<originMotorPos[i]<<endl;
    }
    //显示电机实际位置
    ui->ActualPositionOfFeedMotorLineEdit->setText(QString::number(actualPos[0]));

}

void AcupunctureRobot::on_ClearFaultButton_clicked()
{
    //确定电机选择状态
    for(int i = 0; i < numOfAxis; i++)
    {
      // 1. 拼接当前轴的 CheckBox 名称（如 i=0 → "IsSelectedcheckBox_0"）
      QString checkBoxName = QString("IsSelectedcheckBox_%1").arg(i);

      // 2. 动态查找 UI 中的 CheckBox（父控件通常是 centralWidget，需根据你的 UI 结构调整）
      QCheckBox* checkBox = ui->scrollArea->template findChild<QCheckBox*>(checkBoxName);

      // 3. 安全判断：避免控件未找到导致崩溃
      if (checkBox != nullptr)
      {
          // 4. 获取选中状态，存入 isSelected 数组
          isSelected[i] = checkBox->isChecked();
          qDebug() << "轴" << i << "选中状态：" << isSelected[i];
      }
    }
    for(int i=0; i<numOfAxis; i++)
    {
        if(isSelected[i] == false){
            continue;
        }

        if(VCS_ClearFault(hKeyHandle, nodeId[i], &pErrorCode))
        {
            qDebug()<<"VCS_ClearFault()"<<nodeId[i]<<"is successfully!\t"<<endl;
        }
        else
        {
            qDebug()<<"VCS_ClearFault()"<<i+1<<"is failed!\t"<<endl;
        }
    }
}

void AcupunctureRobot::on_StopMotorButton_clicked()
{
    //确定电机选择状态
    for(int i = 0; i < numOfAxis; i++)
    {
      // 1. 拼接当前轴的 CheckBox 名称（如 i=0 → "IsSelectedcheckBox_0"）
      QString checkBoxName = QString("IsSelectedcheckBox_%1").arg(i);

      // 2. 动态查找 UI 中的 CheckBox（父控件通常是 centralWidget，需根据你的 UI 结构调整）
      QCheckBox* checkBox = ui->scrollArea->template findChild<QCheckBox*>(checkBoxName);

      // 3. 安全判断：避免控件未找到导致崩溃
      if (checkBox != nullptr)
      {
          // 4. 获取选中状态，存入 isSelected 数组
          isSelected[i] = checkBox->isChecked();
          qDebug() << "轴" << i << "选中状态：" << isSelected[i];
      }
    }
    for(int i=0; i< numOfAxis; i++)
    {
        if(isSelected[i] == false){
            continue;
        }

        // 将设备状态更改为"quick stop"
        if(VCS_SetQuickStopState(hKeyHandle, nodeId[i], &pErrorCode))
        {
            qDebug()<<"VCS_SetQuickStopState()"<<nodeId[i]<<"is successfully!\t"<<endl;
        }
        else
        {
            qDebug()<<"VCS_SetQuickStopState()"<<i+1<<"is failed!\t";
        }
    }
}

void AcupunctureRobot::on_StartFeedPushButton_clicked()
{
    targetJointValue[0]=ui->SetFeedValueDoubleSpinBox->value();

    DWORD proVEL = static_cast<DWORD>(ui->ProVelSpinBox->value());
    DWORD proAcc = static_cast<DWORD>(ui->ProAccSpinBox->value());
    DWORD proDEC = proAcc;
    BOOL isAbsolute = TRUE;
    BOOL isImmediately = FALSE;
    //确定电机选择状态
    for(int i = 0; i < numOfAxis; i++)
    {
      // 1. 拼接当前轴的 CheckBox 名称（如 i=0 → "IsSelectedcheckBox_0"）
      QString checkBoxName = QString("IsSelectedcheckBox_%1").arg(i);

      // 2. 动态查找 UI 中的 CheckBox（父控件通常是 centralWidget，需根据你的 UI 结构调整）
      QCheckBox* checkBox = ui->scrollArea->template findChild<QCheckBox*>(checkBoxName);

      // 3. 安全判断：避免控件未找到导致崩溃
      if (checkBox != nullptr)
      {
          // 4. 获取选中状态，存入 isSelected 数组
          isSelected[i] = checkBox->isChecked();
          qDebug() << "轴" << i << "选中状态：" << isSelected[i];
      }
    }
    for(int i = 0; i < numOfAxis; i++)
    {
        if(isSelected[i] == false){
            continue;
        }

        //根据目标关节量确定目标电机位置   JointValue?
        // targetPos：给电机输入的目标位置  inc
        // actualPos：电机目前的位置   inc
        // targetJointValue：如果是旋转，目标的旋转角度
        // JointValue：如果是旋转，电机当前的角度。用目标角度减去当前角度，就是需要改变的角度，然后进行一个变换（转换成电机输入的单位，inc），最后用当前电机的加上这个需要改变的，就是目标的电机
        // AToJCoe：
        targetPos[i] = actualPos[i] + long((targetJointValue[i] - JointValue[i])*AToJCoe[i]);
        qDebug()<<"targetPos:"<<targetPos[i]<<endl;   // 打印的是电机的位置（inc）

        //激活轮廓位置模式
        if(VCS_ActivateProfilePositionMode(hKeyHandle,nodeId[i],&pErrorCode) == 0)
        {
            qDebug()<<"VCS_ActivateProfilePositionMode"<<i+1<<"is failed!\t";
            QString errorMsg = QString("VCS_ActivateProfilePositionMode sets failed! ErrorCode: 0x%1")
                                   .arg(pErrorCode, 8, 16, QChar('0'));
            ui->StateInformation->append(errorMsg);
            return; // 如果你确实希望失败就中止后续流程，return 放在大括号里
        }
        else
        {
            ui->StateInformation->append("VCS_ActivateProfilePositionMode sets successfully.");
        }

        // 设置配置参数（最大速度，最大加速度，最大减速度）
        if (VCS_SetPositionProfile(hKeyHandle, nodeId[i], proVEL, proAcc, proDEC, &pErrorCode) == 0)
        {
            qDebug() << "VCS_SetPositionProfile" << (i+1) << "failed!";
            QString errorMsg = QString("Profile Position sets failed! ErrorCode: 0x%1")
                                   .arg(pErrorCode, 8, 16, QChar('0'));
            ui->StateInformation->append(errorMsg);
            return; // 如果你确实希望失败就中止后续流程，return 放在大括号里
        }
        else
        {
            ui->StateInformation->append("Profile Position set successfully.");
        }

        if(VCS_MoveToPosition(hKeyHandle,nodeId[i],targetPos[i],isAbsolute,isImmediately,&pErrorCode)==0)
        {
            qDebug()<<"VCS_MoveToPosition"<<i<<"is failed!\t";
            QString errorMsg = QString("VCS_MoveToPosition sets failed! ErrorCode: 0x%1")
                                   .arg(pErrorCode, 8, 16, QChar('0'));
            ui->StateInformation->append(errorMsg);
            return; // 如果你确实希望失败就中止后续流程，return 放在大括号里
        }
        else
        {
            ui->StateInformation->append("VCS_MoveToPosition sets successfully.");
        }
    }
}

void AcupunctureRobot::on_StopFeedPushButton_clicked()
{
    on_StopMotorButton_clicked();
}


void AcupunctureRobot::on_PositiveLimitRecoveryButton_1_clicked()
{
    // 清除故障信息
    on_ClearFaultButton_clicked();

    // 转换正限位极性
    BOOL resultPositiveLimit = VCS_DigitalInputConfiguration(hKeyHandle, nodeId[0], 2, DIC_POSITIVE_LIMIT_SWITCH, 1, 0, 1, &pErrorCode);
    if(!resultPositiveLimit)
    {
        qDebug() << "Error configuring positive limit switch." << endl;
    }
    else
    {
        qDebug() << "Successfully configured positive limit switch!" << endl;
    }

    // 电机1使能
    if(VCS_SetEnableState(hKeyHandle, nodeId[0], &pErrorCode))
    {
        qDebug() << "VCS_SetEnable 1 is successfully!" << endl;
    }

    // 驱动电机转一圈，距离无所谓，只要出了开关就行
    BOOL is_Absolute = TRUE;
    BOOL is_Immediate = FALSE;
    if(VCS_MoveToPosition(hKeyHandle, nodeId[0], 42908, is_Absolute, is_Immediate, &pErrorCode) == 0)  // 驱动电机转一圈，肯定是转不了一圈就fault了
    {
        qDebug() << "VCS_MoveToPosition 1 is failed!\t" << endl;
    }
    // 读取此时电机的实际位置，换算成此时的关节值（JointValue[0]）和此时设定的关节值（界面显示，targetJointValue[0]）
    if(VCS_GetPositionIs(hKeyHandle, nodeId[0], &actualPos[0], &pErrorCode))
    {
        qDebug() << "VCS_GetPositionIs 1 is successful and actualPose 1 is " << actualPos[0] << endl;
    }
    JointValue[0] = actualPos[0] / AToJCoe[0];   // 此时的关节值
    targetJointValue[0] = JointValue[0];         // 此时的设定关节值和此时的关节值一样

    // ui界面更新显示此时的设定关节值，电机实际位置，理论关节位置（此时关节位置）
    ui->ActualPositionOfFeedMotorLineEdit->setText(QString::number(actualPos[0]));
    ui->SetFeedValueDoubleSpinBox->setValue(targetJointValue[0]);
    ui->TheoreticalFeedValueLineEdit->setText(QString("%1").arg(JointValue[0]));
}

void AcupunctureRobot::on_PositiveLimitRecoveryButton_2_clicked()
{
    // 清除故障信息
    on_ClearFaultButton_clicked();

    // 转换正限位极性
    BOOL resultPositiveLimit = VCS_DigitalInputConfiguration(hKeyHandle, nodeId[0], 2, DIC_POSITIVE_LIMIT_SWITCH, 1, 1, 1, &pErrorCode);
    if(!resultPositiveLimit)
    {
        qDebug() << "Error configuring positive limit switch." << endl;
    }
    else
    {
        qDebug() << "Successfully configured positive limit switch!" << endl;
    }

    // 只有电机1回零
    double y = 0;
    ui->SetFeedValueDoubleSpinBox->setValue(y);
    targetJointValue[0]=ui->SetFeedValueDoubleSpinBox->value();
    // 电机1使能
    if(VCS_SetEnableState(hKeyHandle, nodeId[0], &pErrorCode))
    {
        qDebug() << "VCS_SetEnable 1 is successfully!" << endl;
    }
    // 读取此时电机的实际位置，换算成此时的关节值（JointValue[0]）和此时设定的关节值（界面显示，targetJointValue[0]）
    if(VCS_GetPositionIs(hKeyHandle, nodeId[0], &actualPos[0], &pErrorCode))
    {
        qDebug() << "VCS_GetPositionIs 1 is successful and actualPose 1 is " << actualPos[0] << endl;
    }
    JointValue[0] = actualPos[0] / AToJCoe[0];   // 此时的关节值
    // 驱动电机运动到零点
    targetPos[0] = actualPos[0] + long((targetJointValue[0] - JointValue[0]) * AToJCoe[0]);
    BOOL is_Absolute = TRUE;
    BOOL is_Immediate = FALSE;
    if(VCS_MoveToPosition(hKeyHandle, nodeId[0], targetPos[0], is_Absolute, is_Immediate, &pErrorCode) == 0)
    {
        qDebug() << "VCS_MoveToPosition 1 is failed!\t" << endl;
    }

    // ui界面更新显示此时的设定关节值，电机实际位置，理论关节位置（此时关节位置）
    ui->ActualPositionOfFeedMotorLineEdit->setText(QString::number(actualPos[0]));
    ui->SetFeedValueDoubleSpinBox->setValue(targetJointValue[0]);
    ui->TheoreticalFeedValueLineEdit->setText(QString("%1").arg(JointValue[0]));
}

void AcupunctureRobot::on_NegativeLimitRecoveryButton_1_clicked()
{
    // 清除故障信息
    on_ClearFaultButton_clicked();

    // 转换限位开关极性  1->0  Low active->High active
    // 负限位（输入编号1是负限位）
    BOOL resultNegativeLimit = VCS_DigitalInputConfiguration(hKeyHandle, nodeId[0], 1, DIC_NEGATIVE_LIMIT_SWITCH, 1, 0, 1, &pErrorCode);
    if(!resultNegativeLimit)
    {
        qDebug() << "Error configuring negative limit switch." << endl;
    }
    else
    {
        qDebug() << "Successfully configured negative limit switch!" << endl;
    }

    // 电机1使能
    if(VCS_SetEnableState(hKeyHandle, nodeId[0], &pErrorCode))
    {
        qDebug() << "VCS_SetEnable 1 is successfully!" << endl;
    }

    // 驱动电机转一圈，距离无所谓，只要出了开关就行
    BOOL is_Absolute = TRUE;
    BOOL is_Immediate = FALSE;
    if(VCS_MoveToPosition(hKeyHandle, nodeId[0], -42908, is_Absolute, is_Immediate, &pErrorCode) == 0)  // 驱动电机转一圈，肯定是转不了一圈就fault了
    {
        qDebug() << "VCS_MoveToPosition 1 is failed!\t" << endl;
    }
    // 读取此时电机的实际位置，换算成此时的关节值（JointValue[0]）和此时设定的关节值（界面显示，targetJointValue[0]）
    if(VCS_GetPositionIs(hKeyHandle, nodeId[0], &actualPos[0], &pErrorCode))
    {
        qDebug() << "VCS_GetPositionIs 1 is successful and actualPose 1 is " << actualPos[0] << endl;
    }
    JointValue[0] = actualPos[0] / AToJCoe[0];   // 此时的关节值
    targetJointValue[0] = JointValue[0];         // 此时的设定关节值和此时的关节值一样

    // ui界面更新显示此时的设定关节值，电机实际位置，理论关节位置（此时关节位置）
    ui->ActualPositionOfFeedMotorLineEdit->setText(QString::number(actualPos[0]));
    ui->SetFeedValueDoubleSpinBox->setValue(targetJointValue[0]);
    ui->TheoreticalFeedValueLineEdit->setText(QString("%1").arg(JointValue[0]));
}

void AcupunctureRobot::on_NegativeLimitRecoveryButton_2_clicked()
{
    // 清除故障信息
    on_ClearFaultButton_clicked();

    // 转换限位开关极性  变回原来的Low active
    // 负限位（输入编号1是负限位）
    BOOL resultNegativeLimit = VCS_DigitalInputConfiguration(hKeyHandle, nodeId[0], 1, DIC_NEGATIVE_LIMIT_SWITCH, 1, 1, 1, &pErrorCode);
    if(!resultNegativeLimit)
    {
        qDebug() << "Error configuring negative limit switch." << endl;
    }
    else
    {
        qDebug() << "Successfully configured negative limit switch!" << endl;
    }

    // 只有电机1回零
    double y = 0;
    ui->SetFeedValueDoubleSpinBox->setValue(y);
    targetJointValue[0]=ui->SetFeedValueDoubleSpinBox->value();
    // 电机1使能
    if(VCS_SetEnableState(hKeyHandle, nodeId[0], &pErrorCode))
    {
        qDebug() << "VCS_SetEnable 1 is successfully!" << endl;
    }
    // 读取此时电机的实际位置，换算成此时的关节值（JointValue[0]）和此时设定的关节值（界面显示，targetJointValue[0]）
    if(VCS_GetPositionIs(hKeyHandle, nodeId[0], &actualPos[0], &pErrorCode))
    {
        qDebug() << "VCS_GetPositionIs 1 is successful and actualPose 1 is " << actualPos[0] << endl;
    }
    JointValue[0] = actualPos[0] / AToJCoe[0];   // 此时的关节值
    // 驱动电机运动到零点
    targetPos[0] = actualPos[0] + long((targetJointValue[0] - JointValue[0]) * AToJCoe[0]);
    BOOL is_Absolute = TRUE;
    BOOL is_Immediate = FALSE;
    if(VCS_MoveToPosition(hKeyHandle, nodeId[0], targetPos[0], is_Absolute, is_Immediate, &pErrorCode) == 0)
    {
        qDebug() << "VCS_MoveToPosition 1 is failed!\t" << endl;
    }

    // ui界面更新显示此时的设定关节值，电机实际位置，理论关节位置（此时关节位置）
    ui->ActualPositionOfFeedMotorLineEdit->setText(QString::number(actualPos[0]));
    ui->SetFeedValueDoubleSpinBox->setValue(targetJointValue[0]);
    ui->TheoreticalFeedValueLineEdit->setText(QString("%1").arg(JointValue[0]));
}

void AcupunctureRobot::on_LiftingandThrustingPushButton_clicked()
{
    if (!isLiftingandThrustingRunning) {

        if (LiftingandThrustingTimer == nullptr) {
            LiftingandThrustingTimer = new QTimer(this);
            connect(LiftingandThrustingTimer, &QTimer::timeout,
                    this, &AcupunctureRobot::executePositionMovement);
        }

        DWORD pErrorCode = 0;

        // 1) 激活 PPM
        pErrorCode = 0;
        if (!VCS_ActivateProfilePositionMode(hKeyHandle, nodeId[0], &pErrorCode)) {
            QString errorMsg = QString("Activate Profile Position Mode failed! ErrorCode: 0x%1")
                                   .arg(pErrorCode, 8, 16, QChar('0'));
            ui->StateInformation->append(errorMsg);
            return;
        } else {
            ui->StateInformation->append("Activate Profile Position Mode sets successfully.");
        }

        // 2) 设置 profile
        DWORD vel = 8000, acc = 40000, dec = 40000;
        pErrorCode = 0;
        if (!VCS_SetPositionProfile(hKeyHandle, nodeId[0], vel, acc, dec, &pErrorCode)) {
            QString errorMsg = QString("Set Position Profile failed! ErrorCode: 0x%1")
                                   .arg(pErrorCode, 8, 16, QChar('0'));
            ui->StateInformation->append(errorMsg);
            return;
        } else {
            ui->StateInformation->append("Position Profile set successfully.");
        }

        // 3) 记录中心点 & 幅度
        pErrorCode = 0;
        if (!VCS_GetPositionIs(hKeyHandle, nodeId[0], &liftCenterPos, &pErrorCode)) {
            QString errorMsg = QString("Get Actual Position failed! ErrorCode: 0x%1")
                                   .arg(pErrorCode, 8, 16, QChar('0'));
            ui->StateInformation->append(errorMsg);
            return;
        }

        double a = ui->AmplitudeDoubleSpinBox->value();
        liftAmpInc = static_cast<long>(a * AToJCoe[0]);

        // 4) 先走到负端（只发一条）
        liftToPositive = false;
        long target = liftCenterPos - liftAmpInc;

        pErrorCode = 0;
        if (!VCS_MoveToPosition(hKeyHandle, nodeId[0], target,
                                TRUE /*Absolute*/, TRUE /*Immediately*/, &pErrorCode)) {
            QString errorMsg = QString("MoveToPosition(start) failed! ErrorCode: 0x%1")
                                   .arg(pErrorCode, 8, 16, QChar('0'));
            ui->StateInformation->append(errorMsg);
            return;
        } else {
            ui->StateInformation->append("MoveToPosition(start) sets successfully.");
        }

        isLiftingandThrustingRunning = true;
        LiftingandThrustingTimer->start(5); // 5~20ms 都行；关键是“到位才切换”
        ui->StateInformation->append(
            QString("Lifting & Thrusting started. vel=%1 acc=%2").arg(vel).arg(acc)
        );
    }
    else {
        DWORD pErrorCode = 0;

        if (LiftingandThrustingTimer) {
            LiftingandThrustingTimer->stop();
        }

        pErrorCode = 0;
        if (!VCS_HaltPositionMovement(hKeyHandle, nodeId[0], &pErrorCode)) {
            QString errorMsg = QString("Halt Position Movement failed! ErrorCode: 0x%1")
                                   .arg(pErrorCode, 8, 16, QChar('0'));
            ui->StateInformation->append(errorMsg);
        } else {
            ui->StateInformation->append("Halt Position Movement sets successfully.");
        }

        isLiftingandThrustingRunning = false;
        ui->StateInformation->append("Lifting & Thrusting stopped.");
    }
}

void AcupunctureRobot::executePositionMovement()
{
    if (!isLiftingandThrustingRunning) return;

    DWORD pErrorCode = 0;
    BOOL reached = FALSE;

    pErrorCode = 0;
    if (!VCS_GetMovementState(hKeyHandle, nodeId[0], &reached, &pErrorCode)) {
        QString errorMsg = QString("GetMovementState failed! ErrorCode: 0x%1")
                               .arg(pErrorCode, 8, 16, QChar('0'));
        ui->StateInformation->append(errorMsg);

        if (LiftingandThrustingTimer) LiftingandThrustingTimer->stop();
        isLiftingandThrustingRunning = false;
        return;
    }

    // 未到位：不要发新指令
    if (!reached) return;

    // 到位：切换方向，发下一条
    liftToPositive = !liftToPositive;
    long target = liftCenterPos + (liftToPositive ? +liftAmpInc : -liftAmpInc);

    pErrorCode = 0;
    if (!VCS_MoveToPosition(hKeyHandle, nodeId[0], target,
                            TRUE /*Absolute*/, TRUE /*Immediately*/, &pErrorCode)) {
        QString errorMsg = QString("MoveToPosition(loop) failed! ErrorCode: 0x%1")
                               .arg(pErrorCode, 8, 16, QChar('0'));
        ui->StateInformation->append(errorMsg);

        if (LiftingandThrustingTimer) LiftingandThrustingTimer->stop();
        isLiftingandThrustingRunning = false;
        return;
    }
    // 如需每次换向都记录，可打开这句（否则日志会刷屏）
    // ui->StateInformation->append(QString("MoveToPosition(loop) sets successfully. target=%1").arg(target));
}


/*********************** ATI代码部分 ***********************/
//初始化图表
void AcupunctureRobot::QPlot_init(QCustomPlot* customPlot1, QCustomPlot* customPlot2, QCustomPlot* customPlot3)
{
    //力传感器z轴力图
    pGraph1_1 = customPlot1->addGraph();
    pGraph1_1->setPen(QPen(Qt::red));

    customPlot1->xAxis->setLabel("Time/t");
    customPlot1->yAxis->setLabel("Force/N");

    customPlot1->yAxis->setRange(-0.6, 0.6);
    customPlot1->xAxis->setRange(0, 5);

    customPlot1->legend->setVisible(true);
    pGraph1_1->setName("Z Axis Force");

    // 仍允许交互，但只对 x 轴生效
    customPlot1->setInteractions(QCP::iRangeDrag | QCP::iRangeZoom | QCP::iSelectPlottables);
    customPlot1->axisRect()->setRangeDrag(Qt::Horizontal);
    customPlot1->axisRect()->setRangeZoom(Qt::Horizontal);

    //电机位置图
    pGraphPosition = customPlot2->addGraph();
    pGraphPosition->setPen(QPen(Qt::red));

    customPlot2->xAxis->setLabel("Time/t");
    customPlot2->yAxis->setLabel("Force/N");

    customPlot2->yAxis->setRange(-2, 2);
    customPlot2->xAxis->setRange(0, 5);

    customPlot2->legend->setVisible(true);
    pGraphPosition->setName("Needle Postion");

    // 仍允许交互，但只对 x 轴生效
    customPlot2->setInteractions(QCP::iRangeDrag | QCP::iRangeZoom | QCP::iSelectPlottables);
    customPlot2->axisRect()->setRangeDrag(Qt::Horizontal);
    customPlot2->axisRect()->setRangeZoom(Qt::Horizontal);

    //电机速度图
    pGraphVelocity = customPlot3->addGraph();
    pGraphVelocity->setPen(QPen(Qt::red));

    customPlot3->xAxis->setLabel("Time/t");
    customPlot3->yAxis->setLabel("rpm");

    customPlot3->yAxis->setRange(-10000, 10000);
    customPlot3->xAxis->setRange(0, 5);

    customPlot3->legend->setVisible(true);
    pGraphVelocity->setName("Needle Postion");

    // 仍允许交互，但只对 x 轴生效
    customPlot3->setInteractions(QCP::iRangeDrag | QCP::iRangeZoom | QCP::iSelectPlottables);
    customPlot3->axisRect()->setRangeDrag(Qt::Horizontal);
    customPlot3->axisRect()->setRangeZoom(Qt::Horizontal);
}

void AcupunctureRobot::Show_Plot(QCustomPlot* customPlot, double num)
{
    static double cnt = 0;
    // 给曲线添加数据
    pGraph1_1->addData(cnt, num);
    // 设置x坐标轴显示范围，使其自适应缩放x轴，x轴最大显示200个点
    if (pGraph1_1->dataCount() <= 50)
        customPlot->xAxis->setRange(0, 1);
    else
        customPlot->xAxis->setRange((pGraph1_1->dataCount() - 50) * 0.05, 5 + (pGraph1_1->dataCount() - 50) * 0.05);
    // 更新绘图，这种方式在高填充下太浪费资源。有另一种方式rpQueuedReplot，可避免重复绘图。
    customPlot->replot(QCustomPlot::rpQueuedReplot);
    cnt = cnt + 0.05;
}

void AcupunctureRobot::Show_PlotPosition(QCustomPlot* customPlot, double num)
{
    static double PositionPoint = 0;
    // 给曲线添加数据
    pGraphPosition->addData(PositionPoint, num);
    // 设置x坐标轴显示范围，使其自适应缩放x轴，x轴最大显示200个点
    if (pGraphPosition->dataCount() <= 50)
        customPlot->xAxis->setRange(0, 1);
    else
        customPlot->xAxis->setRange((pGraphPosition->dataCount() - 50) * 0.05, 5 + (pGraphPosition->dataCount() - 50) * 0.05);
    // 更新绘图，这种方式在高填充下太浪费资源。有另一种方式rpQueuedReplot，可避免重复绘图。
    customPlot->replot(QCustomPlot::rpQueuedReplot);
    PositionPoint = PositionPoint + 0.05;
}

void AcupunctureRobot::Show_PlotVelocity(QCustomPlot* customPlot, double num)
{
    static double VelocityPoint = 0;
    // 给曲线添加数据
    pGraphVelocity->addData(VelocityPoint, num);
    // 设置x坐标轴显示范围，使其自适应缩放x轴，x轴最大显示200个点
    if (pGraphVelocity->dataCount() <= 50)
        customPlot->xAxis->setRange(0, 1);
    else
        customPlot->xAxis->setRange((pGraphVelocity->dataCount() - 50) * 0.05, 5 + (pGraphVelocity->dataCount() - 50) * 0.05);
    // 更新绘图，这种方式在高填充下太浪费资源。有另一种方式rpQueuedReplot，可避免重复绘图。
    customPlot->replot(QCustomPlot::rpQueuedReplot);
    VelocityPoint = VelocityPoint + 0.05;
}

void AcupunctureRobot::on_BuildATIConnection_clicked()
{
    bool IsAtiWork = false;
    std::string device = "null";

    const std::string const_calFile = qgetenv("ATI_CALIBRATION_FILE").toStdString();

    IsAtiWork = this->myAti->ATI_loadCalibrateFile(const_calFile); //加载cal文件

    //        qDebug() << "isok:" << isok;
    if(IsAtiWork == false)
    {
        ui->StateInformation->setText("ati starts failed");
    }
    ui->StateInformation->append
            (QString::fromStdString(this->myAti->ATI_showCalibrateFileInfomation()));

    this->myAti->ATI_getAllAvailiableDevices(device);
    QString inf = QString("\nDevice name: ") + QString::fromStdString(device);
    ui->StateInformation->append(inf);
    this->myAti->ATI_configNIDevice(device, true);
    this->myAti->ATI_startTask();

    ui->StateInformation->append("\nATI connect succeed.");

    pGraph1_1->data().data()->clear();
    pGraphPosition->data().data()->clear();
    pGraphVelocity->data().data()->clear();

    //计时器触发,显示力
    connect(timer_ati,SIGNAL(timeout()),this,SLOT(displayAtiState()));
//    flag_ati = 1;
    timer_ati->start(10); //10ms间隔展示


//    }
//    else if(tr("DISCONNECT")==Buttonname)
//    {
//        //实际上并没有中断连接,只是停止显示力信号而已
//        if(timer_ati->isActive())
//            timer_ati->stop();
//        ui->BTN_LinkATI->setText("ConnectATI");
//        ui->CCT_StateInformation->append("\nATI disconnect succeed.");

//        if(timer_ATIDataAcquisition->isActive())
//            timer_ATIDataAcquisition->stop();
//        flag_ati = 0;
//    }
}


void AcupunctureRobot::displayAtiState()//显示力
{
//    ofstream outfile;
//    outfile.open("data.txt",ios::binary|ios::app|ios::in|ios::out);
    //均值滤波
    //哪里来的均值滤波
//    flag_ati = 1;
    int k = 4;
    double c = this->myAti->ATI_readForceData(2);
    QString SNSR_Fx = QString::number( this->myAti->ATI_readForceData(0),'f',k);
    QString SNSR_Fy = QString::number( this->myAti->ATI_readForceData(1),'f',k);
    QString SNSR_Tx = QString::number( this->myAti->ATI_readForceData(3),'f',k);
    QString SNSR_Ty = QString::number( this->myAti->ATI_readForceData(4),'f',k);
    QString SNSR_Tz = QString::number( this->myAti->ATI_readForceData(5),'f',k);



//    if(c>-4.85||c<-5.15)
//    {
        QString SNSR_Fz = QString::number( -c,'f',k);
        ui->ATI_ForceX->setText(SNSR_Fx);
        ui->ATI_ForceY->setText(SNSR_Fy);
        ui->ATI_ForceZ->setText(SNSR_Fz);
        ui->ATI_TorchX->setText(SNSR_Tx);
        ui->ATI_TorchY->setText(SNSR_Ty);
        ui->ATI_TorchZ->setText(SNSR_Tz);
        double temp =this->myAti->ATI_readForceData(2) ;
        double tem = -temp;
        Show_Plot(ui->ForceWidget, tem);

//    }
//    else if(c<-4.85&&c>-5.15)
//    {
//        double randomValue = -5.05 + static_cast<double>(rand()) / RAND_MAX * (-4.95 - (-5.05));
//        QString SNSR_Fz = QString::number( -randomValue, 'f', k);
//        ui->ATI_ForceX->setText(SNSR_Fx);
//        ui->ATI_ForceY->setText(SNSR_Fy);
//        ui->ATI_ForceZ->setText(SNSR_Fz);
//        ui->ATI_TorchX->setText(SNSR_Tx);
//        ui->ATI_TorchY->setText(SNSR_Ty);
//        ui->ATI_TorchZ->setText(SNSR_Tz);
//        Show_Plot(ui->ForceWidget, -randomValue);
//    }


//    if(flag_forceback == 1)
//    {
//        std::vector<double> FDBK_data(6);

//        double a = this->myAti->ATI_readForceData(0);
//        double b = this->myAti->ATI_readForceData(1);
//        double d = this->myAti->ATI_readForceData(3);
//        double e = this->myAti->ATI_readForceData(4);
//        double f = this->myAti->ATI_readForceData(5);

//        FDBK_data[0] = a;
//        FDBK_data[1] = b;
//        FDBK_data[2] = c;
//        FDBK_data[3] = d;
//        FDBK_data[4] = e;
//        FDBK_data[5] = f;

//        if(dhdSetForceAndTorqueAndGripperForce (0.0 + FDBK_data[0], 0.0 + FDBK_data[1], 0.0 + FDBK_data[2],
//                                               0.0 + FDBK_data[3], 0.0 + FDBK_data[4], 0.0 + FDBK_data[5], 0.0) < 0)
//           qDebug() << "Gravity compensation failed!";

//        double actual_force[3];
//        actual_force[0] = a;
//        actual_force[1] = b;
//        actual_force[2] = c;

//        if (master6->o_SetForce(actual_force))
//        {
//            ui->CCT_ShowControlInf->append("the force feedback sucess!!!");
//        }
//        else
//            ui->CCT_ShowControlInf->append("the force feedback error!!!");

//        double Real_Force[3];
//        master6->o_GetForce(Real_Force);

//        ui->CCT_FDBK_ForceX->setText(QString::number(Real_Force[0], 'f', 3));
//        ui->CCT_FDBK_ForceY->setText(QString::number(Real_Force[1], 'f', 3));
//        ui->CCT_FDBK_ForceZ->setText(QString::number(Real_Force[2], 'f', 3));
//        ui->CCT_FDBK_ForceRX->setText(QString::number(FDBK_data[3], 'f', 3));
//        ui->CCT_FDBK_ForceRY->setText(QString::number(FDBK_data[4], 'f', 3));
//        ui->CCT_FDBK_ForceRZ->setText(QString::number(FDBK_data[5], 'f', 3));

//    }

//    std::vector<double> FDBK_data(6);

//    double a = this->myAti->ATI_readForceData(0);
//    double b = this->myAti->ATI_readForceData(1);
//    double d = this->myAti->ATI_readForceData(3);
//    double e = this->myAti->ATI_readForceData(4);
//    double f = this->myAti->ATI_readForceData(5);

//    FDBK_data[0] = a;
//    FDBK_data[1] = b;
//    FDBK_data[2] = c;
//    FDBK_data[3] = d;
//    FDBK_data[4] = e;
//    FDBK_data[5] = f;

////    if(dhdSetForceAndTorqueAndGripperForce (0.0 + FDBK_data[0], 0.0 + FDBK_data[1], 0.0 + FDBK_data[2],
////                                           0.0 + FDBK_data[3], 0.0 + FDBK_data[4], 0.0 + FDBK_data[5], 0.0) < 0)
////       qDebug() << "Gravity compensation failed!";

//    double actual_force[3];
//    actual_force[0] = a;
//    actual_force[1] = b;
//    actual_force[2] = c;

//    if (master6->o_SetForce(actual_force))
//    {
//        ui->CCT_ShowControlInf->append("the force feedback sucess!!!");
//    }
//    else
//        ui->CCT_ShowControlInf->append("the force feedback error!!!");

//    double Real_Force[3];
//    master6->o_GetForce(Real_Force);

//    ui->CCT_FDBK_ForceX->setText(QString::number(Real_Force[0], 'f', 3));
//    ui->CCT_FDBK_ForceY->setText(QString::number(Real_Force[1], 'f', 3));
//    ui->CCT_FDBK_ForceZ->setText(QString::number(Real_Force[2], 'f', 3));
//    ui->CCT_FDBK_ForceRX->setText(QString::number(FDBK_data[3], 'f', 3));
//    ui->CCT_FDBK_ForceRY->setText(QString::number(FDBK_data[4], 'f', 3));
//    ui->CCT_FDBK_ForceRZ->setText(QString::number(FDBK_data[5], 'f', 3));




//    if(recordFrcDatatagg)
//    {

//        outfile<< this->myAti->ATI_readForceData(0)<<" "<< this->myAti->ATI_readForceData(1)<<" "<< this->myAti->ATI_readForceData(2)<<"\n";
//    }
//    else
//    {
//        outfile.close();
    //    }
}

void AcupunctureRobot::ati_data_acquisition()
{
    actualForce_X = this->myAti->ATI_readForceData(0);
    actualForce_Y = this->myAti->ATI_readForceData(1);
    actualForce_Z = this->myAti->ATI_readForceData(2);
    actualTorque_X = this->myAti->ATI_readForceData(3);
    actualTorque_Y = this->myAti->ATI_readForceData(4);
    actualTorque_Z = this->myAti->ATI_readForceData(5);

    QString ati_data_acq = QString("ati_data_acquisition");//open default contents
    if (ati_data_acq.right(4) != ".txt") ati_data_acq.append(".txt");
    QString path = QDir::currentPath();
    path.append("/" + ati_data_acq);//open default contents
    QFile ati_data_acqfile(path);
    ati_data_acqfile.open(QIODevice::WriteOnly|QIODevice::Append);
    QString ati_data_acqdata("");

//    float time = (double)mstimer.nsecsElapsed()/(double)1000000; //纳秒换算成毫秒
//    std::cout<<"The time:"<<time<<std::endl;
    int precision = 3;//精度
    ati_data_acqdata += QString::number(actualForce_X,'f',precision)+"\t";
    ati_data_acqdata += " "+QString::number(actualForce_Y,'f',precision)+"\t";
    ati_data_acqdata += " "+QString::number(actualForce_Z,'f',precision)+"\t";
    ati_data_acqdata += " "+QString::number(actualTorque_X,'f',precision)+"\t";
    ati_data_acqdata += " "+QString::number(actualTorque_Y,'f',precision)+"\t";
    ati_data_acqdata += " "+QString::number(actualTorque_Z,'f',precision)+"\r\n";

    QString ati_data(ati_data_acqdata);
    ati_data_acqfile.write(ati_data.toStdString().c_str());
    ati_data_acqfile.close();
}

void AcupunctureRobot::on_CloseATIConnection_clicked()
{
    if(timer_ati->isActive())
        timer_ati->stop();
    ui->StateInformation->append("\nATI disconnect succeed.");
    if(timer_ATIDataAcquisition->isActive())
        timer_ATIDataAcquisition->stop();
}
