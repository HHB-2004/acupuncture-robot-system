#include "mainwindow.h"
#include "qcustomplot.h"

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QCheckBox>
#include <QPushButton>
#include <QTextEdit>
#include <QLabel>
#include <QTimer>
#include <QFile>
#include <QDir>
#include <QCoreApplication>
#include <QTextStream>
#include <QDateTime>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGroupBox>
#include <QWidget>
#include <QtMath>
#include <cmath>

namespace {
constexpr double kMaximumVelocityRpm = 6000.0;
}

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
{
    buildUi();

    serviceTimer = new QTimer(this);
    serviceTimer->setTimerType(Qt::PreciseTimer);
    serviceTimer->setInterval(5);
    connect(serviceTimer, &QTimer::timeout, this, &MainWindow::serviceTrajectory);

    plotTimer = new QTimer(this);
    plotTimer->setTimerType(Qt::PreciseTimer);
    plotTimer->setInterval(50);
    connect(plotTimer, &QTimer::timeout, this, &MainWindow::updatePositionPlot);

    plotClock.start();
    logMessage("独立手法测试模块已启动。请先连接 EPOS，再使能电机。");
}

MainWindow::~MainWindow()
{
    closeMotionLog("程序退出");
    if (trajectoryRunning)
        stopTrajectory("程序退出，轨迹已停止。", true);
    if (deviceHandle && deviceHandle != INVALID_HANDLE_VALUE) {
        DWORD errorCode = 0;
        VCS_CloseDevice(deviceHandle, &errorCode);
    }
}

void MainWindow::buildUi()
{
    setWindowTitle("针灸手法轨迹 EPOS 独立测试");
    resize(1280, 920);

    QWidget *central = new QWidget(this);
    setCentralWidget(central);
    QHBoxLayout *rootLayout = new QHBoxLayout(central);

    QGroupBox *controlGroup = new QGroupBox("控制参数", central);
    controlGroup->setMaximumWidth(410);
    QGridLayout *controls = new QGridLayout(controlGroup);

    methodBox = new QComboBox(controlGroup);
    methodBox->addItems({"平补平泻", "提插补法", "提插泻法"});
    modeBox = new QComboBox(controlGroup);
    modeBox->addItems({"IPM / PVT 缓冲", "PPM 定时跟随（兼容测试）"});
    directionBox = new QComboBox(controlGroup);
    directionBox->addItems({"正方向（+）", "负方向（-）"});

    amplitudeBox = new QDoubleSpinBox(controlGroup);
    amplitudeBox->setRange(0.1, 12.0);
    amplitudeBox->setDecimals(2);
    amplitudeBox->setValue(0.5);
    amplitudeBox->setSuffix(" mm");

    frequencyBox = new QDoubleSpinBox(controlGroup);
    frequencyBox->setRange(1.0, 300.0);
    frequencyBox->setDecimals(1);
    frequencyBox->setValue(30.0);
    frequencyBox->setSuffix(" 次/min");

    durationBox = new QDoubleSpinBox(controlGroup);
    durationBox->setRange(0.5, 3600.0);
    durationBox->setDecimals(1);
    durationBox->setValue(5.0);
    durationBox->setSuffix(" s");

    incPerMmBox = new QDoubleSpinBox(controlGroup);
    incPerMmBox->setRange(1.0, 1000000.0);
    incPerMmBox->setDecimals(1);
    // 实机标定：原7151 inc/mm时实际行程为设定值的2倍，因此按
    // new = old * commanded / measured 修正为3575.5 inc/mm。
    incPerMmBox->setValue(3575.5);
    incPerMmBox->setSuffix(" inc/mm");

    encoderCountsBox = new QDoubleSpinBox(controlGroup);
    encoderCountsBox->setRange(1.0, 1000000.0);
    encoderCountsBox->setDecimals(0);
    encoderCountsBox->setValue(2048.0);
    encoderCountsBox->setSuffix(" qc/电机转");

    nodeIdBox = new QSpinBox(controlGroup);
    nodeIdBox->setRange(1, 127);
    nodeIdBox->setValue(1);

    manualPositionBox = new QDoubleSpinBox(controlGroup);
    manualPositionBox->setRange(-1000.0, 1000.0);
    manualPositionBox->setDecimals(3);
    manualPositionBox->setValue(1.0);
    manualPositionBox->setSuffix(" mm");

    manualVelocityBox = new QDoubleSpinBox(controlGroup);
    manualVelocityBox->setRange(1.0, 6000.0);
    manualVelocityBox->setDecimals(0);
    manualVelocityBox->setValue(200.0);
    manualVelocityBox->setSuffix(" rpm");

    manualAccelerationBox = new QDoubleSpinBox(controlGroup);
    manualAccelerationBox->setRange(1.0, 10000000.0);
    manualAccelerationBox->setDecimals(0);
    manualAccelerationBox->setValue(10000.0);
    manualAccelerationBox->setSuffix(" rpm/s");

    negativeLimitBox = new QDoubleSpinBox(controlGroup);
    negativeLimitBox->setRange(-1000.0, 1000.0);
    negativeLimitBox->setDecimals(3);
    negativeLimitBox->setValue(-10.0);
    negativeLimitBox->setSuffix(" mm");
    positiveLimitBox = new QDoubleSpinBox(controlGroup);
    positiveLimitBox->setRange(-1000.0, 1000.0);
    positiveLimitBox->setDecimals(3);
    positiveLimitBox->setValue(10.0);
    positiveLimitBox->setSuffix(" mm");
    softwareLimitCheck = new QCheckBox("启用软件正负限位", controlGroup);
    softwareLimitCheck->setChecked(false);

    limitPolarityBox = new QComboBox(controlGroup);
    limitPolarityBox->addItems({"高电平有效（原系统配置）", "低电平有效"});

    int row = 0;
    controls->addWidget(new QLabel("手法"), row, 0); controls->addWidget(methodBox, row++, 1);
    controls->addWidget(new QLabel("执行模式"), row, 0); controls->addWidget(modeBox, row++, 1);
    controls->addWidget(new QLabel("幅度"), row, 0); controls->addWidget(amplitudeBox, row++, 1);
    controls->addWidget(new QLabel("频率"), row, 0); controls->addWidget(frequencyBox, row++, 1);
    controls->addWidget(new QLabel("时间"), row, 0); controls->addWidget(durationBox, row++, 1);
    controls->addWidget(new QLabel("运动方向"), row, 0); controls->addWidget(directionBox, row++, 1);
    controls->addWidget(new QLabel("位置换算"), row, 0); controls->addWidget(incPerMmBox, row++, 1);
    controls->addWidget(new QLabel("编码器四倍频计数"), row, 0); controls->addWidget(encoderCountsBox, row++, 1);
    controls->addWidget(new QLabel("节点 ID"), row, 0); controls->addWidget(nodeIdBox, row++, 1);

    controls->addWidget(new QLabel("手动位置/进给值"), row, 0); controls->addWidget(manualPositionBox, row++, 1);
    controls->addWidget(new QLabel("定位速度"), row, 0); controls->addWidget(manualVelocityBox, row++, 1);
    controls->addWidget(new QLabel("定位加速度"), row, 0); controls->addWidget(manualAccelerationBox, row++, 1);
    moveAbsoluteButton = new QPushButton("绝对定位", controlGroup);
    moveRelativeButton = new QPushButton("相对进给", controlGroup);
    controls->addWidget(moveAbsoluteButton, row, 0); controls->addWidget(moveRelativeButton, row++, 1);
    returnZeroButton = new QPushButton("回零（移动到0）", controlGroup);
    defineZeroButton = new QPushButton("当前位置设为零", controlGroup);
    controls->addWidget(returnZeroButton, row, 0); controls->addWidget(defineZeroButton, row++, 1);

    controls->addWidget(softwareLimitCheck, row++, 0, 1, 2);
    controls->addWidget(new QLabel("软件负限位"), row, 0); controls->addWidget(negativeLimitBox, row++, 1);
    controls->addWidget(new QLabel("软件正限位"), row, 0); controls->addWidget(positiveLimitBox, row++, 1);
    controls->addWidget(new QLabel("硬限位极性"), row, 0); controls->addWidget(limitPolarityBox, row++, 1);
    configureLimitsButton = new QPushButton("配置硬限位 IN1-/IN2+", controlGroup);
    readInputsButton = new QPushButton("读取限位输入", controlGroup);
    controls->addWidget(configureLimitsButton, row, 0); controls->addWidget(readInputsButton, row++, 1);
    limitStateLabel = new QLabel("限位输入：未读取", controlGroup);
    controls->addWidget(limitStateLabel, row++, 0, 1, 2);

    connectButton = new QPushButton("连接 EPOS（设备对话框）", controlGroup);
    disconnectButton = new QPushButton("断开", controlGroup);
    enableButton = new QPushButton("清故障并使能", controlGroup);
    executeButton = new QPushButton("执行手法", controlGroup);
    executeButton->setMinimumHeight(44);
    clearPlotButton = new QPushButton("清空曲线", controlGroup);
    haltButton = new QPushButton("立即停止全部运动", controlGroup);
    haltButton->setStyleSheet("background:#b00020;color:white;font-weight:bold;");
    connectionLabel = new QLabel("未连接", controlGroup);
    connectionLabel->setStyleSheet("color:#b00020;font-weight:bold;");

    controls->addWidget(connectButton, row, 0, 1, 2); ++row;
    controls->addWidget(disconnectButton, row, 0); controls->addWidget(enableButton, row++, 1);
    controls->addWidget(executeButton, row, 0, 1, 2); ++row;
    controls->addWidget(haltButton, row++, 0, 1, 2);
    controls->addWidget(clearPlotButton, row, 0); controls->addWidget(connectionLabel, row++, 1);

    logEdit = new QTextEdit(controlGroup);
    logEdit->setReadOnly(true);
    logEdit->setMinimumHeight(140);
    controls->addWidget(logEdit, row, 0, 1, 2);
    controls->setRowStretch(row, 1);

    positionPlot = new QCustomPlot(central);
    targetGraph = positionPlot->addGraph();
    targetGraph->setName("目标位置");
    targetGraph->setPen(QPen(QColor(30, 100, 220), 2));
    actualGraph = positionPlot->addGraph();
    actualGraph->setName("实际位置");
    actualGraph->setLineStyle(QCPGraph::lsLine);
    actualGraph->setScatterStyle(QCPScatterStyle::ssNone);
    actualGraph->setPen(QPen(QColor(220, 50, 50), 2));
    positionPlot->legend->setVisible(true);
    positionPlot->xAxis->setLabel("时间 / s");
    positionPlot->yAxis->setLabel("电机位置 / mm");
    positionPlot->xAxis->setRange(0, 10);
    positionPlot->yAxis->setRange(0, 10);

    rootLayout->addWidget(controlGroup);
    rootLayout->addWidget(positionPlot, 1);

    connect(connectButton, &QPushButton::clicked, this, &MainWindow::connectDevice);
    connect(disconnectButton, &QPushButton::clicked, this, &MainWindow::disconnectDevice);
    connect(enableButton, &QPushButton::clicked, this, &MainWindow::enableDevice);
    connect(executeButton, &QPushButton::clicked, this, &MainWindow::executeOrStop);
    connect(clearPlotButton, &QPushButton::clicked, this, &MainWindow::clearPlot);
    connect(moveAbsoluteButton, &QPushButton::clicked, this, &MainWindow::moveAbsolutePosition);
    connect(moveRelativeButton, &QPushButton::clicked, this, &MainWindow::moveRelativePosition);
    connect(returnZeroButton, &QPushButton::clicked, this, &MainWindow::returnToZero);
    connect(defineZeroButton, &QPushButton::clicked, this, &MainWindow::defineCurrentAsZero);
    connect(haltButton, &QPushButton::clicked, this, &MainWindow::haltAllMotion);
    connect(configureLimitsButton, &QPushButton::clicked, this, &MainWindow::configureLimitSwitches);
    connect(readInputsButton, &QPushButton::clicked, this, &MainWindow::readLimitInputs);
}

void MainWindow::logMessage(const QString &message)
{
    logEdit->append(QString("[%1] %2")
                    .arg(QDateTime::currentDateTime().toString("HH:mm:ss.zzz"), message));
}

void MainWindow::startMotionLog(const QString &motionType)
{
    closeMotionLog("开始新的执行");
    QDir logDirectory(QCoreApplication::applicationDirPath() + "/logs");
    if (!logDirectory.exists() && !logDirectory.mkpath(".")) {
        logMessage("创建运动日志目录失败：" + logDirectory.absolutePath());
        return;
    }
    QString safeType = motionType;
    for (const QChar forbidden : QString("\\/:*?\"<>|"))
        safeType.replace(forbidden, '_');
    const QString fileName = QString("%1_%2.csv")
        .arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz"), safeType);
    motionLogFile = new QFile(logDirectory.filePath(fileName), this);
    if (!motionLogFile->open(QIODevice::WriteOnly | QIODevice::Text)) {
        logMessage("创建运动日志失败：" + motionLogFile->errorString());
        delete motionLogFile;
        motionLogFile = nullptr;
        return;
    }
    motionLogStream = new QTextStream(motionLogFile);
    motionLogStream->setCodec("UTF-8");
    motionLogType = motionType;
    motionLogClock.restart();
    *motionLogStream
        << "timestamp,elapsed_s,event,motion_type,target_mm,actual_mm,error_mm,"
           "target_inc,actual_inc,error_inc,actual_velocity_rpm,actual_current_mA,"
           "target_reached,fault,in1_raw,in2_raw,digital_inputs_hex,inc_per_mm,event_reason\n";
    motionLogFile->flush();
    logMessage("本次执行日志：" + QDir::toNativeSeparators(motionLogFile->fileName()));
}

void MainWindow::appendMotionLogSample(double targetMm, long targetInc,
                                       double actualMm, long actualInc,
                                       long actualVelocityRpm, short actualCurrentMa,
                                       BOOL targetReached, BOOL fault,
                                       WORD digitalInputs)
{
    if (!motionLogStream || !motionLogFile || !motionLogFile->isOpen()) return;
    *motionLogStream
        << QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss.zzz") << ','
        << QString::number(motionLogClock.elapsed() / 1000.0, 'f', 3) << ",sample,"
        << motionLogType << ','
        << QString::number(targetMm, 'f', 6) << ','
        << QString::number(actualMm, 'f', 6) << ','
        << QString::number(actualMm - targetMm, 'f', 6) << ','
        << targetInc << ',' << actualInc << ',' << (actualInc - targetInc) << ','
        << actualVelocityRpm << ',' << actualCurrentMa << ','
        << static_cast<int>(targetReached) << ',' << static_cast<int>(fault) << ','
        << ((digitalInputs & 0x0001) ? 1 : 0) << ','
        << ((digitalInputs & 0x0002) ? 1 : 0) << ','
        << QString("0x%1").arg(digitalInputs, 4, 16, QChar('0')) << ','
        << QString::number(incrementsPerMm, 'f', 3) << ",\n";
    motionLogFile->flush();
}

void MainWindow::closeMotionLog(const QString &reason)
{
    if (!motionLogFile) return;
    if (motionLogStream && motionLogFile->isOpen()) {
        QStringList fields;
        for (int i = 0; i < 19; ++i) fields.append(QString());
        fields[0] = QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss.zzz");
        fields[1] = QString::number(motionLogClock.elapsed() / 1000.0, 'f', 3);
        fields[2] = "end";
        fields[3] = motionLogType;
        fields[18] = QString(reason).replace(',', ' ');
        *motionLogStream << fields.join(',') << '\n';
        motionLogStream->flush();
    }
    delete motionLogStream;
    motionLogStream = nullptr;
    motionLogFile->close();
    delete motionLogFile;
    motionLogFile = nullptr;
    motionLogType.clear();
}

QString MainWindow::errorText(DWORD errorCode) const
{
    char buffer[1024] = {0};
    if (VCS_GetErrorInfo(errorCode, buffer, sizeof(buffer)))
        return QString("0x%1: %2").arg(errorCode, 8, 16, QChar('0')).arg(buffer);
    return QString("0x%1").arg(errorCode, 8, 16, QChar('0'));
}

void MainWindow::connectDevice()
{
    if (connected) {
        logMessage("设备已经连接。");
        return;
    }
    lastError = 0;
    deviceHandle = VCS_OpenDeviceDlg(&lastError);
    if (!deviceHandle || deviceHandle == INVALID_HANDLE_VALUE) {
        deviceHandle = nullptr;
        logMessage("连接失败：" + errorText(lastError));
        return;
    }
    nodeId = static_cast<WORD>(nodeIdBox->value());
    connected = true;
    enabled = false;
    connectionLabel->setText(QString("已连接，Node %1").arg(nodeId));
    connectionLabel->setStyleSheet("color:#006400;font-weight:bold;");
    plotTimer->start();

    WORD motorType = 0;
    if (VCS_GetMotorType(deviceHandle, nodeId, &motorType, &lastError))
        logMessage(QString("连接成功，节点 %1，电机类型 %2。").arg(nodeId).arg(motorType));
    else
        logMessage("连接成功，但读取电机类型失败：" + errorText(lastError));
}

void MainWindow::disconnectDevice()
{
    if (!connected) return;
    if (trajectoryRunning) stopTrajectory("断开连接前停止轨迹。", true);
    if (manualMotionRunning) {
        VCS_HaltPositionMovement(deviceHandle, nodeId, &lastError);
        manualMotionRunning = false;
    }
    closeMotionLog("设备断开");
    plotTimer->stop();
    lastError = 0;
    if (!VCS_CloseDevice(deviceHandle, &lastError))
        logMessage("关闭设备失败：" + errorText(lastError));
    else
        logMessage("设备已断开。");
    deviceHandle = nullptr;
    connected = false;
    enabled = false;
    connectionLabel->setText("未连接");
    connectionLabel->setStyleSheet("color:#b00020;font-weight:bold;");
}

void MainWindow::enableDevice()
{
    if (!connected) {
        logMessage("请先连接设备。");
        return;
    }
    lastError = 0;
    BOOL fault = FALSE;
    if (VCS_GetFaultState(deviceHandle, nodeId, &fault, &lastError) && fault) {
        if (!VCS_ClearFault(deviceHandle, nodeId, &lastError)) {
            logMessage("清除故障失败：" + errorText(lastError));
            return;
        }
    }
    if (!VCS_SetEnableState(deviceHandle, nodeId, &lastError)) {
        logMessage("使能失败：" + errorText(lastError));
        return;
    }
    enabled = true;
    DWORD maximumVelocity = 0;
    DWORD maximumAcceleration = 0;
    if (!VCS_GetMaxProfileVelocity(deviceHandle, nodeId, &maximumVelocity, &lastError)
            || maximumVelocity == 0) {
        logMessage("读取EPOS最大速度失败：" + errorText(lastError));
        VCS_SetDisableState(deviceHandle, nodeId, &lastError);
        enabled = false;
        return;
    }
    if (!VCS_GetMaxAcceleration(deviceHandle, nodeId, &maximumAcceleration, &lastError)
            || maximumAcceleration == 0) {
        logMessage("读取EPOS最大加速度(0x60C5)失败：" + errorText(lastError));
        VCS_SetDisableState(deviceHandle, nodeId, &lastError);
        enabled = false;
        return;
    }
    driveMaximumVelocityRpm = maximumVelocity;
    driveMaximumAccelerationRpmPerSecond = maximumAcceleration;
    logMessage(QString("电机已清故障并使能。EPOS上限：速度%1 rpm，加速度%2 rpm/s。没有重新定义当前位置。")
               .arg(driveMaximumVelocityRpm).arg(driveMaximumAccelerationRpmPerSecond));
}

bool MainWindow::checkSoftwareLimit(double targetMm, QString *errorMessage) const
{
    if (!softwareLimitCheck->isChecked()) return true;
    const double negative = negativeLimitBox->value();
    const double positive = positiveLimitBox->value();
    if (negative >= positive) {
        *errorMessage = "软件负限位必须小于软件正限位";
        return false;
    }
    if (targetMm < negative || targetMm > positive) {
        *errorMessage = QString("目标%1 mm超出软件限位[%2, %3] mm")
            .arg(targetMm, 0, 'f', 3).arg(negative, 0, 'f', 3)
            .arg(positive, 0, 'f', 3);
        return false;
    }
    return true;
}

bool MainWindow::commandAbsolutePositionMm(double targetMm, const QString &description)
{
    if (!connected || !enabled) {
        logMessage("请先连接并使能电机。");
        return false;
    }
    if (trajectoryRunning) {
        logMessage("手法轨迹正在运行，请先停止轨迹。");
        return false;
    }

    QString errorMessage;
    if (!checkSoftwareLimit(targetMm, &errorMessage)) {
        logMessage("定位拒绝：" + errorMessage);
        return false;
    }
    incrementsPerMm = incPerMmBox->value();
    const DWORD velocity = static_cast<DWORD>(qRound(manualVelocityBox->value()));
    const DWORD acceleration = static_cast<DWORD>(qRound(manualAccelerationBox->value()));
    if (velocity > driveMaximumVelocityRpm) {
        logMessage(QString("定位拒绝：速度%1超过EPOS上限%2 rpm。")
                   .arg(velocity).arg(driveMaximumVelocityRpm));
        return false;
    }
    if (acceleration > driveMaximumAccelerationRpmPerSecond) {
        logMessage(QString("定位拒绝：加速度%1超过EPOS 0x60C5上限%2 rpm/s。")
                   .arg(acceleration).arg(driveMaximumAccelerationRpmPerSecond));
        return false;
    }
    if (!VCS_ActivateProfilePositionMode(deviceHandle, nodeId, &lastError)) {
        logMessage("激活PPM失败：" + errorText(lastError));
        return false;
    }
    if (!VCS_SetPositionProfile(deviceHandle, nodeId, velocity,
                                acceleration, acceleration, &lastError)) {
        logMessage("设置定位速度/加速度失败：" + errorText(lastError));
        return false;
    }
    const long targetInc = static_cast<long>(qRound64(targetMm * incrementsPerMm));
    if (!VCS_MoveToPosition(deviceHandle, nodeId, targetInc,
                            TRUE, TRUE, &lastError)) {
        logMessage("定位指令下发失败：" + errorText(lastError));
        return false;
    }
    manualTargetMm = targetMm;
    manualMotionRunning = true;
    clearPlot();
    plotStartOffsetSeconds = plotClock.elapsed() / 1000.0;
    startMotionLog(description);
    logMessage(QString("%1：目标%2 mm（%3 inc），速度%4 rpm，加速度%5 rpm/s。")
               .arg(description).arg(targetMm, 0, 'f', 3).arg(targetInc)
               .arg(velocity).arg(acceleration));
    return true;
}

void MainWindow::moveAbsolutePosition()
{
    commandAbsolutePositionMm(manualPositionBox->value(), "绝对定位开始");
}

void MainWindow::moveRelativePosition()
{
    if (!connected || !enabled) {
        logMessage("请先连接并使能电机。");
        return;
    }
    incrementsPerMm = incPerMmBox->value();
    long actualPosition = 0;
    if (!VCS_GetPositionIs(deviceHandle, nodeId, &actualPosition, &lastError)) {
        logMessage("读取当前位置失败：" + errorText(lastError));
        return;
    }
    const double currentMm = actualPosition / incrementsPerMm;
    commandAbsolutePositionMm(currentMm + manualPositionBox->value(), "相对进给开始");
}

void MainWindow::returnToZero()
{
    commandAbsolutePositionMm(0.0, "回零开始");
}

void MainWindow::defineCurrentAsZero()
{
    if (!connected || !enabled) {
        logMessage("请先连接并使能电机。");
        return;
    }
    if (trajectoryRunning) {
        logMessage("手法轨迹正在运行，不能重定义零点。");
        return;
    }
    if (manualMotionRunning) {
        VCS_HaltPositionMovement(deviceHandle, nodeId, &lastError);
        manualMotionRunning = false;
    }
    if (!VCS_DefinePosition(deviceHandle, nodeId, 0, &lastError)) {
        logMessage("当前位置设零失败：" + errorText(lastError));
        return;
    }
    long actualPosition = 0;
    if (!VCS_GetPositionIs(deviceHandle, nodeId, &actualPosition, &lastError)) {
        logMessage("零点已设置，但回读位置失败：" + errorText(lastError));
        return;
    }
    startPositionInc = 0;
    manualTargetMm = 0.0;
    targetPositions.clear();
    targetVelocities.clear();
    clearPlot();
    startMotionLog("当前位置设为零");
    closeMotionLog("零点定义完成");
    logMessage(QString("当前位置已定义为零，回读位置=%1 inc。此操作不会触发机械运动。")
               .arg(actualPosition));
}

void MainWindow::haltAllMotion()
{
    if (!connected || !deviceHandle) return;
    if (trajectoryRunning) {
        stopTrajectory("已停止手法轨迹。", true);
    } else {
        VCS_StopHoming(deviceHandle, nodeId, &lastError);
        if (!VCS_HaltPositionMovement(deviceHandle, nodeId, &lastError))
            logMessage("停止定位运动失败：" + errorText(lastError));
        else
            logMessage("已发送停止定位运动指令。");
    }
    manualMotionRunning = false;
    closeMotionLog("用户立即停止");
}

void MainWindow::configureLimitSwitches()
{
    if (!connected || !deviceHandle) {
        logMessage("请先连接EPOS。");
        return;
    }
    const BOOL polarity = limitPolarityBox->currentIndex() == 1 ? TRUE : FALSE;
    if (!VCS_DigitalInputConfiguration(deviceHandle, nodeId, 1,
                                       DIC_NEGATIVE_LIMIT_SWITCH,
                                       TRUE, polarity, TRUE, &lastError)) {
        logMessage("配置负限位IN1失败：" + errorText(lastError));
        return;
    }
    if (!VCS_DigitalInputConfiguration(deviceHandle, nodeId, 2,
                                       DIC_POSITIVE_LIMIT_SWITCH,
                                       TRUE, polarity, TRUE, &lastError)) {
        logMessage("配置正限位IN2失败：" + errorText(lastError));
        return;
    }
    logMessage(QString("硬限位已配置：IN1=负限位，IN2=正限位，%1。")
               .arg(limitPolarityBox->currentText()));
    readLimitInputs();
}

void MainWindow::readLimitInputs()
{
    if (!connected || !deviceHandle) {
        logMessage("请先连接EPOS。");
        return;
    }
    WORD inputs = 0;
    if (!VCS_GetAllDigitalInputs(deviceHandle, nodeId, &inputs, &lastError)) {
        logMessage("读取数字输入失败：" + errorText(lastError));
        return;
    }
    const bool input1High = (inputs & 0x0001) != 0;
    const bool input2High = (inputs & 0x0002) != 0;
    const bool lowActive = limitPolarityBox->currentIndex() == 1;
    const bool negativeActive = lowActive ? !input1High : input1High;
    const bool positiveActive = lowActive ? !input2High : input2High;
    limitStateLabel->setText(QString("IN1负:%1  IN2正:%2  raw=0x%3")
        .arg(negativeActive ? "触发" : "正常")
        .arg(positiveActive ? "触发" : "正常")
        .arg(inputs, 4, 16, QChar('0')));
    logMessage(limitStateLabel->text());
}

void MainWindow::executeOrStop()
{
    if (trajectoryRunning) {
        stopTrajectory("用户停止轨迹。", true);
        return;
    }
    if (!connected || !enabled) {
        logMessage("请先连接并使能电机。");
        return;
    }
    if (manualMotionRunning) {
        logMessage("手动定位尚未完成，请等待或按立即停止。");
        return;
    }

    BOOL enableState = FALSE;
    if (!VCS_GetEnableState(deviceHandle, nodeId, &enableState, &lastError) || !enableState) {
        enabled = false;
        logMessage("电机当前未使能：" + errorText(lastError));
        return;
    }

    QString code;
    if (methodBox->currentText() == "平补平泻") code = "PBPX";
    else if (methodBox->currentText() == "提插补法") code = "TCBF";
    else code = "TCXF";

    QString errorMessage;
    if (!loadTemplate(code, &errorMessage)) {
        logMessage("加载模型失败：" + errorMessage);
        return;
    }
    if (!VCS_GetPositionIs(deviceHandle, nodeId, &startPositionInc, &lastError)) {
        logMessage("读取起始位置失败：" + errorText(lastError));
        return;
    }

    incrementsPerMm = incPerMmBox->value();
    encoderCountsPerMotorRevolution = encoderCountsBox->value();
    motionDirection = directionBox->currentIndex() == 0 ? 1 : -1;
    if (!buildTrajectory(&errorMessage)) {
        logMessage("轨迹预检失败：" + errorMessage);
        return;
    }

    executionMode = modeBox->currentIndex() == 0
                  ? ExecutionMode::Ipm : ExecutionMode::ProfilePosition;
    bool started = executionMode == ExecutionMode::Ipm
                 ? startIpm(&errorMessage) : startProfilePosition(&errorMessage);
    if (!started) {
        logMessage("启动失败：" + errorMessage);
        return;
    }

    clearPlot();
    executionClock.restart();
    plotStartOffsetSeconds = plotClock.elapsed() / 1000.0;
    trajectoryRunning = true;
    executeButton->setText("停止手法");
    serviceTimer->start();
    startMotionLog(methodBox->currentText());
    logMessage(QString("%1开始：%2 mm，%3 次/min，%4 s，%5 ms/点，共%6点。")
               .arg(methodBox->currentText()).arg(amplitudeBox->value())
               .arg(frequencyBox->value()).arg(durationBox->value())
               .arg(sampleTimeMs).arg(targetPositions.size()));
}

bool MainWindow::loadTemplate(const QString &code, QString *errorMessage)
{
    QFile file(QString(":/models/%1.csv").arg(code));
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        *errorMessage = "无法打开内置CSV";
        return false;
    }
    QTextStream stream(&file);
    const QStringList header = stream.readLine().trimmed().split(',');
    const int column = header.indexOf("mean_normalized_depth");
    if (column < 0) {
        *errorMessage = "缺少 mean_normalized_depth 列";
        return false;
    }
    QVector<double> values;
    while (!stream.atEnd()) {
        const QStringList fields = stream.readLine().trimmed().split(',');
        if (fields.size() <= column) continue;
        bool ok = false;
        double value = fields[column].toDouble(&ok);
        if (ok && qIsFinite(value)) values.append(qBound(0.0, value, 1.0));
    }
    if (values.size() < 3) {
        *errorMessage = "有效模型点不足";
        return false;
    }
    values.first() = 0.0;
    values.last() = 0.0;
    double maximum = 0.0;
    for (double value : values) maximum = qMax(maximum, value);
    if (maximum <= 0.0) {
        *errorMessage = "模型峰值为0";
        return false;
    }
    for (double &value : values) value /= maximum;
    normalizedTemplate = values;
    return true;
}

double MainWindow::interpolateTemplate(double phase) const
{
    phase -= std::floor(phase);
    const double index = phase * (normalizedTemplate.size() - 1);
    const int left = qBound(0, static_cast<int>(std::floor(index)),
                            normalizedTemplate.size() - 2);
    const double fraction = index - left;
    double value = normalizedTemplate[left] * (1.0 - fraction)
                 + normalizedTemplate[left + 1] * fraction;

    // 原版端点过渡：不对模板做Gaussian平滑或样条重构。
    constexpr double blendWidth = 0.10;
    if (phase < blendWidth) {
        const double u = phase / blendWidth;
        const double blend = 6.0 * std::pow(u, 5) - 15.0 * std::pow(u, 4)
                           + 10.0 * std::pow(u, 3);
        value *= blend;
    } else if (phase > 1.0 - blendWidth) {
        const double u = (1.0 - phase) / blendWidth;
        const double blend = 6.0 * std::pow(u, 5) - 15.0 * std::pow(u, 4)
                           + 10.0 * std::pow(u, 3);
        value *= blend;
    }
    return value;
}

bool MainWindow::buildTrajectory(QString *errorMessage)
{
    const double amplitude = amplitudeBox->value();
    const double frequencyPerMinute = frequencyBox->value();
    const double requestedDuration = durationBox->value();
    const int cycles = qMax(1, qRound(requestedDuration * frequencyPerMinute / 60.0));
    const double duration = cycles * 60.0 / frequencyPerMinute;
    const double periodMs = 60000.0 / frequencyPerMinute;
    sampleTimeMs = qBound(10, qRound(periodMs / 50.0), 20);
    const int intervals = qMax(2, qCeil(duration * 1000.0 / sampleTimeMs));

    targetPositions.resize(intervals + 1);
    targetVelocities.resize(intervals + 1);
    for (int i = 0; i <= intervals; ++i) {
        double phase = std::fmod(i * sampleTimeMs / 1000.0
                                 * frequencyPerMinute / 60.0, 1.0);
        if (i == intervals) phase = 0.0;
        const double depth = interpolateTemplate(phase);
        targetPositions[i] = startPositionInc
                           + qRound64(motionDirection * amplitude * incrementsPerMm * depth);
        const double absoluteTargetMm = targetPositions[i] / incrementsPerMm;
        if (!checkSoftwareLimit(absoluteTargetMm, errorMessage)) {
            *errorMessage = QString("手法轨迹第%1点越界：%2")
                .arg(i).arg(*errorMessage);
            return false;
        }
    }

    const double dt = sampleTimeMs / 1000.0;
    // EPOS PVT Velocity 的单位是电机轴 rpm，而不是减速器输出轴 rpm。
    const double incrementsPerRevolution = encoderCountsPerMotorRevolution;
    double maximumVelocity = 0.0;
    for (int i = 0; i <= intervals; ++i) {
        double incrementsPerSecond = 0.0;
        if (i > 0 && i < intervals)
            incrementsPerSecond = (targetPositions[i + 1] - targetPositions[i - 1]) / (2.0 * dt);
        const double rpm = incrementsPerSecond / incrementsPerRevolution * 60.0;
        targetVelocities[i] = qRound(rpm);
        maximumVelocity = qMax(maximumVelocity, qAbs(rpm));
    }

    // EPOS在相邻PVT点之间使用三次Hermite插值。最大加速度出现在区间端点，
    // 必须按驱动器的插值公式预检，不能只用相邻离散速度相减。
    double maximumAcceleration = 0.0;
    for (int i = 0; i < intervals; ++i) {
        const double deltaPosition = targetPositions[i + 1] - targetPositions[i];
        const double velocity0QcPerSecond = targetVelocities[i]
                                          * incrementsPerRevolution / 60.0;
        const double velocity1QcPerSecond = targetVelocities[i + 1]
                                          * incrementsPerRevolution / 60.0;
        const double acceleration0QcPerSecond2 = 6.0 * deltaPosition / (dt * dt)
                                                - 4.0 * velocity0QcPerSecond / dt
                                                - 2.0 * velocity1QcPerSecond / dt;
        const double acceleration1QcPerSecond2 = -6.0 * deltaPosition / (dt * dt)
                                                + 2.0 * velocity0QcPerSecond / dt
                                                + 4.0 * velocity1QcPerSecond / dt;
        maximumAcceleration = qMax(maximumAcceleration,
            qAbs(acceleration0QcPerSecond2 / incrementsPerRevolution * 60.0));
        maximumAcceleration = qMax(maximumAcceleration,
            qAbs(acceleration1QcPerSecond2 / incrementsPerRevolution * 60.0));
    }

    const double permittedVelocity = qMin(kMaximumVelocityRpm,
                                           static_cast<double>(driveMaximumVelocityRpm));
    // 不再用固定40000 rpm/s二次截断；以EPOS对象0x60C5当前配置值为准。
    const double permittedAcceleration =
        static_cast<double>(driveMaximumAccelerationRpmPerSecond);
    if (maximumVelocity > permittedVelocity || maximumAcceleration > permittedAcceleration) {
        *errorMessage = QString("超出控制上限：速度 %1/%2 rpm，加速度 %3/%4 rpm/s（EPOS 0x60C5）。请降低幅度或频率。")
            .arg(maximumVelocity, 0, 'f', 1).arg(permittedVelocity, 0, 'f', 0)
            .arg(maximumAcceleration, 0, 'f', 1)
            .arg(permittedAcceleration, 0, 'f', 0);
        return false;
    }
    logMessage(QString("预检通过：%1个完整周期，实际时长%2 s，最大速度%3 rpm，最大加速度%4 rpm/s。")
               .arg(cycles).arg(duration, 0, 'f', 3)
               .arg(maximumVelocity, 0, 'f', 1).arg(maximumAcceleration, 0, 'f', 1));
    return true;
}

bool MainWindow::startIpm(QString *errorMessage)
{
    lastError = 0;
    if (!VCS_ActivateInterpolatedPositionMode(deviceHandle, nodeId, &lastError)) {
        *errorMessage = "激活IPM失败（标准EPOS4通常不支持传统IPM）：" + errorText(lastError);
        return false;
    }
    if (!VCS_ClearIpmBuffer(deviceHandle, nodeId, &lastError)) {
        *errorMessage = "清空IPM缓冲区失败：" + errorText(lastError);
        return false;
    }
    nextBufferPoint = 0;
    if (!fillIpmBuffer(errorMessage)) return false;
    if (!VCS_StartIpmTrajectory(deviceHandle, nodeId, &lastError)) {
        *errorMessage = "启动IPM失败：" + errorText(lastError);
        return false;
    }
    __int8 operationMode = 0;
    if (VCS_GetOperationMode(deviceHandle, nodeId, &operationMode, &lastError))
        logMessage(QString("IPM激活后控制器报告 operation mode=%1。").arg(static_cast<int>(operationMode)));
    return true;
}

bool MainWindow::fillIpmBuffer(QString *errorMessage)
{
    DWORD freeSize = 0;
    if (!VCS_GetFreeIpmBufferSize(deviceHandle, nodeId, &freeSize, &lastError)) {
        *errorMessage = "读取IPM缓冲区失败：" + errorText(lastError);
        return false;
    }
    while (freeSize > 0 && nextBufferPoint < targetPositions.size()) {
        const bool last = nextBufferPoint == targetPositions.size() - 1;
        const BYTE deltaTime = last ? 0 : static_cast<BYTE>(sampleTimeMs);
        if (!VCS_AddPvtValueToIpmBuffer(deviceHandle, nodeId,
                                        targetPositions[nextBufferPoint],
                                        targetVelocities[nextBufferPoint],
                                        deltaTime, &lastError)) {
            *errorMessage = QString("写入PVT点%1失败：%2")
                .arg(nextBufferPoint).arg(errorText(lastError));
            return false;
        }
        ++nextBufferPoint;
        --freeSize;
    }
    return true;
}

bool MainWindow::startProfilePosition(QString *errorMessage)
{
    if (!VCS_ActivateProfilePositionMode(deviceHandle, nodeId, &lastError)) {
        *errorMessage = "激活PPM失败：" + errorText(lastError);
        return false;
    }
    const DWORD profileVelocity = qMin(static_cast<DWORD>(kMaximumVelocityRpm),
                                       driveMaximumVelocityRpm);
    if (!VCS_SetPositionProfile(deviceHandle, nodeId, profileVelocity,
                                driveMaximumAccelerationRpmPerSecond,
                                driveMaximumAccelerationRpmPerSecond,
                                &lastError)) {
        *errorMessage = "设置PPM参数失败：" + errorText(lastError);
        return false;
    }
    lastPpmPoint = -1;
    logMessage("PPM兼容模式使用Windows/Qt定时下发目标点，仅用于独立排障，不代表严格时序跟随。");
    return true;
}

void MainWindow::serviceTrajectory()
{
    if (!trajectoryRunning) return;
    QString errorMessage;

    if (executionMode == ExecutionMode::Ipm) {
        if (nextBufferPoint < targetPositions.size() && !fillIpmBuffer(&errorMessage)) {
            stopTrajectory(errorMessage, true);
            return;
        }
        BOOL running = FALSE, underflowWarning = FALSE, overflowWarning = FALSE;
        BOOL velocityWarning = FALSE, accelerationWarning = FALSE;
        BOOL underflowError = FALSE, overflowError = FALSE;
        BOOL velocityError = FALSE, accelerationError = FALSE;
        if (!VCS_GetIpmStatus(deviceHandle, nodeId, &running,
                              &underflowWarning, &overflowWarning,
                              &velocityWarning, &accelerationWarning,
                              &underflowError, &overflowError,
                              &velocityError, &accelerationError, &lastError)) {
            stopTrajectory("读取IPM状态失败：" + errorText(lastError), true);
            return;
        }
        if (underflowError || overflowError || velocityError || accelerationError) {
            stopTrajectory(QString("IPM错误：欠载%1，溢出%2，速度%3，加速度%4。")
                           .arg(underflowError).arg(overflowError)
                           .arg(velocityError).arg(accelerationError), true);
            return;
        }
        if (nextBufferPoint >= targetPositions.size() && !running)
            finishTrajectory("IPM轨迹执行完成。");
    } else {
        const int desiredPoint = qMin(static_cast<int>(executionClock.elapsed() / sampleTimeMs),
                                      targetPositions.size() - 1);
        if (desiredPoint > lastPpmPoint) {
            lastPpmPoint = desiredPoint;
            if (!VCS_MoveToPosition(deviceHandle, nodeId, targetPositions[desiredPoint],
                                    TRUE, TRUE, &lastError)) {
                stopTrajectory("PPM目标点下发失败：" + errorText(lastError), true);
                return;
            }
        }
        if (desiredPoint >= targetPositions.size() - 1)
            finishTrajectory("PPM兼容轨迹下发完成。");
    }
}

void MainWindow::stopTrajectory(const QString &message, bool haltMotor)
{
    serviceTimer->stop();
    if (deviceHandle && deviceHandle != INVALID_HANDLE_VALUE) {
        if (executionMode == ExecutionMode::Ipm) {
            VCS_StopIpmTrajectory(deviceHandle, nodeId, &lastError);
            VCS_ClearIpmBuffer(deviceHandle, nodeId, &lastError);
        } else if (haltMotor) {
            VCS_HaltPositionMovement(deviceHandle, nodeId, &lastError);
        }
    }
    finishTrajectory(message);
}

void MainWindow::finishTrajectory(const QString &message)
{
    serviceTimer->stop();
    trajectoryRunning = false;
    executeButton->setText("执行手法");
    logMessage(message);
    closeMotionLog(message);
}

double MainWindow::targetAtElapsedSeconds(double seconds) const
{
    if (targetPositions.isEmpty()) return 0.0;
    const int index = qBound(0, static_cast<int>(seconds * 1000.0 / sampleTimeMs),
                             targetPositions.size() - 1);
    return (targetPositions[index] - startPositionInc) / incrementsPerMm;
}

void MainWindow::updatePositionPlot()
{
    if (!connected || !deviceHandle) return;
    long actualPosition = 0;
    if (!VCS_GetPositionIs(deviceHandle, nodeId, &actualPosition, &lastError)) {
        logMessage("读取位置失败：" + errorText(lastError));
        return;
    }

    const double absoluteTime = plotClock.elapsed() / 1000.0;
    const double runTime = trajectoryRunning ? executionClock.elapsed() / 1000.0
                                             : qMax(0.0, absoluteTime - plotStartOffsetSeconds);
    const double actualMm = trajectoryRunning
                          ? (actualPosition - startPositionInc) / incrementsPerMm
                          : actualPosition / incrementsPerMm;
    const double targetMm = trajectoryRunning
                          ? targetAtElapsedSeconds(runTime) : manualTargetMm;
    long targetInc = qRound64(targetMm * incrementsPerMm);
    if (trajectoryRunning && !targetPositions.isEmpty()) {
        const int targetIndex = qBound(0,
            static_cast<int>(runTime * 1000.0 / sampleTimeMs),
            targetPositions.size() - 1);
        targetInc = targetPositions[targetIndex];
    }
    long actualVelocityRpm = 0;
    short actualCurrentMa = 0;
    BOOL reached = FALSE;
    BOOL fault = FALSE;
    WORD digitalInputs = 0;
    VCS_GetVelocityIsAveraged(deviceHandle, nodeId, &actualVelocityRpm, &lastError);
    VCS_GetCurrentIsAveraged(deviceHandle, nodeId, &actualCurrentMa, &lastError);
    VCS_GetMovementState(deviceHandle, nodeId, &reached, &lastError);
    VCS_GetFaultState(deviceHandle, nodeId, &fault, &lastError);
    VCS_GetAllDigitalInputs(deviceHandle, nodeId, &digitalInputs, &lastError);
    appendMotionLogSample(targetMm, targetInc, actualMm, actualPosition,
                          actualVelocityRpm, actualCurrentMa,
                          reached, fault, digitalInputs);
    targetGraph->addData(runTime, targetMm);
    actualGraph->addData(runTime, actualMm);
    targetGraph->data()->removeBefore(runTime - 30.0);
    actualGraph->data()->removeBefore(runTime - 30.0);
    const double left = qMax(0.0, runTime - 10.0);
    positionPlot->xAxis->setRange(left, left + 10.0);
    positionPlot->yAxis->setRange(0, 10);

    if (manualMotionRunning) {
        if (reached) {
            manualMotionRunning = false;
            logMessage(QString("手动定位完成：实际位置%1 mm。")
                       .arg(actualMm, 0, 'f', 3));
            closeMotionLog("手动定位完成");
        } else {
            if (fault) {
                manualMotionRunning = false;
                logMessage("手动定位期间EPOS进入故障，可能触发限位或跟随误差。请先检查机构再清故障。");
                closeMotionLog("EPOS故障");
            }
        }
    }
    positionPlot->replot(QCustomPlot::rpQueuedReplot);
}

void MainWindow::clearPlot()
{
    if (targetGraph) targetGraph->data()->clear();
    if (actualGraph) actualGraph->data()->clear();
    positionPlot->xAxis->setRange(0, 10);
    positionPlot->yAxis->setRange(0, 10);
    positionPlot->replot();
}
