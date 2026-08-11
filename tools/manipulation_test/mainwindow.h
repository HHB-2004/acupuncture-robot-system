#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QVector>
#include <QElapsedTimer>
#include <Definitions.h>

class QComboBox;
class QDoubleSpinBox;
class QSpinBox;
class QCheckBox;
class QPushButton;
class QTextEdit;
class QLabel;
class QTimer;
class QCustomPlot;
class QCPGraph;
class QFile;
class QTextStream;

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow() override;

private slots:
    void connectDevice();
    void disconnectDevice();
    void enableDevice();
    void executeOrStop();
    void serviceTrajectory();
    void updatePositionPlot();
    void clearPlot();
    void moveAbsolutePosition();
    void moveRelativePosition();
    void returnToZero();
    void defineCurrentAsZero();
    void haltAllMotion();
    void configureLimitSwitches();
    void readLimitInputs();

private:
    enum class ExecutionMode { Ipm, ProfilePosition };

    void buildUi();
    void logMessage(const QString &message);
    QString errorText(DWORD errorCode) const;
    bool loadTemplate(const QString &code, QString *errorMessage);
    bool buildTrajectory(QString *errorMessage);
    bool startIpm(QString *errorMessage);
    bool startProfilePosition(QString *errorMessage);
    bool fillIpmBuffer(QString *errorMessage);
    void stopTrajectory(const QString &message, bool haltMotor);
    void finishTrajectory(const QString &message);
    double interpolateTemplate(double phase) const;
    double targetAtElapsedSeconds(double seconds) const;
    bool commandAbsolutePositionMm(double targetMm, const QString &description);
    bool checkSoftwareLimit(double targetMm, QString *errorMessage) const;
    void startMotionLog(const QString &motionType);
    void appendMotionLogSample(double targetMm, long targetInc,
                               double actualMm, long actualInc,
                               long actualVelocityRpm, short actualCurrentMa,
                               BOOL targetReached, BOOL fault, WORD digitalInputs);
    void closeMotionLog(const QString &reason);

    QComboBox *methodBox = nullptr;
    QComboBox *modeBox = nullptr;
    QComboBox *directionBox = nullptr;
    QDoubleSpinBox *amplitudeBox = nullptr;
    QDoubleSpinBox *frequencyBox = nullptr;
    QDoubleSpinBox *durationBox = nullptr;
    QDoubleSpinBox *incPerMmBox = nullptr;
    QDoubleSpinBox *encoderCountsBox = nullptr;
    QSpinBox *nodeIdBox = nullptr;
    QDoubleSpinBox *manualPositionBox = nullptr;
    QDoubleSpinBox *manualVelocityBox = nullptr;
    QDoubleSpinBox *manualAccelerationBox = nullptr;
    QDoubleSpinBox *negativeLimitBox = nullptr;
    QDoubleSpinBox *positiveLimitBox = nullptr;
    QCheckBox *softwareLimitCheck = nullptr;
    QComboBox *limitPolarityBox = nullptr;
    QPushButton *connectButton = nullptr;
    QPushButton *disconnectButton = nullptr;
    QPushButton *enableButton = nullptr;
    QPushButton *executeButton = nullptr;
    QPushButton *clearPlotButton = nullptr;
    QPushButton *moveAbsoluteButton = nullptr;
    QPushButton *moveRelativeButton = nullptr;
    QPushButton *returnZeroButton = nullptr;
    QPushButton *defineZeroButton = nullptr;
    QPushButton *haltButton = nullptr;
    QPushButton *configureLimitsButton = nullptr;
    QPushButton *readInputsButton = nullptr;
    QLabel *connectionLabel = nullptr;
    QLabel *limitStateLabel = nullptr;
    QTextEdit *logEdit = nullptr;
    QCustomPlot *positionPlot = nullptr;
    QCPGraph *targetGraph = nullptr;
    QCPGraph *actualGraph = nullptr;
    QTimer *serviceTimer = nullptr;
    QTimer *plotTimer = nullptr;

    HANDLE deviceHandle = nullptr;
    WORD nodeId = 1;
    DWORD lastError = 0;
    bool connected = false;
    bool enabled = false;
    bool trajectoryRunning = false;
    bool manualMotionRunning = false;
    ExecutionMode executionMode = ExecutionMode::Ipm;

    QVector<double> normalizedTemplate;
    QVector<long> targetPositions;
    QVector<long> targetVelocities;
    int nextBufferPoint = 0;
    int lastPpmPoint = -1;
    int sampleTimeMs = 10;
    long startPositionInc = 0;
    double incrementsPerMm = 3575.5;
    double encoderCountsPerMotorRevolution = 2048.0;
    int motionDirection = 1;
    DWORD driveMaximumVelocityRpm = 6000;
    DWORD driveMaximumAccelerationRpmPerSecond = 0;
    QElapsedTimer executionClock;
    QElapsedTimer plotClock;
    double plotStartOffsetSeconds = 0.0;
    double manualTargetMm = 0.0;
    QFile *motionLogFile = nullptr;
    QTextStream *motionLogStream = nullptr;
    QString motionLogType;
    QElapsedTimer motionLogClock;
};

#endif
