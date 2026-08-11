#include "acupoint_recognization.h"
#include <QCoreApplication>
#include <QDebug>
#include <QDir>
#include <QMessageBox>


AcupointRecognizer::AcupointRecognizer(QObject *parent)
    : QObject(parent)
    , pythonProcess(nullptr)
    , processorThread(nullptr)
    , frameProcessor(nullptr)
    , paused(false)
{
    // 初始化图像处理线程
    processorThread = new QThread(this);
    frameProcessor = new FrameProcessor();
    frameProcessor->moveToThread(processorThread);
    processorThread->start();

    // 连接图像处理信号
    connect(frameProcessor, &FrameProcessor::frameReady,
            this, &AcupointRecognizer::imageReady, Qt::QueuedConnection);

    // 初始化Python进程
    pythonProcess = new QProcess(this);
    connect(pythonProcess, &QProcess::readyReadStandardOutput,
            this, &AcupointRecognizer::readPythonOutput);
    connect(pythonProcess, &QProcess::errorOccurred,
            this, &AcupointRecognizer::handleProcessError);
    connect(pythonProcess, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
            this, &AcupointRecognizer::handleProcessFinished);
    connect(pythonProcess, &QProcess::readyReadStandardError,
            this, &AcupointRecognizer::readPythonError);
}

AcupointRecognizer::~AcupointRecognizer()
{
    // 清理资源
    stopRecognition();

    if (processorThread && processorThread->isRunning()) {
        processorThread->quit();
        processorThread->wait();
    }
    delete frameProcessor;
    delete processorThread;
    delete pythonProcess;
}

void AcupointRecognizer::startRecognition()
{
    if (pythonProcess->state() == QProcess::Running) {
        if (paused) {
            // 从暂停恢复
            pythonProcess->write("c"); // 继续指令（需Python脚本支持）
            paused = false;
            emit statusChanged("已恢复识别");
        }
        return;
    }

    // 启动Python识别脚本
    const QString defaultScript = QDir(QCoreApplication::applicationDirPath())
                                      .filePath("Acupoint/main.py");
    const QString pythonScript = qEnvironmentVariable("ACUPOINT_SCRIPT", defaultScript);
    const QString pythonExePath = qEnvironmentVariable("ACUPOINT_PYTHON", "python");
    pythonProcess->start(pythonExePath, QStringList() << pythonScript);

    if (!pythonProcess->waitForStarted()) {
        emit errorOccurred(QString("无法启动Python脚本:\n路径: %1\n错误: %2")
                          .arg(pythonExePath).arg(pythonProcess->errorString()));
        return;
    }

    paused = false;
    emit statusChanged("识别已启动");
}

void AcupointRecognizer::pauseRecognition()
{
    if (pythonProcess->state() != QProcess::Running ) {
        return;
    }

    pythonProcess->write("r"); // 暂停指令（需Python脚本支持）
    emit statusChanged("已暂停识别");
}

void AcupointRecognizer::stopRecognition()
{
    if (pythonProcess->state() != QProcess::Running) {
        emit statusChanged("识别已停止");
        return;
    }

    // 停止进程
    pythonProcess->write("q"); // 退出指令（需Python脚本支持）
    pythonProcess->waitForBytesWritten();
    if (!pythonProcess->waitForFinished(3000)) {
        pythonProcess->kill();
        emit statusChanged("已强制停止识别");
    } else {
        emit statusChanged("识别已正常停止");
    }
    paused = false;
}

bool AcupointRecognizer::isRunning() const
{
    return pythonProcess->state() == QProcess::Running;
}

bool AcupointRecognizer::isPaused() const
{
    return paused;
}

void AcupointRecognizer::readPythonOutput()
{
    QByteArray data = pythonProcess->readAllStandardOutput();
    outputBuffer.append(data);

    qDebug() << "原始输出数据:" << data;

    // 先解析穴位坐标
    int acuStart = outputBuffer.indexOf("ACUPOINT:");
    while (acuStart != -1) {
        int nextAcuStart = outputBuffer.indexOf("ACUPOINT:", acuStart + 10);
        int frameStart = outputBuffer.indexOf("FRAME:", acuStart + 10);

        // 找到下一个分隔符
        int endIndex = -1;
        if (nextAcuStart != -1 && (frameStart == -1 || nextAcuStart < frameStart)) {
            endIndex = nextAcuStart;
        } else if (frameStart != -1) {
            endIndex = frameStart;
        } else {
            break; // 没有更多分隔符
        }

        // 提取并解析穴位数据
        QByteArray acuData = outputBuffer.mid(acuStart + 9, endIndex - (acuStart + 9)); // 注意：ACUPOINT: 是9个字符
        QString acuString = QString::fromLocal8Bit(acuData).trimmed();
        QStringList parts = acuString.split(',');

        qDebug() << "解析穴位数据 - 原始:" << acuString;
        qDebug() << "分割后的部分:" << parts;

        if (parts.size() == 4) {
            QString name = parts[0].trimmed();
            double x = parts[1].toDouble();
            double y = parts[2].toDouble();
            double z = parts[3].toDouble();

            qDebug() << "发射穴位信号:" << name << x << y << z;
            emit acupointDetected(name, x, y, z);
        } else {
            qDebug() << "穴位数据格式错误，期望4部分，实际:" << parts.size();
            qDebug() << "数据内容:" << acuData;
        }

        outputBuffer = outputBuffer.mid(endIndex);
        acuStart = outputBuffer.indexOf("ACUPOINT:");
    }

    // 再解析图像数据
    int frameStart = outputBuffer.indexOf("FRAME:");
    while (frameStart != -1) {
        int nextFrameStart = outputBuffer.indexOf("FRAME:", frameStart + 6);
        int nextAcuStart = outputBuffer.indexOf("ACUPOINT:", frameStart + 6);

        // 找到下一个分隔符
        int endIndex = -1;
        if (nextFrameStart != -1 && (nextAcuStart == -1 || nextFrameStart < nextAcuStart)) {
            endIndex = nextFrameStart;
        } else if (nextAcuStart != -1) {
            endIndex = nextAcuStart;
        } else {
            break; // 没有更多分隔符
        }

        QByteArray frameData = outputBuffer.mid(frameStart + 6, endIndex - (frameStart + 6));
        outputBuffer = outputBuffer.mid(endIndex);

        // 提交到子线程处理
        QMetaObject::invokeMethod(frameProcessor, "processFrame",
            Qt::QueuedConnection, Q_ARG(QByteArray, frameData));

        frameStart = outputBuffer.indexOf("FRAME:");
    }
}

void AcupointRecognizer::handleProcessError(QProcess::ProcessError error)
{
    QString errorMsg;
    switch (error) {
    case QProcess::FailedToStart:
        errorMsg = "Python脚本启动失败，请检查路径";
        break;
    case QProcess::Crashed:
        errorMsg = "Python脚本已崩溃";
        break;
    default:
        errorMsg = "错误: " + pythonProcess->errorString();
    }
    emit errorOccurred(errorMsg);
}

void AcupointRecognizer::handleProcessFinished(int exitCode, QProcess::ExitStatus exitStatus)
{
    qDebug() << "Python进程结束，退出代码:" << exitCode;
    QByteArray errorOutput = pythonProcess->readAllStandardError();
    if (!errorOutput.isEmpty()) {
        qDebug() << "Python错误输出:\n" << errorOutput;
    }
    emit statusChanged("识别进程已结束");
}

void AcupointRecognizer::readPythonError()
{
    QByteArray err = pythonProcess->readAllStandardError();
    if (!err.isEmpty()) {
        emit errorOccurred(QString::fromLocal8Bit(err));
        // 或者：emit statusChanged(QString::fromLocal8Bit(err));
    }
}
