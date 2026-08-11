#ifndef ACUPOINT_RECOGNIZATION_H
#define ACUPOINT_RECOGNIZATION_H

#include <QObject>
#include <QProcess>
#include <QByteArray>
#include <QThread>
#include <QImage>

// 图像处理子线程（避免阻塞主线程）
class FrameProcessor : public QObject {
    Q_OBJECT
public slots:
    void processFrame(const QByteArray& frameData) {
        QByteArray imageData = QByteArray::fromBase64(frameData);
        QImage image;
        if (image.loadFromData(imageData, "JPG")) {
            emit frameReady(image);
        }
    }
signals:
    void frameReady(const QImage& image);
};

// 纯功能类：无UI依赖，通过信号槽与外部交互
class AcupointRecognizer : public QObject {
    Q_OBJECT


public:
    explicit AcupointRecognizer(QObject *parent = nullptr);
    ~AcupointRecognizer();

    // 核心接口
    void startRecognition();       // 启动识别
    void pauseRecognition();       // 暂停识别
    void stopRecognition();        // 停止识别
    bool isRunning() const;        // 检查是否在运行
    bool isPaused() const;         // 检查是否暂停

signals:
    void imageReady(const QImage& image);  // 输出处理后的图像
    void statusChanged(const QString& info); // 输出状态信息
    void errorOccurred(const QString& error); // 输出错误信息
    void acupointDetected(const QString& name, double x, double y, double z);//穴位坐标信号

private slots:
    void readPythonOutput();
    void handleProcessError(QProcess::ProcessError error);
    void handleProcessFinished(int exitCode, QProcess::ExitStatus exitStatus);
    void readPythonError();

private:
    QProcess *pythonProcess;
    QByteArray outputBuffer;
    QThread *processorThread;
    FrameProcessor *frameProcessor;
    bool paused;                   // 暂停状态标记
};

#endif // ACUPOINT_RECOGNIZATION_H
