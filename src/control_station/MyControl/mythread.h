#ifndef MYTHREAD_H
#define MYTHREAD_H

#include <RoboticLink.h>
#include <QObject>
#include <QThread>
#include <QElapsedTimer>

class myThread :public QThread
{

    Q_OBJECT //使用信号与槽函数
public:
    explicit myThread(QObject *parent = nullptr);
    //实现run接口
    void run();
    void stop();
    void setHandle(HANDLE hhandle);

private:
    HANDLE handle;
    QElapsedTimer mstimer_thread;
    volatile bool stopped;
};

#endif // MYTHREAD_H
