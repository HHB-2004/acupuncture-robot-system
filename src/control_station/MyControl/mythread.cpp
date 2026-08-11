#include "mythread.h"
#include <QFileDialog>
#include <QTextStream>
#include "acupuncturerobot.h"
#include "MissionPlan.h"

myThread::myThread(QObject *parent) : QThread(parent)
{
    stopped = false;
}

void myThread::run()
{
    mstimer_thread.start();
    QString path = QDir::currentPath();
    path.append("/URdisplacement.txt");//open default contents
    QFile file(path);//创建/打开文件,注意修改文件位置
    file.open(QIODevice::WriteOnly | QIODevice::Text);//配置打开方式
    QTextStream io_out(&file);//创建文本流,记录数据
    io_out.setRealNumberNotation(QTextStream::FixedNotation);//非科学计数
    io_out.setRealNumberPrecision(5); //5位小数
    qint64 time;
    while (!stopped) {
        time = mstimer_thread.elapsed(); //返回启动后毫秒数
//        time = mstimer_thread.nsecsElapsed(); //返回启动后纳秒数
        io_out << time << " " << Fx << " " << Fy  << " " << Fz
               << " " << Px << " " << Py << " " << Pz
               << " " << Vx << " " << Vy << " " << Vz
               << " " << Vx_calc << " " << Vy_calc << " " << Vz_calc
                  <<" " <<D;//存入数据
//        io_out << time <<" " << Fx <<" "<< Vx << " " << Vy << " " << Vz;
//              <<" " << Rx << " " << Ry << " " << Rz;//存入数据
        io_out << endl;//输入换行符
        msleep(8);
    }
    file.close();//关闭文件
    stopped = false;
}

void myThread::stop()
{
    stopped = true;
}

void myThread::setHandle(HANDLE hhandle)
{
    handle=hhandle;
}
