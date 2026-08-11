#include "acupuncturerobot.h"

#include <QApplication>

int main(int argc, char *argv[])
{
    QApplication a(argc, argv);
    AcupunctureRobot w;
    w.show();
    return a.exec();
}
