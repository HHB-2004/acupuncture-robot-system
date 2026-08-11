QT       += core gui printsupport network

greaterThan(QT_MAJOR_VERSION, 4): QT += widgets

win32-g++ {  # 仅当编译器为MinGW时启用
    QMAKE_CXXFLAGS += -Wno-unused-variable
}

CONFIG += c++11

# The following define makes your compiler emit warnings if you use
# any Qt feature that has been marked deprecated (the exact warnings
# depend on your compiler). Please consult the documentation of the
# deprecated API in order to know how to port your code away from it.
DEFINES += QT_DEPRECATED_WARNINGS

# You can also make your code fail to compile if it uses deprecated APIs.
# In order to do so, uncomment the following line.
# You can also select to disable deprecated APIs only up to a certain version of Qt.
#DEFINES += QT_DISABLE_DEPRECATED_BEFORE=0x060000    # disables all the APIs deprecated before Qt 6.0.0

TARGET = AcupucntureRobot
TEMPLATE = app

## 模块化文件
#  QCustomPlot
INCLUDEPATH += $$PWD/plugins
include($$PWD/Libs/plugins.pri)

#  RTC
INCLUDEPATH += $$PWD/RTC
include($$PWD/RTC/LinkRTC.pri)

#  ROT
INCLUDEPATH += $$PWD/ROT
include($$PWD/ROT/LinkROT.pri)

#  MyContrlol
INCLUDEPATH += $$PWD/MyControl
include($$PWD/MyControl/MyControl.pri)

#  Acupoint
INCLUDEPATH += $$PWD/Acupoint
include($$PWD/Acupoint/AcupointRecognization.pri)

#  MSAcupoint
INCLUDEPATH += $$PWD/MSAcupoint
include($$PWD/MSAcupoint/MSA.pri)

## 常规文件

SOURCES += \
    main.cpp \
    acupuncturerobot.cpp \

HEADERS += \
    acupuncturerobot.h \

FORMS += \
    acupuncturerobot.ui

## 库链接
win32: LIBS += -lpsapi

# Default rules for deployment.
qnx: target.path = /tmp/$${TARGET}/bin
else: unix:!android: target.path = /opt/$${TARGET}/bin
!isEmpty(target.path): INSTALLS += target
