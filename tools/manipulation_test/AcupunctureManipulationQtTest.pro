QT += core gui widgets printsupport
CONFIG += c++11
msvc: QMAKE_CXXFLAGS += /utf-8
TEMPLATE = app
TARGET = AcupunctureManipulationQtTest

EPOS_SDK_DIR = $$(EPOS_SDK_DIR)
QCUSTOMPLOT_ROOT = $$(QCUSTOMPLOT_ROOT)

isEmpty(EPOS_SDK_DIR) {
    error("EPOS_SDK_DIR is not set")
}
isEmpty(QCUSTOMPLOT_ROOT) {
    error("QCUSTOMPLOT_ROOT is not set")
}

SOURCES += \
    main.cpp \
    mainwindow.cpp \
    $$QCUSTOMPLOT_ROOT/qcustomplot.cpp

HEADERS += \
    mainwindow.h \
    $$EPOS_SDK_DIR/Definitions.h \
    $$QCUSTOMPLOT_ROOT/qcustomplot.h

RESOURCES += acupuncture_models.qrc

INCLUDEPATH += $$EPOS_SDK_DIR $$QCUSTOMPLOT_ROOT

win32 {
    contains(QT_ARCH, x86_64) {
        LIBS += -L$$EPOS_SDK_DIR -lEposCmd64
    } else {
        LIBS += -L$$EPOS_SDK_DIR -lEposCmd
    }
}
