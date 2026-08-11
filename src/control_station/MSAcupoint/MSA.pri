HEADERS += \
    $$PWD/realsenseviewer.h

SOURCES += \
    $$PWD/realsenseviewer.cpp

REALSENSE2_ROOT = $$(REALSENSE2_ROOT)
EIGEN3_ROOT = $$(EIGEN3_ROOT)

isEmpty(REALSENSE2_ROOT) {
    warning("REALSENSE2_ROOT is not set")
} else {
    INCLUDEPATH += $$REALSENSE2_ROOT/include
    LIBS += "$$REALSENSE2_ROOT/lib/x64/realsense2.lib"
}

isEmpty(EIGEN3_ROOT) {
    warning("EIGEN3_ROOT is not set")
} else {
    INCLUDEPATH += $$EIGEN3_ROOT
}
