HEADERS += \
    $$PWD/atisensor.h

SOURCES += \
    $$PWD/atisensor.cpp

NIDAQMX_SDK_DIR = $$(NIDAQMX_SDK_DIR)

win32:isEmpty(NIDAQMX_SDK_DIR) {
    warning("NIDAQMX_SDK_DIR is not set")
}

win32:!isEmpty(NIDAQMX_SDK_DIR):contains(QMAKE_HOST.arch, x86_64) {
    LIBS += -L$$NIDAQMX_SDK_DIR -laticonvert64 -lNIDAQmx64
}

win32:!isEmpty(NIDAQMX_SDK_DIR):!contains(QMAKE_HOST.arch, x86_64) {
    LIBS += -L$$NIDAQMX_SDK_DIR -laticonvert -lNIDAQmx
}
