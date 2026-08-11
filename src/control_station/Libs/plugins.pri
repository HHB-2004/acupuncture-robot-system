# Third-party sources and SDK binaries are intentionally not vendored.

include($$PWD/ati/ati.pri)

QCUSTOMPLOT_ROOT = $$(QCUSTOMPLOT_ROOT)
isEmpty(QCUSTOMPLOT_ROOT) {
    warning("QCUSTOMPLOT_ROOT is not set; the control-station GUI will not build")
} else {
    INCLUDEPATH += $$QCUSTOMPLOT_ROOT
    HEADERS += $$QCUSTOMPLOT_ROOT/qcustomplot.h
    SOURCES += $$QCUSTOMPLOT_ROOT/qcustomplot.cpp
}
