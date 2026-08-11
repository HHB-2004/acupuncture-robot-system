#pragma once

#include <QWidget>
#include <QImage>
#include <QTimer>
#include <librealsense2/rs.hpp>

class RealSenseViewer : public QWidget
{
    Q_OBJECT

public:
    RealSenseViewer(QWidget *parent = nullptr);
    ~RealSenseViewer();

signals:
    // 每次在图像上点击时，发出 mm 坐标（保留一位小数）
    void pointSelected(double x_mm, double y_mm, double z_mm);

protected:
    void paintEvent(QPaintEvent *) override;
    void mousePressEvent(QMouseEvent *event) override;

private:
    void updateFrame();

    QImage m_colorImage;
    QTimer m_timer;

    rs2::pipeline m_pipe;
    rs2::pipeline_profile m_profile;
    rs2::colorizer m_colorizer; // 可选

    rs2::frame m_depthFrame;
    rs2_intrinsics m_intrinsics;

    // 新增：记录点击位置和标志位
    QPoint m_clickPos;  // 点击的位置（窗口坐标）
    bool m_hasClick = false;  // 是否有点击事件
};
