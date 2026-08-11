#include "realsenseviewer.h"
#include <QPainter>
#include <QMouseEvent>
#include <QDebug>
#include <Eigen/Dense>


RealSenseViewer::RealSenseViewer(QWidget *parent)
    : QWidget(parent)
{
    // 启动 RealSense 管线
    rs2::config cfg;
    cfg.enable_stream(RS2_STREAM_COLOR, 1280, 720, RS2_FORMAT_BGR8, 30);
    cfg.enable_stream(RS2_STREAM_DEPTH, 1280, 720, RS2_FORMAT_Z16, 30);

    m_profile = m_pipe.start(cfg);

    // 获取深度相机内参（用于反投影）
    auto stream = m_profile.get_stream(RS2_STREAM_DEPTH).as<rs2::video_stream_profile>();
    m_intrinsics = stream.get_intrinsics();

    // 定时器：实时更新帧
    connect(&m_timer, &QTimer::timeout, this, &RealSenseViewer::updateFrame);
    m_timer.start(30);
}

RealSenseViewer::~RealSenseViewer()
{
    m_pipe.stop();
}

void RealSenseViewer::updateFrame()
{
    rs2::frameset frames = m_pipe.wait_for_frames();

    // ====== 深度后处理滤波器 ======
    rs2::decimation_filter dec_filter(2.f);  // 下采样
    rs2::spatial_filter spat_filter;         // 空间滤波
    rs2::temporal_filter temp_filter;        // 时间滤波
    rs2::hole_filling_filter hole_filter;    // 孔洞填充：可选

    frames = dec_filter.process(frames);
    frames = spat_filter.process(frames);
    frames = temp_filter.process(frames);
    frames = hole_filter.process(frames);

    // ====== 对齐 depth→color ======
    rs2::align align_to_color(RS2_STREAM_COLOR);
    rs2::frameset aligned = align_to_color.process(frames);

    auto color = aligned.get_color_frame();
    m_depthFrame = aligned.get_depth_frame();

    // 显示彩色图
    const uchar *data = (uchar*)color.get_data();
    m_colorImage = QImage(data, color.get_width(), color.get_height(),
                          QImage::Format_BGR888).copy();

    update();
}

void RealSenseViewer::paintEvent(QPaintEvent *)
{
    QPainter painter(this);

    if (!m_colorImage.isNull())
    {
        // 绘制摄像头画面
        painter.drawImage(0, 0, m_colorImage);
        setFixedSize(m_colorImage.width(), m_colorImage.height());

        // 如果有点击事件，绘制绿色圆点
        if (m_hasClick)
        {
            painter.setRenderHint(QPainter::Antialiasing, true);

            QPen pen(Qt::green);
            pen.setWidth(3);
            painter.setPen(pen);

            QBrush brush(Qt::green);
            painter.setBrush(brush);

            const int radius = 6;  // 圆点半径
            painter.drawEllipse(m_clickPos, radius, radius);
        }
    }
}

void RealSenseViewer::mousePressEvent(QMouseEvent *event)
{
    if (m_colorImage.isNull()) return;

    // 记录点击位置
    m_clickPos = event->pos();
    m_hasClick = true;

    int px = event->pos().x() * m_colorImage.width() / width();
    int py = event->pos().y() * m_colorImage.height() / height();

    // 获取深度值（米）
    float depth = m_depthFrame.as<rs2::depth_frame>().get_distance(px, py);

    float pixel[2] = { (float)px, (float)py };
    float point3d[3];  // 单位：米

    // 从深度图中反投影到世界坐标
    rs2_deproject_pixel_to_point(point3d, &m_intrinsics, pixel, depth);

    // 将原始坐标从米转换为毫米
    point3d[0] *= 1000.0f;  // 转换为毫米
    point3d[1] *= 1000.0f;
    point3d[2] *= 1000.0f;

    // 将 3D 点转为 4×1 向量（添加齐次坐标）
    Eigen::Vector4f point4d(point3d[0], point3d[1], point3d[2], 1.0f);

    // 定义 4×4 变换矩阵（平移部分已经是毫米单位，不需要再放大）
    Eigen::Matrix4f transformationMatrix;
    transformationMatrix << 1.0f, 0.0f, 0.0f, 100.0f,  // 平移部分是毫米单位
                           0.0f, 1.0f, 0.0f, 200.0f,
                           0.0f, 0.0f, 1.0f, 300.0f,
                           0.0f, 0.0f, 0.0f, 1.0f;

    // 左乘变换矩阵
    Eigen::Vector4f transformedPoint = transformationMatrix * point4d;

    // 提取变换后的前三个坐标（x, y, z），它们已经是毫米单位
    double x_mm = transformedPoint[0];  // 直接使用毫米单位
    double y_mm = transformedPoint[1];
    double z_mm = transformedPoint[2];

    // 打印变换后的坐标（保留一位小数）
    qDebug() << "Transformed Point (mm):"
             << QString::number(x_mm, 'f', 1)
             << QString::number(y_mm, 'f', 1)
             << QString::number(z_mm, 'f', 1);

    // 发送变换后的坐标到 AcupunctureRobot
    emit pointSelected(x_mm, y_mm, z_mm);
}
