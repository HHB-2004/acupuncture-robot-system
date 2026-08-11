import cv2
import os
import numpy as np
import dlib
import pyrealsense2 as rs
from PIL import ImageFont, Image, ImageDraw
from datetime import datetime


# 模型路径（根据实际情况修改）
MODEL_PATH = "shape_predictor_68_face_landmarks.dat"

# 检查路径是否存在
if not os.path.exists(MODEL_PATH):
    print(f"错误：找不到模型文件 '{MODEL_PATH}'")
    print(f"当前工作目录: {os.getcwd()}")
    exit(1)

# 初始化转换矩阵（4x4）
transform_matrix = np.array([
    [-0.2405136560688255, -0.9694372492964246, -0.04842107930427288, -274.5243473536032],
    [-0.9706411458590339, 0.2400593338597109, 0.01507588114488913, 115.5850196796356],
    [-0.00299118870526912, 0.05062544719224688, -0.9987132305555574, 884.3118259633594],
    [0, 0, 0, 1]
], dtype=np.float64)

# 初始化人脸检测器和关键点检测器
det_face = dlib.get_frontal_face_detector()
det_landmark = dlib.shape_predictor(MODEL_PATH)

# 初始化Intel RealSense相机
pipeline = rs.pipeline()
config = rs.config()

# 配置流：彩色和深度
config.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
config.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 30)

# 启动流
profile = pipeline.start(config)

# 获取深度传感器的深度标尺
depth_sensor = profile.get_device().first_depth_sensor()
depth_scale = depth_sensor.get_depth_scale()
print(f"深度标尺: {depth_scale} 米/单位")

# 获取彩色相机的内参
color_profile = rs.video_stream_profile(profile.get_stream(rs.stream.color))
color_intrinsics = color_profile.get_intrinsics()
print(f"相机内参: {color_intrinsics}")

# 创建对齐对象，将深度帧与彩色帧对齐
align_to = rs.stream.color
align = rs.align(align_to)

def Show_ZHN(img, text, pos):
    """在图像上显示中文，使用较小字体"""
    img_pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
    # 尝试不同的中文字体，字体大小调整为12（更小）
    try:
        font = ImageFont.truetype(font='msyh.ttc', size=12)
    except:
        try:
            font = ImageFont.truetype(font='simhei.ttf', size=12)
        except:
            font = ImageFont.load_default()

    draw = ImageDraw.Draw(img_pil)
    # 按换行符分割文本，逐行绘制
    for i, line in enumerate(text.split('\n')):
        draw.text((pos[0], pos[1] + i * 15), line, font=font, fill=(255, 0, 0))
    img_cv = np.array(img_pil)
    img = cv2.cvtColor(img_cv, cv2.COLOR_RGB2BGR)
    return img

def get_3d_coordinate_mm(depth_frame, x, y):
    """从深度帧获取(x,y)点的三维坐标，单位为毫米"""
    # 检查坐标是否在有效范围内
    if x < 0 or x >= depth_frame.width or y < 0 or y >= depth_frame.height:
        return None

    # 获取深度值（米）
    depth = depth_frame.get_distance(x, y)

    # 如果深度值无效，返回None
    if depth <= 0:
        return None

    # 使用相机内参将像素坐标转换为3D空间坐标（米）
    x_m = (x - color_intrinsics.ppx) * depth / color_intrinsics.fx
    y_m = (y - color_intrinsics.ppy) * depth / color_intrinsics.fy
    z_m = depth

    # 转换为毫米（1米 = 1000毫米）
    x_mm = x_m * 1000
    y_mm = y_m * 1000
    z_mm = z_m * 1000

    # 返回三维坐标 (x, y, z)，单位为毫米
    return (x_mm, y_mm, z_mm)

def transform_coordinates(coords):
    """将三维坐标转换为四维列向量，左乘转换矩阵后返回前三维结果"""
    if coords is None:
        return None

    # 转换为四维列向量 [x, y, z, 1]^T
    homo_coords = np.array([coords[0], coords[1], coords[2], 1.0], dtype=np.float64).reshape(4, 1)

    # 左乘转换矩阵
    transformed_homo = np.dot(transform_matrix, homo_coords)

    # 提取前三维结果
    return (transformed_homo[0][0], transformed_homo[1][0], transformed_homo[2][0])

try:
    while True:
        # 等待获取帧
        frames = pipeline.wait_for_frames()

        # 获取当前时间戳（精确到毫秒）
        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]

        # 将深度帧与彩色帧对齐
        aligned_frames = align.process(frames)

        # 获取对齐后的帧
        aligned_depth_frame = aligned_frames.get_depth_frame()
        color_frame = aligned_frames.get_color_frame()

        if not aligned_depth_frame or not color_frame:
            continue

        # 转换为numpy数组
        depth_image = np.asanyarray(aligned_depth_frame.get_data())
        color_image = np.asanyarray(color_frame.get_data())

        # 检测人脸区域
        gray = cv2.cvtColor(color_image, cv2.COLOR_BGR2GRAY)
        face_rects = det_face(gray, 0)

        # 遍历检测到的人脸
        for ret in face_rects:
            # 检测关键点
            landmarks = det_landmark(gray, ret)
            parts = landmarks.parts()

            # 绘制人脸矩形框
            cv2.rectangle(color_image, (ret.left(), ret.top()),
                          (ret.right(), ret.bottom()), (255, 0, 0), 2)

            # 绘制68个关键点
            for part in landmarks.parts():
                point = (part.x, part.y)
                cv2.circle(color_image, point, 1, (0, 255, 255), -1)

            # 标注面部穴位并获取三维坐标
            acupoints = []

            # 素髎穴 - 对应31号关键点(索引30)
            point_30 = (parts[30].x, parts[30].y)
            cv2.circle(color_image, point_30, 3, (0, 255, 0), -1)
            coords_30 = get_3d_coordinate_mm(aligned_depth_frame, point_30[0], point_30[1])
            transformed_30 = transform_coordinates(coords_30)
            acupoints.append(("素髎", transformed_30, point_30))

            # 睛明穴 - 对应40号和43号关键点(索引39和42)
            point_39 = (parts[39].x, parts[39].y)
            cv2.circle(color_image, point_39, 3, (0, 255, 0), -1)
            coords_39 = get_3d_coordinate_mm(aligned_depth_frame, point_39[0], point_39[1])
            transformed_39 = transform_coordinates(coords_39)
            acupoints.append(("睛明(左)", transformed_39, point_39))

            point_42 = (parts[42].x, parts[42].y)
            cv2.circle(color_image, point_42, 3, (0, 255, 0), -1)
            coords_42 = get_3d_coordinate_mm(aligned_depth_frame, point_42[0], point_42[1])
            transformed_42 = transform_coordinates(coords_42)
            acupoints.append(("睛明(右)", transformed_42, point_42))

            # 印堂穴 - 22号和23号关键点连线中点(索引21和22)
            point_YinTang = (int((parts[21].x + parts[22].x) / 2),
                           int((parts[21].y + parts[22].y) / 2))
            cv2.circle(color_image, point_YinTang, 3, (0, 255, 0), -1)
            coords_YinTang = get_3d_coordinate_mm(aligned_depth_frame,
                                              point_YinTang[0], point_YinTang[1])
            transformed_YinTang = transform_coordinates(coords_YinTang)
            acupoints.append(("印堂", transformed_YinTang, point_YinTang))

            # 承浆穴 - 58号和9号关键点连线四分之一处(索引57和8)
            point_ChengJiang = (int((parts[57].x + 0.3 * parts[8].x) / 1.3),
                              int((parts[57].y + 0.3 * parts[8].y) / 1.3))
            cv2.circle(color_image, point_ChengJiang, 3, (0, 255, 0), -1)
            coords_ChengJiang = get_3d_coordinate_mm(aligned_depth_frame,
                                                point_ChengJiang[0], point_ChengJiang[1])
            transformed_ChengJiang = transform_coordinates(coords_ChengJiang)
            acupoints.append(("承浆", transformed_ChengJiang, point_ChengJiang))

            # 标注穴位名称和三维坐标
            for name, coords, point in acupoints:
                if coords:
                    # 显示格式改为：穴位名 (X, Y, Z)
                    text = f"{name} ({coords[0]:.1f}, {coords[1]:.1f}, {coords[2]:.1f})"

                    # 根据穴位位置调整文本显示位置，避免超出画面
                    if point[0] > 500:  # 右侧穴位，文本显示在左侧
                        text_pos = (point[0] - 120, point[1])
                    else:  # 其他位置，文本显示在右侧
                        text_pos = (point[0] + 10, point[1])

                    # 特殊处理承浆穴（下巴位置）
                    if name == "承浆" and point[1] > 400:
                        text_pos = (point[0] + 10, point[1] - 20)

                    color_image = Show_ZHN(color_image, text, text_pos)

                    # 终端输出添加时间戳
                    print(f"[{timestamp}] {name}穴三维坐标: ({coords[0]:.1f}, {coords[1]:.1f}, {coords[2]:.1f})mm")

        # 显示结果
        cv2.imshow("Facial Acupoint 3D Coordinates", color_image)

        # 按q键退出
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

finally:
    # 停止流
    pipeline.stop()
    cv2.destroyAllWindows()
