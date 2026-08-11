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

# -------------------------- 1. 核心配置：深度→彩色外参 + 手眼变换矩阵 --------------------------
# ① D435i深度相机→彩色相机 外参（从之前测试脚本获取的真实值）
R_depth2color = np.array([
    [0.99993008, -0.01133218,  0.00337258],
    [0.01131463,  0.99992257,  0.00517974],
    [-0.00343102, -0.00514122,  0.99998093]
], dtype=np.float64)
t_depth2color = np.array([[0.01485551], [-0.00023772], [0.00047158]], dtype=np.float64)  # 单位：米

# ② 手眼变换矩阵（仅保留此矩阵做最终坐标转换）
transform_matrix = np.array([
    [0.9534721204980805, -0.30086886269805152, 0.019205282910562428, -416.32411220579962],
    [-0.30147963228040414, -0.95132496557567414, 0.06395968411832352, 67.827469714095037],
    [-0.00097301231544474377, -0.066773777272402815, -0.99776766630103353, 667.39738671694097],
    [0, 0, 0, 1]
], dtype=np.float64)

# -------------------------- 2. 初始化RealSense相机 --------------------------
# 初始化人脸检测器和关键点检测器
det_face = dlib.get_frontal_face_detector()
det_landmark = dlib.shape_predictor(MODEL_PATH)

pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
config.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 30)
profile = pipeline.start(config)

# 关键：获取SDK内置的彩色相机内参（出厂标定，无需手动定义！）
color_profile = profile.get_stream(rs.stream.color)
color_intrinsics_sdk = color_profile.as_video_stream_profile().get_intrinsics()
print(f"SDK内置彩色相机内参：")
print(f"  分辨率：{color_intrinsics_sdk.width}×{color_intrinsics_sdk.height}")
print(f"  焦距：fx={color_intrinsics_sdk.fx:.3f}, fy={color_intrinsics_sdk.fy:.3f}")
print(f"  主点：ppx={color_intrinsics_sdk.ppx:.3f}, ppy={color_intrinsics_sdk.ppy:.3f}")

depth_sensor = profile.get_device().first_depth_sensor()
depth_scale = depth_sensor.get_depth_scale()
print(f"\n深度标尺: {depth_scale:.6f} 米/单位")

# 像素级对齐：深度帧对齐到彩色帧
align_to = rs.stream.color
align = rs.align(align_to)

# -------------------------- 3. 核心函数：SDK接口获取3D坐标 + 深度-彩色配准 --------------------------
def depth2color_3d_point(depth_point_depth, R, t):
    """深度→彩色空间配准（不变）"""
    depth_point = np.array(depth_point_depth).reshape(3, 1)
    color_point = np.dot(R, depth_point) + t
    return color_point.flatten()

def get_3d_coordinate_mm(aligned_depth_frame, color_intrinsics_sdk, x, y):
    """
    调用SDK接口获取3D坐标（毫米），内置出厂内参+畸变校正
    参数顺序：aligned_depth_frame → color_intrinsics_sdk → x → y
    """
    if x < 0 or x >= aligned_depth_frame.width or y < 0 or y >= aligned_depth_frame.height:
        return None

    # 1. SDK原生接口：像素坐标→深度相机3D坐标（米），自动畸变校正！
    depth_m = aligned_depth_frame.get_distance(x, y)
    if depth_m <= 0:
        return None
    depth_3d_m = rs.rs2_deproject_pixel_to_point(color_intrinsics_sdk, [x, y], depth_m)

    # 2. 深度→彩色空间配准（转彩色相机坐标系，米）
    color_3d_m = depth2color_3d_point(depth_3d_m, R_depth2color, t_depth2color)

    # 3. 转毫米
    color_3d_mm = [coord * 1000 for coord in color_3d_m]
    return tuple(color_3d_mm)

def transform_coordinates(coords):
    """仅与transform_matrix相乘（不变）"""
    if coords is None:
        return None
    homo_coords = np.array([coords[0], coords[1], coords[2], 1.0], dtype=np.float64).reshape(4, 1)
    transformed_homo = np.dot(transform_matrix, homo_coords)
    return (transformed_homo[0][0], transformed_homo[1][0], transformed_homo[2][0])

# -------------------------- 4. 辅助函数：中文显示 + 带背景文字 --------------------------
def Show_ZHN(img, text, pos):
    """在图像上显示中文（解决OpenCV中文乱码问题）"""
    img_pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
    try:
        font = ImageFont.truetype(font='msyh.ttc', size=12)
    except:
        try:
            font = ImageFont.truetype(font='simhei.ttf', size=12)
        except:
            font = ImageFont.load_default()

    draw = ImageDraw.Draw(img_pil)
    for i, line in enumerate(text.split('\n')):
        draw.text((pos[0], pos[1] + i * 15), line, font=font, fill=(255, 0, 0))
    img_cv = np.array(img_pil)
    return cv2.cvtColor(img_cv, cv2.COLOR_RGB2BGR)

def draw_text_with_bg(img, text, pos, font_scale=0.7, text_color=(255, 0, 0), bg_color=(0, 0, 0)):
    """绘制带实心背景的文字"""
    (text_w, text_h), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, font_scale, 2)
    cv2.rectangle(img, (pos[0] - 2, pos[1] - 2), (pos[0] + text_w + 2, pos[1] + text_h + 2), bg_color, -1)
    cv2.putText(img, text, pos, cv2.FONT_HERSHEY_SIMPLEX, font_scale, text_color, 2)
    return img

# -------------------------- 5. 主程序（相机采集与穴位计算） --------------------------
try:
    is_paused = False
    cv2.namedWindow("Facial Acupoint 3D Coordinates", cv2.WINDOW_NORMAL)

    # 保存上一次检测到的标注信息
    last_annotation_data = {
        "face_rects": [],
        "landmarks": [],
        "acupoints": []
    }

    while True:
        key = cv2.waitKey(1) & 0xFF

        if key == ord('r'):
            is_paused = not is_paused
            if is_paused:
                print("\n程序已暂停。再次按下 'r' 键恢复，或按 'q' 键退出。")
            else:
                print("\n程序已恢复。")

        if key == ord('q'):
            print("\n检测到 'q' 键，程序正在退出...")
            break

        # --- 核心逻辑 ---
        if not is_paused:
            frames = pipeline.wait_for_frames()
            timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]

            aligned_frames = align.process(frames)
            aligned_depth_frame = aligned_frames.get_depth_frame()
            color_frame = aligned_frames.get_color_frame()

            if not aligned_depth_frame or not color_frame:
                continue

            clean_image = np.asanyarray(color_frame.get_data())
            gray = cv2.cvtColor(clean_image, cv2.COLOR_BGR2GRAY)
            face_rects = det_face(gray, 0)

            current_annotation_data = {
                "face_rects": face_rects,
                "landmarks": [],
                "acupoints": []
            }

            for ret in face_rects:
                landmarks = det_landmark(gray, ret)
                parts = landmarks.parts()
                current_annotation_data["landmarks"].append(landmarks)

                acupoints = []
                # 1. 素髎穴（修正参数名+参数顺序）
                point_30 = (parts[30].x, parts[30].y)
                coords_30 = get_3d_coordinate_mm(aligned_depth_frame, color_intrinsics_sdk, point_30[0], point_30[1])
                transformed_30 = transform_coordinates(coords_30)
                acupoints.append(("素髎", transformed_30, point_30))

                # 2. 睛明穴（左眼）（修正参数名+参数顺序）
                point_39 = (parts[39].x, parts[39].y)
                coords_39 = get_3d_coordinate_mm(aligned_depth_frame, color_intrinsics_sdk, point_39[0], point_39[1])
                transformed_39 = transform_coordinates(coords_39)
                acupoints.append(("睛明(左)", transformed_39, point_39))

                # 3. 睛明穴（右眼）（修正参数名+参数顺序）
                point_42 = (parts[42].x, parts[42].y)
                coords_42 = get_3d_coordinate_mm(aligned_depth_frame, color_intrinsics_sdk, point_42[0], point_42[1])
                transformed_42 = transform_coordinates(coords_42)
                acupoints.append(("睛明(右)", transformed_42, point_42))

                # 4. 印堂穴（修正参数名+参数顺序）
                point_YinTang = (int((parts[21].x + parts[22].x) / 2), int((parts[21].y + parts[22].y) / 2))
                coords_YinTang = get_3d_coordinate_mm(aligned_depth_frame, color_intrinsics_sdk, point_YinTang[0], point_YinTang[1])
                transformed_YinTang = transform_coordinates(coords_YinTang)
                acupoints.append(("印堂", transformed_YinTang, point_YinTang))

                # 5. 承浆穴（修正参数名+参数顺序）
                point_ChengJiang = (int((parts[57].x + 0.3 * parts[8].x) / 1.3), int((parts[57].y + 0.3 * parts[8].y) / 1.3))
                coords_ChengJiang = get_3d_coordinate_mm(aligned_depth_frame, color_intrinsics_sdk, point_ChengJiang[0], point_ChengJiang[1])
                transformed_ChengJiang = transform_coordinates(coords_ChengJiang)
                acupoints.append(("承浆", transformed_ChengJiang, point_ChengJiang))

                current_annotation_data["acupoints"].extend(acupoints)

                # 打印坐标信息
                for name, coords, point in acupoints:
                    if coords:
                        print(f"[{timestamp}] {name}穴 最终坐标: (X:{coords[0]:.1f}, Y:{coords[1]:.1f}, Z:{coords[2]:.1f})mm")

            last_annotation_data = current_annotation_data

        # 准备显示图像
        if 'clean_image' not in locals():
            display_image = np.zeros((720, 1280, 3), dtype=np.uint8)
        else:
            display_image = clean_image.copy()

        # 绘制人脸框
        for ret in last_annotation_data["face_rects"]:
            cv2.rectangle(display_image, (ret.left(), ret.top()), (ret.right(), ret.bottom()), (255, 0, 0), 2)

        # 绘制关键点
        for landmarks in last_annotation_data["landmarks"]:
            for part in landmarks.parts():
                point = (part.x, part.y)
                cv2.circle(display_image, point, 1, (0, 255, 255), -1)

        # 绘制穴位和中文文本
        for name, coords, point in last_annotation_data["acupoints"]:
            if coords:
                cv2.circle(display_image, point, 3, (0, 255, 0), -1)
                text = f"{name}\n({coords[0]:.1f}, {coords[1]:.1f}, {coords[2]:.1f})mm"

                if point[0] > 500:
                    text_pos = (point[0] - 120, point[1])
                else:
                    text_pos = (point[0] + 10, point[1])
                if name == "承浆" and point[1] > 400:
                    text_pos = (point[0] + 10, point[1] - 20)

                display_image = Show_ZHN(display_image, text, text_pos)

        # 绘制状态文字
        if is_paused:
            status_text = "Status: Paused (Press 'r' to resume or 'q' to quit)"
            display_image = draw_text_with_bg(display_image, status_text, (10, 20), 0.7, (0, 0, 255), (0, 0, 0))
        else:
            status_text = "Status: Running (Press 'r' to pause or 'q' to quit)"
            display_image = draw_text_with_bg(display_image, status_text, (10, 20), 0.7, (0, 255, 0), (0, 0, 0))

        cv2.imshow("Facial Acupoint 3D Coordinates", display_image)

finally:
    pipeline.stop()
    cv2.destroyAllWindows()
    print("程序已退出，资源已释放")
