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

# -------------------------- 1. 定义两个转换矩阵 --------------------------
transform_matrix = np.array([
    [0.9534721204980805, -0.30086886269805152, 0.019205282910562428, -416.32411220579962],
    [-0.30147963228040414, -0.95132496557567414, 0.06395968411832352, 67.827469714095037],
    [-0.00097301231544474377, -0.066773777272402815, -0.99776766630103353, 667.39738671694097],
    [0, 0, 0, 1]
], dtype=np.float64)

TCP_ACU_matrix = np.array([
    [1.0, 0.0, 0.0, 0],
    [0.0, 1.0, 0.0, 0],
    [0.0, 0.0, 1.0, 0],
    [0.0, 0.0, 0.0, 1.0]
], dtype=np.float64)
print("已定义 TCP_ACU_matrix 转换矩阵：")
print(TCP_ACU_matrix)

# -------------------------- 2. 手动定义相机内参 --------------------------
class MyIntrinsics:
    def __init__(self):
        self.width = 1280
        self.height = 720
        self.ppx = 646.5896
        self.ppy = 385.3362
        self.fx = 895.20339
        self.fy = 895.61279
        self.model = rs.distortion.brown_conrady
        self.coeffs = [0.1039, -0.2195, 0.0, 0.0, 0.0]

# 初始化人脸检测器和关键点检测器
det_face = dlib.get_frontal_face_detector()
det_landmark = dlib.shape_predictor(MODEL_PATH)

# -------------------------- 3. 初始化RealSense相机 --------------------------
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
config.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 30)
profile = pipeline.start(config)

depth_sensor = profile.get_device().first_depth_sensor()
depth_scale = depth_sensor.get_depth_scale()
print(f"\n深度标尺: {depth_scale:.6f} 米/单位")

color_intrinsics = MyIntrinsics()
print(f"使用自定义相机内参: 宽度={color_intrinsics.width}, 高度={color_intrinsics.height}, "
      f"fx={color_intrinsics.fx:.3f}, fy={color_intrinsics.fy:.3f}, "
      f"ppx={color_intrinsics.ppx:.3f}, ppy={color_intrinsics.ppy:.3f}")

align_to = rs.stream.color
align = rs.align(align_to)

# -------------------------- 4. 辅助函数 --------------------------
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

def get_3d_coordinate_mm(depth_frame, x, y):
    """从深度帧获取像素(x,y)对应的3D坐标（单位：毫米）"""
    if x < 0 or x >= depth_frame.width or y < 0 or y >= depth_frame.height:
        return None

    depth = depth_frame.get_distance(x, y)
    if depth <= 0:
        return None

    x_m = (x - color_intrinsics.ppx) * depth / color_intrinsics.fx
    y_m = (y - color_intrinsics.ppy) * depth / color_intrinsics.fy
    z_m = depth

    x_mm = x_m * 1000
    y_mm = y_m * 1000
    z_mm = z_m * 1000

    return (x_mm, y_mm, z_mm)

def transform_coordinates(coords):
    """坐标二次转换"""
    if coords is None:
        return None

    homo_coords = np.array([coords[0], coords[1], coords[2], 1.0], dtype=np.float64).reshape(4, 1)
    transformed_homo1 = np.dot(transform_matrix, homo_coords)
    transformed_homo2 = np.dot(TCP_ACU_matrix, transformed_homo1)

    return (transformed_homo2[0][0], transformed_homo2[1][0], transformed_homo2[2][0])

def draw_text_with_bg(img, text, pos, font_scale=0.7, text_color=(255, 0, 0), bg_color=(0, 0, 0)):
    """绘制带实心背景的文字"""
    (text_w, text_h), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, font_scale, 2)
    # 稍微扩大背景框，让文字周围有一圈边距，更好看
    cv2.rectangle(img, (pos[0] - 2, pos[1] - 2), (pos[0] + text_w + 2, pos[1] + text_h + 2), bg_color, -1)
    cv2.putText(img, text, pos, cv2.FONT_HERSHEY_SIMPLEX, font_scale, text_color, 2)
    return img

# -------------------------- 5. 主程序（相机采集与穴位计算） --------------------------
try:
    is_paused = False
    cv2.namedWindow("Facial Acupoint 3D Coordinates", cv2.WINDOW_NORMAL)

    # 保存上一次检测到的标注信息，而不是保存图像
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
        # 1. 如果没有暂停，就从相机获取新帧并进行检测和计算
        if not is_paused:
            frames = pipeline.wait_for_frames()
            timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]

            aligned_frames = align.process(frames)
            aligned_depth_frame = aligned_frames.get_depth_frame()
            color_frame = aligned_frames.get_color_frame()

            if not aligned_depth_frame or not color_frame:
                continue

            # 保存干净的原始帧，用于后续绘制
            clean_image = np.asanyarray(color_frame.get_data())

            gray = cv2.cvtColor(clean_image, cv2.COLOR_BGR2GRAY)
            face_rects = det_face(gray, 0)

            # 临时存储本次帧的标注数据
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
                # 1. 素髎穴
                point_30 = (parts[30].x, parts[30].y)
                coords_30 = get_3d_coordinate_mm(aligned_depth_frame, point_30[0], point_30[1])
                transformed_30 = transform_coordinates(coords_30)
                acupoints.append(("素髎", transformed_30, point_30))

                # 2. 睛明穴（左眼）
                point_39 = (parts[39].x, parts[39].y)
                coords_39 = get_3d_coordinate_mm(aligned_depth_frame, point_39[0], point_39[1])
                transformed_39 = transform_coordinates(coords_39)
                acupoints.append(("睛明(左)", transformed_39, point_39))

                # 3. 睛明穴（右眼）
                point_42 = (parts[42].x, parts[42].y)
                coords_42 = get_3d_coordinate_mm(aligned_depth_frame, point_42[0], point_42[1])
                transformed_42 = transform_coordinates(coords_42)
                acupoints.append(("睛明(右)", transformed_42, point_42))

                # 4. 印堂穴
                point_YinTang = (int((parts[21].x + parts[22].x) / 2), int((parts[21].y + parts[22].y) / 2))
                coords_YinTang = get_3d_coordinate_mm(aligned_depth_frame, point_YinTang[0], point_YinTang[1])
                transformed_YinTang = transform_coordinates(coords_YinTang)
                acupoints.append(("印堂", transformed_YinTang, point_YinTang))

                # 5. 承浆穴
                point_ChengJiang = (int((parts[57].x + 0.3 * parts[8].x) / 1.3), int((parts[57].y + 0.3 * parts[8].y) / 1.3))
                coords_ChengJiang = get_3d_coordinate_mm(aligned_depth_frame, point_ChengJiang[0], point_ChengJiang[1])
                transformed_ChengJiang = transform_coordinates(coords_ChengJiang)
                acupoints.append(("承浆", transformed_ChengJiang, point_ChengJiang))

                current_annotation_data["acupoints"].extend(acupoints)

                # 仅在运行时打印坐标信息
                for name, coords, point in acupoints:
                    if coords:
                        print(f"[{timestamp}] {name}穴 最终坐标: (X:{coords[0]:.1f}, Y:{coords[1]:.1f}, Z:{coords[2]:.1f})mm")

            # 更新上一次的标注数据
            last_annotation_data = current_annotation_data

        # 2. 准备用于显示的图像
        # 如果从未成功获取过帧，则显示一个黑色背景
        if 'clean_image' not in locals():
            display_image = np.zeros((720, 1280, 3), dtype=np.uint8)
        else:
            display_image = clean_image.copy()

        # 3. 在干净的图像上绘制标注（人脸、穴位等）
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

        # 4. 根据当前状态，绘制对应的状态文字
        if is_paused:
            status_text = "Status: Paused (Press 'r' to resume or 'q' to quit)"
            display_image = draw_text_with_bg(display_image, status_text, (10, 20), 0.7, (0, 0, 255), (0, 0, 0))
        else:
            status_text = "Status: Running (Press 'r' to pause or 'q' to quit)"
            display_image = draw_text_with_bg(display_image, status_text, (10, 20), 0.7, (0, 255, 0), (0, 0, 0))

        # 5. 显示最终的图像
        cv2.imshow("Facial Acupoint 3D Coordinates", display_image)

finally:
    pipeline.stop()
    cv2.destroyAllWindows()
    print("程序已退出，资源已释放")
