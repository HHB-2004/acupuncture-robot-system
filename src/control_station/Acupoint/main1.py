import cv2
import os
import numpy as np
import dlib
import pyrealsense2 as rs
from PIL import ImageFont, Image, ImageDraw
from datetime import datetime
import sys
import base64
import threading
from threading import Event
import io
from pathlib import Path
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8')

# 强制stdout无缓冲，确保实时通信
sys.stdout = os.fdopen(sys.stdout.fileno(), 'w', buffering=1)

# 模型路径（请根据实际情况修改）
MODEL_PATH = os.environ.get(
    "ACUPOINT_MODEL_PATH",
    str(Path(__file__).with_name("shape_predictor_68_face_landmarks.dat")),
)

# 检查模型文件
if not os.path.exists(MODEL_PATH):
    print(f"错误：找不到模型文件 '{MODEL_PATH}'", file=sys.stderr)
    print(f"当前工作目录: {os.getcwd()}", file=sys.stderr)
    exit(1)

# 全局初始化中文字体
try:
    zh_font = ImageFont.truetype(font='msyh.ttc', size=12)
except:
    try:
        zh_font = ImageFont.truetype(font='simhei.ttf', size=12)
    except:
        zh_font = ImageFont.load_default()

# 初始化人脸检测器和关键点检测器
det_face = dlib.get_frontal_face_detector()
det_landmark = dlib.shape_predictor(MODEL_PATH)

# 初始化Intel RealSense相机
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
config.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 30)
profile = pipeline.start(config)

# 获取深度标尺和相机内参
depth_sensor = profile.get_device().first_depth_sensor()
depth_scale = depth_sensor.get_depth_scale()
print(f"深度标尺: {depth_scale} 米/单位", file=sys.stderr)

color_profile = rs.video_stream_profile(profile.get_stream(rs.stream.color))
color_intrinsics = color_profile.get_intrinsics()
print(f"相机内参: {color_intrinsics}", file=sys.stderr)

# 创建对齐对象
align_to = rs.stream.color
align = rs.align(align_to)

# 事件信号：exit_event(退出)、pause_event(暂停/恢复)
exit_event = Event()
pause_event = Event()  # 初始为未设置状态（不暂停）

# ===================== 关键修改1：定义4×4齐次变换矩阵（初始为单位矩阵）=====================
# 齐次变换矩阵格式：[R, T; 0, 1]，R为3×3旋转矩阵，T为3×1平移向量，初始为单位矩阵（无旋转无平移）
homogeneous_matrix = np.eye(4, dtype=np.float64)
# 后续需要修改时，直接修改这个矩阵即可，示例：
# homogeneous_matrix = np.array([
#     [1, 0, 0, 10],   # X轴平移10mm
#     [0, 1, 0, 20],   # Y轴平移20mm
#     [0, 0, 1, 30],   # Z轴平移30mm
#     [0, 0, 0, 1]
# ], dtype=np.float64)
print(f"初始化齐次变换矩阵（单位矩阵）:\n{homogeneous_matrix}", file=sys.stderr)

# ===================== 关键修改2：添加齐次坐标转换函数 =====================
def transform_coordinate_3d(coords):
    """
    将3D坐标（x,y,z）通过齐次变换矩阵转换
    :param coords: 原始3D坐标 tuple (x, y, z)，单位mm
    :return: 转换后的3D坐标 tuple (x', y', z')，单位mm；失败返回None
    """
    if coords is None or len(coords) != 3:
        return None

    # 将3D坐标转换为齐次坐标（4×1向量）：[x, y, z, 1]
    homogeneous_coords = np.array([coords[0], coords[1], coords[2], 1.0], dtype=np.float64).reshape(4, 1)

    # 齐次矩阵乘法：M × [x,y,z,1]^T
    transformed_homogeneous = np.dot(homogeneous_matrix, homogeneous_coords)

    # 提取转换后的3D坐标（除以w分量，单位保持mm）
    x_transformed = transformed_homogeneous[0][0] / transformed_homogeneous[3][0]
    y_transformed = transformed_homogeneous[1][0] / transformed_homogeneous[3][0]
    z_transformed = transformed_homogeneous[2][0] / transformed_homogeneous[3][0]

    return (x_transformed, y_transformed, z_transformed)


def stdin_listener():
    """监听输入指令：q(退出)、r(切换暂停/恢复)"""
    while not exit_event.is_set():
        try:
            input_char = sys.stdin.read(1)  # 读取单个字符
            if input_char == 'q':
                exit_event.set()
                print("检测到退出信号，准备停止", file=sys.stderr)
                break
            elif input_char == 'r':
                # 切换暂停状态（若已暂停则恢复，若运行则暂停）
                if pause_event.is_set():
                    pause_event.clear()  # 恢复运行
                    print("已恢复画面", file=sys.stderr)
                else:
                    pause_event.set()    # 暂停
                    print("已暂停画面", file=sys.stderr)
        except Exception as e:
            print(f"监听线程错误: {e}", file=sys.stderr)
            break


# 启动监听线程
listener_thread = threading.Thread(target=stdin_listener, daemon=True)
listener_thread.start()


def Show_ZHN(img, text, pos):
    """在图像上显示中文文本"""
    img_pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
    draw = ImageDraw.Draw(img_pil)
    for i, line in enumerate(text.split('\n')):
        draw.text((pos[0], pos[1] + i * 15), line, font=zh_font, fill=(255, 0, 0))
    img_cv = np.array(img_pil)
    return cv2.cvtColor(img_cv, cv2.COLOR_RGB2BGR)


def get_3d_coordinate_mm(depth_frame, x, y):
    """计算指定像素点的3D坐标（毫米单位）"""
    if x < 0 or x >= depth_frame.width or y < 0 or y >= depth_frame.height:
        return None
    depth = depth_frame.get_distance(x, y)
    if depth <= 0:
        return None
    x_m = (x - color_intrinsics.ppx) * depth / color_intrinsics.fx
    y_m = (y - color_intrinsics.ppy) * depth / color_intrinsics.fy
    z_m = depth
    return (x_m*1000, y_m*1000, z_m*1000)


try:
    # 用于存储暂停时的画面（避免黑屏）
    last_frame = None

    while not exit_event.is_set():
        # 若处于暂停状态，循环等待恢复信号（每100ms检查一次）
        while pause_event.is_set() and not exit_event.is_set():
            # 发送最后一帧画面保持显示（避免Qt界面黑屏）
            if last_frame is not None:
                print(f"FRAME:{last_frame}")
                sys.stdout.flush()
            # 短暂休眠，降低CPU占用
            threading.Event().wait(0.1)

        # 若已触发退出，直接break
        if exit_event.is_set():
            break

        # 【修正部分】正确获取帧：使用poll_for_frames()无参数调用
        frames = None
        # 最多尝试10次获取帧（约1秒）
        for _ in range(10):
            # 新版API：poll_for_frames()无参数，返回composite_frame或None
            frames = pipeline.poll_for_frames()
            if frames:  # 若获取到帧则退出循环
                break
            threading.Event().wait(0.1)  # 每次尝试间隔100ms

        if not frames:  # 未获取到帧
            print("获取帧超时", file=sys.stderr)
            continue

        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        aligned_frames = align.process(frames)

        aligned_depth_frame = aligned_frames.get_depth_frame()
        color_frame = aligned_frames.get_color_frame()

        if not aligned_depth_frame or not color_frame:
            continue

        # 转换为numpy数组
        color_image = np.asanyarray(color_frame.get_data())
        gray = cv2.cvtColor(color_image, cv2.COLOR_BGR2GRAY)

        # 人脸检测与处理
        face_rects = det_face(gray, 0)
        if face_rects:
            ret = face_rects[0]
            landmarks = det_landmark(gray, ret)
            parts = landmarks.parts()

            # 绘制人脸框和关键点
            cv2.rectangle(color_image, (ret.left(), ret.top()),
                          (ret.right(), ret.bottom()), (255, 0, 0), 2)
            for part in landmarks.parts():
                cv2.circle(color_image, (part.x, part.y), 1, (0, 255, 255), -1)

            # 标注穴位
            acupoints = []
            # 素髎穴（30号索引）
            point_30 = (parts[30].x, parts[30].y)
            cv2.circle(color_image, point_30, 3, (0, 255, 0), -1)
            coords_30 = get_3d_coordinate_mm(aligned_depth_frame, point_30[0], point_30[1])
            # ===================== 关键修改3：应用齐次变换 =====================
            coords_30_transformed = transform_coordinate_3d(coords_30)
            acupoints.append(("素髎", coords_30_transformed, point_30))

            # 睛明穴（左39/右42）
            point_39 = (parts[39].x, parts[39].y)
            cv2.circle(color_image, point_39, 3, (0, 255, 0), -1)
            coords_39 = get_3d_coordinate_mm(aligned_depth_frame, point_39[0], point_39[1])
            coords_39_transformed = transform_coordinate_3d(coords_39)
            acupoints.append(("睛明(左)", coords_39_transformed, point_39))

            point_42 = (parts[42].x, parts[42].y)
            cv2.circle(color_image, point_42, 3, (0, 255, 0), -1)
            coords_42 = get_3d_coordinate_mm(aligned_depth_frame, point_42[0], point_42[1])
            coords_42_transformed = transform_coordinate_3d(coords_42)
            acupoints.append(("睛明(右)", coords_42_transformed, point_42))

            # 印堂穴（21+22中点）
            point_YinTang = (int((parts[21].x + parts[22].x)/2), int((parts[21].y + parts[22].y)/2))
            cv2.circle(color_image, point_YinTang, 3, (0, 255, 0), -1)
            coords_YinTang = get_3d_coordinate_mm(aligned_depth_frame, point_YinTang[0], point_YinTang[1])
            coords_YinTang_transformed = transform_coordinate_3d(coords_YinTang)
            acupoints.append(("印堂", coords_YinTang_transformed, point_YinTang))

            # 承浆穴（57+8的1/4处）
            point_ChengJiang = (int((parts[57].x + 0.3*parts[8].x)/1.3), int((parts[57].y + 0.3*parts[8].y)/1.3))
            cv2.circle(color_image, point_ChengJiang, 3, (0, 255, 0), -1)
            coords_ChengJiang = get_3d_coordinate_mm(aligned_depth_frame, point_ChengJiang[0], point_ChengJiang[1])
            coords_ChengJiang_transformed = transform_coordinate_3d(coords_ChengJiang)
            acupoints.append(("承浆", coords_ChengJiang_transformed, point_ChengJiang))

            # 显示穴位信息
            for name, coords, point in acupoints:
                if coords:
                    text = f"{name} ({coords[0]:.1f}, {coords[1]:.1f}, {coords[2]:.1f})"
                    text_pos = (point[0]-120, point[1]) if point[0]>380 else (point[0]+10, point[1])
                    if name == "承浆" and point[1] > 280:
                        text_pos = (point[0]+10, point[1]-20)
                    color_image = Show_ZHN(color_image, text, text_pos)
                     # 单独输出坐标数据，格式：ACUPOINT:穴位名称, x, y, z（已转换后的数据）
                    print(f"ACUPOINT:{name},{coords[0]:.1f},{coords[1]:.1f},{coords[2]:.1f}")
                    print(f"[{timestamp}] {name}穴三维坐标(转换后): ({coords[0]:.1f}, {coords[1]:.1f}, {coords[2]:.1f})mm", file=sys.stderr)

        # 暂停状态时显示"已暂停"提示
        if pause_event.is_set():
            color_image = Show_ZHN(color_image, "画面已暂停 (按r恢复)", (10, 10))

        # 编码并发送图像
        encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), 50]
        _, buffer = cv2.imencode('.jpg', color_image, encode_param)
        if buffer is not None and len(buffer) > 0:
            jpg_as_text = base64.b64encode(buffer).decode('utf-8')
            last_frame = jpg_as_text  # 保存最后一帧用于暂停时显示
            print(f"FRAME:{jpg_as_text}")
            sys.stdout.flush()
            del buffer  # 释放内存

finally:
    # 释放资源
    print("开始释放资源...", file=sys.stderr)
    try:
        pipeline.stop()
        print("相机流已停止", file=sys.stderr)
    except Exception as e:
        print(f"停止相机流错误: {e}", file=sys.stderr)

    cv2.destroyAllWindows()
    exit_event.set()
    pause_event.set()  # 确保暂停状态也能退出
    listener_thread.join(timeout=1.0)
    print("所有资源释放完成", file=sys.stderr)
