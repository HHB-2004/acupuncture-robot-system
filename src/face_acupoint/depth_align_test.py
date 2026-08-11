import cv2
import numpy as np
import pyrealsense2 as rs
from PIL import ImageFont, Image, ImageDraw
from datetime import datetime

# -------------------------- 1. 核心配置：深度→彩色外参 + 手眼变换矩阵 --------------------------
# ① D435i深度相机→彩色相机 外参（从之前测试脚本获取的真实值）
R_depth2color = np.array([
    [0.99993008, -0.01133218,  0.00337258],
    [0.01131463,  0.99992257,  0.00517974],
    [-0.00343102, -0.00514122,  0.99998093]
], dtype=np.float64)
t_depth2color = np.array([[0.01485551], [-0.00023772], [0.00047158]], dtype=np.float64)  # 单位：米

# 修正手眼矩阵（还原正确值）
transform_matrix = np.array([
    [0.9534721204980805, -0.30086886269805152, 0.019205282910562428, -416.32411220579962],
    [-0.30147963228040414, -0.95132496557567414, 0.06395968411832352, 67.827469714095037],
    [-0.00097301231544474377, -0.066773777272402815, -0.99776766630103353, 667.39738671694097],
    [0, 0, 0, 1]
], dtype=np.float64)

# -------------------------- 2. 全局变量：存储鼠标悬停信息（修改为实时更新） --------------------------
mouse_hover_info = {
    "x": 0,
    "y": 0,
    "3d_coords": None,
    "transformed_coords": None
}

# -------------------------- 3. 初始化RealSense（对接Stereo Module，和Viewer一致） --------------------------
# ① 创建pipeline，配置Stereo Module的深度流+彩色流（和Viewer默认一致）
pipeline = rs.pipeline()
config = rs.config()
# 启用Stereo Module的深度流（D400系列默认就是Stereo Module输出）
config.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 30)
# 启用彩色流（用于坐标配准）
config.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
profile = pipeline.start(config)

# ② 获取Stereo Module的深度传感器参数（和Viewer一致）
depth_sensor = profile.get_device().first_depth_sensor()
depth_scale = depth_sensor.get_depth_scale()
print(f"Stereo Module深度标尺: {depth_scale:.6f} 米/单位")

# ③ 初始化SDK自带的colorizer（Viewer的彩色深度图就是用这个生成的）
colorizer = rs.colorizer()
# 设置colorizer参数和Viewer一致（可选，默认就是Viewer的JET色板）
colorizer.set_option(rs.option.color_scheme, 2)  # 2=JET色板（Viewer默认）
colorizer.set_option(rs.option.min_distance, 0.3) # 最小显示深度（和Viewer一致）
colorizer.set_option(rs.option.max_distance, 2.0) # 最大显示深度（和Viewer一致）

# ④ 深度帧对齐到彩色帧（确保坐标一一对应）
align_to = rs.stream.color
align = rs.align(align_to)

# ⑤ 获取彩色相机内参（用于坐标转换）
color_profile = profile.get_stream(rs.stream.color)
color_intrinsics_sdk = color_profile.as_video_stream_profile().get_intrinsics()
print(f"彩色相机内参：")
print(f"  分辨率：{color_intrinsics_sdk.width}×{color_intrinsics_sdk.height}")
print(f"  焦距：fx={color_intrinsics_sdk.fx:.3f}, fy={color_intrinsics_sdk.fy:.3f}")
print(f"  主点：ppx={color_intrinsics_sdk.ppx:.3f}, ppy={color_intrinsics_sdk.ppy:.3f}")

# -------------------------- 4. 核心函数：坐标转换（保留原逻辑） --------------------------
def depth2color_3d_point(depth_point_depth, R, t):
    """深度→彩色空间配准（和原代码一致）"""
    depth_point = np.array(depth_point_depth).reshape(3, 1)
    color_point = np.dot(R, depth_point) + t
    return color_point.flatten()

def get_3d_coordinate_mm(aligned_depth_frame, color_intrinsics_sdk, x, y):
    """
    从Stereo Module深度帧获取3D坐标（毫米），和Viewer同源数据
    """
    if x < 0 or x >= aligned_depth_frame.width or y < 0 or y >= aligned_depth_frame.height:
        return None

    # 1. 从Stereo Module深度帧获取原始深度值（米）
    depth_m = aligned_depth_frame.get_distance(x, y)
    if depth_m <= 0:
        return None

    # 2. SDK原生反投影：像素→深度相机坐标系3D点（米）
    depth_3d_m = rs.rs2_deproject_pixel_to_point(color_intrinsics_sdk, [x, y], depth_m)

    # 3. 深度→彩色空间配准
    color_3d_m = depth2color_3d_point(depth_3d_m, R_depth2color, t_depth2color)

    # 4. 转毫米
    color_3d_mm = [coord * 1000 for coord in color_3d_m]
    return tuple(color_3d_mm)

def transform_coordinates(coords):
    """手眼矩阵转换（和原代码一致）"""
    if coords is None:
        return None
    homo_coords = np.array([coords[0], coords[1], coords[2], 1.0], dtype=np.float64).reshape(4, 1)
    transformed_homo = np.dot(transform_matrix, homo_coords)
    return (transformed_homo[0][0], transformed_homo[1][0], transformed_homo[2][0])

# -------------------------- 5. 辅助函数：中文显示 --------------------------
def Show_ZHN(img, text, pos):
    """在图像上显示中文（解决OpenCV乱码）"""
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
        draw.text((pos[0], pos[1] + i * 15), line, font=font, fill=(0, 255, 0))
    img_cv = np.array(img_pil)
    return cv2.cvtColor(img_cv, cv2.COLOR_RGB2BGR)

# -------------------------- 6. 鼠标回调函数（修改为悬停触发） --------------------------
def mouse_callback(event, x, y, flags, param):
    global mouse_hover_info
    aligned_depth_frame = param["aligned_depth_frame"]

    # 鼠标移动/悬停时实时更新坐标（替代原来的点击触发）
    if event == cv2.EVENT_MOUSEMOVE:
        mouse_hover_info["x"] = x
        mouse_hover_info["y"] = y

        # 基于当前鼠标位置计算3D坐标
        color_3d_mm = get_3d_coordinate_mm(aligned_depth_frame, color_intrinsics_sdk, x, y)
        transformed_coords = transform_coordinates(color_3d_mm)

        mouse_hover_info["3d_coords"] = color_3d_mm
        mouse_hover_info["transformed_coords"] = transformed_coords

        # 可选：控制台实时打印（不需要可以注释掉）
        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        if transformed_coords:
            print(f"[{timestamp}] 鼠标位置({x},{y}) → 最终坐标: (X:{transformed_coords[0]:.1f}, Y:{transformed_coords[1]:.1f}, Z:{transformed_coords[2]:.1f})mm")

# -------------------------- 7. 主程序：显示Viewer同款深度图 + 鼠标悬停显示坐标 --------------------------
try:
    is_paused = False
    cv2.namedWindow("RealSense Viewer Stereo Module Depth Map", cv2.WINDOW_NORMAL)

    while True:
        key = cv2.waitKey(1) & 0xFF

        # 暂停/恢复
        if key == ord('r'):
            is_paused = not is_paused
            if is_paused:
                print("\n程序已暂停。按'r'恢复，按'q'退出。")
            else:
                print("\n程序已恢复。")

        # 退出
        if key == ord('q'):
            print("\n退出程序...")
            break

        # --- 获取Stereo Module原始数据（和Viewer一致） ---
        if not is_paused:
            # 等待帧（Stereo Module输出的深度帧+彩色帧）
            frames = pipeline.wait_for_frames()
            # 对齐深度帧到彩色帧
            aligned_frames = align.process(frames)
            aligned_depth_frame = aligned_frames.get_depth_frame()
            color_frame = aligned_frames.get_color_frame()

            if not aligned_depth_frame or not color_frame:
                continue

            # --- 生成Viewer同款彩色深度图 ---
            depth_color_frame = colorizer.colorize(aligned_depth_frame)
            depth_display_img = np.asanyarray(depth_color_frame.get_data())

            # 设置鼠标回调（实时传递最新的深度帧）
            cv2.setMouseCallback(
                "RealSense Viewer Stereo Module Depth Map",
                mouse_callback,
                param={"aligned_depth_frame": aligned_depth_frame}
            )

        # --- 绘制鼠标悬停信息（实时更新） ---
        if 'depth_display_img' in locals():
            # 绘制鼠标当前位置的红色圆点
            cv2.circle(depth_display_img, (mouse_hover_info["x"], mouse_hover_info["y"]), 3, (0, 0, 255), -1)

            # 显示坐标文本（实时更新）
            if mouse_hover_info["transformed_coords"]:
                text = (
                    f"像素坐标: ({mouse_hover_info['x']}, {mouse_hover_info['y']})\n"
                    f"最终3D坐标: X={mouse_hover_info['transformed_coords'][0]:.1f}mm\n"
                    f"Y={mouse_hover_info['transformed_coords'][1]:.1f}mm Z={mouse_hover_info['transformed_coords'][2]:.1f}mm"
                )
            else:
                text = f"像素坐标: ({mouse_hover_info['x']}, {mouse_hover_info['y']})\n无效深度值"

            # 文本位置适配（避免超出图像边界）
            text_x = mouse_hover_info["x"] + 10 if mouse_hover_info["x"] < 1000 else mouse_hover_info["x"] - 200
            text_y = mouse_hover_info["y"] - 20 if mouse_hover_info["y"] > 50 else mouse_hover_info["y"] + 20
            depth_display_img = Show_ZHN(depth_display_img, text, (text_x, text_y))

            # --- 显示状态文字 ---
            if is_paused:
                status_text = "状态：暂停（按'r'恢复）"
                cv2.putText(depth_display_img, status_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            else:
                status_text = "状态：运行（鼠标悬停查看3D坐标）"
                cv2.putText(depth_display_img, status_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

            # 显示和Viewer一致的深度图
            cv2.imshow("RealSense Viewer Stereo Module Depth Map", depth_display_img)

finally:
    # 停止pipeline，释放资源
    pipeline.stop()
    cv2.destroyAllWindows()
    print("程序已退出，资源已释放。")
