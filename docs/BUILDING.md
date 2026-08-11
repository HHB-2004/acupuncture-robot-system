# 构建说明

该项目依赖真实硬件和厂商 SDK，不提供一键式无硬件构建。公开仓库不分发第三方二进制文件；请从各厂商官方渠道安装依赖。

## 综合控制上位机

推荐环境：Windows 10/11 x64、Qt 5.14.2 + MSVC 2017 x64、RealSense SDK 2.x、Maxon EPOS Command Library、NI-DAQmx/ATI SDK、Eigen 3.4、QCustomPlot，以及 Python 视觉依赖。

构建前设置：

```powershell
$env:EPOS_SDK_DIR = "D:\SDK\EPOS\lib\x64"
$env:NIDAQMX_SDK_DIR = "D:\SDK\NI-DAQmx"
$env:REALSENSE2_ROOT = "D:\SDK\RealSense2"
$env:EIGEN3_ROOT = "D:\SDK\eigen-3.4.0"
$env:QCUSTOMPLOT_ROOT = "D:\SDK\qcustomplot"
$env:ACUPOINT_PYTHON = "D:\envs\face_acupoint\python.exe"
$env:ACUPOINT_MODEL_PATH = "D:\models\shape_predictor_68_face_landmarks.dat"
$env:ATI_CALIBRATION_FILE = "D:\device-config\ati.cal"
```

使用 Qt Creator 打开 `src/control_station/AcupucntureRobot.pro`。

UR 控制器地址应由运行环境配置。源码中的默认私网地址仅用于实验室设备初始化，不应直接用于未知网络。

## 末端电机测试程序

设置 `EPOS_SDK_DIR` 和 `QCUSTOMPLOT_ROOT` 后，用 Qt Creator 打开 `tools/manipulation_test/AcupunctureManipulationQtTest.pro`。首次实机测试请卸针、空载、降低速度与加速度，并验证正负限位方向和急停。

## 手眼标定

依赖 OpenCV、Eigen3 和 nlohmann/json：

```powershell
cd tools/hand_eye_calibration
cmake -S . -B build -DOpenCV_DIR="<OpenCVConfig.cmake 所在目录>"
cmake --build build --config Release
```

默认从当前目录读取 `cal_pic_new_coordinate`，结果写入 `result_pic` 和 `hand_eye_calibration_result.yaml`。也可把数据根目录作为第一个命令行参数传入。
