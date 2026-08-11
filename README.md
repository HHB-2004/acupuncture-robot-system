# Acupuncture Robot System

面向机器人辅助针灸研究的实验原型，集成 UR 机械臂控制、穴位视觉定位、末端针刺机构、专家手法学习、手眼标定与运动跟踪验证。

> **知识产权声明：** 本项目所展示的相关源代码、图像、视频、算法与技术资料，其知识产权归**中国科学院深圳先进技术研究院认知与交互技术研究中心**所有。本仓库经授权仅用于个人求职与技术成果展示，不授予任何开源许可。详见 [NOTICE.md](NOTICE.md)。

> 本仓库用于技术展示与研究复现，不构成医疗器械或临床诊疗方案。所有实机实验均应在卸针、限位有效、急停可用并由专业人员监管的条件下进行。

![系统工作流程](docs/images/system-workflow.png)

## 系统展示

| 硬件实验平台 | 综合控制软件 |
|---|---|
| ![针灸机器人硬件系统](docs/portfolio/hardware-system.jpg) | ![针灸机器人软件系统](docs/portfolio/software-interface.jpg) |

硬件平台由 UR 协作机械臂、RealSense 深度相机、自研针刺末端及仿真人体模型组成；Qt 上位机集成设备连接、穴位选择、三维定位、机器人位姿、针刺参数与力反馈显示。

## 项目亮点

- 通过 Qt/C++ 上位机统一调度 UR 机械臂、末端 EPOS 电机、ATI 力传感器与 Intel RealSense 相机。
- 基于人脸关键点与深度信息完成面部穴位识别和三维定位。
- 设计兼顾提插和捻转动作的末端执行机构，并实现位置、速度、电流和限位状态监测。
- 从多位专家的规范化轨迹中构建 Student-t 合格手法先验，并使用分层 ProMP 学习群体分布。
- 提供眼在手外手眼标定工具，以及独立的电机轨迹跟踪测试程序。

## 系统组成

```mermaid
flowchart LR
    A["医生选择穴位与参数"] --> B["RealSense 视觉感知"]
    B --> C["面部穴位识别与三维定位"]
    C --> D["UR 机械臂运动规划"]
    E["专家手法数据"] --> F["Student-t 筛选与分层 ProMP"]
    F --> G["目标针刺轨迹"]
    D --> H["末端针刺机构"]
    G --> H
    H --> I["位置/速度/电流/力反馈"]
    I --> J["安全限位与执行评估"]
```

| 目录 | 内容 | 主要技术 |
|---|---|---|
| `src/control_station` | 综合控制上位机 | C++、Qt、UR TCP、EPOS、ATI、RealSense |
| `src/face_acupoint` | 穴位识别与深度对齐实验 | Python、OpenCV、dlib、RealSense |
| `algorithms/skill_learning` | 专家手法学习 | Student-t、分层 ProMP、NumPy、SciPy |
| `tools/manipulation_test` | 末端电机手法跟踪 Demo | Qt、EPOS、QCustomPlot |
| `tools/hand_eye_calibration` | 眼在手外手眼标定 | C++17、OpenCV、Eigen |
| `data/experiments` | 匿名化的代表性执行日志 | CSV |

## 实验结果

独立电机测试记录目标位置、实际位置、速度、电流、故障和数字限位输入。以下统计取自三类代表性执行日志：

| 手法 | 采样数 | 执行时长 | 平均绝对误差 | RMSE | 最大绝对误差 | 故障采样 |
|---|---:|---:|---:|---:|---:|---:|
| 平补平泻 | 261 | 14.28 s | 0.04 mm | 0.06 mm | 0.16 mm | 0 |
| 提插补法 | 286 | 14.33 s | 0.03 mm | 0.06 mm | 0.35 mm | 0 |
| 提插泻法 | 265 | 21.18 s | 0.06 mm | 0.12 mm | 0.57 mm | 0 |

这些结果来自特定实验平台，仅用于说明控制与记录流程，不代表临床性能。

## 视觉定位与机构设计

| 穴位定位实验 | 末端执行机构 |
|---|---|
| ![穴位定位](docs/images/acupoint-localization.png) | ![末端执行机构](docs/images/end-effector.png) |

| 人脸关键点与穴位识别 | 仿真模型上的定位精度验证 |
|---|---|
| ![人脸关键点与穴位识别](docs/portfolio/acupoint-recognition.png) | ![穴位定位精度验证](docs/portfolio/localization-accuracy.png) |

手眼标定采用眼在手外配置，通过标定板角点、PnP 和机械臂末端多姿态数据估计相机坐标系到基座坐标系的变换。

![手眼标定结果](docs/images/hand-eye-calibration.png)

## 专家手法学习

`algorithms/skill_learning` 将完整周期重采样为 51 个相位点，不拆分提/插阶段：

![专家手法学习流程](docs/portfolio/skill-learning-pipeline.png)

1. 使用人工确认的合格周期构造多元 Student-t 先验；
2. 使用独立校准集确定似然接受阈值；
3. 筛选测试周期并建立专家间与专家内两层协方差；
4. 生成群体平均轨迹、95% 预测区间和受约束样本。

```powershell
cd algorithms/skill_learning
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
python student_t_promp_pipeline.py --config pipeline_config_TCXF.toml
```

原始专家数据因隐私和研究数据管理要求不随公开仓库发布，目录格式见 `algorithms/skill_learning/dataset/README.md`。

| 平补平泻 | 提插补法 | 提插泻法 |
|---|---|---|
| ![平补平泻学习结果](docs/portfolio/pbpx-learning.png) | ![提插补法学习结果](docs/portfolio/tcbf-learning.png) | ![提插泻法学习结果](docs/portfolio/tcxf-learning.png) |

## 构建与硬件依赖

完整上位机需要 Qt 5.14.2、UR 控制器、Maxon EPOS SDK、NI-DAQmx/ATI SDK、Intel RealSense SDK、OpenCV、Eigen、QCustomPlot 和 dlib 68 点模型。厂商二进制、模型权重和设备专属标定文件不包含在仓库中。

详细环境变量和构建方式见 [docs/BUILDING.md](docs/BUILDING.md)，第三方组件及授权边界见 [THIRD_PARTY.md](THIRD_PARTY.md)。

## Demo 视频

以下三段为压缩后的代表性演示。点击链接可在 GitHub 中查看或下载视频：

| 手法 | 演示视频 |
|---|---|
| 平补平泻（PBPX） | [▶ PBPX-4-60](docs/demos/pbpx-4-60.mp4) |
| 提插补法（TCBF） | [▶ TCBF-4-60](docs/demos/tcbf-4-60.mp4) |
| 提插泻法（TCXF） | [▶ TCXF-4-60](docs/demos/tcxf-4-60.mp4) |

本地完整实机 Demo 时长约 3 分 53 秒、体积约 349 MiB，因此未直接纳入 Git 历史。

## 仓库说明

- 公开仓库只保留适合技术审阅的源码、匿名日志和展示素材。
- 原始实验数据、人员信息、模型权重、厂商 SDK、压缩包和构建产物均被排除。
- 项目代码公开前仍需确认学校、实验室、导师、公司及合作者的知识产权和发布许可。
