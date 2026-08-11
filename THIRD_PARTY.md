# 第三方组件说明

完整硬件构建会使用以下组件。除非目录中明确保留了授权文本，否则其 SDK、二进制文件、模型权重和源代码不随本仓库分发。

| 组件 | 用途 | 获取方式 |
|---|---|---|
| Qt 5.14.2 | 上位机 GUI、网络与线程 | Qt 官方渠道 |
| Universal Robots 接口 | UR 状态通信与运动控制 | Universal Robots 文档/控制器 |
| Maxon EPOS Command Library | 末端电机控制 | Maxon 官方 SDK |
| NI-DAQmx / ATI 工具 | 六维力传感器采集与标定 | NI 与 ATI 官方渠道 |
| Intel RealSense SDK | RGB-D 相机采集 | Intel RealSense 官方仓库 |
| QCustomPlot | 实时轨迹绘图 | qcustomplot.com；注意 GPL/商业授权条款 |
| OpenCV | 视觉处理与手眼标定 | OpenCV 官方发行版 |
| Eigen | 矩阵运算 | Eigen 官方发行版 |
| nlohmann/json | JSON 解析 | nlohmann/json 官方仓库 |
| dlib 68 点模型 | 人脸关键点 | 模型原始发布渠道及其授权条款 |

重新分发或商业使用前，请核对各组件的最新许可证和厂商协议。
