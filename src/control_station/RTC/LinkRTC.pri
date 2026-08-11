QT      += network

INCLUDEPATH += $$PWD
INCLUDEPATH += $$PWD/ur5

SOURCES += \
        $$PWD/ur5/chandleservethread.cpp \
        $$PWD/ur5/crealtimecommunication.cpp

# chandleservethread

#这段这段代码是一个用于处理机器人状态数据的 Qt 线程类实现，主要功能是解析从机器人控制器接收的二进制状态
 #数据包，并将其转换为可读的机器人状态信息。以下是代码的主要组成和功能：

#1. 核心类与功能
#CHandleServeThread：继承自QThread，作为后台线程处理机器人状态数据的解析，避免阻塞主线程。
#CRobotStateRT：用于存储机器人的各种状态数据（如关节位置、速度、温度、电压等）的结构体。

#2. 主要功能解析
#数据解析：从机器人控制器接收二进制数据包（通过tramsmitData传入），将其转换为十六进制字符串后，按固定
 #格式解析为具体的机器人状态参数（如关节位置、速度、温度等）。
#线程安全：使用QMutex保证多线程环境下数据访问的安全性。
#字节转换：通过__BytesTransToBinary等私有方法，将 8 字节的二进制数据转换为双精度浮点数（符合 IEEE
 #754 标准），用于还原机器人状态的数值。

#3. 关键数据解析流程
#数据传入：通过tramsmitData方法接收二进制数据包QByteArray。
#格式转换：将二进制数据转换为十六进制字符串，便于按字节解析。
#参数提取：根据预定义的宏（如TIME、Q_TARGET1等）确定各状态参数在数据包中的偏移位置，提取对应字节并转换为数值。
#存储状态：解析后的数值存入CRobotStateRT对象，供外部通过GetState方法获取。


# crealtimecommunication

# 实现了一个实时通信类 CRealtimeCommunication，主要用于与机器人进行实时交互，包含机器人运动控制、状态检测、
 #坐标转换等功能。

#1. 头文件 crealtimecommunication.h
#定义了核心类和数据类型，主要包括：
#数据类型定义
#自定义类型：matUR（3x3 矩阵）、sixUR（6 元素数组，存储机器人位姿）、quatUR（四元数）、vec3UR（坐标点向量）、
 #vec1UR（标量向量）等，用于表示机器人的位姿、姿态和运动参数。
#辅助类：
#Coordinate：存储 3 维坐标（x, y, z），支持数组访问操作。
#Coordinate6：存储 6 维位姿（x, y, z, rx, ry, rz），支持数组访问。
#vec6UR：存储一系列 6 维位姿，包含位置和姿态的向量容器。
#核心类 CRealtimeCommunication
#声明了与机器人通信的核心方法，包括运动控制、状态检测、坐标转换等。
#成员变量：命令队列（m_CommandQueue）、当前位置（m_currentPos）、当前姿态（m_currentRad）、线程句柄（m_threadHandleData）等。
#核心接口：运动控制（moveJ/moveL 等）、状态检测（IsStop/IsPosAchieve 等）、坐标转换（convertMatUR/convertRadUR 等）。

#2. 实现文件 crealtimecommunication.cpp
#实现了 CRealtimeCommunication 类的所有方法，主要功能如下：
#命令队列管理
#initialCommandQueue：初始化命令队列，构建基础函数框架（如 def f():）。
#addCommandtoQueue：向队列添加指令，确保指令以换行符结尾。
#getCommandQueue：获取当前命令队列的字符串（用于发送给机器人）。
#机器人运动控制
#关节空间运动：moveJ（关节线性运动）、servoJ（关节伺服运动）、speedJ（关节速度模式）。
#工具空间运动：moveL（工具线性运动）、moveP（点到点运动）、servoC（工具伺服运动）、speedL（工具速度模式）。
#特殊运动：moveCircle（圆形轨迹运动）、moveDiscrete（离散点序列运动）。
#状态检测与反馈
#IsStop：检测机器人是否停止（通过关节速度判断）。
#IsPosAchieve/IsRadAchieve：检测机器人是否到达目标位置 / 姿态。
#GetCurrentPos/GetCurrentRad：获取机器人当前位置和姿态。
#坐标转换
#提供矩阵（matUR）、轴角（Rad）、四元数（quatUR）之间的转换方法（convertMatUR/convertRadUR/convertQuatUR），用于姿态计算。
#辅助功能
#机器人控制：stopJ/stopL（停止运动）、halt（紧急停止）、freeDrive（示教模式）、powerDown（关机）。
#工具设置：toolRegister（注册工具坐标）、clearRegister（清除工具坐标）。
