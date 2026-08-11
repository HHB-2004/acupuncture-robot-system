# 匿名实验数据

`experiments` 包含三类代表性电机执行日志：

- `pbpx_tracking.csv`：平补平泻；
- `tcbf_tracking.csv`：提插补法；
- `tcxf_tracking.csv`：提插泻法。

字段包括目标/实际位置、跟踪误差、速度、电流、故障状态和限位输入。日志不包含专家姓名、患者信息或设备账号。

原始专家轨迹不随公开仓库发布。用于实时执行的匿名群体模型位于 `tools/manipulation_test/models`。
