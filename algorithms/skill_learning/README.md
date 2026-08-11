# Student-t ProMP（完整周期直接融合对照版）

本项目用于检验“不进行提/插阶段拆分”时的学习效果。它直接在单位幅度、
单位周期的完整轨迹上构造 Student-t 合格手法先验，完成阈值校准、测试集
筛选和分层 ProMP 学习。数据放在项目内的 `dataset` 目录，结果输出到
`outputs`。

```text
01prior
→ 51点直接相位表示（首尾固定0，中间49点）
→ 多元Student-t合格手法先验

02qualified
→ Student-t对数似然
→ 校准质量接受阈值

03test
→ 测试筛选
→ 所有通过周期直接进入完整周期分层ProMP
→ 弱约束采样与95%经验预测带
```

## 与原项目的关键差异

- 不寻找峰值；
- 不拆分上升/下降阶段；
- 不单独归一化两个阶段；
- 不学习转折比例；
- 直接使用完整周期的49个内部相位点建立分层ProMP；
- 生成时不施加分阶段单调约束。

完整周期分层模型为：

```text
w[e,r] = μ + u[e] + v[e,r]
Σ = Σ_between + Σ_within
```

其中群体均值按通过周期等权。每条随机样本只施加三项弱约束：

1. 完整周期首尾固定为0；
2. 深度限制在[0,1]；
3. 峰值重新归一化为1。

这套弱约束不会通过峰值位置隐式恢复阶段拆分，因此适合与原项目进行公平对照。

## 安装环境

```powershell
conda create -n machine_learning python=3.11 -y
conda activate machine_learning
pip install -r requirements.txt
```

Python 3.11 及以上版本原生支持 TOML；若使用 Python 3.10，依赖中的
`tomli` 会作为兼容解析器使用。

## 准备数据

每种手法需要按以下目录组织：

```text
dataset/TCBF/
├── 01prior/       # 人工确认的合格周期，用于构造 Student-t 先验
├── 02qualified/   # 合格校准集，用于确定接受阈值
└── 03test/        # 独立测试集，筛选通过后用于分层 ProMP
```

三个集合均可继续按专家建立子目录。每个 CSV 至少包含
`normalized_phase` 和 `normalized_depth` 两列；可选列包括 `source`、
`cycle_id`、`original_duration_s`、`aligned_duration_s`、
`original_amplitude` 和 `rise_ratio`。示例：

```csv
normalized_phase,normalized_depth,source,cycle_id
0.00,0.00,expert_01,cycle_001
0.02,0.08,expert_01,cycle_001
1.00,0.00,expert_01,cycle_001
```

## 运行

```powershell
conda activate machine_learning
cd "<仓库路径>"
python student_t_promp_pipeline.py --config pipeline_config_TCXF.toml
```

PBPX 使用 `pipeline_config.toml`，TCBF 使用
`pipeline_config_TCBF.toml`，TCXF 使用 `pipeline_config_TCXF.toml`。
不传 `--config` 时默认执行 PBPX 配置。

## 主要输出

```text
outputs/手法/
├── 00_audit/
├── 01_student_t_prior/
├── 02_calibration/
├── 03_test_screening/
└── 04_hierarchical_promp/
    ├── population_promp_trajectory.csv
    ├── hierarchical_promp_distribution.npz
    ├── hierarchical_promp_distribution.png
    ├── promp_generated_samples.png
    └── full_cycle_promp_components.png
```

`population_promp_trajectory.csv`包含完整周期群体均值、标准差和95%预测上下界。
