# 数据目录

原始专家轨迹默认不随代码仓库发布。请按以下结构放入数据：

```text
dataset/
├── PBPX/
│   ├── 01prior/<expert>/*.csv
│   ├── 02qualified/<expert>/*.csv
│   └── 03test/<expert>/*.csv
├── TCBF/
│   ├── 01prior/<expert>/*.csv
│   ├── 02qualified/<expert>/*.csv
│   └── 03test/<expert>/*.csv
└── TCXF/
    ├── 01prior/<expert>/*.csv
    ├── 02qualified/<expert>/*.csv
    └── 03test/<expert>/*.csv
```

每个 CSV 至少需要两列：

- `normalized_phase`：单位周期相位，程序会重新映射到 `[0, 1]`；
- `normalized_depth`：单位幅度轨迹，程序可按配置再次归一化。

专家名默认取 CSV 所在父目录名，也可以通过 CSV 的 `source` 列指定。
