# 面部穴位定位实验

该目录保留 RGB-D 面部关键点、深度对齐和穴位位置实验脚本。运行环境需要 Intel RealSense 相机，以及单独下载的 dlib 68 点人脸关键点模型。

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
$env:ACUPOINT_MODEL_PATH = "D:\models\shape_predictor_68_face_landmarks.dat"
python acu_test3.py
```

不同脚本对应项目迭代过程中的实验版本。模型权重、人物图像和原始实验数据不随公开仓库发布。
