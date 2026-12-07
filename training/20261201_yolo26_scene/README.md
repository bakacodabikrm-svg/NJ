# 2026-12-01 X5 三类 YOLO26n 识别

使用右相机 `AY4J53100HG` 的四趟横移录像。绿树框覆盖图中可见的绿色赛具树体，芒果分别使用青果和黄果类别。训练集含 24 张场景帧和 72 张已有青果紧裁图。验证与测试各用一趟独立录像的 12 张完整画面。四趟均为相同室内赛具环境。

| 类别 ID | 类别 | 训练框数 | 验证框数 | 测试框数 | BPU 留出匹配数 |
|---:|---|---:|---:|---:|---:|
| 0 | 青芒果 | 87 | 3 | 5 | 5/5 |
| 1 | 黄色芒果 | 26 | 24 | 15 | 13/15 |
| 2 | 绿树 | 21 | 12 | 10 | 9/10 |

板端匹配条件为置信度 0.10、IoU ≥ 0.50。绿树多检出 1 框。标注与切分见 [annotations.json](annotations.json)，原图与帧号见 [sources.csv](dataset/sources.csv)，Ultralytics 数据入口为 [data.yaml](dataset/data.yaml)。

## 实机帧率

| 环节 | 实测帧率 | 说明 |
|---|---:|---|
| Gemini E 彩色流 | 29.72 FPS | 640×360 MJPEG，设备配置为 30 FPS |
| Gemini E 深度流 | 29.65 FPS | 640×480 深度，经 X5 配准输出 |
| X5 可用 RGB-D 帧对 | 29.72 对/秒 | 5 秒取样，RGB 与深度时标差最大 15.47 ms |
| ONNX FP32 CPU | 7.89 FPS | 288×160，三线程 |
| ONNX INT8 CPU | 10.77 FPS | 288×160，三线程 |
| Bayes-e BPU INT8 | 29.72 FPS | 288×160，真实右相机流，预热后 263 帧 |

BPU 版从预处理到检测框输出的中位耗时为 11.83 ms，P95 为 15.60 ms。相机时标到检测框完成的 P95 为 61.91 ms。启动常驻识别后同时采样 5 秒，RGB-D 配对为 29.53 对/秒，检测输出为 29.68 FPS。板端 HBRT 为 3.15.55.0，模型由 HBRT 3.15.54.0 工具链构建，本机加载时提示小版本差异。本机已完成连续采集测速和 12 张留出画面复核。

Gemini E 索引 1 现场枚举的最高档为 30 FPS。设备资料中 640×360 RGB 和 640×480 深度均最高 30 FPS。[Orbbec Gemini E 彩色规格](https://www.orbbec.com/staging/wp-content/uploads/2023/04/ORBBEC_Datasheet_Gemini-E.pdf#page=3) · [深度规格](https://www.orbbec.com/staging/wp-content/uploads/2023/04/ORBBEC_Datasheet_Gemini-E.pdf#page=2)

## 模型及板端入口

- [BPU 模型](scene_yolo26_bpu_20261201/yolo26n_scene_bayese_288x160_nv12.bin) 使用 OpenExplorer 1.2.6 和 24 张原始训练场景作量化标定。[量化配置](bpu/config.yaml) · [X5 实机日志](x5_bpu_evidence.json)
- [训练权重](yolo26n_scene/weights/best.pt) 基于 Ultralytics YOLO26n 官方初始权重训练。[初始权重和官方校验](https://huggingface.co/Ultralytics/YOLO26/blob/main/yolo26n.pt)
- [现场检测画面](x5_live.jpg) 由 X5 识别服务输出。板端目录为 `~/projects/mango_robot/scene_yolo26_bpu_20261201/`。
- X5 用户服务 `mango-scene-yolo26.service` 使用已有相机共享帧。逐帧检测框和滚动帧率输出到 `/dev/shm/mango_scene_yolo26/latest.json`。带框 JPEG 约每 0.25 秒更新一次。

在 X5 上查看服务和最新输出。

```sh
systemctl --user status mango-scene-yolo26.service
cat /dev/shm/mango_scene_yolo26/latest.json
```

从板端手动重开时，进入模型目录并运行下面的命令。

```sh
cd ~/projects/mango_robot/scene_yolo26_bpu_20261201
python3 -B scene_yolo26_x5.py yolo26n_scene_bayese_288x160_nv12.bin --confidence .10
```
