# ESPDet-Pico_DetectorDriver — ESP-DL ESPDet-Pico 检测驱动

由 [ESP-DL_ClassifierDriver](https://github.com/m1nglan/micro-part-sorter) 迁移的 ESPDet-Pico 检测驱动，结构、Model 加载、JPEG 解码与预处理代码全部沿用原驱动，仅将分类头替换为 ESPDet 检测头。
流水线：JPEG 解码 → ImagePreprocessor(letterbox + 归一化 + 量化) → ESP-DL 推理 → ESPDetPostProcessor(解码 + NMS)

**硬件**: ESP32-S3 (N16R8: 16MB Flash + 8MB Octal PSRAM)
**框架**: ESP-IDF v6.0.2 + ESP-DL v3.0.0 (managed_components)
**模型**: ESPDet-Pico 单类 `part`，INT8 量化 NHWC `[1x224x224x3]`
**产物来源**: `ESPDet-espdl/outputs/part_full/weights/part_full_224_224_esp32s3.espdl`

---

## 快速使用

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```

`main/main.cpp` 顶部有功能开关 `#define ENABLE_CAMERA_WEB`：

- `ENABLE_CAMERA_WEB 1`（默认）：启动 OV3660 摄像头 + 板端网页实时检测（见下节「摄像头实时检测网页」）
- `ENABLE_CAMERA_WEB 0`：只对 `t1.jpg` ~ `t4.jpg` 四张测试图依次推理，日志形如：

```
I (...) detectortest: t1.jpg => 12 detections
I (...) detectortest:   [0] category=0 score=0.9737 box=(113,114,158,128)
...
```

---

## 摄像头实时检测网页（ENABLE_CAMERA_WEB=1）

- 摄像头：OV3660（DVP，QVGA 320×240，RGB565→RGB888），驱动 `main/driver/camera_driver.c/.h` 与 PartClassifier 共用，esp32-camera 自动探测传感器并在日志打印 `Sensor: OV3660 (PID=0x3660)`
- 逻辑在独立文件 `main/camera_web.cpp`，不改动 `camera_driver.c/.h` 与 `detector_driver.*`
- 流程：摄像头取帧 → `DetectorDriver::infer_rgb()` → 板端在 RGB888 帧上画红框 → `dl::image::sw_encode_jpeg()` 编码 → HTTP 下发
- 网络：板子开 SoftAP，SSID `PartDetector`，密码 `12345678`，信道 1

用手机/电脑连接该热点后访问：

```
http://192.168.4.1/
```

页面用 canvas 轮询 `/frame.jpg` 显示带框画面，并轮询 `/stats` 显示检测数量/推理耗时和每个框的置信度标签；`/stats` 返回 JSON `{count,infer_ms,w,h,boxes:[{score,x1,y1,x2,y2}]}`。串口日志每帧输出 `frame N: X parts, infer Y ms, jpeg Z B`。

```bash
# 修改 ENABLE_CAMERA_WEB 后重新编译烧录
idf.py build
idf.py -p COMx flash monitor
```

> 串口默认 COM20（见 `.vscode/settings.json`）；本机 venv 调试可用 `ESPDet-espdl\.venv\Scripts\python.exe`。

测试图（来自 ESPDet-espdl 验证集）：

| 文件 | 原图 | 真实目标数 |
|------|------|-----------|
| t1.jpg | img_0035.jpg | 13 |
| t2.jpg | img_0226.jpg | 4 |
| t3.jpg | img_0242.jpg | 3 |
| t4.jpg | img_0287.jpg | 1 |

---

## 可视化板子输出

`draw_board_output.py` 解析板子串口或保存的 `idf.py monitor` 日志，把检测框画到 `main/t1.jpg`~`t4.jpg` 上并弹窗显示。用带 Pillow 与 pyserial 的 Python 运行（仓库里 `ESPDet-espdl\.venv\Scripts\python.exe` 已具备）：

```bash
# 方式 A：直接监听串口（板子复位跑完 t1~t4 后自动出图）
ESPDet-espdl\.venv\Scripts\python.exe draw_board_output.py --port COM9

# 方式 B：解析已保存的日志（- 表示从标准输入读）
ESPDet-espdl\.venv\Scripts\python.exe draw_board_output.py --log board.log

# 方式 C：交互式粘贴日志（从串口监视器复制整段日志粘贴进去）
ESPDet-espdl\.venv\Scripts\python.exe draw_board_output.py --paste
# 粘贴完成后按 Ctrl+Z 再回车（Linux/macOS 为 Ctrl+D）即可出图

# 只保存不显示 / 自定义输出路径或图片目录
ESPDet-espdl\.venv\Scripts\python.exe draw_board_output.py --log board.log --no-show --out result.png --images-dir main
```

- 板子日志中的框是原图像素坐标，脚本按图片名（`t1.jpg` 等）匹配本地图片
- 结果保存为 2 列网格 `board_output.png` 并弹窗显示；找不到的图片会跳过并给出警告
- 串口模式看到 `All tests complete.` 或按 Ctrl+C 结束；`--idle-timeout 5` 可在无新数据 5 秒后自动结束

---

## API 文档

### `detection_result_t`

```c
typedef struct {
    int category;     // 0 = part(零件)，单类模型
    float score;      // 置信度 (0.0 ~ 1.0)
    int x1, y1;       // 左上角 (原图像素坐标)
    int x2, y2;       // 右下角
} detection_result_t;
```

### `DetectorDriver`

| 方法 | 说明 |
|------|------|
| `DetectorDriver()` | 构造函数，不执行初始化 |
| `~DetectorDriver()` | 析构函数，释放 model/preprocessor/postprocessor |
| `esp_err_t init(score_thr=0.35f, nms_thr=0.45f)` | 加载 `model.espdl`（rodata）+ 创建 ImagePreprocessor + ESPDetPostProcessor |
| `infer(jpg_data, len)` | JPEG → 解码 → 预处理 → 推理 → 返回 `std::vector<detection_result_t>` |
| `infer_rgb(rgb_data, w, h)` | **RGB888** 摄像头直出 → 预处理 → 推理 |
| `set_score_threshold(thr)` | 修改置信度阈值 |
| `set_nms_threshold(thr)` | 修改 NMS IoU 阈值 |

---

## 工作原理

### 预处理（与 ESPDet 训练一致）

- `mean = {0, 0, 0}`, `std = {255, 255, 255}`（即像素 /255，归一化到 0~1）
- 启用 **letterbox**，填充色 `{114, 114, 114}`（YOLO 训练默认做法）
- 量化：`round(value / 2^exponent)`，输入 exponent = -7（scale = 1/128）

### 后处理

直接复用 ESP-DL 自带的 `dl::detect::ESPDetPostProcessor`：

- 三个输出尺度 stride 8/16/32，offset 4/8/16（anchor-free，中心点对齐）
- 输出张量：`box0/score0` (28×28)、`box1/score1` (14×14)、`box2/score2` (7×7)，INT8，score exponent=-2，box exponent=-4
- sigmoid 分数过滤 + 坐标还原（去 letterbox 边距 + 反缩放）+ NMS（top_k = 50）
- 默认 `score_thr=0.35`、`nms_thr=0.45`：与 PC 端验证一致；`top_k=50` 避免图中目标多于 10 个时被截断

---

## 项目文件

| 文件 | 说明 |
|------|------|
| `main/model.espdl` | ESPDet-Pico 模型（复制自 `ESPDet-espdl/outputs/part_full/weights/part_full_224_224_esp32s3.espdl`） |
| `main/model.info` / `model.json` | 模型结构参考（不嵌入固件） |
| `main/t1.jpg` ~ `t4.jpg` | 测试图片（验证集抽样） |
| `main/driver/detector_driver.hpp` | 驱动 API 声明 |
| `main/driver/detector_driver.cpp` | 驱动实现 |
| `main/driver/camera_driver.h/.c` | OV3660 摄像头驱动（RGB565→RGB888，复用 PartClassifier） |
| `main/camera_web.cpp` | 摄像头实时检测 + 板端 HTTP 网页（SoftAP + 画框 + JPEG） |
| `main/main.cpp` | 主程序（`ENABLE_CAMERA_WEB` 宏开关） |
| `main/CMakeLists.txt` | 组件构建配置（嵌入 jpg + model.espdl） |
| `main/idf_component.yml` | 组件依赖 |
| `partitions.csv` | 分区表（模型嵌入 app rodata） |
| `sdkconfig.defaults` | 默认配置（16MB Flash + 8MB Octal PSRAM） |

---

## 依赖

| 组件 | 版本 |
|------|------|
| ESP-IDF | ≥ 5.3（本项目使用 v6.0.2） |
| espressif/esp-dl | 3.0.0（managed_components） |
| espressif/esp32-camera | ^2.0（OV3660 驱动 + JPEG/传感器组件，管理组件） |
| espressif/esp_new_jpeg | ^1（esp-dl 间接依赖） |
| ESP-IDF 内置 | esp_wifi / esp_netif / esp_event / nvs_flash / esp_http_server / lwip |
