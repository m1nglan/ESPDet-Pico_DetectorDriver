/**
 * @file detector_driver.hpp
 * @brief ESPDet-Pico 零件检测模型驱动 — 头文件
 *
 * 模型：ESPDet-Pico (ESP32-S3, INT8, 输入 [1x224x224x3], 单类 part)
 * 流水线：JPEG 解码 → ImagePreprocessor(letterbox + 归一化 + 量化)
 *         → ESP-DL 推理 → ESPDetPostProcessor(解码 + NMS)
 *
 * 使用方式：
 * @code{.cpp}
 *   DetectorDriver driver;
 *   driver.init();
 *   std::vector<detection_result_t> res = driver.infer(jpeg_data, jpeg_len);
 *   // res[i].category == 0 (part), res[i].score, res[i].x1/y1/x2/y2
 * @endcode
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>
#include "esp_err.h"

/**
 * @brief 单个检测框结果
 */
typedef struct {
    int category;     /**< 类别: 0=part(零件)，单类模型 */
    float score;      /**< 置信度 (0.0 ~ 1.0) */
    int x1;           /**< 左上角 x */
    int y1;           /**< 左上角 y */
    int x2;           /**< 右下角 x */
    int y2;           /**< 右下角 y */
} detection_result_t;

/**
 * @brief 基于 ESP-DL 的 ESPDet 检测驱动类
 */
class DetectorDriver {
public:
    DetectorDriver();
    ~DetectorDriver();

    /**
     * @brief 初始化：加载模型 + 创建 ImagePreprocessor + ESPDetPostProcessor
     * @param score_thr 置信度阈值，默认 0.35
     * @param nms_thr   NMS IoU 阈值，默认 0.45（与 PC 端验证一致）
     * @return ESP_OK 成功，ESP_FAIL 失败
     */
    esp_err_t init(float score_thr = 0.35f, float nms_thr = 0.45f);

    /**
     * @brief 对 JPEG 图像检测
     * @param jpg_data JPEG 文件数据
     * @param jpg_len  JPEG 数据长度
     */
    std::vector<detection_result_t> infer(const uint8_t *jpg_data, size_t jpg_len);

    /**
     * @brief 从 raw RGB888 数据检测（适合摄像头直出）
     * @param rgb_data RGB888 像素数据 HWC 布局，每像素 R0 G0 B0 ...
     * @param width    图片宽度（像素）
     * @param height   图片高度（像素）
     */
    std::vector<detection_result_t> infer_rgb(const uint8_t *rgb_data, int width, int height);

    /** @brief 修改置信度阈值 */
    void set_score_threshold(float thr);

    /** @brief 修改 NMS IoU 阈值 */
    void set_nms_threshold(float thr);

private:
    void collect_results(int width, int height, std::vector<detection_result_t> &out);

    void *m_model;          /*!< dl::Model */
    void *m_preprocessor;   /*!< dl::image::ImagePreprocessor */
    void *m_postprocessor;  /*!< dl::detect::ESPDetPostProcessor */
    bool  m_initialized;
};
