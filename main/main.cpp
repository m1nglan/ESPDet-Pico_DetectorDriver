/**
 * @file main.cpp
 * @brief ESPDet-Pico 零件检测测试主程序
 *
 * 功能：
 *   1. 初始化零件检测模型 (DetectorDriver)
 *   2. 对 t1.jpg ~ t4.jpg 分别推理并输出检测框/分数
 *
 * 硬件平台：ESP32-S3 (N16R8: 16MB Flash + 8MB Octal PSRAM)
 * 框架：     ESP-DL (esp-dl) + ESP-IDF v6.0.2
 * 模型：     ESPDet-Pico INT8, 输入 [1x224x224x3] NHWC, 单类 part
 */

#include <stdio.h>
#include <vector>
#include "esp_log.h"
#include "driver/detector_driver.hpp"

/* 功能开关：
 *   1 = 摄像头实时检测 + 板端网页（camera_web.cpp，SoftAP PartDetector / 12345678）
 *   0 = 只跑 t1~t4 静态图片测试（无需摄像头）
 */
#define ENABLE_CAMERA_WEB 1

#if ENABLE_CAMERA_WEB
extern "C" void camera_web_start(void);
#endif

static const char *TAG = "detectortest";

/*
 * JPG 图片通过 CMakeLists.txt 中的 target_add_aligned_binary_data()
 * 嵌入到固件的 .rodata 段。
 * 例如 t1.jpg → _binary_t1_jpg_start / _binary_t1_jpg_end
 */
extern const uint8_t t1_jpg_start[] asm("_binary_t1_jpg_start");
extern const uint8_t t1_jpg_end[]   asm("_binary_t1_jpg_end");
extern const uint8_t t2_jpg_start[] asm("_binary_t2_jpg_start");
extern const uint8_t t2_jpg_end[]   asm("_binary_t2_jpg_end");
extern const uint8_t t3_jpg_start[] asm("_binary_t3_jpg_start");
extern const uint8_t t3_jpg_end[]   asm("_binary_t3_jpg_end");
extern const uint8_t t4_jpg_start[] asm("_binary_t4_jpg_start");
extern const uint8_t t4_jpg_end[]   asm("_binary_t4_jpg_end");

#if !ENABLE_CAMERA_WEB
static void run_one(DetectorDriver &driver, const char *name, const uint8_t *start, const uint8_t *end)
{
    size_t len = (size_t)(end - start);
    std::vector<detection_result_t> res = driver.infer(start, len);
    ESP_LOGI(TAG, "%s => %d detections", name, (int)res.size());
    for (size_t i = 0; i < res.size(); i++) {
        const detection_result_t &d = res[i];
        ESP_LOGI(TAG, "  [%d] category=%d score=%.4f box=(%d,%d,%d,%d)",
                 (int)i, d.category, d.score, d.x1, d.y1, d.x2, d.y2);
    }
}
#endif

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "ESP-DL Model Test: ESPDet-Pico part detector");

#if ENABLE_CAMERA_WEB
    ESP_LOGI(TAG, "ENABLE_CAMERA_WEB=1 -> camera live detection + web UI");
    camera_web_start();
#else
    DetectorDriver driver;
    esp_err_t ret = driver.init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize detector driver");
        return;
    }

    run_one(driver, "t1.jpg", t1_jpg_start, t1_jpg_end);
    run_one(driver, "t2.jpg", t2_jpg_start, t2_jpg_end);
    run_one(driver, "t3.jpg", t3_jpg_start, t3_jpg_end);
    run_one(driver, "t4.jpg", t4_jpg_start, t4_jpg_end);

    ESP_LOGI(TAG, "All tests complete.");
#endif
}
