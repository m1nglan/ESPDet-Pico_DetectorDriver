/**
 * @file detector_driver.cpp
 * @brief ESPDet-Pico 零件检测模型驱动 — 实现
 *
 * 预处理：ImagePreprocessor(mean={0,0,0}, std={255,255,255}, letterbox bg={114,114,114})
 * 后处理：ESPDetPostProcessor(strides 8/16/32, offsets 4/8/16, score_thr, nms_thr, top_k=50)
 *         —— 直接复用 ESP-DL 自带实现（与上游 esp-detection 官方模板一致）
 */

#include "detector_driver.hpp"
#include "dl_detect_espdet_postprocessor.hpp"
#include "dl_image_jpeg.hpp"
#include "dl_image_preprocessor.hpp"
#include "dl_model_base.hpp"
#include "dl_tensor_base.hpp"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include <new>

static const char *TAG = "detector";
extern const uint8_t model_espdl[] asm("_binary_model_espdl_start");

// TOP_K 必须大于单张图中的目标数：ESPDetPostProcessor 在 NMS 后只保留前 top_k 个框
static constexpr int TOP_K = 50;

DetectorDriver::DetectorDriver()
    : m_model(nullptr), m_preprocessor(nullptr), m_postprocessor(nullptr), m_initialized(false) {}

DetectorDriver::~DetectorDriver()
{
    if (m_postprocessor) delete static_cast<dl::detect::ESPDetPostProcessor *>(m_postprocessor);
    if (m_preprocessor)  delete static_cast<dl::image::ImagePreprocessor *>(m_preprocessor);
    if (m_model)         delete static_cast<dl::Model *>(m_model);
}

esp_err_t DetectorDriver::init(float score_thr, float nms_thr)
{
    if (m_initialized) return ESP_OK;

    // 从 rodata 加载模型
    dl::Model *model = new (std::nothrow) dl::Model(
        (const char *)model_espdl, fbs::MODEL_LOCATION_IN_FLASH_RODATA,
        0, dl::MEMORY_MANAGER_GREEDY, nullptr, true);
    if (!model) { ESP_LOGE(TAG, "Failed to create model"); return ESP_FAIL; }
    model->minimize();
    m_model = model;

    // 创建 ImagePreprocessor：ESPDet 训练时像素 /255，并启用 letterbox (bg=114)
    dl::TensorBase *input = model->get_input();
    if (!input) { ESP_LOGE(TAG, "No input tensor"); delete model; m_model = nullptr; return ESP_FAIL; }

    dl::image::ImagePreprocessor *pp = new (std::nothrow) dl::image::ImagePreprocessor(
        model, {0.0f, 0.0f, 0.0f}, {255.0f, 255.0f, 255.0f});
    if (!pp) { ESP_LOGE(TAG, "Failed to create preprocessor"); delete model; m_model = nullptr; return ESP_FAIL; }
    pp->enable_letterbox({114, 114, 114});
    m_preprocessor = pp;

    // 创建 ESPDetPostProcessor：三个输出尺度 stride 8/16/32，offset 4/8/16
    dl::detect::ESPDetPostProcessor *post = new (std::nothrow) dl::detect::ESPDetPostProcessor(
        model, pp, score_thr, nms_thr, TOP_K,
        {{8, 8, 4, 4}, {16, 16, 8, 8}, {32, 32, 16, 16}});
    if (!post) { ESP_LOGE(TAG, "Failed to create postprocessor"); delete pp; m_preprocessor = nullptr;
                 delete model; m_model = nullptr; return ESP_FAIL; }
    m_postprocessor = post;

    m_initialized = true;
    ESP_LOGI(TAG, "Detector initialized");
    return ESP_OK;
}

void DetectorDriver::set_score_threshold(float thr)
{
    if (m_postprocessor) static_cast<dl::detect::ESPDetPostProcessor *>(m_postprocessor)->set_score_thr(thr);
}

void DetectorDriver::set_nms_threshold(float thr)
{
    if (m_postprocessor) static_cast<dl::detect::ESPDetPostProcessor *>(m_postprocessor)->set_nms_thr(thr);
}

void DetectorDriver::collect_results(int width, int height, std::vector<detection_result_t> &out)
{
    auto *post = static_cast<dl::detect::ESPDetPostProcessor *>(m_postprocessor);
    post->clear_result();
    post->postprocess();
    std::list<dl::detect::result_t> &list = post->get_result(width, height);
    for (const dl::detect::result_t &res : list) {
        detection_result_t d = {};
        d.category = res.category;
        d.score = res.score;
        if (res.box.size() >= 4) { d.x1 = res.box[0]; d.y1 = res.box[1]; d.x2 = res.box[2]; d.y2 = res.box[3]; }
        out.push_back(d);
    }
}

std::vector<detection_result_t> DetectorDriver::infer(const uint8_t *jpg_data, size_t jpg_len)
{
    std::vector<detection_result_t> results;
    if (!m_initialized || !m_model) return results;
    dl::Model *model = static_cast<dl::Model *>(m_model);

    // 1. JPEG 解码
    dl::image::img_t img = dl::image::sw_decode_jpeg(
        {.data = (void *)jpg_data, .data_len = jpg_len}, dl::image::DL_IMAGE_PIX_TYPE_RGB888);
    if (!img.data) { ESP_LOGE(TAG, "JPEG decode failed"); return results; }

    // 2. 预处理：letterbox + 归一化 + 量化
    int width = img.width, height = img.height;
    static_cast<dl::image::ImagePreprocessor *>(m_preprocessor)->preprocess(img);
    heap_caps_free(img.data);

    // 3. 推理 + 后处理
    model->run();
    collect_results(width, height, results);
    return results;
}

std::vector<detection_result_t> DetectorDriver::infer_rgb(const uint8_t *rgb_data, int width, int height)
{
    std::vector<detection_result_t> results;
    if (!m_initialized || !m_model) return results;
    dl::Model *model = static_cast<dl::Model *>(m_model);

    dl::image::img_t img = {
        .data = (void *)rgb_data,
        .width = (uint16_t)width,
        .height = (uint16_t)height,
        .pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB888
    };
    static_cast<dl::image::ImagePreprocessor *>(m_preprocessor)->preprocess(img);
    model->run();
    collect_results(width, height, results);
    return results;
}
