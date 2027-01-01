/**
 * @file camera_web.cpp
 * @brief 摄像头实时检测 + 板端 HTTP 网页显示（ESPDet-Pico）
 *
 * 流程：摄像头取帧（QVGA RGB888）→ DetectorDriver::infer_rgb()
 *       → 在 RGB888 帧上画红框 → JPEG 编码 → HTTP /frame.jpg
 * 页面：/ 返回 HTML（canvas 轮询 /frame.jpg 与 /stats），手机/电脑浏览器打开即可。
 *
 * 网络：ESP32-S3 开 SoftAP（SSID=PartDetector，密码=12345678），
 *       连接后访问 http://192.168.4.1/
 *
 * 注意：本文件不修改 camera_driver.c/.h 与 detector_driver.*，
 *       仅在 main.cpp 中用宏 ENABLE_CAMERA_WEB 开关此功能。
 */

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "dl_image_jpeg.hpp"

#include "camera_driver.h"
#include "detector_driver.hpp"

static const char *TAG = "camera_web";

#define AP_SSID      "PartDetector"
#define AP_PASSWORD  "12345678"
#define AP_CHANNEL   1
#define AP_MAX_CONN  4

#define MAX_BOXES    32
#define JPEG_BUF_CAP (128 * 1024)
#define CAPTURE_TASK_STACK (12 * 1024)

/* ---------------- 共享状态（s_mutex 保护） ---------------- */
static SemaphoreHandle_t s_mutex = nullptr;
static uint8_t *s_jpeg_buf = nullptr;   /* PSRAM，最新一帧带框 JPEG */
static size_t s_jpeg_len = 0;
static int s_infer_ms = 0;
static int s_img_w = 0, s_img_h = 0;
static int s_nboxes = 0;
static detection_result_t s_boxes[MAX_BOXES];

static DetectorDriver s_driver;

/* ---------------- 页面 HTML ---------------- */
static const char INDEX_HTML[] =
"<!DOCTYPE html><html lang=\"zh\"><head><meta charset=\"utf-8\">"
"<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
"<title>ESPDet-Pico 实时检测</title>"
"<style>"
"body{margin:0;background:#111;color:#eee;font-family:system-ui,-apple-system,Segoe UI,sans-serif;"
"display:flex;flex-direction:column;align-items:center;min-height:100vh}"
"h1{font-size:18px;margin:14px 0 4px;font-weight:600}"
"#info{font-size:15px;margin:6px 0 10px;color:#9f9}"
"#wrap{position:relative;width:min(96vw,640px);}"
"canvas{width:100%;display:block;border-radius:8px;background:#222}"
"#msg{font-size:12px;color:#888;margin:10px 0 16px}"
"</style></head><body>"
"<h1>ESPDet-Pico 零件实时检测</h1>"
"<div id=\"info\">连接中…</div>"
"<div id=\"wrap\"><canvas id=\"cv\" width=\"320\" height=\"240\"></canvas></div>"
"<div id=\"msg\">红框 = 检测到的零件（板端绘制），标签 = 置信度</div>"
"<script>"
"const cv=document.getElementById('cv'),ctx=cv.getContext('2d');"
"const info=document.getElementById('info');"
"let boxes=[],IW=320,IH=240;"
"function drawLabels(){"
" const sx=cv.width/IW, sy=cv.height/IH;"
" ctx.font='bold 12px sans-serif'; ctx.textBaseline='top';"
" for(const b of boxes){"
"  const x=b.x1*sx, y=b.y1*sy;"
"  const t=b.score.toFixed(2); const w=ctx.measureText(t).width+6;"
"  const ty=Math.max(0,y-15);"
"  ctx.fillStyle='rgba(255,0,0,0.85)'; ctx.fillRect(x,ty,w,15);"
"  ctx.fillStyle='#fff'; ctx.fillText(t,x+3,ty+1);"
" }"
"}"
"async function loop(){"
" try{"
"  const r=await fetch('/frame.jpg?t='+Date.now(),{cache:'no-store'});"
"  if(r.ok){"
"   const b=await r.blob(); const bmp=await createImageBitmap(b);"
"   cv.width=bmp.width; cv.height=bmp.height; ctx.drawImage(bmp,0,0); bmp.close();"
"   drawLabels();"
"  }"
" }catch(e){info.textContent='连接中断，重试中…';}"
" setTimeout(loop,30);"
"}"
"async function stats(){"
" try{"
"  const r=await fetch('/stats?t='+Date.now(),{cache:'no-store'});"
"  if(r.ok){"
"   const s=await r.json();"
"   info.textContent='检测到 '+s.count+' 个零件 · 推理 '+s.infer_ms+' ms';"
"   if(s.w){IW=s.w;IH=s.h;}"
"   boxes=s.boxes||[];"
"  }"
" }catch(e){}"
" setTimeout(stats,300);"
"}"
"loop();stats();"
"</script></body></html>";

/* ---------------- HTTP 处理 ---------------- */
static esp_err_t root_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t frame_handler(httpd_req_t *req)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (!s_jpeg_buf || s_jpeg_len == 0) {
        xSemaphoreGive(s_mutex);
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_sendstr(req, "frame not ready");
    }
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t ret = httpd_resp_send(req, (const char *)s_jpeg_buf, (ssize_t)s_jpeg_len);
    xSemaphoreGive(s_mutex);
    return ret;
}

static esp_err_t stats_handler(httpd_req_t *req)
{
    std::string json;
    char tmp[96];
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    snprintf(tmp, sizeof(tmp), "{\"count\":%d,\"infer_ms\":%d,\"w\":%d,\"h\":%d,\"boxes\":[",
             s_nboxes, s_infer_ms, s_img_w, s_img_h);
    json += tmp;
    for (int i = 0; i < s_nboxes && i < MAX_BOXES; i++) {
        snprintf(tmp, sizeof(tmp), "%s{\"score\":%.3f,\"x1\":%d,\"y1\":%d,\"x2\":%d,\"y2\":%d}",
                 (i == 0 ? "" : ","), s_boxes[i].score,
                 s_boxes[i].x1, s_boxes[i].y1, s_boxes[i].x2, s_boxes[i].y2);
        json += tmp;
    }
    json += "]}";
    xSemaphoreGive(s_mutex);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, json.c_str());
}

static esp_err_t start_http_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.lru_purge_enable = true;
    config.max_uri_handlers = 8;

    httpd_handle_t server = nullptr;
    esp_err_t err = httpd_start(&server, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed: %d", (int)err);
        return err;
    }

    httpd_uri_t uri_root = {"/", HTTP_GET, root_handler, nullptr};
    httpd_uri_t uri_frame = {"/frame.jpg", HTTP_GET, frame_handler, nullptr};
    httpd_uri_t uri_stats = {"/stats", HTTP_GET, stats_handler, nullptr};
    httpd_register_uri_handler(server, &uri_root);
    httpd_register_uri_handler(server, &uri_frame);
    httpd_register_uri_handler(server, &uri_stats);
    ESP_LOGI(TAG, "HTTP server started on port 80");
    return ESP_OK;
}

/* ---------------- WiFi SoftAP ---------------- */
static void wifi_init_softap(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    esp_err_t ev_ret = esp_event_loop_create_default();
    if (ev_ret != ESP_OK && ev_ret != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(ev_ret);
    }
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {};
    memcpy(wifi_config.ap.ssid, AP_SSID, strlen(AP_SSID));
    wifi_config.ap.ssid_len = (uint8_t)strlen(AP_SSID);
    memcpy(wifi_config.ap.password, AP_PASSWORD, strlen(AP_PASSWORD));
    wifi_config.ap.channel = AP_CHANNEL;
    wifi_config.ap.max_connection = AP_MAX_CONN;
    wifi_config.ap.authmode = WIFI_AUTH_WPA2_PSK;
    wifi_config.ap.pmf_cfg.required = false;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "SoftAP ready: SSID=%s PASS=%s -> http://192.168.4.1/", AP_SSID, AP_PASSWORD);
}

/* ---------------- 画框 ---------------- */
static void draw_box(uint8_t *rgb, int w, int h, int x1, int y1, int x2, int y2,
                     uint8_t r, uint8_t g, uint8_t b, int thickness)
{
    if (x1 > x2) { int t = x1; x1 = x2; x2 = t; }
    if (y1 > y2) { int t = y1; y1 = y2; y2 = t; }
    if (x1 < 0) x1 = 0;
    if (y1 < 0) y1 = 0;
    if (x2 > w - 1) x2 = w - 1;
    if (y2 > h - 1) y2 = h - 1;
    if (x2 < x1 || y2 < y1) return;

    auto put = [&](int x, int y) {
        uint8_t *p = rgb + ((size_t)y * w + x) * 3;
        p[0] = r; p[1] = g; p[2] = b;
    };
    for (int t = 0; t < thickness; t++) {
        int xa = x1 + t, xb = x2 - t, ya = y1 + t, yb = y2 - t;
        if (xb < xa || yb < ya) break;
        for (int x = xa; x <= xb; x++) { put(x, ya); put(x, yb); }
        for (int y = ya; y <= yb; y++) { put(xa, y); put(xb, y); }
    }
}

/* ---------------- 采集/推理任务 ---------------- */
static void capture_task(void *arg)
{
    (void)arg;
    if (camera_init() != ESP_OK) {
        ESP_LOGE(TAG, "camera_init failed");
        vTaskDelete(nullptr);
        return;
    }
    if (s_driver.init() != ESP_OK) {
        ESP_LOGE(TAG, "detector init failed");
        vTaskDelete(nullptr);
        return;
    }
    ESP_LOGI(TAG, "camera + detector ready, starting loop");

    int frame_no = 0;
    while (1) {
        uint8_t *rgb = nullptr;
        int w = 0, h = 0;
        if (camera_capture_frame(&rgb, &w, &h) != ESP_OK || !rgb) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        int64_t t0 = esp_timer_get_time();
        std::vector<detection_result_t> dets = s_driver.infer_rgb(rgb, w, h);
        int infer_ms = (int)((esp_timer_get_time() - t0) / 1000);

        /* 在 RGB888 帧上画红框（RGB 顺序） */
        for (size_t i = 0; i < dets.size(); i++) {
            const detection_result_t &d = dets[i];
            draw_box(rgb, w, h, d.x1, d.y1, d.x2, d.y2, 0xFF, 0x00, 0x00, 3);
        }

        dl::image::img_t img = {
            .data = rgb,
            .width = (uint16_t)w,
            .height = (uint16_t)h,
            .pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB888,
        };
        dl::image::jpeg_img_t jpg = dl::image::sw_encode_jpeg(img, 12);
        if (jpg.data && jpg.data_len > 0 && jpg.data_len <= JPEG_BUF_CAP) {
            if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
                memcpy(s_jpeg_buf, jpg.data, jpg.data_len);
                s_jpeg_len = jpg.data_len;
                s_infer_ms = infer_ms;
                s_img_w = w;
                s_img_h = h;
                s_nboxes = (int)(dets.size() < MAX_BOXES ? dets.size() : MAX_BOXES);
                for (int i = 0; i < s_nboxes; i++) s_boxes[i] = dets[i];
                xSemaphoreGive(s_mutex);
                ESP_LOGI(TAG, "frame %d: %d parts, infer %d ms, jpeg %u B",
                         ++frame_no, (int)dets.size(), infer_ms, (unsigned)jpg.data_len);
            } else {
                ESP_LOGW(TAG, "frame dropped: jpeg buffer busy");
            }
        } else {
            ESP_LOGE(TAG, "jpeg encode failed (len=%u)", (unsigned)jpg.data_len);
        }
        if (jpg.data) heap_caps_free(jpg.data);

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

/* ---------------- 入口 ---------------- */
extern "C" void camera_web_start(void)
{
    s_mutex = xSemaphoreCreateMutex();
    s_jpeg_buf = (uint8_t *)heap_caps_malloc(JPEG_BUF_CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_mutex || !s_jpeg_buf) {
        ESP_LOGE(TAG, "Failed to allocate mutex/jpeg buffer");
        return;
    }

    wifi_init_softap();
    if (start_http_server() != ESP_OK) {
        return;
    }

    BaseType_t ok = xTaskCreate(capture_task, "capture", CAPTURE_TASK_STACK, nullptr,
                                5, nullptr);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Failed to create capture task");
        return;
    }
    ESP_LOGI(TAG, "camera_web started");
}
