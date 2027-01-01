#include "camera_driver.h"
#include <string.h>
#include "esp_log.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_camera.h"

static const char *TAG = "camera";

#define CAM_PIN_PWDN   -1
#define CAM_PIN_RESET  -1
#define CAM_PIN_XCLK   15
#define CAM_PIN_SIOD   4
#define CAM_PIN_SIOC   5
#define CAM_PIN_D7     16
#define CAM_PIN_D6     17
#define CAM_PIN_D5     18
#define CAM_PIN_D4     12
#define CAM_PIN_D3     10
#define CAM_PIN_D2     8
#define CAM_PIN_D1     9
#define CAM_PIN_D0     11
#define CAM_PIN_VSYNC  6
#define CAM_PIN_HREF   7
#define CAM_PIN_PCLK   13

static camera_fb_t *s_fb = NULL;
static uint8_t *s_rgb888 = NULL;
static int s_cam_w = 0, s_cam_h = 0;

static void rgb565_to_rgb888(const uint8_t *src, int n, uint8_t *dst)
{
    for (int i = 0; i < n; i++) {
        uint16_t p = (src[i*2] << 8) | src[i*2+1];  /* 大端 */
        dst[i*3+0] = ((p >> 11) & 0x1F) * 255 / 31;
        dst[i*3+1] = ((p >> 5)  & 0x3F) * 255 / 63;
        dst[i*3+2] = (p         & 0x1F) * 255 / 31;
    }
}

esp_err_t camera_init(void)
{
    if (s_fb != NULL) return ESP_OK;

    camera_config_t config = {
        .pin_pwdn  = CAM_PIN_PWDN,    .pin_reset = CAM_PIN_RESET,
        .pin_xclk  = CAM_PIN_XCLK,    .pin_sscb_sda = CAM_PIN_SIOD,
        .pin_sscb_scl = CAM_PIN_SIOC,
        .pin_d7 = CAM_PIN_D7,  .pin_d6 = CAM_PIN_D6,  .pin_d5 = CAM_PIN_D5,
        .pin_d4 = CAM_PIN_D4,  .pin_d3 = CAM_PIN_D3,  .pin_d2 = CAM_PIN_D2,
        .pin_d1 = CAM_PIN_D1,  .pin_d0 = CAM_PIN_D0,
        .pin_vsync = CAM_PIN_VSYNC,  .pin_href = CAM_PIN_HREF,
        .pin_pclk  = CAM_PIN_PCLK,
        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0,   .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_RGB565,
        .frame_size = FRAMESIZE_QVGA,
        .jpeg_quality = 12,
        .fb_count = 2,
        .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
    };

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init failed: 0x%x", err);
        return err;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        /* 兼容 OV3660 / OV5640 / OV2640：esp32-camera 自动探测传感器，
         * 这里只打印实际探测到的型号，便于确认是否识别为 OV3660。
         * 注意：pixformat/framesize 已由前面的 camera_config_t 在
         * esp_camera_init() 内设置完成，不能再重复 set_framesize
         * （OV3660 流已启动后再写 0x3821 会失败：Setting Image Options Failed）。 */
        camera_sensor_info_t *info = esp_camera_sensor_get_info(&s->id);
        ESP_LOGI(TAG, "Sensor: %s (PID=0x%04x)", info ? info->name : "unknown", s->id.PID);
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (fb) {
        s_cam_w = fb->width; s_cam_h = fb->height;
        esp_camera_fb_return(fb);
    }
    ESP_LOGI(TAG, "Camera OK: %dx%d -> RGB888", s_cam_w, s_cam_h);
    return ESP_OK;
}

esp_err_t camera_capture_frame(uint8_t **out_rgb888, int *out_w, int *out_h)
{
    if (s_fb) { esp_camera_fb_return(s_fb); s_fb = NULL; }

    s_fb = esp_camera_fb_get();
    if (!s_fb) { ESP_LOGE(TAG, "fb_get failed"); return ESP_FAIL; }

    int n = s_fb->width * s_fb->height;
    size_t rgb_sz = (size_t)n * 3;

    if (!s_rgb888)
        s_rgb888 = (uint8_t *)heap_caps_malloc(rgb_sz, MALLOC_CAP_SPIRAM);
    if (!s_rgb888) { ESP_LOGE(TAG, "No mem"); return ESP_FAIL; }

    rgb565_to_rgb888(s_fb->buf, n, s_rgb888);

    if (out_rgb888) *out_rgb888 = s_rgb888;
    if (out_w) *out_w = s_fb->width;
    if (out_h) *out_h = s_fb->height;
    s_cam_w = s_fb->width; s_cam_h = s_fb->height;
    return ESP_OK;
}

void camera_deinit(void)
{
    if (s_fb) { esp_camera_fb_return(s_fb); s_fb = NULL; }
    if (s_rgb888) { heap_caps_free(s_rgb888); s_rgb888 = NULL; }
    esp_camera_deinit();
}
