#pragma once
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t camera_init(void);
/** 捕获一帧，返回 RGB888 buffer (QVGA 320×240)，内部自动转换。
 *  支持 OV3660 / OV5640（esp32-camera 自动探测传感器）。
 *  调用者无需 free，下次 capture 自动释放旧 buffer。 */
esp_err_t camera_capture_frame(uint8_t **out_rgb888, int *out_w, int *out_h);
void camera_deinit(void);

#ifdef __cplusplus
}
#endif
