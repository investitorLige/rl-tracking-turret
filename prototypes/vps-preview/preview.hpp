#pragma once
#include <list>
#include "esp_camera.h"
#include "dl_detect_define.hpp"

namespace preview {
// Copies a sampled frame and its detections; never retains a camera buffer.
void start();
void offer(const camera_fb_t &frame, uint32_t sequence,
           const std::list<dl::detect::result_t> &detections);
}
