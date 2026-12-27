#pragma once

#include <cstddef>
#include "esp_camera.h"
#include "esp_err.h"

namespace inputs {
// Customized Waveshare board: PCLK/D7 differ from the generic ESP_EYE map.
inline constexpr int kSda = 8;
inline constexpr int kScl = 7;
inline constexpr int kXclk = 38;
inline constexpr int kPclk = 41;
inline constexpr int kVsync = 17;
inline constexpr int kHref = 18;
inline constexpr int kData[8] = {45, 47, 48, 46, 42, 40, 39, 21};
#ifdef JARVIS_VPS_PREVIEW
inline constexpr framesize_t kFrameSize = FRAMESIZE_240X240;
inline constexpr size_t kWidth = 240;
#else
inline constexpr framesize_t kFrameSize = FRAMESIZE_QVGA;
inline constexpr size_t kWidth = 320;
#endif
inline constexpr size_t kHeight = 240;

esp_err_t initialize();
bool valid_frame(const camera_fb_t &frame);

// One task owns each frame until inference completes.
class Frame {
public:
    Frame() : frame_(esp_camera_fb_get()) {}
    ~Frame()
    {
        if (frame_) {
            esp_camera_fb_return(frame_);
        }
    }
    Frame(const Frame &) = delete;
    Frame &operator=(const Frame &) = delete;
    camera_fb_t *get() const { return frame_; }

private:
    camera_fb_t *frame_;
};
} // namespace inputs
