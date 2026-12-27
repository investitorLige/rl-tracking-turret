#include "inputs.hpp"
#include "tracking_sender.hpp"
#include "esp_random.h"
#include "sdkconfig.h"
#include "pedestrian_detect.hpp"
#ifdef JARVIS_VPS_PREVIEW
#include "preview.hpp"
#endif

#include <cinttypes>
#include <cstdint>
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_psram.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {
constexpr char kTag[] = "person_detect";
constexpr float kScoreThreshold = CONFIG_JARVIS_CONFIDENCE_PERCENT / 100.f;
constexpr float kNmsThreshold = 0.5f;
constexpr uint32_t kFramePauseMs = 20;

void log_memory(const char *stage)
{
    ESP_LOGI(kTag, "%s: free internal=%u, free PSRAM=%u, largest internal block=%u", stage,
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)),
             static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
}
} // namespace

extern "C" void app_main()
{
    if (!esp_psram_is_initialized()) {
        ESP_LOGE(kTag, "PSRAM is required. Check module type and PSRAM menuconfig settings.");
        return;
    }
    ESP_LOGI(kTag, "PSRAM detected: %u bytes", static_cast<unsigned>(esp_psram_get_size()));
    log_memory("Before camera");
    ESP_ERROR_CHECK(inputs::initialize());
    log_memory("Before model");

    // Load once, reuse the model and working memory on every frame.
    PedestrianDetect detector(PedestrianDetect::PICO_S8_V1, false);
    detector.set_score_thr(kScoreThreshold);
    detector.set_nms_thr(kNmsThreshold);
    log_memory("After model");
    ESP_LOGI(kTag, "PICO_S8_V1 ready: 224x224 INT8, score>=%.2f, NMS=%.2f",
             kScoreThreshold, kNmsThreshold);

    for (int i = 0; i < 3; ++i) {
        { inputs::Frame warmup; }
        vTaskDelay(pdMS_TO_TICKS(30));
    }

#ifdef JARVIS_VPS_PREVIEW
    preview::start();
#endif
#ifndef JARVIS_VPS_PREVIEW
    tracking_sender::start();
#endif
    tracking::Tracker tracker;
    tracking::Observations observations(esp_random());
    int64_t next_log = 0;
    uint32_t sequence = 0;
    for (;;) {
        {
            const int64_t start = esp_timer_get_time();
            inputs::Frame captured;
            camera_fb_t *frame = captured.get();
            const int64_t captured_at = esp_timer_get_time();
            if (!frame) {
                tracker.reset();
                ESP_LOGE(kTag, "Camera capture timed out");
            } else if (!inputs::valid_frame(*frame)) {
                tracker.reset();
                ESP_LOGE(kTag, "Invalid raw frame: %ux%u, format=%d, bytes=%u",
                         static_cast<unsigned>(frame->width), static_cast<unsigned>(frame->height),
                         static_cast<int>(frame->format), static_cast<unsigned>(frame->len));
            } else {
                dl::image::img_t image = {};
                image.data = frame->buf;
                image.width = static_cast<uint16_t>(frame->width);
                image.height = static_cast<uint16_t>(frame->height);
                image.pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565BE;
                // ESP-DL resizes/converts/quantizes the source frame into 224x224.
                auto &results = detector.run(image);
                const int64_t finished_at = esp_timer_get_time();
                // Driver cam_start_frame stamps esp_timer_get_time(), before DMA capture.
                const uint64_t capture_us = uint64_t(frame->timestamp.tv_sec) * 1000000ULL + frame->timestamp.tv_usec;
                std::vector<tracking::Box> boxes;
                for (const auto &r : results) {
                    if (r.box.size() < 4) continue;
                    // ESP-DL postprocessor already applies inverse resize into image coordinates.
                    boxes.push_back(tracking::map_box({float(r.box[0]),float(r.box[1]),float(r.box[2]),float(r.box[3]),r.score},
                                                     1,1,0,0,frame->width,frame->height));
                }
                auto selected = tracker.select(boxes, frame->width, frame->height, kScoreThreshold);
                if (observations.stamp(selected, capture_us, finished_at)) {
                    tracking_sender::offer(selected);
                } else {
                    tracker.reset();
                    ESP_LOGW(kTag, "Invalid/nonincreasing capture timestamp; observation dropped");
                }
                ++sequence;
                if (finished_at >= next_log) {
                    next_log = finished_at + 2000000;
                    ESP_LOGI(kTag, "frame=%" PRIu32 " people=%u capture=%" PRId64
                             "ms detect=%" PRId64 "ms total=%" PRId64 "ms",
                             sequence, static_cast<unsigned>(results.size()),
                             (captured_at - start) / 1000, (finished_at - captured_at) / 1000,
                             (finished_at - start) / 1000);
                    ESP_LOGI(kTag, "capture timestamp=%llu age at inference=%llu us target=%lu visible=%u confidence=%.3f error=(%.3f,%.3f)",
                             (unsigned long long)capture_us, (unsigned long long)(finished_at-capture_us),
                             (unsigned long)selected.target, selected.visible, selected.confidence, selected.x, selected.y);
                    if (selected.visible) {
                        const auto& box = tracker.selected_box();
                        ESP_LOGI(kTag, "target=%lu box=[%.0f,%.0f,%.0f,%.0f] frame=%ux%u",
                                 (unsigned long)selected.target, box.x1, box.y1, box.x2, box.y2,
                                 static_cast<unsigned>(frame->width), static_cast<unsigned>(frame->height));
                    }
                }
#ifdef JARVIS_VPS_PREVIEW
                preview::offer(*frame, sequence, results);
#endif
            }
        } // Release DMA frame ownership after inference.
        vTaskDelay(pdMS_TO_TICKS(kFramePauseMs));
    }
}
