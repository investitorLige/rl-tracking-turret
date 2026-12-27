#include "preview.hpp"
#include "wire.hpp"
#include "tls_io.hpp"
#include "transport.hpp"
#include "config.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <new>
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_jpeg_enc.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_sntp.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
extern "C" {
#include "mbedtls/constant_time.h"
}
#include "mbedtls/md.h"
#include "nvs_flash.h"

namespace preview {
namespace {
constexpr char tag[] = "vps_preview";
constexpr size_t raw_size = 240 * 240 * 2;
constexpr size_t jpeg_size = 49152;
constexpr size_t max_boxes = 10;
struct Box { float score; int xy[4]; };
struct Snapshot {
    uint8_t *raw;
    uint32_t sequence;
    uint64_t timestamp;
    size_t count;
    Box boxes[max_boxes];
} snapshot;
QueueHandle_t ready;
SemaphoreHandle_t available;
EventGroupHandle_t wifi_events;
std::atomic<bool> online{false};
std::atomic<const char *> phase{"starting"};
std::atomic<uint32_t> queued{0}, uploaded{0}, stale{0};
int64_t last_offer = -1000000;

void wifi_event(void *, esp_event_base_t base, int32_t id, void *)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(wifi_events, BIT0);
        // Sticky until the worker starts a fresh TLS connection. This records
        // even a fast disconnect/reconnect while the worker is waiting.
        xEventGroupSetBits(wifi_events, BIT1);
        online.store(false);
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(wifi_events, BIT0);
    }
}

bool wifi_start()
{
    if (nvs_flash_init() != ESP_OK || esp_netif_init() != ESP_OK ||
        esp_event_loop_create_default() != ESP_OK || !esp_netif_create_default_wifi_sta()) return false;
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&init) != ESP_OK ||
        esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, nullptr) != ESP_OK ||
        esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, nullptr) != ESP_OK) return false;
    wifi_config_t config = {};
    std::memcpy(config.sta.ssid, settings::ssid, std::strlen(settings::ssid));
    std::memcpy(config.sta.password, settings::password, std::strlen(settings::password));
    return esp_wifi_set_storage(WIFI_STORAGE_RAM) == ESP_OK &&
           esp_wifi_set_mode(WIFI_MODE_STA) == ESP_OK &&
           esp_wifi_set_config(WIFI_IF_STA, &config) == ESP_OK && esp_wifi_start() == ESP_OK;
}

// Retry SSL WANT_READ/WANT_WRITE without abandoning a healthy session.
// Only this task waits; inference never waits for this connection.
bool transfer(Transport *tls, uint8_t *data, size_t length, bool write)
{
    int socket_error = 0;
    const auto result = io::transfer(data, length, esp_timer_get_time() + 10000000,
        MBEDTLS_ERR_SSL_WANT_READ, MBEDTLS_ERR_SSL_WANT_WRITE,
        [tls, write, &socket_error](uint8_t *buffer, size_t size) {
            errno = 0;
            const int n = static_cast<int>(write ? tls->write(buffer, size)
                                                : tls->read(buffer, size));
            if (n <= 0) socket_error = errno;
            return n;
        }, [] { return esp_timer_get_time(); }, [] { vTaskDelay(pdMS_TO_TICKS(10)); });
    if (!result.complete) {
        ESP_LOGW(tag, "TLS %s failed: bytes=%u/%u code=%d retry=%s socket_errno=%d deadline=%s",
                 write ? "write" : "read", static_cast<unsigned>(result.transferred),
                 static_cast<unsigned>(length), result.code,
                 result.code == MBEDTLS_ERR_SSL_WANT_READ ? "WANT_READ" :
                 result.code == MBEDTLS_ERR_SSL_WANT_WRITE ? "WANT_WRITE" : "none",
                 socket_error, result.timed_out ? "expired" : "no");
    }
    return result.complete;
}

bool proof(const char *role, const uint8_t *client, const uint8_t *server, uint8_t *out)
{
    uint8_t input[96];
    const size_t len = std::strlen(role);
    std::memcpy(input, role, len);
    std::memcpy(input + len, client, 32);
    std::memcpy(input + len + 32, server, 32);
    return mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), settings::key,
                           sizeof(settings::key), input, len + 64, out) == 0;
}

bool authenticate(Transport *tls)
{
    uint8_t request[36], response[64], expected[32], own[32];
    std::memcpy(request, "JVA1", 4);
    esp_fill_random(request + 4, 32);
    ESP_LOGI(tag, "API-key authentication: sending client nonce");
    if (!transfer(tls, request, sizeof(request), true) || !transfer(tls, response, sizeof(response), false)) {
        ESP_LOGE(tag, "API-key authentication: server challenge I/O failed");
        return false;
    }
    if (!proof("JVS1/server", request + 4, response, expected) ||
        mbedtls_ct_memcmp(expected, response + 32, 32) != 0) {
        ESP_LOGE(tag, "API-key authentication: server proof mismatch");
        return false;
    }
    if (!proof("JVS1/client", request + 4, response, own) ||
        !transfer(tls, own, 32, true) || !transfer(tls, own, 32, false) ||
        !proof("JVS1/accept", request + 4, response, expected)) {
        ESP_LOGE(tag, "API-key authentication: acceptance I/O failed");
        return false;
    }
    const bool accepted = mbedtls_ct_memcmp(expected, own, 32) == 0;
    if (!accepted) ESP_LOGE(tag, "API-key authentication: acceptance proof mismatch");
    return accepted;
}

bool record(Transport *tls, uint8_t kind, uint8_t flags, uint32_t seq, uint64_t time,
            uint32_t offset, const uint8_t *data, size_t size)
{
    auto header = wire::header(kind, flags, seq, time, offset, data, size);
    return transfer(tls, header.data(), header.size(), true) &&
           transfer(tls, const_cast<uint8_t *>(data), size, true);
}

bool send_snapshot(Transport *tls, jpeg_enc_handle_t encoder, uint8_t *jpeg)
{
    int bytes = 0;
    const int64_t start = esp_timer_get_time();
    if (jpeg_enc_process(encoder, snapshot.raw, raw_size, jpeg, jpeg_size, &bytes) != JPEG_ERR_OK ||
        bytes <= 0 || bytes > static_cast<int>(jpeg_size)) {
        ESP_LOGW(tag, "JPEG overflow/encoding error; dropped preview");
        return true;
    }
    char json[2048];
    size_t used = std::snprintf(json, sizeof(json), "{\"boxes\":[");
    for (size_t i = 0; i < snapshot.count; ++i) {
        const auto &b = snapshot.boxes[i];
        const int n = std::snprintf(json + used, sizeof(json) - used,
            "%s{\"score\":%.6f,\"box\":[%d,%d,%d,%d]}", i ? "," : "", b.score,
            b.xy[0], b.xy[1], b.xy[2], b.xy[3]);
        if (n < 0 || static_cast<size_t>(n) >= sizeof(json) - used) return false;
        used += n;
    }
    std::memcpy(json + used, "]}", 2);
    used += 2;
    if (!record(tls, 4, 0, snapshot.sequence, snapshot.timestamp, 0,
                reinterpret_cast<uint8_t *>(json), used)) return false;
    for (size_t offset = 0; offset < static_cast<size_t>(bytes); offset += 4096) {
        const size_t count = std::min<size_t>(4096, bytes - offset);
        const uint8_t flags = (offset == 0 ? 1 : 0) | (offset + count == static_cast<size_t>(bytes) ? 2 : 0);
        if (!record(tls, 3, flags, snapshot.sequence, snapshot.timestamp, offset, jpeg + offset, count)) return false;
    }
    phase.store("await-VPS-save");
    uint8_t acknowledgement[16], expected[16] = {};
    std::memcpy(expected, "JPA1", 4);
    wire::be(expected + 4, snapshot.sequence, 4);
    wire::be(expected + 8, snapshot.timestamp, 8);
    if (!transfer(tls, acknowledgement, sizeof(acknowledgement), false) ||
        std::memcmp(acknowledgement, expected, sizeof(expected)) != 0) {
        ESP_LOGE(tag, "VPS save acknowledgement failed for frame=%lu",
                 static_cast<unsigned long>(snapshot.sequence));
        return false;
    }
    uploaded.fetch_add(1);
    ESP_LOGI(tag, "Uploaded frame=%lu VPS-saved=yes boxes=%u jpeg=%d bytes encode+send+ack=%lldms",
             static_cast<unsigned long>(snapshot.sequence), static_cast<unsigned>(snapshot.count), bytes,
             (esp_timer_get_time() - start) / 1000);
    return true;
}

void worker(void *)
{
    auto *jpeg = static_cast<uint8_t *>(heap_caps_malloc(jpeg_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    jpeg_enc_handle_t encoder = nullptr;
    jpeg_enc_config_t config = DEFAULT_JPEG_ENC_CONFIG();
    config.width = 240;
    config.height = 240;
    config.src_type = JPEG_PIXEL_FORMAT_RGB565_BE;
    config.subsampling = JPEG_SUBSAMPLE_420;
    config.quality = 60;
    phase.store("wifi-init");
    if (!jpeg || jpeg_enc_open(&config, &encoder) != JPEG_ERR_OK || !wifi_start()) {
        phase.store("disabled");
        ESP_LOGE(tag, "Preview disabled: allocation, encoder or Wi-Fi initialization failed");
        if (encoder) jpeg_enc_close(encoder);
        free(jpeg);
        vTaskDelete(nullptr);
        return;
    }
    esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, settings::ntp);
    esp_sntp_init();
    uint32_t attempt = 0;
    for (;;) {
        phase.store("waiting-wifi");
        xEventGroupWaitBits(wifi_events, BIT0, pdFALSE, pdTRUE, portMAX_DELAY);
        if (std::time(nullptr) < 1700000000) {
            phase.store("waiting-clock");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        xEventGroupClearBits(wifi_events, BIT1);
        auto *tls = new (std::nothrow) Transport;
        wifi_ap_record_t ap = {};
        esp_wifi_sta_get_ap_info(&ap);
        const int64_t connect_start = esp_timer_get_time();
        ++attempt;
        ESP_LOGI(tag, "Connect attempt=%lu endpoint=%s:%d verify_name=%s RSSI=%d "
                 "epoch=%lld free_internal=%u largest_internal=%u",
                 static_cast<unsigned long>(attempt), settings::host, settings::port, settings::server_name,
                 ap.rssi, static_cast<long long>(std::time(nullptr)),
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
        bool connected = tls && tls->connect(settings::host, settings::port, settings::server_name,
                                             settings::ca, sizeof(settings::ca),
                                             [](const char *stage) { phase.store(stage); });
        if (connected) {
            ESP_LOGI(tag, "Connect attempt=%lu: TCP + verified TLS 1.3 complete in %lldms",
                     static_cast<unsigned long>(attempt), (esp_timer_get_time() - connect_start) / 1000);
            phase.store("auth");
            connected = authenticate(tls);
        } else {
            ESP_LOGE(tag, "Connect attempt=%lu failed in %s after %lldms",
                     static_cast<unsigned long>(attempt), tls ? phase.load() : "allocation",
                     (esp_timer_get_time() - connect_start) / 1000);
        }
        constexpr char hello[] = "{\"video\":\"jpeg\",\"width\":240,\"height\":240,\"audio\":null,"
                                 "\"detections\":\"boxes-v2-ack\",\"max_jpeg_bytes\":49152,\"clock\":\"boot_microseconds\"}";
        if (connected) {
            ESP_LOGI(tag, "API-key authentication complete; sending preview HELLO");
            connected = record(tls, 1, 0, 0, 0, 0, reinterpret_cast<const uint8_t *>(hello), sizeof(hello) - 1);
            if (!connected) ESP_LOGE(tag, "Preview HELLO write failed");
        }
        if (connected) ESP_LOGI(tag, "TLS 1.3 verified and API-key authenticated; preview ready");
        online.store(connected);
        if (connected) phase.store("streaming");
        while (connected && (xEventGroupGetBits(wifi_events) & (BIT0 | BIT1)) == BIT0) {
            uint8_t signal;
            if (xQueueReceive(ready, &signal, pdMS_TO_TICKS(1000)) != pdTRUE) continue;
            if (esp_timer_get_time() - static_cast<int64_t>(snapshot.timestamp) < 2000000) {
                phase.store("encode/send");
                connected = send_snapshot(tls, encoder, jpeg);
                if (connected) phase.store("streaming");
            } else {
                stale.fetch_add(1);
            }
            xSemaphoreGive(available);
        }
        online.store(false);
        uint8_t signal;
        if (xQueueReceive(ready, &signal, 0) == pdTRUE) xSemaphoreGive(available);
        delete tls;
        phase.store("backoff");
        ESP_LOGI(tag, "After disconnect: free_internal=%u largest_internal=%u",
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
        ESP_LOGW(tag, "Preview disconnected; retrying while detection continues");
        // Back off failed connects instead of creating a new socket every few seconds.
        const uint32_t retry_ms = connected ? 3000 : 5000;
        vTaskDelay(pdMS_TO_TICKS(retry_ms));
    }
}
} // namespace

void start()
{
    ESP_LOGI(tag, "Preview v2: native nonblocking lwIP + MbedTLS; VPS save acknowledgements required");
    snapshot.raw = static_cast<uint8_t *>(heap_caps_malloc(raw_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    ready = xQueueCreate(1, sizeof(uint8_t));
    available = xSemaphoreCreateBinary();
    wifi_events = xEventGroupCreate();
    if (!snapshot.raw || !ready || !available || !wifi_events) {
        phase.store("disabled");
        ESP_LOGE(tag, "Preview disabled: no memory for bounded snapshot queue");
        free(snapshot.raw);
        if (ready) vQueueDelete(ready);
        if (available) vSemaphoreDelete(available);
        if (wifi_events) vEventGroupDelete(wifi_events);
        return;
    }
    xSemaphoreGive(available);
    if (xTaskCreatePinnedToCore(worker, "vps_preview", 8192, nullptr, 1, nullptr, 1) != pdPASS) {
        phase.store("disabled");
        ESP_LOGE(tag, "Preview disabled: sender task allocation failed");
        free(snapshot.raw);
        vQueueDelete(ready);
        vSemaphoreDelete(available);
        vEventGroupDelete(wifi_events);
    }
}

void offer(const camera_fb_t &frame, uint32_t sequence, const std::list<dl::detect::result_t> &detections)
{
    const int64_t now = esp_timer_get_time();
    static int64_t last_status = -5000000;
    if (now - last_status >= 5000000) {
        last_status = now;
        ESP_LOGI(tag, "Status: detected=%lu phase=%s online=%d queued=%lu uploaded=%lu stale=%lu",
                 static_cast<unsigned long>(sequence), phase.load(), online.load(),
                 static_cast<unsigned long>(queued.load()), static_cast<unsigned long>(uploaded.load()),
                 static_cast<unsigned long>(stale.load()));
    }
    if (!online.load() || now - last_offer < 1000000 || frame.len != raw_size ||
        xSemaphoreTake(available, 0) != pdTRUE) return;
    last_offer = now;
    std::memcpy(snapshot.raw, frame.buf, raw_size);
    snapshot.sequence = sequence;
    snapshot.timestamp = static_cast<uint64_t>(frame.timestamp.tv_sec) * 1000000 + frame.timestamp.tv_usec;
    snapshot.count = 0;
    for (const auto &result : detections) {
        if (snapshot.count == max_boxes) break;
        auto &out = snapshot.boxes[snapshot.count++];
        out.score = result.score;
        for (size_t i = 0; i < 4; ++i) out.xy[i] = std::clamp(result.box[i], 0, 239);
    }
    uint8_t signal = 1;
    if (xQueueSend(ready, &signal, 0) != pdTRUE) xSemaphoreGive(available);
    else queued.fetch_add(1);
}
} // namespace preview
