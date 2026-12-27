#include "tracking_sender.hpp"
#include <atomic>
#include <cstdio>
#include <cstring>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

namespace tracking_sender {
namespace {
constexpr char tag[]="tracking_tx";
portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
tracking::Result pending;
bool has_pending=false, ready=false;
std::atomic<bool> busy{false};
std::atomic<uint32_t> successes{0}, failures{0};
uint32_t replaced=0;
uint8_t receiver[6];
std::array<uint8_t,14> pd_status{};
bool has_pd_status=false;
std::array<uint8_t,4> debug_token{};
bool has_debug_request=false;
std::atomic<bool> sending_debug{false};
void received(const esp_now_recv_info_t* info,const uint8_t* data,int len) {
    if(!info || !data || std::memcmp(info->src_addr,receiver,6)!=0) return;
    if(len==8 && std::memcmp(data,"CQ01",4)==0) {
        portENTER_CRITICAL(&lock);
        std::memcpy(debug_token.data(),data+4,debug_token.size());
        has_debug_request=true;
        portEXIT_CRITICAL(&lock);
        return;
    }
    if(len!=static_cast<int>(pd_status.size()) || std::memcmp(data,"PD01",4)!=0) return;
    portENTER_CRITICAL(&lock);
    std::memcpy(pd_status.data(),data,pd_status.size());
    has_pd_status=true;
    portEXIT_CRITICAL(&lock);
}
void sent(const esp_now_send_info_t*,esp_now_send_status_t status) {
    if(!sending_debug.load()) {
        if(status==ESP_NOW_SEND_SUCCESS) ++successes; else ++failures;
    }
    busy.store(false);
}
bool check(esp_err_t e,const char* operation) {
    if(e==ESP_OK) return true;
    ESP_LOGE(tag,"%s: %s; detection continues",operation,esp_err_to_name(e)); return false;
}
void worker(void*) {
    std::array<uint8_t,48> bytes{}; // Kept until callback; only one send in flight.
    std::array<uint8_t,32> debug_reply{};
    uint32_t attempts=0, errors=0, stale=0;
    int64_t next_send=0, next_log=0;
    tracking::Result last;
    uint64_t last_age=0;
    for(;;) {
        int64_t now=esp_timer_get_time();
        std::array<uint8_t,14> status;
        portENTER_CRITICAL(&lock);
        bool report=has_pd_status;
        if(report) { status=pd_status; has_pd_status=false; }
        portEXIT_CRITICAL(&lock);
        if(report) {
            constexpr const char* states[]={"armed","active","finished","expired","cancelled"};
            int16_t pan,tilt;
            uint32_t rx;
            // Both ESP32-S3 boards use little-endian integers.
            std::memcpy(&pan,status.data()+6,sizeof(pan));
            std::memcpy(&tilt,status.data()+8,sizeof(tilt));
            std::memcpy(&rx,status.data()+10,sizeof(rx));
            ESP_LOGI("servo_pd","state=%s outputs_configured=%u rx=%lu commanded_deg=(%.2f,%.2f)",
                status[4]<std::size(states)?states[status[4]]:"unknown",
                static_cast<unsigned>(status[5]),static_cast<unsigned long>(rx),
                pan/100.0,tilt/100.0);
        }
        if(!busy.load() && now>=next_send) {
            tracking::Result r; bool available;
            portENTER_CRITICAL(&lock);
            available=has_pending; if(available) { r=pending; has_pending=false; }
            portEXIT_CRITICAL(&lock);
            if(available) {
                sending_debug.store(false);
                busy.store(true);
                // No waits or logs between age/CRC calculation and send.
                uint64_t send_time=esp_timer_get_time();
                if(tracking::encode(r,send_time,bytes)) {
                    ++attempts;
                    esp_err_t e=esp_now_send(receiver,bytes.data(),bytes.size());
                    if(e!=ESP_OK) { ++errors; busy.store(false); }
                    last=r; last_age=send_time-r.capture_us;
                    next_send=send_time+200000;
                } else { ++stale; busy.store(false); }
            }
        }
        if(!busy.load()) {
            portENTER_CRITICAL(&lock);
            const bool reply=has_debug_request;
            if(reply) {
                std::memcpy(debug_reply.data()+4,debug_token.data(),debug_token.size());
                has_debug_request=false;
            }
            portEXIT_CRITICAL(&lock);
            if(reply) {
                std::memcpy(debug_reply.data(),"CR01",4);
                // ESP32-S3 is little-endian. These are tracking counters only.
                const uint32_t values[]={uint32_t(now/1000),last.sequence,attempts,
                    successes.load(),failures.load(),uint32_t(last.visible)};
                std::memcpy(debug_reply.data()+8,values,sizeof(values));
                sending_debug.store(true);
                busy.store(true);
                if(esp_now_send(receiver,debug_reply.data(),debug_reply.size())!=ESP_OK) {
                    busy.store(false);
                }
            }
        }
        if(now>=next_log) {
            uint32_t replacements;
            portENTER_CRITICAL(&lock); replacements=replaced; portEXIT_CRITICAL(&lock);
            ESP_LOGI(tag,"target=%lu visible=%u confidence=%.3f error=(%.3f,%.3f) age=%llu us attempts=%lu immediate_errors=%lu callback_ok=%lu callback_fail=%lu stale=%lu replaced=%lu",
                (unsigned long)last.target,last.visible,last.confidence,last.x,last.y,
                (unsigned long long)last_age,(unsigned long)attempts,(unsigned long)errors,
                (unsigned long)successes.load(),(unsigned long)failures.load(),(unsigned long)stale,(unsigned long)replacements);
            next_log=now+2000000;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
}
bool start() {
    // RAM storage avoids touching saved credentials or erasing NVS on errors.
    if(!check(nvs_flash_init(),"NVS init")) return false;
    if(!check(esp_netif_init(),"netif init")) return false;
    esp_err_t event=esp_event_loop_create_default();
    if(event!=ESP_ERR_INVALID_STATE && !check(event,"event loop")) return false;
    wifi_init_config_t config=WIFI_INIT_CONFIG_DEFAULT();
    if(!check(esp_wifi_init(&config),"Wi-Fi init") ||
       !check(esp_wifi_set_storage(WIFI_STORAGE_RAM),"Wi-Fi RAM storage") ||
       !check(esp_wifi_set_mode(WIFI_MODE_STA),"station mode") ||
       !check(esp_wifi_start(),"Wi-Fi start") ||
       !check(esp_wifi_set_ps(WIFI_PS_NONE),"power save") ||
       !check(esp_wifi_set_channel(CONFIG_JARVIS_WIFI_CHANNEL,WIFI_SECOND_CHAN_NONE),"channel")) return false;
    uint8_t mac[6];
    if(!check(esp_wifi_get_mac(WIFI_IF_STA,mac),"station MAC")) return false;
    ESP_LOGI(tag,"Camera station MAC=" MACSTR " receiver=%s channel=%d",MAC2STR(mac),
             CONFIG_JARVIS_RECEIVER_MAC,CONFIG_JARVIS_WIFI_CHANNEL);
    unsigned int octets[6]; char trailing;
    if(std::sscanf(CONFIG_JARVIS_RECEIVER_MAC,"%2x:%2x:%2x:%2x:%2x:%2x%c",
       &octets[0],&octets[1],&octets[2],&octets[3],&octets[4],&octets[5],&trailing)!=6) {
        ESP_LOGW(tag,"Configure RECEIVER_MAC in menuconfig; transmission disabled"); return false;
    }
    for(int i=0;i<6;++i) receiver[i]=uint8_t(octets[i]);
    uint8_t any=0; for(auto b:receiver) any|=b;
    if(!any || (receiver[0]&1)) { ESP_LOGE(tag,"RECEIVER_MAC must be nonzero unicast"); return false; }
    if(!check(esp_now_init(),"ESP-NOW init") || !check(esp_now_register_send_cb(sent),"send callback") ||
       !check(esp_now_register_recv_cb(received),"diagnostic receive callback")) return false;
    esp_now_peer_info_t peer={};
    std::memcpy(peer.peer_addr,receiver,6); peer.channel=CONFIG_JARVIS_WIFI_CHANNEL;
    peer.ifidx=WIFI_IF_STA; peer.encrypt=false;
    if(!check(esp_now_add_peer(&peer),"unicast peer")) return false;
    ready=xTaskCreate(worker,"tracking_tx",4096,nullptr,4,nullptr)==pdPASS;
    return ready;
}
void offer(const tracking::Result& r) {
    if(!ready) return;
    portENTER_CRITICAL(&lock);
    if(has_pending) ++replaced;
    pending=r; has_pending=true;
    portEXIT_CRITICAL(&lock);
}
}
