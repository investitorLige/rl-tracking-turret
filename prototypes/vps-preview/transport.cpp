#include "transport.hpp"

#include <cerrno>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "mbedtls/error.h"
#include "mbedtls/net_sockets.h"
#include "psa/crypto.h"

namespace preview {
namespace {
constexpr char tag[] = "vps_preview";
bool retryable(int code) { return code == EAGAIN || code == EWOULDBLOCK || code == EINTR; }
}

Transport::Transport()
{
    mbedtls_ssl_init(&ssl_);
    mbedtls_ssl_config_init(&config_);
    mbedtls_x509_crt_init(&ca_);
    mbedtls_ctr_drbg_init(&rng_);
    mbedtls_entropy_init(&entropy_);
}

Transport::~Transport()
{
    // Never wait for close_notify on a broken connection. Free TLS and socket
    // exactly once on every path, including setup/handshake/auth failures.
    mbedtls_ssl_free(&ssl_);
    mbedtls_ssl_config_free(&config_);
    mbedtls_x509_crt_free(&ca_);
    mbedtls_ctr_drbg_free(&rng_);
    mbedtls_entropy_free(&entropy_);
    if (socket_ >= 0) lwip_close(socket_);
}

bool Transport::error(const char *stage, int code)
{
    char description[128];
    mbedtls_strerror(code, description, sizeof(description));
    ESP_LOGE(tag, "%s failed: ssl=%d (%s) socket_errno=%d cert_flags=0x%lx", stage, code,
             description, errno, static_cast<unsigned long>(mbedtls_ssl_get_verify_result(&ssl_)));
    return false;
}

bool Transport::connect(const char *host, int port, const char *verify_name,
                        const char *ca, size_t ca_size, void (*phase)(const char *))
{
    phase("TCP");
    addrinfo hints = {};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo *address = nullptr;
    if (lwip_getaddrinfo(host, nullptr, &hints, &address) != 0 || !address) {
        ESP_LOGE(tag, "DNS resolution failed");
        return false;
    }
    sockaddr_in peer = *reinterpret_cast<sockaddr_in *>(address->ai_addr);
    peer.sin_port = htons(port);
    lwip_freeaddrinfo(address);
    socket_ = lwip_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (socket_ < 0 || lwip_fcntl(socket_, F_SETFL, O_NONBLOCK) != 0) {
        ESP_LOGE(tag, "Socket setup failed: errno=%d", errno);
        return false;
    }
    const int64_t deadline = esp_timer_get_time() + 15000000;
    bool connected = lwip_connect(socket_, reinterpret_cast<sockaddr *>(&peer), sizeof(peer)) == 0;
    if (!connected && errno != EINPROGRESS) {
        ESP_LOGE(tag, "TCP connect failed: errno=%d", errno);
        return false;
    }
    while (!connected && esp_timer_get_time() < deadline) {
        // poll's fd/revents are fresh on each call. Call lwIP directly, not the
        // mixed VFS select dispatcher; block at most 100ms before checking time.
        pollfd pending = {socket_, POLLOUT, 0};
        const int result = lwip_poll(&pending, 1, 100);
        if (result < 0) {
            if (errno == EINTR) continue;
            ESP_LOGE(tag, "TCP poll failed: errno=%d", errno);
            return false;
        }
        if (result == 0) continue;
        int socket_error = 0;
        socklen_t length = sizeof(socket_error);
        if (lwip_getsockopt(socket_, SOL_SOCKET, SO_ERROR, &socket_error, &length) != 0 || socket_error != 0 ||
            (pending.revents & (POLLERR | POLLHUP | POLLNVAL))) {
            ESP_LOGE(tag, "TCP completion failed: revents=0x%x socket_error=%d errno=%d",
                     pending.revents, socket_error, errno);
            return false;
        }
        connected = pending.revents & POLLOUT;
    }
    if (!connected) {
        ESP_LOGE(tag, "Native TCP connect timed out after 15s");
        return false;
    }
    sockaddr_in local = {};
    socklen_t length = sizeof(local);
    lwip_getsockname(socket_, reinterpret_cast<sockaddr *>(&local), &length);
    ESP_LOGI(tag, "TCP connected: local_port=%u; starting verified TLS 1.3", ntohs(local.sin_port));
    const int no_delay = 1;
    lwip_setsockopt(socket_, IPPROTO_TCP, TCP_NODELAY, &no_delay, sizeof(no_delay));

    phase("TLS");
    if (psa_crypto_init() != PSA_SUCCESS) {
        ESP_LOGE(tag, "PSA crypto initialization failed");
        return false;
    }
    int result = mbedtls_ctr_drbg_seed(&rng_, mbedtls_entropy_func, &entropy_, nullptr, 0);
    if (result != 0) return error("RNG initialization", result);
    result = mbedtls_x509_crt_parse(&ca_, reinterpret_cast<const unsigned char *>(ca), ca_size);
    if (result != 0) return error("CA parsing", result);
    result = mbedtls_ssl_config_defaults(&config_, MBEDTLS_SSL_IS_CLIENT, MBEDTLS_SSL_TRANSPORT_STREAM,
                                         MBEDTLS_SSL_PRESET_DEFAULT);
    if (result != 0) return error("TLS configuration", result);
    mbedtls_ssl_conf_authmode(&config_, MBEDTLS_SSL_VERIFY_REQUIRED);
    mbedtls_ssl_conf_ca_chain(&config_, &ca_, nullptr);
    mbedtls_ssl_conf_rng(&config_, mbedtls_ctr_drbg_random, &rng_);
    mbedtls_ssl_conf_min_tls_version(&config_, MBEDTLS_SSL_VERSION_TLS1_3);
    mbedtls_ssl_conf_max_tls_version(&config_, MBEDTLS_SSL_VERSION_TLS1_3);
    result = mbedtls_ssl_setup(&ssl_, &config_);
    if (result != 0) return error("TLS setup", result);
    result = mbedtls_ssl_set_hostname(&ssl_, verify_name);
    if (result != 0) return error("TLS verification name", result);
    mbedtls_ssl_set_bio(&ssl_, this, send, receive, nullptr);
    const int64_t handshake_deadline = esp_timer_get_time() + 20000000;
    while (esp_timer_get_time() < handshake_deadline) {
        result = mbedtls_ssl_handshake(&ssl_);
        if (result == 0) {
            if (mbedtls_ssl_get_verify_result(&ssl_) != 0) return error("Certificate verification", -1);
            ESP_LOGI(tag, "TLS 1.3 handshake and certificate verification complete");
            return true;
        }
        if (result != MBEDTLS_ERR_SSL_WANT_READ && result != MBEDTLS_ERR_SSL_WANT_WRITE) {
            return error("TLS handshake", result);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    ESP_LOGE(tag, "TLS handshake timed out after TCP connected");
    return false;
}

int Transport::send(void *ctx, const unsigned char *data, size_t size)
{
    auto *self = static_cast<Transport *>(ctx);
    const int n = lwip_send(self->socket_, data, size, 0);
    if (n >= 0) return n;
    return retryable(errno) ? MBEDTLS_ERR_SSL_WANT_WRITE : MBEDTLS_ERR_NET_SEND_FAILED;
}

int Transport::receive(void *ctx, unsigned char *data, size_t size)
{
    auto *self = static_cast<Transport *>(ctx);
    const int n = lwip_recv(self->socket_, data, size, 0);
    if (n >= 0) return n;
    return retryable(errno) ? MBEDTLS_ERR_SSL_WANT_READ : MBEDTLS_ERR_NET_RECV_FAILED;
}

int Transport::read(uint8_t *data, size_t size) { return mbedtls_ssl_read(&ssl_, data, size); }
int Transport::write(const uint8_t *data, size_t size) { return mbedtls_ssl_write(&ssl_, data, size); }
}
