#pragma once
#include <cstddef>
#include <cstdint>
#include "mbedtls/ctr_drbg.h"
#include "mbedtls/entropy.h"
#include "mbedtls/ssl.h"
#include "mbedtls/x509_crt.h"

namespace preview {
// One worker owns the socket and TLS state for their entire lifetime.
// Native lwIP nonblocking I/O avoids the ESP-TLS/VFS select wait path.
class Transport {
public:
    Transport();
    ~Transport();
    Transport(const Transport &) = delete;
    Transport &operator=(const Transport &) = delete;
    bool connect(const char *host, int port, const char *verify_name,
                 const char *ca, size_t ca_size, void (*phase)(const char *));
    int read(uint8_t *data, size_t size);
    int write(const uint8_t *data, size_t size);
private:
    static int send(void *ctx, const unsigned char *data, size_t size);
    static int receive(void *ctx, unsigned char *data, size_t size);
    bool error(const char *stage, int code);
    int socket_ = -1;
    mbedtls_ssl_context ssl_;
    mbedtls_ssl_config config_;
    mbedtls_x509_crt ca_;
    mbedtls_ctr_drbg_context rng_;
    mbedtls_entropy_context entropy_;
};
}
